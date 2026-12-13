--- A work area is a parallelogram. Its existence, selection, current
--- activation and actual soil processing are four different observations.
--- None of these shapes replace the physical boxes in CpRigSweep.
CpActiveWorkAreas = {}

local function finite(x)
    return type(x) == 'number' and x > -math.huge and x < math.huge
end

local function valid(node)
    return finite(node) and node > 0 and node % 1 == 0 and entityExists(node)
end

function CpActiveWorkAreas.footprint(area, ref)
    return WorkWidthUtil.footprint(area, ref)
end

function CpActiveWorkAreas.sectionEnabled(variable, area)
    return WorkWidthUtil.sectionEnabled(variable, area)
end

local function drillEmpty(tool, settings)
    return ImplementUtil.isSowingMachineEmpty(tool, settings) or not tool.spec_sprayer
            or ImplementUtil.isSprayerEmpty(tool, settings)
end

local function selection(tool, area, settings)
    if type(area) ~= 'table' then return nil, 'unknown type' end
    local section = CpActiveWorkAreas.sectionEnabled(tool.spec_variableWorkWidth, area)
    if section == false then return false, 'disabled' end
    local primary, reason = WorkWidthUtil.mainWorkArea(area)
    if not primary then return primary, reason end
    if section == nil then return nil, 'unknown section' end
    local kind = area.type
    local mode = tool.spec_workMode
    if mode and mode.stateMax and mode.stateMax > 0 then
        local current = mode.workModes and mode.workModes[mode.state]
        if not current then return nil, 'unknown work mode' end
        for _, entry in pairs(current.workAreas or {}) do
            if area.index == entry.workAreaIndex and entry.dropAreaIndex == 0 then return false, 'disabled' end
        end
    end
    -- Combination equipment may apply fertilizer through its primary face.
    local fertilizing = (tool.spec_fertilizingSowingMachine or tool.spec_fertilizingCultivator)
            and ImplementUtil.isFertilizingEnabled(tool, settings)
    if tool.spec_sowingMachine and kind == WorkAreaType.SOWINGMACHINE then
        if not ImplementUtil.isSowingMachineEnabled(tool, settings) then return false, 'disabled' end
        return true, true, fertilizing and drillEmpty or ImplementUtil.isSowingMachineEmpty, fertilizing
    elseif tool.spec_cultivator and kind == WorkAreaType.CULTIVATOR then
        if tool.spec_cultivator.isEnabled == false then return false, 'disabled' end
        if tool.spec_fertilizingCultivator and fertilizing then
            if not tool.spec_sprayer then return nil, 'unknown fertilizer supply' end
            return true, true, ImplementUtil.isSprayerEmpty, true
        end
    elseif tool.spec_sprayer and kind == WorkAreaType.SPRAYER then
        if tool.spec_sprayer.allowsSpraying == false or not ImplementUtil.isFertilizingEnabled(tool, settings) then
            return false, 'disabled'
        end
        if area.sprayType then
            local spray = tool.getActiveSprayType and tool:getActiveSprayType()
            if not spray then return nil, 'unknown spray type' end
            if area.sprayType ~= spray.index then return false, 'disabled' end
        end
        return true, true, ImplementUtil.isSprayerEmpty
    end
    return true, false
end

--- Selection must work before lowering, without querying ground contact.
--- false denotes a known exclusion. nil leaves the configuration uncertain.
function CpActiveWorkAreas.selection(tool, area, settings)
    local ok, use, consumes, empty, fertilizing = pcall(selection, tool, area, settings)
    if not ok then return nil, 'selection read failed' end
    return use, consumes, empty, fertilizing
end

local function foldState(tool)
    -- FS25's getIsUnfolded understands a middle position. The same
    -- animation can continue from there to lower the tool for work.
    local fold = tool.spec_foldable
    if tool.getIsUnfolded then
        local open = tool:getIsUnfolded()
        if open == true then return 'open' end
        if fold and fold.foldMoveDirection and fold.foldMoveDirection ~= 0 then return 'folding' end
        if open == false then return 'folded' end
        return 'unknown fold state'
    end
    -- Some add-ons supply their own callbacks without Foldable.
    if tool.getIsFolding and tool:getIsFolding() then return 'folding' end
    if tool.getIsFolded then
        local folded = tool:getIsFolded()
        if type(folded) ~= 'boolean' then return 'unknown fold state' end
        return folded and 'folded' or 'open'
    end
    if fold and fold.hasFoldingParts then return 'unknown fold state' end
    return 'open'
end

CpActiveWorkAreas.foldState = foldState

-- A marker envelope is only meaningful for a single identifiable tool.
-- No marker can disambiguate different operations, materials or unknown
-- sections. Require native AI markers independent of the failed work area.
function CpActiveWorkAreas.markerTool(vehicle, width)
    local owner, kind
    local settings = vehicle:getCpSettings()
    for _, tool in pairs(vehicle:getChildVehicles()) do
        for _, area in pairs(tool.spec_workArea and tool.spec_workArea.workAreas or {}) do
            local use, detail = CpActiveWorkAreas.selection(tool, area, settings)
            if use == nil then return nil, detail end
            if use then
                if detail then return nil, 'material application' end
                if owner and (owner ~= tool or kind ~= area.type) then return nil, 'multiple operations' end
                owner, kind = tool, area.type
            end
        end
    end
    if not owner or not owner.getAIMarkers or not valid(owner.rootNode) then return nil, 'no marked tool' end
    if not (kind == WorkAreaType.PLOW and owner.spec_plow or kind == WorkAreaType.CULTIVATOR and owner.spec_cultivator or
            kind == WorkAreaType.ROLLER and owner.spec_roller or kind == WorkAreaType.WEEDER and owner.spec_weeder or
            kind == WorkAreaType.STONEPICKER and owner.spec_stonePicker) then return nil, 'unsupported marker tool' end
    if foldState(owner) ~= 'open' then return nil, 'tool not unfolded' end
    local left, right, back = owner:getAIMarkers()
    local markers = CpActiveWorkAreas.footprint({start=left, width=right, height=back}, owner.rootNode)
    if not markers or math.abs(math.abs(markers.ax)-width) > 0.2 then return nil, 'unreliable AI markers' end
    return owner
end

local function active(tool, area, reverseSince, empty, settings)
    if not tool.getIsWorkAreaActive then return nil, 'activation unavailable' end
    if tool:getIsWorkAreaActive(area) ~= true then return false, 'inactive' end
    if area.needsSetIsTurnedOn and not (tool.getIsTurnedOn and tool:getIsTurnedOn()) then
        return false, 'inactive'
    end
    if empty and empty(tool, settings) then return false, 'empty' end
    if reverseSince and (area.type ~= WorkAreaType.ROLLER or area.disableBackwards ~= false or
            not area.lastProcessingTime or area.lastProcessingTime < reverseSince) then
        return false, 'reverse'
    end
    return true
end

-- getIsWorkAreaProcessing lingers for 200 ms. Require current activation
-- as well. Overlapping bars can be active without individually reporting
-- a change of soil, so processing is only required for recording history.
local function processed(tool, area, consumes)
    return (area.lastProcessingTime or 0) > 0 and tool.getIsWorkAreaProcessing and
            tool:getIsWorkAreaProcessing(area) == true and (not consumes or (area.lastWorkedHectares or 0) > 0)
end

-- Identity excludes lift and ground contact. Both disappear during a
-- normal turn. Changes of section, mode, attachment or supply invalidate it.
-- Encode empty/unknown states explicitly so distinct rigs never collide on nil.
local function signature(vehicle, ignoreFold)
    local parts, settings, ready = {}, vehicle:getCpSettings(), true
    for _, tool in pairs(vehicle:getChildVehicles()) do
        local id = tostring(tool.rootNode)
        local state
        local variable = tool.spec_variableWorkWidth
        if variable then
            parts[#parts + 1] = id .. '/varActive=' .. tostring(variable.isActive)
        end
        for index, section in pairs(variable and variable.sections or {}) do
            local s = section
            if type(section) == 'table' then s = section.isActive end
            parts[#parts + 1] = id .. '/' .. tostring(index) .. '=' .. tostring(s)
        end
        local activeSpray = tool.getActiveSprayType and tool:getActiveSprayType()
        if activeSpray then
            parts[#parts + 1] = id .. '/spray=' .. tostring(activeSpray.index)
        end
        if tool.spec_plow then
            parts[#parts + 1] = id .. '/plowRot=' .. tostring(tool.spec_plow.rotationMax)
        end
        for _, area in pairs(tool.spec_workArea and tool.spec_workArea.workAreas or {}) do
            local use, _, empty, fertilizing = CpActiveWorkAreas.selection(tool, area, settings)
            if use == nil then
                ready = false
                parts[#parts + 1] = id .. ':unknown:' .. tostring(area.index)
            elseif use then
                local isEmpty = empty and empty(tool, settings)
                if isEmpty then ready = false end
                state = ignoreFold and 'deployment' or state or foldState(tool)
                parts[#parts + 1] = table.concat({id, tostring(area.type), tostring(area.start),
                        tostring(area.width), tostring(area.height), tostring(fertilizing),
                        tostring(area.sprayType), isEmpty and 'empty' or 'ready'}, ':')
            end
        end
        parts[#parts + 1] = id .. ':' .. tostring(state) .. ':' .. tostring(tool.spec_workMode and tool.spec_workMode.state)
    end
    table.sort(parts)
    return table.concat(parts, '|'), ready
end

function CpActiveWorkAreas.signature(vehicle, ignoreFold)
    local ok, value, ready = pcall(signature, vehicle, ignoreFold)
    if ok then return value, ready end
end

-- Match CpRigSweep's two rigid frames. A mounted front tool can coexist
-- with a towed unit. A second independent articulation cannot be predicted.
local function frame(vehicle, tool, g)
    if not g then return nil, 0, 0, false end
    if not valid(g.direction) then return nil, 'invalid direction node' end
    if not g.tool or tool == vehicle then return g.direction, 0, 0, false end
    local parent = tool
    for _ = 1, 16 do
        if parent == vehicle then return g.direction, 0, 0, false end
        if parent == g.tool then
            local joint = parent.getActiveInputAttacherJoint and parent:getActiveInputAttacherJoint()
            if not joint or not valid(joint.node) or not valid(parent.rootNode) then return nil, 'missing joint' end
            local x, _, z = localToLocal(joint.node, parent.rootNode, 0, 0, 0)
            if not finite(x) or not finite(z) then return nil, 'invalid joint' end
            return parent.rootNode, x, z, true
        end
        if not parent or not parent.getAttacherVehicle or ImplementUtil.isWheeledImplement(parent) then break end
        parent = parent:getAttacherVehicle()
    end
    return nil, 'unsupported articulation'
end

local function reject(report, reason)
    report.complete = false
    report.reason = report.reason or reason
    report.rejected[reason] = (report.rejected[reason] or 0) + 1
end

local function readTool(ctx, tool)
    local report = ctx.report
    local areas = tool.spec_workArea and tool.spec_workArea.workAreas
    if not areas or not next(areas) then return end
    local state, ref, hx, hz, trailing
    local needed, found = {}, {}
    local activeNonConsuming, consumingKind
    if ctx.live and not ctx.g then
        activeNonConsuming, consumingKind = {}, {}
    end
    for _, area in pairs(areas) do
        report.total = report.total + 1
        local use, consumes, empty, fertilizing = CpActiveWorkAreas.selection(tool, area, ctx.settings)
        if use == nil then
            report.unknownOperation = true
            reject(report, consumes)
        elseif not use then
            report[consumes] = report[consumes] + 1
        else
            if not state then
                state = foldState(tool)
                ref, hx, hz, trailing = frame(ctx.vehicle, tool, ctx.g)
            end
            local kind = fertilizing and 'fertilizing:' .. tostring(area.type) or area.type
            ctx.kinds[kind], needed[kind] = true, true
            if consumingKind and consumes then consumingKind[kind] = true end
            report.consuming = report.consuming or consumes
            local shape, reason
            if ctx.g and not ref then
                reason = hx
            elseif state ~= 'open' and not (state == 'folded' and ctx.mode == 'preview') then
                reason = state
            else
                report.folded = report.folded or state == 'folded'
                shape, reason = CpActiveWorkAreas.footprint(area, ref)
            end
            if not shape then
                if reason == 'degenerate' then
                    report.degenerate = report.degenerate + 1
                else
                    reject(report, reason)
                end
            else
                local include, activeArea = true, false
                if ctx.live then
                    local ok, on, problem = pcall(active, tool, area, ctx.reverseSince, empty, ctx.settings)
                    if not ok or not on then
                        reject(report, ok and problem or 'activation read failed')
                        include = false
                    elseif not ctx.g then
                        activeArea = true
                        local read, worked = pcall(processed, tool, area, consumes)
                        if not read then reject(report, 'processing read failed') end
                        if read and not consumes then activeNonConsuming[kind] = true end
                        shape.verified = read and worked == true
                        shape.active = true
                        shape.fieldLimited = (not consumes) and CpFieldBoundaryGuard and
                                CpFieldBoundaryGuard.isLimitedToField and
                                CpFieldBoundaryGuard.isLimitedToField(tool, area.type) or false
                        if not shape.verified then report.partialContact = true end
                        include = shape.verified
                        if ctx.selected and include then ctx.selected[area] = tool end
                    end
                end
                local source
                if ctx.live and not ctx.g then
                    -- Preserve face identity when another bar loses contact or
                    -- the implement list changes order. Keep no node references.
                    source = tostring(tool.rootNode) .. ':' .. tostring(area.start) ..
                            ':' .. tostring(area.width) .. ':' .. tostring(area.height)
                end
                if activeArea and ctx.activeAreas then
                    local liveShape = {
                        x = shape.x - hx, z = shape.z - hz,
                        ax = shape.ax, az = shape.az, bx = shape.bx, bz = shape.bz, det = shape.det,
                        kind = kind, trailing = trailing, verified = true,
                        processed = shape.verified == true, fieldLimited = shape.fieldLimited == true,
                        source = source, consumes = consumes == true
                    }
                    ctx.activeAreas[#ctx.activeAreas + 1] = liveShape
                end
                if include then
                    found[kind] = true
                    if ctx.found then ctx.found[kind] = true end
                    shape.x, shape.z = shape.x - hx, shape.z - hz
                    shape.kind, shape.trailing = kind, trailing
                    -- Current contact can be read directly in world space.
                    -- Never retain live node handles in the coverage ledger.
                    if ctx.g and ctx.mode ~= 'preview' then
                        shape.nodes = {start=area.start, width=area.width, height=area.height}
                    elseif ctx.live and not ctx.g then
                        shape.source = source
                        shape.processedAt = area.lastProcessingTime
                    end
                    ctx.areas[#ctx.areas + 1] = shape
                end
            end
        end
    end
    for kind in pairs(needed) do
        if not found[kind] then
            if activeNonConsuming and activeNonConsuming[kind] and not consumingKind[kind] then
                ctx.deferredKinds = ctx.deferredKinds or {}
                ctx.deferredKinds[kind] = (ctx.deferredKinds[kind] or 0) + 1
            else
                reject(report, ctx.live and 'no active contact' or 'missing operation geometry')
            end
        end
    end
    if ctx.live and not ctx.g and next(needed) and tool ~= ctx.vehicle then
        local dir = AIUtil and AIUtil.getDirectionNode and AIUtil.getDirectionNode(ctx.vehicle) or
                (ctx.vehicle.getAIDirectionNode and ctx.vehicle:getAIDirectionNode())
        local toolDir = (tool.getAIDirectionNode and tool:getAIDirectionNode()) or tool.rootNode
        if not valid(toolDir) or not valid(dir) then
            report.straight = false
        else
            local lx, _, lz = localDirectionToLocal(toolDir, dir, 0, 0, 1)
            local norm = math.sqrt(lx * lx + lz * lz)
            local aligned = finite(norm) and norm >= 0.01 and math.abs(lz / norm) >= math.cos(math.rad(3))
            if not aligned and WorkWidthUtil and WorkWidthUtil.getAIMarkers then
                -- Support 90-deg orthogonally mounted modules (e.g. wide side-driving carriers)
                -- by checking whether the real AI marker bar spans perpendicular to travel direction.
                local okM, leftM, rightM = pcall(WorkWidthUtil.getAIMarkers, tool, true)
                if okM and valid(leftM) and valid(rightM) then
                    local mlx, _, mlz = localToLocal(leftM, dir, 0, 0, 0)
                    local mrx, _, mrz = localToLocal(rightM, dir, 0, 0, 0)
                    if finite(mlx) and finite(mlz) and finite(mrx) and finite(mrz) then
                        local bdx, bdz = mlx - mrx, mlz - mrz
                        local barLen = math.sqrt(bdx * bdx + bdz * bdz)
                        if barLen > 0.05 and math.abs(bdz / barLen) <= math.sin(math.rad(3)) then
                            aligned = true
                        end
                    end
                end
            end
            if not aligned then
                report.straight = false
            end
        end
    end
end

local function collect(ctx)
    ctx.settings = ctx.vehicle:getCpSettings()
    for _, tool in pairs(ctx.vehicle:getChildVehicles()) do
        local ok = pcall(readTool, ctx, tool)
        if not ok then
            ctx.report.unknownOperation = true
            reject(ctx.report, 'implement read failed')
        end
    end
end

--- With g, read selected geometry for preview, pre-lower or live prediction.
--- Without g, read world coordinates for a selective guard or the ledger.
function CpActiveWorkAreas.read(vehicle, g, mode, reverseSince, selected)
    local report = {complete=true, straight=true, consuming=false, folded=false, partialContact=false, total=0,
            disabled=0, auxiliary=0, degenerate=0, rejected={}}
    local activeAreas = (mode == true and not g) and {} or nil
    local ctx = {vehicle=vehicle, g=g, mode=mode, live=mode == true, reverseSince=reverseSince,
            selected=selected, areas={}, activeAreas=activeAreas, found=activeAreas and {} or nil,
            kinds={}, report=report}
    if not pcall(collect, ctx) then
        report.unknownOperation = true
        reject(report, 'equipment unavailable')
    end
    if ctx.deferredKinds then
        for kind, count in pairs(ctx.deferredKinds) do
            if not ctx.found[kind] then
                for _ = 1, count do reject(report, 'no active contact') end
            end
        end
    end
    report.valid = #ctx.areas
    report.activeAreas = activeAreas
    report.fullProcessed = report.complete and not report.partialContact
    if report.valid == 0 then reject(report, 'no selected working face') end
    if not report.complete then
        report.quality = report.valid == 0 and 'unavailable' or 'partial'
    else
        report.quality = report.folded and 'folded preview' or ctx.live and 'active' or 'static'
    end
    return ctx.areas, ctx.kinds, report
end

function CpActiveWorkAreas.capture(vehicle, reverseSince, selected)
    local areas, kinds, report = CpActiveWorkAreas.read(vehicle, nil, true, reverseSince, selected)
    -- An unknown operation cannot silently fall out of a new gap's mask.
    if report.unknownOperation then kinds = {} end
    return areas, kinds, report.complete and report.straight, report.consuming, report
end
