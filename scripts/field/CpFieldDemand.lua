--- Read-only FS25 field demand. The caller still owns the task polygon and
--- the work lines. A point on the field is never proof of completed work.
CpFieldDemand = {}
CpFieldDemand.__index = CpFieldDemand

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function contains(list, value)
    for _, item in ipairs(list or {}) do
        if item == value then return true end
    end
    return false
end

local function precisionActive()
    return g_currentMission.precisionFarming or g_precisionFarming or
            (g_modIsLoaded and (g_modIsLoaded.FS25_precisionFarming or g_modIsLoaded.FS25_PrecisionFarming))
end

local function channels(map, first, count)
    if not finite(map) or map <= 0 or not finite(first) or not finite(count) or
            first < 0 or count <= 0 or first + count > 32 or first % 1 ~= 0 or count % 1 ~= 0 then return end
    local divisor, modulus = 2 ^ first, 2 ^ count
    return function(density)
        if finite(density) and density >= 0 and density % 1 == 0 then
            return math.floor(density / divisor) % modulus
        end
    end
end

-- Weeder and StonePicker register AI requirements against a channel range
-- of the live foliage map. Never treat the entire density word as a state.
local function pointLayer(system)
    if not getDensityAtWorldPos or not system.getDensityMapData then return end
    local map, first, count = system:getDensityMapData()
    local extract = channels(map, first, count)
    if extract then
        return function(x, y, z) return extract(getDensityAtWorldPos(map, x, y, z)) end
    end
end

-- FieldState uses ground *types*. The packed terrain word contains map
-- *values*, which can be remapped by a custom map. Only decode known types.
local function pointFallback(reader)
    local getFruit = FSDensityMapUtil.getFruitTypeIndexAtWorldPos
    if not FieldGroundType.getValueByType or (not getFruit and reader.kind ~= 'plow') then return end
    local system = g_currentMission.fieldGroundSystem
    if not system or not system.getDensityMapData or not FieldDensityMap or not FieldDensityMap.GROUND_TYPE then return end
    local extract = channels(system:getDensityMapData(FieldDensityMap.GROUND_TYPE))
    if not extract then return end
    local byValue = {}
    for _, name in ipairs({'STUBBLE_TILLAGE', 'CULTIVATED', 'SEEDBED', 'PLOWED', 'ROLLED_SEEDBED',
            'RIDGE', 'SOWN', 'DIRECT_SOWN', 'PLANTED', 'RIDGE_SOWN', 'ROLLER_LINES', 'HARVEST_READY',
            'HARVEST_READY_OTHER', 'GRASS', 'GRASS_CUT'}) do
        local ground = FieldGroundType[name]
        if ground ~= nil then
            local raw = FieldGroundType.getValueByType(ground)
            if finite(raw) and raw > 0 then byValue[raw] = ground end
        end
    end
    local point = {}
    reader.readPoint = function(x, z, bits, reported)
        local raw = extract(bits)
        local ground = raw and byValue[raw]
        if not ground and raw and raw > 0 and FieldGroundType.getTypeByValue then
            local value = FieldGroundType.getTypeByValue(raw)
            if value and FieldGroundType.getValueByType(value) == raw then ground = value end
        end
        if not ground or (reported ~= nil and reported ~= ground and reported ~= raw) then return end
        local index, growth
        if getFruit then
            local ok, crop, stage = pcall(getFruit,x,z)
            if ok then index,growth = crop,stage end
        end
        if reader.kind ~= 'plow' and (not finite(index) or (index ~= FruitType.UNKNOWN and not finite(growth))) then
            return
        end
        point.groundType, point.fruitTypeIndex, point.growthState = ground, index, growth
        return point
    end
end

-- WorkArea types describe the operation. Its shop category and the number
-- of work rectangles do not. Selection is shared with footprint measurement.
local function operation(tool, area)
    local t = area.type
    if t == WorkAreaType.SOWINGMACHINE and tool.spec_sowingMachine then
        return 'sow'
    elseif t == WorkAreaType.SPRAYER and tool.spec_sprayer then
        return 'spray'
    elseif t == WorkAreaType.WEEDER and tool.spec_weeder then
        return 'weeder'
    elseif t == WorkAreaType.PLOW and tool.spec_plow then
        return 'plow'
    elseif t == WorkAreaType.CULTIVATOR and tool.spec_cultivator then
        return 'cultivator'
    elseif t == WorkAreaType.ROLLER and tool.spec_roller then
        return 'roller'
    elseif t == WorkAreaType.STONEPICKER and tool.spec_stonePicker then
        return 'stonePicker'
    elseif t == WorkAreaType.CUTTER and tool.spec_cutter then
        return 'harvest'
    else
        return 'unsupported'
    end
end

-- Both Courseplay settings are quantized in tenths of a metre. Do not
-- accept an extra strip merely because the outer bounds appear to match.
local function matchesSelection(left, right, width, offset)
    return finite(left) and finite(right) and left > right and
            math.abs(left - right - width) <= 0.0501 and math.abs((left + right) / 2 - offset) <= 0.0501
end

local function validateSections(reader, areas, variable, parts)
    local tool = reader.tool
    local width = reader.vehicle:getCourseGeneratorSettings().workWidth:getValue()
    local offset = reader.vehicle:getCpSettings().toolOffsetX:getValue()
    if not finite(width) or width <= 0 or not finite(offset) or not next(variable.sections) or
            not finite(tool.rootNode) or tool.rootNode <= 0 or not entityExists(tool.rootNode) then return false end
    for key, section in pairs(variable.sections) do
        local active = section
        if type(section) == 'table' then active = section.isActive end
        if type(active) ~= 'boolean' then return false end
        parts[#parts + 1] = 'section' .. tostring(key) .. '=' .. tostring(active)
    end
    parts[#parts + 1] = 'variable=' .. tostring(variable.isActive)
    local hasVariableMetric = false
    if variable.isActive ~= false and tool.getVariableWorkWidth then
        local left, _, hasLeft = tool:getVariableWorkWidth(true)
        local right, _, hasRight = tool:getVariableWorkWidth(false)
        -- Some XMLs define percentages without widthAbs. In that case
        -- the active work-area nodes below are the metric measurement.
        if (hasLeft and left ~= nil and not finite(left)) or
                (hasRight and right ~= nil and not finite(right)) then return false end
        if hasLeft and hasRight and left and right then
            if not matchesSelection(math.abs(left), -math.abs(right), width, offset) then return false end
            hasVariableMetric = true
        end
    end
    local isFolded = (tool.getIsFolded and tool:getIsFolded()) or
            (tool.spec_foldable and tool.getFoldAnimTime and tool.spec_foldable.foldMoveDirection ~= nil and
                not (tool.getIsUnfolded and tool:getIsUnfolded()))
    local spans, unreliable = {}, false
    for _, area in ipairs(areas) do
        local face, reason = CpActiveWorkAreas.footprint(area, tool.rootNode)
        if face then
            spans[#spans + 1] = {right = face.x + math.min(0, face.ax) + math.min(0, face.bx),
                    left = face.x + math.max(0, face.ax) + math.max(0, face.bx)}
        elseif reason == 'unreliable projection' and isFolded then
            unreliable = true
        elseif reason ~= 'degenerate' then
            return false
        end
    end
    if #spans == 0 or unreliable then
        if isFolded and hasVariableMetric then
            reader.sections = {{left = width / 2, right = -width / 2}}
            return true
        end
        return false
    end
    table.sort(spans, function(a, b) return a.right < b.right end)
    local merged = {{right = spans[1].right, left = spans[1].left}}
    for i = 2, #spans do
        local last = merged[#merged]
        if spans[i].right <= last.left + 0.06 then
            last.left = math.max(last.left, spans[i].left)
        else
            merged[#merged + 1] = {right = spans[i].right, left = spans[i].left}
        end
    end
    local right, left = merged[1].right, merged[#merged].left
    if not matchesSelection(left, right, width, offset) then
        if isFolded and hasVariableMetric then
            reader.sections = {{left = width / 2, right = -width / 2}}
            return true
        end
        return false
    end
    -- Work positions are already on the nominal course. Shift each active
    -- interval into course-relative coordinates, preserving real section gaps.
    local half = width / 2
    local sections = {}
    for _, s in ipairs(merged) do
        local sr = math.max(-half, math.min(half, s.right - offset))
        local sl = math.max(-half, math.min(half, s.left - offset))
        if sl - sr > 0.05 then
            sections[#sections + 1] = {left = sl, right = sr}
        end
    end
    if #sections == 0 then return false end
    reader.sections = sections
    return true
end

-- Lift, ground contact and fold animation are transient. A selected section,
-- configuration, application mode or seed is part of the task identity.
local function resolveTool(reader, parts)
    local settings = reader.vehicle:getCpSettings()
    for _, tool in pairs(reader.vehicle:getChildVehicles()) do
        local variable, areas = tool.spec_variableWorkWidth, {}
        for _, area in pairs(tool.spec_workArea and tool.spec_workArea.workAreas or {}) do
            local selected = CpActiveWorkAreas.selection(tool, area, settings)
            if selected == nil then return 'unsupported' end
            if selected then
                local kind = operation(tool, area)
                if kind == 'unsupported' or (reader.kind and (reader.tool ~= tool or reader.kind ~= kind)) then
                    return 'unsupported'
                end
                reader.kind, reader.tool, reader.areaType = kind, tool, area.type
                areas[#areas + 1] = area
            end
        end
        if #areas > 0 then
            if (tool.spec_fertilizingSowingMachine or tool.spec_fertilizingCultivator)
                    and ImplementUtil.isFertilizingEnabled(tool, settings) then
                -- No single soil layer certifies both operations.
                return 'unsupported'
            end
            local filename = (tool.configFileName or ''):gsub('\\', '/'):match('([^/]+)$')
            parts[#parts + 1] = table.concat({tool.typeName or '', filename or '', #areas}, ':')
            for key, value in pairs(tool.configurations or {}) do
                parts[#parts + 1] = tostring(key) .. '=' .. tostring(value)
            end
            if variable and (variable.hasSections or (variable.sections and next(variable.sections))) then
                if not variable.sections or not validateSections(reader, areas, variable, parts) then
                    return 'unsupported'
                end
            end
        end
    end
    if not reader.tool then return 'unsupported' end
    local farm = CpFieldBoundaryGuard.activeFarm(reader.vehicle, reader.tool)
    if not finite(farm) or farm <= 0 then return 'unknown' end
    reader.farm = farm
end

-- A stopped spreader may report a nominal work-area fill type even with an
-- empty tank. Only resolve material from a real supply or a known AI purchase.
local function sprayMaterial(tool)
    local spec = tool.spec_sprayer
    local index = tool:getSprayerFillUnitIndex()
    local fillType
    if index and tool:getFillUnitFillLevel(index) > 0 then fillType = tool:getFillUnitFillType(index) end
    for _, id in ipairs(spec.supportedSprayTypes or {}) do
        if ImplementUtil.hasMaterialInFillTypeSources(spec.fillTypeSources or {}, {id}) then
            if fillType and fillType ~= id then return nil, 'unsupported' end
            fillType = id
        end
    end
    if not fillType and index and g_currentMission.missionInfo.helperBuyFertilizer then
        local last = tool:getFillUnitLastValidFillType(index)
        if last == FillType.FERTILIZER or last == FillType.LIQUIDFERTILIZER then fillType = last end
    end
    if not fillType or fillType == FillType.UNKNOWN then return nil, 'material' end
    if not contains(spec.supportedSprayTypes, fillType) then return nil, 'unsupported' end
    return fillType
end

local function resolveHarvest(reader)
    local tool = reader.tool
    local spec = tool.spec_cutter
    if spec.allowsForageGrowthState or not spec.fruitTypeIndices then return 'unsupported' end
    local target = reader.options.targetFruitTypeIndex
    if not target and #spec.fruitTypeIndices == 1 then target = spec.fruitTypeIndices[1] end
    local tank = reader.vehicle.spec_combine and reader.vehicle.spec_combine.fillUnitIndex
    if tank and reader.vehicle:getFillUnitFreeCapacity(tank) <= 0 then return 'material' end
    if tank and reader.vehicle:getFillUnitFillLevel(tank) > 0 then
        local loaded = g_fruitTypeManager:getFruitTypeIndexByFillTypeIndex(reader.vehicle:getFillUnitFillType(tank))
        if target and target ~= loaded then return 'material' end
        target = loaded
    end
    if not target or not contains(spec.fruitTypeIndices, target) or
            (spec.fruitTypeConverters and spec.fruitTypeConverters[target]) then return 'unsupported' end
    local output = g_fruitTypeManager:getFillTypeIndexByFruitTypeIndex(target)
    if not output or not tool:getCombine(target, output) then return 'unsupported' end
    reader.target = target
end

local function configure(reader, parts, machineParts)
    local tool, kind = reader.tool, reader.kind
    local mission = g_currentMission
    local info, ground = mission.missionInfo, mission.fieldGroundSystem
    parts[#parts + 1] = 'farm=' .. reader.farm
    if kind == 'weeder' then
        local spec = tool.spec_weeder
        if spec.isGrasslandWeeder then return 'unsupported' end
        if info.weedsEnabled == false then return 'blocked' end
        if info.weedsEnabled == nil or spec.isHoeWeeder == nil then return 'unknown' end
        local system = mission.weedSystem
        if not system or not system.getWeederReplacements then return 'unknown' end
        -- Match Weeder:updateWeederAIRequirements. Different hoes and maps
        -- can replace different states, including partially treated weeds.
        local data = system:getWeederReplacements(spec.isHoeWeeder)
        reader.replacements = data and data.weed and data.weed.replacements
        if not reader.replacements or not next(reader.replacements) then return 'unsupported' end
        reader.layer = pointLayer(system)
        reader.repeatSafe = true
        parts[#parts + 1] = 'hoe=' .. tostring(spec.isHoeWeeder)
        for source, dest in pairs(reader.replacements) do
            parts[#parts + 1] = 'weed=' .. tostring(source) .. '>' .. tostring(dest)
        end
    elseif kind == 'plow' then
        -- The game's create-fields setting controls what happens beyond
        -- field soil. It cannot authorize a point outside this work order.
        if info.plowingRequiredEnabled and ground and ground.getMaxValue and FieldDensityMap and FieldDensityMap.PLOW_LEVEL then
            local ok,maximum = pcall(ground.getMaxValue,ground,FieldDensityMap.PLOW_LEVEL)
            if ok and finite(maximum) then reader.periodic = maximum end
        end
        parts[#parts + 1] = 'periodic=' .. tostring(reader.periodic)
    elseif kind == 'cultivator' then
        local spec = tool.spec_cultivator
        local limited = tool:getCultivatorLimitToField()
        if limited == false then return 'blocked' end
        if limited ~= true then return 'unknown' end
        if spec.isSubsoiler then
            reader.isSubsoiler, reader.deep = true, true
            reader.groundTypes = Cultivator.AI_REQUIRED_GROUND_TYPES_DEEP
            if info.plowingRequiredEnabled and ground and ground.getMaxValue and FieldDensityMap and FieldDensityMap.PLOW_LEVEL then
                local ok, maximum = pcall(ground.getMaxValue, ground, FieldDensityMap.PLOW_LEVEL)
                if ok and finite(maximum) then reader.periodic = maximum end
            end
            parts[#parts + 1] = 'subsoiler=true'
            parts[#parts + 1] = 'periodic=' .. tostring(reader.periodic)
        elseif spec.isPowerHarrow then
            reader.isPowerHarrow, reader.deep = true, false
            reader.groundTypes = {}
            for _, gType in ipairs(Cultivator.AI_REQUIRED_GROUND_TYPES_FLAT or {}) do
                reader.groundTypes[#reader.groundTypes + 1] = gType
            end
            for _, extra in ipairs({FieldGroundType.PLOWED, FieldGroundType.CULTIVATED, FieldGroundType.STUBBLE_TILLAGE}) do
                if extra and not contains(reader.groundTypes, extra) then
                    reader.groundTypes[#reader.groundTypes + 1] = extra
                end
            end
            parts[#parts + 1] = 'powerHarrow=true'
        else
            if spec.useDeepMode == nil then return 'unknown' end
            reader.deep = spec.useDeepMode
            if reader.deep then
                reader.groundTypes = Cultivator.AI_REQUIRED_GROUND_TYPES_DEEP
            else
                reader.groundTypes = Cultivator.AI_REQUIRED_GROUND_TYPES_FLAT
            end
            parts[#parts + 1] = 'deep=' .. tostring(reader.deep)
        end
    elseif kind == 'roller' then
        if not tool.spec_roller.isSoilRoller or tool.spec_roller.isGrassRoller then return 'unsupported' end
        reader.groundTypes = Roller.AI_REQUIRED_GROUND_TYPES
    elseif kind == 'stonePicker' then
        if info.stonesEnabled == false then return 'blocked' end
        if info.stonesEnabled == nil or not mission.stoneSystem then return 'unknown' end
        reader.stoneMin, reader.stoneMax = mission.stoneSystem:getMinMaxValues()
        reader.layer = pointLayer(mission.stoneSystem)
        if not finite(reader.stoneMin) or not finite(reader.stoneMax) then return 'unknown' end
        parts[#parts + 1] = 'stones=' .. reader.stoneMin .. ':' .. reader.stoneMax
        if tool:getFillUnitFreeCapacity(tool.spec_stonePicker.fillUnitIndex) <= 0 then return 'material' end
    elseif kind == 'spray' then
        if precisionActive() then return 'precision' end
        local material, reason = sprayMaterial(tool)
        if not material then return reason end
        local spray = g_sprayTypeManager:getSprayTypeByFillTypeIndex(material)
        if not spray then return 'unsupported' end
        if spray.isHerbicide or material == FillType.HERBICIDE then
            if info.weedsEnabled == false then return 'blocked' end
            if info.weedsEnabled == nil then return 'unknown' end
            local system = mission.weedSystem
            if not system or not system.getHerbicideReplacements then return 'unknown' end
            local data = system:getHerbicideReplacements()
            reader.replacements = data and data.weed and data.weed.replacements
            if not reader.replacements or not next(reader.replacements) then return 'unsupported' end
            reader.kind = 'herbicide'
            reader.layer = pointLayer(system)
            reader.material = material
            parts[#parts + 1] = 'material=' .. g_fillTypeManager:getFillTypeByIndex(material).name
            for source, dest in pairs(reader.replacements) do
                parts[#parts + 1] = 'weed=' .. tostring(source) .. '>' .. tostring(dest)
            end
            local active = tool.getActiveSprayType and tool:getActiveSprayType()
            if machineParts then machineParts[#machineParts + 1] = 'mode=' .. tostring(active and active.index) end
        else
            if not spray.sprayGroundType then return 'unsupported' end
            if spray.isLime then
                if info.limeRequired == false then return 'blocked' end
                if info.limeRequired == nil then return 'unknown' end
                reader.kind = 'lime'
                reader.maxLevel = ground:getMaxValue(FieldDensityMap.LIME_LEVEL)
            elseif spray.isFertilizer then
                reader.kind = 'fertilizer'
                reader.maxLevel = ground:getMaxValue(FieldDensityMap.SPRAY_LEVEL)
            else
                return 'unsupported'
            end
            if not finite(reader.maxLevel) or reader.maxLevel <= 0 then return 'unknown' end
            reader.groundTypes = Sprayer.AI_REQUIRED_GROUND_TYPES
            reader.sprayType, reader.material = spray.sprayGroundType, material
            parts[#parts + 1] = 'material=' .. g_fillTypeManager:getFillTypeByIndex(material).name
            parts[#parts + 1] = 'stage=' .. reader.sprayType .. ':' .. reader.maxLevel
            local active = tool.getActiveSprayType and tool:getActiveSprayType()
            if machineParts then
                machineParts[#machineParts + 1] = 'mode=' .. tostring(active and active.index)
            end
            parts[#parts + 1] = 'double=' .. tostring(tool:getSprayerDoubledAmountActive(spray.index))
        end
    elseif kind == 'sow' then
        if precisionActive() then return 'precision' end
        local spec = tool.spec_sowingMachine
        reader.target = spec.seeds and spec.seeds[spec.currentSeed]
        if not reader.target or reader.target == FruitType.UNKNOWN then return 'unsupported' end
        if ImplementUtil.isSowingMachineEmpty(tool, reader.vehicle:getCpSettings()) then return 'material' end
        reader.directPlanting = spec.useDirectPlanting == true
        if reader.directPlanting then
            reader.groundTypes = {}
            for _, gType in ipairs(SowingMachine.AI_REQUIRED_GROUND_TYPES or {}) do
                reader.groundTypes[#reader.groundTypes + 1] = gType
            end
            for _, extra in ipairs({
                FieldGroundType.STUBBLE_TILLAGE, FieldGroundType.HARVEST_READY,
                FieldGroundType.HARVEST_READY_OTHER, FieldGroundType.DIRECT_SOWN,
                FieldGroundType.SOWN, FieldGroundType.PLANTED,
                FieldGroundType.RIDGE_SOWN, FieldGroundType.ROLLER_LINES
            }) do
                if extra and not contains(reader.groundTypes, extra) then
                    reader.groundTypes[#reader.groundTypes + 1] = extra
                end
            end
        else
            reader.groundTypes = SowingMachine.AI_REQUIRED_GROUND_TYPES
        end
        parts[#parts + 1] = 'direct=' .. tostring(spec.useDirectPlanting)
        local fruit = g_fruitTypeManager:getFruitTypeByIndex(reader.target)
        local unrestricted = tool:getCanPlantOutsideSeason()
        if unrestricted ~= true then
            local inSeason = fruit:getIsPlantableInPeriod(info.growthMode, mission.environment.currentPeriod)
            if inSeason == false and unrestricted == false then return 'blocked' end
            if inSeason ~= true then return 'unknown' end
        end
    elseif kind == 'harvest' then
        local reason = resolveHarvest(reader)
        if reason then return reason end
    end
    if reader.target then
        parts[#parts + 1] = 'fruit=' .. g_fruitTypeManager:getFruitTypeByIndex(reader.target).name
    end
    local finalKind = reader.kind
    if finalKind == 'plow' then
        if FieldGroundType.PLOWED == nil then return 'unknown' end
    elseif finalKind == 'stonePicker' then
        reader.sowableFrom, reader.sowableTo = ground:getSowableRange()
        if not finite(reader.sowableFrom) or not finite(reader.sowableTo) then return 'unknown' end
    elseif finalKind ~= 'weeder' and finalKind ~= 'herbicide' and finalKind ~= 'harvest' and
            (not reader.groundTypes or #reader.groundTypes == 0) then
        return 'unknown'
    end
end

local function setupPointReader(reader)
    if FieldState and FieldState.new then
        local ok, state = pcall(FieldState.new)
        if ok and state and state.update then reader.state = state end
    end
    if reader.kind == 'plow' or reader.kind == 'cultivator' or reader.kind == 'sow' or reader.kind == 'roller'
            or reader.kind == 'harvest' or reader.kind == 'crop' or reader.layer then
        -- Never use a ground/fruit-only fallback for a missing treatment channel.
        pcall(pointFallback, reader)
    end
end

local function create(vehicle, options)
    if not vehicle or not vehicle.getCpSettings or not vehicle.getChildVehicles or not g_currentMission
            or not FieldGroundType or not FruitType or FruitType.UNKNOWN == nil
            or not FSDensityMapUtil or not FSDensityMapUtil.getFieldDataAtWorldPosition then
        return nil, 'unknown'
    end
    local reader = setmetatable({vehicle = vehicle, options = options or {}, repeatSafe = false}, CpFieldDemand)
    -- A replacement implement can require a new path with the same goal.
    -- Keep the full machine signature for all live-plan checks, including
    -- the interval between the first terrain query and lowering the tool.
    local parts, goal = {}, {}
    local reason = resolveTool(reader, parts) or configure(reader, goal, parts)
    if reason then return nil, reason end
    if reader.options.targetFruitTypeIndex and reader.options.targetFruitTypeIndex ~= reader.target then
        return nil, 'blocked'
    end
    table.sort(goal)
    reader.goal = reader.kind .. '|' .. table.concat(goal, '|')
    for _, part in ipairs(goal) do parts[#parts + 1] = part end
    local settings = vehicle:getCourseGeneratorSettings()
    parts[#parts + 1] = string.format('width=%.3f', settings.workWidth:getValue())
    parts[#parts + 1] = string.format('offset=%.3f', vehicle:getCpSettings().toolOffsetX:getValue())
    table.sort(parts)
    reader.signature = reader.kind .. '|' .. table.concat(parts, '|')
    setupPointReader(reader)
    if not reader.state and not reader.readPoint then return nil, 'unknown' end
    return reader
end

--- A modded attachment may expose a partial specialization. Never infer
--- whole-field demand when an interface or selected mode cannot be read.
function CpFieldDemand.create(vehicle, options)
    local ok, reader, reason = pcall(create, vehicle, options)
    if not ok then return nil, 'unknown' end
    return reader, reason
end

function CpFieldDemand:isCurrent()
    local current, reason = CpFieldDemand.create(self.vehicle, self.options)
    if current and (current.tool ~= self.tool or current.farm ~= self.farm or current.areaType ~= self.areaType or
            current.signature ~= self.signature) then reason = 'changed' end
    if current and not reason then
        -- Keep the live map handles when a layer is rebuilt during a job.
        self.layer, self.readPoint, self.state = current.layer, current.readPoint, current.state
        self.farmFrame, self.liveFarm = g_updateLoopIndex, current.farm
    else
        self.farmFrame, self.liveFarm = nil, nil
        reason = reason or 'unknown'
    end
    self.detail = reason
    return reason == nil, reason
end

local function sowable(reader, groundType)
    if not finite(reader.sowableFrom) or not finite(reader.sowableTo) then return nil end
    local value = FieldGroundType.getValueByType(groundType)
    if not finite(value) then return nil end
    return value >= reader.sowableFrom and value <= reader.sowableTo
end

local function weedDemand(reader, weed)
    if not finite(weed) or weed < 0 then return 'unknown', 'weed' end
    if weed == 0 then return 'none', 'clear' end
    -- The base maps_weed.xml marks the two start states as invisible.
    -- The replacement table includes preventive weeding too. Only schedule
    -- visible weeds that this particular tool can actually change.
    if weed == 1 or weed == 2 then return 'none', 'dormant' end
    local replacement = reader.replacements[weed]
    if replacement ~= nil and replacement ~= weed then return 'needed', 'weed' end
    for _, target in pairs(reader.replacements) do
        if target == weed then return 'done', 'processed' end
    end
    -- Unprocessable weeds are not an invitation to run a different tool.
    return 'blocked', 'stage'
end

local function sprayDemand(reader, state, fruit)
    local lime = reader.kind == 'lime'
    local level = state.sprayLevel
    if lime then level = state.limeLevel end
    if not finite(level) or level < 0 or not finite(state.sprayType) then return 'unknown', 'ground' end
    if level >= reader.maxLevel then return 'done', 'processed' end
    if lime and level > 0 then return 'none', 'notDue' end
    -- An application can satisfy the current stage without reaching the
    -- final fertilizer level. Do not respray until the soil state changes.
    if state.sprayType == reader.sprayType then return 'done', 'stageApplied' end
    if not contains(reader.groundTypes, state.groundType) then return 'blocked', 'stage' end
    if fruit then
        if lime then return 'blocked', 'crop' end
        if not finite(fruit.minHarvestingGrowthState) then return 'unknown', 'cropStage' end
        if state.growthState >= fruit.minHarvestingGrowthState then return 'blocked', 'crop' end
    end
    return 'needed', reader.kind
end

-- Periods delimit fields. Never flatten fractional, malformed or missing
-- required levels into a token that could match a different point state.
local function channelValue(value)
    if value == nil then return '-' end
    if finite(value) and value % 1 == 0 then return value end
    return false
end

-- Capture the state that justified this *particular* point before work.
-- Names survive fruit registry reordering. Ground map values, growth and
-- treatment levels come from the same read that returned "needed".
local function targetToken(reader, x, z, state, fruit, layer, mission)
    local land = g_farmlandManager:getFarmlandIdAtWorldPosition(x, z)
    if not finite(land) or land <= 0 or land % 1 ~= 0 then return end
    local contract = 'F'
    if reader.kind ~= 'sow' then mission = g_missionManager:getMissionAtWorldPosition(x, z) end
    if mission then
        -- A mission's list index or network object id can be reused. Where
        -- no persistent contract identity exists, retain normal live demand
        -- support but do not issue a reusable authorization.
        local id = mission.uniqueId
        if mission.farmId ~= reader.farm or type(id) ~= 'string' or not id:match('^[%w_%-]+$') or
                not mission.type or type(mission.type.name) ~= 'string' or
                not mission.type.name:match('^[%w_%-]+$') then return end
        contract = 'M.' .. mission.type.name .. '.' .. id
    end
    local ground = FieldGroundType.getValueByType(state.groundType)
    if not finite(ground) or ground <= 0 or ground % 1 ~= 0 then return end
    local crop, growth = '-', 0
    if fruit then
        crop, growth = fruit.name, state.growthState
        if type(crop) ~= 'string' or not crop:match('^[%w_]+$') or not finite(growth) then return end
    end
    -- The lightweight plow reader may lack ancillary treatment channels.
    -- Preserve absence explicitly so a later, different reading cannot
    -- accidentally compare equal. The operation's own required layer was
    -- validated by the demand decision above.
    local values = {contract, land, ground, crop, channelValue(growth), channelValue(layer),
        channelValue(state.plowLevel), channelValue(state.limeLevel),
        channelValue(state.sprayLevel), channelValue(state.sprayType)}
    for i = 5, #values do if not values[i] then return end end
    local token = table.concat(values, '.')
    if #token <= 160 then return token end
end

-- The caller also verifies map, job goal, age and position in the original
-- work mask. At a day change the same visible weed or fertilizer level may
-- represent a new treatment cycle, even on an otherwise unchanged field.
function CpFieldDemand:canResumeTarget(savedToken, currentToken, sameEpoch)
    if type(savedToken) ~= 'string' or savedToken == '' or currentToken ~= savedToken then return false end
    if sameEpoch == true then return true end
    return sameEpoch == false and savedToken:sub(1, 2) == 'F.' and
            self.kind ~= 'weeder' and self.kind ~= 'herbicide' and self.kind ~= 'fertilizer' and self.kind ~= 'harvest'
end

-- Always refresh this point. A cached field-centre state cannot certify a
-- local crop, a completed pass, or permission to work a neighbouring tile.
local function pointState(reader, x, z, bits, reported)
    local state = reader.state
    if state then
        state.isValid = false
        local updated = pcall(state.update, state, x, z)
        if updated and (state.isValid == true or state.isValid == 1) and
                finite(state.groundType) and state.groundType > 0 and state.groundType ~= FieldGroundType.NONE and
                (reader.kind == 'plow' or finite(state.fruitTypeIndex)) then return state end
    end
    if reader.readPoint then return reader.readPoint(x, z, bits, reported) end
end

local function planted(ground)
    return ground == FieldGroundType.SOWN or ground == FieldGroundType.PLANTED
            or ground == FieldGroundType.DIRECT_SOWN or ground == FieldGroundType.RIDGE_SOWN
            or ground == FieldGroundType.ROLLER_LINES or ground == FieldGroundType.HARVEST_READY
            or ground == FieldGroundType.HARVEST_READY_OTHER
end

-- The fruit state distinguishes live crop, stubble and withering. The
-- underlying HARVEST_READY soil alone cannot distinguish these cases.
local function cropState(state)
    local index, growth = state.fruitTypeIndex, state.growthState
    if not finite(index) or index % 1 ~= 0 then return nil, 'unknown', 'crop' end
    if index == FruitType.UNKNOWN then
        if planted(state.groundType) or (growth ~= nil and growth ~= 0) then
            return nil, 'unknown', 'cropStage'
        end
        return nil
    end
    if index == FruitType.GRAPE or index == FruitType.OLIVE then return nil, 'blocked', 'crop' end
    local fruit = g_fruitTypeManager:getFruitTypeByIndex(index)
    if not fruit or not finite(growth) or growth <= 0 or growth % 1 ~= 0 then
        return nil, 'unknown', 'cropStage'
    end
    local cut, withered
    if fruit.growthStateToName and fruit.cutStates then
        if not fruit.growthStateToName[growth] then return nil, 'unknown', 'cropStage' end
        -- FruitTypeDesc stores only the true entries in cutStates.
        cut, withered = fruit.cutStates[growth] == true, fruit.witheredState == growth
    else
        cut, withered = fruit:getIsCut(growth), fruit:getIsWithered(growth)
    end
    if type(cut) ~= 'boolean' or type(withered) ~= 'boolean' then return nil, 'unknown', 'cropStage' end
    return fruit, nil, nil, cut, withered
end

local function perennial(state, fruit)
    local index, ground = state.fruitTypeIndex, state.groundType
    return ground == FieldGroundType.GRASS or ground == FieldGroundType.GRASS_CUT or
            index == FruitType.GRASS or index == FruitType.MEADOW or fruit and fruit.regrows
end

-- Plow:processPlowArea delegates the crop change to GIANTS. On authorized
-- field soil the requested result is PLOWED, irrespective of crop stage,
-- sowability, or the periodic-plowing preference. Fruit still belongs to
-- the checkpoint identity so a new planting cannot inherit a touch-up.
local function plowDemand(reader, state)
    if state.groundType == FieldGroundType.PLOWED then return 'done', 'processed' end
    local periodic = reader.periodic and finite(state.plowLevel) and state.plowLevel < reader.periodic
    local why = periodic and 'periodic' or 'unplowed'
    local index, growth = state.fruitTypeIndex, state.growthState
    if index == FruitType.UNKNOWN then
        if planted(state.groundType) or (growth ~= nil and growth ~= 0) then return 'needed', why end
        return 'needed', why, state
    end
    if not finite(index) or not finite(growth) or growth <= 0 or growth % 1 ~= 0 then return 'needed', why end
    if not g_fruitTypeManager or not g_fruitTypeManager.getFruitTypeByIndex then return 'needed', why end
    local ok, fruit = pcall(g_fruitTypeManager.getFruitTypeByIndex,g_fruitTypeManager,index)
    if not ok or not fruit then return 'needed', why end
    reader.lastFruit = fruit.name or index
    return 'needed', why, state, fruit
end

-- This independent check is for ordinary full-field work when the demand
-- reader is unavailable. It cannot grant land access or credit for a pass.
-- Special treatments still need their own reader.
local cropReader
local function cropSafety(x, z, areaType, tool)
    if not tool or not areaType then return nil, 'unknown operation' end
    if areaType == WorkAreaType.PLOW and tool.spec_plow then return true end
    if not (areaType == WorkAreaType.CULTIVATOR and tool.spec_cultivator or
            areaType == WorkAreaType.STONEPICKER and tool.spec_stonePicker) then
        return nil, 'unsupported crop check'
    end
    if not cropReader or cropReader.frame ~= g_updateLoopIndex or cropReader.root ~= g_currentMission.terrainRootNode then
        cropReader = {kind = 'crop', frame = g_updateLoopIndex, root = g_currentMission.terrainRootNode}
        setupPointReader(cropReader)
    end
    local y = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, x, 0, z)
    local onField, bits, reported = FSDensityMapUtil.getFieldDataAtWorldPosition(x, y, z)
    if CpFieldBoundaryGuard.onField(onField) ~= true then return nil, 'field data' end
    local state = pointState(cropReader, x, z, bits, reported)
    if not state then return nil, 'crop data' end
    local fruit, status, detail, cut, withered = cropState(state)
    if status == 'blocked' then return false, detail end
    if status then return nil, detail end
    if perennial(state, fruit) or fruit and not cut and not withered then return false, 'crop' end
    return true
end

function CpFieldDemand.cropSafety(x, z, areaType, tool)
    local ok, safe, reason = pcall(cropSafety, x, z, areaType, tool)
    if ok then return safe, reason end
    return nil, 'crop data'
end

-- A worker can change farms between the more expensive equipment
-- checks. Reuse only this update's identity, never its point permission.
function CpFieldDemand:currentFarm()
    if not g_updateLoopIndex or self.farmFrame ~= g_updateLoopIndex then
        self.liveFarm = CpFieldBoundaryGuard.activeFarm(self.vehicle, self.tool)
        self.farmFrame = g_updateLoopIndex
    end
    return self.liveFarm
end

local function sample(reader, x, z, authorized)
    local kind = reader.kind
    local farm = reader:currentFarm()
    if not farm then return 'unknown', 'farm' end
    if farm ~= reader.farm then return 'blocked', 'farmChanged' end
    if reader.detail then return 'unknown', 'readerChanged' end
    local y = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, x, 0, z)
    local onField, bits, reported = FSDensityMapUtil.getFieldDataAtWorldPosition(x, y, z)
    local on = CpFieldBoundaryGuard.onField(onField)
    if on == false then return 'outside', 'outside' end
    if on ~= true then return 'unknown', 'ground' end
    if authorized ~= true then
        local allowed, why = CpFieldBoundaryGuard.workAccess(
                reader.vehicle, reader.tool, reader.farm, x, z, reader.areaType)
        if allowed == false then return 'blocked', why or 'permission' end
        if allowed ~= true then return 'unknown', why or 'permission' end
    end
    local state = pointState(reader, x, z, bits, reported)
    if not state then return 'unknown', 'state' end
    local ground, index, growth = state.groundType, state.fruitTypeIndex, state.growthState
    reader.lastGround, reader.lastFruit, reader.lastGrowth = ground, index, growth
    if kind == 'plow' then return plowDemand(reader, state) end
    local fruit, status, detail, cut, withered = cropState(state)
    if fruit then reader.lastFruit = fruit.name or index end
    if status then return status, detail end
    if kind == 'weeder' or kind == 'herbicide' then
        if fruit and not cut and not withered and finite(fruit.minHarvestingGrowthState)
                and fruit.minHarvestingGrowthState > 0 and growth >= fruit.minHarvestingGrowthState then
            return 'blocked', 'crop'
        end
        local weed = state.weedState
        if reader.layer then weed = reader.layer(x, y, z) end
        local status, detail = weedDemand(reader, weed)
        return status, detail, state, fruit, weed
    end
    if kind == 'harvest' then
        if not fruit then return 'none', 'clear' end
        if index ~= reader.target then return 'blocked', 'crop' end
        if cut then return 'done', 'processed' end
        if withered or growth < fruit.minHarvestingGrowthState or growth > fruit.maxHarvestingGrowthState then
            return 'blocked', 'stage'
        end
        return 'needed', 'target'
    end
    if kind == 'fertilizer' or kind == 'lime' then
        local status, detail = sprayDemand(reader, state, fruit and not cut and not withered and fruit)
        return status, detail, state, fruit
    end
    if kind == 'roller' then
        if ground == FieldGroundType.ROLLER_LINES or ground == FieldGroundType.ROLLED_SEEDBED then
            if not fruit or growth == 1 then return 'done', 'processed' end
            return 'blocked', 'stage'
        end
        if fruit and growth ~= 1 then return 'blocked', 'stage' end
        if finite(state.rollerLevel) and state.rollerLevel == 0 and contains(reader.groundTypes, ground) then
            return 'done', 'processed'
        end
        if contains(reader.groundTypes, ground) then return 'needed', 'roller', state, fruit end
        return 'none', 'ground'
    end

    -- Soil tools and patch sowing must not overwrite a growing crop, including
    -- harvested perennials that will grow back from the same plants.
    if fruit and kind == 'sow' and index == reader.target and not cut and not withered then
        return 'done', 'target'
    end
    if perennial(state, fruit) then return 'blocked', 'crop' end
    if fruit and not cut and not withered then
        return 'blocked', 'crop'
    end
    if kind == 'cultivator' then
        if reader.isPowerHarrow then
            if ground == FieldGroundType.SEEDBED then return 'done', 'processed' end
            if contains(reader.groundTypes, ground) then return 'needed', 'cultivator', state, fruit end
            return 'none', 'ground'
        elseif reader.isSubsoiler then
            local needsPlow = reader.periodic and finite(state.plowLevel) and state.plowLevel < reader.periodic
            if ground == FieldGroundType.CULTIVATED and not needsPlow then
                return 'done', 'processed'
            end
            if needsPlow or contains(reader.groundTypes, ground) then
                return 'needed', needsPlow and 'periodic' or 'cultivator', state, fruit
            end
            return 'none', 'ground'
        end
        if reader.deep and ground == FieldGroundType.CULTIVATED or
                not reader.deep and (ground == FieldGroundType.STUBBLE_TILLAGE or ground == FieldGroundType.SEEDBED) then
            return 'done', 'processed'
        end
        if contains(reader.groundTypes, ground) then return 'needed', 'cultivator', state, fruit end
        return 'none', 'ground'
    elseif kind == 'stonePicker' then
        local stone = state.stoneLevel
        if reader.layer then stone = reader.layer(x, y, z) end
        if not finite(stone) then return 'unknown', 'stone' end
        if stone < reader.stoneMin or stone > reader.stoneMax then return 'none', 'clear' end
        local bare = sowable(reader, ground)
        if bare == nil then return 'unknown', 'ground' end
        if not bare then return 'blocked', 'stage' end
        return 'needed', 'stone', state, fruit, stone
    elseif kind == 'sow' then
        if not contains(reader.groundTypes, ground) then return 'blocked', 'stage' end
        local mission = g_missionManager:getMissionAtWorldPosition(x, z)
        if mission and mission.type and mission.type.name == 'sow' and mission.fruitType ~= reader.target then
            return 'blocked', 'crop'
        end
        return 'needed', 'target', state, fruit, nil, mission
    end
    return 'unknown', 'unsupported'
end

--- Returns a status and a machine-readable cause. Only "needed" authorizes
--- work. A pending/invalid map update must be sampled again by the caller.
--- The optional third result is a checkpoint token, never proof of success.
--- Pass authorized=true only immediately after the same point and operation
--- were accepted by the work guard. This never bypasses the crop check.
function CpFieldDemand:sample(x, z, authorized, contactOnly)
    if not finite(x) or not finite(z) then return 'unknown', 'position' end
    self.lastGround, self.lastFruit, self.lastGrowth = nil, nil, nil
    local ok, status, detail, state, fruit, layer, mission = pcall(sample, self, x, z, authorized)
    if not ok then
        self.lastError = tostring(status)
        return 'unknown', 'readError'
    end
    if status == 'needed' and state and not contactOnly then
        local valid, token = pcall(targetToken, self, x, z, state, fruit, layer, mission)
        if valid then return status, detail, token end
    end
    return status, detail
end
