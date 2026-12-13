---@class WorkWidthUtil
WorkWidthUtil = {}

local function finite(x)
    return type(x) == 'number' and x > -math.huge and x < math.huge
end

local function valid(node)
    return finite(node) and node > 0 and node % 1 == 0 and (not entityExists or entityExists(node))
end

-- The node list can have holes while an implement is being reconfigured.
-- Never stop at the first missing index or invoke a missing specialization.
function WorkWidthUtil.hasValidWorkArea(object)
    local spec = object and object.spec_workArea
    local areas = type(spec) == 'table' and spec.workAreas
    if type(areas) == 'table' then return areas end
end

function WorkWidthUtil.workAreaIterator(object)
    local areas = WorkWidthUtil.hasValidWorkArea(object) or {}
    local index, area
    return function()
        index, area = next(areas, index)
        return index, area
    end
end

function WorkWidthUtil.hasWorkAreas(object)
    -- Preserve unresolved declarations for the permission guard. An
    -- auxiliary-only tool may still use its native marker protocol.
    for _, area in WorkWidthUtil.workAreaIterator(object) do
        if WorkWidthUtil.mainWorkArea(area) ~= false then return area end
    end
end

-- Unknown operations must remain distinguishable from auxiliary faces
-- which are intentionally excluded from the working width.
function WorkWidthUtil.mainWorkArea(area)
    local kind = type(area) == 'table' and area.type
    if not finite(kind) or kind < 1 or kind % 1 ~= 0 or not WorkAreaType or kind == WorkAreaType.DEFAULT or
            (g_workAreaTypeManager and g_workAreaTypeManager.workAreaTypes and
            not g_workAreaTypeManager.workAreaTypes[kind]) then return nil, 'unknown type' end
    if kind == WorkAreaType.AUXILIARY or kind == WorkAreaType.RIDGEMARKER or
            kind == WorkAreaType.COMBINESWATH or kind == WorkAreaType.COMBINECHOPPER then
        return false, 'auxiliary'
    end
    return true
end

-- Structural only. Lift, ground contact and variable section activity
-- must not remove physical geometry from the rig or the implement list.
function WorkWidthUtil.isValidWorkArea(area)
    return WorkWidthUtil.mainWorkArea(area) == true and valid(area.start) and valid(area.width) and valid(area.height)
end

local function coordinates(node, ref)
    if ref then return localToLocal(node, ref, 0, 0, 0) end
    return getWorldTranslation(node)
end

local function footprint(area, ref)
    if not entityExists or not valid(area.start) or not valid(area.width) or not valid(area.height) or
            (ref and not valid(ref)) then return nil, 'invalid node' end
    local x, y, z = coordinates(area.start, ref)
    local wx, wy, wz = coordinates(area.width, ref)
    local hx, hy, hz = coordinates(area.height, ref)
    local ax, ay, az = wx - x, wy - y, wz - z
    local bx, by, bz = hx - x, hy - y, hz - z
    local det = ax * bz - az * bx
    if not finite(det) or not finite(ay) or not finite(by) then return nil, 'invalid coordinates' end
    if math.abs(det) < 0.001 then
        -- A vertical wing may regain area after unfolding. Only a genuine
        -- zero-area face can be discarded when another bar does the work.
        if det^2 + (ay*bz-az*by)^2 + (ax*by-ay*bx)^2 < 1e-12 then return nil, 'degenerate' end
        return nil, 'unreliable projection'
    end
    return {x=x, z=z, ax=ax, az=az, bx=bx, bz=bz, det=det}
end

--- World coordinates by default, or relative to the given reference node.
function WorkWidthUtil.footprint(area, ref)
    local ok, face, reason = pcall(footprint, area, ref)
    if not ok then return nil, 'node read failed' end
    return face, reason
end

function WorkWidthUtil.sectionEnabled(variable, area)
    if area.sectionIndex == nil then return true end
    if type(variable) ~= 'table' or type(variable.sections) ~= 'table' then return nil end
    local section = variable.sections[area.sectionIndex]
    if type(section) == 'table' then section = section.isActive end
    if type(section) == 'boolean' then return section end
end

-- A nominal width may be requested before CP settings exist. Respect
-- declared sections, leaving material and contact to the live reader.
local function workShape(object, area, reference)
    if WorkWidthUtil.mainWorkArea(area) and WorkWidthUtil.sectionEnabled(object.spec_variableWorkWidth, area) then
        return WorkWidthUtil.footprint(area, reference)
    end
end

local function variableWidths(object)
    local w1, _, hasLeft = object:getVariableWorkWidth(true)
    local w2, _, hasRight = object:getVariableWorkWidth(false)
    if hasLeft and hasRight and finite(w1) and finite(w2) then
        return math.abs(w1), -math.abs(w2)
    end
end

--- Gets the working width and offset calculated from all built-in and attached implements. If an implement has
--- a width or offset configured, it takes precedence over the calculated values.
---
--- Working width can be tricky if there are multiple implements attached. There is no guarantee that all work areas are
--- in the centerline of the vehicle, for instance mowers can be offset on one side. To get the true working width, we must
--- collect distance of the work area edges left and right for all implements and use the maximum left/right values to
--- calculate the width. This also results in an offset, which is the distance between the vehicle's centerline and the
--- middle of the work area.
---
--- Giants has a function ( fieldCourseSettings, implementData = FieldCourseSettings.generate(self.vehicle))
--- which pretty much does what we do here, but it is not able to handle all the implements Courseplay is able to use,
--- like shovels, shields, soil samplers, etc. So first, we check those special ones and then we fall back to the
--- official way of getting the work width using AI markers and side offset provided by the AIImplement functions.
---
---@param object table
---@param referenceNode number the node for calculating the work width, if not supplied, use the object's root node
---@param ignoreObject table ignore this object when calculating the width (as it is being detached, for instance)
---@return number width
---@return number offset
---@return number|nil left
---@return number|nil right
function WorkWidthUtil.getAutomaticWorkWidthAndOffset(object, referenceNode, ignoreObject)
    if not object then return 0, 0 end
    -- when first called for the vehicle, referenceNode is empty, so use the vehicle root node
    referenceNode = referenceNode or object.rootNode
    WorkWidthUtil.debug(object, 'getting working width...')
    -- check if we have a manually configured working width
    local configuredWidth = g_vehicleConfigurations:get(object, 'workingWidth')
    local configuredOffset = g_vehicleConfigurations:get(object, 'toolOffsetX')

    local left, right

    if object.getVariableWorkWidth and
        (not object.spec_variableWorkWidth or object.spec_variableWorkWidth.isActive ~= false) then
        local ok, w1, w2 = pcall(variableWidths, object)
        if ok and w1 and w2 then
            -- GIANTS returns absolute half-widths for both sides. CP uses
            -- signed coordinates. Zero is a valid deactivated half.
            left, right = w1, w2
            local width = left - right
            WorkWidthUtil.debug(object, 'left = %.1f, right = %.1f, setting variable work width of %.1f.',
                    left, right, width)
        end
    end

    if object.spec_dynamicMountAttacher then
        -- A header can be mounted on its own trailer behind the harvester.
        -- Measure any mounted cutter via recursion so its own configs and the
        -- trailer's other attachments are both preserved.
        local spec = object.spec_dynamicMountAttacher
        for k, v in pairs(spec.dynamicMountedObjects or {}) do
            local candidate = type(v) == 'table' and v or (type(k) == 'table' and k or nil)
            if candidate and candidate ~= object and candidate ~= ignoreObject and candidate.spec_cutter then
                WorkWidthUtil.debug(candidate, 'Using mounted cutter on header trailer %s.',
                        CpUtil.getName(object))
                local _, _, thisLeft, thisRight = WorkWidthUtil.getAutomaticWorkWidthAndOffset(candidate, nil, ignoreObject)
                if thisLeft ~= nil and thisRight ~= nil then
                    left = math.max(thisLeft, left or -math.huge)
                    right = math.min(thisRight, right or math.huge)
                end
            end
        end
    end

    --- Work width for soil samplers.
    local soilSamplerSpecName = CpUtil.getSoilSamplerSpecName()
    if not left and object[soilSamplerSpecName] then
        if finite(object[soilSamplerSpecName].samplingRadius) then
            local width = 2 * object[soilSamplerSpecName].samplingRadius / math.sqrt(2)
            left, right = width / 2, -width / 2
            WorkWidthUtil.debug(object, 'using soil sampler width of %.1f (from sampling radius).', width)
        else
            WorkWidthUtil.debug(object, 'soil sampler has no sampling radius, can\'t calculate width')
        end
    end

    --- Work width levelers
    if not left then 
        local width = WorkWidthUtil.getShieldWorkWidth(object)
        if width then 
            left, right = width / 2, -width / 2
        end
    end

    --- Now that we checked all special cases, and none of them had a hit, we still don't have a left/right
    --- value. We can now finally try the official way of getting the work width.
    if not left then
        -- no manual config, check AI markers
        local _
        _, left, right = WorkWidthUtil.getAIMarkerWidth(object)
    end

    if not left then
        if WorkWidthUtil.hasWorkAreas(object) then
            -- no AI markers, check work areas
            left, right = WorkWidthUtil.getWorkAreaWidth(object, referenceNode)
            if not left then
                WorkWidthUtil.debug(object, 'has NO valid work areas')
            end
        else
            WorkWidthUtil.debug(object, 'has NO work areas')
        end
    end

    local implements = object.getAttachedImplements and object:getAttachedImplements()
    if implements then
        -- get width of all implements
        for _, implement in ipairs(implements) do
            if implement.object and implement.object ~= ignoreObject then
                local _, _, thisLeft, thisRight = WorkWidthUtil.getAutomaticWorkWidthAndOffset(implement.object, nil, ignoreObject)
                if thisLeft ~= nil and thisRight ~= nil then
                    left = math.max(thisLeft, left or -math.huge)
                    right = math.min(thisRight, right or math.huge)
                end
            end
        end
    end

    -- left > 0, right < 0. Offset > 0 and offset < 0 when the center line of all work areas are to the left and right,
    -- respectively, of the vehicle.
    local width, offset
    if finite(configuredWidth) and configuredWidth >= 0 then
        width = configuredWidth
        -- for now, assuming offset 0
        left = width / 2
        right = - width / 2
        WorkWidthUtil.debug(object, 'using configured working width of %.1f, resulting left/right is %.1f/%.1f.',
                configuredWidth, left, right)
    elseif left and right then
        width = left - right
        WorkWidthUtil.debug(object, 'working width is %.1f, left %.1f, right %.1f.', width, left, right)
    elseif not width then
        width = 0
        left = nil
        right = nil
        WorkWidthUtil.debug(object, 'could not determine working width')
    end

    if finite(configuredOffset) then
        offset = configuredOffset
        if width == 0 then
            -- some vine tools have no working width but we do have a configured offset. Make sure that
            -- the vehicle will inherit this offset by returning a left, right pair at offset
            left, right = offset, offset
        else
            left = width / 2 + offset
            right = - width / 2 + offset
        end
        WorkWidthUtil.debug(object, 'using configured tool offset of %.1f, resulting left/right is %.1f/%.1f.',
                configuredOffset, left, right)
    elseif width and left and right then
        offset = left - width / 2
        WorkWidthUtil.debug(object, 'calculated tool offset is %.1f.', offset)
    else
        offset = 0
        WorkWidthUtil.debug(object, 'could not determine offset, using 0')
    end

    return width, offset, left, right
end

---@param object table
function WorkWidthUtil.getWorkAreaWidth(object, referenceNode)
    referenceNode = referenceNode or object.rootNode
    if not valid(referenceNode) then return end
    local left, right = -math.huge, math.huge
    for _, area in WorkWidthUtil.workAreaIterator(object) do
        local a = workShape(object, area, referenceNode)
        if a then
            -- Swapped or angled edges are common. Include the implicit
            -- fourth corner when calculating both width and side offset.
            left = math.max(left, a.x + math.max(0,a.ax) + math.max(0,a.bx))
            right = math.min(right, a.x + math.min(0,a.ax) + math.min(0,a.bx))
        end
    end
    if left > right then return left, right end
end

local function nativeMarkers(object)
    if not object or not object.getAIMarkers then return end
    local ok, left, right, back, _, width = pcall(object.getAIMarkers, object)
    if not ok or not valid(left) or not valid(right) then return end
    return left, right, valid(back) and back or nil, width
end

local function markerWidth(object)
    local left, right, _, width = nativeMarkers(object)
    if not left then return end
    if object.updateAIMarkerWidth and pcall(object.updateAIMarkerWidth, object) then
        left, right, _, width = nativeMarkers(object)
        if not left then return end
    end
    local offset
    -- GIANTS reports a negative side offset to the left. Keep its nominal
    -- width and offset whenever supplied, even in a rotated transport pose.
    if object.getAIImplementSideOffset then
        local ok, side = pcall(object.getAIImplementSideOffset, object)
        if ok and finite(side) then offset = -side end
    end
    if not finite(width) or width <= 0 or not finite(offset) then
        if not valid(object.rootNode) then return end
        local x = localToLocal(left, object.rootNode, 0, 0, 0)
        local u = localToLocal(right, object.rootNode, 0, 0, 0)
        if not finite(x) or not finite(u) then return end
        if not finite(width) or width <= 0 then
            width = math.abs(x-u)
            if width < 0.001 then return end
        end
        if not finite(offset) then offset = (x+u)/2 end
    end
    return width, offset + width/2, offset - width/2
end

function WorkWidthUtil.getAIMarkerWidth(object)
    local ok, width, left, right = pcall(markerWidth, object)
    if ok and width then
        WorkWidthUtil.debug(object, 'aiMarkers: left=%.2f, right=%.2f (width %.2f, sideOffset %.2f)',
                left, right, width, (left+right)/2)
        return width, left, right
    end
end

--- Keep native marker order, including the inverted markers of reversible
--- plows and the coincident front markers of specialist attachments.
function WorkWidthUtil.getAIMarkers(object, suppressLog)
    if not object or not valid(object.rootNode) then return end
    local left, right, back = nativeMarkers(object)
    if left and right and back then return left, right, back end
    left, right, back = WorkWidthUtil.getAIMarkersFromWorkAreas(object, suppressLog)
    if left and right and back then return left, right, back end
    if Markers and object.size and (object.spec_leveler or
            g_vehicleConfigurations and g_vehicleConfigurations:get(object, 'useVehicleSizeForMarkers')) then
        local okFront, front = pcall(Markers.getFrontMarkerNode, object)
        local okBack, rear = pcall(Markers.getBackMarkerNode, object)
        if okFront and okBack and valid(front) and valid(rear) then return front, front, rear end
    end
    if not suppressLog then WorkWidthUtil.debug(object, 'No usable markers or work areas') end
end

--- Use actual nodes across the selected bars. Taking just the first
--- section shifts a split tool's apparent center by half a section.
function WorkWidthUtil.getAIMarkersFromWorkAreas(object, suppressLog)
    if not object or not valid(object.rootNode) then return end
    local left, right, back
    local lx, lz, rx, rz, bz = -math.huge, -math.huge, math.huge, -math.huge, math.huge
    local function consider(node, x, z)
        if x > lx or x == lx and z > lz then left, lx, lz = node, x, z end
        if x < rx or x == rx and z > rz then right, rx, rz = node, x, z end
        if z < bz then back, bz = node, z end
    end
    for _, area in WorkWidthUtil.workAreaIterator(object) do
        local a = workShape(object, area, object.rootNode)
        if a then
            consider(area.start, a.x, a.z)
            consider(area.width, a.x + a.ax, a.z + a.az)
            consider(area.height, a.x + a.bx, a.z + a.bz)
        end
    end
    if left and right and back and lx - rx > 0.001 then
        if not suppressLog then WorkWidthUtil.debug(object, 'Using AI markers from working sections') end
        return left, right, back
    end
end

---@param object table
function WorkWidthUtil.getShieldWorkWidth(object)
    if object.spec_leveler and object.spec_leveler.nodes and object.spec_leveler.nodes[1] then
        local width = object.spec_leveler.nodes[1].width
        if not finite(width) then return end
        WorkWidthUtil.debug(object, 'is a shield with width: %.1f', width)
        return width
    end
end

---@param object table
function WorkWidthUtil.getShovelWorkWidth(object)
    if object.spec_shovel and object.spec_shovel.shovelNodes and object.spec_shovel.shovelNodes[1] then
        local width = object.spec_shovel.shovelNodes[1].width
        WorkWidthUtil.debug(object, 'is a shovel with width: %.1f', width)
        return width
    end
end

--- Shows the current work width selected with the tool offsets applied.
---@param vehicle table
---@param workWidth number
---@param offsX number
---@param offsZ number
function WorkWidthUtil.showWorkWidth(vehicle, workWidth, offsX, offsZ)
    local firstObject = AIUtil.getFirstAttachedImplement(vehicle, true)
    local lastObject = AIUtil.getLastAttachedImplement(vehicle, true)

    local function show(object, workWidth, offsX, offsZ)
        if not object or not valid(object.rootNode) then
            return
        end
        local f, b = 0, 0
        local aiLeftMarker, _, aiBackMarker = WorkWidthUtil.getAIMarkers(object, true)
        if aiLeftMarker and aiBackMarker then
            _, _, b = localToLocal(aiBackMarker, object.rootNode, 0, 0, 0)
            _, _, f = localToLocal(aiLeftMarker, object.rootNode, 0, 0, 0)
        end

        local left = (workWidth * 0.5) + offsX
        local right = (workWidth * -0.5) + offsX

        local p1x, p1y, p1z = localToWorld(object.rootNode, left, 1.6, b - offsZ)
        local p2x, p2y, p2z = localToWorld(object.rootNode, right, 1.6, b - offsZ)
        local p3x, p3y, p3z = localToWorld(object.rootNode, right, 1.6, f - offsZ)
        local p4x, p4y, p4z = localToWorld(object.rootNode, left, 1.6, f - offsZ)

        --   cpDebug:drawPoint(p1x, p1y, p1z, 1, 1, 0)
        -- cpDebug:drawPoint(p2x, p2y, p2z, 1, 1, 0)
        -- cpDebug:drawPoint(p3x, p3y, p3z, 1, 1, 0)
        -- cpDebug:drawPoint(p4x, p4y, p4z, 1, 1, 0)


        DebugUtil.drawDebugLine(p1x, p1y, p1z, p2x, p2y, p2z, 1, 0, 0)
        DebugUtil.drawDebugLine(p2x, p2y, p2z, p3x, p3y, p3z, 1, 0, 0)
        DebugUtil.drawDebugLine(p3x, p3y, p3z, p4x, p4y, p4z, 1, 0, 0)
        DebugUtil.drawDebugLine(p4x, p4y, p4z, p1x, p1y, p1z, 1, 0, 0)
    end
    show(firstObject, workWidth, offsX, offsZ)
    if firstObject ~= lastObject then
        show(lastObject, workWidth, offsX, offsZ)
    end
end

---@param implement table
function WorkWidthUtil.debug(implement, ...)
    CpUtil.debugImplement(CpDebug.DBG_IMPLEMENTS, implement, ...)
end
