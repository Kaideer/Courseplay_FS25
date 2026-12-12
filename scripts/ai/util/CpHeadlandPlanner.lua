--- First-stage estimate. This only measures the equipment, without assuming a field shape.
CpHeadlandPlanner = {}

local function finite(n, fallback)
    if type(n) == 'number' and n > -math.huge and n < math.huge then
        return n
    end
    return fallback
end

local function value(setting, fallback)
    if setting and setting.getValue then
        local v = setting:getValue()
        if type(fallback) == 'number' then
            return finite(v, fallback)
        elseif v ~= nil then
            return v
        end
    end
    return fallback
end

--- The outer pass covers the full width. Only the subsequent passes overlap.
function CpHeadlandPlanner.depthForPasses(rig, count)
    if count <= 0 then return 0 end
    return rig.width * (1 + (count - 1) * (1 - rig.overlap))
end

function CpHeadlandPlanner.passesForDepth(rig, depth)
    local stride = rig.width * (1 - rig.overlap)
    -- Avoid adding a pass for floating-point noise at an exact width boundary.
    local extra = math.ceil((depth - rig.width) / stride - 1e-8)
    return math.min(rig.maxCount or 40, 1 + math.max(0, extra))
end

local function validNode(node)
    return finite(node, 0) > 0 and node == math.floor(node) and entityExists(node)
end

local function localZ(node, reference)
    local _, _, z = localToLocal(node, reference, 0, 0, 0)
    return finite(z, 0)
end

-- Use the longitudinal distance on either side of each joint, so a parked rig at
-- an angle doesn't shrink. Take the envelope instead of adding side-by-side tools.
local function measureEquipment(vehicle, rig)
    local direction = vehicle.getAIDirectionNode and vehicle:getAIDirectionNode() or vehicle.rootNode
    local ready = validNode(direction) and vehicle.getAttachedImplements ~= nil
    local front, rear, first, last = 0, 0, -math.huge, math.huge
    local seen = {}
    local function include(object, parent, parentZ)
        if not object or seen[object] then
            ready = false
            return
        end
        seen[object] = true
        local root = object.rootNode
        local size = object.size or {}
        local length = math.max(0, finite(size.length, 0))
        local z = parentZ
        if validNode(root) then
            local joint = parent and object.getActiveInputAttacherJoint and object:getActiveInputAttacherJoint()
            local hasJoint = joint and validNode(joint.node) and validNode(parent.rootNode)
            if hasJoint then
                z = parentZ + localZ(joint.node, parent.rootNode) - localZ(joint.node, root)
            elseif validNode(direction) then
                z = localZ(root, direction)
            end
            if parent and not hasJoint then ready = false end
            if object.getAIMarkers then
                local left, right, back = WorkWidthUtil.getAIMarkers(object, true)
                if validNode(left) and validNode(right) and validNode(back) then
                    local l, r, b = z + localZ(left, root), z + localZ(right, root), z + localZ(back, root)
                    first, last = math.max(first, l, r, b), math.min(last, l, r, b)
                end
            end
            if hasJoint and object.spec_wheels then
                if not validNode(joint.rootNode) or
                        (joint.rootNode ~= root and not (object.components and object.componentJoints)) then
                    ready = false
                elseif ImplementUtil.isWheeledImplement(object) then
                    local hasAxle = validNode(object.steeringAxleNode)
                    if not hasAxle or not object.getAttacherVehicle then ready = false end
                    local axleZ = hasAxle and z + localZ(object.steeringAxleNode, root) or z
                    rig.towLength = math.max(rig.towLength, -axleZ)
                end
            end
        else
            ready = false
        end
        local centre = z + finite(size.lengthOffset, 0)
        front, rear = math.max(front, centre + length / 2), math.min(rear, centre - length / 2)
        local children = object.getAttachedImplements and object:getAttachedImplements()
        if object.getAttachedImplements and not children then ready = false end
        for _, attached in ipairs(children or {}) do
            include(attached.object, object, z)
        end
    end
    include(vehicle, nil, 0)
    rig.frontMarker = finite(first, 0)
    rig.backMarker = finite(last, 0)
    rig.frontExtent = math.max(front, rig.frontMarker)
    rig.backExtent = math.min(rear, rig.backMarker)
    rig.rigLength = rig.frontExtent - rig.backExtent
    return ready
end

local function estimateDepth(rig, vehicleSettings)
    local radius = math.max(rig.radius, rig.requiredRadius)
    local raise = value(vehicleSettings.raiseImplementLate, false) and rig.backMarker or rig.frontMarker
    local lower = value(vehicleSettings.lowerImplementEarly, false) and rig.frontMarker or rig.backMarker
    -- At each work line one end of the machine can extend beyond the active marker.
    local clearance = math.max(rig.frontExtent - raise, lower - rig.backExtent)
    -- Use the same straightening lengths as the backing turn and forward approach.
    -- A trailing work marker already contributes part of this distance.
    local alignment = (rig.canReverse and 2 or 3) * rig.towLength + lower
    -- Approximate the outer sweep from the radius, half-width and largest
    -- longitudinal overhang. A backing turn can move the arc back into the field.
    local overhang = math.max(rig.frontExtent, -rig.backExtent - rig.towLength, rig.towLength)
    local sweep = math.sqrt((radius + rig.width / 2) ^ 2 + overhang ^ 2)
    local turning = rig.stayOnField and sweep or radius
    if not rig.canReverse then
        turning = turning + math.max(0, -raise)
    end
    return math.max(clearance, alignment, turning)
end

-- Keep validation tied to effective inputs. Hidden manual controls must not
-- invalidate an automatic result. Ignore sub-centimetre physics jitter.
local function signature(rig, settings)
    local mode = value(settings.headlandCornerMode, CpCourseGeneratorSettings.HEADLAND_CORNER_AUTO)
    local autoAngle = value(settings.autoRowAngle, true)
    local parts = {
        string.format('%.3f:%.3f:%.3f:%.3f', rig.width, rig.overlap, rig.radius, rig.requiredRadius),
        string.format('%.2f:%.2f:%.2f:%.2f:%.2f:%.2f', rig.frontExtent, rig.backExtent,
                rig.frontMarker, rig.backMarker, rig.towLength, rig.depth),
        tostring(rig.canReverse), tostring(rig.stayOnField), rig.count, value(settings.fieldMargin, 0),
        tostring(value(settings.bypassIslands, true)), tostring(value(settings.headlandClockwise, true)),
        tostring(value(settings.useBaseLineEdge, false)), tostring(autoAngle), tostring(mode)
    }
    if not autoAngle then
        table.insert(parts, value(settings.manualRowAngleDeg, 0))
    end
    if value(settings.bypassIslands, true) then
        table.insert(parts, value(settings.nIslandHeadlands, 1))
    end
    if mode == CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL then
        table.insert(parts, tostring(value(settings.sharpenCorners, true)))
        table.insert(parts, value(settings.headlandsWithRoundCorners, 0))
    end
    return table.concat(parts, ':')
end

--- Read-only, also used by the settings preview. The server supplies the required
--- radius for the whole attachment tree. Never query GIANTS' server-only tool API here.
function CpHeadlandPlanner.measure(vehicle, settings)
    settings = settings or {}
    local cp = vehicle.getCpSettings and vehicle:getCpSettings() or {}
    local radius = finite(settings.requiredTurningRadius, finite(vehicle.maxTurningRadius, 6))
    if radius <= 0 then radius = 6 end
    local manual = value(settings.turningRadius, radius)
    local countData = settings.numberOfHeadlands and settings.numberOfHeadlands.data
    local rig = {
        width = math.max(0.5, value(settings.workWidth, finite(vehicle.size and vehicle.size.width, 3))),
        overlap = math.max(0, math.min(0.25, value(settings.headlandOverlapPercent, 7) / 100)),
        radius = not value(settings.autoTurningRadius, true) and manual > 0 and manual or radius,
        requiredRadius = radius,
        maxCount = math.min(40, math.max(1, math.floor(finite(countData and countData.max, 40)))),
        towLength = 0,
        stayOnField = value(cp.turnOnField, true)
    }
    local ready = measureEquipment(vehicle, rig)
    rig.canReverse = ready and cp.loopTurnsOnHeadland and cp.allowReversePathfinding
            and AIUtil.canBackAtHeadland(vehicle) or false
    rig.depth = estimateDepth(rig, cp)
    rig.count = CpHeadlandPlanner.passesForDepth(rig, rig.depth)
    rig.signature = signature(rig, settings)
    return rig
end
