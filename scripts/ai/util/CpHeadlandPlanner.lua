--- First-stage estimate. This only measures the equipment, without assuming a field shape.
CpHeadlandPlanner = {}

local function finite(n, fallback)
    if type(n) == 'number' and n > -math.huge and n < math.huge then
        return n
    end
    return fallback
end

local function zeroNoise(n)
    return math.abs(n) < 1e-4 and 0 or n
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

local function localZ(node, reference, lx, ly, lz)
    local _, _, z = localToLocal(node, reference, lx or 0, ly or 0, lz or 0)
    return finite(z, 0)
end

local function forwardSign(node, reference)
    if not validNode(node) or not validNode(reference) or not localDirectionToLocal then return 1 end
    local _, _, dz = localDirectionToLocal(node, reference, 0, 0, 1)
    return finite(dz, 1) < 0 and -1 or 1
end

-- Project a vehicle/rigid-module bounding box directly into the AI direction node's
-- longitudinal (+Z) axis so 0-deg, 180-deg reverse-drive and 90-deg side-driving
-- modular carriers all report exact forward/rear extents without swapping length and width.
local function projectedBoundsZ(root, reference, size)
    local length = math.max(0, finite(size and size.length, 0))
    local width = math.max(0, finite(size and size.width, 0))
    local ox = finite(size and size.widthOffset, 0)
    local oz = finite(size and size.lengthOffset, 0)
    local zMin, zMax = math.huge, -math.huge
    for sx = -1, 1, 2 do
        for sz = -1, 1, 2 do
            local z = localZ(root, reference, ox + sx * width / 2, 0, oz + sz * length / 2)
            if z < zMin then zMin = z end
            if z > zMax then zMax = z end
        end
    end
    return zMax, zMin
end

-- Use the longitudinal distance on either side of each articulated joint so a parked
-- towed trailer at an angle doesn't shrink, while rigid carriers/modules project
-- directly into direction (+Z) for exact 0/90/180-deg compatibility.
local function measureEquipment(vehicle, rig)
    local direction = vehicle.getAIDirectionNode and vehicle:getAIDirectionNode() or vehicle.rootNode
    local ready = validNode(direction) and vehicle.getAttachedImplements ~= nil
    local front, rear, first, last = 0, 0, -math.huge, math.huge
    local seen = {}
    -- A partially attached mod can still contribute dimensions to the
    -- estimate. Do not enable the reverse driver on an unreadable joint.
    local function inspect(method, object)
        if not method then return end
        local ok, result = pcall(method, object)
        if ok then return result end
        ready = false
    end
    local function include(object, parent, parentZ, parentArticulated, parentSign)
        if type(object) ~= 'table' or seen[object] then
            ready = false
            return
        end
        seen[object] = true
        local root = object.rootNode
        local size = object.size or {}
        local length = math.max(0, finite(size.length, 0))
        local z = parentZ
        local articulated = parentArticulated == true
        local objSign = parentSign or 1
        if validNode(root) then
            local joint = parent and inspect(object.getActiveInputAttacherJoint, object)
            local hasJoint = type(joint) == 'table' and validNode(joint.node) and validNode(parent.rootNode)
            if parent and not hasJoint then ready = false end
            local isWheeled = hasJoint and object.spec_wheels and inspect(ImplementUtil.isWheeledImplement, object) == true
            if isWheeled then
                articulated = true
                if not validNode(joint.rootNode) or
                        (joint.rootNode ~= root and not (object.components and object.componentJoints)) then
                    ready = false
                end
            end
            if articulated and hasJoint then
                local jointZ
                if not parentArticulated and validNode(direction) then
                    jointZ = localZ(joint.node, direction)
                else
                    jointZ = parentZ + parentSign * localZ(joint.node, parent.rootNode)
                end
                -- Infer trailer axis sign from joint->axle (or joint->root) so a trailer
                -- behind its hitch extends in the negative direction even if parked bent.
                local axleNode = validNode(object.steeringAxleNode) and object.steeringAxleNode or nil
                local refVecZ = axleNode and (localZ(axleNode, root) - localZ(joint.node, root)) or -localZ(joint.node, root)
                if math.abs(refVecZ) > 0.05 then
                    objSign = refVecZ < 0 and 1 or -1
                elseif validNode(direction) then
                    objSign = forwardSign(root, direction)
                end
                z = jointZ - objSign * localZ(joint.node, root)
                if isWheeled then
                    if not axleNode or not object.getAttacherVehicle then ready = false end
                    local axleZ = axleNode and (z + objSign * localZ(axleNode, root)) or z
                    rig.towLength = math.max(rig.towLength, -axleZ)
                end
                if object.getAIMarkers or WorkWidthUtil.hasWorkAreas(object) then
                    local ok, left, right, back = pcall(WorkWidthUtil.getAIMarkers, object, true)
                    if ok and validNode(left) and validNode(right) and validNode(back) then
                        local l = z + objSign * localZ(left, root)
                        local r = z + objSign * localZ(right, root)
                        local b = z + objSign * localZ(back, root)
                        first, last = math.max(first, l, r, b), math.min(last, l, r, b)
                    end
                end
                local centre = z + objSign * finite(size.lengthOffset, 0)
                front, rear = math.max(front, centre + length / 2), math.min(rear, centre - length / 2)
            elseif validNode(direction) then
                z = localZ(root, direction)
                objSign = forwardSign(root, direction)
                if object.getAIMarkers or WorkWidthUtil.hasWorkAreas(object) then
                    local ok, left, right, back = pcall(WorkWidthUtil.getAIMarkers, object, true)
                    if ok and validNode(left) and validNode(right) and validNode(back) then
                        local l = localZ(left, direction)
                        local r = localZ(right, direction)
                        local b = localZ(back, direction)
                        first, last = math.max(first, l, r, b), math.min(last, l, r, b)
                    end
                end
                local fz, rz = projectedBoundsZ(root, direction, size)
                front, rear = math.max(front, fz), math.min(rear, rz)
            else
                local centre = z + objSign * finite(size.lengthOffset, 0)
                front, rear = math.max(front, centre + length / 2), math.min(rear, centre - length / 2)
            end
        else
            ready = false
            local centre = z + objSign * finite(size.lengthOffset, 0)
            front, rear = math.max(front, centre + length / 2), math.min(rear, centre - length / 2)
        end
        local children = inspect(object.getAttachedImplements, object)
        if type(children) == 'table' then
            for index, attached in pairs(children) do
                if type(index) == 'number' then
                    include(type(attached) == 'table' and attached.object, object, z, articulated, objSign)
                end
            end
        elseif children ~= nil or object.spec_attacherJoints then
            ready = false
        end
    end
    include(vehicle, nil, 0, false, 1)
    rig.frontMarker = finite(first, 0)
    rig.backMarker = finite(last, 0)
    rig.frontExtent = math.max(front, rig.frontMarker)
    rig.backExtent = math.min(rear, rig.backMarker)
    rig.rigLength = rig.frontExtent - rig.backExtent
    return ready
end

local function estimateDepth(rig, vehicleSettings)
    local radius = math.max(rig.radius, rig.requiredRadius)
    local raise = CpVehicleSettings.raiseLate(vehicleSettings) and rig.backMarker or rig.frontMarker
    local lower = (CpVehicleSettings.isSmartLower(vehicleSettings) or CpVehicleSettings.lowerEarly(vehicleSettings))
            and rig.frontMarker or rig.backMarker
    -- At each work line one end of the machine can extend beyond the active marker.
    local clearance = math.max(rig.frontExtent - raise, lower - rig.backExtent)
    -- Use the same straightening lengths as the backing turn and forward approach.
    -- A trailing work marker already contributes part of this distance.
    local alignment = (rig.canReverse and 2 or 3) * rig.towLength + lower
    -- Approximate the outer sweep from the radius, half-width and largest
    -- longitudinal overhang. A backing turn can move the arc back into the field.
    local overhang = math.max(rig.frontExtent, -rig.backExtent - rig.towLength, rig.towLength)
    local sweep = math.sqrt((radius + rig.width / 2 + math.abs(rig.toolOffsetX or 0)) ^ 2 + overhang ^ 2)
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
        tostring(rig.canReverse), rig.boundaryMode, rig.toolOffsetX, rig.count, rig.margin,
        tostring(value(settings.bypassIslands, true)), tostring(value(settings.headlandClockwise, false)),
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
    local mode = CpVehicleSettings.getTurnBoundaryMode(cp)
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
        boundaryMode = mode,
        margin = zeroNoise(value(settings.fieldMargin, 0)),
        toolOffsetX = zeroNoise(value(cp.toolOffsetX, 0)),
        stayOnField = mode ~= 'outside'
    }
    local ready = measureEquipment(vehicle, rig)
    rig.canReverse = false
    if ready and cp.loopTurnsOnHeadland and cp.allowReversePathfinding then
        local ok, canBack = pcall(AIUtil.canBackAtHeadland, vehicle)
        rig.canReverse = ok and canBack == true
    end
    rig.depth = estimateDepth(rig, cp)
    rig.count = CpHeadlandPlanner.passesForDepth(rig, rig.depth)
    rig.signature = signature(rig, settings)
    return rig
end
