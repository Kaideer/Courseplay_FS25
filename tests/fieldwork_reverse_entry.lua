-- Lua 5.1, run from the repository root.
-- Regression tests for reverse smart-entry control:
--   1. FieldWorkerProximityController must not zero unthrottled 1.0 km/h crawl speeds
--      (which caused smart-entry final reversing to stall dead at remaining ~0.49 m).
--   2. HeadlandCornerTurnManeuver smart-entry tracking tail must exceed PPC adapted
--      lookahead + wpDistance + brakeMargin (and account for reverser nodes on both
--      towed and mounted/articulated rigs) without ever relaxing legs.finish,
--      CpHeadlandTurnCheck, CpRigSweep, or CpFieldMotionGuard boundary/obstacle limits.
--   3. Unified rear boundary safety margin between CpSmartTurnEntry.select and live
--      CpFieldWorkRecovery:monitor + CpFieldMotionGuard:update (including boundary
--      bisection refinement and rear-boundary tracking sway), preserving strict 1.9 m /
--      2.2 m protection for stationary, moving, unknown, and proximity-sensor contacts.
local function noop() end
local function yes() return true end
local function no() return false end
local function near(a, b, eps) return math.abs(a - b) <= (eps or 1e-4) end
local function setting(value) return {getValue = function() return value end} end

local count = 0
local function test(name, fn)
    local ok, err = pcall(fn)
    assert(ok, name .. ': ' .. tostring(err))
    count = count + 1
end

-- Exact 2D rigid transforms in FS25 right-handed X/Z coordinates:
-- yaw = 0 -> +Z, yaw = pi/2 -> +X, local +Z = (sin yaw, cos yaw), local +X (left) = (cos yaw, -sin yaw).
local function makeNode(x, z, yaw, name)
    return {x = x or 0, y = 0, z = z or 0, yaw = yaw or 0, name = name or 'node'}
end
function getName(n) return type(n) == 'table' and n.name or tostring(n) end
function getWorldTranslation(n) return n.x, n.y or 0, n.z end
function setTranslation(n, x, y, z) n.x, n.y, n.z = x, y or 0, z end
function getRotation(n) return 0, n.yaw or 0, 0 end
function getWorldRotation(n) return 0, n.yaw or 0, 0 end
function setRotation(n, _, yRot, _) n.yaw = yRot or 0 end
function entityExists(n) return n ~= nil and n ~= 0 end
function createTransformGroup(name) return makeNode(0, 0, 0, name) end
function link() end
function unlink() end
function delete() end
function localToWorld(n, lx, ly, lz)
    local s, c = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
    return n.x + lx * c + lz * s, (n.y or 0) + (ly or 0), n.z - lx * s + lz * c
end
function worldToLocal(n, wx, wy, wz)
    local rx, rz = wx - n.x, wz - n.z
    local s, c = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
    return rx * c - rz * s, (wy or 0) - (n.y or 0), rx * s + rz * c
end
function localToLocal(a, b, lx, ly, lz)
    local wx, wy, wz = localToWorld(a, lx or 0, ly or 0, lz or 0)
    return worldToLocal(b, wx, wy, wz)
end
function localDirectionToWorld(n, dx, dy, dz)
    local s, c = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
    return dx * c + dz * s, dy or 0, -dx * s + dz * c
end
function localDirectionToLocal(a, b, dx, dy, dz)
    local wx, wy, wz = localDirectionToWorld(a, dx, dy, dz)
    local s, c = math.sin(b.yaw or 0), math.cos(b.yaw or 0)
    return wx * c - wz * s, wy, wx * s + wz * c
end
function getTerrainHeightAtWorldPos() return 0 end
function getTerrainNormalAtWorldPos() return 0, 1, 0 end
function raycastClosest(x, y, z, a, b, c, d, fn, owner) owner.surface = 'ground' end

MathUtil = {
    getPointPointDistance = function(x1, z1, x2, z2)
        return math.sqrt((x2 - x1) ^ 2 + (z2 - z1) ^ 2)
    end,
    vector2Length = function(x, z) return math.sqrt(x * x + z * z) end,
    vector2Normalize = function(x, z)
        local l = math.sqrt(x * x + z * z)
        if l < 1e-9 then return 0, 0 end
        return x / l, z / l
    end,
    getYRotationFromDirection = function(dx, dz) return math.atan2(dx, dz) end,
    getDirectionFromYRotation = function(yRot) return math.sin(yRot), math.cos(yRot) end
}
table.clone = function(t)
    local copy = {}
    for k, v in pairs(t) do copy[k] = v end
    return copy
end

dofile('scripts/CpObject.lua')
dofile('scripts/util/CpMathUtil.lua')
dofile('scripts/util/MovingAverage.lua')

CpDebug = {isChannelActive = no}
CpUtil = {
    debugVehicle = noop,
    infoVehicle = noop,
    getCurrentVehicle = noop,
    createNode = function(name, x, z, yaw, parent)
        if parent then
            local wx, _, wz = localToWorld(parent, x or 0, 0, z or 0)
            return makeNode(wx, wz, (parent.yaw or 0) + (yaw or 0), name)
        end
        return makeNode(x or 0, z or 0, yaw or 0, name)
    end,
    destroyNode = noop,
    getName = function(v) return v and v.name or 'vehicle' end
}
Logger = CpObject()
Logger.level = {debug = 1}
function Logger:init() end
function Logger:debug() end
function Logger:debugSparse() end
VehicleStateChange = {AI_START_LINE = 1, AI_END_LINE = 2}
AIDriveStrategyVineFieldWorkCourse = CpObject()
CpTemporaryObject = CpObject()
function CpTemporaryObject:init(default) self.default, self.val = default, default end
function CpTemporaryObject:set(v) self.val = v end
function CpTemporaryObject:get() return self.val end
function CpTemporaryObject:reset() self.val = self.default end
CpSlowChangingObject = CpObject()
function CpSlowChangingObject:init(v) self.val = v or 0 end
function CpSlowChangingObject:set(v) self.val = v end
function CpSlowChangingObject:get() return self.val end

g_time, g_updateLoopIndex = 0, 1
g_currentMission = {
    terrainRootNode = 1,
    terrainSize = 2048,
    accessHandler = {canFarmAccessOtherId = yes},
    vehicleSystem = {vehicles = {}}
}
g_farmlandManager = {getFarmlandIdAtWorldPosition = function() return 1 end, getFarmlandOwner = function() return 1 end}
local fieldMinX, fieldMaxX, cropEdgeX = -1000, 1000, -1000
CpFieldUtil = {
    getFieldIdAtWorldPosition = function() return 41 end,
    isOnField = function(x) return x >= fieldMinX and x <= fieldMaxX end
}
CollisionFlag = {TERRAIN = 1, WATER = 2, ROAD = 4}
FruitType = {UNKNOWN = 0, GRASS = 1, MEADOW = 2}
g_fruitTypeManager = {getFruitTypeByIndex = function() return {cutStates = {[4] = true}} end}
Gear = {Forward = 1, Backward = 2}
CourseGenerator = {
    Headland = {boundaryIdPrefix = 'F'}
}
dofile('scripts/courseGenerator/WaypointAttributes.lua')

FSDensityMapUtil = {
    getFieldDataAtWorldPosition = function(x) return x >= fieldMinX and x <= fieldMaxX end,
    getFruitTypeIndexAtWorldPos = function(x)
        if x < cropEdgeX then return 7, 2 end
        return 0, 0
    end
}

CpVehicleSettings = {
    isSmartLower = yes,
    isSmartRaise = no,
    lowerEarly = yes,
    raiseLate = no,
    getTurnBoundaryMode = function() return 'smart' end
}
Markers = {refreshMarkerNodes = noop}
VariableWorkWidth, AIDriveStrategyFieldCourse, Utils = {}, {}, {overwrittenFunction = noop}
PathfinderUtil = {
    getNodePositionAndDirection = function(n, lx, lz)
        local x, _, z = localToWorld(n, lx or 0, 0, lz or 0)
        return x, z, n.yaw
    end
}
ImplementUtil = {
    getDistanceToImplementNode = function(refNode, tool, node)
        local _, _, dz = localToLocal(node, refNode, 0, 0, 0)
        return dz
    end
}
AIUtil = {
    canBackStraight = yes,
    canBackAtHeadland = yes,
    canReverse = yes,
    isStopped = function(v) return math.abs(v.lastSpeedReal or 0) < 0.0001 end,
    isReversing = function(v) return (v.reversingGear == true) and math.abs(v.lastSpeedReal or 0) > 0.00001 end,
    getTurningRadius = function(v) return v.turningRadius or v.maxTurningRadius or 6 end,
    getSteeringParameters = function(v) return v.reversingTool, v.steeringLength or 0 end,
    getFirstReversingImplementWithWheels = function(v) return v.reversingTool end,
    getReverserNode = function(v, tool)
        if v.toolReverserNode then return v.toolReverserNode, 'AIVehicleUtil.AIToolReverserDirectionNode()' end
        local imp = tool or v.reversingTool
        if imp and imp.steeringAxleNode then return imp.steeringAxleNode, 'implement steering axle node' end
        if v.getAIReverserNode and v:getAIReverserNode() then return v:getAIReverserNode(), 'AIReverserNode' end
        return nil, 'none'
    end,
    hasChainedAttachments = no
}
WorkWidthUtil = {
    getAIMarkers = function(obj)
        if obj.leftMarker then return obj.leftMarker, obj.rightMarker, obj.backMarker end
        return nil
    end
}
AIVehicleUtil = {
    getAIToolReverserDirectionNode = function(v) return v.toolReverserNode end
}
WorkEndHandler = CpObject()
function WorkEndHandler:init() end
function WorkEndHandler:allRaised() return true end
PathfinderController = CpObject()
function PathfinderController:init() end
function PathfinderController:registerListeners() end
function PathfinderController:cancel() end
function PathfinderController:update() end
ProximityController = CpObject()
function ProximityController:init() self.lastContact = nil end
function ProximityController:registerBlockingObjectListener() end
function ProximityController:unregisterBlockingObjectListener() end
function ProximityController:getDriveData(maxSpeed) return nil, nil, nil, maxSpeed end

dofile('scripts/Waypoint.lua')
dofile('scripts/Course.lua')
dofile('scripts/ai/PurePursuitController.lua')
dofile('scripts/ai/FieldWorkerProximityController.lua')
dofile('scripts/courseGenerator/CpDemandPlanner.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
-- Override CpRigSweep init/pose/checkPose before subclassing HeadlandTurnCheck.
function CpRigSweep:init(vehicle, stayOnField)
    self.vehicle = vehicle
    self.stayOnField = stayOnField == true
    self.geometry = vehicle.geometry
    self.available = true
    self.samples = 0
    self.boundary = self.stayOnField and vehicle.boundary or nil
    self.constraints = {vehicleData = {getTowedImplement = function() return vehicle.reversingTool end}}
end
function CpRigSweep:reset() self.samples = 0 end
function CpRigSweep:currentPose()
    local n = self.vehicle:getAIDirectionNode()
    local t = CpMathUtil.angleFromGame(n.yaw)
    local tTrailer = self.vehicle.trailerYaw and CpMathUtil.angleFromGame(self.vehicle.trailerYaw) or t
    return {x = n.x, y = -n.z, t = t, tTrailer = self.geometry.tool and tTrailer or nil}
end
function CpRigSweep:checkPose(pose, returning)
    if self.vehicle.obstacleCheck then
        local ok, hit = self.vehicle.obstacleCheck(pose)
        if not ok then return false, hit end
    end
    if self.boundary and not returning then
        return self.boundary:checkPose(pose)
    end
    return true
end
dofile('scripts/ai/util/CpFieldBoundaryGuard.lua')
dofile('scripts/ai/util/CpFieldMotionGuard.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
dofile('scripts/ai/turns/TurnManeuver.lua')
dofile('scripts/ai/turns/HeadlandTurnCheck.lua')
dofile('scripts/ai/turns/WorkStartHandler.lua')
dofile('scripts/ai/turns/AITurn.lua')
dofile('scripts/ai/strategies/CpFieldWorkRecovery.lua')
dofile('scripts/ai/strategies/AIDriveStrategyCourse.lua')
dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')

--------------------------------------------------------------------------------
-- 1. FieldWorkerProximityController speed preservation vs convoy throttling
--------------------------------------------------------------------------------
test('solo vehicle preserves 1.0 km/h and sub-1 km/h precision crawl speeds', function()
    g_currentMission.vehicleSystem.vehicles = {}
    local dir = makeNode(0, 0, math.pi / 2, 'tractor')
    local mainCourse = Course(nil, {makeNode(0, 0, math.pi / 2), makeNode(20, 0, math.pi / 2)}, false)
    local vehicle = {
        name = 'solo',
        getFieldWorkCourse = function() return mainCourse end,
        getAIDirectionNode = function() return dir end,
        lastSpeedReal = 0
    }
    g_currentMission.vehicleSystem.vehicles = {vehicle}
    local fpc = FieldWorkerProximityController(vehicle, 9)
    assert(near(fpc:getMaxSpeed(40, 1.0), 1.0), '1.0 km/h must not be zeroed when solo')
    assert(near(fpc:getMaxSpeed(40, 0.75), 0.75), 'sub-1 km/h crawl must not be zeroed when solo')
    assert(near(fpc:getMaxSpeed(40, 4.0), 4.0))
    assert(fpc:getMaxSpeed(40, 0) == 0)
end)

test('convoy slowdown still throttles and snaps sub-1 km/h to 0, then recovers cleanly', function()
    local mainCourse = Course(nil, {makeNode(0, 0, math.pi / 2), makeNode(50, 0, math.pi / 2)}, false)
    mainCourse:setName('field41')
    local leadDir = makeNode(0, 0, math.pi / 2, 'lead')
    local followDir = makeNode(0, 0, math.pi / 2, 'follow')
    local otherDist = 25
    local leader = {
        name = 'leader',
        getFieldWorkCourse = function() return mainCourse end,
        getAIDirectionNode = function() return leadDir end,
        getIsCpFieldWorkActive = yes,
        getCpSettings = function() return {convoyDistance = setting(40)} end,
        getCpDriveStrategy = function()
            return {isDone = no, getFieldWorkProximity = function() return otherDist end}
        end
    }
    local follower = {
        name = 'follower',
        getFieldWorkCourse = function() return mainCourse end,
        getAIDirectionNode = function() return followDir end,
        getIsCpFieldWorkActive = yes,
        lastSpeedReal = 0
    }
    g_currentMission.vehicleSystem.vehicles = {leader, follower}
    local fpc = FieldWorkerProximityController(follower, 9)

    -- Active convoy slowdown: at 22 m (< 40 m limit, > 20 m stop threshold), factor = 0.1 -> 10 * 0.1 = 1.0, 5 * 0.1 = 0.5 -> 0
    otherDist = 22
    assert(fpc:getMaxSpeed(40, 5.0) == 0, 'convoy-throttled sub-1 km/h speed must snap to 0')
    assert(near(fpc:getMaxSpeed(40, 15.0), 1.5), 'convoy-throttled speed >= 1 km/h must be kept')

    -- Push non-binary factors through MovingAverage(10) to exercise floating-point drift,
    -- then clear the convoy and ensure 1.0 km/h recovers cleanly without sticking at 0.
    for _, d in ipairs({27, 23, 29, 31, 21, 33, 26, 24, 28, 22}) do
        otherDist = d
        fpc:getMaxSpeed(40, 10.0)
    end
    otherDist = math.huge
    for _ = 1, 10 do
        fpc:getMaxSpeed(40, 10.0)
    end
    assert(near(fpc:getMaxSpeed(40, 1.0), 1.0), 'post-convoy MovingAverage drift must not zero 1.0 km/h')
    g_currentMission.vehicleSystem.vehicles = {}
end)

--------------------------------------------------------------------------------
-- 2. TurnManeuver tracking tail & reverserOffset across all rig configurations
--------------------------------------------------------------------------------
local function makeTurnFixture(cfg)
    local yaw = cfg.yaw or (math.pi / 2)
    local dx, dz = math.sin(yaw), math.cos(yaw)
    local fullX = cfg.fullX or 10
    local fullZ = cfg.fullZ or 0
    local pullDist = cfg.pullDist or 18
    local pullX, pullZ = fullX + pullDist * dx, fullZ + pullDist * dz
    local tractorNode = makeNode(pullX, pullZ, yaw, 'tractor')
    local reverserNode
    if cfg.reverseOffset and cfg.reverseOffset > 0 then
        local rx, _, rz = localToWorld(tractorNode, 0, 0, -cfg.reverseOffset)
        reverserNode = makeNode(rx, rz, yaw, 'reverser')
    end
    local tool
    if cfg.towed then
        tool = {
            name = cfg.name or 'towed',
            rootNode = makeNode(pullX - (cfg.steeringLength or 5) * dx, pullZ - (cfg.steeringLength or 5) * dz, yaw, 'toolRoot'),
            steeringAxleNode = (not cfg.useAIToolReverser) and reverserNode or nil
        }
    end
    local vehicle = {
        name = cfg.name or 'rig',
        maxTurningRadius = cfg.maxTurningRadius or 6,
        turningRadius = cfg.turningRadius or cfg.maxTurningRadius or 6,
        steeringLength = cfg.steeringLength or 0,
        reversingTool = tool,
        toolReverserNode = cfg.useAIToolReverser and reverserNode or nil,
        aiReverserNode = cfg.useVehicleAIReverser and reverserNode or nil,
        getAIReverserNode = function(self) return self.aiReverserNode end,
        getAIDirectionNode = function(self) return tractorNode end,
        getName = function(self) return self.name end,
        getActiveFarm = function() return 1 end,
        getSpeedLimit = function() return 40 end,
        getCpSettings = function(self) return self.settings end,
        getChildVehicles = function(self) return self.childVehicles end,
        lastSpeedReal = 0,
        reversingGear = false
    }
    -- Build simple aligned AI markers so WorkStartHandler.isAlignedForWork checks tractor & tool.
    local frontM = cfg.frontMarker or -5.2
    local backM = cfg.backMarker or -18.4
    local halfW = (cfg.workWidth or 9) / 2
    local markerOwner = tool or vehicle
    markerOwner.rootNode = markerOwner.rootNode or tractorNode
    markerOwner.leftMarker = makeNode(0, 0, yaw, 'leftM')
    markerOwner.rightMarker = makeNode(0, 0, yaw, 'rightM')
    markerOwner.backMarker = makeNode(0, 0, yaw, 'backM')
    local function syncMarkers()
        local base = tool and tool.rootNode or tractorNode
        if tool then
            local tx, _, tz = localToWorld(tractorNode, 0, 0, -(cfg.steeringLength or 5))
            tool.rootNode.x, tool.rootNode.z, tool.rootNode.yaw = tx, tz, tractorNode.yaw
        end
        if reverserNode then
            local rx, _, rz = localToWorld(tractorNode, 0, 0, -cfg.reverseOffset)
            reverserNode.x, reverserNode.z, reverserNode.yaw = rx, rz, tractorNode.yaw
        end
        local function place(m, lx, lz)
            local x, _, z = localToWorld(tractorNode, lx, 0, lz)
            m.x, m.z, m.yaw = x, z, tractorNode.yaw
        end
        place(markerOwner.leftMarker, halfW, frontM)
        place(markerOwner.rightMarker, -halfW, frontM)
        place(markerOwner.backMarker, 0, backM)
    end
    syncMarkers()
    vehicle.childVehicles = tool and {vehicle, tool} or {vehicle}

    local entry = {
        full = {x = fullX, z = fullZ},
        yaw = yaw,
        maximum = cfg.maximum or 0,
        shortening = 0
    }
    local legs = {
        firstReverse = false,
        firstForward = 1,
        lastArc = 1,
        lastForward = 2,
        pullAhead = {x = pullX, z = pullZ},
        finish = {x = fullX, z = fullZ},
        entry = entry,
        reverseOffset = cfg.reverseOffset or 0
    }
    local maneuver = setmetatable({
        vehicle = vehicle,
        vehicleDirectionNode = tractorNode,
        turningRadius = vehicle.turningRadius,
        dzMax = -math.huge,
        tractorLegs = legs,
        waypoints = {
            {x = pullX - 2 * dx, z = pullZ - 2 * dz, reverse = false},
            {x = pullX, z = pullZ, reverse = false}
        }
    }, HeadlandCornerTurnManeuver)
    return vehicle, maneuver, legs, entry, tractorNode, reverserNode, syncMarkers
end

test('HeadlandCornerTurnManeuver:init measures reverseOffset for mounted/articulated rigs with reverser node', function()
    local yaw = math.pi / 2
    local tractor = makeNode(20, 0, yaw, 'articulated')
    local aiRev = makeNode(16.5, 0, yaw, 'aiReverser') -- 3.5 m behind direction node
    local vehicle = {
        name = 'articulated-mounted',
        maxTurningRadius = 5.5,
        getAIDirectionNode = function() return tractor end,
        getAIReverserNode = function() return aiRev end
    }
    local workStart = makeNode(10, 0, yaw, 'workStart')
    local cornerObj = {
        getArcCenter = function() return {x = 15, z = -6} end,
        getArcStart = function() return {x = 15, z = 0} end,
        getArcEnd = function() return {x = 20, z = 0} end,
        getEndAngleDeg = function() return 90 end,
        getPointAtDistanceFromArcStart = function(_, d) return {x = 15 - d, y = 0, z = 0} end,
        getPointAtDistanceFromArcEnd = function(_, d) return {x = 20 + d, y = 0, z = 0} end,
        getPointAtDistanceFromCornerEnd = function(_, d) return {x = 10 + d, y = 0, z = 0} end,
        getCornerEndNode = function() return workStart end,
        delete = noop
    }
    local entry = {full = {x = 12, z = 0}, yaw = yaw, maximum = 0, shortening = 0}
    local tc = {
        isLeftTurn = yes,
        smartEntry = entry,
        workStartNode = workStart,
        frontMarkerDistance = -2.0,
        createCorner = function() return cornerObj end
    }
    local m = HeadlandCornerTurnManeuver(vehicle, tc, tractor, 6, 6, nil, 0)
    assert(near(m.tractorLegs.reverseOffset, 3.5, 1e-3), 'mounted rig with AIReverserNode must record 3.5 m reverseOffset')
    local lastWp = m.course:getWaypoint(m.course:getNumberOfWaypoints())
    local expectedTail = m:getSmartEntryTrackingTail()
    assert(expectedTail >= TurnManeuver.reverseBuffer)
    assert(near(m.tractorLegs.finish.x, 12.0, 1e-3), 'legs.finish must stay at entry.full')
    assert(near(lastWp.x, 12.0 - 3.5 - expectedTail, 1e-3), 'endpoint must extend reverseOffset + trackingTail behind finish')
end)

test('setEntryShortening keeps tracking tail > max adapted PPC lookahead + wpDistance + brakeMargin and rejects invalid switch', function()
    for _, radius in ipairs({3.5, 4.6, 6.0, 10.0}) do
        local v, m, legs = makeTurnFixture({
            name = 'radius-' .. radius,
            maxTurningRadius = radius,
            towed = true,
            useAIToolReverser = true,
            steeringLength = 10.3,
            reverseOffset = 18.4,
            fullX = 20,
            pullDist = 22
        })
        local ppc = PurePursuitController(v)
        ppc:setShortLookaheadDistance()
        local maxAdaptedLa = ppc.shortLookaheadDistance * 2
        local tail = m:getSmartEntryTrackingTail()
        assert(tail >= maxAdaptedLa + TurnManeuver.wpDistance + CpSmartTurnEntry.brakeMargin - 1e-6,
                'tracking tail must exceed max adapted lookahead + wpDistance + brakeMargin')
        local course = m:setEntryShortening(0)
        assert(course ~= nil)
        assert(near(legs.finish.x, 20.0), 'legs.finish must remain exact')
        local lastWp = course:getWaypoint(course:getNumberOfWaypoints())
        assert(near(lastWp.x, 20.0 - 18.4 - tail, 1e-3))
    end

    -- Guard check: if switch is already behind legs.finish by > brakeMargin - 0.1 (> 0.5 m),
    -- setEntryShortening MUST still return nil (longer tracking tail must not hide a negative leg).
    local vNan, m = makeTurnFixture({fullX = 20, pullDist = 2, reverseOffset = 5, towed = true})
    vNan.maxTurningRadius = 0 / 0
    m.turningRadius = nil
    assert(m:getSmartEntryTrackingTail() >= TurnManeuver.reverseBuffer, 'NaN radius must fall back safely')
    assert(m:setEntryShortening(3.0) == nil, 'switch behind finish by 1.0 m must still fail')
    assert(m:setEntryShortening(2.0) ~= nil, 'switch equal to finish (within brakeMargin) stays valid')
end)

--------------------------------------------------------------------------------
-- 3. Closed-loop smart-entry reverse simulation (full stack with real PPC,
--    real FieldWorkerProximityController, real CpFieldMotionGuard, real AITurn)
--------------------------------------------------------------------------------
local function simulateSmartReverse(cfg)
    g_time, g_updateLoopIndex = 1000, 1
    fieldMinX = cfg.fieldMinX or -1000
    fieldMaxX = cfg.fieldMaxX or 1000
    cropEdgeX = cfg.cropEdgeX or -1000
    g_currentMission.vehicleSystem.vehicles = {}

    local yaw = cfg.yaw or (math.pi / 2)
    local dx, dz = math.sin(yaw), math.cos(yaw)
    local v, maneuver, legs, entry, tractorNode, reverserNode, syncMarkers = makeTurnFixture(cfg)
    v.settings = {
        turnSpeed = setting(10),
        reverseSpeed = setting(cfg.reverseSpeed or 6),
        fieldSpeed = setting(20),
        fieldWorkSpeed = setting(12),
        convoyDistance = setting(40),
        toolOffsetX = setting(0),
        loopTurnsOnHeadland = setting(false),
        turnOnField = setting(true),
        avoidFruit = setting(true)
    }

    local toolBoxBack = -(cfg.toolBack or 15.8)
    local hitchZ = cfg.towed and -2.6 or 0
    v.geometry = {
        tool = cfg.towed and v.reversingTool or nil,
        hitchX = 0,
        hitchZ = hitchZ,
        axleLength = cfg.towed and (cfg.steeringLength - 2.6) or 0,
        turnRadius = v.turningRadius,
        reach = math.max(math.abs(cfg.backMarker or -18.4), 6),
        margin = 0,
        boxes = cfg.towed and {
            {part = 'tractor', front = 3.5, back = -3.0, left = 1.8, right = -1.8},
            {part = 'tool', front = 0, back = toolBoxBack, left = (cfg.workWidth or 9) / 2, right = -(cfg.workWidth or 9) / 2, trailer = true}
        } or {
            {part = 'tractor', front = math.max(3.5, cfg.frontMarker or 0), back = math.min(-3.0, cfg.backMarker or -3.0),
             left = (cfg.workWidth or 6) / 2, right = -(cfg.workWidth or 6) / 2}
        }
    }
    local fieldPoly = cfg.fieldPoly or {{x = fieldMinX, z = -200}, {x = 600, z = -200}, {x = 600, z = 200}, {x = fieldMinX, z = 200}}
    v.boundary = CpFieldBoundaryGuard(v, v.geometry, 'smart', fieldPoly, {})
    v.obstacleCheck = cfg.obstacleCheck

    local turnCourse = maneuver:setEntryShortening(0)
    assert(turnCourse ~= nil, 'failed to build smart-entry reverse course')

    -- Real PPC initialized on the reverse leg with short lookahead (exact production setup).
    local ppc = PurePursuitController(v)
    ppc:setShortLookaheadDistance()
    ppc:setCourse(turnCourse)

    local workStart = makeNode(cfg.workStartX or (entry.full.x + (cfg.frontMarker or -5.2) * dx),
            cfg.workStartZ or (entry.full.z + (cfg.frontMarker or -5.2) * dz), yaw, 'workStart')
    local mainCourse = Course(v, {makeNode(workStart.x, workStart.z, yaw), makeNode(workStart.x + 40 * dx, workStart.z + 40 * dz, yaw)}, false)
    v.getFieldWorkCourse = function() return mainCourse end

    local tc = {
        turnStartWpIx = 20,
        turnEndWpIx = 21,
        frontMarkerDistance = cfg.frontMarker or -5.2,
        backMarkerDistance = cfg.backMarker or -18.4,
        workStartNode = workStart,
        lateWorkStartNode = workStart,
        workEndNode = workStart,
        lateWorkEndNode = workStart,
        turnEndWpNode = {node = workStart},
        turnEndWp = {getPosition = function() return workStart.x, 0, workStart.z end, getBoundaryId = function() return 'F' end, isHeadlandTurn = yes},
        isHeadlandCorner = yes,
        isLeftTurn = yes,
        smartEntry = entry,
        isDirectionCloseToEndDirection = yes
    }

    local check = CpHeadlandTurnCheck(v, true)
    check.legs = legs
    check.pullPose = check:currentPose()
    -- Preflight must accept valid entry even if the tracking tail extends beyond field boundary!
    local canSelect = check:selectEntry(check.pullPose)
    if cfg.expectPreflightReject then
        return {preflightSelected = canSelect, hit = check.lastEntryHit, entry = entry}
    end
    assert(canSelect, 'preflight selectEntry must succeed despite long tracking tail: ' .. tostring(check.lastEntryHit and check.lastEntryHit.reason))
    assert(near(entry.selected, cfg.expectedShortening or 0, 0.05), 'unexpected preflight shortening: ' .. tostring(entry.selected))
    turnCourse = maneuver:setEntryShortening(entry.selected)
    ppc:setCourse(turnCourse)

    -- Place tractor at starting reverse distance (with optional initial lateral CTE).
    local startRem = cfg.startRemaining or 4.0
    local cte = cfg.initialCte or 0
    local sx, _, sz = localToWorld(makeNode(legs.finish.x, legs.finish.z, yaw), cte, 0, startRem)
    tractorNode.x, tractorNode.z, tractorNode.yaw = sx, sz, yaw
    syncMarkers()

    local states = AIDriveStrategyFieldWorkCourse.myStates
    for name, st in pairs(states) do st.name = name end
    local fpc = FieldWorkerProximityController(v, cfg.workWidth or 9)
    local prox = ProximityController()
    local s = setmetatable({
        vehicle = v,
        settings = v.settings,
        ppc = ppc,
        proximityController = prox,
        fieldWorkerProximityController = fpc,
        turnContext = tc,
        fieldWorkCourse = mainCourse,
        course = turnCourse,
        states = states,
        state = states.TURNING,
        workWidth = cfg.workWidth or 9,
        turningRadius = v.turningRadius,
        frontMarkerDistance = tc.frontMarkerDistance,
        backMarkerDistance = tc.backMarkerDistance,
        aiOffsetX = 0,
        aiOffsetZ = 0,
        tightTurnOffset = 0,
        alignmentAttempts = 0,
        pathfinderController = PathfinderController(),
        controllers = {},
        held = CpTemporaryObject(false),
        frozen = false,
        updateAIWorkStart = yes,
        updateLowFrequencyImplementControllers = noop,
        raiseControllerEvent = noop,
        raiseImplements = noop,
        getLoweringDurationMs = function() return 300 end,
        getCanContinueWork = yes,
        isTurnOnFieldActive = yes,
        getReverseDriveData = function(self)
            local gx, _, gz = self.ppc:getGoalPointPosition()
            return gx, gz, self.settings.reverseSpeed:getValue()
        end,
        requestWorkStartRealignment = function(self)
            self.realigned = true
            self.state = states.STOPPING_TO_REALIGN
        end,
        resumeFieldworkAfterTurn = function(self, ix)
            self.resumed = ix
        end
    }, AIDriveStrategyFieldWorkCourse)
    s.recovery = setmetatable({
        s = s,
        vehicle = v,
        main = mainCourse,
        failures = {},
        guard = CpFieldMotionGuard(s),
        coverage = {
            getSafeStartShortening = function() return entry.maximum end,
            pendingCount = function() return 0 end,
            observe = noop
        }
    }, CpFieldWorkRecovery)

    local turn = CourseTurn(v, s, ppc, prox, tc, mainCourse, s.workWidth)
    turn.state = turn.states.ENDING_TURN
    turn.cornerCheck = check
    turn.cornerReversing = true
    turn.cornerReadyAt = 0
    turn.entryManeuver = maneuver
    turn.turnCourse = turnCourse
    turn.workStartHandler = WorkStartHandler(v, s, tc)
    s.aiTurn = turn

    ppc:initializeForReversing(legs.lastForward + 1)

    local hitLastWpMode = false
    local minRemaining = math.huge
    local speedAtHalfMeter = nil
    local boundaryViolated = false
    local seenGuardHit = nil
    local dt = 50 -- ms per simulation tick
    local vel = 0 -- m/s (positive = reversing along -dir)

    for step = 1, 400 do
        g_time = g_time + dt
        g_updateLoopIndex = g_updateLoopIndex + 1

        ppc:update()
        if ppc.currentWpNode.mode == WaypointNode.MODE_LAST_WP then
            hitLastWpMode = true
        end

        local _, _, moveForwards, cmdKmh = s:getDriveData(dt)
        if s.recovery.guard.hit and not seenGuardHit then
            seenGuardHit = s.recovery.guard.hit
        end
        local rem = CpSmartTurnEntry.distance(v, entry)
        if rem < minRemaining then minRemaining = rem end
        if rem <= 0.50 and rem > 0.35 and speedAtHalfMeter == nil then
            speedAtHalfMeter = cmdKmh
        end

        -- Check live boundary/obstacle clearance at every physical pose.
        local poseClear = check:checkPose(check:currentPose(), false)
        if not poseClear then
            boundaryViolated = true
        end

        if entry.stopped or s.realigned or s.resumed or s.state == states.RECOVERY_HOLD or turn.entryCorrection then
            break
        end

        -- Simple first-order tractor longitudinal dynamics (accel 1.5 m/s^2, brake 3.5 m/s^2).
        local targetV = (not moveForwards and cmdKmh > 0) and (cmdKmh / 3.6) or 0
        if targetV > vel then
            vel = math.min(targetV, vel + 1.5 * (dt / 1000))
        else
            vel = math.max(targetV, vel - 3.5 * (dt / 1000))
        end
        v.lastSpeedReal = vel / 1000 -- m/ms
        v.reversingGear = (not moveForwards) and vel > 0
        local move = vel * (dt / 1000)
        -- Converge any initial lateral CTE gently towards 0 as we reverse so alignment succeeds at finish.
        local lx, _, _ = worldToLocal(makeNode(legs.finish.x, legs.finish.z, yaw), tractorNode.x, 0, tractorNode.z)
        local corrLat = math.abs(lx) > 1e-4 and (-lx * math.min(1, move * 0.8)) or 0
        local nx, _, nz = localToWorld(tractorNode, corrLat, 0, -move)
        tractorNode.x, tractorNode.z = nx, nz
        syncMarkers()
    end

    return {
        stopped = entry.stopped == true,
        remaining = CpSmartTurnEntry.distance(v, entry),
        minRemaining = minRemaining,
        shortening = entry.shortening,
        corrected = entry.corrected == true,
        entryCorrection = turn.entryCorrection ~= nil,
        entryLimit = turn.entryLimit == true,
        hitLastWpMode = hitLastWpMode,
        speedAtHalfMeter = speedAtHalfMeter,
        boundaryViolated = boundaryViolated,
        realigned = s.realigned == true,
        state = s.state,
        guardHit = s.recovery.guard.hit,
        seenGuardHit = seenGuardHit
    }
end

test('long towed rig (18.4 m reverser, -90.3 deg heading, tight 0.6 m crop edge) reaches remaining == 0 with zero stall or pull-ahead', function()
    -- Mirror the exact log geometry: heading -90.3 deg (backing +X), reverseOffset = 18.4 m,
    -- maxTurningRadius = 4.6 m (la = 2.3..2.4 m), maximum = 0.805 m, AND tight field boundary
    -- right behind the stopped tool (-18.4 - 0.6 = -19.0 m behind finish -> tracking tail goes 6 m past it!).
    local yaw = math.rad(-90.3)
    local fullX = 399.05
    local res = simulateSmartReverse({
        name = 'xerion-2730',
        yaw = yaw,
        fullX = fullX,
        fullZ = -157.75,
        pullDist = 22.25,
        startRemaining = 4.0,
        maxTurningRadius = 4.6,
        turningRadius = 10.0,
        towed = true,
        useAIToolReverser = true,
        steeringLength = 10.3,
        reverseOffset = 18.4,
        frontMarker = -5.2,
        backMarker = -18.4,
        toolBack = 15.8,
        workWidth = 9.0,
        maximum = 0.805,
        -- Boundary sits right at the back of the tool + 0.65 m brakeMargin (x <= 418.10).
        -- The tracking tail extends to x ~ 424.15 (6 m outside the field polygon!).
        fieldMaxX = 418.10,
        fieldPoly = {{x = 100, z = -300}, {x = 418.10, z = -300}, {x = 418.10, z = 0}, {x = 100, z = 0}}
    })
    assert(res.stopped, 'tractor must complete smart-entry stop cleanly')
    assert(res.speedAtHalfMeter and res.speedAtHalfMeter >= 1.0,
            'commanded speed at remaining <= 0.50 m must stay >= 1.0 km/h, got ' .. tostring(res.speedAtHalfMeter))
    assert(not res.corrected and not res.entryCorrection, 'must NOT trigger needless local pull-ahead')
    assert(not res.hitLastWpMode, 'PPC must stay in MODE_NORMAL and never hit MODE_LAST_WP')
    assert(not res.entryLimit, 'must NOT prematurely trigger entryLimit')
    assert(res.shortening <= 0.15, 'must reach target stop instead of stalling at ~0.49 m, got shortening=' .. tostring(res.shortening))
    assert(math.abs(res.remaining) <= 0.2, 'stopped pose must be within target tolerance')
    assert(not res.boundaryViolated, 'longer tracking tail must NEVER allow boundary overrun')
end)

test('long towed rig with maximum == 0 (strict zero shortening) stops cleanly at remaining == 0', function()
    local res = simulateSmartReverse({
        name = 'strict-zero-shortening',
        yaw = math.pi / 2,
        fullX = 30,
        pullDist = 20,
        startRemaining = 3.5,
        maxTurningRadius = 10.0,
        towed = true,
        useAIToolReverser = true,
        steeringLength = 10.3,
        reverseOffset = 18.4,
        frontMarker = -5.2,
        backMarker = -18.4,
        toolBack = 15.8,
        workWidth = 9.0,
        maximum = 0,
        -- Tight boundary right behind the stopped tool (30 - 18.4 - 0.65 = 10.95).
        fieldMinX = 10.95
    })
    assert(res.stopped, 'must stop cleanly with zero shortening allowed')
    assert(res.shortening == 0, 'shortening must be exact 0, got ' .. tostring(res.shortening))
    assert(res.remaining <= 0 and res.remaining >= -0.2, 'remaining must be in [-0.2, 0], got ' .. tostring(res.remaining))
    assert(not res.corrected and not res.hitLastWpMode and not res.entryLimit and not res.boundaryViolated)
end)

test('short towed rig (steeringAxleNode only, no AIToolReverserDirectionNode) stops at remaining == 0', function()
    local res = simulateSmartReverse({
        name = 'short-towed',
        yaw = math.pi / 2,
        fullX = 20,
        pullDist = 10,
        startRemaining = 3.0,
        maxTurningRadius = 4.0,
        towed = true,
        useAIToolReverser = false,
        steeringLength = 3.8,
        reverseOffset = 4.2,
        frontMarker = -2.8,
        backMarker = -5.5,
        toolBack = 3.2,
        workWidth = 4.0,
        maximum = 0,
        fieldMinX = 13.5 -- 20 - 2.6 - 3.2 - 0.7 = 13.5 (tracking tail goes 6 m past it)
    })
    assert(res.stopped and res.shortening == 0 and not res.corrected)
    assert(not res.hitLastWpMode and not res.entryLimit and not res.boundaryViolated)
end)

test('rigid rear-mounted and front-mounted rigs without reverser nodes stop cleanly at remaining == 0', function()
    for _, case in ipairs({
        {name = 'rear-mounted', frontMarker = -2.2, backMarker = -4.5, fieldMinX = 14.8},
        {name = 'front-mounted', frontMarker = 3.0, backMarker = 1.2, fieldMinX = 16.3}
    }) do
        local res = simulateSmartReverse({
            name = case.name,
            yaw = math.pi / 2,
            fullX = 20,
            pullDist = 8,
            startRemaining = 2.5,
            maxTurningRadius = 5.0,
            towed = false,
            steeringLength = 0,
            reverseOffset = 0,
            frontMarker = case.frontMarker,
            backMarker = case.backMarker,
            workWidth = 6.0,
            maximum = 0,
            fieldMinX = case.fieldMinX
        })
        assert(res.stopped and res.shortening == 0 and not res.corrected, case.name .. ' must stop cleanly')
        assert(not res.hitLastWpMode and not res.entryLimit and not res.boundaryViolated, case.name .. ' PPC/boundary check failed')
    end
end)

test('mounted/articulated rig with AIReverserNode and high initial CTE never triggers MODE_LAST_WP or entryLimit', function()
    local res = simulateSmartReverse({
        name = 'articulated-high-cte',
        yaw = math.pi / 2,
        fullX = 25,
        pullDist = 12,
        startRemaining = 4.5,
        initialCte = 1.8,
        maxTurningRadius = 6.0,
        towed = false,
        useVehicleAIReverser = true,
        steeringLength = 0,
        reverseOffset = 3.5,
        frontMarker = -2.5,
        backMarker = -5.0,
        workWidth = 6.0,
        maximum = 0,
        fieldMinX = 19.3 -- 25 - 5.0 - 0.7 = 19.3
    })
    assert(res.stopped and res.shortening == 0 and not res.corrected)
    assert(not res.hitLastWpMode, 'even with high CTE lookahead adaptation, PPC must remain in MODE_NORMAL')
    assert(not res.entryLimit and not res.boundaryViolated)
end)

test('real obstacle before legs.finish is still rejected by preflight and halted by CpFieldMotionGuard', function()
    -- Preflight rejection when static obstacle blocks the finish pose (maximum = 0).
    local pre = simulateSmartReverse({
        name = 'preflight-obstacle',
        yaw = math.pi / 2,
        fullX = 30,
        pullDist = 15,
        towed = true,
        useAIToolReverser = true,
        steeringLength = 10.3,
        reverseOffset = 18.4,
        maximum = 0,
        expectPreflightReject = true,
        obstacleCheck = function(pose)
            if pose.x < 31.2 then return false, {kind = 'stationary', part = 'tool', reason = 'pole'} end
            return true
        end
    })
    assert(not pre.preflightSelected and pre.hit and pre.hit.kind == 'stationary',
            'longer tracking tail must never bypass preflight obstacle rejection')

    -- Live obstacle appearing mid-reverse: CpFieldMotionGuard must halt BEFORE contact!
    local res = simulateSmartReverse({
        name = 'live-obstacle',
        yaw = math.pi / 2,
        fullX = 30,
        pullDist = 15,
        startRemaining = 4.0,
        towed = true,
        useAIToolReverser = true,
        steeringLength = 10.3,
        reverseOffset = 18.4,
        maximum = 0,
        obstacleCheck = function(pose)
            -- Arm only once live reversing starts (g_time > 1000), after preflight succeeded.
            if g_time > 1000 and pose.x < 31.0 then
                return false, {kind = 'stationary', part = 'tool', reason = 'parked trailer'}
            end
            return true
        end
    })
    assert(not res.stopped and res.realigned, 'live obstacle must abort smart-entry stop and trigger realignment')
    assert(not res.boundaryViolated, 'CpFieldMotionGuard must stop tractor strictly before physical contact')
    assert(res.minRemaining > 0.9, 'tractor must halt well ahead of obstacle at remaining=1.0, got minRemaining=' .. tostring(res.minRemaining))
    assert(res.seenGuardHit and res.seenGuardHit.kind == 'stationary', 'motion guard must detect stationary hit')
end)

--------------------------------------------------------------------------------
-- 4. Unified rear boundary margins, sway envelope & strict physical safety
--------------------------------------------------------------------------------
local function simulateBoundaryReverse(cfg)
    g_time, g_updateLoopIndex = 1000, 1
    g_currentMission.vehicleSystem.vehicles = {}

    local yaw = cfg.yaw or (math.pi / 2)
    local dx, dz = math.sin(yaw), math.cos(yaw)
    local v, maneuver, legs, entry, tractorNode, _, syncMarkers = makeTurnFixture(cfg)
    v.settings = {
        turnSpeed = setting(10),
        reverseSpeed = setting(cfg.reverseSpeed or 6),
        fieldSpeed = setting(20),
        fieldWorkSpeed = setting(12),
        convoyDistance = setting(40),
        toolOffsetX = setting(0),
        loopTurnsOnHeadland = setting(false),
        turnOnField = setting(true),
        avoidFruit = setting(true)
    }

    local toolBoxBack = -(cfg.toolBack or 15.8)
    local hitchZ = cfg.towed and -2.6 or 0
    v.geometry = {
        tool = cfg.towed and v.reversingTool or nil,
        hitchX = 0,
        hitchZ = hitchZ,
        axleLength = cfg.towed and ((cfg.steeringLength or 10.3) - 2.6) or 0,
        turnRadius = v.turningRadius,
        reach = math.max(math.abs(cfg.backMarker or -18.4), 6),
        margin = 0,
        boxes = cfg.boxes or (cfg.towed and {
            {part = 'tractor', front = 3.5, back = -3.0, left = 1.8, right = -1.8},
            {part = 'tool', front = 0, back = toolBoxBack, left = (cfg.workWidth or 9) / 2, right = -(cfg.workWidth or 9) / 2, trailer = true}
        } or {
            {part = 'tractor', front = math.max(3.5, cfg.frontMarker or 0), back = math.min(-3.0, cfg.backMarker or -3.0),
             left = (cfg.workWidth or 6) / 2, right = -(cfg.workWidth or 6) / 2}
        })
    }

    local origFieldData = FSDensityMapUtil.getFieldDataAtWorldPosition
    local origFruit = FSDensityMapUtil.getFruitTypeIndexAtWorldPos
    local origOnField = CpFieldUtil.isOnField
    local origMode = CpVehicleSettings.getTurnBoundaryMode
    local origRaycast = raycastClosest
    local function restoreGlobals()
        FSDensityMapUtil.getFieldDataAtWorldPosition = origFieldData
        FSDensityMapUtil.getFruitTypeIndexAtWorldPos = origFruit
        CpFieldUtil.isOnField = origOnField
        CpVehicleSettings.getTurnBoundaryMode = origMode
        raycastClosest = origRaycast
        CpFieldBoundaryGuard.clearCaches()
    end

    CpVehicleSettings.getTurnBoundaryMode = function() return cfg.boundaryMode or 'smart' end
    FSDensityMapUtil.getFieldDataAtWorldPosition = cfg.fieldDataFn or function() return true end
    CpFieldUtil.isOnField = function(x, z) return FSDensityMapUtil.getFieldDataAtWorldPosition(x, 0, z) end
    FSDensityMapUtil.getFruitTypeIndexAtWorldPos = cfg.fruitFn or function() return 0, 0 end
    if cfg.surfaceFn then
        raycastClosest = function(x, y, z, a, b, c, d, fn, owner)
            owner.surface = cfg.surfaceFn(x, z)
        end
    end
    CpFieldBoundaryGuard.clearCaches()

    local fieldPoly = cfg.fieldPoly or {{x = -500, z = -200}, {x = 500, z = -200}, {x = 500, z = 200}, {x = -500, z = 200}}
    v.boundary = CpFieldBoundaryGuard(v, v.geometry, cfg.boundaryMode or 'smart', fieldPoly, {})
    v.obstacleCheck = cfg.obstacleCheck

    local turnCourse = maneuver:setEntryShortening(0)
    assert(turnCourse ~= nil, (cfg.name or 'boundary') .. ': failed initial turnCourse')
    local ppc = PurePursuitController(v)
    ppc:setShortLookaheadDistance()
    ppc:setCourse(turnCourse)

    local workStart = makeNode(entry.full.x + (cfg.frontMarker or -5.2) * dx,
            entry.full.z + (cfg.frontMarker or -5.2) * dz, yaw, 'workStart')
    local mainCourse = Course(v, {makeNode(workStart.x, workStart.z, yaw), makeNode(workStart.x + 40 * dx, workStart.z + 40 * dz, yaw)}, false)
    v.getFieldWorkCourse = function() return mainCourse end

    local tc = {
        turnStartWpIx = 20, turnEndWpIx = 21,
        frontMarkerDistance = cfg.frontMarker or -5.2,
        backMarkerDistance = cfg.backMarker or -18.4,
        workStartNode = workStart, lateWorkStartNode = workStart,
        workEndNode = workStart, lateWorkEndNode = workStart,
        turnEndWpNode = {node = workStart},
        turnEndWp = {getPosition = function() return workStart.x, 0, workStart.z end, getBoundaryId = function() return 'F' end, isHeadlandTurn = yes},
        isHeadlandCorner = yes,
        isLeftTurn = yes,
        smartEntry = entry,
        isDirectionCloseToEndDirection = yes
    }

    local check = CpHeadlandTurnCheck(v, true)
    check.legs = legs
    check.pullPose = check:currentPose()
    local canSelect = check:selectEntry(check.pullPose)
    if not canSelect then
        restoreGlobals()
        return {selected = false, hit = check.lastEntryHit, required = entry.required}
    end
    turnCourse = maneuver:setEntryShortening(entry.selected)
    assert(turnCourse ~= nil, (cfg.name or 'boundary') .. ': setEntryShortening failed')
    ppc:setCourse(turnCourse)

    local startRem = cfg.startRemaining or 4.0
    local liveLat = cfg.liveLat or 0
    local liveYawRad = math.rad(cfg.liveYawDeg or 0)
    local liveToolYawRad = math.rad(cfg.liveToolYawDeg or cfg.liveYawDeg or 0)
    local function placeRig(rem)
        local sx, _, sz = localToWorld(makeNode(legs.finish.x, legs.finish.z, yaw), liveLat, 0, rem)
        tractorNode.x, tractorNode.z, tractorNode.yaw = sx, sz, yaw + liveYawRad
        v.trailerYaw = yaw + liveToolYawRad
        syncMarkers()
        if v.reversingTool then
            v.reversingTool.rootNode.yaw = yaw + liveToolYawRad
            local frontM = cfg.frontMarker or -5.2
            local halfW = (cfg.workWidth or 9) / 2
            local mx, _, mz = localToWorld(makeNode(legs.finish.x, legs.finish.z, yaw), liveLat, 0, rem + frontM)
            local cy = yaw + liveToolYawRad
            v.reversingTool.leftMarker.x, v.reversingTool.leftMarker.z, v.reversingTool.leftMarker.yaw =
                mx + halfW * math.cos(cy), mz - halfW * math.sin(cy), cy
            v.reversingTool.rightMarker.x, v.reversingTool.rightMarker.z, v.reversingTool.rightMarker.yaw =
                mx - halfW * math.cos(cy), mz + halfW * math.sin(cy), cy
        end
    end
    placeRig(startRem)

    local states = AIDriveStrategyFieldWorkCourse.myStates
    for name, st in pairs(states) do st.name = name end
    local fpc = FieldWorkerProximityController(v, cfg.workWidth or 9)
    local prox = ProximityController()
    local s = setmetatable({
        vehicle = v, settings = v.settings, ppc = ppc,
        proximityController = prox, fieldWorkerProximityController = fpc,
        turnContext = tc, fieldWorkCourse = mainCourse, course = turnCourse,
        states = states, state = states.TURNING,
        workWidth = cfg.workWidth or 9, turningRadius = v.turningRadius,
        frontMarkerDistance = tc.frontMarkerDistance, backMarkerDistance = tc.backMarkerDistance,
        aiOffsetX = 0, aiOffsetZ = 0, tightTurnOffset = 0, alignmentAttempts = 0,
        pathfinderController = PathfinderController(), controllers = {},
        held = CpTemporaryObject(false), frozen = false,
        updateAIWorkStart = yes,
        updateLowFrequencyImplementControllers = noop,
        raiseControllerEvent = noop, raiseImplements = noop,
        getLoweringDurationMs = function() return 300 end,
        getCanContinueWork = yes,
        isTurnOnFieldActive = yes,
        getReverseDriveData = function(self)
            local gx, _, gz = self.ppc:getGoalPointPosition()
            return gx, gz, self.settings.reverseSpeed:getValue()
        end,
        requestWorkStartRealignment = function(self)
            self.realigned = true
            self.state = states.STOPPING_TO_REALIGN
        end,
        resumeFieldworkAfterTurn = function(self, ix) self.resumed = ix end
    }, AIDriveStrategyFieldWorkCourse)
    s.recovery = setmetatable({
        s = s, vehicle = v, main = mainCourse, failures = {},
        guard = CpFieldMotionGuard(s),
        coverage = {
            getSafeStartShortening = function() return entry.maximum end,
            pendingCount = function() return 0 end,
            observe = noop
        }
    }, CpFieldWorkRecovery)

    local turn = CourseTurn(v, s, ppc, prox, tc, mainCourse, s.workWidth)
    turn.state = turn.states.ENDING_TURN
    turn.cornerCheck = check
    turn.cornerReversing = true
    turn.cornerReadyAt = 0
    turn.entryManeuver = maneuver
    turn.turnCourse = turnCourse
    turn.workStartHandler = WorkStartHandler(v, s, tc)
    s.aiTurn = turn
    ppc:initializeForReversing(legs.lastForward + 1)

    local recoverReasons = {}
    local origRecover = turn.tryRecoverSmartEntry
    turn.tryRecoverSmartEntry = function(self, reason)
        recoverReasons[#recoverReasons + 1] = tostring(reason)
        return origRecover(self, reason)
    end

    local dt = 50
    local vel = 0
    local decel = cfg.decel or 2.0
    local rem = startRem
    local guardZeros = 0
    local everBlockedSince = false
    local blockedSinceSets = 0
    local prevBlockedSince = nil
    local minCropDist = math.huge
    local boundaryViolated = false

    local function measureCropDist()
        if not cfg.cropDistFn then return math.huge end
        local pose = check:currentPose()
        local best = math.huge
        CpRigSweep.corners(v.geometry, pose, function(x, y)
            local d = cfg.cropDistFn(x, -y)
            if d < best then best = d end
        end)
        return best
    end

    for step = 1, 600 do
        g_time = g_time + dt
        g_updateLoopIndex = g_updateLoopIndex + 1
        if cfg.onTick then cfg.onTick(step, rem, prox, v) end
        ppc:update()
        local _, _, moveForwards, cmdKmh = s:getDriveData(dt)
        if s.recovery.guard.lastHit == g_time then guardZeros = guardZeros + 1 end
        local curBlockedSince = s.recovery.guard.blockedSince
        if curBlockedSince then
            everBlockedSince = true
            if curBlockedSince ~= prevBlockedSince then
                blockedSinceSets = blockedSinceSets + 1
            end
        end
        prevBlockedSince = curBlockedSince
        local cd = measureCropDist()
        if cd < minCropDist then minCropDist = cd end
        if not check:checkPose(check:currentPose(), false) then boundaryViolated = true end
        if entry.stopped or s.realigned or s.resumed or s.state == states.RECOVERY_HOLD or turn.entryCorrection then
            break
        end
        local targetV = (not moveForwards and cmdKmh > 0) and (cmdKmh / 3.6) or 0
        if targetV > vel then
            vel = math.min(targetV, vel + 1.5 * (dt / 1000))
        else
            vel = math.max(targetV, vel - decel * (dt / 1000))
        end
        v.lastSpeedReal = vel / 1000
        v.reversingGear = (not moveForwards) and vel > 0
        rem = rem - vel * (dt / 1000)
        placeRig(rem)
    end

    restoreGlobals()
    return {
        selected = true,
        shortening = entry.selected,
        finalShortening = entry.shortening,
        stopped = entry.stopped == true,
        remaining = CpSmartTurnEntry.distance(v, entry),
        realigned = s.realigned == true,
        corrected = entry.corrected == true or turn.entryCorrection ~= nil,
        guardZeros = guardZeros,
        everBlockedSince = everBlockedSince,
        blockedSinceSets = blockedSinceSets,
        minCropDist = minCropDist,
        boundaryViolated = boundaryViolated,
        recoverReasons = recoverReasons
    }
end

test('boundary-limited straight 90 deg crop edge reaches selected stop cleanly with realistic sway and >= 0.6 m clearance', function()
    for _, sw in ipairs({{0, 0}, {0.15, 0.5}, {0.19, 1.0}, {-0.19, -1.0}, {0.19, -1.0}, {-0.19, 1.0}}) do
        local r = simulateBoundaryReverse({
            name = 'straight90',
            fullX = 30, pullDist = 20, startRemaining = 4.0,
            towed = true, useAIToolReverser = true, steeringLength = 10.3, reverseOffset = 18.4,
            frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 9.0,
            maximum = 9.0,
            liveLat = sw[1], liveYawDeg = sw[2],
            fieldDataFn = function(x) return x >= 18.0 end,
            fieldPoly = {{x = 18.0, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 18.0, z = 100}},
            surfaceFn = function(x) return x < 18.0 and 'water' or 'ground' end,
            cropDistFn = function(x) return x - 18.0 end
        })
        assert(r.selected and r.shortening > 7.0, 'must select boundary-limited shortening')
        assert(r.stopped and not r.realigned and not r.corrected,
                string.format('must stop cleanly without abort/pull-ahead (lat=%.2f yaw=%.1f)', sw[1], sw[2]))
        assert(r.guardZeros == 0 and not r.everBlockedSince,
                string.format('live guard must not prematurely self-halt (gZero=%d)', r.guardZeros))
        assert(math.abs(r.remaining) <= 0.2, 'must reach target stop, rem=' .. tostring(r.remaining))
        assert(r.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not r.boundaryViolated,
                string.format('must stay >= 0.6 m clear of crop, got %.3f', r.minCropDist))
    end
end)

test('boundary-limited angled 80 deg crop edge with realistic sway reaches stop without self-halt and >= 0.6 m clear', function()
    local tan10, cos10 = math.tan(math.rad(10)), math.cos(math.rad(10))
    for _, sw in ipairs({{0, 0}, {0.16, 0.6}, {0.19, 1.0}, {-0.19, -1.0}, {0.19, -1.0}, {-0.19, 1.0}}) do
        local r = simulateBoundaryReverse({
            name = 'angled80',
            fullX = 30, pullDist = 20, startRemaining = 4.0,
            towed = true, useAIToolReverser = true, steeringLength = 10.3, reverseOffset = 18.4,
            frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 9.0,
            maximum = 9.5,
            liveLat = sw[1], liveYawDeg = sw[2],
            fieldDataFn = function(x, _, z) return x >= 18.0 + (z or 0) * tan10 end,
            fieldPoly = {{x = 18.0 - 100 * tan10, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 18.0 + 100 * tan10, z = 100}},
            surfaceFn = function(x, z) return x < 18.0 + z * tan10 and 'water' or 'ground' end,
            cropDistFn = function(x, z) return (x - (18.0 + z * tan10)) * cos10 end
        })
        assert(r.selected and r.shortening > 7.8, 'must select angled boundary-limited shortening')
        assert(r.stopped and not r.realigned and not r.corrected,
                string.format('angled 80 deg must stop cleanly (lat=%.2f yaw=%.1f)', sw[1], sw[2]))
        assert(r.guardZeros == 0 and not r.everBlockedSince,
                string.format('angled 80 deg must not self-halt (gZero=%d)', r.guardZeros))
        assert(r.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not r.boundaryViolated,
                string.format('angled 80 deg must stay >= 0.6 m clear, got %.3f', r.minCropDist))
    end
end)

test('curved/protruding crop edge caught by sway envelope, and strict Pass #1 side boundary never falsely rejects', function()
    -- Protrusion +0.45 m just outside nominal +/-4.5 m half-width (invisible at lat=0, hit at lat=-0.18 m).
    local rCurve = simulateBoundaryReverse({
        name = 'jagged-protrusion',
        fullX = 30, pullDist = 20, startRemaining = 4.0,
        towed = true, useAIToolReverser = true, steeringLength = 10.3, reverseOffset = 18.4,
        frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 9.0,
        maximum = 9.5,
        liveLat = -0.18, liveYawDeg = 0,
        fieldDataFn = function(x) return x >= 19.0 end,
        fieldPoly = {{x = 19.0, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 19.0, z = 100}},
        surfaceFn = function(x, z)
            local edge = (z > 4.55) and 18.45 or 18.0
            return x < edge and 'water' or 'ground'
        end,
        cropDistFn = function(x, z)
            local edge = (z > 4.55) and 18.45 or 18.0
            return x - edge
        end
    })
    assert(rCurve.selected and rCurve.shortening > 7.65, 'sway check must detect +0.45 m protruding crop edge')
    assert(rCurve.stopped and rCurve.guardZeros == 0 and not rCurve.everBlockedSince)
    assert(rCurve.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not rCurve.boundaryViolated)

    -- Outer headland Pass #1 in STRICT mode: side field edge at z = -4.5 (0.00 m from outer wing!).
    local rPass1 = simulateBoundaryReverse({
        name = 'pass1-strict',
        fullX = 30, pullDist = 20, startRemaining = 4.0,
        towed = true, useAIToolReverser = true, steeringLength = 10.3, reverseOffset = 18.4,
        frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 9.0,
        maximum = 9.0, boundaryMode = 'strict',
        fieldDataFn = function(x, _, z) return x >= 10.0 and (z or 0) >= -4.5 end,
        fieldPoly = {{x = 10.0, z = -4.5}, {x = 100, z = -4.5}, {x = 100, z = 100}, {x = 10.0, z = 100}},
        cropDistFn = function(x) return x - 10.0 end
    })
    assert(rPass1.selected and rPass1.stopped and rPass1.guardZeros == 0 and not rPass1.everBlockedSince,
            'parallel side boundary on strict Pass #1 must not falsely reject or halt smart-entry reverse')
    assert(rPass1.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not rPass1.boundaryViolated)
end)

test('unexpected closer live crop boundary halts strictly >= 0.6 m clear without chatter and delivers blocked reason', function()
    for _, shift in ipairs({0.60, 1.20}) do
        local cropX = 18.0 + shift
        local r = simulateBoundaryReverse({
            name = 'unexpected-verge-crop-' .. tostring(shift),
            fullX = 30, pullDist = 20, startRemaining = 4.0,
            towed = true, useAIToolReverser = true, steeringLength = 10.3, reverseOffset = 18.4,
            frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 9.0,
            maximum = 7.30, decel = 2.0,
            fieldDataFn = function(x) return x >= 20.0 end,
            fieldPoly = {{x = 20.0, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 20.0, z = 100}},
            surfaceFn = function(x)
                -- Clear static cache when dynamic test shifts the boundary at g_time > 1000
                return x < (g_time > 1000 and cropX or 18.0) and 'water' or 'ground'
            end,
            -- Use uncached unknown-then-known boundary via obstacleCheck on shift, or clearCaches:
            obstacleCheck = function(pose)
                if g_time > 1000 and (pose.x - 18.4) < cropX then
                    return false, {kind = 'boundary', part = 'tool', reason = 'terrain step'}
                end
                return true
            end,
            cropDistFn = function(x) return x - cropX end
        })
        assert(r.selected and not r.stopped and r.realigned and r.everBlockedSince,
                string.format('shift %.2f m: unexpected closer crop must trigger persistent motion-guard block', shift))
        assert(r.blockedSinceSets == 1,
                string.format('shift %.2f m: hold hysteresis must lock on first stop with zero chatter, got blockedSinceSets=%d',
                        shift, r.blockedSinceSets))
        assert(r.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not r.boundaryViolated,
                string.format('shift %.2f m: live guard must stay >= 0.6 m clear, got %.3f', shift, r.minCropDist))
        local sawBlocked, sawStalled = false, false
        for _, reason in ipairs(r.recoverReasons) do
            if reason == 'blocked' then sawBlocked = true end
            if reason == 'stalled' then sawStalled = true end
        end
        assert(sawBlocked and not sawStalled,
                string.format('shift %.2f m: must deliver "blocked" without stall-watchdog bounce (reasons=%s)',
                        shift, table.concat(r.recoverReasons, ',')))
    end
end)

test('CpFieldMotionGuard enforces strict 1.9 m/2.9 m for stationary, moving, unknown, sensor & non-smartEntry, and refines boundary quantization', function()
    local function makeGuardHarness(probeFn, speedMs)
        g_time = 1000
        local maxCmd = nil
        local dir = makeNode(30, 0, math.pi / 2, 'tractor')
        local v = {
            name = 'guard-unit',
            lastSpeedReal = (speedMs or 0) / 1000,
            getAIDirectionNode = function() return dir end,
            getCpSettings = function() return {} end,
            geometry = {
                tool = nil, hitchX = 0, hitchZ = 0, axleLength = 0, turnRadius = 6, reach = 6, margin = 0,
                boxes = {{part = 'tractor', front = 3.5, back = -3.0, left = 2.0, right = -2.0}}
            }
        }
        local course = {}
        local s = {
            vehicle = v,
            frozen = false,
            isBeingHeld = no,
            ppc = {getCourse = function() return course end, isReversing = yes},
            proximityController = {lastContact = nil},
            setMaxSpeed = function(_, sp) maxCmd = sp end,
            debug = noop
        }
        local g = CpFieldMotionGuard(s)
        if probeFn then
            g.probe = function(_, forward, dist, straight, gx, gz) return probeFn(forward, dist, straight, gx, gz) end
        end
        return g, s, v, function() local c = maxCmd; maxCmd = nil; return c end
    end

    -- 1. Stationary hit at 1.8 m with boundaryMargin=0.6 MUST still halt (strict 1.9 m!) and wait 1800 ms.
    do
        local g, s, _, popCmd = makeGuardHarness(function() return 1.8, {kind = 'stationary', part = 'tool', reason = 'pole'} end, 0)
        local blocked = g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin)
        assert(not blocked and popCmd() == 0 and g.blockedSince == 1000, 'stationary at 1.8 m must halt despite boundaryMargin=0.6')
        g_time = 2800
        local b2, mov2, d2 = g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin)
        assert(b2 and not mov2 and near(d2, 1.8, 0.01), 'stationary must report persistent block after 1800 ms')
    end

    -- 2. Moving vehicle at 2.5 m with boundaryMargin=0.6 MUST still halt (1.9 + 1.0 = 2.9 m!) and wait 15000 ms.
    do
        local g, _, _, popCmd = makeGuardHarness(function() return 2.5, {kind = 'moving', part = 'tool', reason = 'traffic'} end, 0)
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0 and g.blockedSince == 1000, 'moving at 2.5 m must halt despite boundaryMargin=0.6')
        g_time = 5500
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin), 'moving must wait full 15000 ms')
        g_time = 16000
        local b3, mov3 = g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin)
        assert(b3 and mov3, 'moving must return blocked=true, moving=true after 15000 ms')
    end

    -- 3. Unknown hit at 1.8 m with boundaryMargin=0.6 MUST still halt (strict 1.9 m!).
    do
        local g, _, _, popCmd = makeGuardHarness(function() return 1.8, {kind = 'unknown', reason = 'physics'} end, 0)
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0 and g.blockedSince == 1000, 'unknown hit must never use relaxed boundaryMargin')
    end

    -- 4. Simultaneous closer boundary (1.2 m, sweepRoom=+0.6 > 0) AND proximity sensor (1.8 m, sensorRoom=-0.1 <= 0):
    --    MUST halt immediately for sensor, clear g.hit on persistent block so boundary never masks sensor!
    do
        local g, s, _, popCmd = makeGuardHarness(function() return 1.2, {kind = 'boundary', part = 'tool', reason = 'crop'} end, 0)
        s.proximityController.lastContact = {time = g_time, forward = false, distance = 1.8, stopped = false}
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0 and g.blockedSince == 1000, 'sensor at 1.8 m must override boundary at 1.2 m')
        g_time = 5000
        s.proximityController.lastContact.time = g_time
        local b4, mov4, d4 = g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin)
        assert(b4 and not mov4 and near(d4, 1.8, 0.01), 'sensor block must report sensor distance 1.8 m')
        assert(g.hit == nil, 'sensor-limiting persistent block must clear stale boundary hit')
    end

    -- 5. Non-smartEntry reverse (boundaryMargin=nil) MUST still enforce full 1.9 m even for boundary hits.
    do
        local g, _, _, popCmd = makeGuardHarness(function() return 1.2, {kind = 'boundary', part = 'tool', reason = 'crop'} end, 0)
        assert(not g:update(false, true, 5, true, nil, nil, nil))
        assert(popCmd() == 0 and g.blockedSince == 1000, 'non-smartEntry reverse must still halt on boundary at 1.2 m < 1.9 m')
    end

    -- 6. Real probe() bisection refinement eliminates CpRigSweep:checkSegment 0.6 m quantization
    --    (reproducing log line 6434: limit = 1.138 m, boundary at 1.12 m -> coarse 0.569 m refined to ~1.12 m!)
    --    and NEVER downgrades a stationary obstacle found inside the bisection interval.
    do
        local g, s, v = makeGuardHarness(nil, 0)
        v.obstacleCheck = function(pose)
            if pose.x < 30 - 1.12 then return false, {kind = 'boundary', part = 'tool', reason = 'crop'} end
            return true
        end
        g.boundaryMargin = CpSmartTurnEntry.boundaryGuardMargin
        g.stay = false
        local clear, hit = g:probe(false, 1.138, true)
        assert(hit and hit.kind == 'boundary', 'probe must report boundary hit')
        assert(clear >= 1.10 and clear <= 1.125,
                'refined boundary clearance must avoid 0.569 m quantization drop, got ' .. tostring(clear))

        -- Stationary pole at 0.80 m discovered inside the interval [0.569, 1.138] must NOT be downgraded.
        v.obstacleCheck = function(pose)
            if pose.x < 30 - 0.80 and pose.x > 30 - 1.00 then
                return false, {kind = 'stationary', part = 'tool', reason = 'pole'}
            end
            if pose.x < 30 - 1.12 then return false, {kind = 'boundary', part = 'tool', reason = 'crop'} end
            return true
        end
        local clear2, hit2 = g:probe(false, 1.138, true)
        assert(hit2 and hit2.kind == 'stationary', 'stationary hit discovered during refinement must never be downgraded')
        assert(clear2 <= 0.805, 'stationary clearance must stay <= 0.80 m, got ' .. tostring(clear2))
    end

    -- 7. Hold hysteresis locks cleanly at room in (0, 0.12] and releases cleanly once room > 0.12.
    do
        local probeDist = 0.65
        local g, _, v, popCmd = makeGuardHarness(function()
            return probeDist, {kind = 'boundary', part = 'tool', reason = 'crop'}
        end, 0.278) -- 1.0 km/h
        -- Moving at 1 km/h: room = 0.65 - 0.60 - 0.097 = -0.047 <= 0 -> brakes to 0.
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0 and g.lastHit == 1000)
        -- Stopped at d = 0.65 m (room = +0.05 <= 0.12): locks blockedSince without chatter!
        v.lastSpeedReal = 0
        g_time = 1200
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0 and g.blockedSince == 1200)
        -- Even after 500 ms (> 350 ms), d = 0.70 m (room = +0.10 <= 0.12) stays latched on blockedSince == 1200.
        probeDist = 0.70
        g_time = 1700
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0 and g.blockedSince == 1200, 'hold hysteresis must not drop blockedSince at room=0.10')
        -- Once clearance opens to d = 0.78 m (room = +0.18 > 0.12), holds 350 ms then releases cleanly!
        probeDist = 0.78
        g_time = 1900
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        assert(popCmd() == 0, 'must observe 350 ms release debounce before resuming')
        g_time = 2100
        assert(not g:update(false, true, 5, true, nil, nil, CpSmartTurnEntry.boundaryGuardMargin))
        local resumedCmd = popCmd()
        assert(g.blockedSince == nil and g.lastHit == nil and resumedCmd and resumedCmd >= 1.0,
                'guard must release cleanly once clearance exceeds holdRoom (0.12 m)')
    end
end)

test('all rig types (front-mounted, rear-mounted narrow/wide, short-towed, long-towed, 15 m ultra-wide) work consistently on angled 80 deg crop edge', function()
    local tan10, cos10 = math.tan(math.rad(10)), math.cos(math.rad(10))
    local cases = {
        {name = 'front-mounted-6m', towed = false, fullX = 20, pullDist = 10, startRemaining = 3.0,
         steeringLength = 0, reverseOffset = 0, frontMarker = 3.0, backMarker = 1.2, workWidth = 6.0,
         maximum = 4.0, liveLat = -0.14, liveYawDeg = -1.0},
        {name = 'rear-mounted-3m', towed = false, fullX = 22, pullDist = 10, startRemaining = 3.0,
         steeringLength = 0, reverseOffset = 0, frontMarker = -1.5, backMarker = -3.8, workWidth = 3.0,
         maximum = 4.0, liveLat = -0.18, liveYawDeg = -1.0},
        {name = 'rear-mounted-6m', towed = false, fullX = 22, pullDist = 10, startRemaining = 3.0,
         steeringLength = 0, reverseOffset = 0, frontMarker = -2.2, backMarker = -4.5, workWidth = 6.0,
         maximum = 5.0, liveLat = -0.19, liveYawDeg = -1.0},
        {name = 'short-towed-4m', towed = true, useAIToolReverser = false, fullX = 24, pullDist = 12, startRemaining = 3.5,
         steeringLength = 3.8, reverseOffset = 5.8, frontMarker = -2.8, backMarker = -5.8, toolBack = 3.2, workWidth = 4.0,
         maximum = 5.0, liveLat = -0.19, liveYawDeg = -1.0},
        {name = 'long-towed-9m', towed = true, useAIToolReverser = true, fullX = 30, pullDist = 20, startRemaining = 4.0,
         steeringLength = 10.3, reverseOffset = 18.4, frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 9.0,
         maximum = 9.5, liveLat = -0.19, liveYawDeg = -1.0},
        {name = 'ultra-wide-15m', towed = true, useAIToolReverser = true, fullX = 30, pullDist = 20, startRemaining = 4.0,
         steeringLength = 10.3, reverseOffset = 18.4, frontMarker = -5.2, backMarker = -18.4, toolBack = 15.8, workWidth = 15.0,
         maximum = 10.0, liveLat = -0.19, liveYawDeg = -1.0}
    }
    for _, c in ipairs(cases) do
        c.fieldDataFn = function(x, _, z) return x >= 18.0 + (z or 0) * tan10 end
        c.fieldPoly = {{x = 18.0 - 100 * tan10, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 18.0 + 100 * tan10, z = 100}}
        c.surfaceFn = function(x, z) return x < 18.0 + z * tan10 and 'water' or 'ground' end
        c.cropDistFn = function(x, z) return (x - (18.0 + z * tan10)) * cos10 end
        local r = simulateBoundaryReverse(c)
        assert(r.selected, c.name .. ': selectEntry must succeed')
        assert(r.stopped and not r.realigned and not r.corrected,
                c.name .. ': must stop cleanly at selected stop without abort or pull-ahead')
        assert(r.guardZeros == 0 and not r.everBlockedSince,
                c.name .. ': live guard must not prematurely self-halt (gZero=' .. tostring(r.guardZeros) .. ')')
        assert(r.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not r.boundaryViolated,
                string.format('%s: must stay >= 0.6 m clear of water boundary, got %.3f', c.name, r.minCropDist))
    end
    -- Smart mode with flat standing crop (NO water/terrain hazard): BOTH front-mounted and long-towed
    -- raised rigs borrow flat neighbouring land cleanly with zero shortening!
    local borrowTowed = {
        name = 'long-towed-9m-borrow-crop', towed = true, useAIToolReverser = true, fullX = 30, pullDist = 20,
        startRemaining = 4.0, steeringLength = 10.3, reverseOffset = 18.4, frontMarker = -5.2, backMarker = -18.4,
        toolBack = 15.8, workWidth = 9.0, maximum = 9.5, liveLat = -0.19, liveYawDeg = -1.0,
        fieldDataFn = function(x, _, z) return x >= 18.0 + (z or 0) * tan10 end,
        fieldPoly = {{x = 18.0 - 100 * tan10, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 18.0 + 100 * tan10, z = 100}},
        fruitFn = function(x, z) if x < 18.0 + z * tan10 then return 7, 2 end return 0, 0 end,
        cropDistFn = function(x, z) return (x - (18.0 + z * tan10)) * cos10 end,
    }
    local rb = simulateBoundaryReverse(borrowTowed)
    assert(rb.selected and rb.stopped and rb.shortening < 0.20 and rb.guardZeros == 0,
            'smart mode raised towed rig must borrow flat neighbouring crop cleanly without forced shortening')
    -- Strict mode MUST still respect the 80 deg angled boundary >= 0.6 m!
    local strictFront = {
        name = 'front-mounted-6m-strict', towed = false, fullX = 20, pullDist = 10, startRemaining = 3.0,
        steeringLength = 0, reverseOffset = 0, frontMarker = 3.0, backMarker = 1.2, workWidth = 6.0,
        maximum = 4.0, liveLat = -0.14, liveYawDeg = -1.0, boundaryMode = 'strict',
        fieldDataFn = function(x, _, z) return x >= 18.0 + (z or 0) * tan10 end,
        fieldPoly = {{x = 18.0 - 100 * tan10, z = -100}, {x = 100, z = -100}, {x = 100, z = 100}, {x = 18.0 + 100 * tan10, z = 100}},
        fruitFn = function(x, z) if x < 18.0 + z * tan10 then return 7, 2 end return 0, 0 end,
        cropDistFn = function(x, z) return (x - (18.0 + z * tan10)) * cos10 end,
    }
    local rs = simulateBoundaryReverse(strictFront)
    assert(rs.selected and rs.stopped and not rs.realigned and not rs.corrected and rs.guardZeros == 0,
            'front-mounted-6m-strict must stop cleanly at strict boundary without abort')
    assert(rs.minCropDist >= CpSmartTurnEntry.boundaryGuardMargin and not rs.boundaryViolated,
            string.format('front-mounted-6m-strict: must stay >= 0.6 m clear of boundary, got %.3f', rs.minCropDist))
end)

print(string.format('Fieldwork reverse entry: %d passed', count))
