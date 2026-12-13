-- Run from the repository root, Lua 5.1.
-- Regression suite for:
-- 1. Smart-mode tractor wheel borrowing on neighbouring land (Option B: passes
--    standing crops; still enforces physical obstacles, water, slope > 15 deg,
--    terrain step > 0.3 m, excursion limit; implements keep protecting crops;
--    strict mode keeps strict field containment).
-- 2. Vanilla CP island bypass without flat-grass air wall in smart/outside modes
--    and CpFieldRouteCheck, while preserving strict mode, work-contact exclusion
--    (contains / allowsWork / allowsContact), nearHole own-field crop immunity,
--    and real island hazards (poles/trees via CpRigSweep, water, slope, step).
-- 3. Cross-segment transfer pathfinder budgets (startPathfindingToNextWaypoint &
--    startConnectingPath) and rejoin fallback (rejoinAt -> shiftEntry -> nearestEntry)
--    when the transfer target has no clear run-in.
-- 4. Corner preflight fallback when unfolded implement is raised after retreat,
--    gently curved outgoing headland planBlockedStart, and forward recovery
--    preserving full straightening run-in when attempt 1 fails on avoidFruit.

dofile('scripts/CpObject.lua')

local passed = 0
local function test(name, fn)
    local ok, err = pcall(fn)
    if not ok then
        error(string.format('[FAIL] %s: %s', name, tostring(err)), 0)
    end
    passed = passed + 1
    print('PASS ' .. name)
end

local function yes() return true end
local function no() return false end
local function noop() end

-- World / engine stubs shared across tests
g_time = 10000
g_updateLoopIndex = 1
local terrainHeightFn = function() return 0 end
local terrainNormalFn = function() return 0, 1, 0 end
local fieldDataFn = function() return true end
local fieldIdFn = function() return 41 end
local fruitFn = function() return 0, 0 end
local raycastSurfaceFn = function() return 'ground' end
local overlapHitFn = nil
local farmAccessFn = function() return true end

CollisionFlag = {
    TERRAIN = 1, WATER = 2, ROAD = 4,
    STATIC_OBJECT = 8, STATIC_WORLD = 16, TREE = 32,
    VEHICLE = 64, DYNAMIC_OBJECT = 128, TRAFFIC_VEHICLE = 256,
    PLAYER = 512, AI_BLOCKING = 1024, BUILDING = 2048,
    getHasGroupFlagSet = function(id, flag)
        if type(id) ~= 'table' then return false end
        return id.flag == flag
    end,
}
ClassIds = {TERRAIN_TRANSFORM_GROUP = 10, SHAPE = 20}
RigidBodyType = {STATIC = 1, DYNAMIC = 2, KINEMATIC = 3}
FruitType = {UNKNOWN = 0, MEADOW = 1, GRASS = 2, WHEAT = 7, CORN = 18}
FarmManager = {SPECTATOR_FARM_ID = 0}
FarmlandManager = {NOT_BUYABLE_FARM_ID = 63}
VehiclePropertyState = {MISSION = 3, OWNED = 1}
WorkAreaType = {PLOW = 1, CULTIVATOR = 2, SOWINGMACHINE = 3, STONEPICKER = 4}
Gear = {Forward = 1, Backward = -1}

g_fruitTypeManager = {
    getFruitTypeByIndex = function(_, idx)
        if idx == FruitType.WHEAT or idx == FruitType.CORN then
            return {cutStates = {[9] = true}, witheredState = 10}
        end
        return {}
    end,
}
g_farmlandManager = {
    getFarmlandIdAtWorldPosition = function() return 1 end,
    getFarmlandOwner = function() return 1 end,
    getCanAccessLandAtWorldPosition = function() return farmAccessFn() end,
}
g_missionManager = {getIsMissionWorkAllowed = function() return false end}
g_currentMission = {
    time = g_time,
    terrainRootNode = {flag = CollisionFlag.TERRAIN},
    terrainSize = 2048,
    aiSystem = {maxSlopeAngle = math.rad(15)},
    accessHandler = {canFarmAccessOtherId = function() return farmAccessFn() end},
    nodeToObject = {},
    fieldGroundSystem = {},
}

function getTerrainHeightAtWorldPos(_, x, _, z) return terrainHeightFn(x, z) end
function getTerrainNormalAtWorldPos(_, x, _, z) return terrainNormalFn(x, z) end
function getHasClassId(id, cls) return type(id) == 'table' and id.classId == cls end
function entityExists(n) return type(n) == 'table' and not n.deleted end
function getNumOfChildren(n) return (n and n.children and #n.children) or 0 end
function getChildAt(n, i) return n.children[i + 1] end
function getRigidBodyType(n) return n and n.rigidBodyType or 0 end
function getCollisionFilterMask() return 0 end
function getCollisionFilterGroup() return 0 end
function getShapeBoundingVolume() return 0, 0, 0, 0 end
function getScale() return 1, 1, 1 end
function getName(n) return n and n.name or 'node' end

local function makeNode(x, y, z, yaw, extra)
    local n = extra or {}
    n.x, n.y, n.z, n.yaw = x or 0, y or 0, z or 0, yaw or 0
    return n
end

function getWorldTranslation(n) return n.x or 0, n.y or 0, n.z or 0 end
function localToWorld(n, lx, ly, lz)
    local s, c = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
    return (n.x or 0) + lx * c + lz * s, (n.y or 0) + ly, (n.z or 0) - lx * s + lz * c
end
function worldToLocal(n, wx, wy, wz)
    local dx, dy, dz = wx - (n.x or 0), wy - (n.y or 0), wz - (n.z or 0)
    local s, c = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
    return dx * c - dz * s, dy, dx * s + dz * c
end
function localToLocal(a, b, lx, ly, lz)
    local wx, wy, wz = localToWorld(a, lx or 0, ly or 0, lz or 0)
    return worldToLocal(b, wx, wy, wz)
end
function localDirectionToWorld(n, dx, dy, dz)
    local s, c = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
    return dx * c + dz * s, dy, -dx * s + dz * c
end
function localDirectionToLocal(a, b, dx, dy, dz)
    local wx, wy, wz = localDirectionToWorld(a, dx, dy, dz)
    local s, c = math.sin(b.yaw or 0), math.cos(b.yaw or 0)
    return wx * c - wz * s, wy, wx * s + wz * c
end
function raycastClosest(x, _, z, _, _, _, _, cbName, target)
    local surf = raycastSurfaceFn(x, z)
    if surf == 'water' then
        target[cbName](target, {flag = CollisionFlag.WATER}, x, 0, z)
    elseif surf == 'road' then
        target[cbName](target, {flag = CollisionFlag.ROAD}, x, 0, z)
    elseif surf == 'ground' then
        target[cbName](target, g_currentMission.terrainRootNode, x, terrainHeightFn(x, z), z)
    end
end
function overlapBox(x, y, z, rx, ry, rz, sx, sy, sz, cbName, target)
    if overlapHitFn then
        local obj = overlapHitFn(x, y, z, sx, sy, sz)
        if obj then
            target[cbName](target, obj)
            return 1
        end
    end
    return 0
end

FSDensityMapUtil = {
    getFieldDataAtWorldPosition = function(x, _, z) return fieldDataFn(x, z) end,
    getFruitTypeIndexAtWorldPos = function(x, z) return fruitFn(x, z) end,
}
CpFieldUtil = {
    isOnField = function(x, z) return fieldDataFn(x, z) end,
    getFieldIdAtWorldPosition = function(x, z) return fieldIdFn(x, z) end,
}
CpDebug = {DBG_TURN = 1, DBG_FIELDWORK = 2, DBG_PATHFINDER = 3}
CpUtil = {
    infoVehicle = noop, debugVehicle = noop,
    createNode = function(name, x, y, z) return makeNode(x, y, z, 0, {name = name}) end,
    getName = function(v) return v and v.name or 'veh' end,
    getDefaultCollisionFlags = function() return 1 + 8 + 16 + 32 + 64 + 128 + 2048 end,
}
PathfinderUtil = {
    VehicleData = {
        getVehicle = function(self) return self.vehicle end,
        getTowedImplement = function(self) return self.towedImplement end,
        getHitchOffset = function(self) return self.hitchOffset or 0 end,
        getVehicleOverlapBoxParams = function(self) return self.vehicleOverlapBoxParams end,
        getTowedImplementOverlapBoxParams = function(self) return self.towedImplementOverlapBoxParams end,
    },
    setWorldPositionAndRotationOnTerrain = function(n, x, z, yaw)
        n.x, n.z, n.yaw = x, z, yaw
    end,
}
PathfinderUtil.VehicleData.__index = PathfinderUtil.VehicleData
PathfinderCollisionDetector = CpObject()
PathfinderCollisionDetector.NODES_TO_IGNORE = {}
function PathfinderCollisionDetector:init(vehicle, _, _, _, mask)
    self.vehicle, self.collisionMask, self.collidingShapes = vehicle, mask or 0, 0
end
function PathfinderCollisionDetector:_overlapBoxCallback()
    self.collidingShapes = (self.collidingShapes or 0) + 1
end
PathfinderConstraintInterface = CpObject()
function PathfinderConstraintInterface:resetCounts()
    self.collisionNodeCount, self.trailerCollisionNodeCount = 0, 0
end
PathfinderConstraints = CpObject(PathfinderConstraintInterface)
function PathfinderConstraints:isValidNode(node)
    local helper = makeNode(node.x, 0, -node.y, CpMathUtil.angleToGame(node.t))
    local c = self.collisionDetector:findCollidingShapes(helper, self.vehicleData.vehicle, self.vehicleData.vehicleOverlapBoxParams)
    if self.vehicleData.towedImplement then
        local hx, _, hz = localToWorld(helper, 0, 0, self.vehicleData.hitchOffset or 0)
        local th = makeNode(hx, 0, hz, CpMathUtil.angleToGame(node.tTrailer or node.t))
        c = c + self.collisionDetector:findCollidingShapes(th, self.vehicleData.towedImplement, self.vehicleData.towedImplementOverlapBoxParams)
    end
    return c == 0
end
function getWorldRotation(n) return 0, n.yaw or 0, 0 end
Utils = {overwrittenFunction = noop}
VariableWorkWidth = {}
CourseGenerator = {Headland = {boundaryIdPrefix = 'H'}, cMaxCrossTrackError = 0.2, cMaxEdgeLength = 10}
CpCourseGeneratorSettings = {
    WORK_SCOPE_FULL = 1,
    HEADLAND_CORNER_MANUAL = 0,
    getWorkScope = function() return 1 end,
    getEffectiveHeadlandCornerMode = function() return 1 end,
}
CpVehicleSettings = {
    getTurnBoundaryMode = function(s) return s and s.boundaryMode or 'smart' end,
    isSmartRaise = function() return true end,
    isSmartLower = function() return true end,
    raiseLate = function() return false end,
    lowerEarly = function() return true end,
}
AIUtil = {
    getTurningRadius = function(v) return v.turnRadius or 10 end,
    getSteeringParameters = function(v) return v.towedTool ~= nil, v.towLength or 0 end,
    getDirectionNode = function(v) return v.getAIDirectionNode and v:getAIDirectionNode() or v.rootNode end,
    getTotalLength = function(v) return v.totalLength or 6 end,
    getAttachedImplements = function(v) return v.attachedImplements or {} end,
    getFirstReversingImplementWithWheels = function(v) return v.towedTool end,
    canBackAtHeadland = yes,
    canReverse = yes,
    canBackStraight = yes,
    isStopped = yes,
    isReversing = no,
}
WorkWidthUtil = {
    getAIMarkers = function(o) return o.aiLeft, o.aiRight, o.aiBack end,
    hasWorkAreas = function(o) return o.spec_workArea ~= nil end,
    workAreaIterator = function(o)
        local list = o.spec_workArea and o.spec_workArea.workAreas or {}
        local i = 0
        return function()
            i = i + 1
            if list[i] then return i, list[i] end
        end
    end,
}
CpDemandPlanner = {
    isWorkEdge = function(c, i)
        if not c or i < 1 or i >= c:getNumberOfWaypoints() then return false end
        local a, b = c:getWaypoint(i), c:getWaypoint(i + 1)
        return not (a and a.connector) and not (b and b.connector)
    end,
}
CpFieldDemand = {
    create = function() return {kind = 'plow', farm = 1, sample = function() return 'needed' end} end,
    cropSafety = yes,
}
CpActiveWorkAreas = {
    selection = function() return true, false end,
    foldState = function() return 'open' end,
    signature = function() return 'sig', true end,
}
CpHeadlandPlanner = {measure = function(v) return v.rig end}
AIDriveStrategyFieldCourse = {}
AIDriveStrategyVineFieldWorkCourse = CpObject()
AIMessageCpBoundaryUnsafe = {new = function() return {} end}
AIMessageCpCornerIncomplete = {new = function() return {} end}
AIMessageCpWorkIncomplete = {new = function() return {} end}
AIMessageCpErrorNoPathFound = {new = function() return {} end}
FieldBoundaryDetector = {isDetectedOutline = function() return false end}

dofile('scripts/util/CpMathUtil.lua')
dofile('scripts/ai/util/CpFieldBoundaryGuard.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/turns/WorkStartHandler.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
dofile('scripts/ai/turns/HeadlandTurnCheck.lua')
dofile('scripts/ai/turns/CpCornerApproach.lua')
dofile('scripts/ai/util/CpArcWorkCheck.lua')
dofile('scripts/ai/util/CpFieldRouteCheck.lua')
dofile('scripts/ai/strategies/CpFieldWorkCoverage.lua')
dofile('scripts/ai/strategies/CpFieldArcController.lua')
dofile('scripts/ai/strategies/CpFieldWorkRecovery.lua')
dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')

local function resetEnv()
    g_time = 10000
    g_updateLoopIndex = g_updateLoopIndex + 10
    terrainHeightFn = function() return 0 end
    terrainNormalFn = function() return 0, 1, 0 end
    fieldDataFn = function() return true end
    fieldIdFn = function() return 41 end
    fruitFn = function() return 0, 0 end
    raycastSurfaceFn = function() return 'ground' end
    overlapHitFn = nil
    farmAccessFn = function() return true end
    CpFieldBoundaryGuard.clearCaches()
end

local function makeTowedRig(width, towLen)
    width = width or 9.0
    towLen = towLen or 10.2
    local tractorNode = makeNode(0, 0, 0, math.pi / 2, {name = 'tractor'})
    local hitchNode = makeNode(-2.2, 0, 0, math.pi / 2, {name = 'hitch'})
    local toolNode = makeNode(-towLen, 0, 0, math.pi / 2, {name = 'tool'})
    local tool = {
        name = 'TowedRipper',
        rootNode = toolNode,
        steeringAxleNode = toolNode,
        size = {width = width, length = 4.0, height = 1.6, widthOffset = 0, lengthOffset = 0},
        aiLeft = makeNode(-5.2, 0, -width / 2, math.pi / 2),
        aiRight = makeNode(-5.2, 0, width / 2, math.pi / 2),
        aiBack = makeNode(-towLen - 2.0, 0, 0, math.pi / 2),
        getActiveInputAttacherJoint = function() return {node = hitchNode} end,
        getAttacherVehicle = function() return nil end,
    }
    local tractor = {
        name = 'Tractor',
        isServer = true,
        rootNode = tractorNode,
        turnRadius = 10.0,
        towLength = towLen,
        towedTool = tool,
        attachedImplements = {{object = tool}},
        size = {width = 2.8, length = 5.4, height = 3.2, widthOffset = 0, lengthOffset = 0},
        getActiveFarm = function() return 1 end,
        getRootVehicle = function(self) return self end,
        getAIDirectionNode = function(self) return self.rootNode end,
        getChildVehicles = function(self) return {self, tool} end,
        getCpSettings = function(self) return self.settings end,
        getCourseGeneratorSettings = function() return {} end,
        settings = {boundaryMode = 'smart'},
    }
    tool.getAttacherVehicle = function() return tractor end
    tool.getRootVehicle = function() return tractor end
    local geom = {
        vehicle = tractor,
        tool = tool,
        direction = tractorNode,
        margin = 0,
        reach = 12,
        turnRadius = 10,
        hitchX = 0,
        hitchZ = -2.2,
        axleLength = towLen - 2.2,
        boxes = {
            {part = 'tractor', trailer = false, front = 2.8, back = -2.6, left = 1.4, right = -1.4, bottomY = 0.2, topY = 3.2},
            {part = 'tool', trailer = true, front = -3.0, back = -9.5, left = width / 2, right = -width / 2, bottomY = 0.2, topY = 1.6},
        },
    }
    geom.fixed = {geom.boxes[1]}
    geom.trailing = {geom.boxes[2]}
    return tractor, tool, geom
end

--------------------------------------------------------------------------------
-- 1. Smart mode: tractor wheels borrow neighbouring land regardless of crop,
--    while physical obstacles / water / slope / terrain step / excursion limit
--    and implement crop protection & strict mode remain strictly enforced.
--------------------------------------------------------------------------------
test('Task 1: smart tractor wheels borrow neighbouring farmland with standing crops while real hazards & tool crop protection remain strict', function()
    resetEnv()
    local tractor, _, geom = makeTowedRig(9.0, 10.2)
    -- Assigned field 41: x in [0..100], z in [-50..50].
    -- Neighbouring field 42: x in [-40..0), z in [-50..50] with standing wheat & corn!
    local field41 = {{x = 0, z = -50}, {x = 100, z = -50}, {x = 100, z = 50}, {x = 0, z = 50}}
    fieldDataFn = function(x, z) return x >= -40 and x <= 100 and z >= -50 and z <= 50 end
    fieldIdFn = function(x) return x >= 0 and 41 or 42 end
    fruitFn = function(x)
        if x < 0 then return FruitType.CORN, 4 end
        return FruitType.WHEAT, 8
    end

    local smartGuard = CpFieldBoundaryGuard(tractor, geom, 'smart', field41, {})
    local strictGuard = CpFieldBoundaryGuard(tractor, geom, 'strict', field41, {})

    -- Tractor nose/front wheels protrude 3.5 m into neighbouring field 42 (x in [-3.5..+1.9]),
    -- while towed implement stays completely inside field 41 (x in [2.0..8.5], facing -X -> t = pi).
    local tractorBorrowPose = {x = -0.7, y = 0, t = math.pi, tTrailer = math.pi}
    assert(smartGuard:checkPose(tractorBorrowPose) == true,
            'smart checkPose must allow tractor wheels to borrow neighbouring field with standing crop')
    assert(smartGuard:checkPoseCoarse(tractorBorrowPose) == true,
            'smart checkPoseCoarse must allow tractor wheels to borrow neighbouring field with standing crop')

    -- Strict mode MUST STILL reject tractor wheels on neighbouring field!
    local okStrict, hitStrict = strictGuard:checkPose(tractorBorrowPose)
    assert(okStrict == false and hitStrict and hitStrict.kind == 'boundary',
            'strict mode must still block tractor wheels on neighbouring land')
    local okStrictC = strictGuard:checkPoseCoarse(tractorBorrowPose)
    assert(okStrictC == false, 'strict coarse must still block tractor wheels on neighbouring land')

    -- Raised/transporting implement (part='tool') in smart mode ALSO borrows flat
    -- neighbouring farmland regardless of standing crop (e.g. Corner 21 reversing),
    -- while strict mode AND work-contact permission (allowsWork/allowsContact) STILL reject!
    local toolInCropPose = {x = 10.0, y = 0, t = 0, tTrailer = 0} -- rear tool spans x = -1.7..+4.8 (in field 42 crop!)
    assert(smartGuard:checkPose(toolInCropPose) == true,
            'smart mode physical passage must allow raised implement to borrow flat neighbouring field with standing crop')
    assert(smartGuard:checkPoseCoarse(toolInCropPose) == true,
            'smart coarse physical passage must allow raised implement to borrow flat neighbouring field with standing crop')
    assert(strictGuard:checkPose(toolInCropPose) == false,
            'strict mode must still block implement from leaving assigned field')
    assert(strictGuard:checkPoseCoarse(toolInCropPose) == false,
            'strict coarse must still block implement from leaving assigned field')

    -- Tractor wheels borrowing neighbouring land MUST STILL reject water, steep slope, terrain step, and excursion limit!
    for _, hazard in ipairs({
        {name = 'water', setup = function() raycastSurfaceFn = function(x) return x < -1.0 and 'water' or 'ground' end end},
        {name = 'slope', setup = function() terrainNormalFn = function(x) if x < -1.0 then return 0.45, 0.89, 0 end return 0, 1, 0 end end},
        {name = 'terrain step', setup = function() terrainHeightFn = function(x) return x < -1.0 and 0.65 or 0 end end},
    }) do
        resetEnv()
        fieldDataFn = function(x, z) return x >= -40 and x <= 100 and z >= -50 and z <= 50 end
        fieldIdFn = function(x) return x >= 0 and 41 or 42 end
        fruitFn = function(x) return x < 0 and FruitType.CORN or FruitType.WHEAT, 4 end
        hazard.setup()
        local gHaz = CpFieldBoundaryGuard(tractor, geom, 'smart', field41, {})
        local okH, hitH = gHaz:checkPose(tractorBorrowPose)
        assert(okH == false and hitH and hitH.reason == hazard.name,
                'smart tractor wheels must still reject ' .. hazard.name .. ', got ' .. tostring(hitH and hitH.reason))
        local okHC, hitHC = gHaz:checkPoseCoarse(tractorBorrowPose)
        assert(okHC == false and hitHC and hitHC.reason == hazard.name,
                'smart coarse tractor wheels must still reject ' .. hazard.name)
    end

    -- Excursion limit (> reach = 10 m) MUST STILL block tractor driving deep into neighbouring land!
    resetEnv()
    fieldDataFn = function(x, z) return x >= -40 and x <= 100 and z >= -50 and z <= 50 end
    fieldIdFn = function(x) return x >= 0 and 41 or 42 end
    local gExc = CpFieldBoundaryGuard(tractor, geom, 'smart', field41, {})
    local okExc, hitExc = gExc:checkPose({x = -12.0, y = 0, t = math.pi, tTrailer = math.pi})
    assert(okExc == false and hitExc and hitExc.reason == 'excursion limit',
            'smart tractor wheels must still respect excursion limit')

    -- Work permission MUST NEVER permit working on neighbouring field!
    assert(smartGuard:allowsWork(-2.0, 0) == false, 'allowsWork must reject neighbouring field')
    assert(smartGuard:allowsContact(-2.0, 0) == false, 'allowsContact must reject neighbouring field')
end)

--------------------------------------------------------------------------------
-- 2. Vanilla CP island bypass: flat obstacle-free grass rim passes in smart &
--    outside modes (and CpFieldRouteCheck emits no false island warning), while
--    real island hazards (electric pole via CpRigSweep, water, slope, step,
--    deep excursion), strict mode, and work contact exclusion remain strict.
--------------------------------------------------------------------------------
test('Task 2: island flat-grass rim passes in smart/outside & route preview while poles/water/slope/step, strict mode & work contact stay blocked', function()
    resetEnv()
    local tractor, _, geom = makeTowedRig(9.0, 10.2)
    local fieldPoly = {{x = 0, z = -100}, {x = 200, z = -100}, {x = 200, z = 100}, {x = 0, z = 100}}
    -- Small 10x10 m island inside field 41 at x in [95..105], z in [-5..5]
    local islandPoly = {{x = 95, z = -5}, {x = 105, z = -5}, {x = 105, z = 5}, {x = 95, z = 5}}
    local inIsland = function(x, z) return x >= 95 and x <= 105 and z >= -5 and z <= 5 end
    fieldDataFn = function(x, z)
        return x >= 0 and x <= 200 and z >= -100 and z <= 100 and not inIsland(x, z)
    end
    fieldIdFn = function() return 41 end
    -- Assigned field has standing wheat (growth=8) right up to the island rim;
    -- island itself has wild grass!
    fruitFn = function(x, z)
        if inIsland(x, z) then return FruitType.GRASS, 2 end
        return FruitType.WHEAT, 8
    end

    local smartGuard = CpFieldBoundaryGuard(tractor, geom, 'smart', fieldPoly, {islandPoly})
    local strictGuard = CpFieldBoundaryGuard(tractor, geom, 'strict', fieldPoly, {islandPoly})
    local outsideGuard = CpFieldBoundaryGuard(tractor, geom, 'outside', fieldPoly, {islandPoly})

    -- Rig bypasses island along z = 7.5 (tractor center on field at z = 7.5, y = -7.5;
    -- 9 m rear tool wing spans z = [3.0..12.0], grazing 2 m over the flat grass island rim
    -- AND crossing the 5 mm nearHole wheat rim on its own field!).
    local bypassPose = {x = 108.0, y = -7.5, t = 0, tTrailer = 0}
    assert(smartGuard:checkPose(bypassPose) == true,
            'smart checkPose must allow flat grass island rim bypass (including wild grass & own-field nearHole wheat)')
    assert(smartGuard:checkPoseCoarse(bypassPose) == true,
            'smart checkPoseCoarse must allow flat grass island rim bypass')
    assert(outsideGuard:checkPose(bypassPose) == true, 'outside checkPose must allow island rim bypass')
    assert(outsideGuard:checkPoseCoarse(bypassPose) == true, 'outside checkPoseCoarse must allow island rim bypass')

    -- Strict mode MUST STILL block island rim bypass!
    local okS, hitS = strictGuard:checkPose(bypassPose)
    assert(okS == false and hitS and hitS.reason == 'island', 'strict mode must still block island bypass')
    local okSC, hitSC = strictGuard:checkPoseCoarse(bypassPose)
    assert(okSC == false and hitSC and hitSC.reason == 'island', 'strict coarse must still block island bypass')

    -- Work permission: contains & allowsWork MUST strictly reject island;
    -- allowsContact rejects non-field-limited / consuming tools and strict mode,
    -- while allowing 'inert' non-destructive overhang for field-limited tools in smart mode!
    assert(smartGuard:contains(100, 0) == false, 'contains must reject inside island')
    local acOk, acWhy = smartGuard:allowsContact(100, 0)
    assert(acOk == false and acWhy == 'island', 'allowsContact without proven field-limit must reject island')
    local limitedTool = {getPlowLimitToField = yes, getIsAccessibleAtWorldPosition = yes}
    local limitedReader = {kind = 'plow', farm = 1, tool = limitedTool, areaType = WorkAreaType.PLOW}
    local acInert, acInertWhy = smartGuard:allowsContact(100, 0, limitedReader, 0, true)
    assert(acInert == true and acInertWhy == 'inert',
            'smart mode allowsContact must return inert for field-limited tool grazing non-field island grass')
    local acStrict, acStrictWhy = strictGuard:allowsContact(100, 0, limitedReader, 0, true)
    assert(acStrict == false and acStrictWhy == 'island', 'strict mode allowsContact must still reject island')
    local createFieldsTool = {getPlowLimitToField = no, getPlowForceLimitToField = no}
    local createReader = {kind = 'plow', farm = 1, tool = createFieldsTool, areaType = WorkAreaType.PLOW}
    local acCreate, acCreateWhy = smartGuard:allowsContact(100, 0, createReader, 0, true)
    assert(acCreate == false and acCreateWhy == 'island', 'create-fields plow must still be blocked from island')

    -- Real hazards inside the island (water pond, steep slope, terrain step) MUST STILL block in smart mode!
    for _, hazard in ipairs({
        {name = 'water', setup = function() raycastSurfaceFn = function(x, z) return inIsland(x, z) and 'water' or 'ground' end end},
        {name = 'slope', setup = function() terrainNormalFn = function(x, z) if inIsland(x, z) then return 0.5, 0.85, 0 end return 0, 1, 0 end end},
        {name = 'terrain step', setup = function() terrainHeightFn = function(x, z) return (inIsland(x, z) and z <= 3.5) and 0.8 or 0 end end},
    }) do
        resetEnv()
        fieldDataFn = function(x, z) return x >= 0 and x <= 200 and z >= -100 and z <= 100 and not inIsland(x, z) end
        fieldIdFn = function() return 41 end
        fruitFn = function(x, z) return inIsland(x, z) and FruitType.GRASS or FruitType.WHEAT, 2 end
        hazard.setup()
        local gHaz = CpFieldBoundaryGuard(tractor, geom, 'smart', fieldPoly, {islandPoly})
        local okH, hitH = gHaz:checkPose(bypassPose)
        assert(okH == false and hitH and hitH.reason == hazard.name,
                'smart mode must block ' .. hazard.name .. ' inside island, got ' .. tostring(hitH and hitH.reason))
        local okHC, hitHC = gHaz:checkPoseCoarse(bypassPose)
        assert(okHC == false and hitHC and hitHC.reason == hazard.name,
                'smart coarse must block ' .. hazard.name .. ' inside island')
    end

    -- Real physical obstacle (electric pole) inside island MUST STILL block via CpRigSweep in ALL modes!
    resetEnv()
    fieldDataFn = function(x, z) return x >= 0 and x <= 200 and z >= -100 and z <= 100 and not inIsland(x, z) end
    local poleNode = {name = 'electricityPole02', classId = ClassIds.SHAPE, flag = CollisionFlag.STATIC_OBJECT}
    overlapHitFn = function(x, _, z, sx, _, sz)
        if math.abs(x - 100) <= sx + 0.5 and math.abs(z - 4.0) <= sz + 0.5 then
            return poleNode
        end
    end
    local function attachSweepGeom(sweep, g)
        sweep.available = true
        sweep.geometry = g
        sweep.constraints.vehicleData.vehicleOverlapBoxParams = g.fixed
        sweep.constraints.vehicleData.towedImplementOverlapBoxParams = g.trailing
        sweep.constraints.vehicleData.towedImplement = g.tool
        sweep.constraints.vehicleData.hitchOffset = g.hitchZ
        sweep.constraints.collisionDetector.ownNodes = {}
        return sweep
    end
    for _, mode in ipairs({'smart', 'outside', 'strict'}) do
        tractor.settings.boundaryMode = mode
        local sweep = attachSweepGeom(CpRigSweep(tractor, mode ~= 'outside'), geom)
        sweep.boundary = CpFieldBoundaryGuard(tractor, geom, mode, fieldPoly, {islandPoly})
        local okP, hitP = sweep:checkPose(bypassPose)
        assert(okP == false and hitP and hitP.kind == 'stationary',
                mode .. ': physical electric pole inside island must still block via CpRigSweep, got ' .. tostring(hitP and hitP.kind))
    end

    -- CpFieldRouteCheck corner callback: zero false ISLAND advisory in smart/outside,
    -- STILL flags ISLAND in strict mode!
    resetEnv()
    fieldDataFn = function(x, z) return x >= 0 and x <= 200 and z >= -100 and z <= 100 and not inIsland(x, z) end
    local boundaryMath = CpMathUtil.pointsFromGame(fieldPoly)
    for _, mode in ipairs({'smart', 'outside', 'strict'}) do
        local rig = {width = 9, requiredRadius = 10, radius = 10, frontMarker = -5.2, backMarker = -18.4,
                towLength = 10.2, boundaryMode = mode, toolOffsetX = 0}
        tractor.settings.boundaryMode = mode
        local rc = CpFieldRouteCheck(tractor, rig, boundaryMath, {islandPoly}, fieldPoly)
        rc.previous, rc.risk, rc.overhang = {}, 0, false
        local box = geom.boxes[2]
        -- Emit two poses sweeping box across island rim (x in [96..102], y = -z in [-6..0])
        local corners1 = {{96, -3}, {102, -3}, {102, -6}, {96, -6}}
        for _, pt in ipairs(corners1) do rc.corner(pt[1], pt[2], box) end
        local corners2 = {{97, -3}, {103, -3}, {103, -6}, {97, -6}}
        for _, pt in ipairs(corners2) do rc.corner(pt[1], pt[2], box) end
        if mode == 'strict' then
            assert(rc.risk == 3, 'strict CpFieldRouteCheck must flag ISLAND risk (3), got ' .. tostring(rc.risk))
        else
            assert(rc.risk == 0, mode .. ' CpFieldRouteCheck must NOT emit false geometric ISLAND warning, got ' .. tostring(rc.risk))
        end
    end
end)

--------------------------------------------------------------------------------
-- 3. Cross-segment transfer budgets (startPathfindingToNextWaypoint &
--    startConnectingPath) and rejoinAt fallback when wp 1235 has no clear run-in.
--------------------------------------------------------------------------------
test('Task 3A/3B: transfer pathfinder sets compact budgets and preserves recovery.rejoin to shift past blocked wp 1235', function()
    resetEnv()
    local capturedCtxs = {}
    PathfinderContext = function(v)
        local ctx = {vehicle = v}
        for _, m in ipairs({'allowReverse', 'ignoreFruit', 'mustBeAccurate', 'preferredPath',
                'offFieldPenalty', 'boundaryGuard', 'maxIterations', 'yieldMs', 'maxTimeMs'}) do
            ctx[m] = function(self, val) self['_' .. m] = val return self end
        end
        capturedCtxs[#capturedCtxs + 1] = ctx
        return ctx
    end
    RowStartOrFinishContext = function(v, c, sIx, eIx)
        local wp = c:getWaypoint(eIx)
        local n = makeNode(wp.x, 0, wp.z, math.pi / 2)
        return {
            turnStartWpIx = sIx, turnEndWpIx = eIx, turnEndWp = wp, workStartNode = n,
            getTurnEndNodeAndOffsets = function() return n, -12 end,
        }
    end
    Course = setmetatable({
        createFromNode = function(_, n, _, first, last)
            return {points = {makeNode(n.x + first, 0, n.z), makeNode(n.x + last, 0, n.z)},
                    getNumberOfWaypoints = function(self) return #self.points end}
        end,
    }, {__call = function(_, _, pts) return {points = pts, getNumberOfWaypoints = function(self) return #self.points end} end})

    local wps = {}
    for i = 1, 1250 do
        local x = (i - 1234) * 5
        wps[i] = {
            x = x, z = 0, angle = 90, dx = 1, dz = 0, dToNext = 5,
            connector = (i == 1244 or i == 1245),
            getPosition = function(self) return self.x, 0, self.z end,
            getBoundaryId = function() return 'H' end,
            attributes = {isIslandBypass = no, isIslandHeadland = no},
        }
    end
    local mainCourse = {
        getWaypoint = function(_, i) return wps[i] end,
        getWaypointPosition = function(_, i) return wps[i].x, 0, wps[i].z end,
        getNumberOfWaypoints = function() return #wps end,
        getDistanceBetweenWaypoints = function(_, a, b) return math.abs(wps[b].x - wps[a].x) end,
        isOnConnectingPath = function(_, i) return wps[i] and wps[i].connector or false end,
        isTurnStartAtIx = no,
        isHeadlandTurnAtIx = no,
        setNodeToWaypoint = function(_, out, i) out.x, out.z, out.yaw = wps[i].x, wps[i].z, math.pi / 2 end,
    }

    local tractor = {
        rootNode = makeNode(-20, 0, 0, math.pi / 2),
        turnRadius = 10, towLength = 10.2,
        getAIDirectionNode = function(self) return self.rootNode end,
        getCpSettings = function(self) return self.settings end,
        settings = {avoidFruit = {getValue = yes}},
        stopCurrentAIJob = function() error('must NOT abort when downstream wp 1236 has clear run-in!') end,
    }
    local stoppedReason = nil
    local s = setmetatable({
        vehicle = tractor,
        settings = tractor.settings,
        fieldWorkCourse = mainCourse,
        course = mainCourse,
        workWidth = 9,
        turningRadius = 10,
        frontMarkerDistance = -5.2,
        backMarkerDistance = -18.4,
        alignmentAttempts = 0,
        states = AIDriveStrategyFieldWorkCourse.myStates,
        state = AIDriveStrategyFieldWorkCourse.myStates.WORKING,
        turnNodes = {},
        pathfinderController = {
            registerListeners = noop,
            findPathToNode = noop,
            cancel = noop,
            retry = noop,
        },
        getWorkWidth = function(self) return self.workWidth end,
        getFrontAndBackMarkers = function(self) return self.frontMarkerDistance, self.backMarkerDistance end,
        getTurnEndSideOffset = function() return 0 end,
        getTurnEndForwardOffset = function() return 0 end,
        getAllowReversePathfinding = no,
        getLoweringDurationMs = function() return 500 end,
        getWorkStartApproachOffset = function() return -12 end,
        isTurnOnFieldActive = yes,
        resetApproachOffset = noop,
        setMaxSpeed = noop,
        raiseImplements = noop,
        startCourse = noop,
        debug = noop,
        info = noop,
        -- wp 1235 (x=5) has NO clear run-in; wp 1236 (x=10) and beyond DO have clear run-in!
        limitWorkStartApproach = function(_, node, offset)
            if node.x <= 6 then return nil end
            return offset
        end,
    }, {__index = AIDriveStrategyFieldWorkCourse})

    s.recovery = setmetatable({
        s = s, vehicle = tractor, main = mainCourse,
        guard = {reset = noop},
        coverage = {pendingCount = function() return 0 end},
        stop = function(_, why) stoppedReason = why end,
    }, {__index = CpFieldWorkRecovery})

    -- Simulate FinishRowOnly callback after continueTurn cleared self.rejoin = nil
    s.recovery.rejoin = nil
    s:startPathfindingToNextWaypoint(1234)
    local ctx1 = capturedCtxs[#capturedCtxs]
    assert(ctx1._yieldMs == 5 and ctx1._maxTimeMs == 3000 and ctx1._maxIterations >= 3500 and ctx1._maxIterations <= 18000,
            'startPathfindingToNextWaypoint must set compact yieldMs/maxTimeMs/maxIterations budget')

    -- Transfer pathfinder fails on last retry -> must initialize recovery.rejoin via rejoinAt(1235)
    s:onPathfindingFailedToNextWaypoint(s.pathfinderController, ctx1, true, 1)
    assert(s.recovery.rejoin ~= nil and s.recovery.rejoin.origin == 1235 and s.recovery.rejoin.ix == 1235,
            'onPathfindingFailedToNextWaypoint must initialize recovery.rejoin at wp 1235')
    assert(s.turnContext.forwardOnlyRecovery == true, 'transfer fallback must stay forwardOnlyRecovery')

    -- Now planWorkStartApproach tries wp 1235 -> hits No clear run-in -> MUST shift to wp 1236 (NOT abort!)
    s:planWorkStartApproach()
    assert(stoppedReason == nil, 'must NOT stop when wp 1236 is clear downstream: ' .. tostring(stoppedReason))
    assert(s.recovery.rejoin.ix == 1236 and s.recovery.rejoin.pending == true,
            'blocked wp 1235 must shift cleanly to wp 1236, got ix=' .. tostring(s.recovery.rejoin.ix))

    -- Also verify startConnectingPath sets budget and initializes rejoin on failure
    s.recovery.rejoin = nil
    s:startConnectingPath(1243)
    local ctx2 = capturedCtxs[#capturedCtxs]
    assert(ctx2._yieldMs == 5 and ctx2._maxTimeMs == 3000 and ctx2._maxIterations >= 3500,
            'startConnectingPath must also set compact yieldMs/maxTimeMs/maxIterations budget')
    s:onPathfindingFailedToConnectingPathEnd(s.pathfinderController, ctx2, true, 1)
    assert(s.recovery.rejoin ~= nil and s.recovery.rejoin.origin == 1246,
            'connecting path failure must also initialize recovery.rejoin at target wp 1246')
end)

--------------------------------------------------------------------------------
-- 4. Corner 252 fixes:
--    (a) CpFieldArcController:cornerPlan falls back from active -> static when
--        unfolded implement is raised after retreat (still rejects folded);
--    (b) CpFieldWorkCoverage:planBlockedStart allows gentle headland curvature
--        (<= 6 deg / 0.5 m) while rejecting real bends (> 6 deg);
--    (c) Forward recovery preserves full straightening run-in when attempt 1
--        failed on avoidFruit, and caches corner.ignoreFruit for next candidate.
--------------------------------------------------------------------------------
test('Task 3C: raised corner preflight fallback, gentle-curve planBlockedStart, and forward recovery run-in preservation', function()
    resetEnv()
    -- (a) CpFieldArcController:cornerPlan fallback when raised vs folded
    local measureModes = {}
    local origMeasure = CpArcWorkCheck.measure
    local origProfile = CpArcWorkCheck.straightProfile
    local origCheckClear = CpFieldRouteCheck.checkCornerClearance
    local origCheckTan = CpFieldRouteCheck.checkTangents
    local origSweepCtor = CpRigSweep
    local foldedFlag = false
    CpArcWorkCheck.measure = function(_, _, _, mode)
        measureModes[#measureModes + 1] = mode
        if foldedFlag then
            return nil, {complete = false, folded = true, consuming = false, unknownOperation = false}
        end
        if mode == true then
            return nil, {complete = false, folded = false, consuming = false, unknownOperation = false}
        end
        return {{x = -4.5, z = -10, ax = 9, az = 0, bx = 0, bz = 5, det = 45, kind = 1}},
                {complete = true, folded = false, consuming = false, unknownOperation = false}
    end
    CpArcWorkCheck.straightProfile = function() return {bands = {}, lo = -4.5, hi = 4.5, front = -5.2, back = -10.3} end
    CpFieldRouteCheck.checkCornerClearance = function() return true, nil, {shortening = 5.0, lift = 1.0} end
    CpFieldRouteCheck.checkTangents = function() return true end
    CpRigSweep = function()
        return {available = true, geometry = {}, boundary = {allowsContact = yes}}
    end

    local cornerWps = {
        {x = 0, z = 10, isHeadlandTurn = no},
        {x = 0, z = 5, isHeadlandTurn = no},
        {x = 0, z = 0, isHeadlandTurn = yes},
        {x = 5, z = 0, isHeadlandTurn = no},
        {x = 15, z = 0, isHeadlandTurn = no},
    }
    local arcCourse = {
        headlandClockwise = true,
        getNumberOfWaypoints = function() return #cornerWps end,
        getWaypoint = function(_, i) return cornerWps[i] end,
        getOffset = function() return 0 end,
    }
    local arcCtrl = setmetatable({
        vehicle = {turnRadius = 10},
        course = arcCourse,
        mode = 1,
        boundaryMode = 'smart',
        margin = 0,
        rig = {width = 9, rigLength = 15},
        s = {
            settings = {}, workWidth = 9,
            demand = {reader = {kind = 'plow'}},
            isTurnOnFieldActive = yes,
            debug = noop,
        },
    }, {__index = CpFieldArcController})
    local tc = {
        turnEndWpIx = 3,
        beforeTurnStartWp = cornerWps[1],
        turnStartWp = cornerWps[2],
        turnEndWp = cornerWps[3],
        afterTurnEndWp = cornerWps[4],
        frontMarkerDistance = -5.2,
        backMarkerDistance = -18.4,
    }
    local plan = arcCtrl:cornerPlan(tc)
    assert(plan and plan.shortening == 5.0 and measureModes[1] == true and measureModes[2] == false,
            'raised unfolded implement must fall back from active -> static preflight')
    measureModes, foldedFlag = {}, true
    local foldedPlan = arcCtrl:cornerPlan(tc)
    assert(foldedPlan == nil and #measureModes == 1, 'folded implement must NOT fall back to static preflight')

    CpArcWorkCheck.measure = origMeasure
    CpArcWorkCheck.straightProfile = origProfile
    CpFieldRouteCheck.checkCornerClearance = origCheckClear
    CpFieldRouteCheck.checkTangents = origCheckTan
    CpRigSweep = origSweepCtor

    -- (b) CpFieldWorkCoverage:planBlockedStart on gently curved outgoing headland (2.5 deg -> lat ~0.22 m)
    --     vs sharp bend (15 deg -> rejected!)
    local gentleWps = {
        {x = -5, z = 0, isHeadlandTurn = no},
        {x = 0, z = 0, isHeadlandTurn = yes},
        {x = 2.8, z = 0, isHeadlandTurn = no},
        {x = 6.0, z = 0.14, isHeadlandTurn = no},   -- ~2.5 deg gentle headland curve (previously chopped by lat > 0.1!)
        {x = 10.0, z = 0.30, isHeadlandTurn = no},  -- ~2.3 deg gentle curve
        {x = 14.0, z = 0.44, isHeadlandTurn = no},
    }
    local function makeCurveCourse(list)
        return {
            getNumberOfWaypoints = function() return #list end,
            getWaypoint = function(_, i) return list[i] end,
            getWaypointPosition = function(_, i) return list[i].x, 0, list[i].z end,
            getOffset = function() return 0 end,
            isHeadlandTurnAtIx = function(_, i) return list[i] and list[i]:isHeadlandTurn() or false end,
        }
    end
    local covGentle = setmetatable({
        vehicle = {}, course = makeCurveCourse(gentleWps), width = 9,
        profile = {
            axis = {x = 0, z = 0, dx = 0, dz = 1},
            areas = {{x = -4.5, z = -10.327, ax = 9, az = 0, bx = 0, bz = 5.127, det = 46.143, kind = 1, verified = true}},
            kinds = {[1] = true},
        },
    }, {__index = CpFieldWorkCoverage})
    local startNode = makeNode(-4.5, 0, 0, math.pi / 2)
    local pGentle, rGentle = covGentle:planBlockedStart(2, startNode, math.pi / 2, -5.2, 6.218, 4.828, 9)
    assert(pGentle ~= nil and math.abs(pGentle.excess - 1.390) < 0.01,
            'gentle 2.5 deg headland curve must allow Corner 252 +1.390 m blocked start, got: ' .. tostring(rGentle))

    -- Sharp 15 deg bend right after wp 2 MUST still be rejected!
    local sharpWps = {
        {x = -5, z = 0, isHeadlandTurn = no},
        {x = 0, z = 0, isHeadlandTurn = yes},
        {x = 2.0, z = 0, isHeadlandTurn = no},
        {x = 6.0, z = 1.2, isHeadlandTurn = no}, -- 16.7 deg sharp bend -> stops reach at 2.0 m < frontMarkerS + 0.3
    }
    covGentle.course = makeCurveCourse(sharpWps)
    local pSharp = covGentle:planBlockedStart(2, startNode, math.pi / 2, -5.2, 6.218, 4.828, 9)
    assert(pSharp == nil, 'sharp 16 deg bend must still be rejected by planBlockedStart')

    -- (c) Forward recovery Attempt 1 (avoidFruit=true) fails -> Attempt 2 switches
    --     ignoreFruit=true and MUST keep full clear offset (NOT shrink by lead/2),
    --     AND subsequent candidate on same corner starts directly with ignoreFruit=true!
    local calls = {}
    PathfinderContext = function(v)
        local ctx = {vehicle = v}
        for _, m in ipairs({'allowReverse', 'ignoreFruit', 'mustBeAccurate', 'offFieldPenalty',
                'boundaryGuard', 'maxIterations', 'yieldMs', 'maxTimeMs'}) do
            ctx[m] = function(self, val) self['_' .. m] = val return self end
        end
        return ctx
    end
    local wp258 = makeNode(20.1, 0, 0, math.pi / 2)
    local wp259 = makeNode(25.6, 0, 0, math.pi / 2)
    local cornerCtx = {turnEndWpIx = 252}
    local strat = setmetatable({
        vehicle = {
            rootNode = makeNode(0, 0, 20, 0),
            turnRadius = 10, towLength = 10.2, towedTool = {},
            getAIDirectionNode = function(self) return self.rootNode end,
            getCpSettings = function(self) return self.settings end,
            settings = {avoidFruit = {getValue = yes}},
        },
        settings = {avoidFruit = {getValue = yes}},
        workWidth = 9, turningRadius = 10,
        frontMarkerDistance = -5.2, backMarkerDistance = -18.4,
        alignmentAttempts = 1,
        states = AIDriveStrategyFieldWorkCourse.myStates,
        state = AIDriveStrategyFieldWorkCourse.myStates.STOPPING_TO_REALIGN,
        turnContext = {turnStartWpIx = 258, turnEndWpIx = 258, workStartNode = wp258, forwardOnlyRecovery = true},
        fieldWorkCourse = {getWaypoint = function() return wp258 end},
        turnNodes = {},
        getWorkWidth = function() return 9 end,
        getAllowReversePathfinding = no,
        getWorkStartApproachOffset = function() return -12 end,
        getLoweringDurationMs = function() return 500 end,
        isTurnOnFieldActive = no,
        resetApproachOffset = noop,
        setMaxSpeed = noop,
        raiseImplements = noop,
        debug = noop,
        info = noop,
        inspectCornerEntry = function() return {finish = 5.2, required = 28.0} end,
        -- Boundary behind Corner 252 allows staging back to -17.2 m behind wp 258 (full 22.4 m run-in)
        limitWorkStartApproach = function() return -17.2 end,
        pathfinderController = {
            cancel = noop,
            registerListeners = noop,
            findPathToNode = function(_, ctx, target, _, zOff)
                calls[#calls + 1] = {ignoreFruit = ctx._ignoreFruit, offset = zOff, target = target}
            end,
            getCurrentContext = function() return nil end,
        },
    }, {__index = AIDriveStrategyFieldWorkCourse})
    strat.recovery = {
        rejoin = {origin = 252, ix = 258, corner = cornerCtx},
        reserveApproach = yes,
        stop = function(_, why) error('unexpected stop: ' .. tostring(why)) end,
    }
    -- Attempt 1 on wp 258: avoidFruit=true -> ignoreFruit=false, offset=-17.2
    strat:planWorkStartApproach()
    assert(#calls == 1 and calls[1].ignoreFruit == false and math.abs(calls[1].offset - (-17.2)) < 0.01,
            'Attempt 1 must use avoidFruit=true and full clear offset -17.2')

    -- Attempt 1 fails (No path found) -> onWorkStartApproachFound caches corner.ignoreFruit=true
    -- and calls requestWorkStartRealignment preserving firstAttemptIgnoredFruit=false!
    RowStartOrFinishContext = function(_, _, sIx, eIx)
        return {turnStartWpIx = sIx, turnEndWpIx = eIx, workStartNode = wp258}
    end
    strat:onWorkStartApproachFound(strat.pathfinderController, false, nil)
    assert(cornerCtx.ignoreFruit == true, 'failed avoidFruit attempt 1 must cache corner.ignoreFruit=true')
    assert(strat.alignmentAttempts == 2 and strat.turnContext.firstAttemptIgnoredFruit == false,
            'requestWorkStartRealignment must preserve firstAttemptIgnoredFruit=false on retry')

    -- Attempt 2 on wp 258: switches to ignoreFruit=true AND keeps FULL offset = -17.2 (NO -5.1 m shrinkage!)
    strat:planWorkStartApproach()
    assert(#calls == 2 and calls[2].ignoreFruit == true and math.abs(calls[2].offset - (-17.2)) < 0.01,
            'Attempt 2 after avoidFruit failure must keep full -17.2 m run-in, got ' .. tostring(calls[2].offset))

    -- Shift to wp 259 (Attempt 1): starts IMMEDIATELY with ignoreFruit=true and full offset!
    strat.alignmentAttempts = 1
    strat.turnContext = {turnStartWpIx = 259, turnEndWpIx = 259, workStartNode = wp259, forwardOnlyRecovery = true}
    strat.recovery.rejoin.ix = 259
    strat:planWorkStartApproach()
    assert(#calls == 3 and calls[3].ignoreFruit == true and math.abs(calls[3].offset - (-17.2)) < 0.01,
            'Next candidate wp 259 must start immediately with cached corner.ignoreFruit=true and full run-in')

    -- If Attempt 1 on wp 259 ALREADY had ignoreFruit=true and fails, Attempt 2 MUST vary staging offset!
    RowStartOrFinishContext = function(_, _, sIx, eIx)
        return {turnStartWpIx = sIx, turnEndWpIx = eIx, workStartNode = wp259}
    end
    strat:onWorkStartApproachFound(strat.pathfinderController, false, nil)
    assert(strat.turnContext.firstAttemptIgnoredFruit == true)
    strat:planWorkStartApproach()
    assert(#calls == 4 and calls[4].ignoreFruit == true and calls[4].offset > -17.0,
            'Attempt 2 when Attempt 1 already ignored fruit must vary staging offset, got ' .. tostring(calls[4].offset))
end)

--------------------------------------------------------------------------------
-- 5. Multi-row coverage depth retention (chevron front + wider feathering rear
--    + 3-row shadowing chain), sharp-corner pull-ahead straightening & compact
--    fallback, and CpRigSweep scene-object classification (never 'physics unavailable').
--------------------------------------------------------------------------------
test('Item 2/3/6: multi-row shadowing retains full depth, sharp-corner pull-ahead straightens & falls back, sweep classifies scene hits', function()
    resetEnv()
    -- 5a. Multi-row implement (angled chevron front discs + middle shanks + 10 cm wider rear basket):
    --     observe() must retain full -13.85 m rear depth (~8.35 m allowance, NOT 4.83 m)!
    local tractorNode = makeNode(0, 0, 0, math.pi / 2)
    local vehicle = {
        rootNode = tractorNode,
        lastSpeedReal = 0.003,
        getAIDirectionNode = function() return tractorNode end,
        getChildVehicles = function(self) return {self} end,
        getCpSettings = function() return {} end,
    }
    local main = {getOffset = function() return 0 end, getNumberOfWaypoints = function() return 10 end}
    local ledger = CpFieldWorkCoverage(vehicle, main, 9.0)
    local origCapture = CpActiveWorkAreas.capture
    -- Simulate 4 active non-consuming PLOW work areas:
    -- 1 & 2: angled chevron front discs (processed=true), inner corner dips to -7.0 while outer is -5.2
    -- 3: middle ripper shanks (z=-6.5..-10.33, processed=false, shadowed by chevron front!)
    -- 4: rear closing basket (z=-11.0..-13.85, 9.16 m wide = +8 cm/side feathering, processed=false, shadowed!)
    local mockAreas = {
        -- front-left chevron: x along work (+X), z across width (left=-4.5..0)
        {x = -5.2, z = -4.5, ax = -1.8, az = 4.5, bx = -1.3, bz = 0, det = 1.3 * 4.5, kind = WorkAreaType.PLOW,
         verified = true, processed = true, consumes = false, source = 'jd:1'},
        {x = -7.0, z = 0.0, ax = 1.8, az = 4.5, bx = -1.3, bz = 0, det = 1.3 * 4.5, kind = WorkAreaType.PLOW,
         verified = true, processed = true, consumes = false, source = 'jd:2'},
        {x = -6.5, z = -4.5, ax = 0, az = 9.0, bx = -3.83, bz = 0, det = 3.83 * 9.0, kind = WorkAreaType.PLOW,
         verified = true, processed = false, consumes = false, source = 'jd:3'},
        {x = -11.0, z = -4.58, ax = 0, az = 9.16, bx = -2.85, bz = 0, det = 2.85 * 9.16, kind = WorkAreaType.PLOW,
         verified = true, processed = false, consumes = false, source = 'jd:4'},
    }
    CpActiveWorkAreas.capture = function()
        return {mockAreas[1], mockAreas[2]}, {[WorkAreaType.PLOW] = true}, true, false, {
            complete = true, straight = true, consuming = false, folded = false,
            partialContact = true, fullProcessed = false, disabled = 0,
            activeAreas = mockAreas,
        }
    end
    AIUtil.isStopped = no
    ledger:observe()
    AIUtil.isStopped = yes
    CpActiveWorkAreas.capture = origCapture
    local wf, wb = ledger:getWorkingExtents()
    assert(wf and wb and math.abs(wb - (-13.85)) < 0.02,
            'chevron front + 8 cm feathering rear must retain full -13.85 m rear depth, got ' .. tostring(wb))
    local origEntityExists = entityExists
    local origGetWT, origLocalDir = getWorldTranslation, localDirectionToWorld
    local numNode = makeNode(10, 0, 0, math.pi / 2)
    entityExists = function(n) if n == 999 then return true end return origEntityExists(n) end
    getWorldTranslation = function(n) if n == 999 then return origGetWT(numNode) end return origGetWT(n) end
    localDirectionToWorld = function(n, a, b, c) if n == 999 then return origLocalDir(numNode, a, b, c) end return origLocalDir(n, a, b, c) end
    local liveAllowance = ledger:getSafeStartShortening(999, 9.0, 22.0, -5.2)
    entityExists, getWorldTranslation, localDirectionToWorld = origEntityExists, origGetWT, origLocalDir
    assert(liveAllowance >= 8.30, 'live shortening allowance must match ~8.35 m (not 4.83 m), got ' .. tostring(liveAllowance))

    -- 5b. Sharp-corner pull-ahead scaling for long towed rigs vs rigid / shallow / compact fallback:
    dofile('scripts/ai/turns/TurnManeuver.lua')
    assert(HeadlandCornerTurnManeuver.getPullAheadDistance(0, 90, false) == 3, 'rigid pull-ahead stays 3 m')
    assert(math.abs(HeadlandCornerTurnManeuver.getPullAheadDistance(10.2, 45, false) - (2 * 10.2 + 3)) < 1e-6,
            'shallow < 60 deg keeps 2*tow + 3')
    local sharp90 = HeadlandCornerTurnManeuver.getPullAheadDistance(10.2, 90, false)
    local compact90 = HeadlandCornerTurnManeuver.getPullAheadDistance(10.2, 90, true)
    assert(sharp90 > compact90 + 4.0 and sharp90 <= 2.5 * 10.2 + 3.01,
            'sharp 90 deg towed pull-ahead must add ~4.4..5.1 m straightening room, got ' .. tostring(sharp90))
    assert(math.abs(compact90 - (2 * 10.2 + 3)) < 1e-6, 'compact fallback must return 2*tow + 3')
    -- Verify hitch angle after 90 deg turn + sharp90 pull-ahead decays below 3.0 deg!
    local _, _, g10 = makeTowedRig(9.0, 10.2)
    local p = {x = 0, y = 0, t = 0, tTrailer = math.rad(38)}
    for _ = 1, math.ceil(sharp90 / 0.5) do
        p = CpRigSweep.advance(g10, p, p.x + 0.5, p.y, 0)
    end
    assert(math.deg(math.abs(p.tTrailer)) < 3.0,
            'extended sharp-corner pull-ahead must straighten 10.2 m towed rig < 3.0 deg, got ' .. tostring(math.deg(p.tTrailer)))

    -- 5c. CpRigSweep scene-object classification: PLAYER -> moving, STATIC_OBJECT/TREE -> stationary,
    --     unclassified dynamic prop -> kind='unknown' with explicit reason='dynamic object' (not nil!).
    resetEnv()
    local tr, _, geom = makeTowedRig(9.0, 10.2)
    local hitCases = {
        {node = {name = 'player', flag = CollisionFlag.PLAYER}, expectKind = 'moving'},
        {node = {name = 'pole', flag = CollisionFlag.STATIC_OBJECT}, expectKind = 'stationary'},
        {node = {name = 'tree', flag = CollisionFlag.TREE}, expectKind = 'stationary'},
        {node = {name = 'looseCrate', flag = CollisionFlag.DYNAMIC_OBJECT, rigidBodyType = RigidBodyType.DYNAMIC},
         expectKind = 'unknown', expectReason = 'dynamic object'},
    }
    for _, hc in ipairs(hitCases) do
        overlapHitFn = function() return hc.node end
        local sw = CpRigSweep(tr, false)
        sw.available = true
        sw.geometry = geom
        sw.constraints.vehicleData.vehicleOverlapBoxParams = geom.fixed
        sw.constraints.vehicleData.towedImplementOverlapBoxParams = geom.trailing
        sw.constraints.vehicleData.towedImplement = geom.tool
        sw.constraints.vehicleData.hitchOffset = geom.hitchZ
        sw.constraints.collisionDetector.ownNodes = {}
        local ok, hit = sw:checkPose({x = 0, y = 0, t = 0, tTrailer = 0})
        assert(ok == false and hit and hit.kind == hc.expectKind,
                hc.node.name .. ': expected kind=' .. hc.expectKind .. ', got ' .. tostring(hit and hit.kind))
        if hc.expectReason then
            assert(hit.reason == hc.expectReason, hc.node.name .. ': expected reason=' .. hc.expectReason)
        end
    end
end)

--------------------------------------------------------------------------------
-- 6. Neighbouring-field headland corners across generic implement morphologies:
--    physical transit/overhang may borrow flat neighbouring land in smart mode,
--    while candidate lowering stops MUST keep real working faces inside authorized
--    ground across ALL 3 chains (generation preview [unfolded & folded], runtime
--    checkCornerClearance+checkTangents, and live CpHeadlandTurnCheck+makeLowerContactCheck).
--    Covers: (a) long-towed multi-row with rear overhang, (b) mounted zero-overhang,
--    (c) short-towed, (d) offset reversible plow, (e) bounded short-gap when
--    working-face contact exceeds zero-gap allowance within maxBlockedExcess.
--------------------------------------------------------------------------------
test('Task 4: neighbouring-field sharp corners work across generic rigs (long-towed, mounted, short-towed, offset plow, folded preview, bounded short-gap)', function()
    resetEnv()
    -- Assigned field 41: x in [0..140], z in [-60..80].
    -- Typical 2.0 m grass verge: x in (-2.0..0) (non-field, inert for field-limited tools).
    -- Neighbouring farmed field 42: x in [-50..-2.0], z in [-60..80] with standing corn (onField=true, fieldId=42!).
    local field41 = {{x = 0, z = -60}, {x = 140, z = -60}, {x = 140, z = 80}, {x = 0, z = 80}}
    local function setupTwoFields()
        fieldDataFn = function(x, z)
            if z < -60 or z > 80 then return false end
            if x >= 0 and x <= 140 then return true end
            if x >= -50 and x <= -2.0 then return true end
            return false
        end
        fieldIdFn = function(x)
            if x >= 0 then return 41 end
            if x <= -2.0 then return 42 end
            return nil
        end
        fruitFn = function(x) return x <= -2.0 and FruitType.CORN or (x >= 0 and FruitType.WHEAT or 0), 4 end
    end
    setupTwoFields()

    local function makePlowReader()
        local toolObj = {
            spec_plow = {},
            getPlowLimitToField = yes,
            getIsAccessibleAtWorldPosition = yes,
        }
        return {
            kind = 'plow', farm = 1, tool = toolObj, areaType = WorkAreaType.PLOW,
            currentFarm = function() return 1 end,
            sample = function() return 'needed' end,
        }
    end

    -- Helper to run all 3 chains for any generic rig definition (zero hardcoded sizes!).
    local function verifyGenericCorner(cfg)
        resetEnv()
        local width = cfg.width
        local turnAngleRad = math.rad(cfg.cornerDeg or 90)
        local incoming = -turnAngleRad
        local outgoing = 0
        -- Build an exact field 41 polygon whose west boundary matches the incoming pass
        -- (offset width/2 to the left of incoming) and whose south boundary is z = -width/2,
        -- with a 2.0 m non-field grass verge separating it from neighbouring farmed field 42!
        local vergeW = cfg.vergeWidth or 2.0
        local cotA = math.cos(turnAngleRad) / math.sin(turnAngleRad) -- 0 for 90 deg, +0.1763 for 80 deg
        local function westEdgeX(z) return z * cotA end
        local field41 = {
            {x = westEdgeX(-60), z = -60},
            {x = 140, z = -60},
            {x = 140, z = 80},
            {x = westEdgeX(80), z = 80},
        }
        fieldDataFn = function(x, z)
            if z < -60 or z > 80 then return false end
            local wx = westEdgeX(z)
            if x >= wx and x <= 140 then return true end
            if x >= wx - 50 and x <= wx - vergeW then return true end
            return false
        end
        fieldIdFn = function(x, z)
            local wx = westEdgeX(z or 0)
            if x >= wx then return 41 end
            if x <= wx - vergeW then return 42 end
            return nil
        end
        fruitFn = function(x, z)
            local wx = westEdgeX(z or 0)
            return x <= wx - vergeW and FruitType.CORN or (x >= wx and FruitType.WHEAT or 0), 4
        end

        local offsetX = cfg.toolOffsetX or 0
        local hitchZ = cfg.towed and (cfg.hitchZ or -2.2) or 0
        local axleLen = cfg.towed and (cfg.axleLength or 4.0) or 0
        local towLen = cfg.towed and (axleLen - hitchZ) or 0
        local tractorNode = makeNode(40, 0, 0, math.pi / 2, {name = 'tr_' .. cfg.name})
        local toolNode = cfg.towed and makeNode(40 - towLen, 0, 0, math.pi / 2, {name = 'tl_' .. cfg.name}) or nil
        local tractor = {
            name = cfg.name,
            isServer = true,
            rootNode = tractorNode,
            turnRadius = cfg.radius or 8.0,
            towLength = towLen,
            towedTool = toolNode and {rootNode = toolNode, getRootVehicle = function() return nil end} or nil,
            getActiveFarm = function() return 1 end,
            getRootVehicle = function(self) return self end,
            getAIDirectionNode = function(self) return self.rootNode end,
            getChildVehicles = function(self) return {self} end,
            getCpSettings = function(self) return self.settings end,
            getCourseGeneratorSettings = function() return {} end,
            settings = {boundaryMode = 'smart'},
        }
        if tractor.towedTool then
            tractor.towedTool.getRootVehicle = function() return tractor end
        end

        -- Build physical boxes and real measured working areas from cfg
        local physBoxes = {
            {part = 'tractor', trailer = false, front = 2.6, back = -2.4, left = 1.4, right = -1.4, bottomY = 0.2, topY = 3.2},
            {part = 'tool', trailer = cfg.towed == true,
             front = cfg.physFront - (cfg.towed and hitchZ or 0),
             back = cfg.physBack - (cfg.towed and hitchZ or 0),
             left = offsetX + width / 2, right = offsetX - width / 2, bottomY = 0.2, topY = 1.6},
        }
        local geom = {
            vehicle = tractor,
            tool = tractor.towedTool,
            direction = tractorNode,
            margin = 0,
            reach = math.max(12, math.abs(cfg.physBack)),
            turnRadius = cfg.radius or 8.0,
            hitchX = 0,
            hitchZ = hitchZ,
            axleLength = axleLen,
            towLength = towLen,
            boxes = physBoxes,
            fixed = cfg.towed and {physBoxes[1]} or physBoxes,
            trailing = cfg.towed and {physBoxes[2]} or {},
        }
        local areas = {complete = true, report = {complete = true, folded = cfg.folded == true,
                consuming = false, unknownOperation = false}}
        for _, row in ipairs(cfg.workRows) do
            local zShift = cfg.towed and hitchZ or 0
            local zFront = row.front - zShift
            local zBack = row.back - zShift
            areas[#areas + 1] = {
                x = offsetX - width / 2,
                z = zBack,
                ax = width, az = 0,
                bx = 0, bz = zFront - zBack,
                det = width * (zFront - zBack),
                kind = 1,
                trailing = cfg.towed == true,
            }
        end
        local profile, profWhy = CpArcWorkCheck.straightProfile(areas, geom, width, offsetX)
        assert(profile ~= nil, cfg.name .. ': straightProfile failed: ' .. tostring(profWhy))

        local guard = CpFieldBoundaryGuard(tractor, geom, 'smart', field41, {})
        local reader = makePlowReader()
        local function allowed(x, z)
            return guard:allowsContact(x, z, reader, 0, true)
        end

        -- Corner vertex sits width/2 inside the west boundary (along the slanted west edge).
        local corner = {x = width / 2 / math.sin(turnAngleRad), z = 0, t = incoming, u = outgoing, entry = 50, exit = 80}
        local rig = {
            width = width,
            toolOffsetX = offsetX,
            boundaryMode = 'smart',
            canReverse = true,
            frontMarker = cfg.frontMarker,
            backMarker = cfg.backMarker,
            towLength = towLen,
            requiredRadius = cfg.radius or 8.0,
            radius = cfg.radius or 8.0,
            rigLength = math.abs(cfg.physBack) + 3,
            frontExtent = 2.6,
        }
        local sweep = {
            available = true,
            geometry = geom,
            boundary = guard,
            reset = noop,
            checkPose = function(self, pose, reserve)
                if not reserve and self.boundary then
                    return self.boundary:checkPose(pose)
                end
                return true
            end,
        }

        -- CHAIN 1 & 2: Generation preview (backingBend with folded/unfolded profile)
        -- AND runtime checkCornerClearance + checkTangents!
        local plan
        if cfg.folded then
            local rc = setmetatable({
                rig = rig,
                radius = rig.requiredRadius,
                raiseMarker = rig.frontMarker,
                smartLower = true,
                lowerEarly = true,
                smartFinish = true,
                profile = profile,
                profileFolded = true,
                allowed = allowed,
                sweep = sweep,
                guard = guard,
                geometry = geom,
                samples = 2400,
                probes = 0,
                turns = 0,
                turnBudget = 600,
                holes = {},
                corner = function() end,
            }, CpFieldRouteCheck)
            local entryEdge = {
                getHeading = function() return incoming end,
                vertex = function() return {x = corner.x - 50 * math.cos(incoming), y = -corner.z - 50 * math.sin(incoming)} end,
            }
            local exitEdge = {
                ix = 1,
                getHeading = function() return outgoing end,
                vertex = function() return {x = corner.x + 80 * math.cos(outgoing), y = -corner.z + 80 * math.sin(outgoing)} end,
            }
            local apex = setmetatable({x = corner.x, y = -corner.z}, {
                __sub = function(a, b) return {x = a.x - b.x, y = a.y - b.y, length = function(s) return math.sqrt(s.x*s.x + s.y*s.y) end} end,
            })
            local exitPt = setmetatable(exitEdge.vertex(), {
                __sub = function(a, b) return {x = a.x - b.x, y = a.y - b.y, length = function(s) return math.sqrt(s.x*s.x + s.y*s.y) end} end,
            })
            exitEdge.vertex = function() return exitPt end
            local clearGen, whyGen = rc:backingBend(apex, entryEdge, exitEdge)
            assert(clearGen == true, cfg.name .. ': folded backingBend must generate sharp corner without outgoing scope, got: ' .. tostring(whyGen))
            plan = {shortening = rc.lastShortening or 0}
        else
            local clear, why, p = CpFieldRouteCheck.checkCornerClearance(
                    corner, rig, profile, sweep, guard, true, true, false, true, allowed)
            assert(clear == true and p ~= nil,
                    cfg.name .. ': checkCornerClearance must pass without outgoing scope rejection, got: ' .. tostring(why))
            local tanOk, tanWhy = CpFieldRouteCheck.checkTangents(
                    corner, rig, profile, allowed, true, true, false, true, p)
            assert(tanOk == true,
                    cfg.name .. ': checkTangents must pass with chosen shortening=' .. tostring(p.shortening) ..
                    ', got: ' .. tostring(tanWhy))
            plan = p
        end
        if not cfg.expectZeroShortening then
            assert(plan.shortening > 0, cfg.name .. ': shortening must keep working rear out of Field 42')
        end
        if cfg.physBack < cfg.workRear - 2.0 then
            -- Without smart physical borrowing, stopping physical rear before Field 42 (vergeW)
            -- would require ~(frontMarker - physBack) - vergeW + brakeMargin; smart borrowing keeps
            -- shortening strictly controlled by the real working face!
            local physOnlyReq = (cfg.frontMarker - cfg.physBack) - vergeW + CpSmartTurnEntry.brakeMargin
            assert(plan.shortening < physOnlyReq - 2.0,
                    string.format('%s: physical rear overhang must borrow Field 42 (shortening %.2f < physOnly %.2f)',
                            cfg.name, plan.shortening, physOnlyReq))
        end

        -- CHAIN 3: Live CpHeadlandTurnCheck + CpFieldArcController:makeLowerContactCheck + CpSmartTurnEntry!
        if not cfg.folded then
            local origMeasure = CpArcWorkCheck.measure
            CpArcWorkCheck.measure = function() return areas, areas.report end
            local strat = {
                vehicle = tractor,
                settings = tractor.settings,
                workWidth = width,
                recovery = {},
                demand = {reader = reader, current = function() return true end},
                isTurnOnFieldActive = yes,
            }
            local arcCtrl = setmetatable({
                s = strat, vehicle = tractor, rig = rig, margin = 0, soilTool = true, hasWorkAreas = true,
            }, {__index = CpFieldArcController})
            strat.fieldArcs = arcCtrl

            local liveCheck = setmetatable({
                vehicle = tractor, stayOnField = true, driveStrategy = strat,
                available = true, geometry = geom, boundary = guard, samples = 0,
                checkPose = sweep.checkPose,
            }, {__index = CpHeadlandTurnCheck})
            liveCheck:refreshLowerCheck()
            CpArcWorkCheck.measure = origMeasure
            assert(liveCheck.lowerCheck ~= nil, cfg.name .. ': liveCheck must attach lowerCheck')

            local extra = math.min(2 * width, (width / 2) * math.abs(math.cos(turnAngleRad) / math.sin(turnAngleRad)))
            local stationShift = offsetX * math.tan(turnAngleRad / 2)
            local fullX = corner.x + (-(width / 2) - extra - cfg.frontMarker + stationShift)
            local fullZ = offsetX
            local startPose = {x = fullX + 25, y = -fullZ, t = 0, tTrailer = 0}
            local allowance = math.max(0, cfg.frontMarker - profile.back - 0.3)
            local liveShift, liveHit = CpSmartTurnEntry.select(
                    liveCheck, startPose, {x = fullX, z = fullZ}, math.pi / 2, allowance)
            assert(liveShift ~= nil,
                    cfg.name .. ': live selectEntry must find valid lowering stop, got: ' ..
                    tostring(liveHit and liveHit.reason))
            local stopPose = {x = fullX + liveShift, y = -fullZ, t = 0, tTrailer = 0}
            assert(liveCheck:checkPose(stopPose) == true, cfg.name .. ': live stopPose must pass checkPose')
            assert(liveCheck:checkLowerPose(stopPose) == true, cfg.name .. ': live stopPose must pass checkLowerPose')
            assert(CpSmartTurnEntry.stopped(liveCheck, stopPose, {x = fullX, z = fullZ}, math.pi / 2, allowance) ~= nil,
                    cfg.name .. ': CpSmartTurnEntry.stopped must approve legal lowering pose')
            local illegalPose = {x = fullX, y = -fullZ, t = 0, tTrailer = 0}
            if not cfg.expectZeroShortening then
                local badStop, badHit = CpSmartTurnEntry.stopped(liveCheck, illegalPose, {x = fullX, z = fullZ}, math.pi / 2, allowance)
                assert(badStop == nil and badHit and badHit.workContact == true,
                        cfg.name .. ': stopped() must reject lowering working face over Field 42')
            end
        end
        return plan.shortening
    end

    -- (a1) Long-towed multi-row ripper (unfolded, 80 deg corner, rear overhang -18.4 vs work -13.85)
    local sLong = verifyGenericCorner({
        name = 'long-towed-multi-row-80deg', width = 9.0, cornerDeg = 80, towed = true,
        hitchZ = -2.6, axleLength = 7.6, radius = 10.0,
        frontMarker = -5.2, backMarker = -18.4,
        physFront = -5.0, physBack = -18.4, workRear = -13.85,
        workRows = {{front = -5.2, back = -10.33}, {front = -11.0, back = -13.85}},
    })
    assert(sLong > 1.0 and sLong <= 8.351, 'long-towed 80 deg corner must shorten cleanly within allowance, got ' .. tostring(sLong))

    -- (a2) Same long-towed rig in FOLDED course-generation preview -> MUST ALSO generate sharp corner!
    local sFolded = verifyGenericCorner({
        name = 'long-towed-folded-preview-80deg', width = 9.0, cornerDeg = 80, towed = true,
        hitchZ = -2.6, axleLength = 7.6, radius = 10.0, folded = true,
        frontMarker = -5.2, backMarker = -18.4,
        physFront = -5.0, physBack = -18.4, workRear = -13.85,
        workRows = {{front = -5.2, back = -10.33}, {front = -11.0, back = -13.85}},
    })
    assert(math.abs(sFolded - sLong) < 0.05, 'folded generation preview must match unfolded runtime shortening')

    -- (b) Mounted cultivator/plow with ZERO rear overhang (working rear == physical rear == -4.5 m)
    verifyGenericCorner({
        name = 'mounted-zero-overhang-4m', width = 4.0, cornerDeg = 90, towed = false, radius = 6.0,
        frontMarker = -2.0, backMarker = -4.5,
        physFront = -1.8, physBack = -4.5, workRear = -4.5,
        workRows = {{front = -2.0, back = -4.5}},
    })

    -- (c) Short-towed 4 m implement (working rear -5.5 m, physical rear -7.0 m)
    verifyGenericCorner({
        name = 'short-towed-4m', width = 4.0, cornerDeg = 90, towed = true,
        hitchZ = -2.0, axleLength = 3.5, radius = 7.0,
        frontMarker = -2.5, backMarker = -7.0,
        physFront = -2.5, physBack = -7.0, workRear = -5.5,
        workRows = {{front = -2.5, back = -5.5}},
    })

    -- (d1) Mildly offset implement (toolOffsetX = 0.15 m, smart shortening active)
    verifyGenericCorner({
        name = 'offset-plow-015m', width = 4.0, cornerDeg = 90, towed = false, radius = 6.5,
        toolOffsetX = 0.15,
        frontMarker = -2.0, backMarker = -5.0,
        physFront = -1.8, physBack = -5.2, workRear = -5.0,
        workRows = {{front = -2.0, back = -5.0}},
    })

    -- (d2) Large asymmetric reversible plow (toolOffsetX = 0.8 m, entryAllowance = 0, physical rear
    --      borrows Field 42 while lateral working faces stay aligned on unshifted work line!)
    verifyGenericCorner({
        name = 'offset-reversible-plow-080m', width = 4.0, cornerDeg = 90, towed = false, radius = 6.5,
        toolOffsetX = 0.8, vergeWidth = 3.5, expectZeroShortening = true,
        frontMarker = -2.0, backMarker = -5.0,
        physFront = -1.8, physBack = -7.5, workRear = -5.0,
        workRows = {{front = -2.0, back = -5.0}},
    })

    -- (e) Tight shallow implement where working-face shortening slightly exceeds zero-gap allowance:
    --     CpSmartTurnEntry.select returns nil + workContact hit + exact required, so bounded
    --     short-gap (selectEntryWithin) can approve it cleanly inside authorized ground!
    do
        resetEnv()
        fieldDataFn = function(x, z) return x >= -50 and x <= 140 and z >= -60 and z <= 80 end
        fieldIdFn = function(x) return x >= 0 and 41 or 42 end
        local geom = {
            tool = nil, hitchX = 0, hitchZ = 0, axleLength = 0, turnRadius = 6, reach = 8, margin = 0,
            boxes = {
                {part = 'tractor', front = 2.6, back = -2.4, left = 1.4, right = -1.4},
                {part = 'tool', front = -2.0, back = -4.0, left = 2.0, right = -2.0},
            },
        }
        local areas = {
            complete = true,
            {x = -2.0, z = -3.5, ax = 4.0, az = 0, bx = 0, bz = 1.5, det = 6.0, kind = 1, trailing = false},
        }
        local guard = CpFieldBoundaryGuard({getActiveFarm = function() return 1 end}, geom, 'smart', field41, {})
        local reader = makePlowReader()
        local function allowed(x, z) return guard:allowsContact(x, z, reader, 0, true) end
        local check = {
            available = true, geometry = geom,
            checkPose = function(_, pose, reserve) return reserve or guard:checkPose(pose) end,
            checkLowerPose = function(_, pose)
                local ok, x, z, why = CpArcWorkCheck.workAllowed(geom, areas, pose, allowed, false)
                if ok then return true end
                return false, {kind = 'boundary', reason = why or 'scope', part = 'tool', workContact = true, x = x, z = z}
            end,
        }
        -- fullGoal at x = 2.0 -> working rear at 2.0 - 3.5 = -1.5 m (1.5 m inside Field 42!),
        -- while zero-gap allowance is only 1.2 m (shortfall = 0.6 m with 0.30 m contactMargin <= maxBlockedExcess).
        local startPose = {x = 16.0, y = 0, t = 0, tTrailer = 0}
        local sh, hit, req = CpSmartTurnEntry.select(check, startPose, {x = 2.0, z = 0}, math.pi / 2, 1.2)
        assert(sh == nil and hit and hit.workContact == true and req and req > 1.7 and req < 1.9,
                'exceeded working-face shortening must report workContact hit + required (~1.8 m), got ' .. tostring(req))
        local shBounded = CpSmartTurnEntry.select(check, startPose, {x = 2.0, z = 0}, math.pi / 2, 1.2 + 1.5)
        assert(shBounded ~= nil and shBounded >= 1.75 and shBounded <= 1.85,
                'bounded short-gap limit must approve exact legal lowering stop (~1.8 m), got ' .. tostring(shBounded))
        assert(check:checkLowerPose({x = 2.0 + shBounded, y = 0, t = 0, tTrailer = 0}) == true)
    end
end)

--------------------------------------------------------------------------------
-- 7. Universal compatibility:
--    (a) Combine / forage-harvester + rear trailer exempt from tillage strict
--        alignment gate in WorkStartHandler and beginWorkAtWaypoint;
--    (b) 90-deg side-driving modular carrier & 90/-90/180-deg mounted modules
--        work accurately in WorkStartHandler, CpCornerApproach, CpActiveWorkAreas,
--        CpHeadlandPlanner, and CpRigSweep while strictly rejecting genuine 5-deg
--        skew and jackknifed trailers.
--------------------------------------------------------------------------------
test('Task 5: combine/forage harvester exemption and 90/180-deg modular carrier & implement compatibility', function()
    resetEnv()

    -- 7a. Combine & forage harvester + unmarked rear trailer: requireAlignment == false
    --     and beginWorkAtWaypoint lowers directly without entering STOPPING_TO_REALIGN.
    AIDriveStrategyCombineCourse = CpObject(AIDriveStrategyFieldWorkCourse)
    Logger = setmetatable({level = {debug = 1}}, {__call = function() return {debug = noop, debugSparse = noop} end})
    local combNode = makeNode(0, 0, 0, math.pi / 2 + math.rad(6)) -- 6 deg off line!
    local headerNode = makeNode(4, 0, 0.35, math.pi / 2 + math.rad(6)) -- 0.35 m lateral off!
    local header = {
        name = 'ForageHeader',
        rootNode = headerNode,
        aiLeft = makeNode(4, 0, -4.5, math.pi / 2 + math.rad(6)),
        aiRight = makeNode(4, 0, 4.5, math.pi / 2 + math.rad(6)),
        aiBack = makeNode(2.5, 0, 0, math.pi / 2 + math.rad(6)),
    }
    local rearTrailer = {name = 'ForageTrailer', rootNode = makeNode(-8, 0, 0.5, math.pi / 2)} -- no AI markers
    local combineVeh = {
        name = 'ForageHarvester',
        rootNode = combNode,
        getAIDirectionNode = function() return combNode end,
        getChildVehicles = function(self) return {self, header, rearTrailer} end,
        getCpSettings = function() return {} end,
    }
    local combStrategy = setmetatable({
        vehicle = combineVeh,
        turnNodes = {},
        fieldWorkCourse = {
            getOffset = function() return 0 end,
            setNodeToWaypoint = function(_, out) out.x, out.z, out.yaw = 0, 0, math.pi / 2 end,
        },
        frontMarkerDistance = 4.0,
        backMarkerDistance = 2.5,
        getImplementLowerEarly = yes,
        resetApproachOffset = noop,
        loweredCount = 0,
        waitingCount = 0,
        realignedCount = 0,
        startWaitingForLower = function(self) self.waitingCount = self.waitingCount + 1 end,
        lowerImplements = function(self) self.loweredCount = self.loweredCount + 1 end,
        requestWorkStartRealignment = function(self) self.realignedCount = self.realignedCount + 1 end,
    }, AIDriveStrategyCombineCourse)

    local wsNode = makeNode(0, 0, 0, math.pi / 2)
    local tcComb = {
        turnEndWpNode = {node = wsNode},
        turnEndWp = {getPosition = function() return 0, 0, 0 end},
    }
    local wsh = WorkStartHandler(combineVeh, combStrategy, tcComb)
    assert(wsh.requireAlignment == false, 'combine/forage strategy must have requireAlignment=false')
    assert(wsh:isAligned(wsNode) == true, 'combine/forage WorkStartHandler:isAligned must pass natively')
    assert(wsh.nObjectsToLower == 1, 'unmarked rear trailer must not be counted as lowerable work object')

    combStrategy:beginWorkAtWaypoint(5)
    assert(combStrategy.loweredCount == 1 and combStrategy.waitingCount == 1 and combStrategy.realignedCount == 0,
            'combine/forage beginWorkAtWaypoint must lower directly without triggering realignment')

    -- 7b. 90-deg side-driving modular carrier (vehicle.rootNode rotated 90 deg from direction!)
    --     and attached modules with rootNode rotated +90, -90, 180 deg.
    local ws = makeNode(0, 0, 0, math.pi / 2) -- work line along +X (yaw = pi/2)
    local function makeCarrierAndModule(moduleRotDeg, skewDeg, jackknife)
        local dirYaw = math.pi / 2 + math.rad(skewDeg or 0)
        local dirNode = makeNode(0, 0, 0, dirYaw, {name = 'carrierDir'})
        local carrierRoot = makeNode(0, 0, 0, dirYaw + math.pi / 2, {name = 'carrierRoot90'})
        local modYaw = dirYaw + math.rad(moduleRotDeg)
        local modRoot = makeNode(0, 0, 0, modYaw, {name = 'moduleRoot'})
        -- Place real AI markers across the carrier's working width (perpendicular to dirYaw),
        -- unless jackknife=true where the trailer markers also rotated 90 deg!
        local markerYaw = jackknife and (dirYaw + math.pi / 2) or dirYaw
        local mRef = makeNode(0, 0, 0, markerYaw)
        local lx, _, lz = localToWorld(mRef, 7.0, 0, -1.0)
        local rx, _, rz = localToWorld(mRef, -7.0, 0, -1.0)
        local bx, _, bz = localToWorld(mRef, 0, 0, -2.5)
        local mod = {
            name = 'WideModule',
            rootNode = modRoot,
            size = {width = 3.0, length = 14.0, height = 2.0, widthOffset = 0, lengthOffset = 0},
            aiLeft = makeNode(lx, 0, lz, markerYaw),
            aiRight = makeNode(rx, 0, rz, markerYaw),
            aiBack = makeNode(bx, 0, bz, markerYaw),
            getAIMarkers = function(self) return self.aiLeft, self.aiRight, self.aiBack end,
            getAttacherVehicle = function() return nil end,
            getActiveInputAttacherJoint = function() return {node = dirNode, rootNode = modRoot} end,
            getAttachedImplements = function() return {} end,
        }
        local carrier = {
            name = 'WideCarrier',
            rootNode = carrierRoot,
            maxTurningRadius = 8.0,
            -- Highway length 14 m (along rootNode +Z), field depth 5 m (along rootNode +X)!
            size = {width = 5.0, length = 14.0, height = 3.8, widthOffset = 0, lengthOffset = 0},
            getAIDirectionNode = function() return dirNode end,
            getChildVehicles = function(self) return {self, mod} end,
            getAttachedImplements = function() return {{object = mod}} end,
            getCpSettings = function() return {} end,
        }
        mod.getAttacherVehicle = function() return carrier end
        return carrier, mod, dirNode
    end

    for _, rotDeg in ipairs({90, -90, 180}) do
        local carrierOk, modOk = makeCarrierAndModule(rotDeg, 0, false)
        local errs = {}
        assert(WorkStartHandler.isAlignedForWork(carrierOk, ws, 0, errs) == true,
                string.format('rot %d deg aligned module must pass isAlignedForWork (toolYaw=%.1f)', rotDeg, errs.toolYaw or 0))
        local wYaw = WorkStartHandler.getWorkingHeadingWorld(modOk, carrierOk, modOk.aiLeft, modOk.aiRight, modOk.aiBack)
        assert(wYaw and math.abs(wYaw) < math.rad(1),
                string.format('rot %d deg getWorkingHeadingWorld must return ~0 rad (+X), got %.2f deg', rotDeg, math.deg(wYaw or 99)))

        -- Genuine 5 deg skew MUST still be strictly rejected!
        local carrierSkew = makeCarrierAndModule(rotDeg, 5, false)
        assert(WorkStartHandler.isAlignedForWork(carrierSkew, ws, 0) == false,
                string.format('rot %d deg skewed 5 deg MUST be rejected by isAlignedForWork', rotDeg))
    end

    -- Jackknifed trailer (both rootNode AND AI markers rotated 90 deg) MUST be strictly rejected!
    local carrierJack = makeCarrierAndModule(90, 0, true)
    assert(WorkStartHandler.isAlignedForWork(carrierJack, ws, 0) == false,
            'jackknifed 90 deg trailer (markers rotated 90 deg) MUST be rejected')

    -- 7c. CpHeadlandPlanner.measure on 90-deg side-driving carrier (highway length 14 m, field depth 5 m):
    --     must project directly into direction (+Z) -> frontExtent/backExtent ~ +/-2.5 m (NOT +/-7 m!)
    dofile('scripts/ai/util/CpHeadlandPlanner.lua')
    local origEntityExists = entityExists
    local origGetWT, origLocalToLocal, origLocalDirToLocal = getWorldTranslation, localToLocal, localDirectionToLocal
    local nodeReg, nextId = {}, 1000
    local function reg(tbl)
        nextId = nextId + 1
        nodeReg[nextId] = tbl
        return nextId
    end
    local function unwrap(n) return type(n) == 'number' and nodeReg[n] or n end
    entityExists = function(n) return (type(n) == 'number' and nodeReg[n] ~= nil) or origEntityExists(n) end
    getWorldTranslation = function(n) return origGetWT(unwrap(n)) end
    localToLocal = function(a, b, x, y, z) return origLocalToLocal(unwrap(a), unwrap(b), x, y, z) end
    localDirectionToLocal = function(a, b, x, y, z) return origLocalDirToLocal(unwrap(a), unwrap(b), x, y, z) end

    local carrier90, mod90, dir90 = makeCarrierAndModule(90, 0, false)
    local dirId = reg(dir90)
    carrier90.rootNode = reg(carrier90.rootNode)
    carrier90.getAIDirectionNode = function() return dirId end
    mod90.rootNode = reg(mod90.rootNode)
    mod90.aiLeft = reg(mod90.aiLeft)
    mod90.aiRight = reg(mod90.aiRight)
    mod90.aiBack = reg(mod90.aiBack)
    mod90.getActiveInputAttacherJoint = function() return {node = dirId, rootNode = mod90.rootNode} end
    ImplementUtil = {isWheeledImplement = no}
    local rig90 = CpHeadlandPlanner.measure(carrier90, {workWidth = {getValue = function() return 14 end}})
    assert(math.abs(rig90.frontExtent - 2.5) < 0.05 and math.abs(rig90.backExtent - (-2.5)) < 0.05,
            string.format('90-deg carrier field extents must be +2.5/-2.5 m (not +/-7 m highway length), got %.2f/%.2f',
                    rig90.frontExtent, rig90.backExtent))
    assert(math.abs(rig90.frontMarker - (-1.0)) < 0.05 and math.abs(rig90.backMarker - (-2.5)) < 0.05,
            string.format('90-deg carrier markers must project to -1.0/-2.5 m, got %.2f/%.2f',
                    rig90.frontMarker, rig90.backMarker))

    -- 7d. CpActiveWorkAreas straightness check for 90-deg aligned module vs 5-deg skewed vs jackknifed!
    dofile('scripts/ai/util/WorkWidthUtil.lua')
    dofile('scripts/ai/util/CpActiveWorkAreas.lua')
    local waStart = reg(makeNode(-1.0, 0, -7.0, math.pi / 2))
    local waWidth = reg(makeNode(-1.0, 0, 7.0, math.pi / 2))
    local waHeight = reg(makeNode(-2.5, 0, -7.0, math.pi / 2))
    mod90.spec_workArea = {workAreas = {{start = waStart, width = waWidth, height = waHeight,
            type = WorkAreaType.PLOW, index = 1, lastProcessingTime = g_time}}}
    mod90.getIsWorkAreaActive = yes
    mod90.getIsWorkAreaProcessing = yes
    local _, _, straight90 = CpActiveWorkAreas.capture(carrier90)
    assert(straight90 == true, '90-deg aligned module must report straight=true in CpActiveWorkAreas')
    -- Skew module markers by 5 deg -> straight MUST become false!
    local mSkew = makeNode(0, 0, 0, math.pi / 2 + math.rad(5))
    local slx, _, slz = localToWorld(mSkew, 7.0, 0, -1.0)
    local srx, _, srz = localToWorld(mSkew, -7.0, 0, -1.0)
    nodeReg[mod90.aiLeft].x, nodeReg[mod90.aiLeft].z = slx, slz
    nodeReg[mod90.aiRight].x, nodeReg[mod90.aiRight].z = srx, srz
    local _, _, straightSkew = CpActiveWorkAreas.capture(carrier90)
    assert(straightSkew == false, '90-deg module skewed 5 deg MUST report straight=false in CpActiveWorkAreas')

    entityExists, getWorldTranslation, localToLocal, localDirectionToLocal =
            origEntityExists, origGetWT, origLocalToLocal, origLocalDirToLocal
end)

-- ============================================================================
-- TASK 6: Round-corner late-entry wide sweep & progressive fallback,
--         micro-island wide bypass & 1 m hole rim gap fix, minor-kink smooth
--         speed, reverse speed unlock & fast player-yield recovery, default CCW
-- ============================================================================
test('Task 6A: round-corner late-entry wide sweep, progressive fallback, and non-empty steering()', function()
    local origGetOff = AIUtil.getOffsetForTowBarLength
    AIUtil.getOffsetForTowBarLength = function(r, t) return math.sqrt(r * r + t * t) - r end
    local function makeBendPath(angleDeg, R, spacing, leadLen, tailLen, withShortJoin)
        local ang = math.rad(angleDeg)
        local sign = ang >= 0 and 1 or -1
        local absA = math.abs(ang)
        local pts = {}
        local nLead = math.max(2, math.ceil(leadLen / spacing))
        for i = 0, nLead do
            pts[#pts + 1] = {x = -leadLen + leadLen * i / nLead, z = 0}
        end
        if withShortJoin then
            table.insert(pts, #pts, {x = -0.5, z = 0})
        end
        local first = #pts
        local cy = sign * R
        local nArc = math.max(3, math.ceil(R * absA / spacing))
        for i = 1, nArc do
            local a = absA * i / nArc
            pts[#pts + 1] = {x = R * math.sin(a), z = -(cy - sign * R * math.cos(a))}
        end
        local last = #pts
        local endX, endY = pts[last].x, -pts[last].z
        if withShortJoin then
            pts[#pts + 1] = {x = endX + 0.5 * math.cos(ang), z = -(endY + 0.5 * math.sin(ang))}
        end
        local nTail = math.max(2, math.ceil(tailLen / spacing))
        for i = 1, nTail do
            local d = (withShortJoin and 0.5 or 0) + tailLen * i / nTail
            pts[#pts + 1] = {x = endX + d * math.cos(ang), z = -(endY + d * math.sin(ang))}
        end
        for i, p in ipairs(pts) do p.ix = i end
        pts.first, pts.last, pts.minimumRadius, pts.targets = first, last, 10, {}
        return pts
    end

    local g = {
        direction = 1, hitchX = 0, hitchZ = -2.6, turnRadius = 10,
        reach = 16, tool = true, axleLength = 7.6, towLength = 10.2,
        boxes = {
            {front = 4, back = -4, left = 2, right = -2},
            {front = 0, back = -15, left = 4.5, right = -4.5, trailer = true}
        }
    }
    local areas = {
        {x = -4.5, z = -9 - g.hitchZ, ax = 4.5, az = 0, bx = 0, bz = 1.5, det = 4.5 * 1.5, kind = 1, trailing = true},
        {x = 0, z = -9 - g.hitchZ, ax = 4.5, az = 0, bx = 0, bz = 1.5, det = 4.5 * 1.5, kind = 1, trailing = true},
        complete = true, count = 1, kinds = {[1] = 1},
        report = {complete = true, valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0}
    }
    local allowed = function() return true, 'needed' end
    local clearProbe = function() return true end

    -- Mounted implement (tow=0) must never produce outward sway
    local mountedPath = makeBendPath(90, 10.5, 3.5, 22, 22)
    assert(CpArcWorkCheck.compensate(mountedPath, mountedPath.first, mountedPath.last, math.rad(90), 10.5, 0, 6, 1.0, 10) == 0,
            'mounted implement must not apply outward wide sweep')

    -- All 3 logged Field-41 bend geometries: late entry (zero drift > 2 m before bend),
    -- zero 'correction too tight' even with 0.5 m short vertex joins, and large coverage gain!
    for _, c in ipairs({
        {deg = 98.2, R = 12.1, sp = 3.5, join = false},
        {deg = -83.4, R = 10.8, sp = 3.5, join = true},
        {deg = -64.2, R = 19.1, sp = 4.5, join = true},
    }) do
        local p = makeBendPath(c.deg, c.R, c.sp, 22, 22, c.join)
        p.areas = areas
        local _, _, dInfo = CpArcWorkCheck.evaluate({}, g, p, 9, 0, false, allowed, clearProbe)
        local peak = CpArcWorkCheck.compensate(p, p.first, p.last, math.rad(c.deg), c.R, 10.2, 9, 1.0, 10)
        assert(peak > 1.5, string.format('expected wide sweep peak > 1.5 m on %.1f deg bend, got %.2f', c.deg, peak))
        -- Incoming straight well before bend must have zero premature diagonal drift
        for i = 1, p.first - 2 do
            assert(p[i].offset == nil, string.format('premature drift at i=%d (first=%d) on %.1f deg bend', i, p.first, c.deg))
        end
        local cOk, cWhy, cInfo = CpArcWorkCheck.evaluate({}, g, p, 9, 0, true, allowed, clearProbe)
        assert(cWhy ~= 'correction too tight',
                string.format('%.1f deg R=%.1f must not self-lock correction too tight', c.deg, c.R))
        assert(cOk or cInfo.missing < dInfo.missing * 0.5,
                string.format('%.1f deg wide sweep must cut missed targets >50%% (direct %d -> sweep %d)',
                        c.deg, dInfo.missing, cInfo.missing))
    end

    -- Progressive fallback in CpFieldArcController when roadside tree blocks 100% sweep
    -- but 50%/75% clears the tree safely; plus steering() returning nil (not {}) on fallback!
    local function makeCourseFromPts(pts)
        local wps = {}
        for i, p in ipairs(pts) do
            local nxt = pts[math.min(#pts, i + 1)]
            local prv = pts[math.max(1, i - 1)]
            local dx, dz = nxt.x - p.x, nxt.z - p.z
            local d = math.sqrt(dx * dx + dz * dz)
            if d < 1e-4 then dx, dz = p.x - prv.x, p.z - prv.z; d = math.max(1e-4, math.sqrt(dx * dx + dz * dz)) end
            wps[i] = {
                x = p.x, z = p.z, dToNext = (i < #pts) and d or 0,
                attributes = {isIslandBypass = no, isHeadlandTurn = no},
                getBoundaryId = function() return CourseGenerator.Headland.boundaryIdPrefix end,
                isHeadlandTurn = no,
            }
        end
        return {
            waypoints = wps,
            headlandClockwise = false,
            cpFieldGenerated = true,
            cpWorkArea = {},
            getNumberOfWaypoints = function() return #wps end,
            getWaypoint = function(_, i) return wps[i] end,
            isOnHeadland = yes,
            getHeadlandNumber = function() return 1 end,
            getOffset = function() return 0 end,
            getName = function() return '' end,
            wasEditedByCourseEditor = no,
            getCurrentWaypointIx = function() return 1 end,
            getDistanceBetweenWaypoints = function(_, a, b)
                local sum = 0
                for k = a, b - 1 do sum = sum + (wps[k].dToNext or 0) end
                return sum
            end,
        }
    end

    local origArcMeasure = CpArcWorkCheck.measure
    local origArcProfile = CpArcWorkCheck.straightProfile
    local origRigNew = CpRigSweep.init
    local origSig = CpActiveWorkAreas.signature
    local origDemandEdge = CpDemandPlanner and CpDemandPlanner.isWorkEdge
    local origGetEffectiveMode = CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode
    local origTurnBoundary = CpVehicleSettings.getTurnBoundaryMode
    local origPlannerMeasure = CpHeadlandPlanner.measure
    local origCanBack = AIUtil.canBackAtHeadland
    CpDemandPlanner = CpDemandPlanner or {}
    CpDemandPlanner.isWorkEdge = function(c, ix) return ix >= 1 and ix < c:getNumberOfWaypoints() end
    CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode = function() return 1 end
    CpVehicleSettings.getTurnBoundaryMode = function() return 'smart' end
    CpActiveWorkAreas.signature = function() return 'sig_task6a', true end
    AIUtil.canBackAtHeadland = no -- force round-corner evaluation (no backing corner)

    local bendPts = makeBendPath(98.2, 12.1, 3.5, 22, 22)
    local bendCourse = makeCourseFromPts(bendPts)
    local rig6a = {width = 9, overlap = 0.07, radius = 10, requiredRadius = 10, towLength = 10.2,
            canReverse = false, toolOffsetX = 0, frontMarker = -5.2, backMarker = -18.4,
            frontExtent = 4, backExtent = -18.4, rigLength = 22.4, boundaryMode = 'smart', margin = 0}
    CpHeadlandPlanner.measure = function() return rig6a end
    CpArcWorkCheck.measure = function() return areas, areas.report end

    local treeWallDist = 2.1 -- blocks 100% (~3.2m) sweep, allows <= 50-75% sweep!
    local function runControllerWithTree(wall)
        local guard6a = {
            holes = {},
            allowsContact = function() return true, 'needed' end,
            insideWorkMargin = yes,
            allowsWork = yes,
        }
        CpRigSweep.init = function(self)
            self.geometry = g
            self.available = true
            self.boundary = guard6a
            self.reset = noop
            self.currentPose = function()
                local wp = bendCourse:getWaypoint(1)
                return {x = wp.x, y = -wp.z, t = 0, tTrailer = 0}
            end
            self.checkPose = function(_, pose)
                -- Measure outward excursion beyond bend circle (center at x=0, math y=+12.1)
                if pose.x > -2 and pose.y < 14 then
                    local distFromCenter = math.sqrt(pose.x * pose.x + (pose.y - 12.1) ^ 2)
                    if distFromCenter > 12.1 + wall then
                        return false, {kind = 'stationary', reason = 'tree', part = 'tractor'}
                    end
                end
                return true
            end
        end
        local v6a = {getChildVehicles = function() return {} end, lastSpeedReal = 0.004}
        local curIx = bendPts.first - 4
        local strat = {
            vehicle = v6a, course = bendCourse, fieldWorkCourse = bendCourse,
            workWidth = 9, startWaypointIx = 1, state = 1, states = {WORKING = 1, TURNING = 2},
            recovery = {}, frozen = false, isBeingHeld = no, isTurnOnFieldActive = yes,
            settings = {
                turnSpeed = {getValue = function() return 8 end},
                fieldWorkSpeed = {getValue = function() return 15 end},
            },
            courseGeneratorSettings = {
                multiTools = {getValue = function() return 1 end},
                narrowField = {getValue = no},
            },
            demand = {
                reader = {kind = 'plow', sample = function() return 'needed' end},
                audit = {record = {}, registerArc = yes},
            },
            ppc = {
                getCourse = function() return bendCourse end,
                getRelevantWaypointIx = function() return curIx end,
                getCurrentWaypointIx = function() return curIx end,
            },
            updateFieldworkOffset = noop,
            setMaxSpeed = noop,
            raiseImplements = noop,
            info = noop,
        }
        local ctrl = CpFieldArcController(strat)
        -- During scan, steering() MUST return nil (never empty {})
        ctrl:update(16)
        assert(ctrl.scan ~= nil, 'controller must begin scanning bend')
        assert(ctrl:steering(bendCourse) == nil, 'steering() must return nil during scan (not {})')
        for _ = 1, 800 do
            ctrl:update(16)
            if ctrl.active or ctrl.failure then break end
        end
        return ctrl, strat
    end

    -- Case 1: Tree at +2.1 m blocks 100% (3.23 m), progressive fallback selects safe 50% sweep!
    local ctrlPartial, stratPartial = runControllerWithTree(treeWallDist)
    assert(ctrlPartial.active and ctrlPartial.active.kind == 'partial compensation, verify ground',
            'tree blocking 100% sweep must select safe partial compensation, got ' ..
                    tostring(ctrlPartial.active and ctrlPartial.active.kind))
    local steerPartial = ctrlPartial:steering(bendCourse)
    assert(steerPartial ~= nil and next(steerPartial) ~= nil,
            'partial compensation must supply non-empty steering offsets')
    assert(stratPartial.demand.audit.arcUncertain == true, 'partial compensation must retain audit uncertainty')

    -- Case 2: Wall at +0.1 m blocks even 25% sweep -> original line AND steering() == nil (not {})!
    local ctrlNone = runControllerWithTree(0.1)
    assert(ctrlNone.active and ctrlNone.active.kind == 'original line, verify ground',
            'fully blocked sweep must fall back to original line')
    assert(ctrlNone:steering(bendCourse) == nil,
            'original line fallback must return nil from steering() so tightTurnOffset is not suppressed')

    CpArcWorkCheck.measure = origArcMeasure
    CpArcWorkCheck.straightProfile = origArcProfile
    CpRigSweep.init = origRigNew
    CpActiveWorkAreas.signature = origSig
    if origDemandEdge then CpDemandPlanner.isWorkEdge = origDemandEdge end
    CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode = origGetEffectiveMode
    CpVehicleSettings.getTurnBoundaryMode = origTurnBoundary
    CpHeadlandPlanner.measure = origPlannerMeasure
    AIUtil.canBackAtHeadland = origCanBack
    AIUtil.getOffsetForTowBarLength = origGetOff
end)

test('Task 6B-guard: CpFieldBoundaryGuard 1 m coarse hole rim gap fix', function()
    -- CpFieldBoundaryGuard 1 m coarse island rim gap fix (Field 41 wp 602 at 351.03/-138.49)
    local outerPoly = {{x = 300, z = -200}, {x = 400, z = -200}, {x = 400, z = -100}, {x = 300, z = -100}}
    -- Coarse 1 m detected hole around pole centered at (350, -140), radius 2.2 m -> covers (351.03, -138.49)!
    local holePoly = {{x = 348, z = -142}, {x = 352.2, z = -142}, {x = 352.2, z = -137.8}, {x = 348, z = -137.8}}
    local origFieldData, origFieldId = fieldDataFn, fieldIdFn
    fieldDataFn = function(x, z)
        -- Real non-field pole grass is ONLY within 1.0 m of (350, -140);
        -- (351.03, -138.49) is ~1.83 m away -> real Field 41 cultivated soil!
        local d = math.sqrt((x - 350) ^ 2 + (z + 140) ^ 2)
        return d > 1.0
    end
    fieldIdFn = function(x, z)
        if x < 300 then return 42 end
        return 41
    end
    CpFieldBoundaryGuard.clearCaches()
    local mockVeh = {
        getActiveFarm = function() return 1 end,
        getCpSettings = function() return {} end,
        getCourseGeneratorSettings = function() return {} end,
        getChildVehicles = function(self) return {self} end,
    }
    local plowTool = {
        spec_plow = {},
        getPlowLimitToField = yes,
        getIsAccessibleAtWorldPosition = yes,
        getActiveFarm = function() return 1 end,
    }
    local seederTool = {
        getIsAccessibleAtWorldPosition = yes,
        getActiveFarm = function() return 1 end,
    }
    local plowReader = {kind = 'plow', tool = plowTool, areaType = WorkAreaType.PLOW, farm = 1,
            currentFarm = function() return 1 end, sample = function() return 'needed' end}
    local seederReader = {kind = 'sow', tool = seederTool, areaType = WorkAreaType.SOWINGMACHINE, farm = 1,
            currentFarm = function() return 1 end, sample = function() return 'needed' end}

    local smartGuard = CpFieldBoundaryGuard(mockVeh, {turnRadius = 10}, 'smart', outerPoly, {holePoly})
    local strictGuard = CpFieldBoundaryGuard(mockVeh, {turnRadius = 10}, 'strict', outerPoly, {holePoly})
    -- Real own-field soil at (351.03, -138.49) inside 1 m coarse hole rim:
    local okPlow, whyPlow = smartGuard:allowsContact(351.03, -138.49, plowReader, 0, true)
    assert(okPlow == true, 'smart mode plow must NOT abort with scope on own-field soil in coarse hole rim: ' .. tostring(whyPlow))
    local okSeed, whySeed = smartGuard:allowsContact(351.03, -138.49, seederReader, 0, true)
    assert(okSeed == true, 'smart mode seeder must NOT abort with scope on own-field soil in coarse hole rim: ' .. tostring(whySeed))
    -- Strict mode MUST still reject!
    local okStrict, whyStrict = strictGuard:allowsContact(351.03, -138.49, plowReader, 0, true)
    assert(okStrict == false and whyStrict == 'scope', 'strict mode must still reject hole rim as scope')
    -- Real non-field pole center (350, -140) for seeder MUST still reject as island!
    local okPoleSeed, whyPoleSeed = smartGuard:allowsContact(350, -140, seederReader, 0, true)
    assert(okPoleSeed == false and whyPoleSeed == 'island', 'non-field-limited tool on actual non-field island must still reject')
    -- Neighbouring Field 42 (298, -140) MUST still reject as scope!
    local okNeigh, whyNeigh = smartGuard:allowsContact(298, -140, plowReader, 0, true)
    assert(okNeigh == false and whyNeigh == 'scope', 'neighbouring Field 42 must still be strictly rejected')

    fieldDataFn, fieldIdFn = origFieldData, origFieldId
    CpFieldBoundaryGuard.clearCaches()
end)

test('Task 6C: minor kinks ignored by findBends & smooth non-slamming limitSpeed()', function()
    local function buildStraightWithBend(angleDeg, R, spacing)
        local ang = math.rad(angleDeg)
        local sign = ang >= 0 and 1 or -1
        local absA = math.abs(ang)
        local wps = {}
        local function add(x, z)
            wps[#wps + 1] = {
                x = x, z = z, dToNext = 0,
                attributes = {isIslandBypass = no, isHeadlandTurn = no},
                getBoundaryId = function() return CourseGenerator.Headland.boundaryIdPrefix end,
                isHeadlandTurn = no,
            }
        end
        for d = 0, 35, spacing do add(d, 0) end
        local cx, cy = 35, sign * R
        local nArc = math.max(3, math.ceil(R * absA / spacing))
        for i = 1, nArc do
            local a = absA * i / nArc
            add(cx + R * math.sin(a), -(cy - sign * R * math.cos(a)))
        end
        local last = wps[#wps]
        for d = spacing, 35, spacing do
            add(last.x + d * math.cos(ang), last.z - d * math.sin(ang))
        end
        for i = 1, #wps - 1 do
            local dx, dz = wps[i + 1].x - wps[i].x, wps[i + 1].z - wps[i].z
            wps[i].dToNext = math.sqrt(dx * dx + dz * dz)
        end
        return {
            waypoints = wps,
            cpWorkArea = {},
            getNumberOfWaypoints = function() return #wps end,
            getWaypoint = function(_, i) return wps[i] end,
            isOnHeadland = yes,
            getHeadlandNumber = function() return 2 end,
            getDistanceBetweenWaypoints = function(_, a, b)
                local s = 0
                for k = a, b - 1 do s = s + (wps[k].dToNext or 0) end
                return s
            end,
        }
    end

    local origMode = CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode
    local origBound = CpVehicleSettings.getTurnBoundaryMode
    local origMeas = CpHeadlandPlanner.measure
    local origEdge = CpDemandPlanner and CpDemandPlanner.isWorkEdge
    CpDemandPlanner = CpDemandPlanner or {}
    CpDemandPlanner.isWorkEdge = function(c, ix) return ix >= 1 and ix < c:getNumberOfWaypoints() end
    CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode = function() return 1 end
    CpVehicleSettings.getTurnBoundaryMode = function() return 'smart' end
    local rig6c = {width = 9, overlap = 0.07, radius = 10, requiredRadius = 10, towLength = 10.2,
            canReverse = true, toolOffsetX = 0, frontMarker = -5.2, backMarker = -18.4,
            frontExtent = 4, backExtent = -18.4, rigLength = 22.4, boundaryMode = 'smart', margin = 0}
    CpHeadlandPlanner.measure = function() return rig6c end

    local function makeCtrl(course, curIx)
        local maxSpeedSeen = 15
        local s = {
            vehicle = {getChildVehicles = function() return {} end, lastSpeedReal = 0.0041}, -- ~15 km/h
            course = course, fieldWorkCourse = course, workWidth = 9, startWaypointIx = 1,
            state = 1, states = {WORKING = 1, TURNING = 2},
            settings = {
                turnSpeed = {getValue = function() return 8 end},
                fieldWorkSpeed = {getValue = function() return 15 end},
            },
            courseGeneratorSettings = {
                multiTools = {getValue = function() return 1 end},
                narrowField = {getValue = no},
            },
            demand = {reader = {kind = 'plow'}, audit = {record = {}}},
            ppc = {getCurrentWaypointIx = function() return curIx end},
            setMaxSpeed = function(_, v) if v < maxSpeedSeen then maxSpeedSeen = v end end,
        }
        return CpFieldArcController(s), s, function() return maxSpeedSeen end, function() maxSpeedSeen = 15 end
    end

    -- 1) Logged minor kinks (10.3 deg R=18.1 and -10.5 deg R=47.3) MUST NOT enter self.bends!
    local cKink1 = buildStraightWithBend(10.3, 18.1, 2.0)
    local ctrlK1 = makeCtrl(cKink1, 1)
    assert(#ctrlK1.bends == 0, '10.3 deg R=18.1 minor kink must be ignored by findBends, got ' .. #ctrlK1.bends)

    local cKink2 = buildStraightWithBend(-10.5, 47.3, 3.0)
    local ctrlK2 = makeCtrl(cKink2, 1)
    assert(#ctrlK2.bends == 0, '-10.5 deg R=47.3 gentle curve must be ignored by findBends, got ' .. #ctrlK2.bends)

    -- 2) Genuine 80 deg R=10.8 bend IS captured; background scan at 18 m out does NOT slam brakes!
    local cSharp = buildStraightWithBend(80, 10.8, 2.5)
    local ctrlS, sS, getMax, resetMax = makeCtrl(cSharp, 1)
    assert(#ctrlS.bends == 1, 'genuine 80 deg R=10.8 bend must be detected')
    local b = ctrlS.bends[1]
    ctrlS.scan = {bend = b, started = g_time, reserve = 16}
    -- At 18 m before bend.first: must keep full 15 km/h (NOT slam to 5 or 0!)
    sS.ppc.getCurrentWaypointIx = function() return math.max(1, b.first - 7) end
    resetMax()
    ctrlS:limitSpeed()
    assert(getMax() >= 14.9, string.format('background scan at ~17.5 m must not slam speed, got %.1f km/h', getMax()))

    -- Active 'direct' bend must NOT cap to turnSpeed!
    ctrlS.scan = nil
    ctrlS.active = {bend = b, kind = 'direct', through = #cSharp.waypoints}
    sS.ppc.getCurrentWaypointIx = function() return b.first end
    resetMax()
    ctrlS:limitSpeed()
    assert(getMax() >= 14.9, 'direct bend must preserve fieldWorkSpeed, got ' .. getMax())

    -- Active 'compensated' bend caps to turnSpeed inside bend, and immediately releases after bend.last!
    ctrlS.active = {bend = b, kind = 'compensated', through = #cSharp.waypoints}
    sS.ppc.getCurrentWaypointIx = function() return b.first + 1 end
    resetMax()
    ctrlS:limitSpeed()
    assert(getMax() <= 8.1, 'compensated sharp bend must limit to turnSpeed inside bend, got ' .. getMax())
    sS.ppc.getCurrentWaypointIx = function() return b.last + 1 end
    resetMax()
    ctrlS:limitSpeed()
    assert(getMax() >= 14.9, 'compensated bend must immediately release speed after bend.last, got ' .. getMax())

    CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode = origMode
    CpVehicleSettings.getTurnBoundaryMode = origBound
    CpHeadlandPlanner.measure = origMeas
    if origEdge then CpDemandPlanner.isWorkEdge = origEdge end
end)

test('Task 6D: reverse speed unlocked above 4 km/h & turnSpeed, plus fast PLAYER yield recovery', function()
    if not AITurn then dofile('scripts/ai/turns/AITurn.lua') end
    -- 1) AITurn reversing respects user reverseSpeed (12 km/h) even when turnSpeed is 8 km/h
    local dummyTurn = setmetatable({
        settings = {
            turnSpeed = {getValue = function() return 8 end},
            reverseSpeed = {getValue = function() return 12 end},
        },
        ppc = {isReversing = yes},
        state = 1,
        states = {INITIALIZING = 0, FINISHING_ROW = 2, ENDING_TURN = 3, WAITING_FOR_PATHFINDER = 4},
        turn = AITurn.turn,
    }, AITurn)
    local _, _, _, revSpd = dummyTurn:turn()
    assert(revSpd == 12, 'AITurn:turn reversing must use reverseSpeed (12), got ' .. tostring(revSpd))
    local _, _, _, gdSpd = dummyTurn:getDriveData(16)
    assert(gdSpd == 12, 'AITurn:getDriveData reversing must not cap reverseSpeed by turnSpeed (8), got ' .. tostring(gdSpd))
    dummyTurn.ppc.isReversing = no
    local _, _, _, fwdSpd = dummyTurn:turn()
    assert(fwdSpd == 8, 'AITurn:turn forward must still use turnSpeed (8), got ' .. tostring(fwdSpd))

    -- 2) CourseTurn:endTurn smartEntry smooth reverse speed profile (no 4 km/h hard cap!)
    local origDist = CpSmartTurnEntry.distance
    local commanded
    local testRem = 12.0
    CpSmartTurnEntry.distance = function() return testRem end
    local smartEnd = setmetatable({
        settings = {
            turnSpeed = {getValue = function() return 8 end},
            reverseSpeed = {getValue = function() return 12 end},
        },
        ppc = {isReversing = yes},
        vehicle = {lastSpeedReal = 0.002},
        turnContext = {smartEntry = {shortening = 0, maximum = 5}},
        driveStrategy = {
            frozen = false,
            isBeingHeld = no,
            setMaxSpeed = function(_, v) commanded = v end,
        },
        traceEntry = noop,
    }, CourseTurn)
    local origSmartLower = CpVehicleSettings.isSmartLower
    CpVehicleSettings.isSmartLower = yes
    smartEnd:endTurn(16)
    assert(commanded == 12, string.format('12 m reverse must command full reverseSpeed (12), got %.2f', commanded or -1))
    testRem = 2.0
    smartEnd:endTurn(16)
    assert(commanded > 5.5 and commanded < 7.0, string.format('2 m remaining should smoothly taper (~6.4 km/h), got %.2f', commanded))
    testRem = 0.25
    smartEnd:endTurn(16)
    assert(commanded >= 1.0 and commanded < 2.2, string.format('0.25 m remaining should taper near 1-2 km/h, got %.2f', commanded))
    -- Respect lower user setting (3 km/h)
    smartEnd.settings.reverseSpeed = {getValue = function() return 3 end}
    testRem = 12.0
    smartEnd:endTurn(16)
    assert(commanded == 3, 'lower user reverseSpeed (3 km/h) must be respected, got ' .. tostring(commanded))
    CpSmartTurnEntry.distance = origDist
    CpVehicleSettings.isSmartLower = origSmartLower

    -- 3) CpFieldMotionGuard fast PLAYER yield recovery (no 3 s ghost stall after player leaves!)
    dofile('scripts/ai/util/CpFieldMotionGuard.lua')
    local mgSpeed = 15
    local playerPresent = true
    local mgCourse = {id = 'mg_course'}
    local mgStrat = {
        vehicle = {
            lastSpeedReal = 0,
            getCpSettings = function() return {} end,
            getAIDirectionNode = function() return 1 end,
        },
        ppc = {getCourse = function() return mgCourse end, isReversing = no},
        proximityController = {lastContact = nil},
        frozen = false, isBeingHeld = no,
        setMaxSpeed = function(_, v) mgSpeed = v end,
        debug = noop,
    }
    local mg = CpFieldMotionGuard(mgStrat)
    mg.course, mg.forward, mg.straight, mg.stay, mg.mode = mgCourse, true, false, false, nil
    mg.probe = function()
        if playerPresent then
            return 1.2, {kind = 'moving', reason = 'player', part = 'tractor'}
        end
        return 10.0, nil
    end
    local origIsStopped = AIUtil.isStopped
    AIUtil.isStopped = yes
    g_time = 20000
    mg.nextProbe = 0
    mg:update(true, false, nil, false)
    assert(mgSpeed == 0 and mg.playerYield == true and mg.movingUntil == g_time + 400,
            'player in path must halt vehicle with short 400 ms playerYield window')
    -- Player walks away; 200 ms later fresh probe runs -> MUST resume immediately on same update!
    playerPresent = false
    g_time = g_time + 200
    mgSpeed = 15
    mg:update(true, false, nil, false)
    assert(mg.movingUntil == nil and mg.playerYield == nil and mg.blockedSince == nil and mgSpeed == 15,
            string.format('player stepping clear must release immediately (movingUntil=%s speed=%.1f)',
                    tostring(mg.movingUntil), mgSpeed))

    -- Contrast: traffic vehicle (not player) MUST still retain full 3000 ms movingUntil buffer!
    mg:reset()
    mg.course, mg.forward, mg.straight, mg.stay, mg.mode = mgCourse, true, false, false, nil
    local trafficPresent = true
    mg.probe = function()
        if trafficPresent then return 1.2, {kind = 'moving', part = 'tractor'} end
        return 10.0, nil
    end
    g_time = 25000
    mg.nextProbe = 0
    mg:update(true, false, nil, false)
    assert(mg.movingUntil == g_time + 3000 and mg.playerYield == nil,
            'traffic vehicle must retain full 3000 ms moving safety buffer')
    AIUtil.isStopped = origIsStopped
end)

test('Task 6E: universal 4-rig x 3-island bypass matrix, first-pass circling, zero double tightTurnOffset & default CCW', function()
    for _, dir in ipairs({'', 'test/', 'util/', 'pathfinder/', 'geometry/', 'courseGenerator/',
            'courseGenerator/genetic/', 'courseGenerator/geometry/'}) do
        package.path = package.path .. ';scripts/' .. dir .. '?.lua'
    end
    dofile('scripts/courseGenerator/test/require.lua')
    Logger.log = noop

    local fieldPoly = Polygon({Vertex(0, 0), Vertex(240, 0), Vertex(240, 240), Vertex(0, 240)})
    local fieldObj = CourseGenerator.Field('universal_island_matrix', 41, fieldPoly)

    local function makeRoundIsland(cx, cy, r, n)
        local pts = {}
        for k = 0, n - 1 do
            local a = 2 * math.pi * k / n
            pts[#pts + 1] = Vertex(cx + r * math.cos(a), cy + r * math.sin(a))
        end
        return Polygon(pts)
    end
    local function makeRectIsland(cx, cy, w, h)
        return Polygon({
            Vertex(cx - w / 2, cy - h / 2), Vertex(cx + w / 2, cy - h / 2),
            Vertex(cx + w / 2, cy + h / 2), Vertex(cx - w / 2, cy + h / 2),
        })
    end

    local rigs = {
        {name = '3m mounted', W = 3.0, R = 5.0, L = 0},
        {name = '4m short-tow', W = 4.0, R = 6.5, L = 3.5},
        {name = '9m long-tow', W = 9.0, R = 10.0, L = 10.2},
        {name = '18m wide-tow', W = 18.0, R = 9.0, L = 13.5},
    }
    local shapes = {
        {name = 'pole', poly = makeRoundIsland(120, 120, 1.2, 8)},
        {name = 'round8m', poly = makeRoundIsland(120, 120, 8.0, 16)},
        {name = 'elong2x16m', poly = makeRectIsland(120, 120, 2.0, 16.0)},
    }

    for _, sh in ipairs(shapes) do
        for _, rg in ipairs(rigs) do
            local ctx = CourseGenerator.FieldworkContext(fieldObj, rg.W, rg.R, 2)
            assert(ctx.headlandClockwise == false, 'FieldworkContext default headlandClockwise must be false (CCW)')
            ctx.towLength = rg.L
            local isl = CourseGenerator.Island.createFromBoundary(4, sh.poly:clone())
            isl:generateHeadlands(ctx, fieldPoly)
            local innerPoly = assert(isl:getInnermostHeadland():getPolygon())
            local bp = assert(isl:getSmallIslandBypassPolygon())
            assert(not bp:intersects(fieldPoly), sh.name .. '/' .. rg.name .. ' bypass must stay inside field')
            assert(not bp:intersects(isl:getBoundary()), sh.name .. '/' .. rg.name .. ' bypass must not intersect island')
            -- Whenever the widened safe circle fits in the field, first pass MUST circle it!
            assert(isl:canCircleSmallIsland() == true,
                    sh.name .. '/' .. rg.name .. ' open-field island must enable first-pass circling')

            local rWork = math.sqrt(math.max(0, innerPoly:getArea()) / math.pi)
            local rBypass = math.sqrt(math.max(0, bp:getArea()) / math.pi)

            if sh.name == 'pole' then
                if rg.L == 0 then
                    assert(rBypass >= rg.R - 0.35 and rBypass <= rg.R + 0.5,
                            string.format('mounted pole bypass should match R=%.1f, got %.2f', rg.R, rBypass))
                    assert(not bp[1]:getAttributes():isIslandBypassWidened(),
                            'mounted bypass must not set islandBypassWidened')
                else
                    local rBoundary = math.sqrt(math.max(0, isl:getBoundary():getArea()) / math.pi)
                    local rImpl = math.max(rWork, rBoundary + rg.W / 2)
                    local effTow = rg.L * 0.80
                    local rExpected = math.max(rg.R, math.sqrt(rImpl * rImpl + effTow * effTow))
                    assert(rBypass >= rExpected - 0.3 and rBypass <= rExpected + 0.5,
                            string.format('%s pole bypass expected ~%.2f m smooth circle, got %.2f m',
                                    rg.name, rExpected, rBypass))
                    assert(bp.circleCenter and bp.circleRadius,
                            rg.name .. ' compact circular pole must produce smooth true circle bypass')
                    -- Real two-body hitch steady-state implement radius keeps inner wing outside 1.2 m pole
                    local rImp = math.sqrt(math.max(0, rBypass ^ 2 - effTow ^ 2))
                    assert(rImp - rg.W / 2 >= 1.10,
                            string.format('%s pole inner wing clearance too tight: %.2f m', rg.name, rImp - rg.W / 2))
                    assert(bp[1]:getAttributes():isIslandBypassWidened() == true,
                            rg.name .. ' towed bypass must set islandBypassWidened for runtime double-offset guard')
                end
            elseif sh.name == 'round8m' and rg.L == 0 then
                -- Mounted tool whose turning radius < rWork keeps exact innerPoly untouched
                assert(isl.bypassPolygon == nil, 'mounted 3m tool on r=8m island needs zero extra widening')
            elseif sh.name == 'elong2x16m' then
                local innerDx, innerDy, midSideX, endY = 0, 0, 0, 0
                for _, v in ipairs(innerPoly) do
                    innerDx = math.max(innerDx, math.abs(v.x - 120))
                    innerDy = math.max(innerDy, math.abs(v.y - 120))
                end
                for _, v in ipairs(bp) do
                    if math.abs(v.y - 120) < 3.0 then midSideX = math.max(midSideX, math.abs(v.x - 120)) end
                    endY = math.max(endY, math.abs(v.y - 120))
                end
                local sideExtra = midSideX - innerDx
                local endExtra = endY - innerDy
                assert(endExtra > 1.0, string.format('%s elongated island ends must flare out, got +%.2f', rg.name, endExtra))
                local maxRatio = rg.W <= 10 and 0.65 or 0.85
                assert(sideExtra < endExtra * maxRatio,
                        string.format('%s elongated straight side (+%.2f) must stay tighter than curved end (+%.2f)',
                                rg.name, sideExtra, endExtra))
            end
        end
    end

    -- Also verify truly long 2x36m island for the 18m ultra-wide towed seeder keeps straight sides tight!
    local longIsl = CourseGenerator.Island.createFromBoundary(10, makeRectIsland(120, 120, 2.0, 36.0))
    local ctxLong18 = CourseGenerator.FieldworkContext(fieldObj, 18.0, 9.0, 2)
    ctxLong18.towLength = 13.5
    longIsl:generateHeadlands(ctxLong18, fieldPoly)
    local lIn, lBp = longIsl:getInnermostHeadland():getPolygon(), longIsl:getSmallIslandBypassPolygon()
    local lInDx, lInDy, lSideX, lEndY = 0, 0, 0, 0
    for _, v in ipairs(lIn) do lInDx = math.max(lInDx, math.abs(v.x - 120)); lInDy = math.max(lInDy, math.abs(v.y - 120)) end
    for _, v in ipairs(lBp) do
        if math.abs(v.y - 120) < 4.0 then lSideX = math.max(lSideX, math.abs(v.x - 120)) end
        lEndY = math.max(lEndY, math.abs(v.y - 120))
    end
    assert((lSideX - lInDx) < (lEndY - lInDy) * 0.4,
            string.format('18m seeder on 2x36m elongated island must keep straight sides tight (+%.2f vs end +%.2f)',
                    lSideX - lInDx, lEndY - lInDy))

    -- Edge-jammed pole (only 5.5 m from field boundary) where widened 11.7 m circle cannot fit:
    -- must gracefully fall back to canCircleSmallIsland() == false instead of forcing a tight death loop!
    local edgePole = CourseGenerator.Island.createFromBoundary(9, makeRoundIsland(120, 6.5, 1.2, 8))
    local ctxEdge = CourseGenerator.FieldworkContext(fieldObj, 9.0, 10.0, 1)
    ctxEdge.towLength = 10.2
    edgePole:generateHeadlands(ctxEdge, fieldPoly)
    assert(edgePole:canCircleSmallIsland() == false,
            'edge-jammed pole where safe outer circle cannot fit must disable 360-degree circling')

    -- Verify runtime AIDriveStrategyFieldWorkCourse:calculateTightTurnOffset suppresses
    -- double-offsetting on islandBypassWidened waypoints!
    local origCalcTTO = AIUtil.calculateTightTurnOffset
    local ttoCalled = false
    AIUtil.calculateTightTurnOffset = function() ttoCalled = true; return 3.0 end
    local wAttr = CourseGenerator.WaypointAttributes()
    wAttr:setIslandBypass()
    wAttr:setIslandBypassWidened()
    local mockStrat = {
        state = 1, states = {WORKING = 1, DRIVING_TO_WORK_START_WAYPOINT = 2},
        turnContext = {},
        tightTurnOffset = 2.0,
        course = {
            waypoints = {{attributes = wAttr}, {attributes = wAttr}},
            getCurrentWaypointIx = function() return 1 end,
            getNumberOfWaypoints = function() return 2 end,
        },
    }
    AIDriveStrategyFieldWorkCourse.calculateTightTurnOffset(mockStrat)
    assert(not ttoCalled and mockStrat.tightTurnOffset < 2.0,
            'calculateTightTurnOffset must NOT stack tightTurnOffset on pre-widened island bypass waypoints')
    AIUtil.calculateTightTurnOffset = origCalcTTO

    -- XML default & explicit override compatibility
    local f = assert(io.open('config/CourseGeneratorSettingsSetup.xml', 'r'))
    local xml = f:read('*a')
    f:close()
    assert(xml:find('name="headlandClockwise"%s+defaultBool="false"') ~= nil,
            'CourseGeneratorSettingsSetup.xml must set headlandClockwise defaultBool="false"')
    local ctxOv = CourseGenerator.FieldworkContext(fieldObj, 9, 10, 2)
    ctxOv:setHeadlandClockwise(true)
    assert(ctxOv.headlandClockwise == true, 'explicit setHeadlandClockwise(true) must remain honored')
end)

test('Task 7B: 4-headland corner-first budget floor keeps Pass 4 sharp corners & retains partial wide-sweep cpPreviewOffset', function()
    -- Reuse CourseGenerator already loaded by Task 6E; configure 4-headland trapezoid with 83.4 deg corner
    -- and an obstacle blocking Pass 1 corner #1 (forcing multi-scale round-corner fallback on Pass 1)
    -- while Pass 4's clean 83.4 deg corner MUST remain a sharp corner (never starved by preview budget!).
    local angle = math.rad(83.4)
    local trap = Polygon({
        Vertex(0, 0), Vertex(220, 0), Vertex(220 + 180 / math.tan(angle), 180), Vertex(0, 180)
    })
    local field = CourseGenerator.Field('budget_pass4', 41, trap)
    local rig = {width = 9, overlap = 0.07, radius = 10, requiredRadius = 10, towLength = 10.2,
            canReverse = true, toolOffsetX = 0, frontMarker = -5.2, backMarker = -18.4,
            frontExtent = 4, backExtent = -18.4, rigLength = 22.4, boundaryMode = 'smart', margin = 0}
    local g = {direction = 1, hitchX = 0, hitchZ = -2.6, turnRadius = 10, reach = 16,
            tool = true, axleLength = 7.6, towLength = 10.2,
            boxes = {{front = 4, back = -4, left = 2, right = -2},
                     {front = 0, back = -15, left = 4.5, right = -4.5, trailer = true}}}
    local origRigInit = CpRigSweep.init
    local origGuardCtor = CpFieldBoundaryGuard
    local origActiveRead = CpActiveWorkAreas.read
    local origGetOff = AIUtil.getOffsetForTowBarLength
    local origGetSteer = AIUtil.getSteeringParameters
    local origGetTurnR = AIUtil.getTurningRadius
    local origCanBack = AIUtil.canBackAtHeadland
    local origDemandCreate = CpFieldDemand and CpFieldDemand.create

    AIUtil.getOffsetForTowBarLength = function(r, t) return math.sqrt(r * r + t * t) - r end
    AIUtil.getSteeringParameters = function() return true, 10.2 end
    AIUtil.getTurningRadius = function() return 10 end
    AIUtil.canBackAtHeadland = yes
    CpFieldDemand = CpFieldDemand or {}
    CpFieldDemand.create = function() return {kind = 'plow'} end
    CpActiveWorkAreas.read = function()
        local areas = {
            {x = -4.5, z = -9 - g.hitchZ, ax = 4.5, az = 0, bx = 0, bz = 1.5, det = 4.5 * 1.5, kind = 'plow', trailing = true},
            {x = 0, z = -9 - g.hitchZ, ax = 4.5, az = 0, bx = 0, bz = 1.5, det = 4.5 * 1.5, kind = 'plow', trailing = true},
        }
        return areas, nil, {valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0,
                quality = 'fixture', complete = true, folded = false, consuming = false}
    end
    -- Tree right outside the top-left corner (x < 6, y > 170) blocks Pass 1 backing corner & 100% sweep
    -- while allowing partial wide sweep, leaving all Pass 2..4 corners unobstructed!
    CpRigSweep.init = function(self)
        self.geometry = g
        self.available = true
        self.reset = noop
        self.checkPose = function(_, pose)
            -- Roadside tree at distance > 12.2 m outside the top-left arc center (14.5, 165.5):
            -- blocks the sharp backing corner (apex at 14.14 m) and 100% sweep (~13.2 m),
            -- while allowing safe 50% partial wide-sweep (~11.6 m) to clear and write cpPreviewOffset!
            if pose.x < 14.5 and pose.y > 165.5 then
                local dc = math.sqrt((pose.x - 14.5) ^ 2 + (pose.y - 165.5) ^ 2)
                if dc > 12.2 then
                    return false, {kind = 'stationary', reason = 'tree', part = 'tractor'}
                end
            end
            return true
        end
    end
    local mockGuard = {holes = {}, checkPose = yes, allowsContact = function() return true, 'needed' end}
    local origBGNew = CpFieldBoundaryGuard.init
    CpFieldBoundaryGuard.init = function(self)
        self.holes, self.checkPose, self.allowsContact = {}, yes, mockGuard.allowsContact
        self.invalid = false
    end

    local v = {rig = rig, isServer = true, getCpSettings = function() return {} end}
    local check = CpFieldRouteCheck(v, rig, field:getBoundary())
    local ctx = CourseGenerator.FieldworkContext(field, 9, 10, 4)
    ctx:setStartLocation(90, 0):setFieldCornerRadius(7)
    ctx.towLength = 10.2
    ctx.cornerPolicy = {width = 9, towLength = 10.2, requiredRadius = 10, canReverse = true,
            preferSharp = false, checkBends = true, routeCheck = check}
    local fc = setmetatable({logger = Logger('test')}, CourseGenerator.FieldworkCourse)
    fc:_setContext(ctx)
    assert(fc:generateHeadlands() ~= false and fc:getNumberOfHeadlands() == 4, '4 headlands must generate')
    local pass4 = fc:getHeadlands()[4]:getPolygon()
    local pass4Corners = 0
    for _, pt in ipairs(pass4) do
        if pt.isCorner then pass4Corners = pass4Corners + 1 end
    end
    assert(pass4Corners == 4,
            string.format('Pass 4 must retain all 4 sharp corners (zero budget starvation!), got %d', pass4Corners))
    assert((check.reasons['unknown turn preview budget'] or 0) == 0 and
            (check.reasons['direct preview budget'] or 0) == 0,
            '4-headland generation must NOT exhaust preview budgets')

    -- Check that Pass 1's tree-blocked corner kept a safe partial cpPreviewOffset for WYSIWYG map display!
    local pass1 = fc:getHeadlands()[1]:getPolygon()
    local hasPreviewOff = false
    for _, pt in ipairs(pass1) do
        local off = pt:getAttributes().cpPreviewOffset
        if type(off) == 'number' and math.abs(off) > 0.2 then hasPreviewOff = true break end
    end
    assert(hasPreviewOff, 'tree-blocked Pass 1 round corner must preserve safe partial cpPreviewOffset for map display')

    CpRigSweep.init = origRigInit
    CpFieldBoundaryGuard.init = origBGNew
    CpActiveWorkAreas.read = origActiveRead
    AIUtil.getOffsetForTowBarLength = origGetOff
    AIUtil.getSteeringParameters = origGetSteer
    AIUtil.getTurningRadius = origGetTurnR
    AIUtil.canBackAtHeadland = origCanBack
    if origDemandCreate then CpFieldDemand.create = origDemandCreate end
end)

test('Task 7C: 2D CoursePlot & 3D CourseDisplay render cpPreviewOffset WYSIWYG with ZERO double offset', function()
    dofile('scripts/Waypoint.lua')
    dofile('scripts/Course.lua')
    -- Load CoursePlot & CourseDisplay with lightweight UI stubs
    g_screenHeight = 1080
    g_screenAspectRatio = 16 / 9
    CpGuiUtil = {getNormalizedRgb = function(r, g, b) return r / 255, g / 255, b / 255 end}
    Utils = Utils or {}
    Utils.getFilename = function(p) return p end
    GuiUtils = {getUVs = function() return {0, 0, 1, 1} end}
    Courseplay = Courseplay or {BASE_DIRECTORY = ''}
    createImageOverlay = function() return 1 end
    setOverlayUVs = noop
    g_i3DManager = {loadSharedI3DFile = function() return {children = {0}} end}
    link, unlink, setRigidBodyType, setTranslation, setVisibility, delete, getRootNode =
            noop, noop, noop, noop, noop, noop, function() return 0 end
    RigidBodyType.NONE = 0
    dofile('scripts/gui/plots/CoursePlot.lua')
    dofile('scripts/gui/CourseDisplay.lua')

    -- Straight course along +X (dx=1, dz=0) so positive offsetX shifts +Z!
    local wps = {}
    for i = 1, 5 do
        local w = Waypoint({x = (i - 1) * 5, z = 0})
        w.dx, w.dz, w.angle = 1, 0, 90
        if i == 3 then w.attributes.cpPreviewOffset = 2.4 end
        wps[i] = w
    end
    local fakeCourse = setmetatable({
        waypoints = wps, offsetX = 0, offsetZ = 0,
        temporaryOffsetX = {get = function() return 0 end},
        temporaryOffsetZ = {get = function() return 0 end},
        isTurnStartAtIx = no, isHeadlandTurnAtIx = no, shouldUsePathfinderToNextWaypoint = no,
    }, Course)

    -- 1) 2D CoursePlot keeps straight-ramp vertex i=3 and shifts it to z=+2.4 WITHOUT mutating wp[3]!
    local plot = CoursePlot()
    plot:setWaypoints(wps)
    local foundShifted = false
    for _, pt in ipairs(plot.waypoints) do
        if math.abs(pt.x - 10) < 0.01 then
            assert(math.abs(pt.z - 2.4) < 0.01, 'CoursePlot must shift display vertex by cpPreviewOffset (+2.4), got ' .. tostring(pt.z))
            foundShifted = true
        end
    end
    assert(foundShifted, 'CoursePlot must NOT drop straight waypoint carrying cpPreviewOffset')
    assert(wps[3].z == 0, 'CoursePlot MUST NOT mutate underlying Waypoint.z')

    -- 2) 3D CourseDataSourceDisplay renders cpPreviewOffset, uses workCurve ONLY when live (never sums both!),
    --    and leaves Course Editor (courseWrapper ~= nil) on raw un-offset waypoints!
    local disp = CourseDataSourceDisplay(fakeCourse, nil)
    local pPreview = disp:getPoint(3)
    assert(math.abs(pPreview.z - 2.4) < 0.01, '3D CourseDisplay must render cpPreviewOffset (+2.4), got ' .. tostring(pPreview.z))
    fakeCourse.workCurve = {[3] = 1.8}
    local pLive = disp:getPoint(3)
    assert(math.abs(pLive.z - 1.8) < 0.01, '3D CourseDisplay must use live workCurve (1.8) without double-adding cpPreviewOffset, got ' .. tostring(pLive.z))
    local dispEditor = CourseDataSourceDisplay(fakeCourse, {isSelected = no})
    assert(dispEditor:getPoint(3).z == 0, 'Course Editor display must keep raw un-offset waypoint coordinates')

    -- 3) Runtime Course:getWaypointPosition applies workCurve ONCE and never double-adds cpPreviewOffset!
    local _, _, gzLive = fakeCourse:getWaypointPosition(3)
    assert(math.abs(gzLive - 1.8) < 0.01, 'Course:getWaypointPosition must apply workCurve ONCE (1.8), got ' .. tostring(gzLive))
    fakeCourse.workCurve = nil
    local _, _, gzRaw = fakeCourse:getWaypointPosition(3)
    assert(math.abs(gzRaw - 0) < 0.01, 'Course:getWaypointPosition without workCurve must stay on un-offset work center (0)')
end)

test('Task 7D: CpCourseGeneratorFrame routes non-blocking generation advisories to status bar, not modal popup', function()
    local f = assert(io.open('scripts/gui/pages/CpCourseGeneratorFrame.lua', 'r'))
    local src = f:read('*a')
    f:close()
    -- Extract the exact post-generation advisory decision block and verify it never calls InfoDialog on partial/review/folded!
    assert(src:find("statusKey == 'CP_coverage_cropProtected'", 1, true) ~= nil,
            'CpCourseGeneratorFrame must restrict modal warning popup to true hard-blocked statuses')
    assert(src:find("if hazard or statusKey and not folded", 1, true) == nil,
            'legacy popup condition (hazard or statusKey and not folded) must be removed')
    assert(src:find("self:addStatusMessage(message,course)", 1, true) ~= nil,
            'routine non-blocking advisories must route to addStatusMessage')
end)

print(string.format('Fieldwork island & transfer suite: %d tests passed', passed))
