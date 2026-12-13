-- Run from the repository root with Lua 5.1.
-- Regression & benchmark suite for Direction 2:
--   - PathfinderContext maxTimeMs / yieldMs builder API & legacy compatibility
--   - HybridAStar / AStar / JumpPointSearch per-frame yieldMs slicing & maxTimeMs cap
--   - HybridAStarWithAStarInTheMiddle / HybridAStarWithJpsInTheMiddle shared multi-phase budget
--   - PathfinderConstraints checkPoseCoarse O(1) screening + exact analytic/final validation + 1,000-iter benchmark
--   - Local corner/recovery/makeup dynamic budgets in AIDriveStrategyFieldWorkCourse & CpFieldWorkRecovery
--   - Clean timeout fallback to next straight candidate or clean stop (zero stall, progress/gaps preserved)
--   - Shared CpRigSweep reuse across 20 candidates in nearestEntry & planWorkStartApproach

local passed = 0
local function test(name, fn)
    local ok, err = pcall(fn)
    assert(ok, 'FAIL [' .. name .. ']: ' .. tostring(err))
    passed = passed + 1
    print('PASS ' .. name)
end

local function noop() end
local function yes() return true end
local function no() return false end

-- Minimal deterministic GIANTS engine stand-ins for Lua 5.1
g_time = 0
g_updateLoopIndex = 1
g_i18n = { getText = function(_, k) return tostring(k) end }
g_currentMission = {
    terrainRootNode = 1,
    terrainSize = 2048,
    terrainDetailId = 1,
    nodeToObject = {},
    accessHandler = { canFarmAccessOtherId = function() return true end },
    aiSystem = { maxSlopeAngle = math.rad(15) },
    playerSystem = { getLocalPlayer = function() return { farmId = 1 } end },
}
g_farmlandManager = {
    getFarmlandIdAtWorldPosition = function() return 1 end,
    getFarmlandOwner = function() return 1 end,
    getFarmlandAtWorldPosition = function() return { isOwned = true } end,
    getCanAccessLandAtWorldPosition = function() return true end,
}
g_missionManager = {
    getIsMissionWorkAllowed = function() return false end,
    getMissionAtWorldPosition = function() return nil end,
}
g_fruitTypeManager = { fruitTypes = {} }
FruitType = { UNKNOWN = 0, POTATO = 1, GRASS = 2, MEADOW = 3 }
FSDensityMapUtil = {
    getFruitTypeIndexAtWorldPos = function() return nil, 0 end,
    getFieldDataAtWorldPosition = function(x, _, z)
        return x >= 0 and x <= 100 and z >= 0 and z <= 100
    end,
    getFruitArea = function() return 0, 0, 1, 0 end,
}
CollisionFlag = setmetatable({
    TERRAIN = 1,
    TERRAIN_DELTA = 2,
    WATER = 4,
    ROAD = 8,
    TRAFFIC_VEHICLE = 16,
    AI_BLOCKING = 32,
    PLAYER = 64,
}, {
    __index = function() return 0 end,
})
CollisionFlag.getHasGroupFlagSet = function(id, flag) return id == flag end
ClassIds = { TERRAIN_TRANSFORM_GROUP = 99 }
function getHasClassId() return false end
function entityExists(n) return type(n) == 'number' and n > 0 end
function getDate() return '000000' end
function printCallstack() end
function bitOR(a, b) return a + b end
function getDensityAtWorldPos() return 1 end

-- Virtual interval timer controllable by tests
local virtualNowMs = 0
local openTimerCount = 0
local timerStarts = {}
local nextTimerId = 1
local function resetTimer(now)
    virtualNowMs = now or 0
    openTimerCount = 0
    timerStarts = {}
    nextTimerId = 1
end
function openIntervalTimer()
    local id = nextTimerId
    nextTimerId = nextTimerId + 1
    timerStarts[id] = virtualNowMs
    openTimerCount = openTimerCount + 1
    return id
end
function readIntervalTimerMs(id)
    if id and timerStarts[id] ~= nil then
        return virtualNowMs - timerStarts[id]
    end
    return 0
end
function closeIntervalTimer(id)
    if id and timerStarts[id] ~= nil then
        timerStarts[id] = nil
        openTimerCount = openTimerCount - 1
    end
end

-- Simple 2D node transform stand-ins (local X left, local Z forward, world y = -z in State3D)
local function makeNode(x, z, yawRad)
    return {
        x = x or 0,
        z = z or 0,
        yaw = yawRad or 0,
        getPosition = function(self) return self.x, 0, self.z end,
    }
end
local function shiftNode(n, side, along)
    -- Heading yawRad: 0 = +Z (game), pi/2 = +X
    local sx, sz = math.sin(n.yaw), math.cos(n.yaw)
    local lx, lz = sz, -sx
    return makeNode(n.x + along * sx + side * lx, n.z + along * sz + side * lz, n.yaw)
end
function getWorldTranslation(n)
    if type(n) == 'table' then return n.x or 0, 0, n.z or 0 end
    return 0, 0, 0
end
function localToWorld(n, lx, ly, lz)
    if type(n) == 'table' then
        local p = shiftNode(n, lx or 0, lz or 0)
        return p.x, ly or 0, p.z
    end
    return lx or 0, ly or 0, lz or 0
end
function worldToLocal(n, wx, wy, wz)
    if type(n) == 'table' then
        local dx, dz = (wx or 0) - (n.x or 0), (wz or 0) - (n.z or 0)
        local sx, sz = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
        local lx, lz = sz, -sx
        return dx * lx + dz * lz, wy or 0, dx * sx + dz * sz
    end
    return 0, 0, 0
end
function localToLocal(a, b, lx, ly, lz)
    local wx, wy, wz = localToWorld(a, lx or 0, ly or 0, lz or 0)
    return worldToLocal(b, wx, wy, wz)
end
function localDirectionToWorld(n, dx, dy, dz)
    if type(n) == 'table' then
        local sx, sz = math.sin(n.yaw or 0), math.cos(n.yaw or 0)
        local lx, lz = sz, -sx
        return (dz or 0) * sx + (dx or 0) * lx, dy or 0, (dz or 0) * sz + (dx or 0) * lz
    end
    return dx or 0, dy or 0, dz or 1
end
function localDirectionToLocal(a, b, dx, dy, dz)
    local wx, wy, wz = localDirectionToWorld(a, dx or 0, dy or 0, dz or 1)
    local sx, sz = math.sin(b.yaw or 0), math.cos(b.yaw or 0)
    local lx, lz = sz, -sx
    return wx * lx + wz * lz, wy, wx * sx + wz * sz
end
function setTranslation(n, x, _, z)
    if type(n) == 'table' then n.x, n.z = x, z end
end
function setRotation(n, _, yRot, _)
    if type(n) == 'table' then n.yaw = yRot or 0 end
end
function localRotationToWorld(n, _, heading, _)
    return 0, (n.yaw or 0) + (heading or 0), 0
end
function getTerrainHeightAtWorldPos(_, x, _, z) return 10 end
function getTerrainNormalAtWorldPos() return 0, 1, 0 end
function raycastClosest(x, y, z, dx, dy, dz, dist, cb, obj)
    if obj and obj[cb] then obj[cb](obj, g_currentMission.terrainRootNode, x, 10, z) end
end
MathUtil = {
    getYRotationFromDirection = function(dx, dz) return math.atan2(dx, dz) end,
    vector2Length = function(x, y) return math.sqrt(x * x + y * y) end,
}

g_Courseplay = {
    globalSettings = {
        getSettings = function()
            return {
                deltaAngleRelaxFactorDeg = { getValue = function() return 10 end },
                maxDeltaAngleAtGoalDeg = { getValue = function() return 45 end },
            }
        end
    }
}
CpDebug = {
    DBG_PATHFINDER = 1,
    DBG_FIELDWORK = 2,
    DBG_TURN = 3,
    isChannelActive = no,
    getText = function() return '' end,
}
CpUtil = {
    debugVehicle = noop,
    debugFormat = noop,
    infoVehicle = noop,
    getName = function(v) return v and v.name or 'mock' end,
    getDefaultCollisionFlags = function() return 0 end,
    createNode = function() return makeNode(0, 0, 0) end,
}
Utils = { overwrittenFunction = function(orig) return orig end }
VariableWorkWidth = {}
AIDriveStrategyFieldCourse = {}
Markers = { refreshMarkerNodes = noop }
AIMessageCpBoundaryUnsafe = { new = function() return 'boundary_unsafe' end }
AIMessageCpWorkIncomplete = { new = function() return 'work_incomplete' end }
AIMessageCpErrorNoPathFound = { new = function() return 'no_path_found' end }

-- Load real Courseplay modules under test
dofile('scripts/CpObject.lua')
dofile('scripts/Logger.lua')
dofile('scripts/pathfinder/BinaryHeap.lua')
dofile('scripts/util/CpMathUtil.lua')
dofile('scripts/courseGenerator/CourseGenerator.lua')
dofile('scripts/courseGenerator/WaypointAttributes.lua')
CourseGenerator.isRunningInGame = function() return true end
CourseGenerator.addDebugPolyline = noop
dofile('scripts/geometry/Vector.lua')
dofile('scripts/courseGenerator/geometry/LineSegment.lua')
dofile('scripts/pathfinder/State3D.lua')
dofile('scripts/geometry/Vertex.lua')
dofile('scripts/geometry/Polyline.lua')
dofile('scripts/geometry/Polygon.lua')
dofile('scripts/courseGenerator/geometry/Slider.lua')
dofile('scripts/pathfinder/AnalyticSolution.lua')
dofile('scripts/pathfinder/Dubins.lua')
dofile('scripts/pathfinder/ReedsShepp.lua')
dofile('scripts/pathfinder/ReedsSheppSolver.lua')
dofile('scripts/pathfinder/HybridAStar.lua')
dofile('scripts/pathfinder/AStar.lua')
dofile('scripts/pathfinder/HybridAStarWithAStarInTheMiddle.lua')
dofile('scripts/pathfinder/JumpPointSearch.lua')
dofile('scripts/pathfinder/PathfinderContext.lua')
dofile('scripts/pathfinder/PathfinderUtil.lua')
dofile('scripts/pathfinder/PathfinderConstraints.lua')
dofile('scripts/ai/PathfinderController.lua')
dofile('scripts/ai/PurePursuitController.lua')
dofile('scripts/ai/ProximityController.lua')

-- Additional fieldwork stand-ins
CpFieldUtil = {
    isOnField = function(x, z) return x >= 0 and x <= 100 and z >= 0 and z <= 100 end,
    getFieldIdAtWorldPosition = function(x, z)
        if x >= 0 and x <= 100 and z >= 0 and z <= 100 then return 41 end
        return 0
    end,
    getFieldNumUnderVehicle = function() return 41 end,
}
CpVehicleSettings = {
    getTurnBoundaryMode = function() return 'strict' end,
    isSmartLower = no,
    isSmartRaise = no,
    lowerEarly = yes,
    raiseLate = no,
}
AIUtil = {
    getTurningRadius = function(v) return v and v.turnRadius or 10 end,
    getTowBarLength = function(v) return v and v.towBarLength or 10 end,
    getWidth = function() return 3 end,
    getDirectionNode = function(v) return v:getAIDirectionNode() end,
    getFirstReversingImplementWithWheels = function() return nil end,
    getSteeringParameters = function(v) return true, v and v.towBarLength or 10 end,
    canReverse = function(v) return not (v and v.noReverse) end,
    canBackAtHeadland = function(v) return not (v and v.noReverse) end,
    canBackStraight = no,
    isStopped = yes,
    isReversing = no,
}
WorkWidthUtil = {
    getAIMarkers = function(o) return o.left, o.right, o.back end,
}
ImplementUtil = {
    getDistanceToImplementNode = function() return 0 end,
}
VehicleSizeScanner = function()
    return { scan = noop, getLength = function() return 5 end }
end
PathfinderCollisionDetector = CpObject()
function PathfinderCollisionDetector:init() end
function PathfinderCollisionDetector:findCollidingShapes() return 0 end
PathfinderCollisionDetector.NODES_TO_IGNORE = {}

CpFieldDemand = { cropSafety = yes }
CpActiveWorkAreas = { selection = function() return true, false end }
CpDemandPlanner = {
    isWorkEdge = function(c, i) return i > 0 and i < c:getNumberOfWaypoints() and not c.points[i].connector end,
}

-- Load real CpFieldBoundaryGuard, CpRigSweep, WorkStartHandler, CpCornerApproach, strategies & recovery
dofile('scripts/ai/util/CpFieldBoundaryGuard.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/util/CpFieldMotionGuard.lua')
dofile('scripts/ai/turns/WorkStartHandler.lua')
dofile('scripts/ai/turns/CpCornerApproach.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
dofile('scripts/ai/turns/HeadlandTurnCheck.lua')
dofile('scripts/ai/strategies/AIDriveStrategyCourse.lua')
dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')
dofile('scripts/ai/strategies/CpFieldWorkRecovery.lua')

-- Minimal Course + RowStartOrFinishContext + StartRowOnly stand-ins for strategy tests
local function makeCourse(points)
    local c = { points = points }
    function c:getWaypoint(i) return self.points[i] end
    function c:getWaypointPosition(i)
        local p = self.points[i]
        return p.x, 0, p.z
    end
    function c:getWaypointYRotation(i) return self.points[i].yaw or 0 end
    function c:getNumberOfWaypoints() return #self.points end
    function c:isReverseAt(i) return self.points[i].rev == true end
    function c:getDistanceBetweenWaypoints(i, j)
        local a, b = self.points[i], self.points[j]
        return math.sqrt((b.x - a.x) ^ 2 + (b.z - a.z) ^ 2)
    end
    function c:getDistanceBetweenVehicleAndWaypoint(v, i)
        local vx, _, vz = getWorldTranslation(v:getAIDirectionNode())
        local p = self.points[i]
        return math.sqrt((p.x - vx) ^ 2 + (p.z - vz) ^ 2)
    end
    function c:isTurnStartAtIx(i) return self.points[i].isTurn == true end
    function c:isHeadlandTurnAtIx() return false end
    function c:isOnConnectingPath(i) return self.points[i].connector == true end
    function c:isHeadlandTransition() return false end
    function c:shouldUsePathfinderToNextWaypoint() return false end
    function c:getOffset() return 0 end
    function c:setOffset() end
    function c:isLastWaypointIx(i) return i == #self.points end
    function c:setNodeToWaypoint(out, i)
        local p = self.points[i]
        out.x, out.z, out.yaw = p.x, p.z, p.yaw or math.rad(p.angle or 0)
    end
    return c
end

Course = setmetatable({
    createFromNode = function(_, n, _, first, last)
        return makeCourse({ shiftNode(n, 0, first), shiftNode(n, 0, last) })
    end,
}, {
    __call = function(_, _, points) return makeCourse(points) end,
})
RowStartOrFinishContext = function(_, course, ix, endIx, nodes, width, fm, bm)
    local wp = course:getWaypoint(endIx)
    local n = makeNode(wp.x, wp.z, wp.yaw or math.rad(wp.angle or 0))
    return {
        turnStartWpIx = ix,
        turnEndWpIx = endIx,
        turnEndWp = wp,
        workStartNode = n,
        frontMarkerDistance = fm,
        backMarkerDistance = bm,
    }
end
StartRowOnly = function(_, _, _, _, approach)
    return { getCourse = function() return approach end }
end
CpFieldWorkCoverage = function()
    return {
        pending = 0,
        gaps = {},
        pendingCount = function(self) return self.pending end,
        firstPendingIx = function(self) return self.gaps[1] and self.gaps[1].from or nil end,
        interrupt = function(self, ix, from, _, start)
            self.pending = self.pending + 1
            table.insert(self.gaps, { from = from, to = ix, start = start })
        end,
        getWorkingExtents = function() return -5.2, -15.0 end,
        nextPass = function(self) return self.queuedPlan, self.pending end,
    }
end

local function setting(val) return { getValue = function() return val end } end
local function makeMockVehicle(x, z, yawRad, turnRadius, useJps)
    local dir = makeNode(x or 50, z or 50, yawRad or math.pi / 2)
    local settings = {
        useJps = setting(useJps == true),
        penaltyFactor = setting(1),
        turnOnField = setting(true),
        avoidFruit = setting(true),
        allowReversePathfinding = setting(false),
        fieldSpeed = setting(20),
        turnSpeed = setting(10),
        reverseSpeed = setting(5),
    }
    local v = {
        name = 'TestTractor',
        turnRadius = turnRadius or 10,
        towBarLength = 10,
        size = { width = 3, length = 5, widthOffset = 0, lengthOffset = 0 },
        rootNode = dir,
        dirNode = dir,
        settings = settings,
        getAIDirectionNode = function(self) return self.dirNode end,
        getCpSettings = function(self) return self.settings end,
        getRootVehicle = function(self) return self end,
        getAttachedImplements = function() return {} end,
        getChildVehicles = function(self) return self.children or { self } end,
        getActiveFarm = function() return 1 end,
        stopCurrentAIJob = function(self, msg) self.stoppedMessage = msg end,
    }
    return v
end

-- ============================================================================
-- TEST 1: PathfinderContext builder API & backwards-compatible defaults
-- ============================================================================
test('PathfinderContext exposes maxTimeMs and yieldMs with nil legacy defaults', function()
    local v = makeMockVehicle()
    local ctx = PathfinderContext(v)
    assert(ctx._maxIterations == HybridAStar.defaultMaxIterations, 'default maxIterations preserved')
    assert(ctx._maxTimeMs == nil, 'default maxTimeMs is nil (unlimited)')
    assert(ctx._yieldMs == nil, 'default yieldMs is nil (legacy 20 ms)')

    ctx:maxIterations(2500):yieldMs(5):maxTimeMs(2500)
    assert(ctx._maxIterations == 2500)
    assert(ctx._yieldMs == 5)
    assert(ctx._maxTimeMs == 2500)
    local s = tostring(ctx)
    assert(s:find('_maxTimeMs: 2500', 1, true) and s:find('_yieldMs: 5', 1, true), 'tostring prints new fields')
end)

-- ============================================================================
-- TEST 2: Per-frame yieldMs slicing & maxTimeMs termination (HybridAStar, AStar, JPS)
-- ============================================================================
-- Helper: keep goal valid so HybridAStar:initRun enters search, while an impassable ring forces bounded search
local function outsideWallRing(n, gx, gy)
    local dx, dy = n.x - gx, n.y - gy
    local d2 = dx * dx + dy * dy
    return d2 < 2.25 or d2 > 49
end

test('HybridAStar enforces yieldMs frame slice and maxTimeMs cap without timer leaks', function()
    resetTimer(0)
    local v = makeMockVehicle(10, 10, 0, 10)
    local stepCostMs = 1.2
    local constraints = CpObject(PathfinderConstraintInterface)()
    function constraints:isValidNode(node)
        return outsideWallRing(node, 45, -45)
    end
    function constraints:isValidAnalyticSolutionNode()
        return false
    end
    function constraints:getHeadingNodePenalty()
        virtualNowMs = virtualNowMs + stepCostMs
        return 0
    end

    local pf = HybridAStar(v, 200, 40000, true, 5, 50)
    assert(pf.yieldMs == 5 and pf.maxTimeMs == 50)

    local start = State3D(10, -10, 0)
    local goal = State3D(45, -45, 0)
    local res = pf:start(start, goal, 10, false, constraints, 0)
    local maxSliceMs = 0
    local frames = 0
    while not res.done do
        local before = virtualNowMs
        res = pf:resume()
        local slice = virtualNowMs - before
        if slice > maxSliceMs then maxSliceMs = slice end
        frames = frames + 1
        assert(frames < 200, 'must terminate cleanly, never loop infinitely')
    end

    assert(res.done == true and res.path == nil, 'timed out search returns done=true, path=nil')
    assert(pf.timedOut == true, 'timedOut flag set')
    assert(pf.elapsedMs >= 50, 'elapsedMs reached maxTimeMs: ' .. tostring(pf.elapsedMs))
    assert(pf.iterations < 50, 'stopped far below 40,000 iters: ' .. tostring(pf.iterations))
    assert(pf.yields >= 5, 'yielded across multiple short slices: ' .. tostring(pf.yields))
    -- Each expansion evaluates up to 3 primitives (~3.6 ms), so slice never approaches legacy 20+ ms
    assert(maxSliceMs < 12, 'max single-frame slice stayed well below 20 ms: ' .. tostring(maxSliceMs))
    assert(openTimerCount == 0, 'zero leaked interval timers: ' .. tostring(openTimerCount))
end)

test('HybridAStar respects yieldMs clamping (>= 1) and maxIterations termination', function()
    resetTimer(0)
    local v = makeMockVehicle()
    local constraints = CpObject(PathfinderConstraintInterface)()
    function constraints:isValidAnalyticSolutionNode() return false end
    function constraints:isValidNode(n) return outsideWallRing(n, 50, -50) end

    local pf = HybridAStar(v, 100, 45, true, 0.2, 2500)
    assert(pf.yieldMs == 1, 'yieldMs clamped to >= 1')
    local res = pf:start(State3D(10, -10, 0), State3D(50, -50, 0), 10, false, constraints, 0)
    while not res.done do
        res = pf:resume()
    end
    assert(res.done == true and res.path == nil)
    assert(pf.iterations == 45, 'stopped cleanly at maxIterations=45, got ' .. tostring(pf.iterations))
    assert(pf.timedOut == false, 'iteration cap did not falsely set timedOut')
    assert(openTimerCount == 0)
end)

test('AStar and JumpPointSearch inherit yieldMs and maxTimeMs via setBudget', function()
    for _, cls in ipairs({ AStar, JumpPointSearch }) do
        resetTimer(0)
        local v = makeMockVehicle()
        local constraints = CpObject(PathfinderConstraintInterface)()
        function constraints:isValidNode(n)
            return outsideWallRing(n, 80, -80)
        end
        function constraints:getHeadingNodePenalty()
            virtualNowMs = virtualNowMs + (cls == JumpPointSearch and 0.05 or 0.4)
            return 0
        end
        local pf = cls(v, 100, 40000)
        pf:setBudget(4, 25)
        local res = pf:start(State3D(10, -10, 0), State3D(80, -80, 0), 10, false, constraints, 0)
        local maxSlice = 0
        local frames = 0
        while not res.done do
            local t0 = virtualNowMs
            res = pf:resume()
            local dt = virtualNowMs - t0
            if dt > maxSlice then maxSlice = dt end
            frames = frames + 1
            assert(frames < 200)
        end
        assert(res.done and res.path == nil, cls == AStar and 'AStar timed out cleanly' or 'JPS timed out cleanly')
        assert(pf.timedOut == true and pf.elapsedMs >= 25)
        assert(pf.yields >= 2, 'yielded on yieldMs=4')
        assert(openTimerCount == 0)
    end
end)

-- ============================================================================
-- TEST 3: Shared multi-phase budget across HybridAStarWithAStarInTheMiddle & JPS
-- ============================================================================
test('HybridAStarWithAStarInTheMiddle and JPS share total maxTimeMs across phases via PathfinderUtil', function()
    for _, useJps in ipairs({ false, true }) do
        resetTimer(0)
        local v = makeMockVehicle(10, 10, math.pi / 2, 10, useJps)
        local constraints = CpObject(PathfinderConstraintInterface)()
        constraints.turnRadius = 10
        constraints.trailerHitchLength = 0
        local pfRef
        function constraints:isValidAnalyticSolutionNode() return false end
        function constraints:isValidNode(n)
            -- Let fast A*/JPS pass reach goal easily, then wall off goal during Hybrid phase
            if pfRef and pfRef.phase == pfRef.ALL_HYBRID then
                return outsideWallRing(n, 25, -10)
            end
            return true
        end
        function constraints:getHeadingNodePenalty()
            local isFast = pfRef and pfRef.phase == pfRef.FAST
            if isFast then
                virtualNowMs = virtualNowMs + (useJps and 0.05 or 0.4)
            else
                virtualNowMs = virtualNowMs + 1.0
            end
            return 0
        end

        -- Short goal (15 m apart): Phase 1 FAST succeeds, then Phase 2 ALL_HYBRID runs and shares budget!
        local pf = useJps
            and HybridAStarWithJpsInTheMiddle(v, 100, 5000, true, nil, 5, 40)
            or HybridAStarWithAStarInTheMiddle(v, 100, 5000, true, nil, 5, 40)
        pfRef = pf
        assert(pf.budget and pf.budget.maxTimeMs == 40, 'shared budget table created')
        assert(pf.startHybridAStarPathfinder.budget == pf.budget, 'start HybridAStar shares budget')
        assert(pf.middlePathfinder.budget == pf.budget, 'middle pathfinder shares budget')
        assert(pf.endHybridAStarPathfinder.budget == pf.budget, 'end HybridAStar shares budget')
        assert(pf.middlePathfinder.yieldMs == 5 and pf.startHybridAStarPathfinder.yieldMs == 5)

        local res = pf:start(State3D(10, -10, 0), State3D(25, -10, 0), 10, false, constraints, 0)
        local frames = 0
        while not res.done do
            res = pf:resume()
            frames = frames + 1
            assert(frames < 200)
        end
        local p1 = pf.middlePathfinder.elapsedMs
        local p2 = pf.startHybridAStarPathfinder.elapsedMs
        assert(res.done and res.path == nil, 'shared budget terminated cleanly')
        assert(p1 > 0 and p2 > 0, string.format('both phases ran (p1=%.1f, p2=%.1f)', p1, p2))
        assert(math.abs((p1 + p2) - pf.budget.elapsedMs) < 1e-6, 'shared budget equals exact sum of phases')
        assert(pf.budget.elapsedMs >= 40, 'shared budget accumulated >= 40 ms: ' .. tostring(pf.budget.elapsedMs))
        assert(p2 < 40, string.format('phase 2 received only remaining budget (p1=%.1f, p2=%.1f)', p1, p2))
        assert(openTimerCount == 0)

        -- Also verify PathfinderUtil.startPathfinding forwards yieldMs & maxTimeMs cleanly
        resetTimer(0)
        local fastConstraints = CpObject(PathfinderConstraintInterface)()
        fastConstraints.turnRadius = 10
        fastConstraints.trailerHitchLength = 0
        function fastConstraints:getHeadingNodePenalty()
            virtualNowMs = virtualNowMs + 2.5
            return 0
        end
        local pf2, r2 = PathfinderUtil.startPathfinding(
            v, State3D(10, -10, 0), State3D(25, -10, 0), fastConstraints, false, true, 5000, 5, 10
        )
        assert(pf2.budget and pf2.budget.maxTimeMs == 10 and pf2.yieldMs == 5, 'PathfinderUtil forwarded yieldMs & maxTimeMs')
        while not r2.done do r2 = pf2:resume() end
        assert(r2.done and r2.path == nil)
        assert(pf2.phase == pf2.FAST, 'aborted in FAST phase without starting phase 2 when phase 1 exhausted budget')
        assert(openTimerCount == 0)
    end
end)

-- ============================================================================
-- TEST 4: PathfinderConstraints checkPoseCoarse screening, exact analytic check,
--         ignoreFruit short-circuit, and quantitative 1,000-iter benchmark
-- ============================================================================
test('PathfinderConstraints uses checkPoseCoarse for node penalty & preserves exact analytic rejection (1,000-iter benchmark)', function()
    resetTimer(0)
    -- 100x100 m field with a 12x12 m island at (44..56, 44..56)
    local fieldPoly = { {x=0, z=0}, {x=100, z=0}, {x=100, z=100}, {x=0, z=100} }
    local islandPoly = { {x=44, z=44}, {x=56, z=44}, {x=56, z=56}, {x=44, z=56} }
    local v = makeMockVehicle(20, 20, math.pi / 2, 10)
    v.cpGetFieldPolygon = function() return fieldPoly end
    v.cpGetIslandPolygons = function() return { islandPoly } end
    v.cpGetFieldPosition = function() return 20, 20 end

    -- 5-box trailing implement geometry (tractor + drawbar + chassis + 2 wings, matching real JD 2730 scale)
    local geom = {
        vehicle = v, tool = true, hitchX = 0, hitchZ = -2.6, axleLength = 10.3, turnRadius = 10,
        reach = 15.8, margin = 0.2, incomplete = false,
        boxes = {
            { part = 'tractor', trailer = false, left = 1.6, right = -1.6, front = 2.6, back = -2.6 },
            { part = 'drawbar', trailer = true,  left = 0.6, right = -0.6, front = 0.0, back = -5.0 },
            { part = 'tool',    trailer = true,  left = 1.8, right = -1.8, front = -5.0, back = -15.6 },
            { part = 'tool',    trailer = true,  left = 4.6, right = 1.8,  front = -6.0, back = -11.0 },
            { part = 'tool',    trailer = true,  left = -1.8, right = -4.6, front = -6.0, back = -11.0 },
        },
    }

    local guardFull = CpFieldBoundaryGuard(v, geom, 'strict', fieldPoly, { islandPoly })
    assert(not guardFull.invalid, 'guard initialized cleanly')

    -- Fallback: custom guard without checkPoseCoarse calls checkPose cleanly
    local fullFallbackCalls = 0
    local origCheckPose = guardFull.checkPose
    local fallbackGuard = {
        mode = guardFull.mode,
        checkPose = function(_, pose)
            fullFallbackCalls = fullFallbackCalls + 1
            return origCheckPose(guardFull, pose)
        end,
    }
    local ctxPre = PathfinderContext(v):offFieldPenalty(100):boundaryGuard(fallbackGuard):ignoreFruit(true)
    local cPre = PathfinderConstraints(ctxPre)
    assert(cPre:getHeadingNodePenalty(State3D(20, -20, 0)) == 0, 'interior node zero penalty')
    assert(cPre:getHeadingNodePenalty(State3D(98, -20, 0)) > 0, 'off-field edge node penalized')
    assert(cPre:getHeadingNodePenalty(State3D(50, -50, 0)) > 0, 'island node penalized')
    assert(fullFallbackCalls == 3, 'fallback guard invoked checkPose 3 times')

    -- Verify ignoreFruit(true) skips PathfinderUtil.hasFruit completely
    local hasFruitCalls = 0
    local origHasFruit = PathfinderUtil.hasFruit
    PathfinderUtil.hasFruit = function(...)
        hasFruitCalls = hasFruitCalls + 1
        return origHasFruit(...)
    end
    cPre:getStaticNodePenalty(State3D(20, -20, 0))
    cPre:isValidAnalyticSolutionNode(State3D(20, -20, 0), false, false)
    assert(hasFruitCalls == 0, 'ignoreFruit(true) skips hasFruit queries completely, got ' .. tostring(hasFruitCalls))
    PathfinderUtil.hasFruit = origHasFruit

    -- Post-merge fast path: attach strict-subset checkPoseCoarse (actual box corners + center, NO 0.75 m interior lattice)
    local guardCoarse = CpFieldBoundaryGuard(v, geom, 'strict', fieldPoly, { islandPoly })
    local exactCalls, coarseCalls = 0, 0
    local baseExact = guardCoarse.checkPose
    guardCoarse.checkPose = function(self, pose)
        exactCalls = exactCalls + 1
        return baseExact(self, pose)
    end
    -- Strict-subset coarse screen matching @perf-cache-architect contract:
    -- checks center + actual g.boxes 4 corners against field polygon & island holes (O(boxes), no interior lattice)
    guardCoarse.checkPoseCoarse = function(self, pose)
        coarseCalls = coarseCalls + 1
        if not self:contains(pose.x, -pose.y) then return false, { kind = 'boundary', reason = 'field limit' } end
        local ok = CpRigSweep.corners(self.geometry, pose, function(cx, cy)
            return self:contains(cx, -cy)
        end)
        if not ok then return false, { kind = 'boundary', reason = 'field limit' } end
        return true
    end

    local ctxCoarse = PathfinderContext(v):offFieldPenalty(100):boundaryGuard(guardCoarse):ignoreFruit(true)
    local cCoarse = PathfinderConstraints(ctxCoarse)

    -- Analytic solution check:
    -- 1. Off-field node rejected immediately by checkPoseCoarse (0 exact checkPose calls!)
    exactCalls, coarseCalls = 0, 0
    assert(cCoarse:isValidAnalyticSolutionNode(State3D(98, -20, 0), false, false) == false)
    assert(coarseCalls == 1 and exactCalls == 0, 'off-field analytic node rejected in O(1) without exact checkPose')

    -- 2. Island-clipping node rejected strictly (even when corners straddle a tiny interior hole only caught by exact checkPose!)
    local tinyHolePoly = { {x=29, z=29}, {x=31, z=29}, {x=31, z=31}, {x=29, z=31} }
    local guardTiny = CpFieldBoundaryGuard(v, geom, 'strict', fieldPoly, { tinyHolePoly })
    local tinyCoarseCalls, tinyExactCalls = 0, 0
    local tinyOrigExact = guardTiny.checkPose
    guardTiny.checkPose = function(self, pose)
        tinyExactCalls = tinyExactCalls + 1
        return tinyOrigExact(self, pose)
    end
    guardTiny.checkPoseCoarse = function(self, pose)
        tinyCoarseCalls = tinyCoarseCalls + 1
        if not self:contains(pose.x, -pose.y) then return false end
        return CpRigSweep.corners(self.geometry, pose, function(cx, cy) return self:contains(cx, -cy) end)
    end
    local cTiny = PathfinderConstraints(PathfinderContext(v):offFieldPenalty(100):boundaryGuard(guardTiny):ignoreFruit(true))
    -- Place trailing toolbar center directly over the 2x2 m hole while tractor & box corners stay outside the 2x2 m hole!
    local straddlePose = State3D(39, -30, 0, 0, nil, nil, nil, 0)
    assert(guardTiny:checkPoseCoarse(straddlePose) == true, 'setup: coarse corners straddle tiny hole')
    tinyCoarseCalls, tinyExactCalls = 0, 0
    assert(cTiny:isValidAnalyticSolutionNode(straddlePose, false, false) == false,
        'exact checkPose STILL catches interior tiny island straddled by box corners!')
    assert(tinyCoarseCalls == 1 and tinyExactCalls == 1, 'two-stage coarse->exact check verified')

    -- 3. Valid interior analytic path passes both coarse pre-pass and exact checkPose
    exactCalls, coarseCalls = 0, 0
    local validPath = { State3D(25, -25, 0), State3D(27, -25, 0), State3D(29, -25, 0) }
    local pfValid = HybridAStar(v, 200, 1000, true, 5, 2500)
    pfValid.constraints = cCoarse
    assert(pfValid:isPathValid(validPath) == true, 'valid interior analytic path accepted')
    assert(coarseCalls == 3 and exactCalls == 3, 'valid path runs coarse pre-pass once + exact checkPose once per node')

    -- 4. Analytic path where node #3 clips off-field rejects during coarse pre-pass with ZERO exact checkPose calls on nodes 1-2!
    exactCalls, coarseCalls = 0, 0
    local badPath = { State3D(25, -25, 0), State3D(27, -25, 0), State3D(99, -25, 0) }
    assert(pfValid:isPathValid(badPath) == false, 'off-field analytic path rejected')
    assert(coarseCalls == 3 and exactCalls == 0, 'coarse pre-pass saved exact checkPose on nodes 1-2')

    -- 5. Quantitative 1,000-iteration HybridAStar benchmark near boundary & island:
    --    Full checkPose (baseline) vs real CpFieldBoundaryGuard:checkPoseCoarse (optimized)
    local function runBench(useCoarse)
        local g = CpFieldBoundaryGuard(v, geom, 'strict', fieldPoly, { islandPoly })
        local nExact, nCoarse = 0, 0
        local origExact = g.checkPose
        local guardArg
        if useCoarse then
            g.checkPose = function(self, pose)
                nExact = nExact + 1
                return origExact(self, pose)
            end
            local origCoarse = g.checkPoseCoarse
            assert(type(origCoarse) == 'function', 'real CpFieldBoundaryGuard:checkPoseCoarse must exist')
            g.checkPoseCoarse = function(self, pose)
                nCoarse = nCoarse + 1
                return origCoarse(self, pose)
            end
            guardArg = g
        else
            guardArg = {
                mode = g.mode,
                checkPose = function(_, pose)
                    nExact = nExact + 1
                    return origExact(g, pose)
                end,
            }
        end
        local ctx = PathfinderContext(v):offFieldPenalty(100):boundaryGuard(guardArg):ignoreFruit(true)
        local c = PathfinderConstraints(ctx)
        -- Prevent reaching goal and disable random analytic short-circuit so both run exact 1,000 search iterations
        c.isValidNode = function(_, node) return outsideWallRing(node, 10, -85) end
        local pf = HybridAStar(v, 5000, 1000, true, 10000, nil)
        pf.analyticSolverEnabled = false
        local t0 = os.clock()
        local r = pf:start(State3D(18, -82, 0), State3D(10, -85, math.pi), 10, false, c, 10.3)
        while not r.done do r = pf:resume() end
        local dtMs = (os.clock() - t0) * 1000
        return dtMs, pf.iterations, nExact, nCoarse
    end

    local baseMs, baseIters, baseExact, baseCoarse = runBench(false)
    local optMs, optIters, optExact, optCoarse = runBench(true)
    assert(baseIters == 1000 and optIters == 1000, 'both benchmarks ran exact 1,000 iterations')
    assert(baseExact > 1000 and baseCoarse == 0, 'baseline used full checkPose per expansion')
    assert(optExact <= 1 and optCoarse > 1000, string.format('optimized used checkPoseCoarse (%d calls) with <=1 exact checkPose (goal init only, got %d)!', optCoarse, optExact))
    local speedup = baseMs / math.max(0.001, optMs)
    print(string.format(
        'BENCHMARK [1,000-iter HybridAStar boundary penalty]: full checkPose = %.1f ms (%d calls) vs checkPoseCoarse = %.1f ms (%d calls, %d exact) -> %.1fx speedup',
        baseMs, baseExact, optMs, optCoarse, optExact, speedup
    ))
    assert(optMs < baseMs, 'checkPoseCoarse must be measurably faster than full checkPose')
end)

-- ============================================================================
-- TEST 5: Dynamic local budgets in planWorkStartApproach & planMakeup +
--         Shared CpRigSweep reuse in nearestEntry (20 candidates -> 1 init!) +
--         Clean timeout fallback (zero stall, progress & gaps preserved!)
-- ============================================================================
test('planWorkStartApproach & planMakeup enforce compact budgets and reuse sharedSweep', function()
    local sweepCreations = 0
    local origSweepInit = CpRigSweep.init
    local origSweepReset = CpRigSweep.reset
    local origSweepPose = CpRigSweep.currentPose
    local origSweepCheck = CpRigSweep.checkPose

    local function restoreSweep()
        CpRigSweep.init = origSweepInit
        CpRigSweep.reset = origSweepReset
        CpRigSweep.currentPose = origSweepPose
        CpRigSweep.checkPose = origSweepCheck
    end

    local ok, err = pcall(function()
        CpRigSweep.init = function(self, vehicle, stay)
            sweepCreations = sweepCreations + 1
            self.vehicle = vehicle
            self.stayOnField = stay == true
            self.available = true
            self.samples = 0
            self.geometry = {
                vehicle = vehicle, tool = nil, hitchX = 0, hitchZ = 0, axleLength = 0,
                turnRadius = vehicle.turnRadius or 10, towLength = 4, reach = 10, boxes = {},
            }
            self.boundary = stay and { mode = 'strict', isSharedBoundary = true, checkPose = yes, checkPoseCoarse = yes } or nil
        end
        CpRigSweep.reset = function(self) self.samples = 0 end
        CpRigSweep.currentPose = function(self)
            local n = self.vehicle:getAIDirectionNode()
            return { x = n.x, y = -n.z, t = CpMathUtil.angleFromGame(n.yaw), tTrailer = CpMathUtil.angleFromGame(n.yaw), d = 0 }
        end
        CpRigSweep.checkPose = yes

        local function buildStrategy(vx, vz, tx, tz, forwardOnly, isCorner)
            local v = makeMockVehicle(vx, vz, math.pi / 2, 10)
            local capturedCtx, capturedNode, capturedOffset
            local ppc = {
                setShortLookaheadDistance = noop,
                setCourse = noop,
                initialize = noop,
                getCourse = function() return nil end,
                getLastPassedWaypointIx = function() return 1 end,
                isReversing = no,
                getGoalPointPosition = function() return 0, 0, 0 end,
                getReverserNode = function() return nil end,
            }
            local targetNode = makeNode(tx, tz, math.pi / 2)
            local wp = { x = tx, z = tz, yaw = math.pi / 2, angle = 90, dx = 1, dz = 0, getPosition = function() return tx, 0, tz end }
            local s = setmetatable({
                vehicle = v,
                settings = v.settings,
                turningRadius = 10,
                workWidth = 9,
                frontMarkerDistance = -5.2,
                backMarkerDistance = -15.0,
                alignmentAttempts = 1,
                states = AIDriveStrategyFieldWorkCourse.myStates,
                state = AIDriveStrategyFieldWorkCourse.myStates.STOPPING_TO_REALIGN,
                turnNodes = { entryCheck = makeNode(0, 0, 0) },
                ppc = ppc,
                turnContext = {
                    turnStartWpIx = 252,
                    turnEndWpIx = 258,
                    turnEndWp = wp,
                    workStartNode = targetNode,
                    forwardOnlyRecovery = forwardOnly,
                },
                pathfinderController = {
                    cancel = noop,
                    registerListeners = noop,
                    findPathToNode = function(_, ctx, node, _, offset)
                        capturedCtx, capturedNode, capturedOffset = ctx, node, offset
                    end,
                    findPathToWaypoint = function(_, ctx)
                        capturedCtx = ctx
                    end,
                },
                getWorkStartApproachOffset = function() return -12 end,
                limitWorkStartApproach = function(_, _, offset, shared)
                    return offset, shared
                end,
                inspectCornerEntry = function(_, _, _, _, shared)
                    return { onLine = false, finish = 5.2, required = 8, passedShared = shared }
                end,
                resetApproachOffset = noop,
                info = noop,
                debug = noop,
                debugSparse = noop,
                setMaxSpeed = noop,
                raiseImplements = noop,
                getLoweringDurationMs = function() return 500 end,
                getImplementLowerEarly = yes,
            }, AIDriveStrategyFieldWorkCourse)
            if isCorner then
                s.fieldWorkCourse = makeCourse({ wp })
                s.recovery = CpFieldWorkRecovery(s)
                s.recovery.rejoin = { ix = 258, origin = 252, start = wp, alternatives = 0, corner = s.turnContext }
            end
            return s, function() return capturedCtx, capturedNode, capturedOffset end
        end

        -- Case A: Corner 252 local jump (10.7 m from tractor to staging pose, R = 10)
        sweepCreations = 0
        local s1, get1 = buildStrategy(0, 0, 22.7, 0, true, true)
        -- Staging offset is -12 -> staging X = 22.7 - 12 = 10.7 m from tractor (0, 0)
        s1:planWorkStartApproach()
        local ctx1 = get1()
        assert(ctx1, 'started pathfinder')
        assert(ctx1._maxIterations == 2500, 'Corner 252 compact maxIterations=2500, got ' .. tostring(ctx1._maxIterations))
        assert(ctx1._yieldMs == 5, 'yieldMs=5, got ' .. tostring(ctx1._yieldMs))
        assert(ctx1._maxTimeMs == 2500, 'maxTimeMs=2500, got ' .. tostring(ctx1._maxTimeMs))
        assert(ctx1._boundaryGuard and ctx1._boundaryGuard.isSharedBoundary, 'reused sharedSweep.boundary as guard')
        assert(sweepCreations == 1, 'planWorkStartApproach created ONE sharedSweep, got ' .. tostring(sweepCreations))

        -- Case B: 30 m local corner search -> 30 * 60 + 10 * 120 = 3000 iterations
        local s2, get2 = buildStrategy(0, 0, 42, 0, true, true)
        s2:planWorkStartApproach()
        local ctx2 = get2()
        assert(ctx2._maxIterations == 3000, '30 m local maxIterations=3000, got ' .. tostring(ctx2._maxIterations))
        assert(ctx2._yieldMs == 5 and ctx2._maxTimeMs == 2500)

        -- Case C: Long-distance non-recovery alignment (250 m >= 120 m, laterally offset) keeps legacy unlimited budget
        local s3, get3 = buildStrategy(0, 20, 262, 0, false, false)
        s3:planWorkStartApproach()
        local ctx3 = get3()
        assert(ctx3._maxIterations == HybridAStar.defaultMaxIterations, 'long-distance preserves 40,000 iters')
        assert(ctx3._yieldMs == nil and ctx3._maxTimeMs == nil, 'long-distance preserves legacy nil budget')

        -- Case D: CpFieldWorkRecovery:planMakeup sets bounded yieldMs(6), maxTimeMs(4000), distance-scaled maxIterations
        local s4, get4 = buildStrategy(0, 0, 20, 0, true, true)
        s4.demand = { reviewed = true }
        local ptsNear = {}
        for i = 1, 15 do ptsNear[i] = { x = 20 + i * 2, z = 0, yaw = math.pi / 2, angle = 90 } end
        local origForwardClear = CpHeadlandTurnCheck.forwardClear
        CpHeadlandTurnCheck.forwardClear = yes
        s4.recovery.coverage.queuedPlan = {
            workStartIx = 8, workEndIx = 12, endIx = 12,
            course = makeCourse(ptsNear), gap = {},
        }
        s4.recovery:planMakeup()
        local ctxNear = get4()
        assert(ctxNear and ctxNear._yieldMs == 6 and ctxNear._maxTimeMs == 4000)
        assert(ctxNear._maxIterations == 4000, 'near makeup min 4000 iters, got ' .. tostring(ctxNear._maxIterations))

        local ptsFar = {}
        for i = 1, 15 do ptsFar[i] = { x = 300 + i * 2, z = 0, yaw = math.pi / 2, angle = 90 } end
        s4.recovery.coverage.queuedPlan = {
            workStartIx = 8, workEndIx = 12, endIx = 12,
            course = makeCourse(ptsFar), gap = {},
        }
        s4.recovery:planMakeup()
        local ctxFar = get4()
        assert(ctxFar and ctxFar._yieldMs == 6 and ctxFar._maxTimeMs == 4000)
        assert(ctxFar._maxIterations == 15000, 'far makeup capped at 15000 iters, got ' .. tostring(ctxFar._maxIterations))
        CpHeadlandTurnCheck.forwardClear = origForwardClear
    end)
    restoreSweep()
    assert(ok, err)
end)

-- ============================================================================
-- TEST 6: Shared CpRigSweep reuse across 20 candidates in nearestEntry
-- ============================================================================
test('nearestEntry reuses ONE sharedSweep across 20 candidates (1 creation instead of 20-40)', function()
    local sweepCreations = 0
    local origSweepInit = CpRigSweep.init
    local origSweepReset = CpRigSweep.reset
    local origSweepPose = CpRigSweep.currentPose
    local origSweepCheck = CpRigSweep.checkPose
    local origInspect = CpCornerApproach.inspect

    local function restore()
        CpRigSweep.init = origSweepInit
        CpRigSweep.reset = origSweepReset
        CpRigSweep.currentPose = origSweepPose
        CpRigSweep.checkPose = origSweepCheck
        CpCornerApproach.inspect = origInspect
    end

    local ok, err = pcall(function()
        local seenInspectSweeps, seenLimitSweeps = {}, {}
        local inspectCalls, limitCalls = 0, 0

        CpRigSweep.init = function(self, vehicle, stay)
            sweepCreations = sweepCreations + 1
            self.vehicle, self.stayOnField, self.available, self.samples = vehicle, stay == true, true, 0
            self.geometry = { vehicle = vehicle, turnRadius = 10, boxes = {} }
        end
        CpRigSweep.reset = function(self) self.samples = 0 end
        CpRigSweep.currentPose = function() return { x = 0, y = 0, t = 0, tTrailer = 0, d = 0 } end
        CpRigSweep.checkPose = yes

        -- Simulate post-merge CpCornerApproach.inspect & limitWorkStartApproach honoring sharedSweep
        CpCornerApproach.inspect = function(s, node, ix, course, sharedSweep)
            inspectCalls = inspectCalls + 1
            local sw = sharedSweep or CpRigSweep(s.vehicle, s:isTurnOnFieldActive())
            seenInspectSweeps[sw] = (seenInspectSweeps[sw] or 0) + 1
            return { onLine = false, finish = 5.2, required = 8, sweep = sw }
        end

        local v = makeMockVehicle(0, 0, math.pi / 2, 10)
        local wps = {}
        -- 30 waypoints spaced 1.5 m apart -> 20+ eligible candidates inside radius (36 m)
        for i = 1, 30 do
            wps[i] = {
                x = (i - 1) * 1.5, z = 0, yaw = math.pi / 2, angle = 90, dx = 1, dz = 0,
                getPosition = function(self) return self.x, 0, self.z end,
            }
        end
        local mainCourse = makeCourse(wps)
        local s = setmetatable({
            vehicle = v,
            settings = v.settings,
            fieldWorkCourse = mainCourse,
            turningRadius = 10,
            workWidth = 9,
            frontMarkerDistance = -5.2,
            backMarkerDistance = -15.0,
            turnNodes = { entryCheck = makeNode(0, 0, 0) },
            resetApproachOffset = noop,
            getWorkStartApproachOffset = function() return -12 end,
            limitWorkStartApproach = function(self, node, offset, sharedSweep)
                limitCalls = limitCalls + 1
                local sw = sharedSweep or CpRigSweep(self.vehicle, self:isTurnOnFieldActive())
                seenLimitSweeps[sw] = (seenLimitSweeps[sw] or 0) + 1
                return offset
            end,
            debugSparse = function(_, _, msg) error(msg) end,
        }, AIDriveStrategyFieldWorkCourse)
        local r = CpFieldWorkRecovery(s)
        local rejoin = {
            ix = 1, origin = 1, start = wps[1], alternatives = 0,
            corner = { turnEndWpIx = 1, backMarkerDistance = -15.0 },
        }

        sweepCreations = 0
        local bestIx, bestDist = r:nearestEntry(rejoin)
        assert(bestIx ~= nil and bestDist > 0, 'found best candidate')
        assert(inspectCalls >= 20, 'evaluated >= 20 candidates in inspectCornerEntry: ' .. tostring(inspectCalls))
        assert(limitCalls >= 20, 'evaluated >= 20 candidates in limitWorkStartApproach: ' .. tostring(limitCalls))
        assert(sweepCreations == 1, 'CpRigSweep invoked ONCE for all 20+ candidates (40+ calls), got ' .. tostring(sweepCreations))

        local distinctInspect, distinctLimit = 0, 0
        for _ in pairs(seenInspectSweeps) do distinctInspect = distinctInspect + 1 end
        for _ in pairs(seenLimitSweeps) do distinctLimit = distinctLimit + 1 end
        assert(distinctInspect == 1 and distinctLimit == 1, 'exact same sharedSweep instance reused across all candidates')
        local cornerInspectCalls, cornerLimitCalls = inspectCalls, limitCalls

        -- Also verify non-corner nearestEntry path (direct limitWorkStartApproach) reuses 1 sharedSweep
        sweepCreations = 0
        limitCalls = 0
        local plainRejoin = { ix = 1, origin = 1, start = wps[1], alternatives = 0 }
        local plainIx = r:nearestEntry(plainRejoin)
        assert(plainIx == 2 and limitCalls == 1 and sweepCreations == 1, 'non-corner path also reuses sharedSweep')
        print(string.format(
            'BENCHMARK [nearestEntry 24 candidates]: %d inspect + %d limit calls -> %d CpRigSweep creation (vs %d without reuse)',
            cornerInspectCalls, cornerLimitCalls, 1, cornerInspectCalls + cornerLimitCalls
        ))
    end)
    restore()
    assert(ok, err)
end)

-- ============================================================================
-- TEST 7: End-to-end bounded timeout -> immediate fallback to next straight
--         candidate OR clean stop with progress & gaps preserved (zero stall!)
-- ============================================================================
test('Bounded local search timeout falls back cleanly to next straight pull or stops cleanly with gaps preserved', function()
    local origStartPF = PathfinderUtil.startPathfindingFromVehicleToNode
    local origSweepInit = CpRigSweep.init
    local origSweepReset = CpRigSweep.reset
    local origSweepPose = CpRigSweep.currentPose
    local origSweepCheck = CpRigSweep.checkPose
    local origInspect = CpCornerApproach.inspect

    local function restore()
        PathfinderUtil.startPathfindingFromVehicleToNode = origStartPF
        CpRigSweep.init = origSweepInit
        CpRigSweep.reset = origSweepReset
        CpRigSweep.currentPose = origSweepPose
        CpRigSweep.checkPose = origSweepCheck
        CpCornerApproach.inspect = origInspect
    end

    local ok, err = pcall(function()
        CpRigSweep.init = function(self, vehicle, stay)
            self.vehicle, self.stayOnField, self.available, self.samples = vehicle, stay == true, true, 0
            self.geometry = { vehicle = vehicle, tool = nil, hitchX = 0, hitchZ = 0, axleLength = 0, turnRadius = 10, reach = 12, boxes = {} }
            self.boundary = stay and { mode = 'strict', checkPose = yes, checkPoseCoarse = yes } or nil
        end
        CpRigSweep.reset = function(self) self.samples = 0 end
        CpRigSweep.currentPose = function() return { x = 0, y = 0, t = 0, tTrailer = 0, d = 0 } end
        CpRigSweep.checkPose = yes

        -- Wire REAL HybridAStarWithAStarInTheMiddle with slow blocked constraints so it hits maxTimeMs=2500!
        local searchesRun = 0
        local maxSearchElapsedMs = 0
        PathfinderUtil.startPathfindingFromVehicleToNode = function(goalNode, xOff, zOff, ctx)
            searchesRun = searchesRun + 1
            assert(ctx._maxTimeMs == 2500 and ctx._yieldMs == 5 and ctx._maxIterations <= 8000,
                'local search received bounded context')
            local constraints = CpObject(PathfinderConstraintInterface)()
            constraints.turnRadius = 10
            constraints.trailerHitchLength = 0
            function constraints:isValidAnalyticSolutionNode() return false end
            function constraints:isValidNode(n)
                local gx, _, gz = localToWorld(goalNode, xOff or 0, 0, zOff or 0)
                return outsideWallRing(n, gx, -gz)
            end
            function constraints:getHeadingNodePenalty()
                virtualNowMs = virtualNowMs + 50
                return 0
            end
            local pf = HybridAStarWithAStarInTheMiddle(ctx._vehicle, 100, ctx._maxIterations, true, nil, ctx._yieldMs, ctx._maxTimeMs)
            local start = State3D(0, 0, 0)
            local gx, _, gz = localToWorld(goalNode, xOff or 0, 0, zOff or 0)
            local goal = State3D(gx, -gz, 0)
            local res = pf:start(start, goal, 10, false, constraints, 0)
            return pf, res
        end

        local function makeEndToEnd(allowStraightFallback)
            resetTimer(0)
            g_time = 0
            searchesRun = 0
            maxSearchElapsedMs = 0
            local v = makeMockVehicle(0, 0, math.pi / 2, 10)
            local wps = {}
            for i = 1, 8 do
                wps[i] = {
                    x = (i - 1) * 5 + 22, z = 0, yaw = math.pi / 2, angle = 90, dx = 1, dz = 0,
                    getPosition = function(self) return self.x, 0, self.z end,
                }
            end
            local mainCourse = makeCourse(wps)
            -- Candidate 1 requires search (blocked), candidate >= 3 is a clean straight pull when enabled
            CpCornerApproach.inspect = function(_, _, ix)
                if allowStraightFallback and ix >= 3 then
                    return { pull = true, aligned = true, distance = 12, finish = 5.2, dz = -10, run = 15.2, toolX = 0, yaw = 0 }
                end
                if not allowStraightFallback and ix > 1 then
                    return { onLine = false, reason = 'blocked' }
                end
                return { onLine = false, finish = 5.2, required = 8 }
            end
            local ppc = {
                setShortLookaheadDistance = noop,
                getCourse = function() return mainCourse end,
                getLastPassedWaypointIx = function() return 1 end,
                isReversing = no,
                getGoalPointPosition = function() return 0, 0, 0 end,
                getReverserNode = function() return nil end,
            }
            local s = setmetatable({
                vehicle = v,
                settings = v.settings,
                fieldWorkCourse = mainCourse,
                course = mainCourse,
                turningRadius = 10,
                workWidth = 9,
                frontMarkerDistance = -5.2,
                backMarkerDistance = -15.0,
                alignmentAttempts = 1,
                alignmentReadyAt = 0,
                states = AIDriveStrategyFieldWorkCourse.myStates,
                state = AIDriveStrategyFieldWorkCourse.myStates.STOPPING_TO_REALIGN,
                turnNodes = { entryCheck = makeNode(0, 0, 0) },
                ppc = ppc,
                proximityController = setmetatable({}, ProximityController),
                pathfinderController = PathfinderController(v, 10),
                turnContext = RowStartOrFinishContext(v, mainCourse, 1, 1, {}, 9, -5.2, -15.0),
                getWorkStartApproachOffset = function() return -12 end,
                limitWorkStartApproach = function(_, _, offset) return offset end,
                startCourseToWorkStart = function(self, c)
                    self.acceptedApproach = c
                    self.state = self.states.DRIVING_TO_WORK_START_WAYPOINT
                end,
                startCourse = function(self, c) self.course = c end,
                resetApproachOffset = noop,
                info = noop,
                debug = noop,
                debugSparse = noop,
                setMaxSpeed = function(self, sp) self.lastSpeed = sp end,
                raiseImplements = function(self) self.raised = true end,
                getLoweringDurationMs = function() return 500 end,
                getImplementLowerEarly = yes,
            }, AIDriveStrategyFieldWorkCourse)
            s.turnContext.forwardOnlyRecovery = true
            s.recovery = CpFieldWorkRecovery(s)
            s.recovery.rejoin = { ix = 1, origin = 1, start = wps[1], alternatives = 0, corner = s.turnContext }
            return s, v
        end

        -- Scenario A: Attempt 1 & 2 time out at 2500 ms -> immediately shifts to straight pull candidate!
        local sA, vA = makeEndToEnd(true)
        local ticks = 0
        while not sA.acceptedApproach and not vA.stoppedMessage and ticks < 500 do
            ticks = ticks + 1
            if sA.state == sA.states.STOPPING_TO_REALIGN then
                g_time = sA.alignmentReadyAt
                sA:planWorkStartApproach()
            elseif sA.state == sA.states.WAITING_FOR_PATHFINDER then
                local pf = sA.pathfinderController.pathfinder
                local t0 = virtualNowMs
                sA.pathfinderController:update(16)
                if pf and pf.budget and pf.budget.elapsedMs > maxSearchElapsedMs then
                    maxSearchElapsedMs = pf.budget.elapsedMs
                end
                g_time = g_time + 16
            else
                break
            end
        end
        assert(searchesRun == 2, 'ran 2 bounded attempts before shifting, got ' .. tostring(searchesRun))
        assert(maxSearchElapsedMs >= 2500 and maxSearchElapsedMs < 2700, 'each search terminated cleanly at ~2500 ms: ' .. tostring(maxSearchElapsedMs))
        assert(sA.acceptedApproach ~= nil, 'immediately fell back to straight pull on downstream candidate!')
        assert(sA.recovery.rejoin.ix >= 3 and sA.recovery.rejoin.origin == 1 and sA.recovery.rejoin.pending == true,
            'shifted to safe straight candidate while preserving unconfirmed origin=1 for coverage gap accounting')
        assert(not vA.stoppedMessage, 'did not prematurely stop when safe straight pull existed')

        -- Scenario B: No downstream candidates -> clean stop with progress/pending gaps preserved!
        local sB, vB = makeEndToEnd(false)
        -- Record an earlier pending gap to verify progress & gaps are preserved on stop
        sB.recovery.coverage:interrupt(1, 1, nil, { x = 10, z = 0 })
        ticks = 0
        while not vB.stoppedMessage and ticks < 500 do
            ticks = ticks + 1
            if sB.state == sB.states.STOPPING_TO_REALIGN then
                g_time = sB.alignmentReadyAt
                sB:planWorkStartApproach()
            elseif sB.state == sB.states.WAITING_FOR_PATHFINDER then
                sB.pathfinderController:update(16)
                g_time = g_time + 16
            else
                break
            end
        end
        assert(searchesRun == 2, 'bounded to 2 attempts before clean stop, got ' .. tostring(searchesRun))
        assert(vB.stoppedMessage == 'work_incomplete', 'cleanly stopped reporting incomplete gaps: ' .. tostring(vB.stoppedMessage))
        assert(sB.raised == true and sB.lastSpeed == 0, 'implements raised and speed zeroed')
        assert(sB.recovery.coverage:pendingCount() == 1, 'pending work gaps preserved intact')
    end)
    restore()
    assert(ok, err)
end)

print(string.format('Fieldwork pathfinder budget & benchmark suite: %d tests passed', passed))
