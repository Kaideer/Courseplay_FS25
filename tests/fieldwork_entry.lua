-- Lua 5.1, run from the repository root. The outgoing tangent is the
-- positive X axis. Its origin is the true lower node, 5.3 m behind the
-- corner. Keep the production hitch integration, boundary/crop checks,
-- stop selector, waypoint generation and deferred gap registration.
local function yes() return true end
local function no() return false end
local function noop() end
local function node(x) return {x=x,z=0,yaw=math.pi/2} end
local function near(a,b) return math.abs(a-b)<1e-5 end
dofile('scripts/CpObject.lua')
CpDebug,CpUtil={}, {debugVehicle=noop,createNode=function() return node(0) end}
CpVehicleSettings={isSmartLower=yes}
CpMathUtil={angleFromGame=function(a) return a-math.pi/2 end,isSameDirection=yes}
MathUtil={getPointPointDistance=function(x,z,a,b) return math.sqrt((x-a)^2+(z-b)^2) end}
AIUtil={canBackAtHeadland=yes,isStopped=yes}
AIDriveStrategyCourse={}
CourseGenerator={Headland={boundaryIdPrefix='F'}}
PathfinderUtil={getNodePositionAndDirection=function(n,_,d) return n.x+d,n.z,n.yaw end}
function getWorldTranslation(n) return n.x,0,n.z end
function worldToLocal(n,x,_,z) return n.z-z,0,x-n.x end
Course=function(_,points) return {points=points} end
g_time,g_updateLoopIndex=1,1
g_currentMission={terrainRootNode=1,terrainSize=2048,accessHandler={canFarmAccessOtherId=yes}}
g_farmlandManager={getFarmlandIdAtWorldPosition=function() return 1 end,getFarmlandOwner=function() return 1 end}
CpFieldUtil={getFieldIdAtWorldPosition=function() return 41 end}
function getTerrainHeightAtWorldPos() return 0 end
function getTerrainNormalAtWorldPos() return 0,1,0 end
local cropEdge,growth
local hazardEdge = -1e9
function raycastClosest(x,y,z,a,b,c,d,fn,owner)
    owner.surface = x < hazardEdge and 'water' or 'ground'
end
CollisionFlag={TERRAIN=1,WATER=2,ROAD=4}
FruitType={UNKNOWN=0,GRASS=1,MEADOW=2}
g_fruitTypeManager={getFruitTypeByIndex=function() return {cutStates={[4]=true}} end}
FSDensityMapUtil={getFieldDataAtWorldPosition=function(x) return x>=0 end,
    getFruitTypeIndexAtWorldPos=function(x) if x<cropEdge then return 7,growth end return 0,0 end}
dofile('scripts/courseGenerator/CpDemandPlanner.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/util/CpFieldBoundaryGuard.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
dofile('scripts/ai/turns/TurnManeuver.lua')
dofile('scripts/ai/turns/HeadlandTurnCheck.lua')
dofile('scripts/ai/turns/AITurn.lua')
dofile('scripts/ai/strategies/CpFieldWorkRecovery.lua')

local function fixture(edge,maximum)
    cropEdge,growth,hazardEdge=edge,2,edge
    CpFieldBoundaryGuard.clearCaches()
    local vehicle={getActiveFarm=function() return 1 end,getAIDirectionNode=function() return node(32) end}
    local tc={turnEndWpIx=21,frontMarkerDistance=-5.2,backMarkerDistance=-18.4,workStartNode=node(0),
            cpCornerPlan={shortening=8.5},isLeftTurn=yes}
    local attributes={isIslandBypass=no,isIslandHeadland=no,getHeadlandPassNumber=function() return 1 end,
            getRowNumber=noop}
    local p={getBoundaryId=function() return 'F' end,attributes=attributes,dToNext=5.1,
            isOnConnectingPath=no,isHeadlandTransition=no,isRowEnd=no,isRowStart=no}
    local main={cpFieldGenerated=true,getOffset=function() return 0 end,getName=function() return '' end,
            wasEditedByCourseEditor=no,getNumberOfWaypoints=function() return 32 end,
            getWaypoint=function() return p end,shouldUsePathfinderToNextWaypoint=no,
            isHeadlandTurnAtIx=function(_,i) return i==21 end,isTurnStartAtIx=no,
            getDistanceBetweenWaypoints=function() return 5.1 end,
            setNodeToWaypoint=function(_,n,i) assert(i==22) n.x=10.4 end}
    local coverage={getWorkingProfile=function() return -7.5,-14.1 end,
            getSafeStartShortening=function(_,n,w,limit) return math.min(maximum,limit) end,
            interrupt=function(self,last,first,_,from) self.last,self.first,self.from=last,first,from.x end}
    local s={vehicle=vehicle,fieldWorkCourse=main,turnContext=tc,turnNodes={},fieldArcs={},
            workWidth=9,turningRadius=10,info=noop,proximityController={},raiseControllerEvent=noop,
            resumeFieldworkAfterTurn=function(self,ix) self.resumed=ix end,
            demand={audit={},reader={kind='plow'},passed=function(self,ix) self.last=ix end}}
    local recovery=setmetatable({main=main,s=s,coverage=coverage,guard={}},CpFieldWorkRecovery)
    s.recovery=recovery
    local geometry={tool=true,hitchX=0,hitchZ=-2.6,axleLength=7.7,turnRadius=10,reach=18.4,margin=0,
            boxes={{part='tractor',front=4,back=-4,left=2,right=-2},
                   {part='tool',front=0,back=-15.8,left=4.5,right=-4.5,trailer=true}}}
    local field={{x=0,z=-50},{x=150,z=-50},{x=150,z=50},{x=0,z=50}}
    local guard=CpFieldBoundaryGuard(vehicle,geometry,'smart',field,{})
    local check=setmetatable({geometry=geometry,available=true,vehicle=vehicle,samples=0,
            boundary=guard,pullPose={x=32,y=0,t=0,tTrailer=0}},CpHeadlandTurnCheck)
    function check:checkPose(pose,reserve)
        if self.hit and self.hit(pose) then return false,{kind=self.hitKind or 'stationary',part='tool'} end
        if not reserve then return self.boundary:checkPose(pose) end
        return true
    end
    local turn=setmetatable({vehicle=vehicle,driveStrategy=s,turnContext=tc,guardedHeadland=true,workWidth=9,
            fieldWorkCourse=main,steeringLength=10.3,lowerImplementNode=tc.workStartNode,cornerCheck=check,
            workStartHandler={xOffset=0,requireAlignment=true,isAligned=yes,allLowered=yes,nObjectsToLower=1},
            ppc={isReversing=yes},settings={loopTurnsOnHeadland={getValue=no}},releaseTurnListeners=noop,debug=noop},CourseTurn)
    s.aiTurn=turn
    turn:prepareSmartEntry()
    check.legs={entry=tc.smartEntry,pullAhead=node(32),lastForward=1,reverseOffset=18.4}
    turn.entryManeuver=setmetatable({vehicle=vehicle,vehicleDirectionNode=node(32),dzMax=-math.huge,
            tractorLegs=check.legs,waypoints={node(32)}},HeadlandCornerTurnManeuver)
    return turn,check,tc,s
end

-- A live allowance can support this shortened entry; the much larger
-- cached estimate in cpCornerPlan is never used as authority.
local t,c,tc,s=fixture(-12,2.5)
assert(c:selectEntry(c.pullPose) and t:applyEntrySelection(false))
local expectedShortening = 1.2 + (CpSmartTurnEntry.swayYaw and 4.5 * math.sin(CpSmartTurnEntry.swayYaw) or 0) + CpSmartTurnEntry.brakeMargin
assert(tc.smartEntry.shortening > expectedShortening - 0.02 and tc.smartEntry.shortening < expectedShortening + 0.03)
assert(not tc.smartEntry.targetIx and not s.recovery.rejoin)
t:changeDirectionWhenAligned() -- cannot skip the verified pull

-- A genuine live terrain/water hazard blocks the original stop. A straight extension
-- cannot cure this obstruction. The next point is reachable on its own.
t,c,tc,s=fixture(-6,1.5)
assert(not c:selectEntry(c.pullPose))
local hit=c.lastEntryHit
assert(hit.kind=='boundary' and hit.part=='tool' and hit.reason=='water')
assert(hit.x<hazardEdge and hit.field==41)
assert(tc.smartEntry.required>7.7 and tc.smartEntry.maximum==1.5)
assert(t:tryAlternateExit(hit) and t:applyEntrySelection(false))
assert(tc.turnEndWpIx==21 and tc.smartEntry.targetIx==22 and t:getLowerImplementNode().x==10.4)
assert(near(tc.smartEntry.full.x,15.6) and near(c.legs.finish.x,15.6))
assert(tc.smartEntry.shortening==0 and not s.recovery.rejoin)
assert(not t:tryAlternateExit(hit),'cannot keep shifting')
t:resumeFieldworkAfterTurn(21)
assert(s.resumed==22 and s.pendingWorkEntry.ix==22 and s.pendingWorkEntry.context==nil)
assert(s.recovery.rejoin.pending and not s.demand.last and not s.recovery.coverage.last)
s.recovery:commitEntry(22)
assert(s.demand.last==22 and s.recovery.coverage.first==21 and s.recovery.coverage.from==0)

-- No shifting into a connector, excluded island, new bend, another task
-- scope or a different operation. No entry without current measurements.
for _,restrict in ipairs({
        function(t,c,tc,s) s.fieldWorkCourse.shouldUsePathfinderToNextWaypoint=yes end,
        function(t,c,tc,s) s.fieldWorkCourse:getWaypoint().attributes.isIslandBypass=yes end,
        function(t,c,tc,s) s.fieldWorkCourse.isTurnStartAtIx=yes end,
        function(t,c,tc,s) s.fieldWorkCourse.cpDemandScope=true end,
        function(t,c,tc,s) s.demand.reader.kind='sow' end,
        function(t,c,tc,s) s.recovery.coverage.getWorkingProfile=noop end,
        function(t,c,tc,s) s.fieldWorkCourse.setNodeToWaypoint=function(_,n) n.x=10 n.z=1 end end,
        function(t,c,tc,s) s.recovery.guard.movingUntil=2000 end,
        function(t,c,tc,s) tc.arcReference={} end
}) do
    t,c,tc,s=fixture(-6,1.5)
    assert(not c:selectEntry(c.pullPose))
    restrict(t,c,tc,s)
    assert(not t:tryAlternateExit(c.lastEntryHit))
    assert(not s.recovery.rejoin and not tc.smartEntry.targetIx)
end

-- A gap beyond even the new start and a moving obstacle remain vetoes.
t,c,tc,s=fixture(-0.1,0)
assert(not c:selectEntry(c.pullPose) and not t:tryAlternateExit(c.lastEntryHit))
t,c,tc,s=fixture(-6,1.5)
c.hit,c.hitKind=function(p) return p.x<22 end,'moving'
assert(not c:selectEntry(c.pullPose) and not t:tryAlternateExit(c.lastEntryHit))

-- A skew trailer can need more pull. The real hinge integrator pulls an
-- angled tool straight. Reject any prefix or brake reserve hitting a pole.
t,c,tc,s=fixture(-25,0)
c.pullPose.tTrailer=math.rad(3)
c.hit=function(p) return p.x>35.5 end
assert(not c:extendExit(tc.smartEntry,3.4))
c.hit=function(p) return p.x>20 and p.y< -0.4 end
assert(not c:selectEntry(c.pullPose))
assert(t:tryAlternateExit(c.lastEntryHit))
assert(tc.smartEntry.extension and not tc.smartEntry.targetIx and tc.approachBudget.extension==1)
local extended = 32+tc.smartEntry.extension
assert(t:applyEntrySelection(false))
assert(near(c.legs.pullAhead.x,extended) and near(t.turnCourse.points[c.legs.lastForward].x,extended))
local n=c.legs.lastForward
t.entryManeuver:setEntryShortening(0)
assert(n==c.legs.lastForward and near(c.legs.pullAhead.x,extended))
assert(not s.recovery:reserveApproach('extension',6))

-- The switch check must use the real stopped tractor, not the prediction.
t,c,tc,s=fixture(-6,1.5)
assert(not c:selectEntry(c.pullPose))
c.currentPose=function() return {x=32,y=0,t=0,tTrailer=0} end
local contact=c.lastEntryHit
c.hit=function(p) return p.x<28 end
assert(not t:tryAlternateExit(contact,true))
c.hit=nil
assert(t:tryAlternateExit(contact,true) and tc.smartEntry.targetIx==22)
assert(not tc.approachBudget,'stationary switch cannot spend another extension')

-- Flat crop-covered ground without water/terrain hazards passes in smart mode
-- for raised turning implements (borrow neighbouring land).
t,c,tc,s=fixture(-6,0)
hazardEdge = -1e9
CpFieldBoundaryGuard.clearCaches()
assert(c:selectEntry(c.pullPose) and tc.smartEntry.selected==0)

-- Stopped smart-entry lowering settle hysteresis & hard-safety regression suite.
-- Load real WorkStartHandler with 2D FS25 frame transforms (+Z local = forward, +X local = left).
AIDriveStrategyVineFieldWorkCourse = {}
VehicleStateChange = {AI_START_LINE = 1}
Logger = setmetatable({level = {debug = 1}}, {
    __call = function() return {debug = noop, debugSparse = noop} end
})
WorkWidthUtil = {getAIMarkers = function(o) return o.left, o.right, o.back end}
CpUtil.getName = function(o) return o.name or 'tool' end
function localToLocal(a, b, ox, oy, oz)
    ox, oz = ox or 0, oz or 0
    local ay = a.yaw or math.pi/2
    local wx = a.x + ox * math.cos(ay) + oz * math.sin(ay)
    local wz = a.z - ox * math.sin(ay) + oz * math.cos(ay)
    local by = b.yaw or math.pi/2
    local dx, dz = wx - b.x, wz - b.z
    return dx * math.cos(by) - dz * math.sin(by), 0, dx * math.sin(by) + dz * math.cos(by)
end
function localDirectionToLocal(a, b)
    local d = (a.yaw or math.pi/2) - (b.yaw or math.pi/2)
    return math.sin(d), 0, math.cos(d)
end
dofile('scripts/ai/turns/WorkStartHandler.lua')

local function makeLoweringFixture(opts)
    opts = opts or {}
    g_time = 1000
    cropEdge, growth, hazardEdge = -50, 2, -50
    CpFieldBoundaryGuard.clearCaches()
    local logs = {}
    local reversing = true
    local allowance = opts.maximum or 0.805
    local lowered = false
    local canContinue = false
    local tractorNode = {x = 5.2 + (opts.initialX or 0.492), z = -(opts.tractorDx or 0.160),
        yaw = math.pi/2 + math.rad(opts.tractorYawDeg or -0.91)}
    local toolRoot = {x = tractorNode.x - 9.0, z = -(opts.toolX or 0.192),
        yaw = math.pi/2 + math.rad(opts.toolYawDeg or 0.44)}
    local tool = {
        name = 'HeavyRipper',
        rootNode = toolRoot,
        spec_aiImplement = {needsLowering = true},
        spec_workArea = {workAreas = {{index = 1}}},
        getIsLowered = function() return lowered end,
        aiImplementStartLine = function(self) self.loweredCalls = (self.loweredCalls or 0) + 1 end,
    }
    local function syncToolMarkers()
        local mx, mz, cy = tractorNode.x - 5.2, toolRoot.z, toolRoot.yaw
        -- Front markers centred at (mx, mz) with 9 m working width, rotated by tool yaw.
        tool.left = {x = mx + 4.5 * math.cos(cy), z = mz - 4.5 * math.sin(cy), yaw = cy}
        tool.right = {x = mx - 4.5 * math.cos(cy), z = mz + 4.5 * math.sin(cy), yaw = cy}
        tool.back = {x = mx - 13.2 * math.sin(cy), z = mz - 13.2 * math.cos(cy), yaw = cy}
    end
    syncToolMarkers()

    local vehicle = {
        lastSpeedReal = 0.000003, -- ~0.01 km/h
        getActiveFarm = function() return 1 end,
        getAIDirectionNode = function() return tractorNode end,
        getChildVehicles = function(self) return {self, tool} end,
        getCpSettings = function(self) return self.settings end,
        raiseStateChange = noop,
        settings = {
            loopTurnsOnHeadland = {getValue = no},
            turnSpeed = {getValue = function() return 8 end},
        },
    }
    AIUtil.isStopped = function(v) return math.abs(v.lastSpeedReal or 0) < 0.0001 end

    local workStart = {x = 0, z = 0, yaw = math.pi/2, getPosition = function(self) return self.x, 0, self.z end}
    local tc = {
        turnEndWpIx = 21,
        frontMarkerDistance = -5.2,
        backMarkerDistance = -18.4,
        workStartNode = workStart,
        turnEndWpNode = {node = workStart},
        turnEndWp = workStart,
        isLeftTurn = yes,
        isDirectionCloseToEndDirection = yes,
        shouldPlowBeOnTheLeft = no,
    }
    local coverage = {
        getSafeStartShortening = function() return allowance end,
    }
    local guard = {}
    local proximity = {}
    local s = {
        vehicle = vehicle,
        fieldWorkCourse = {},
        turnContext = tc,
        workWidth = 9,
        turningRadius = 10,
        info = noop,
        debug = noop,
        is_a = no,
        isBeingHeld = no,
        setMaxSpeed = noop,
        proximityController = proximity,
        raiseControllerEvent = noop,
        getImplementLowerEarly = yes,
        getLoweringDurationMs = function() return 1800 end,
        getCanContinueWork = function() return canContinue end,
        resumeFieldworkAfterTurn = function(self, ix) self.resumed = ix end,
        requestWorkStartRealignment = function(self, _, ix) self.realignIx = ix end,
    }
    s.recovery = {coverage = coverage, guard = guard, rememberReentry = noop}

    local geometry = {tool = true, hitchX = 0, hitchZ = -2.6, axleLength = 7.7, turnRadius = 10, reach = 18.4, margin = 0,
        boxes = {{part = 'tractor', front = 4, back = -4, left = 2, right = -2},
                 {part = 'tool', front = 0, back = -15.8, left = 4.5, right = -4.5, trailer = true}}}
    local field = {{x = -30, z = -50}, {x = 150, z = -50}, {x = 150, z = 50}, {x = -30, z = 50}}
    local boundary = CpFieldBoundaryGuard(vehicle, geometry, 'smart', field, {})
    local check = setmetatable({
        geometry = geometry, available = true, vehicle = vehicle, samples = 0, boundary = boundary,
    }, CpHeadlandTurnCheck)
    function check:refreshSweep() self.refreshed = (self.refreshed or 0) + 1 end
    function check:currentPose()
        return {x = tractorNode.x, y = -tractorNode.z,
            t = CpMathUtil.angleFromGame(tractorNode.yaw),
            tTrailer = CpMathUtil.angleFromGame(toolRoot.yaw)}
    end
    function check:checkPose(pose, reserve)
        self.checked = (self.checked or 0) + 1
        if self.hit and self.hit(pose) then
            return false, {kind = self.hitKind or 'stationary', reason = self.hitReason or 'obstacle', part = 'tool'}
        end
        if not reserve then return self.boundary:checkPose(pose) end
        return true
    end

    local ppc = {isReversing = function() return reversing end}
    local turn = setmetatable({
        vehicle = vehicle, driveStrategy = s, turnContext = tc, guardedHeadland = true, workWidth = 9,
        fieldWorkCourse = s.fieldWorkCourse, lowerImplementNode = workStart, cornerCheck = check,
        ppc = ppc, settings = vehicle.settings, releaseTurnListeners = noop,
        states = {ENDING_TURN = {name = 'ENDING_TURN'}},
        name = 'CourseTurn',
        debug = function(self, fmt, ...)
            logs[#logs + 1] = string.format(fmt, ...)
        end,
    }, CourseTurn)
    turn.state = turn.states.ENDING_TURN
    turn.workStartHandler = WorkStartHandler(vehicle, s, tc)
    turn:prepareSmartEntry()
    check.legs = {entry = tc.smartEntry, lastForward = 1}

    local env = {
        turn = turn, check = check, tc = tc, s = s, vehicle = vehicle, tool = tool,
        tractorNode = tractorNode, toolRoot = toolRoot, guard = guard, proximity = proximity,
        logs = logs,
        setAllowance = function(v) allowance = v end,
        setReversing = function(v) reversing = v end,
        setLowered = function(v) lowered = v; canContinue = v end,
        setPose = function(xFromFull, tractorDx, tractorYawDeg, toolX, toolYawDeg)
            if xFromFull ~= nil then tractorNode.x = 5.2 + xFromFull end
            if tractorDx ~= nil then tractorNode.z = -tractorDx end
            if tractorYawDeg ~= nil then tractorNode.yaw = math.pi/2 + math.rad(tractorYawDeg) end
            if toolX ~= nil then toolRoot.z = -toolX end
            if toolYawDeg ~= nil then toolRoot.yaw = math.pi/2 + math.rad(toolYawDeg) end
            toolRoot.x = tractorNode.x - 9.0
            syncToolMarkers()
        end,
        hasLog = function(pattern)
            for _, line in ipairs(logs) do
                if line:find(pattern, 1, true) then return true end
            end
            return false
        end,
    }
    return env
end

-- Helper: run strict approval + 150 ms standstill hold so lowering is committed.
local function approveAndStartLowering(opts)
    local env = makeLoweringFixture(opts)
    assert(env.turn:acceptStoppedEntry(), 'initial strict stop should be approved')
    assert(env.tc.smartEntry.stopped == true)
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    assert(env.turn.workStartHandler.reverseLoweredAt == nil, 'must hold 150 ms before lowering')
    g_time = g_time + 160
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    assert(env.turn.workStartHandler.reverseLoweredAt == g_time, 'should begin lowering after 150 ms standstill')
    assert(env.tool.loweredCalls == 1)
    return env
end

-- 1. Strict pre-lower approval MUST still reject >0.20 m lateral, >3.0 deg yaw, motion, or excess shortening.
for _, bad in ipairs({
    {name = 'toolX 0.21 m', opts = {toolX = 0.21}},
    {name = 'tractorDx 0.21 m', opts = {tractorDx = 0.21}},
    {name = 'toolYaw 3.2 deg', opts = {toolYawDeg = 3.2}},
    {name = 'tractorYaw 3.2 deg', opts = {tractorYawDeg = 3.2}},
    {name = 'over allowance', opts = {initialX = 0.82, maximum = 0.805}},
}) do
    local env = makeLoweringFixture(bad.opts)
    assert(not env.turn:acceptStoppedEntry(), 'strict approval must reject ' .. bad.name)
    assert(not env.tc.smartEntry.stopped)
end
do
    local env = makeLoweringFixture()
    env.vehicle.lastSpeedReal = 0.00012 -- 0.43 km/h > 0.36 km/h
    assert(not env.turn:acceptStoppedEntry(), 'strict approval must reject rolling vehicle')
end

-- 2. Approved lowering survives realistic hydraulic-drop settle:
--    toolX 0.192 -> 0.25 m, toolYaw 3.8 deg, transient 0.50 km/h chassis rock (<400 ms),
--    mid-lower entryAllowance() drop + fold animation, then completes handoff cleanly with settled=true.
do
    local sigValue, sigReady, foldMode = 'rig:ready', true, 'open'
    CpActiveWorkAreas = {
        signature = function(_, ignoreFold)
            if not ignoreFold and foldMode ~= 'open' then return sigValue .. ':' .. foldMode, sigReady end
            return sigValue, sigReady
        end,
        foldState = function() return foldMode end,
    }
    local env = approveAndStartLowering()
    -- Heavy implement impacts ground at +350 ms: lateral settles 0.192->0.25 m, yaw bounces to 3.8 deg,
    -- chassis rocks at 0.504 km/h (0.00014 m/ms), fold animation transitions, entryAllowance drops to 0.
    g_time = g_time + 350
    env.setPose(0.492 + 0.05, 0.18, -1.2, 0.25, 3.8)
    env.vehicle.lastSpeedReal = 0.00014
    foldMode = 'folding'
    env.setAllowance(0)
    assert(env.turn:endTurn(16) == false and not env.turn.replanning, 'lowering must survive settle + rock + allowance dip')
    -- Rock continues for 280 ms total (<= 400 ms grace); readyAfterReverse must still wait for standstill.
    g_time = g_time + 280
    env.setLowered(true)
    assert(not env.turn.workStartHandler:readyAfterReverse(), 'readyAfterReverse must wait for true standstill and duration')
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    assert(not env.s.resumed, 'must not resume fieldwork while still rocking')
    -- Chassis settles back to standstill, duration completes, tool remains planted at 0.25 m / 2.2 deg.
    g_time = g_time + 1500
    env.vehicle.lastSpeedReal = 0.000003
    foldMode = 'open'
    env.setPose(0.492 + 0.04, 0.18, -1.0, 0.25, 2.2)
    assert(env.turn.workStartHandler:readyAfterReverse(), 'readyAfterReverse should succeed at standstill once lowered')
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    assert(env.s.resumed == 21, 'should cleanly hand off to fieldwork at waypoint 21')
    assert(env.s.pendingWorkEntry and env.s.pendingWorkEntry.settled == true,
        'handoff must pass settled=true to WAITING_FOR_LOWER')
    -- Verify the exact check performed in WAITING_FOR_LOWER (AIDriveStrategyFieldWorkCourse.lua:309):
    -- settled=true accepts the 0.25 m settled tool, while ordinary forward (settled=nil) remains strict.
    assert(WorkStartHandler.isAlignedForWork(env.vehicle, env.s.pendingWorkEntry.node,
        env.s.pendingWorkEntry.offset, {}, env.s.pendingWorkEntry.settled),
        'WAITING_FOR_LOWER settled handoff must accept 0.25 m settled tool')
    assert(not WorkStartHandler.isAlignedForWork(env.vehicle, env.s.pendingWorkEntry.node,
        env.s.pendingWorkEntry.offset, {}, nil),
        'ordinary forward WAITING_FOR_LOWER check must still reject 0.25 m')
    CpActiveWorkAreas = nil
end

-- 3. Edge longitudinal settle: tight shortening == maximum (+0.06 m settle), and negative fullDistance (-0.18 -> -0.23 m).
do
    local env = approveAndStartLowering({initialX = 0.805, maximum = 0.805})
    g_time = g_time + 200
    env.setPose(0.805 + 0.06, 0.10, 0, 0.12, 0.5)
    assert(env.turn:endTurn(16) == false and not env.turn.replanning, 'tight shortening should survive +6 cm settle')
end
do
    local env = makeLoweringFixture({initialX = -0.18, maximum = 0})
    assert(env.turn:acceptStoppedEntry() and env.tc.smartEntry.shortening == 0)
    -- Brake springback during 150 ms hold moves tractor 5 cm further back (-0.23 m) and rocks briefly.
    g_time = g_time + 50
    env.setPose(-0.23, 0.15, 0, 0.205, 0.5)
    env.vehicle.lastSpeedReal = 0.00013
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    assert(env.turn.workStartHandler.stationarySince == nil, 'stationarySince must reset while rocking')
    -- Settle back to standstill, wait 150 ms -> lowers cleanly without deadlocking on -0.23 m.
    g_time = g_time + 50
    env.vehicle.lastSpeedReal = 0.000003
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    g_time = g_time + 160
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    assert(env.turn.workStartHandler.reverseLoweredAt == g_time and env.tool.loweredCalls == 1)
end

-- 4. Hard safety checks & upper settle bounds MUST still abort immediately with explicit diagnostics.
local function assertAbortsWith(name, setup, pattern)
    local env = approveAndStartLowering()
    setup(env)
    env.turn:endTurn(16)
    assert(env.turn.replanning and env.s.realignIx == 21, name .. ' must abort lowering')
    assert(env.hasLog(pattern), name .. ' must log reason "' .. pattern .. '"')
end

assertAbortsWith('periodic obstacle checkPose', function(env)
    g_time = g_time + 200
    env.check.hit = yes
end, 'pose blocked')

assertAbortsWith('immediate checkPose during chassis rock', function(env)
    g_time = g_time + 30 -- < 150 ms periodic refresh
    env.vehicle.lastSpeedReal = 0.00013
    env.check.hit = yes
    env.check.hitKind, env.check.hitReason = 'boundary', 'crop'
end, 'pose blocked while rocking')

assertAbortsWith('moving contact', function(env)
    env.guard.hit = {kind = 'moving', reason = 'traffic'}
end, 'moving or invalid contact')

assertAbortsWith('unconfirmed proximity sensor stop', function(env)
    env.proximity.lastContact = {stopped = true, time = g_time, distance = 0.8}
end, 'unconfirmed sensor stop')

assertAbortsWith('left reverse gear', function(env)
    env.setReversing(false)
end, 'left reverse')

assertAbortsWith('large tool lateral drift 0.35 m', function(env)
    env.setPose(nil, 0.16, -0.9, 0.35, 0.4)
end, 'alignment lost')

assertAbortsWith('large tractor lateral drift 0.35 m', function(env)
    env.setPose(nil, 0.35, -0.9, 0.19, 0.4)
end, 'alignment lost')

assertAbortsWith('large tool yaw drift 5.0 deg', function(env)
    env.setPose(nil, 0.16, -0.9, 0.19, 5.0)
end, 'alignment lost')

assertAbortsWith('large tractor yaw drift 5.0 deg', function(env)
    env.setPose(nil, 0.16, 5.0, 0.19, 0.4)
end, 'alignment lost')

assertAbortsWith('large longitudinal drift +0.25 m', function(env)
    env.setPose(0.492 + 0.25)
end, 'longitudinal drift')

assertAbortsWith('shortening settle margin exceeded', function(env)
    env.tc.smartEntry.approvedMaximum = 0.55
    env.setPose(0.492 + 0.18) -- drift 0.18 <= 0.20, but full 0.672 > 0.55 + 0.10
end, 'shortening exceeded')

assertAbortsWith('backed past -0.30 m limit', function(env)
    env.tc.smartEntry.shortening = 0
    env.tc.smartEntry.approvedRemaining = -0.18
    env.setPose(-0.32) -- drift -0.14 <= 0.20, but full -0.32 < -0.30
end, 'backed past work line')

assertAbortsWith('runaway speed 0.79 km/h', function(env)
    env.vehicle.lastSpeedReal = 0.00022
end, 'excessive speed')

assertAbortsWith('sustained low-speed creep >400 ms', function(env)
    env.vehicle.lastSpeedReal = 0.00013
    assert(env.turn:endTurn(16) == false and not env.turn.replanning)
    g_time = g_time + 450
end, 'sustained motion')

-- Genuine mid-lower config change, empty supply, or folding closed MUST still abort.
for _, cfgCase in ipairs({
    {name = 'section/mode signature changed', sig = 'rig:changed', ready = true, fold = 'open'},
    {name = 'supply empty (sigReady false)', sig = 'rig:ready', ready = false, fold = 'open'},
    {name = 'implement folded closed', sig = 'rig:ready', ready = true, fold = 'folded'},
}) do
    local sig, ready, fold = 'rig:ready', true, 'open'
    CpActiveWorkAreas = {
        signature = function() return sig, ready end,
        foldState = function() return fold end,
    }
    local env = approveAndStartLowering()
    g_time = g_time + 200
    sig, ready, fold = cfgCase.sig, cfgCase.ready, cfgCase.fold
    env.turn:endTurn(16)
    assert(env.turn.replanning and env.s.realignIx == 21, cfgCase.name .. ' must abort')
    assert(env.hasLog('implement config changed'), cfgCase.name .. ' must log config change')
    CpActiveWorkAreas = nil
end

-- Folded disabled or auxiliary-only front attachment alongside an active rear tool
-- MUST NOT falsely abort lowering, while folding the selected rear tool still aborts.
do
    local rearFold = 'open'
    local disabledFront = {
        name = 'FoldedFrontDisabled',
        spec_workArea = {workAreas = {{index = 1, disabled = true}, {index = 2, auxiliary = true}}},
    }
    CpActiveWorkAreas = {
        signature = function() return 'rig:rear-active', true end,
        selection = function(_, area)
            if area.disabled then return false, 'disabled' end
            if area.auxiliary then return false, 'auxiliary' end
            return true, false
        end,
        foldState = function(t)
            return t == disabledFront and 'folded' or rearFold
        end,
    }
    local env = approveAndStartLowering()
    env.vehicle.getChildVehicles = function(self) return {self, disabledFront, env.tool} end
    g_time = g_time + 200
    assert(env.turn:endTurn(16) == false and not env.turn.replanning,
        'folded disabled/auxiliary front attachment must not abort active rear tool lowering')
    g_time = g_time + 200
    rearFold = 'folded'
    env.turn:endTurn(16)
    assert(env.turn.replanning and env.hasLog('implement config changed'),
        'folding the selected rear tool closed must still abort lowering')
    CpActiveWorkAreas = nil
end

-- Pre-lower allowance shrink (before lowering starts) MUST still reject.
do
    local env = makeLoweringFixture()
    assert(env.turn:acceptStoppedEntry())
    g_time = g_time + 160
    env.setAllowance(0.20)
    env.turn:endTurn(16)
    assert(env.turn.replanning and env.hasLog('allowance shrank before lower'))
end

-- finalCheck MUST reject if not truly stopped at handoff.
do
    local env = approveAndStartLowering()
    env.vehicle.lastSpeedReal = 0.00013
    local ok, reason = env.turn:maintainEntryStop(env.tc.smartEntry, true)
    assert(not ok and reason and reason:find('not stopped at handoff', 1, true))
end

-- Direct WorkStartHandler post-lower drift test (without smartEntry maintainEntryStop).
do
    local env = approveAndStartLowering()
    env.setPose(nil, 0.16, -0.9, 0.25, 3.8)
    local _, missed = env.turn.workStartHandler:lowerImplementsAsNeeded(env.tc.workStartNode, true)
    assert(not missed, 'post-lower WorkStartHandler must survive 0.25 m / 3.8 deg settle')
    env.setPose(nil, 0.16, -0.9, 0.35, 0.5)
    local _, missedDrift = env.turn.workStartHandler:lowerImplementsAsNeeded(env.tc.workStartNode, true)
    assert(missedDrift and env.turn.workStartHandler.lastMissReason and
        env.turn.workStartHandler.lastMissReason:find('post-lower alignment lost', 1, true))
end

-- Blocked-in-place lowering & exact uncovered-strip registration regression suite.
-- Exercises real CpFieldWorkCoverage, CpRigSweep:probeStraight, CourseTurn,
-- WorkStartHandler, and AIDriveStrategyFieldWorkCourse WAITING_FOR_LOWER commit/abort.
do
    local nodesById = {}
    local function regNode(id, x, z, yaw)
        nodesById[id] = {x = x, z = z, yaw = yaw or math.pi / 2}
        return id
    end
    local origGetWorldTranslation = getWorldTranslation
    local origWorldToLocal = worldToLocal
    local origLocalToLocal = localToLocal
    local origLocalDirectionToLocal = localDirectionToLocal
    local origPathfinderNodePos = PathfinderUtil.getNodePositionAndDirection
    local origIsStopped = AIUtil.isStopped

    entityExists = function(id) return type(id) == 'number' and nodesById[id] ~= nil end
    getWorldTranslation = function(n)
        if type(n) == 'number' and nodesById[n] then
            return nodesById[n].x, 0, nodesById[n].z
        end
        return origGetWorldTranslation(n)
    end
    localDirectionToWorld = function(n, lx, ly, lz)
        local t = type(n) == 'number' and nodesById[n] or n
        local yaw = t.yaw or math.pi / 2
        lx, lz = lx or 0, lz or 1
        return lx * math.cos(yaw) + lz * math.sin(yaw), ly or 0, -lx * math.sin(yaw) + lz * math.cos(yaw)
    end
    worldToLocal = function(n, x, y, z)
        local t = type(n) == 'number' and nodesById[n] or n
        return origWorldToLocal(t, x, y, z)
    end
    localToLocal = function(a, b, ox, oy, oz)
        local ta = type(a) == 'number' and nodesById[a] or a
        local tb = type(b) == 'number' and nodesById[b] or b
        return origLocalToLocal(ta, tb, ox, oy, oz)
    end
    localDirectionToLocal = function(a, b)
        local ta = type(a) == 'number' and nodesById[a] or a
        local tb = type(b) == 'number' and nodesById[b] or b
        return origLocalDirectionToLocal(ta, tb)
    end
    PathfinderUtil.getNodePositionAndDirection = function(n, ox, oz)
        local t = type(n) == 'number' and nodesById[n] or n
        local yaw = t.yaw or math.pi / 2
        ox, oz = ox or 0, oz or 0
        return t.x + ox * math.cos(yaw) + oz * math.sin(yaw), t.z - ox * math.sin(yaw) + oz * math.cos(yaw), yaw
    end
    AIUtil.isReversing = function(v) return v.reversing == true end
    AIUtil.isStopped = function(v) return math.abs(v.lastSpeedReal or 0) < 0.0001 end
    CpUtil.infoVehicle = noop
    CpUtil.debugImplement = noop
    CpFieldUtil.isOnField = function() return true end
    CpFieldBoundaryGuard.onField = function(v) return v end
    CpFieldBoundaryGuard.isLimitedToField = function() return true end
    WorkAreaType = {PLOW = 1, CULTIVATOR = 2, SOWINGMACHINE = 3}
    ImplementUtil = {
        isFertilizingEnabled = no,
        isSowingMachineEnabled = yes,
        isSowingMachineEmpty = no,
        isSprayerEmpty = no,
    }
    VariableWorkWidth, AIDriveStrategyFieldCourse = {}, {}
    Utils = {overwrittenFunction = noop}
    Markers = {refreshMarkerNodes = noop}
    AIDriveStrategyCourse = CpObject()
    CpActiveWorkAreas = nil
    dofile('scripts/ai/util/WorkWidthUtil.lua')
    dofile('scripts/ai/util/CpActiveWorkAreas.lua')
    dofile('scripts/ai/strategies/CpFieldWorkCoverage.lua')
    dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')

    -- Build a deterministic end-to-end blocked-lowering harness backed by real
    -- CpFieldWorkCoverage, CpFieldBoundaryGuard, CourseTurn, WorkStartHandler,
    -- and AIDriveStrategyFieldWorkCourse WAITING_FOR_LOWER.
    local function makeBlockedFixture(opts)
        opts = opts or {}
        nodesById = {}
        g_time = 5000
        g_currentMission.time = g_time
        local frontTool = opts.frontTool == true
        local width = opts.width or 9
        local frontMarker = opts.frontMarker or (frontTool and 4.0 or -5.2)
        local backMarker = opts.backMarker or (frontTool and 2.5 or -18.4)
        local profileBack = opts.profileBack or (frontTool and 2.5 or -14.079)
        local profileFront = opts.profileFront or (frontTool and 4.0 or -5.2)
        local workStartX = opts.workStartX or (frontTool and 3.0 or 0.0)
        local workStartZ = opts.workStartZ or 0.0
        local cornerX = opts.cornerX or (frontTool and 0.0 or 5.3)
        local edgeLen = opts.edgeLen or 5.1
        local straightEdges = opts.straightEdges or 10
        local originIx = opts.originIx or 21

        -- Course waypoints along +X starting at corner wp 21.
        local wps = {}
        local baseAttrs = {
            isIslandBypass = no, isIslandHeadland = no,
            getHeadlandPassNumber = function() return 1 end,
            getRowNumber = noop,
        }
        local function makeWp(x, z, extra)
            extra = extra or {}
            return {
                x = x, z = z,
                rev = false,
                dToNext = extra.dToNext or edgeLen,
                attributes = extra.attributes or baseAttrs,
                getBoundaryId = function() return 'F' end,
                isOnConnectingPath = extra.connecting and yes or no,
                isHeadlandTransition = extra.transition and yes or no,
                isRowEnd = extra.rowEnd and yes or no,
                isRowStart = extra.rowStart and yes or no,
                isHeadlandTurn = extra.headlandTurn and yes or no,
            }
        end
        for i = 1, originIx - 1 do
            wps[i] = makeWp(cornerX - (originIx - i) * edgeLen, 0)
        end
        wps[originIx] = makeWp(cornerX, 0, {headlandTurn = true})
        for k = 1, straightEdges do
            local x = cornerX + k * edgeLen
            local z = (opts.bendAtStep == k) and 1.5 or 0
            local headland = (opts.nextCornerAtStep == k)
            local connecting = (opts.connectorAtStep == k)
            wps[originIx + k] = makeWp(x, z, {headlandTurn = headland, connecting = connecting})
        end
        local numWps = #wps
        local courseOffset = opts.courseOffset or 0
        local main = {
            cpFieldGenerated = true,
            getOffset = function() return courseOffset end,
            getName = function() return '' end,
            wasEditedByCourseEditor = no,
            getNumberOfWaypoints = function() return numWps end,
            getWaypoint = function(_, i) return wps[i] end,
            getWaypointPosition = function(_, i) return wps[i].x, 0, wps[i].z end,
            isOnConnectingPath = function(_, i) return wps[i] and wps[i]:isOnConnectingPath() or false end,
            shouldUsePathfinderToNextWaypoint = function(_, i)
                return opts.pathfinderAtIx ~= nil and i == opts.pathfinderAtIx
            end,
            isHeadlandTurnAtIx = function(_, i) return wps[i] and wps[i]:isHeadlandTurn() or false end,
            isTurnStartAtIx = function(_, i) return opts.turnStartAtIx ~= nil and i == opts.turnStartAtIx end,
            getDistanceBetweenWaypoints = function(_, a, b)
                return math.abs(wps[b].x - wps[a].x)
            end,
            getNextFwdWaypointIxFromVehiclePosition = function(_, ix) return math.min(numWps, ix + 2), true end,
            isLastWaypointIx = function(_, i) return i == numWps end,
        }

        local workStartId = regNode(1, workStartX, workStartZ, math.pi / 2)
        local tractorId = regNode(2, 0, 0, math.pi / 2)
        local toolRootId = regNode(3, 0, 0, math.pi / 2)
        local leftMarkerId = regNode(4, 0, 0, math.pi / 2)
        local rightMarkerId = regNode(5, 0, 0, math.pi / 2)
        local backMarkerId = regNode(6, 0, 0, math.pi / 2)
        local waStartId = regNode(10, 0, 0, math.pi / 2)
        local waWidthId = regNode(11, 0, 0, math.pi / 2)
        local waHeightId = regNode(12, 0, 0, math.pi / 2)

        local lowered = false
        local canContinue = false
        local activeWorkArea = {
            start = waStartId, width = waWidthId, height = waHeightId,
            type = WorkAreaType.PLOW, index = 1,
            active = true, processing = true, lastProcessingTime = g_time,
        }
        local tool = {
            name = frontTool and 'FrontCultivator' or 'RearRipper',
            rootNode = toolRootId,
            spec_aiImplement = {needsLowering = true},
            spec_workArea = {workAreas = {activeWorkArea}},
            spec_plow = {},
            getIsWorkAreaActive = function(_, area) return area.active end,
            getIsWorkAreaProcessing = function(_, area) return area.processing end,
            getIsLowered = function() return lowered end,
            aiImplementStartLine = function(self) self.loweredCalls = (self.loweredCalls or 0) + 1 end,
        }
        local origGetAIMarkers = WorkWidthUtil.getAIMarkers
        WorkWidthUtil.getAIMarkers = function(o)
            if o == tool then return leftMarkerId, rightMarkerId, backMarkerId end
            return origGetAIMarkers(o)
        end

        local vehicle = {
            rootNode = tractorId,
            lastSpeedReal = 0.000003,
            reversing = false,
            getActiveFarm = function() return 1 end,
            getAIDirectionNode = function() return tractorId end,
            getChildVehicles = function(self) return {self, tool} end,
            getCpSettings = function(self) return self.settings end,
            raiseStateChange = noop,
            settings = {
                loopTurnsOnHeadland = {getValue = no},
                turnSpeed = {getValue = function() return 8 end},
                fieldWorkSpeed = {getValue = function() return 12 end},
            },
        }

        local coverage = CpFieldWorkCoverage(vehicle, main, width)
        local auditGaps = {}
        local audit = {
            uncertain = false,
            registerGap = function(self, gap)
                auditGaps[#auditGaps + 1] = {
                    startIx = gap.startIx, endIx = gap.endIx,
                    x = gap.x, z = gap.z, dx = gap.dx, dz = gap.dz,
                    length = #gap.rows * gap.step,
                }
            end,
        }
        coverage.audit = audit

        local function syncRig(tractorX, tractorDx, tractorYawDeg, toolX, toolYawDeg)
            local ty = math.pi / 2 + math.rad(tractorYawDeg or 0)
            local ry = math.pi / 2 + math.rad(toolYawDeg or 0)
            nodesById[tractorId].x = tractorX
            nodesById[tractorId].z = -(tractorDx or 0)
            nodesById[tractorId].yaw = ty
            nodesById[toolRootId].x = tractorX + (frontTool and 3.0 or -9.0)
            nodesById[toolRootId].z = -(toolX or 0)
            nodesById[toolRootId].yaw = ry
            local mx, mz = tractorX + frontMarker, -(toolX or 0)
            local halfW = width / 2
            nodesById[leftMarkerId].x = mx + halfW * math.cos(ry)
            nodesById[leftMarkerId].z = mz - halfW * math.sin(ry)
            nodesById[rightMarkerId].x = mx - halfW * math.cos(ry)
            nodesById[rightMarkerId].z = mz + halfW * math.sin(ry)
            nodesById[backMarkerId].x = tractorX + backMarker
            nodesById[backMarkerId].z = mz
        end

        -- Populate real working profile + optional incoming-pass coverage history.
        if not opts.noProfile then
            vehicle.lastSpeedReal = 0.003
            local incomingEnd = opts.incomingCoveredUntil or -5.0
            local startScan = incomingEnd - 2.0
            for i = 0, 10 do
                g_time = g_time + 80
                g_currentMission.time = g_time
                local frontX = startScan + (incomingEnd - startScan) * i / 10
                local trX = frontX - profileFront
                syncRig(trX, 0, 0, 0, 0)
                nodesById[waStartId].x, nodesById[waStartId].z = trX + profileFront, -width / 2
                nodesById[waWidthId].x, nodesById[waWidthId].z = trX + profileFront, width / 2
                nodesById[waHeightId].x, nodesById[waHeightId].z = trX + profileBack, -width / 2
                activeWorkArea.active, activeWorkArea.processing = true, true
                activeWorkArea.lastProcessingTime = g_time
                coverage:observe()
            end
            vehicle.lastSpeedReal = 0.000003
        elseif not opts.noKinds then
            coverage.kinds = {[WorkAreaType.PLOW] = true}
        end

        -- Configure crop boundary relative to the stopped rig's rear edge.
        local fullGoalX = workStartX - frontMarker
        local liveAllowance = coverage:getSafeStartShortening(workStartId, width,
                math.max(0, frontMarker - backMarker) + width, frontMarker)
        local targetDistance = opts.distance or (liveAllowance + (opts.excess or 0.279))
        local stoppedTractorX = fullGoalX + targetDistance
        local rearEdgeFromTractor = frontTool and -4.0 or -18.4
        local rearEdgeX = stoppedTractorX + rearEdgeFromTractor
        cropEdge = opts.cropEdge or (rearEdgeX - (opts.cropClearance or 0.60))
        hazardEdge = cropEdge
        growth = 2
        CpFieldBoundaryGuard.clearCaches()

        syncRig(stoppedTractorX, opts.tractorDx or 0.189, opts.tractorYawDeg or 0.74,
                opts.toolX or 0.152, opts.toolYawDeg or 0.34)
        vehicle.reversing = true

        local workStartRef = {
            x = workStartX, z = workStartZ, yaw = math.pi / 2,
            getPosition = function() return workStartX, 0, workStartZ end,
        }
        local tc = {
            turnEndWpIx = originIx,
            frontMarkerDistance = frontMarker,
            backMarkerDistance = backMarker,
            workStartNode = workStartId,
            turnEndWpNode = {node = workStartId},
            turnEndWp = workStartRef,
            isLeftTurn = yes,
            isDirectionCloseToEndDirection = yes,
            shouldPlowBeOnTheLeft = no,
        }

        local guard = {
            hit = opts.guardHit ~= nil and opts.guardHit or {kind = 'boundary', reason = 'crop', part = 'tool'},
            blockedSince = g_time - 4000,
            distance = opts.cropClearance or 0.60,
            reset = function(self) self.hit, self.blockedSince, self.movingUntil = nil, nil, nil end,
        }
        if opts.noBlockedSince then guard.blockedSince = nil end
        if opts.clearGuardHit then guard.hit = nil end
        local proximity = {}
        local protectCalls, allowLowerCalls = 0, 0
        local protectResult = opts.protectResult ~= false
        local allowLowerResult = opts.allowLowerResult ~= false
        local infoLogs = {}
        local turnLogs = {}

        local geometry
        if frontTool then
            geometry = {
                tool = false, hitchX = 0, hitchZ = 0, axleLength = 0, turnRadius = 8, reach = 6, margin = 0,
                boxes = {{part = 'tractor', front = 4, back = -4, left = 2, right = -2},
                         {part = 'tool', front = 4.5, back = 2.0, left = width / 2, right = -width / 2}},
            }
        else
            geometry = {
                tool = true, hitchX = 0, hitchZ = -2.6, axleLength = 7.7, turnRadius = 10, reach = 18.4, margin = 0,
                boxes = {{part = 'tractor', front = 4, back = -4, left = 2, right = -2},
                         {part = 'tool', front = 0, back = -15.8, left = width / 2, right = -width / 2, trailer = true}},
            }
        end
        local fieldMinX = math.max(0, cropEdge)
        local field = {{x = fieldMinX, z = -100}, {x = 300, z = -100}, {x = 300, z = 100}, {x = fieldMinX, z = 100}}
        local boundary = CpFieldBoundaryGuard(vehicle, geometry, 'smart', field, {})
        local check = setmetatable({
            geometry = geometry, available = true, vehicle = vehicle, samples = 0, boundary = boundary,
        }, CpHeadlandTurnCheck)
        function check:reset() self.samples = 0 end
        function check:refreshSweep() self.refreshed = (self.refreshed or 0) + 1 end
        function check:currentPose()
            return {
                x = nodesById[tractorId].x,
                y = -nodesById[tractorId].z,
                t = CpMathUtil.angleFromGame(nodesById[tractorId].yaw),
                tTrailer = geometry.tool and CpMathUtil.angleFromGame(nodesById[toolRootId].yaw) or nil,
            }
        end
        function check:checkPose(pose, reserve)
            if self.hit and self.hit(pose) then
                return false, {kind = self.hitKind or 'stationary', reason = self.hitReason or 'obstacle', part = 'tool'}
            end
            if not reserve then return self.boundary:checkPose(pose) end
            return true
        end

        local turnCourse = {id = 'turnCourse'}
        local ppc = {
            isReversing = function() return vehicle.reversing end,
            getCourse = function() return turnCourse end,
            getCurrentWaypointIx = function() return 20 end,
            setNormalLookaheadDistance = noop,
            getGoalPointPosition = function() return stoppedTractorX + 5, 0, 0 end,
        }

        local states = AIDriveStrategyFieldWorkCourse.myStates
        local s = setmetatable({
            vehicle = vehicle,
            settings = vehicle.settings,
            fieldWorkCourse = main,
            course = main,
            turnContext = tc,
            ppc = ppc,
            states = states,
            state = states.TURNING,
            workWidth = width,
            turningRadius = 10,
            frontMarkerDistance = frontMarker,
            backMarkerDistance = backMarker,
            alignmentAttempts = 0,
            proximityController = proximity,
            fieldArcs = {
                protectWork = function(_, beforeLower)
                    if beforeLower then protectCalls = protectCalls + 1 end
                    return protectResult
                end,
                limitSpeed = noop,
            },
            demand = {
                audit = audit,
                patches = opts.patches,
                patchByIx = opts.patchByIx,
                allowLower = function()
                    allowLowerCalls = allowLowerCalls + 1
                    return allowLowerResult
                end,
                passed = function(self, ix) self.passedIx = ix end,
            },
            info = function(_, fmt, ...) infoLogs[#infoLogs + 1] = string.format(fmt, ...) end,
            debug = noop,
            debugSparse = noop,
            is_a = no,
            isBeingHeld = no,
            updateAIWorkStart = yes,
            workStartTimedOut = no,
            updateLowFrequencyImplementControllers = noop,
            updateFieldworkOffset = noop,
            setAITarget = noop,
            limitSpeed = noop,
            checkProximitySensors = noop,
            checkDistanceToOtherFieldWorkers = noop,
            setMaxSpeed = function(self, v) self.maxSpeed = v end,
            raiseImplements = function(self) self.raisedCount = (self.raisedCount or 0) + 1 end,
            lowerImplements = noop,
            raiseControllerEvent = noop,
            startCourse = function(self, c, ix)
                self.startedCourse, self.startedIx = c, ix
                vehicle.reversing = false
            end,
            getImplementLowerEarly = yes,
            getLoweringDurationMs = function() return 1800 end,
            getCanContinueWork = function() return canContinue end,
            getWorkWidth = function() return width end,
            getTurnEndForwardOffset = function() return 0 end,
        }, AIDriveStrategyFieldWorkCourse)
        local recovery = setmetatable({
            s = s, vehicle = vehicle, main = main, coverage = coverage, guard = guard, failures = {},
        }, CpFieldWorkRecovery)
        function recovery:monitor() end
        s.recovery = recovery

        local turn = setmetatable({
            vehicle = vehicle, driveStrategy = s, turnContext = tc, guardedHeadland = true, workWidth = width,
            fieldWorkCourse = main, lowerImplementNode = workStartId, cornerCheck = check,
            turnCourse = turnCourse, ppc = ppc, settings = vehicle.settings, releaseTurnListeners = noop,
            states = {ENDING_TURN = {name = 'ENDING_TURN'}},
            name = 'CourseTurn',
            debug = function(_, fmt, ...) turnLogs[#turnLogs + 1] = string.format(fmt, ...) end,
        }, CourseTurn)
        turn.state = turn.states.ENDING_TURN
        turn.workStartHandler = WorkStartHandler(vehicle, s, tc)
        turn:prepareSmartEntry()
        tc.smartEntry.shortening = math.min(liveAllowance, math.max(0, targetDistance - 0.538))
        check.legs = {entry = tc.smartEntry, lastForward = 1}
        s.aiTurn = turn

        return {
            s = s, turn = turn, check = check, tc = tc, vehicle = vehicle, tool = tool,
            coverage = coverage, guard = guard, proximity = proximity, audit = audit, auditGaps = auditGaps,
            infoLogs = infoLogs, turnLogs = turnLogs, liveAllowance = liveAllowance, targetDistance = targetDistance,
            workStartId = workStartId, tractorId = tractorId, waStartId = waStartId, waWidthId = waWidthId,
            waHeightId = waHeightId, activeWorkArea = activeWorkArea,
            syncRig = syncRig,
            setLowered = function(v) lowered = v; canContinue = v end,
            getProtectCalls = function() return protectCalls end,
            getAllowLowerCalls = function() return allowLowerCalls end,
            completeTurnAndWaitForLower = function()
                -- 150 ms standstill hold + lowering start
                assert(turn:endTurn(16) == false and not turn.replanning)
                assert(turn.workStartHandler.reverseLoweredAt == nil)
                g_time = g_time + 160
                g_currentMission.time = g_time
                assert(turn:endTurn(16) == false and not turn.replanning)
                assert(turn.workStartHandler.reverseLoweredAt == g_time and tool.loweredCalls == 1)
                -- Lowering duration completes -> hands off to WAITING_FOR_LOWER_DELAYED
                g_time = g_time + 1900
                g_currentMission.time = g_time
                lowered, canContinue = true, true
                assert(turn:endTurn(16) == false and not turn.replanning)
                assert(s.state == states.WAITING_FOR_LOWER_DELAYED, 'must enter WAITING_FOR_LOWER_DELAYED')
                assert(s.pendingWorkEntry and s.pendingWorkEntry.settled == true)
                -- Step WAITING_FOR_LOWER_DELAYED -> WAITING_FOR_LOWER -> WORKING
                s:getDriveData(16)
                assert(s.state == states.WAITING_FOR_LOWER)
                s:getDriveData(16)
            end,
        }
    end

    -- B1. Real-game Field 41 scenario: blocked by crop boundary at +0.279 m past
    --     8.579 m allowance (distance 8.858 m), strictly aligned & pose clear ->
    --     lowers in place without jumping to wp 23, runs protectWork + allowLower,
    --     commits exact uncovered strip in WAITING_FOR_LOWER (NOT before!), and
    --     never marks uncovered ground complete.
    for _, excess in ipairs({0.279, 1.20}) do
        local env = makeBlockedFixture({excess = excess, incomingCoveredUntil = -5.0})
        assert(math.abs(env.liveAllowance - 8.579) < 0.002, 'baseline allowance should match Field 41 ripper')
        assert(env.turn:tryRecoverSmartEntry('blocked'), 'blocked strict-aligned stop must be approved at +' .. excess)
        assert(env.tc.smartEntry.stopped == true and math.abs(env.tc.smartEntry.blockedExcess - excess) < 0.002)
        assert(env.tc.smartEntry.blockedGap and math.abs(env.tc.smartEntry.blockedGap.length - excess) < 0.002)
        assert(env.tc.smartEntry.blockedGap.startIx == 21 and env.tc.smartEntry.blockedGap.endIx == 22)
        assert(env.tc.smartEntry.blockedGap.retryIx == 20, 'rear tool starting behind corner must set retryIx=20')
        -- Must NOT commit strip prematurely before WAITING_FOR_LOWER confirms!
        assert(#env.coverage.gaps == 0 and #env.auditGaps == 0 and env.coverage.unresolved == 0,
                'must not commit blocked strip before WAITING_FOR_LOWER')
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING, 'should cleanly enter WORKING after WAITING_FOR_LOWER')
        assert(env.s.pendingWorkEntry == nil)
        assert(env.getProtectCalls() >= 1 and env.getAllowLowerCalls() >= 1,
                'protectWork and demand:allowLower must still gate blocked lowering')
        assert(#env.coverage.gaps == 1 and env.coverage.gaps[1].remaining > 0,
                'exact uncovered strip must remain pending in coverage.gaps, never marked complete')
        assert(#env.auditGaps == 1 and math.abs(env.auditGaps[1].length - excess) < 0.002,
                'audit must register exact uncovered strip length')
        assert(env.coverage:pendingCount() == 1 and env.coverage.unresolved == 0)
        assert(#env.infoLogs >= 1 and env.infoLogs[1]:find('lowering in place', 1, true))
        -- Verify live forward work observation after lowering:
        -- * At excess = 0.279 (< 0.30 workOverlap), the lowered rear edge at -0.021 m
        --   actually sweeps [0 .. 0.279] as work starts and discharges the gap cleanly.
        -- * At excess = 1.20, the lowered rear edge starts at +0.90 m, so driving forward
        --   credits only the overlapped tail while retaining [0 .. 0.80] pending for makeup!
        local initialRemaining = env.coverage.gaps[1].remaining
        env.vehicle.reversing = false
        env.vehicle.lastSpeedReal = 0.003
        for step = 0, 8 do
            g_time = g_time + 80
            g_currentMission.time = g_time
            local trX = env.targetDistance + 5.2 + step * 0.25
            env.syncRig(trX, 0, 0, 0, 0)
            nodesById[env.waStartId].x, nodesById[env.waStartId].z = trX - 5.2, -4.5
            nodesById[env.waWidthId].x, nodesById[env.waWidthId].z = trX - 5.2, 4.5
            nodesById[env.waHeightId].x, nodesById[env.waHeightId].z = trX - 14.079, -4.5
            env.activeWorkArea.active, env.activeWorkArea.processing = true, true
            env.activeWorkArea.lastProcessingTime = g_time
            env.coverage:observe()
        end
        if excess < 0.30 then
            assert(env.coverage:pendingCount() == 0,
                    'when lowered work genuinely sweeps the 0.28 m sliver, observe() must discharge it')
        else
            assert(env.coverage:pendingCount() == 1 and env.coverage.gaps[1].remaining > 0 and
                    env.coverage.gaps[1].remaining < initialRemaining,
                    'when lowered rear edge starts past 0.90 m, forward work must NOT mark [0..0.80] complete')
        end
    end

    -- B2. Incoming pass already covered [0 .. 3.0 m] past workStartNode ->
    --     registered strip covers [0 .. 3.0 + 0.28 m], history auto-credits the
    --     worked 3.0 m prefix and leaves ONLY the uncovered ~0.28 m sliver pending!
    do
        local env = makeBlockedFixture({excess = 0.28, incomingCoveredUntil = 3.0})
        assert(math.abs(env.liveAllowance - 11.579) < 0.01, 'allowance must reflect 3 m incoming coverage')
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        assert(math.abs(env.tc.smartEntry.blockedGap.length - 3.28) < 0.01)
        env.completeTurnAndWaitForLower()
        assert(#env.coverage.gaps == 1)
        local gap = env.coverage.gaps[1]
        local totalSamples = #gap.rows * gap.columns
        assert(gap.remaining > 0 and gap.remaining < totalSamples * 0.25,
                'incoming pass history must credit the worked 3 m prefix while retaining the uncovered tail')
        assert(gap.rows[1].remaining == 0 and gap.rows[#gap.rows].remaining > 0)
    end

    -- B3. Stationary obstacle (pole/tree at 1.85 m behind tool, within 2.2 m obstacleMargin)
    --     is approved in place when strictly aligned & pose clear.
    do
        local env = makeBlockedFixture({
            excess = 0.50,
            cropEdge = -200,
            guardHit = {kind = 'stationary', reason = 'tree', part = 'tool'},
        })
        local poleThreshold = env.targetDistance + 5.2 - 1.85
        env.check.hit = function(pose) return pose.x < poleThreshold end
        env.check.hitKind, env.check.hitReason = 'stationary', 'tree'
        assert(env.turn:tryRecoverSmartEntry('blocked'), 'stationary obstacle within obstacleMargin must be approved')
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 1 and env.coverage.gaps[1].remaining > 0)
    end

    -- B4. Strict alignment (0.20 m / 3.0 deg) and pose clearance MUST NEVER be relaxed.
    for _, bad in ipairs({
        {name = 'tractor lateral 0.22 m', opts = {tractorDx = 0.22}},
        {name = 'tool lateral 0.22 m', opts = {toolX = 0.22}},
        {name = 'tractor yaw 3.5 deg', opts = {tractorYawDeg = 3.5}},
        {name = 'tool yaw 3.5 deg', opts = {toolYawDeg = 3.5}},
        {name = 'current pose hits crop', opts = {cropClearance = -0.10}},
    }) do
        local env = makeBlockedFixture(bad.opts)
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'blocked lowering must reject ' .. bad.name)
        assert(not env.tc.smartEntry.stopped and #env.coverage.gaps == 0)
    end

    -- B5. Moving, unknown, unconfirmed sensor, missing blockedSince, open-space
    --     stalled/target, or cleared rear space MUST NEVER use blocked-in-place fallback.
    do
        local env = makeBlockedFixture({guardHit = {kind = 'moving', reason = 'traffic'}})
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'moving obstacle must be rejected')

        env = makeBlockedFixture({guardHit = {kind = 'unknown', reason = 'unavailable'}})
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'unknown hit must be rejected')

        env = makeBlockedFixture({clearGuardHit = true})
        env.proximity.lastContact = {stopped = true, time = g_time, distance = 0.5}
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'unconfirmed sensor stop must be rejected')

        env = makeBlockedFixture({noBlockedSince = true})
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'missing guard.blockedSince must be rejected')

        env = makeBlockedFixture({excess = 0.28})
        assert(not env.turn:tryRecoverSmartEntry('stalled'), 'stalled in open space must never use blocked fallback')
        assert(not env.turn:tryRecoverSmartEntry('target'), 'target overshoot must never use blocked fallback')

        -- Space opened up behind rig (crop moved 5 m back -> live probeStraight is clear!)
        env = makeBlockedFixture({excess = 0.28, cropClearance = 5.0})
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'cleared rear space must reject blocked fallback')
    end

    -- B6. Space available (distance <= maximum) -> normal zero-gap approval, ZERO blocked gap!
    do
        local env = makeBlockedFixture({distance = 8.40})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        assert(env.tc.smartEntry.stopped == true and env.tc.smartEntry.blockedGap == nil and env.tc.smartEntry.blockedExcess == nil)
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 0 and #env.auditGaps == 0)
    end

    -- B7. Past outgoing work edge, next corner, bend, connector, selective patch end,
    --     or excessive excess MUST be rejected.
    for _, bad in ipairs({
        {name = 'next headland corner too close', opts = {excess = 0.5, straightEdges = 2, nextCornerAtStep = 1}},
        {name = 'outgoing bend too close', opts = {excess = 0.5, straightEdges = 2, bendAtStep = 1}},
        {name = 'connecting path too close', opts = {excess = 0.5, straightEdges = 2, connectorAtStep = 1}},
        {name = 'excessive excess 5.0 m > 4.5 m', opts = {excess = 5.0}},
    }) do
        local env = makeBlockedFixture(bad.opts)
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'must reject ' .. bad.name)
        assert(not env.tc.smartEntry.stopped and #env.coverage.gaps == 0)
    end
    do
        -- Selective patch ends at wp 22 (edgeLen 5.1 -> frontMarkerS = 3.558 <= 4.8 passes,
        -- whereas edgeLen 3.0 -> frontMarkerS = 3.558 > 2.7 fails!)
        local env = makeBlockedFixture({
            excess = 0.28, edgeLen = 3.0,
            patches = {{firstIx = 21, lastIx = 22}},
            patchByIx = {[21] = {firstIx = 21, lastIx = 22}},
        })
        assert(not env.turn:tryRecoverSmartEntry('blocked'), 'must reject lowering past selective patch end')
    end

    -- B8. Front-mounted implement (positive frontMarkerDistance & profileBack,
    --     lateWorkStartNode ahead of wp 21 across short collinear edges),
    --     plus unshifted centerline projection for offset workStartNode,
    --     plus zero-profile fallback (profile == nil -> full [0..distance]).
    do
        -- Front-mounted tool: lateWorkStartNode at x = 6.0 (past wp 22 at 2.5 and wp 23 at 5.0 -> startIx = 23!)
        -- Tractor rear wheels in smart mode can borrow flat crop-covered ground, so block
        -- the reversing tractor rear with a stationary fence obstacle behind the rig.
        local env = makeBlockedFixture({
            frontTool = true, width = 6, frontMarker = 4.0, backMarker = 2.5,
            profileFront = 4.0, profileBack = 2.5,
            cornerX = 0.0, workStartX = 6.0, edgeLen = 2.5, straightEdges = 12,
            excess = 0.45, incomingCoveredUntil = -5.0,
            guardHit = {kind = 'stationary', reason = 'fence', part = 'tractor'},
        })
        env.check.hitKind, env.check.hitReason = 'stationary', 'fence'
        env.check.hit = function(pose) return pose.x < (env.targetDistance + 2.0) - 0.55 end
        assert(math.abs(env.liveAllowance - 1.2) < 0.01)
        assert(env.turn:tryRecoverSmartEntry('blocked'), 'front-mounted blocked stop must be approved')
        local bg = env.tc.smartEntry.blockedGap
        assert(bg and bg.startIx == 23 and bg.endIx == 24 and bg.retryIx == 23,
                'front tool ahead of wp 23 must resolve startIx=23, endIx=24, retryIx=23')
        assert(math.abs(bg.x - 6.0) < 1e-5 and math.abs(bg.z) < 1e-5 and math.abs(bg.length - 0.45) < 0.01)
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 1 and env.coverage.gaps[1].remaining > 0)
    end
    do
        -- Offset workStartNode (e.g. plow offset 0.8 m in Z): registered strip must project onto unshifted z=0!
        local env = makeBlockedFixture({workStartZ = 0.8, excess = 0.40})
        -- Align rig with the offset workStartNode so isAligned passes strictly.
        env.syncRig(env.targetDistance + 5.2, -0.8, 0, -0.8, 0)
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        local bg = env.tc.smartEntry.blockedGap
        assert(math.abs(bg.z) < 1e-5 and math.abs(bg.x - 0.0) < 1e-5,
                'strip must lie on unshifted main-course centerline, not offset lowering node')
    end
    do
        -- Zero-profile fallback (no measured working profile -> allowance = 0 -> full [0..distance] strip!)
        local env = makeBlockedFixture({noProfile = true, distance = 1.40})
        assert(env.liveAllowance == 0)
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        local bg = env.tc.smartEntry.blockedGap
        assert(bg and math.abs(bg.length - 1.40) < 0.01, 'zero-profile fallback must register full [0..distance]')
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 1)
    end

    -- B9. Aborted before WAITING_FOR_LOWER completes MUST NOT commit partial gap!
    do
        -- 9a. Pre-lower allowance shrink during 150 ms hold aborts cleanly, zero gap committed.
        local env = makeBlockedFixture({excess = 0.28})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        env.coverage.profile = nil -- allowance drops from 8.579 to 0 before lower!
        g_time = g_time + 160
        g_currentMission.time = g_time
        env.turn:endTurn(16)
        assert(env.turn.replanning and #env.coverage.gaps == 0 and #env.auditGaps == 0 and env.coverage.unresolved == 0,
                'pre-lower allowance shrink must abort without committing blocked gap')

        -- 9b. arcs:protectWork(true) veto prevents lowering and never commits gap.
        env = makeBlockedFixture({excess = 0.28, protectResult = false})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        g_time = g_time + 160
        g_currentMission.time = g_time
        env.turn:endTurn(16)
        assert(env.tool.loweredCalls == nil and #env.coverage.gaps == 0 and #env.auditGaps == 0,
                'protectWork veto must prevent lowering and gap commit')

        -- 9c. demand:allowLower veto prevents lowering and never commits gap.
        env = makeBlockedFixture({excess = 0.28, allowLowerResult = false})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        g_time = g_time + 160
        g_currentMission.time = g_time
        env.turn:endTurn(16)
        assert(env.tool.loweredCalls == nil and #env.coverage.gaps == 0 and #env.auditGaps == 0,
                'demand:allowLower veto must prevent lowering and gap commit')

        -- 9d. Alignment lost in WAITING_FOR_LOWER aborts via requestWorkStartRealignment,
        --     clears pendingWorkEntry, and NEVER commits blockedGap!
        env = makeBlockedFixture({excess = 0.28})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        assert(env.turn:endTurn(16) == false and env.turn.workStartHandler.reverseLoweredAt == nil)
        g_time = g_time + 160
        g_currentMission.time = g_time
        assert(env.turn:endTurn(16) == false and env.turn.workStartHandler.reverseLoweredAt == g_time)
        g_time = g_time + 1900
        g_currentMission.time = g_time
        env.setLowered(true)
        env.turn:endTurn(16)
        assert(env.s.state == env.s.states.WAITING_FOR_LOWER_DELAYED and env.s.pendingWorkEntry.blockedGap ~= nil)
        env.s:getDriveData(16)
        assert(env.s.state == env.s.states.WAITING_FOR_LOWER)
        -- Knock tool out of settled alignment (>0.30 m) before WAITING_FOR_LOWER finishes!
        env.syncRig(env.targetDistance + 5.2, 0.10, 0.5, 0.45, 0.5)
        env.s:getDriveData(16)
        assert(env.s.state == env.s.states.STOPPING_TO_REALIGN and env.s.pendingWorkEntry == nil)
        assert(#env.coverage.gaps == 0 and #env.auditGaps == 0 and env.coverage.unresolved == 0,
                'WAITING_FOR_LOWER alignment abort must NOT commit blocked gap')

        -- 9e. Pre-lower supply/config change on a zero-profile blocked stop (liveMax == 0)
        --     still aborts via approvedSignature check before lowering, zero gap committed!
        env = makeBlockedFixture({noProfile = true, distance = 1.20})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        assert(env.tc.smartEntry.approvedSigReady == true)
        -- Simulate tool folding / config change before 150 ms standstill finishes.
        env.tool.spec_plow.rotationMax = true
        g_time = g_time + 160
        g_currentMission.time = g_time
        env.turn:endTurn(16)
        assert(env.turn.replanning and #env.coverage.gaps == 0 and #env.auditGaps == 0,
                'pre-lower config change on zero-profile blocked stop must abort cleanly')
    end

    -- B10. If recordStrip fails (e.g. empty self.kinds or maxGaps reached),
    --      commitBlockedStart increments unresolved + sets audit.uncertain so
    --      unworked ground is NEVER silently dropped.
    do
        local env = makeBlockedFixture({noProfile = true, noKinds = true, distance = 1.20})
        assert(env.turn:tryRecoverSmartEntry('blocked'))
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING)
        assert(env.coverage.unresolved == 1 and env.coverage:pendingCount() == 1 and env.audit.uncertain == true,
                'recordStrip failure must increment unresolved and mark audit uncertain')
    end

    -- B11. Shifted corner (entry.targetIx = 22) blocked past wp 22 allowance:
    --      WAITING_FOR_LOWER commits BOTH the shifted wedge [workStartNode..wp 22]
    --      via commitEntry(22) AND the additional blocked strip [wp 22..wp 22+excess]!
    do
        local env = makeBlockedFixture({excess = 0.40})
        -- Simulate adjacentStart having shifted entry to wp 22 (x = 10.4).
        local wp22NodeId = regNode(99, 10.4, 0, math.pi / 2)
        local entry = env.tc.smartEntry
        entry.node, entry.targetIx = wp22NodeId, 22
        entry.full = {x = 10.4 - env.tc.frontMarkerDistance, z = 0}
        local wp22Allowance = env.coverage:getSafeStartShortening(wp22NodeId, 9, 25, env.tc.frontMarkerDistance)
        local wp22Dist = wp22Allowance + 0.40
        entry.maximum = wp22Allowance
        entry.shortening = wp22Dist - 0.50
        local trX = entry.full.x + wp22Dist
        env.guard.hit = {kind = 'stationary', reason = 'tree', part = 'tool'}
        env.check.hit = function(pose) return pose.x < trX - 1.5 end
        env.check.hitKind, env.check.hitReason = 'stationary', 'tree'
        env.syncRig(trX, 0.12, 0.5, 0.10, 0.3)
        assert(env.turn:tryRecoverSmartEntry('blocked'), 'shifted targetIx blocked stop must be approved')
        local bg = entry.blockedGap
        assert(bg and bg.startIx == 22 and bg.endIx == 23 and math.abs(bg.x - 10.4) < 1e-5)
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING)
        -- Both [workStartNode..wp 22] (from commitEntry) and [wp 22..wp 22+0.40] (from commitBlockedStart) recorded!
        assert(#env.coverage.gaps == 2, 'shifted corner + blocked strip must record both contiguous strips')
        assert(math.abs(env.coverage.gaps[1].x - 0.0) < 1e-5 and math.abs(env.coverage.gaps[2].x - 10.4) < 1e-5)
        assert(#env.auditGaps == 2)
    end

    -- Preflight, direction-switch & dynamic rig-scaled bounded short-gap suite.
    -- Helper: compute the rear-most X coordinate of a rig pose in our +X work frame.
    local function rigMinX(geometry, pose)
        local minX = math.huge
        for _, box in ipairs(geometry.boxes) do
            local ox, oy, th = pose.x, pose.y, pose.t
            if box.trailer then
                local ct, st = math.cos(pose.t), math.sin(pose.t)
                ox = pose.x + (geometry.hitchZ or 0) * ct - (geometry.hitchX or 0) * st
                oy = pose.y + (geometry.hitchZ or 0) * st + (geometry.hitchX or 0) * ct
                th = pose.tTrailer or pose.t
            end
            local c, s = math.cos(th), math.sin(th)
            for _, lx in ipairs({box.back, box.front}) do
                for _, ly in ipairs({box.right, box.left}) do
                    local wx = ox + lx * c - ly * s
                    if wx < minX then minX = wx end
                end
            end
        end
        return minX
    end

    local function makePreflightBlockedFixture(opts)
        opts = opts or {}
        local width = opts.width or 9
        local frontTool = opts.frontTool == true
        local frontMarker = opts.frontMarker or (frontTool and 4.0 or -5.2)
        local backMarker = opts.backMarker or (frontTool and 2.5 or -18.4)
        local originIx = opts.originIx or 252
        local env = makeBlockedFixture({
            originIx = originIx,
            width = width,
            frontTool = frontTool,
            frontMarker = frontMarker,
            backMarker = backMarker,
            profileFront = opts.profileFront or frontMarker,
            profileBack = opts.profileBack or (frontTool and 2.5 or -10.327),
            cornerX = opts.cornerX,
            workStartX = opts.workStartX,
            incomingCoveredUntil = opts.incomingCoveredUntil or -5.0,
            cropEdge = -500,
            straightEdges = opts.straightEdges or 12,
            edgeLen = opts.edgeLen or 5.1,
            nextCornerAtStep = opts.nextCornerAtStep,
            bendAtStep = opts.bendAtStep,
            connectorAtStep = opts.connectorAtStep,
            patches = opts.patches,
            patchByIx = opts.patchByIx,
            clearGuardHit = true,
            noBlockedSince = true,
        })
        local s, tc, turn, check = env.s, env.tc, env.turn, env.check
        local workStartX = opts.workStartX or (frontTool and 3.0 or 0.0)
        local fullX = workStartX - frontMarker
        local pullX = opts.pullX or (fullX + 26.8)
        local rearExtent = 0
        for _, box in ipairs(check.geometry.boxes) do
            local b = box.back + (box.trailer and (check.geometry.hitchZ or 0) or 0)
            if b < rearExtent then rearExtent = b end
        end
        local swayExtra = (width / 2) * math.sin(CpSmartTurnEntry.swayYaw)
        -- Configure terrain-step (or custom boundary/stationary) wall position from desired excess.
        local wallX = opts.wallX
        if wallX == nil and opts.requiredExcess ~= nil then
            local wantReq = env.liveAllowance + opts.requiredExcess
            wallX = fullX + wantReq - CpSmartTurnEntry.brakeMargin - swayExtra + rearExtent
        end
        local wallKind = opts.wallKind or 'boundary'
        local wallReason = opts.wallReason or 'terrain step'
        local sensorHitFn = opts.sensorHitFn
        function check:checkPose(pose, reserve)
            if sensorHitFn then
                local hit = sensorHitFn(pose, reserve)
                if hit then return false, hit end
            end
            if self.hit and self.hit(pose, reserve) then
                return false, {kind = self.hitKind or 'stationary', reason = self.hitReason or 'obstacle', part = 'tool'}
            end
            if not reserve and wallX ~= nil and rigMinX(self.geometry, pose) < wallX then
                return false, {kind = wallKind, reason = wallReason, part = 'tool', x = wallX, z = 0, field = 41}
            end
            return true
        end
        check.constraints = {vehicleData = {getTowedImplement = function()
            return check.geometry.tool and env.tool or nil
        end}}
        check.pullPose = {
            x = pullX, y = 0, t = 0,
            tTrailer = check.geometry.tool and (opts.pullTrailerRad or 0) or nil,
        }

        -- Wire adjacentStart eligibility (real demand reader + setNodeToWaypoint) so tests
        -- prove bounded short-gap wins for small excess while oversized excess still shifts.
        s.turnNodes = {}
        s.demand.reader = {kind = 'plow'}
        s.isTurnOnFieldActive = yes
        local origMain = s.fieldWorkCourse
        origMain.setNodeToWaypoint = function(_, n, i)
            local wp = origMain:getWaypoint(i)
            if type(n) == 'table' then
                n.x, n.z, n.yaw = wp.x, wp.z, math.pi / 2
            end
        end

        -- Real HeadlandCornerTurnManeuver tracking legs + full PPC switch hooks.
        tc.getDistanceToFieldEdge = function() return 10 end
        turn.turningRadius = 10
        turn.steeringLength = opts.steeringLength ~= nil and opts.steeringLength or (check.geometry.tool and 10.3 or 0)
        turn.states = {
            INITIALIZING = {name = 'INITIALIZING'},
            FINISHING_ROW = {name = 'FINISHING_ROW'},
            TURNING = {name = 'TURNING'},
            ENDING_TURN = {name = 'ENDING_TURN'},
            WAITING_FOR_PATHFINDER = {name = 'WAITING_FOR_PATHFINDER'},
        }
        turn.state = turn.states.ENDING_TURN
        turn.cornerReadyAt = 0
        turn.cornerReversing = false
        turn:prepareSmartEntry()
        local legs = {
            firstReverse = false,
            firstForward = 1,
            lastArc = 1,
            lastForward = 2,
            arcStart = {x = pullX - 6, z = 0},
            pullAhead = {x = pullX, z = 0},
            finish = {x = fullX, z = 0},
            entry = tc.smartEntry,
            reverseOffset = check.geometry.tool and 18.4 or 4.0,
        }
        check.legs = legs
        local maneuver = setmetatable({
            vehicle = env.vehicle,
            vehicleDirectionNode = env.tractorId,
            turningRadius = 10,
            dzMax = -math.huge,
            tractorLegs = legs,
            waypoints = {
                {x = pullX - 6, z = 0, reverse = false},
                {x = pullX, z = 0, reverse = false},
            },
        }, HeadlandCornerTurnManeuver)
        turn.entryManeuver = maneuver
        local initialCourse = maneuver:setEntryShortening(0)
        turn.turnCourse = initialCourse

        local ppcWpIx = legs.lastForward + 1
        local ppcCourse = initialCourse
        local ppcRevInits = 0
        env.turn.ppc = {
            isReversing = function() return env.vehicle.reversing end,
            getCourse = function() return ppcCourse end,
            getCurrentWaypointIx = function() return ppcWpIx end,
            setCourse = function(_, c) ppcCourse = c end,
            initialize = function(_, ix) ppcWpIx = ix end,
            initializeForReversing = function(_, ix)
                ppcWpIx = ix
                ppcRevInits = ppcRevInits + 1
            end,
            getReverserNode = function() return env.tool.rootNode end,
            setNormalLookaheadDistance = noop,
            getGoalPointPosition = function() return pullX, 0, 0 end,
        }
        s.ppc = env.turn.ppc

        env.setWallX = function(v) wallX = v end
        env.getWallX = function() return wallX end
        env.setSensorHitFn = function(fn) sensorHitFn = fn end
        env.setPpcWpIx = function(ix) ppcWpIx = ix end
        env.getPpcRevInits = function() return ppcRevInits end
        env.legs = legs
        env.maneuver = maneuver
        env.fullX = fullX
        env.pullX = pullX
        env.rearExtent = rearExtent
        env.swayExtra = swayExtra
        return env
    end

    -- P1. Dynamic CpSmartTurnEntry.maxBlockedExcess scaling & coverageCap consistency:
    --     strictly monotonic, zero on invalid inputs, and ALWAYS strictly <= planBlockedStart's cap.
    do
        assert(CpSmartTurnEntry.maxBlockedExcess(nil) == 0)
        assert(CpSmartTurnEntry.maxBlockedExcess(0, 5) == 0)
        assert(CpSmartTurnEntry.maxBlockedExcess(-3, 5) == 0)
        assert(CpSmartTurnEntry.maxBlockedExcess(0 / 0, 5) == 0)
        local prev = 0
        for _, cfg in ipairs({
            {w = 2, d = 1.5}, {w = 3, d = 2.0}, {w = 6, d = 4.0},
            {w = 9, d = 0}, {w = 9, d = 13.2}, {w = 12, d = 8.0}, {w = 18, d = 10.0}, {w = 36, d = 4.0},
        }) do
            local cap = CpSmartTurnEntry.maxBlockedExcess(cfg.w, cfg.d)
            local coverageCap = math.min(6.0, math.max(2.5, cfg.w * 0.5))
            assert(cap > 0 and cap <= 3.5 and cap <= coverageCap,
                    string.format('maxBlockedExcess(%.1f, %.1f)=%.3f must be <= min(3.5, %.3f)', cfg.w, cfg.d, cap, coverageCap))
            if cfg.d > 0 then assert(cap >= prev - 1e-9) end
            prev = cap
        end
        local narrow3 = CpSmartTurnEntry.maxBlockedExcess(3, 2.0)
        local wide9 = CpSmartTurnEntry.maxBlockedExcess(9, 13.2)
        assert(narrow3 > 0.8 and narrow3 < 2.0, '3 m tool ceiling should approve +0.8 m and reject +2.0 m')
        assert(wide9 > 1.4 and wide9 < 3.5, '9 m tool ceiling should approve +1.391/+1.4 m and reject +5.0 m')
    end

    -- P2. Corner 252 exact preflight replay (log.txt:6981-6985):
    --     terrain step requiring 6.218 m vs 4.827 m live zero-gap limit (+1.391 m excess
    --     on 9 m ripper) -> CourseTurn:startTurn() approves sharp corner turn with
    --     plannedBlockedExcess (does NOT shift to wp 253 or reject into a 20 m detour!) ->
    --     reverses to actual stop -> tryRecoverSmartEntry('target') strictly re-verifies
    --     alignment + checkPose + rear terrain step + planBlockedStart -> lowers ->
    --     commits exact ~1.39 m uncovered strip ONLY in WAITING_FOR_LOWER!
    do
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 9, frontMarker = -5.2, backMarker = -18.4,
            profileFront = -5.2, profileBack = -10.327,
            requiredExcess = 1.391, wallKind = 'boundary', wallReason = 'terrain step',
        })
        assert(math.abs(env.liveAllowance - 4.827) < 0.002, 'Corner 252 baseline allowance should be 4.827 m')
        -- Exercise real CourseTurn:startTurn() preflight flow!
        local origCheckCtor = CpHeadlandTurnCheck
        CpHeadlandTurnCheck = function() return env.check end
        env.turn.turnContext.isHeadlandCorner = yes
        env.turn.generateCalculatedTurn = function(self)
            env.legs.entry = self.turnContext.smartEntry
            self.turnCourse = {
                isReverseAt = no,
                getNumberOfWaypoints = function() return 2 end,
                getWaypointPosition = function(_, i)
                    local p = env.maneuver.waypoints[i]
                    return p.x, 0, p.z
                end,
            }
            return env.legs
        end
        env.syncRig(env.pullX - 10, 0, 0, 0, 0)
        env.turn:startTurn()
        CpHeadlandTurnCheck = origCheckCtor

        local entry = env.tc.smartEntry
        assert(env.turn.state == env.turn.states.TURNING and not env.turn.replanning,
                'Corner 252 must approve sharp corner turn at preflight without rejecting/detouring')
        assert(entry.targetIx == nil, 'must NOT shift to wp 253 when bounded short-gap applies')
        assert(math.abs(entry.shortening - 6.218) < 0.02, 'selected shortening should match ~6.218 m, got ' .. tostring(entry.shortening))
        assert(entry.plannedBlockedExcess and math.abs(entry.plannedBlockedExcess - 1.391) < 0.02)
        assert(entry.plannedBlockedHit and entry.plannedBlockedHit.reason == 'terrain step')
        assert(#env.coverage.gaps == 0 and #env.auditGaps == 0, 'preflight must NEVER mutate coverage')
        local loggedAccept = false
        for _, line in ipairs(env.infoLogs) do
            if line:find('accepting bounded blocked reverse', 1, true) and line:find('terrain step', 1, true) then
                loggedAccept = true
            end
        end
        assert(loggedAccept, 'preflight must log bounded blocked reverse approval at info level')

        -- Tractor completes forward pull and reverses to actual planned stop (remaining == 0).
        env.turn.state = env.turn.states.ENDING_TURN
        env.turn.turnCourse = env.turn.ppc:getCourse()
        env.setPpcWpIx(env.legs.lastForward + 1)
        env.vehicle.reversing = true
        env.syncRig(env.fullX + entry.shortening, 0.14, 0.6, 0.12, 0.4)
        assert(env.turn:tryRecoverSmartEntry('target'), 'target stop at planned short-gap must be approved')
        assert(entry.stopped == true and entry.plannedBlockedExcess == nil)
        assert(entry.blockedGap and math.abs(entry.blockedGap.excess - 1.391) < 0.02)
        assert(math.abs(entry.blockedGap.length - 1.391) < 0.02)
        assert(entry.blockedGap.startIx == 252 and entry.blockedGap.endIx == 253 and entry.blockedGap.retryIx == 251)
        assert(#env.coverage.gaps == 0 and #env.auditGaps == 0, 'must wait for WAITING_FOR_LOWER to commit strip')

        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING)
        assert(env.getProtectCalls() >= 1 and env.getAllowLowerCalls() >= 1)
        assert(#env.coverage.gaps == 1 and env.coverage.gaps[1].remaining > 0)
        assert(#env.auditGaps == 1 and math.abs(env.auditGaps[1].length - 1.391) < 0.02)
    end

    -- P3. Direction-switch (atSwitch = true via real canContinueCorner):
    --     (a) obstacle stays/appears at switch with +0.8 m excess -> approved from real switch pose;
    --     (b) obstacle disappears before switch -> drops plannedBlockedExcess and takes zero-gap stop!
    do
        -- (a) Obstacle appears at switch (+0.80 m excess)
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 0.80, wallKind = 'boundary', wallReason = 'terrain step',
        })
        env.vehicle.reversing = true
        env.turn.cornerReversing = false
        env.syncRig(env.pullX - 1.5, 0, 0, 0, 0) -- real switch pose slightly behind pullPose
        assert(env.turn:canContinueCorner(), 'switch with +0.8 m excess must be approved from real switch pose')
        local entry = env.tc.smartEntry
        assert(entry.targetIx == nil and entry.plannedBlockedExcess and math.abs(entry.plannedBlockedExcess - 0.80) < 0.02)
        assert(math.abs(entry.shortening - (env.liveAllowance + 0.80)) < 0.02)
        assert(env.getPpcRevInits() >= 1, 'applyEntrySelection(true) must update reversing PPC course')

        -- Also verify stalled-slightly-short (+0.08 m remaining) at runtime still succeeds cleanly.
        env.turn.turnCourse = env.turn.ppc:getCourse()
        env.syncRig(env.fullX + entry.shortening + 0.08, 0.10, 0.3, 0.09, 0.2)
        assert(env.turn:tryRecoverSmartEntry('stalled'), 'small +8 cm brake residual at planned stop must be approved')
        assert(entry.stopped == true and entry.blockedGap and math.abs(entry.blockedGap.excess - 0.88) < 0.03)
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 1)

        -- (b) Preflight approved +1.39 m, then obstacle disappears before switch -> zero-gap wins!
        env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 1.391, wallKind = 'boundary', wallReason = 'terrain step',
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit) and env.turn:applyEntrySelection(false))
        assert(env.tc.smartEntry.plannedBlockedExcess ~= nil and env.tc.smartEntry.shortening > env.liveAllowance + 1.3)
        -- Now clear the obstacle before the direction switch!
        env.setWallX(-500)
        env.vehicle.reversing = true
        env.turn.cornerReversing = false
        env.syncRig(env.pullX, 0, 0, 0, 0)
        assert(env.turn:canContinueCorner(), 'cleared switch must proceed cleanly')
        assert(env.tc.smartEntry.plannedBlockedExcess == nil and env.tc.smartEntry.plannedBlockedHit == nil,
                'cleared switch must drop plannedBlockedExcess')
        assert(env.tc.smartEntry.shortening == 0, 'cleared switch must restore zero-gap shortening')
    end

    -- P4. Zero-gap preference:
    --     (a) When extendExit straightens a skewed trailer into zero-gap, extendExit MUST win over short-gap!
    --     (b) When live entryAllowance grows to cover distance at stop, acceptStoppedEntry wins (zero gap)!
    do
        -- (a) Skewed trailer swings tractor to y=-0.70 m when unextended, hitting a side post
        --     near work start (requiring ~0.6-1.5 m excess <= maxExcess), while extendExit
        --     straightens the trailer so y stays >= -0.43 m and achieves zero-gap!
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            pullX = 14.0, wallX = -500, pullTrailerRad = math.rad(4),
        })
        env.check.hitKind, env.check.hitReason = 'stationary', 'fence post'
        local skewTriggered = false
        env.check.hit = function(pose)
            if pose.y < -0.50 and pose.x < env.fullX + env.liveAllowance - 1.2 then
                skewTriggered = true
                return true
            end
            return false
        end
        assert(not env.check:selectEntry(env.check.pullPose) and skewTriggered)
        local reqExcess = env.tc.smartEntry.required - env.liveAllowance
        assert(reqExcess > 0 and reqExcess <= CpSmartTurnEntry.maxBlockedExcess(9, 13.2),
                'test setup must be within maxBlockedExcess so both extendExit and short-gap are eligible')
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit))
        assert(env.tc.smartEntry.extension ~= nil and env.tc.smartEntry.plannedBlockedExcess == nil,
                'zero-gap extendExit must take priority over bounded short-gap')

        -- (b) Allowance grows before stop -> zero-gap acceptStoppedEntry wins, ZERO blocked gap!
        env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 1.20, wallKind = 'boundary', wallReason = 'terrain step',
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit) and env.turn:applyEntrySelection(false))
        local targetShort = env.tc.smartEntry.shortening
        env.turn.turnCourse = env.turn.ppc:getCourse()
        env.vehicle.reversing = true
        env.syncRig(env.fullX + targetShort, 0.10, 0.3, 0.08, 0.2)
        -- Simulate live allowance growing above targetShort before stop.
        env.coverage.getSafeStartShortening = function() return targetShort + 0.5 end
        assert(env.turn:tryRecoverSmartEntry('target'))
        assert(env.tc.smartEntry.stopped == true and env.tc.smartEntry.blockedGap == nil and
                env.tc.smartEntry.plannedBlockedExcess == nil, 'zero-gap stop must win when allowance covers pose')
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 0 and #env.auditGaps == 0)
    end

    -- P5. Dynamic width scaling:
    --     Narrow 3 m tool accepts +0.8 m and rejects +2.0 m (shifting to adjacentStart wp 253);
    --     9 m tool accepts +1.4 m and rejects +5.0 m (shifting to adjacentStart wp 253).
    do
        -- Narrow 3 m tool: +0.8 m approved in place
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 3, frontTool = false, cornerX = 1.5,
            frontMarker = -3.0, backMarker = -5.0,
            profileFront = -3.0, profileBack = -5.0,
            requiredExcess = 0.80,
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        local ok3a = env.turn:tryAlternateExit(env.check.lastEntryHit)
        assert(ok3a)
        assert(env.tc.smartEntry.targetIx == nil and env.tc.smartEntry.plannedBlockedExcess ~= nil,
                '3 m tool must accept +0.8 m bounded short-gap')

        -- Narrow 3 m tool: +2.0 m exceeds narrow ceiling -> must NOT approve short-gap; shifts to adjacentStart wp 253!
        env = makePreflightBlockedFixture({
            originIx = 252, width = 3, frontTool = false, cornerX = 1.5,
            frontMarker = -3.0, backMarker = -5.0,
            profileFront = -3.0, profileBack = -5.0,
            requiredExcess = 2.0, edgeLen = 4.0,
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        local ok3b = env.turn:tryAlternateExit(env.check.lastEntryHit)
        assert(ok3b)
        assert(env.tc.smartEntry.targetIx == 253 and env.tc.smartEntry.plannedBlockedExcess == nil,
                '3 m tool must reject +2.0 m short-gap and shift to adjacentStart wp 253')

        -- Wide 9 m tool: +1.4 m approved in place
        env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 1.40,
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit))
        assert(env.tc.smartEntry.targetIx == nil and env.tc.smartEntry.plannedBlockedExcess ~= nil,
                '9 m tool must accept +1.4 m bounded short-gap')

        -- Wide 9 m tool: +5.0 m exceeds wide ceiling -> shifts to adjacentStart wp 253!
        env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 5.0,
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit))
        assert(env.tc.smartEntry.targetIx == 253 and env.tc.smartEntry.plannedBlockedExcess == nil,
                '9 m tool must reject +5.0 m short-gap and shift to adjacentStart wp 253')
    end

    -- P6. Stationary obstacle & moving obstacle inside physical-obstacle sensor reserve:
    --     (a) Moving obstacle in sensor reserve behind terrain step -> strictly REJECTED!
    --     (b) Stationary fence post in sensor reserve within maxExcess -> selected respects 2.2 m
    --         obstacleMargin and runtime target stop re-verifies cleanly!
    do
        -- (a) Moving obstacle in 2.2 m sensor reserve behind terrain step
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 1.391,
        })
        env.setSensorHitFn(function(pose, reserve)
            if reserve and pose.x < env.fullX + env.liveAllowance + 1.391 - 1.0 then
                return {kind = 'moving', reason = 'traffic', part = 'tool'}
            end
        end)
        assert(not env.check:selectEntry(env.check.pullPose))
        local ok, blocker = env.turn:tryAlternateExit(env.check.lastEntryHit)
        assert(not ok and blocker and blocker.kind == 'moving',
                'moving obstacle in sensor reserve must strictly veto short-gap and adjacentStart')
        assert(env.tc.smartEntry.plannedBlockedExcess == nil and env.tc.smartEntry.targetIx == nil)

        -- (b) Stationary fence post requiring 6.50 m (+1.673 m <= maxExcess) behind terrain step (6.218 m)
        env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 1.391,
        })
        local postPoseX = env.fullX + env.liveAllowance + 1.673 - CpSmartTurnEntry.obstacleMargin
        env.setSensorHitFn(function(pose)
            if pose.x < postPoseX then
                return {kind = 'stationary', reason = 'fence post', part = 'tool'}
            end
        end)
        assert(not env.check:selectEntry(env.check.pullPose))
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit) and env.turn:applyEntrySelection(false))
        assert(math.abs(env.tc.smartEntry.shortening - (env.liveAllowance + 1.673)) < 0.03,
                'selected stop must include 2.2 m obstacleMargin for stationary post in sensor reserve')
        env.turn.turnCourse = env.turn.ppc:getCourse()
        env.vehicle.reversing = true
        env.syncRig(env.fullX + env.tc.smartEntry.shortening, 0.08, 0.3, 0.07, 0.2)
        assert(env.turn:tryRecoverSmartEntry('target'), 'runtime stop must re-verify stationary obstacle in sensor reserve')
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 1)
    end

    -- P7. Hard safety rejections at preflight:
    --     moving hit, unknown hit, near next headland corner / bend / connector,
    --     callback turn, active makeup plan, large xOffset, selective patch end.
    for _, bad in ipairs({
        {name = 'moving hit', opts = {requiredExcess = 1.0, wallKind = 'moving', wallReason = 'traffic'}},
        {name = 'unknown hit', opts = {requiredExcess = 1.0, wallKind = 'unknown', wallReason = 'unavailable'}},
        {name = 'near next headland corner', opts = {requiredExcess = 1.0, straightEdges = 2, nextCornerAtStep = 1}},
        {name = 'near outgoing bend', opts = {requiredExcess = 1.0, straightEdges = 2, bendAtStep = 1}},
        {name = 'near connector', opts = {requiredExcess = 1.0, straightEdges = 2, connectorAtStep = 1}},
        {name = 'past selective patch end', opts = {
            profileBack = -14.079, requiredExcess = 1.0, edgeLen = 3.0,
            patches = {{firstIx = 252, lastIx = 253}},
            patchByIx = {[252] = {firstIx = 252, lastIx = 253}},
        }},
    }) do
        local env = makePreflightBlockedFixture(bad.opts)
        assert(not env.check:selectEntry(env.check.pullPose))
        local ok = env.turn:tryPlanBlockedEntry(env.check.lastEntryHit, false)
        assert(not ok, 'preflight short-gap must reject ' .. bad.name)
        assert(env.tc.smartEntry.plannedBlockedExcess == nil and #env.coverage.gaps == 0)
    end
    for _, mutate in ipairs({
        {name = 'callback turn', fn = function(env) env.turn.callbackFunction = noop end},
        {name = 'active makeup plan', fn = function(env) env.s.recovery.plan = {} end},
        {name = 'large xOffset', fn = function(env) env.turn.workStartHandler.xOffset = 0.35 end},
        {name = 'alignment disabled', fn = function(env) env.turn.workStartHandler.requireAlignment = false end},
        {name = 'movingContact guard', fn = function(env) env.guard.movingUntil = g_time + 2000 end},
    }) do
        local env = makePreflightBlockedFixture({requiredExcess = 1.0})
        assert(not env.check:selectEntry(env.check.pullPose))
        mutate.fn(env)
        assert(not env.turn:tryPlanBlockedEntry(env.check.lastEntryHit, false),
                'preflight short-gap must reject ' .. mutate.name)
        assert(env.tc.smartEntry.plannedBlockedExcess == nil)
    end

    -- P8. Hard safety rejections at runtime planned stop (zero false gaps!):
    --     misaligned stop (0.22 m / 3.5 deg), checkPose == false, cleared rear space,
    --     premature open-space stop (0.6 m early), moving contact at stop.
    for _, badStop in ipairs({
        {name = 'tractor lateral 0.22 m', setup = function(env, d) env.syncRig(env.fullX + d, 0.22, 0.2, 0.10, 0.2) end},
        {name = 'tool lateral 0.22 m', setup = function(env, d) env.syncRig(env.fullX + d, 0.10, 0.2, 0.22, 0.2) end},
        {name = 'tractor yaw 3.5 deg', setup = function(env, d) env.syncRig(env.fullX + d, 0.10, 3.5, 0.10, 0.2) end},
        {name = 'tool yaw 3.5 deg', setup = function(env, d) env.syncRig(env.fullX + d, 0.10, 0.2, 0.10, 3.5) end},
        {name = 'checkPose blocked at stop', setup = function(env, d)
            env.syncRig(env.fullX + d, 0.10, 0.2, 0.10, 0.2)
            env.setWallX(env.fullX + d + env.rearExtent + 0.10)
        end},
        {name = 'cleared rear space at stop', setup = function(env, d)
            env.syncRig(env.fullX + d, 0.10, 0.2, 0.10, 0.2)
            env.setWallX(-500)
        end},
        {name = 'premature stop 0.6 m ahead in open space', setup = function(env, d)
            env.syncRig(env.fullX + d + 0.60, 0.10, 0.2, 0.10, 0.2)
        end, reason = 'stalled'},
        {name = 'moving contact at stop', setup = function(env, d)
            env.syncRig(env.fullX + d, 0.10, 0.2, 0.10, 0.2)
            env.guard.hit = {kind = 'moving', reason = 'traffic'}
        end},
    }) do
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 9, profileBack = -10.327,
            requiredExcess = 1.391,
        })
        assert(not env.check:selectEntry(env.check.pullPose))
        assert(env.turn:tryAlternateExit(env.check.lastEntryHit) and env.turn:applyEntrySelection(false))
        env.turn.turnCourse = env.turn.ppc:getCourse()
        env.vehicle.reversing = true
        local d = env.tc.smartEntry.shortening
        badStop.setup(env, d)
        assert(not env.turn:tryRecoverSmartEntry(badStop.reason or 'target'),
                'planned blocked runtime stop must reject ' .. badStop.name)
        assert(not env.tc.smartEntry.stopped and env.tc.smartEntry.blockedGap == nil and
                #env.coverage.gaps == 0 and #env.auditGaps == 0,
                'rejected runtime stop must leave zero false gaps for ' .. badStop.name)
    end

    -- P9. Front-mounted 6 m implement end-to-end preflight -> target stop -> WAITING_FOR_LOWER:
    --     confirms generality across front-mounted (positive markers, non-towed) rigs as well.
    do
        local env = makePreflightBlockedFixture({
            originIx = 252, width = 6, frontTool = true,
            frontMarker = 4.0, backMarker = 2.5, profileFront = 4.0, profileBack = 2.5,
            cornerX = 0.0, workStartX = 6.0, edgeLen = 2.5, straightEdges = 14,
            requiredExcess = 0.90, wallKind = 'boundary', wallReason = 'terrain step',
        })
        assert(math.abs(env.liveAllowance - 1.20) < 0.01)
        assert(not env.check:selectEntry(env.check.pullPose))
        local okFront = env.turn:tryAlternateExit(env.check.lastEntryHit)
        assert(okFront and env.turn:applyEntrySelection(false), 'front-mounted 6 m rig must approve +0.90 m preflight short-gap')
        local entry = env.tc.smartEntry
        assert(entry.targetIx == nil and entry.plannedBlockedExcess and math.abs(entry.plannedBlockedExcess - 0.90) < 0.03)
        env.turn.turnCourse = env.turn.ppc:getCourse()
        env.vehicle.reversing = true
        env.syncRig(env.fullX + entry.shortening, 0.08, 0.4, 0.08, 0.4)
        assert(env.turn:tryRecoverSmartEntry('target'), 'front-mounted planned stop must pass runtime re-verification')
        assert(entry.blockedGap and entry.blockedGap.startIx == 254 and entry.blockedGap.endIx == 255)
        env.completeTurnAndWaitForLower()
        assert(env.s.state == env.s.states.WORKING and #env.coverage.gaps == 1 and #env.auditGaps == 1)
        assert(math.abs(env.auditGaps[1].length - 0.90) < 0.03)
    end

    -- Restore globals cleanly.
    getWorldTranslation = origGetWorldTranslation
    worldToLocal = origWorldToLocal
    localToLocal = origLocalToLocal
    localDirectionToLocal = origLocalDirectionToLocal
    PathfinderUtil.getNodePositionAndDirection = origPathfinderNodePos
    AIUtil.isStopped = origIsStopped
end

print('fieldwork_entry OK')
