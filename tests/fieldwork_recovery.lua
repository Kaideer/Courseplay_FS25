-- Run with Lua 5.1 from the repository root. Use the real recovery, turn,
-- segment sweep and pathfinder dispatch. Replace engine nodes, terrain,
-- overlap queries and the pathfinder result with deterministic fixtures.
local function noop() end
local function yes() return true end
local function no() return false end
local function node(x) return {x=x, z=0} end
local function setting(value) return {getValue=function() return value end} end
local count = 0
local function test(name, run)
    local ok, reason = pcall(run)
    assert(ok, name .. ' ' .. tostring(reason))
    count = count + 1
end

dofile('scripts/CpObject.lua')
CpDebug, CpUtil, Markers = {}, {debugVehicle=noop, infoVehicle=noop}, {refreshMarkerNodes=noop}
VariableWorkWidth, AIDriveStrategyFieldCourse, Utils = {}, {}, {overwrittenFunction=noop}
CpMathUtil = {isSameDirection=function(a,b) return not a.skewed and not b.skewed end,
    getDeltaAngle=function(a,b) return math.atan2(math.sin(b-a),math.cos(b-a)) end,
    angleFromGame=function(angle) return angle-math.pi/2 end}
CpVehicleSettings = {isSmartLower=no, getTurnBoundaryMode=function() return 'smart' end}
AIUtil = {
    canBackAtHeadland=function(v) return not v.noReverse end, isStopped=function(v) return not v.rolling end,
    getSteeringParameters=function() return true, 10.3 end, hasChainedAttachments=no,
    getTurningRadius=function(v) return v.radius end
}
function getWorldTranslation(n) return n.x, 0, n.z end
function localToLocal(a,b) return 0, 0, a.x-b.x end
function localToWorld(n,_,y,d) return n.x+d, y, n.z end
Course = {createFromNode=function(v, rear, _, _, dz, step, reverse)
    assert(rear == v.rear and reverse and step == -1 and dz < 0)
    return {distance=-dz, isLastWaypointIx=yes}
end}
CpFieldWorkCoverage = function()
    return {pendingCount=function(self) return self.pending or 0 end,
        interrupt=function(self, ix, from, _, start) self.ix, self.from, self.pending, self.start = ix,from,1,start end}
end
WorkEndHandler, WorkStartHandler = noop, noop
AIMessageCpBoundaryUnsafe = {new=function() return 'unsafe' end}
AIMessageCpWorkIncomplete = {new=function() return 'incomplete' end}
AIMessageCpErrorNoPathFound = {new=function() return 'no path' end}
PathfinderContext = function()
    local function chain(self) return self end
    return {allowReverse=function(self,reverse) assert(not reverse) return self end,
        mustBeAccurate=chain, ignoreFruit=chain, offFieldPenalty=chain,
        boundaryGuard=function(self,guard) self.guard=guard return self end}
end
CpFieldBoundaryGuard = yes
PathfinderUtil = {startPathfindingFromVehicleToNode=function(_, _, _, ctx)
    assert(ctx.guard)
    return nil, {done=true, maxDistance=2.4, goalNodeInvalid=false, trailerCollisionsOnly=false}
end}

dofile('scripts/courseGenerator/CpDemandPlanner.lua')
dofile('scripts/ai/PathfinderController.lua')
dofile('scripts/ai/PurePursuitController.lua')
dofile('scripts/ai/ProximityController.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
function CpRigSweep:init(v, stay)
    assert(stay)
    self.vehicle, self.available, self.samples = v, not v.missing, 0
    self.geometry = {tool=true, hitchX=0, hitchZ=-2.6, axleLength=10.3, reach=18.4, turnRadius=v.radius,
        boxes={{trailer=true,front=-1,back=-15.8,left=4.5,right=-4.5}}}
end
function CpRigSweep:reset() self.samples=0 end
function CpRigSweep:currentPose()
    return {x=self.vehicle.tractor.x,y=0,t=0,tTrailer=self.vehicle.hitch or 0}
end
function CpRigSweep:checkPose(p)
    local v = self.vehicle
    local d = p.x-v.tractor.x
    if v.wingPole and not CpRigSweep.corners(self.geometry,p,function(x,y)
        return not (math.abs(x+21)<0.45 and math.abs(y-v.wingPole)<0.25)
    end) then return false, {kind='stationary',part='wing'} end
    if v.front and d >= v.front then return false, {kind=v.frontType or 'stationary',part='tractor'} end
    if v.back and d <= -v.back then return false, {kind=v.backType or 'stationary',part='wing'} end
    return true
end
dofile('scripts/ai/util/CpFieldMotionGuard.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
dofile('scripts/ai/turns/HeadlandTurnCheck.lua')
dofile('scripts/ai/turns/AITurn.lua')
dofile('scripts/ai/strategies/CpFieldWorkRecovery.lua')
dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')

-- Small, collinear test legs distinguish first reverse, curve, pull and
-- final reverse without depending on a particular map's polygon detector.
local function maneuver(origin)
    origin=origin or 0
    local course = {getWaypointPosition=function(_,i) return origin+i,0,0 end,
        isReverseAt=no, getNumberOfWaypoints=function() return 3 end}
    local legs = {firstReverse=true, arcStart=node(origin-2), firstForward=1, lastArc=2,
        lastForward=3, pullAhead=node(origin+4), finish=node(origin-4)}
    return course, legs
end
function CourseTurn:generateCalculatedTurn()
    local course, legs = maneuver(self.vehicle.tractor.x)
    self.turnCourse = course
    self.vehicle.generated = (self.vehicle.generated or 0)+1
    self.vehicle.plannedAt = self.vehicle.tractor.x
    return legs
end
local function make()
    g_time=0
    local v = {radius=10, tractor=node(0), rear=node(-18.4),
        getAIDirectionNode=function(self) return self.tractor end,
        getCpSettings=function(self) return self.settings end,
        stopCurrentAIJob=function(self,m) self.stopped=m end}
    v.settings={loopTurnsOnHeadland=setting(false),turnOnField=setting(true),avoidFruit=setting(true)}
    local tc = {turnStartWpIx=19,turnEndWpIx=34,directionChangeDeg=80,workStartNode=node(0),
        workEndNode=node(-11.71), turnEndWpNode={node=node(-8)},
        turnEndWp={getBoundaryId=no,isHeadlandTurn=yes}, isHeadlandCorner=yes,
        getDistanceToFieldEdge=function() return 3 end}
    local main={getMultiTools=function() return 1 end, getCurrentWaypointIx=function() return 19 end}
    local ppc={getReverserNode=function() return v.rear end, setShortLookaheadDistance=noop,
        setCourse=function(self,c) self.active=c end, initialize=noop, isReversing=no,
        registerListeners=PurePursuitController.registerListeners,
        restorePreviouslyRegisteredListeners=PurePursuitController.restorePreviouslyRegisteredListeners,
        getGoalPointPosition=noop}
    local states=AIDriveStrategyFieldWorkCourse.myStates
    states.WAITING_FOR_PATHFINDER={}
    local s=setmetatable({vehicle=v, settings=v.settings, turnContext=tc, ppc=ppc,
        states=states, state=states.TURNING, fieldWorkCourse=main, course=main, turningRadius=10, workWidth=9,
        alignmentAttempts=0, frontMarkerDistance=-5.2, backMarkerDistance=-18.4, pathfinderController=PathfinderController(v,10),
        inspectCornerEntry=function() return {onLine=false} end,
        proximityController=setmetatable({},ProximityController),
        debug=noop, info=noop, setMaxSpeed=function(self,speed) self.speed=speed end,
        raiseImplements=noop, getLoweringDurationMs=function() return 300 end,
        getFrontAndBackMarkers=function() return -5.2,-18.4 end, resetApproachOffset=noop,
        startCourse=function(self,c) self.course=c end, isBeingHeld=no, updateAIWorkStart=yes,
        updateLowFrequencyImplementControllers=noop, workStartTimedOut=no,
        getWorkStartApproachOffset=function() return -10 end, limitWorkStartApproach=function() return -9 end,
        fieldArcs={cornerPlan=function() return {lift=2,shortening=0,interrupted=false} end}},
        AIDriveStrategyFieldWorkCourse)
    s.recovery=CpFieldWorkRecovery(s)
    ppc:registerListeners(s,'onWaypointPassed','onWaypointChange')
    ppc.getCourse=function() return s.course end
    s.aiTurn=CourseTurn(v,s,ppc,s.proximityController,tc,main,9)
    return s,v,s.recovery,tc
end
local function advance(s)
    assert(s.state == s.states.RECOVERY_HOLD)
    g_time=s.recovery.readyAt
    s:getDriveData(16)
end

for _,sample in ipairs({
        {back=1,stage='first reverse'}, {front=1,stage='arc'}, {front=2.5,stage='pull ahead'},
        {front=3.5,stage='pull ahead'}, {back=3,stage='entry reverse'}}) do
    test('rejected ' .. sample.stage,function()
        local _,v=make()
        v.front,v.back=sample.front,sample.back
        local clear,stage,hit=CpHeadlandTurnCheck(v,true):canFollow(maneuver())
        assert(not clear and stage == sample.stage and hit.kind == 'stationary')
    end)
end
test('missing course',function()
    local _,v=make()
    local ok,stage,hit=CpHeadlandTurnCheck(v,true):canFollow(nil)
    assert(not ok and stage == 'generation' and hit.reason)
end)
test('smart entry returns the actual blocking part',function()
    local _,v=make()
    v.back=3
    local course,legs=maneuver()
    legs.entry={full=node(-4),yaw=math.pi/2,maximum=0}
    local ok,stage,hit=CpHeadlandTurnCheck(v,true):canFollow(course,legs)
    assert(not ok and stage=='entry reverse' and hit.part=='wing')
end)
test('complete maneuver fits',function()
    local s,v=make()
    assert(s.turnContext.cpCornerPlan.lift==2)
    s.aiTurn:startTurn()
    assert(s.state==s.states.TURNING and s.ppc.active and v.generated==1)
end)
test('preflight rejection, braking, independent retreat and replan',function()
    local s,v,r,tc=make()
    v.front,v.rolling=1,true
    s.aiTurn:startTurn()
    assert(s.state==s.states.RECOVERY_HOLD and s.speed==0 and not s.aiTurn)
    assert(s.ppc.waypointListener==s and not s.proximityController.onBlockingObjectObject)
    advance(s)
    assert(s.state==s.states.RECOVERY_HOLD and not tc.retreatAttempted)
    v.rolling=false
    advance(s)
    assert(s.state==s.states.RECOVERY_BACKING and tc.retreatAttempted)
    assert(s.course.distance>15 and s.course.distance<16 and r.rejoin.origin==34)
    v.tractor.x,v.front=-s.course.distance,nil
    s:onWaypointPassed(1,s.course)
    advance(s)
    assert(s.state==s.states.TURNING and s.course==r.main and v.generated==2 and v.plannedAt < -15)
    assert(s.ppc.waypointListener==s.aiTurn and s.proximityController.onBlockingObjectObject==s.aiTurn)
    assert(s.turnContext==tc and not r.rejoin.pending and not r.coverage.ix)
end)
test('replaced turn cannot reclaim listeners, delete releases current turn',function()
    local s,v,r=make()
    local previous=s.aiTurn
    v.front=1
    previous:startTurn()
    advance(s)
    v.front=nil
    s:onWaypointPassed(1,s.course)
    advance(s)
    previous:requestWorkStartRealignment()
    assert(s.state==s.states.TURNING and s.aiTurn~=previous and s.ppc.waypointListener==s.aiTurn)
    r:delete()
    assert(s.ppc.waypointListener==s and not s.proximityController.onBlockingObjectObject)
end)
test('a second rejection cannot repeat the retreat',function()
    local s,v,_,tc=make()
    v.front=1
    s.aiTurn:startTurn()
    advance(s)
    s:onWaypointPassed(1,s.course)
    advance(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and tc.forwardOnlyRecovery and v.generated==2)
    s:planWorkStartApproach()
    assert(s.state==s.states.RECOVERY_HOLD)
    advance(s)
    assert(v.stopped=='unsafe')
end)
for name,setup in pairs({
        ['no reverse permission']=function(v) v.noReverse=true end,
        ['tractor rolling']=function(v) v.rolling=true end,
        ['tool reference skew']=function(v) v.rear.skewed=true end,
        ['missing tool node']=function(v) v.rear=nil end,
        ['no geometry']=function(v) v.missing=true end,
        ['actual hitch angle']=function(v) v.hitch=math.rad(8) end,
        ['field boundary']=function(v) v.back,v.backType=3,'boundary' end,
        ['left wing pole']=function(v) v.wingPole=4.5 end,
        ['right wing pole']=function(v) v.wingPole=-4.5 end,
        ['unknown surface']=function(v) v.back,v.backType=6,'unknown' end,
        ['moving behind']=function(v) v.back,v.backType=7,'moving' end,
        ['moving ahead']=function(v) v.front,v.frontType=2,'moving' end}) do
    test(name,function()
        local s,v,r=make()
        setup(v)
        assert(not r:backAway() and s.course==r.main)
    end)
end
test('shorten before rear boundary',function()
    local s,v,r=make()
    v.back,v.backType=7,'boundary'
    assert(r:backAway() and s.course.distance>=2 and s.course.distance<=4.5)
end)
test('no retreat past a close tangent',function()
    local s,v,r,tc=make()
    tc.directionChangeDeg,tc.turnEndWpNode.node.x=20,-0.2
    v.front=1
    s.aiTurn:startTurn()
    advance(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and s.course==r.main)
    assert(not tc.retreatAttempted and not tc.retreatBlocked)
    s:planWorkStartApproach()
    assert(r.action=='retryApproach' and r.mayBack)
    advance(s)
    assert(s.state==s.states.RECOVERY_BACKING and tc.retreatAttempted and s.course.distance==7)
end)
test('new contact during retreat',function()
    local s,v,r,tc=make()
    v.front=1
    s.aiTurn:startTurn()
    advance(s)
    v.back=1
    r:monitor(false)
    assert(s.state==s.states.RECOVERY_BACKING and s.speed==0 and r.guard.blockedSince)
    g_time=g_time+1800
    r:monitor(false)
    advance(s)
    assert(tc.forwardOnlyRecovery and s.state==s.states.STOPPING_TO_REALIGN and v.generated==1)
end)
test('moving obstacle clears',function()
    local s,v,_,tc=make()
    v.front,v.frontType=1,'moving'
    s.aiTurn:startTurn()
    assert(s.recovery.readyAt>=3000)
    v.front=nil
    advance(s)
    assert(v.generated==2 and not tc.retreatAttempted and s.state==s.states.TURNING)
end)
test('rear traffic never clears',function()
    local s,v,_,tc=make()
    v.front,v.back,v.backType=1,3,'moving'
    s.aiTurn:startTurn()
    for _=1,7 do advance(s) end
    assert(v.stopped=='unsafe' and not tc.retreatAttempted and g_time>=15000)
end)
local function search(s)
    s.aiTurn:requestWorkStartRealignment()
    s:planWorkStartApproach()
end
test('blocked search start has separate checked retreat',function()
    local s,v,r,tc=make()
    v.front=1
    search(s)
    assert(r.action=='retryApproach' and not s.pathfinderController.callbackObject)
    advance(s)
    assert(s.state==s.states.RECOVERY_BACKING and s.course.distance==7)
    s:onWaypointPassed(1,s.course)
    advance(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and tc.forwardOnlyRecovery and s.course==r.main)
    assert(s.alignmentAttempts==1 and r.rejoin.origin==34 and tc.retreatAttempted)
end)
test('short search alone does not initiate retreat',function()
    local s,_,_,tc=make()
    search(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and s.alignmentAttempts==2 and not tc.retreatAttempted)
    assert(not s.pathfinderController.callbackObject and not s.pathfinderController.currentContext)
end)
test('an older suspended search cannot replace or cancel a new one',function()
    local s,v,r=make()
    local controller=s.pathfinderController
    local function suspend(self,ctx)
        self.currentContext=ctx
        self.pathfinder={isActive=yes}
    end
    controller.findPathToNode=suspend
    search(s)
    local done,blocked,first=controller.callbackSuccessFunction,controller.callbackObstacleAtStartFunction,controller.currentContext
    r:cancelSearch()
    assert(not controller.pathfinder and not controller.callbackObject)
    s:planWorkStartApproach()
    local nextContext=controller.currentContext
    v.front=1
    blocked(s,controller,first,2.4,false)
    done(s,controller,false)
    assert(first~=nextContext and controller.currentContext==nextContext and controller:isActive())
    assert(s.state==s.states.WAITING_FOR_PATHFINDER and s.alignmentAttempts==1)
    r:delete()
    assert(not controller.pathfinder and not controller.callbackObstacleAtStartFunction)
end)
test('success releases the search listener before driving',function()
    local s=make()
    local controller=s.pathfinderController
    controller.findPathToNode=function(self,ctx) self.currentContext=ctx end
    search(s)
    s.clearRecoveryApproach=yes
    s.startCourseToWorkStart=function(self,course)
        assert(not controller.callbackSuccessFunction and not controller.currentContext)
        self.accepted=course
    end
    controller:callCallback(controller.callbackSuccessFunction,true,'approach')
    assert(s.accepted=='approach')
end)
test('forward hazard clears during braking',function()
    local s,v,r,tc=make()
    v.front=1
    search(s)
    v.front=nil
    advance(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and s.course==r.main and not v.stopped)
    assert(not tc.retreatAttempted and not tc.retreatBlocked)
    v.front=1
    s:planWorkStartApproach()
    advance(s)
    assert(tc.retreatAttempted and s.state==s.states.RECOVERY_BACKING)
end)
test('moving obstruction on initial search',function()
    local s,v,r,tc=make()
    v.front,v.frontType=1,'moving'
    search(s)
    assert(r.readyAt>=3000 and not r.mayBack)
    v.front=nil
    advance(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and not tc.retreatAttempted)
end)
test('stale obstacle callback',function()
    local s,v=make()
    v.front=1
    s.aiTurn:requestWorkStartRealignment()
    s:onCornerApproachBlocked(s.pathfinderController,nil,2.4,false)
    assert(s.state==s.states.STOPPING_TO_REALIGN and s.alignmentAttempts==1)
end)
test('trailer-only search failure',function()
    local s,v,r=make()
    r:rememberReentry(s.aiTurn)
    s.state=s.states.WAITING_FOR_PATHFINDER
    v.front=1
    assert(not r:onBlockedApproachStart(2.4,true))
end)
test('shifted entry keeps budget and does not count as work',function()
    local s,v,r,tc=make()
    r:rememberReentry(s.aiTurn)
    r.rejoin.ix,r.rejoin.pending,tc.retreatAttempted=35,true,true
    s.state=s.states.WAITING_FOR_PATHFINDER
    v.front=1
    assert(r:onBlockedApproachStart(2.4,false) and r.action=='failed' and not r.coverage.ix)
    advance(s)
    assert(v.stopped=='unsafe' and not r.coverage.ix)
end)
test('commit skipped interval only on accepted approach',function()
    local s,_,r=make()
    r:rememberReentry(s.aiTurn)
    r.rejoin.ix,r.rejoin.pending=35,true
    r:commitEntry(36)
    assert(not r.coverage.ix)
    r:commitEntry(35)
    assert(r.coverage.ix==35 and r.coverage.from==34 and not r.rejoin.pending)
end)
test('unknown contact data is not a safe reversal',function()
    local s=make()
    local moving=CpSmartTurnEntry.movingContact
    assert(moving(nil) and moving({}) and moving({recovery={guard={}}}))
    assert(moving({recovery={},proximityController={}}) and not moving(s))
    s.proximityController.lastContact={vehicle={}}
    assert(moving(s))
    s.proximityController.lastContact.time=0
    assert(moving(s))
    s.proximityController.lastContact.vehicle.lastSpeedReal=0
    assert(not moving(s))
    s.proximityController.lastContact.vehicle.lastSpeedReal=0.005
    assert(moving(s))
    g_time=600
    assert(not moving(s))
    s.recovery.guard.hit={kind='unknown'}
    assert(moving(s))
end)
for _,kind in ipairs({'stationary','boundary'}) do
    test(kind..' at end of exit reverse does not back down incoming leg',function()
        local s,v,r,tc=make()
        v.back,v.backType=3,kind
        s.aiTurn:startTurn()
        assert(s.state==s.states.STOPPING_TO_REALIGN and tc.forwardOnlyRecovery)
        assert(r.rejoin.corner==tc and not tc.retreatAttempted and not r.mayBack and v.generated==1)
    end)
    test(kind..' reports required shortening without granting coverage',function()
        local _,v=make()
        v.back,v.backType=3,kind
        local sweep=CpRigSweep(v,true)
        local pose={x=4,y=0,t=0,tTrailer=0}
        local shift,hit,required=CpSmartTurnEntry.select(sweep,pose,node(-4),math.pi/2,0)
        assert(not shift and hit.kind==kind)
        local margin=kind=='boundary' and CpSmartTurnEntry.brakeMargin or CpSmartTurnEntry.obstacleMargin
        assert(math.abs(required-(1+margin))<0.01)
    end)
end
test('unavailable rear is different from an executed retreat',function()
    local s,v,_,tc=make()
    v.front,v.back=1,1
    s.aiTurn:startTurn()
    advance(s)
    assert(not tc.retreatAttempted and tc.retreatBlocked and s.state==s.states.STOPPING_TO_REALIGN)
    s:planWorkStartApproach()
    advance(s)
    assert(v.stopped=='unsafe' and not tc.retreatAttempted)
end)
test('repeated cleared contacts are bounded',function()
    local s,v,_,tc=make()
    s.aiTurn:requestWorkStartRealignment()
    for _=1,3 do
        v.front=1
        s:planWorkStartApproach()
        v.front=nil
        advance(s)
    end
    assert(not tc.retreatAttempted and v.stopped=='unsafe')
end)
local function withEntries()
    local s,v,r,tc=make()
    tc.backMarkerDistance=-18.4
    local course,points=r.main,{}
    for ix=34,48 do
        points[ix]={x=(ix-34)*5,z=0,dx=1,dz=0,angle=90,isOnConnectingPath=no,
            isHeadlandTransition=no,isRowStart=no,isRowEnd=no,
            attributes={getHeadlandPassNumber=yes,getRowNumber=noop}}
    end
    function course:getWaypoint(i) return points[i] end
    function course:getDistanceBetweenWaypoints(i,j) return (j-i)*5 end
    function course:getNumberOfWaypoints() return 48 end
    function course:setNodeToWaypoint(n,i) n.x=points[i].x end
    course.isTurnStartAtIx,course.isHeadlandTurnAtIx,course.shouldUsePathfinderToNextWaypoint=no,no,no
    s.turnNodes={entryCheck=node(0)}
    s.scoreCornerEntry=function(_,record,n,i,d)
        assert(record.origin==34 and n.x==d)
        return math.abs(d-35)
    end
    s.limitWorkStartApproach=function() error('ranked entry cannot repeat the legacy clearance gate') end
    s.requestWorkStartRealignment=function(self,_,ix)
        self.turnContext={turnEndWpIx=ix}
        self.state=self.states.STOPPING_TO_REALIGN
    end
    r:rememberReentry(s.aiTurn)
    return s,v,r,tc,points
end
test('dynamic entry can use a longer straight but not a remote waypoint',function()
    local s,_,r=withEntries()
    local ix,d=r:nearestEntry(r.rejoin)
    assert(ix==41 and d==35 and not r:shiftEntry(r.rejoin,45,'remote'))
    s.scoreCornerEntry=function() return nil end
    assert(not r:nearestEntry(r.rejoin))
end)
test('scored alternative still respects turns, connecting paths and demand patches',function()
    local s,_,r,_,points=withEntries()
    points[38].isOnConnectingPath=yes
    assert(r:nearestEntry(r.rejoin)==36)
    points[38].isOnConnectingPath=no
    points[38].attributes.isIslandBypass=yes
    assert(r:nearestEntry(r.rejoin)==36)
    points[38].attributes.isIslandBypass=no
    s.fieldWorkCourse.isTurnStartAtIx=function(_,i) return i==38 end
    assert(r:nearestEntry(r.rejoin)==37)
    s.demand={patchByIx={[34]=1,[35]=1,[36]=2}}
    assert(r:nearestEntry(r.rejoin)==35)
end)
test('unconfirmed longer selection does not skip the closer work',function()
    local s,_,r,tc=withEntries()
    assert(r:shiftEntry(r.rejoin,nil,'blocked'))
    assert(r.rejoin.ix==41 and not r.coverage.ix)
    s.scoreCornerEntry=function(_,_,_,_,d) return d end
    assert(r:shiftEntry(r.rejoin,nil,'closer'))
    assert(r.rejoin.ix==35 and not r.coverage.ix and r.rejoin.corner==tc)
    assert(not r:shiftEntry(r.rejoin,41,'already tried'))
    r:commitEntry(35)
    assert(r.coverage.from==34 and r.coverage.ix==35)
    assert(r:shiftEntry(r.rejoin,nil,'next') and r.rejoin.ix==36)
    r:commitEntry(36)
    assert(r.coverage.from==35 and r.coverage.ix==36)
end)
test('original corner owns searches and skipped entries through rebuilds',function()
    local s,_,r,tc=withEntries()
    for _=1,3 do assert(r:reserveApproach('search',0)) end
    for _=1,4 do assert(r:shiftEntry(r.rejoin,nil,'blocked')) end
    r:rememberReentry(s.aiTurn)
    assert(r.rejoin.corner==tc and r.rejoin.alternatives==4)
    assert(not r:shiftEntry(r.rejoin,nil,'exhausted'))
    for _=1,3 do assert(r:reserveApproach('search',0)) end
    assert(not r:reserveApproach('search',0))
end)
test('one detour, no repeated loops, rejected distances are not charged',function()
    local s,_,r,tc=withEntries()
    s.turningRadius=0/0
    assert(not r:reserveApproach('route',72))
    s.turningRadius=10
    assert(r:reserveApproach('route',72))
    assert(r:shiftEntry(r.rejoin,nil,'blocked'))
    assert(not r:reserveApproach('route',65) and tc.approachBudget.distance==72)
    assert(r:reserveApproach('route',15) and tc.approachBudget.distance==87)
    assert(not r:reserveApproach('route',1))
    assert(not r:reserveApproach('pull',0/0) and not r:reserveApproach('pull',-1))
end)
test('bounded correction before reentry shares travel with retreat and pulls',function()
    local s,_,r,tc=make()
    assert(r:reserveApproach('correction',7) and r:reserveApproach('extension',8))
    r:rememberReentry(s.aiTurn)
    assert(not r:reserveApproach('correction',7) and not r:reserveApproach('extension',5))
    assert(r:reserveApproach('pull',6) and r:reserveApproach('pull',6))
    assert(not r:reserveApproach('pull',6))
    assert(r:reserveApproach('retreat',7) and not r:reserveApproach('retreat',7))
    assert(tc.approachBudget.distance==34)
end)
test('correction charges both the pull and the return to the start',function()
    local _,v=make()
    Course.createFromTwoWorldPositions=function() return {} end
    local entry={full=node(-0.5),yaw=math.pi/2,maximum=0,shortening=0}
    local c=CpSmartTurnEntry.correction(CpRigSweep(v,true),entry,9)
    assert(c and math.abs(c.totalDistance-6.5)<0.01)
end)
test('shifted stop keeps the original wedge until actual work is ready',function()
    local s,_,r,tc=withEntries()
    r.rejoin=nil
    tc.workStartNode=node(-3.7)
    s.aiTurn.getLowerImplementNode=function() return node(5) end
    assert(r:stageCornerEntry(s.aiTurn,35))
    assert(r:stageCornerEntry(s.aiTurn,35) and r.rejoin.alternatives==1)
    assert(r.rejoin.start.x==-3.7 and r.rejoin.ix==35 and not r.coverage.ix)
    s.state=s.states.WAITING_FOR_LOWER
    s.pendingWorkEntry={ix=35,node=node(5),offset=0}
    local handler=WorkStartHandler
    WorkStartHandler={isAlignedForWork=yes}
    s.getCanContinueWork=no
    s.updateFieldworkOffset,s.setAITarget,s.limitSpeed,s.debugSparse=noop,noop,noop,noop
    s.checkProximitySensors,s.checkDistanceToOtherFieldWorkers=noop,noop
    s.fieldArcs.limitSpeed,s.fieldArcs.protectWork=noop,yes
    r.monitor=noop
    s:getDriveData(16)
    assert(not r.coverage.ix and r.rejoin.pending)
    s.getCanContinueWork=yes
    s:getDriveData(16)
    WorkStartHandler=handler
    assert(s.state==s.states.WORKING and not r.rejoin)
    assert(r.coverage.from==34 and r.coverage.ix==35 and r.coverage.start.x==-3.7)
end)
test('shifted stop cannot jump a connector or start a different demand patch',function()
    local s,_,r,_,points=withEntries()
    assert(not r:stageCornerEntry(s.aiTurn,36))
    points[35].isOnConnectingPath=yes
    assert(not r:stageCornerEntry(s.aiTurn,35))
    points[35].isOnConnectingPath=no
    s.demand={patchByIx={[34]=1,[35]=2}}
    assert(not r:stageCornerEntry(s.aiTurn,35))
end)
test('interruption before shifted lowering retains original entry node',function()
    local s,_,r,tc=make()
    tc.workStartNode=node(-3.7)
    tc.smartEntry={node=node(5),targetIx=35}
    s.aiTurn.state=s.aiTurn.states.ENDING_TURN
    r:interruptTurn(s.aiTurn,false)
    assert(r.rejoin.start.x==-3.7 and not r.rejoin.pending and not r.coverage.ix)
    advance(s)
    assert(s.state==s.states.STOPPING_TO_REALIGN and s.turnContext.turnEndWpIx==34)
    assert(s.turnContext.recoveryTarget==tc.workStartNode)
end)
for _,stale in ipairs({false,true}) do
    test('alignment drifts during lowering at shifted entry, stale context '..tostring(stale),function()
        local s,_,r,tc=withEntries()
        local handler,base,context=WorkStartHandler,AIDriveStrategyCourse,RowStartOrFinishContext
        r.rejoin=nil
        tc.workStartNode=node(-3.7)
        tc.smartEntry={node=node(5),targetIx=35}
        tc.isLeftTurn=yes
        s.aiTurn.workStartHandler={requireAlignment=true,nObjectsToLower=1,isAligned=yes,
            allLowered=yes,reverseLoweredAt=1,xOffset=0}
        s.ppc.setNormalLookaheadDistance=noop
        s.raiseControllerEvent=noop
        AIDriveStrategyCourse={}
        s.fieldWorkCourse.getNextFwdWaypointIxFromVehiclePosition=function(_,ix)
            assert(ix==35)
            return 36,true
        end
        s.aiTurn:resumeFieldworkAfterTurn(34)
        assert(s.pendingWorkEntry.ix==35 and s.pendingWorkEntry.node.x==5 and s.turnContext.turnEndWpIx==34)
        assert(s.state==s.states.WAITING_FOR_LOWER_DELAYED and r.rejoin.pending)
        if stale then s.pendingWorkEntry.context=tc end
        s:onWaypointPassed(42,s.fieldWorkCourse)
        assert(r.rejoin.deferredPassed==42 and not r.coverage.ix)
        s.requestWorkStartRealignment=nil
        s.getWorkWidth=function() return 9 end
        RowStartOrFinishContext=function(_,_,first,last)
            assert(first==35 and last==35)
            return {turnStartWpIx=first,turnEndWpIx=last,workStartNode=node(5)}
        end
        WorkStartHandler={isAlignedForWork=no}
        s.updateFieldworkOffset,s.setAITarget,s.limitSpeed=noop,noop,noop
        s.checkProximitySensors,s.checkDistanceToOtherFieldWorkers=noop,noop
        s.fieldArcs.limitSpeed,s.fieldArcs.protectWork=noop,yes
        s.getCanContinueWork=yes
        s:getDriveData(16)
        s:getDriveData(16)
        WorkStartHandler,AIDriveStrategyCourse,RowStartOrFinishContext=handler,base,context
        assert(s.state==s.states.STOPPING_TO_REALIGN and not r.coverage.ix and r.rejoin.pending)
        assert(r.rejoin.corner==tc and r.rejoin.start.x==-3.7 and r.rejoin.ix==35 and not r.rejoin.deferredPassed)
        assert(s.turnContext.turnEndWpIx==35 and s.turnContext.forwardOnlyRecovery)
    end)
end
for _,case in ipairs({
    {name='original corner',expected=34},
    {name='last confirmed re-entry',from=35,expected=35},
    {name='older uncovered section',from=35,earlier=29,expected=29}
}) do
    test('resume keeps '..case.name..' when pending handoff is cancelled',function()
        local s,v,r=withEntries()
        local base,context=AIDriveStrategyCourse,TurnContext
        AIDriveStrategyCourse={delete=noop}
        TurnContext={deleteNodes=noop}
        s.fieldArcs.clear=noop
        r.rejoin.ix,r.rejoin.pending,r.rejoin.from=41,true,case.from
        function r.coverage:firstPendingIx() return case.earlier end
        function s.fieldWorkCourse:getLastPassedWaypointIx() return 42 end
        function s.fieldWorkCourse:getPreviousWaypointIxWithinDistanceOrToTurnEnd(ix) return ix end
        function v:rememberCpLastWaypointIx(ix) self.saved=ix end
        assert(s:getBestWaypointToContinueFieldWork()==case.expected)
        s:delete()
        AIDriveStrategyCourse,TurnContext=base,context
        assert(not r.rejoin and v.saved==case.expected)
    end)
end
test('main tail reached during hydraulic settling waits for the actual handoff',function()
    local s,_,r=withEntries()
    r.rejoin.pending,r.rejoin.ix=true,35
    s.state=s.states.WAITING_FOR_LOWER
    s.pendingWorkEntry={ix=35,node=node(5),offset=0}
    local handler=WorkStartHandler
    WorkStartHandler={isAlignedForWork=yes}
    s.updateFieldworkOffset,s.setAITarget,s.limitSpeed=noop,noop,noop
    s.checkProximitySensors,s.checkDistanceToOtherFieldWorkers=noop,noop
    s.fieldArcs.limitSpeed,s.fieldArcs.protectWork=noop,yes
    local passes,finished={},0
    s.demand={passed=function(_,ix)passes[#passes+1]=ix end}
    s.fieldWorkCourse.isLastWaypointIx=function(_,ix)return ix==37 end
    s.onLastWaypointPassed=function() finished=finished+1 end
    s:onWaypointPassed(36,s.fieldWorkCourse)
    s:onWaypointPassed(37,s.fieldWorkCourse)
    assert(#passes==0 and finished==0 and r.rejoin.deferredPassed==37)
    s.getCanContinueWork=yes
    s:getDriveData(16)
    WorkStartHandler=handler
    assert(r.coverage.from==34 and r.coverage.ix==35 and passes[1]==35 and passes[2]==37 and finished==1)
end)

--------------------------------------------------------------------------------
-- Cross-bend recovery (downstream + interruptMain + CpFieldWorkCoverage) and
-- forward curved-bend motion guard (quantization refinement & tool curve margin)
--------------------------------------------------------------------------------
local function makeRoundedBendCourse(cfg)
    cfg = cfg or {}
    local bendDeg = cfg.bendDeg or 98.2
    local radius = cfg.radius or 12.1
    local inLen = cfg.inLen or 30
    local inStep = cfg.inStep or 5
    local bendSteps = cfg.bendSteps or 20
    local outLen = cfg.outLen or 45
    local outStep = cfg.outStep or 5
    local secondBendDeg = cfg.secondBendDeg
    local pts = {}
    local function addPt(x, z, opts)
        opts = opts or {}
        local attr = {
            headlandPassNumber = opts.headlandPass or 1,
            rowNumber = opts.rowNumber,
            islandBypass = opts.islandBypass == true,
            islandHeadland = opts.islandHeadland == true,
            getHeadlandPassNumber = function(self) return self.headlandPassNumber end,
            getRowNumber = function(self) return self.rowNumber end,
            isIslandBypass = function(self) return self.islandBypass end,
            isIslandHeadland = function(self) return self.islandHeadland end
        }
        pts[#pts + 1] = {
            x = x, z = z, rev = opts.rev == true,
            boundaryId = opts.boundaryId or 'F',
            connecting = opts.connecting == true,
            transition = opts.transition == true,
            rowEnd = opts.rowEnd == true,
            rowStart = opts.rowStart == true,
            headlandTurn = opts.headlandTurn == true,
            pathfinderNext = opts.pathfinderNext == true,
            attributes = attr,
            getBoundaryId = function(self) return self.boundaryId end,
            isOnConnectingPath = function(self) return self.connecting end,
            isHeadlandTransition = function(self) return self.transition end,
            isRowEnd = function(self) return self.rowEnd end,
            isRowStart = function(self) return self.rowStart end,
            isHeadlandTurn = function(self) return self.headlandTurn end
        }
    end
    -- Incoming straight along +X (z = 0, heading +90 deg in FS25 yaw).
    local nIn = math.max(1, math.floor(inLen / inStep))
    for i = 0, nIn do
        addPt(i * inStep, 0)
    end
    local bendStartIx = #pts
    -- Left rounded bend around center (inLen, -radius) by bendDeg.
    local cx, cz = inLen, -radius
    local totalRad = math.rad(bendDeg)
    for step = 1, bendSteps do
        local a = totalRad * step / bendSteps
        addPt(cx + radius * math.sin(a), cz + radius * math.cos(a))
    end
    local bendEndIx = #pts
    -- Outgoing straight at angle bendDeg left of +X: dx = cos(totalRad), dz = -sin(totalRad).
    local outDx, outDz = math.cos(totalRad), -math.sin(totalRad)
    local bx, bz = pts[bendEndIx].x, pts[bendEndIx].z
    local nOut = math.max(0, math.floor(outLen / outStep))
    for i = 1, nOut do
        addPt(bx + outDx * i * outStep, bz + outDz * i * outStep)
    end
    -- Optional second bend (e.g. S-bend or double-90 deg corner) immediately after outgoing straight.
    if secondBendDeg then
        local sRad = math.rad(secondBendDeg)
        local sign = sRad >= 0 and 1 or -1
        local sx, sz = pts[#pts].x, pts[#pts].z
        -- Center perpendicular to outgoing direction.
        local nx, nz = -sign * outDz, sign * outDx
        local scx, scz = sx + radius * nx, sz + radius * nz
        local curHeading = math.atan2(outDx, outDz)
        for step = 1, bendSteps do
            local a = sRad * step / bendSteps
            local h = curHeading - a
            -- Rotate radial vector (-nx, -nz) by -a in FS25 (x, z)
            local rx, rz = -nx * math.cos(a) - nz * math.sin(a), nx * math.sin(a) - nz * math.cos(a)
            addPt(scx + radius * rx, scz + radius * rz)
        end
        local fDx = outDx * math.cos(sRad) + outDz * math.sin(sRad)
        local fDz = -outDx * math.sin(sRad) + outDz * math.cos(sRad)
        local fx, fz = pts[#pts].x, pts[#pts].z
        for i = 1, 8 do
            addPt(fx + fDx * i * outStep, fz + fDz * i * outStep)
        end
    end
    -- Enrich dToHere, dToNext, dx, dz, angle (matching Course:enrichWaypointData).
    local dist = 0
    for i = 1, #pts - 1 do
        pts[i].dToHere = dist
        local dx, dz = pts[i + 1].x - pts[i].x, pts[i + 1].z - pts[i].z
        local len = math.sqrt(dx * dx + dz * dz)
        pts[i].dToNext = len
        pts[i].dx, pts[i].dz = len > 0 and dx / len or 1, len > 0 and dz / len or 0
        pts[i].angle = math.deg(math.atan2(pts[i].dx, pts[i].dz))
        dist = dist + len
    end
    pts[#pts].dToHere = dist
    pts[#pts].dToNext = 0
    pts[#pts].dx, pts[#pts].dz, pts[#pts].angle = pts[#pts - 1].dx, pts[#pts - 1].dz, pts[#pts - 1].angle

    local course = {
        waypoints = pts,
        bendStartIx = bendStartIx,
        bendEndIx = bendEndIx,
        getNumberOfWaypoints = function(self) return #self.waypoints end,
        getWaypoint = function(self, i) return self.waypoints[i] end,
        getWaypointPosition = function(self, i) local w = self.waypoints[i]; return w.x, 0, w.z end,
        getDistanceBetweenWaypoints = function(self, a, b)
            return math.abs(self.waypoints[a].dToHere - self.waypoints[b].dToHere)
        end,
        getDistanceToLastWaypoint = function(self, ix)
            return math.abs(self.waypoints[#self.waypoints].dToHere - self.waypoints[ix].dToHere)
        end,
        getLastPassedWaypointIx = function(self) return self.lastPassedIx end,
        getCurrentWaypointIx = function(self) return self.currentIx or self.lastPassedIx or 1 end,
        isTurnStartAtIx = function(self, i)
            local w = self.waypoints[i]
            return (w and w.turnStart == true) or (w and w.rowEnd == true) or
                    (self.waypoints[i + 1] and self.waypoints[i + 1].headlandTurn == true) or false
        end,
        isHeadlandTurnAtIx = function(self, i)
            return self.waypoints[i] and self.waypoints[i].headlandTurn == true or false
        end,
        isTurnEndAtIx = function(self, i)
            return self.waypoints[i] and (self.waypoints[i].rowStart == true or self.waypoints[i].headlandTurn == true) or false
        end,
        isOnConnectingPath = function(self, i)
            return self.waypoints[i] and self.waypoints[i].connecting == true or false
        end,
        isHeadlandTransition = function(self, i)
            return self.waypoints[i] and self.waypoints[i].transition == true or false
        end,
        shouldUsePathfinderToNextWaypoint = function(self, i)
            return self.waypoints[i] and self.waypoints[i].pathfinderNext == true or false
        end,
        isReverseAt = function(self, i)
            return self.waypoints[i] and self.waypoints[i].rev == true or false
        end,
        switchingDirectionAt = no,
        isTemporary = no,
        getOffset = function() return 0 end,
        getMultiTools = function() return 1 end
    }
    return course
end

local function makeBendRecovery(cfg)
    local s, v, r = make()
    local course = makeRoundedBendCourse(cfg)
    s.fieldWorkCourse, s.course, r.main = course, course, course
    s.state = s.states.WORKING
    s.frontMarkerDistance = cfg and cfg.frontMarker or -5.2
    s.backMarkerDistance = cfg and cfg.backMarker or -18.4
    s.workWidth = cfg and cfg.workWidth or 9
    s.turningRadius = cfg and cfg.turningRadius or 10
    s.getWorkStartApproachOffset = function() return -(cfg and cfg.lead or 10) end
    s.requestWorkStartRealignment = function(self, _, ix)
        self.turnContext = {turnStartWpIx = ix, turnEndWpIx = ix}
        self.state = self.states.STOPPING_TO_REALIGN
    end
    return s, v, r, course
end

test('downstream crosses 98.2 deg and 115 deg rounded headland bends onto straight outgoing work', function()
    for _, bendDeg in ipairs({98.2, 115}) do
        local s, v, r, course = makeBendRecovery({bendDeg = bendDeg, radius = 12.1, bendSteps = 20, outLen = 50, outStep = 5})
        -- Mid-bend stoppage (mirroring active wp 83 / lastPassed 78 inside bend 66..86).
        local stopIx = course.bendStartIx + 12
        course.lastPassedIx, course.currentIx = stopIx, stopIx + 5
        local target = r:downstream(stopIx)
        assert(target and target > course.bendEndIx,
                string.format('%.1f deg bend must rejoin on outgoing straight (>%d), got %s', bendDeg, course.bendEndIx, tostring(target)))
        -- Outgoing target must have >= lead (10 m) straight run-in behind it and straight work ahead.
        assert(course:getDistanceBetweenWaypoints(course.bendEndIx, target) >= 5,
                'target must be well past bend exit for straight run-in')
        local outAngle = course:getWaypoint(course.bendEndIx).angle
        assert(math.abs(CpMathUtil.getDeltaAngle(math.rad(outAngle), math.rad(course:getWaypoint(target).angle))) < math.rad(1))

        -- Full interruptMain -> RECOVERY_HOLD -> rejoinAt flow must NOT abort with No safe continuation!
        v.noReverse = true -- angled in bend -> no straight retreat
        r:interruptMain()
        assert(s.state == s.states.RECOVERY_HOLD and r.action == 'rejoin' and r.nextIx == target)
        assert(r.coverage.ix == target and r.coverage:pendingCount() > 0, 'skipped bend work must be recorded')
        advance(s)
        assert(not v.stopped, 'worker must NOT abort on blocked rounded headland bend')
        assert(s.state == s.states.STOPPING_TO_REALIGN and s.turnContext.turnEndWpIx == target and s.turnContext.forwardOnlyRecovery)
        assert(r.rejoin and r.rejoin.ix == target and r.rejoin.origin == target)
    end

    -- Also verify blocking just BEFORE entering a rounded bend, and generality across small/front/huge rigs!
    for _, rig in ipairs({
        {name = 'small-3m-rear', workWidth = 3, turningRadius = 5, lead = 5, frontMarker = -2, backMarker = -4, radius = 8, bendDeg = 95},
        {name = 'front-6m-mower', workWidth = 6, turningRadius = 6, lead = 6, frontMarker = 3, backMarker = 1, radius = 10, bendDeg = 105},
        {name = 'huge-18m-towed', workWidth = 18, turningRadius = 14, lead = 14, frontMarker = -6, backMarker = -16, radius = 16, bendDeg = 98}
    }) do
        local _, _, r, course = makeBendRecovery({
            bendDeg = rig.bendDeg, radius = rig.radius, inLen = 30, inStep = 5,
            bendSteps = 20, outLen = 70, outStep = 5,
            workWidth = rig.workWidth, turningRadius = rig.turningRadius,
            lead = rig.lead, frontMarker = rig.frontMarker, backMarker = rig.backMarker
        })
        local preBendIx = course.bendStartIx - 1 -- 5 m before bend entrance
        local midBendIx = course.bendStartIx + 10
        local tPre = r:downstream(preBendIx)
        local tMid = r:downstream(midBendIx)
        assert(tPre and tPre > course.bendEndIx, rig.name .. ' pre-bend must cross bend onto outgoing straight, got ' .. tostring(tPre))
        assert(tMid and tMid > course.bendEndIx, rig.name .. ' mid-bend must cross bend onto outgoing straight, got ' .. tostring(tMid))
    end
end)

test('straight-pass obstacle still rejoins on the same straight pass', function()
    local _, _, r, course = makeBendRecovery({inLen = 60, inStep = 5})
    local target = r:downstream(2)
    assert(target and target < course.bendStartIx, 'straight obstacle must rejoin before the bend, got ' .. tostring(target))
    assert(course:getDistanceBetweenWaypoints(2, target) >= 20)
end)

test('downstream cross-bend refuses turns, connectors, transitions, pathfinder, islands, patches, hairpins and S-bends', function()
    -- 1. Turn start, headland turn, connecting path, headland transition, pathfinder, island bypass/headland, boundaryId, headland pass, demand patch
    local barriers = {
        {'turnStart', function(c) c.waypoints[c.bendEndIx + 1].turnStart = true end},
        {'headlandTurn', function(c) c.waypoints[c.bendEndIx + 1].headlandTurn = true end},
        {'connectingPath', function(c) c.waypoints[c.bendEndIx + 1].connecting = true end},
        {'headlandTransition', function(c) c.waypoints[c.bendEndIx + 1].transition = true end},
        {'pathfinderNext', function(c) c.waypoints[c.bendEndIx].pathfinderNext = true end},
        {'islandBypass', function(c) c.waypoints[c.bendEndIx + 1].attributes.islandBypass = true end},
        {'islandHeadland', function(c) c.waypoints[c.bendEndIx + 1].attributes.islandHeadland = true end},
        {'boundaryId', function(c) c.waypoints[c.bendEndIx + 1].boundaryId = 'I1' end},
        {'headlandPass', function(c) c.waypoints[c.bendEndIx + 1].attributes.headlandPassNumber = 2 end},
        {'demandPatch', function(c, s)
            s.demand = {patches = {{}, {}}, patchByIx = {}}
            for i = 1, c.bendEndIx do s.demand.patchByIx[i] = s.demand.patches[1] end
            for i = c.bendEndIx + 1, #c.waypoints do s.demand.patchByIx[i] = s.demand.patches[2] end
        end},
        {'onConnectingPathAtStart', function(c) c.waypoints[c.bendStartIx + 10].connecting = true end},
        {'insufficientOutgoingStraight', function(c)
            -- Only 5 m straight before turn start -> too short for lead + work ahead.
            c.waypoints[c.bendEndIx + 2].turnStart = true
        end}
    }
    for _, case in ipairs(barriers) do
        local s, _, r, course = makeBendRecovery({bendDeg = 98.2, radius = 12.1, bendSteps = 20, outLen = 50, outStep = 5})
        case[2](course, s)
        local target = r:downstream(course.bendStartIx + 10)
        assert(target == nil, 'downstream must refuse barrier: ' .. case[1] .. ', got ' .. tostring(target))
    end

    -- 2. Hairpin 165 deg bend (> 150 deg limit) must be refused.
    do
        local s, v, r, course = makeBendRecovery({bendDeg = 165, radius = 12, bendSteps = 30, outLen = 50, outStep = 5})
        local stopIx = course.bendStartIx + 1
        assert(r:downstream(stopIx) == nil, '165 deg hairpin bend must be refused')
        -- Confirm interruptMain still fails safely when truly no continuation exists.
        course.lastPassedIx, course.currentIx = stopIx, stopIx
        r:interruptMain()
        assert(s.state == s.states.RECOVERY_HOLD and r.action == 'failed')
        advance(s)
        assert(v.stopped == 'no path')
    end

    -- 3. S-bend (+90 deg then -90 deg across a short 5 m link -> 180 deg cumulative, 0 deg net!) must be refused.
    do
        local _, _, r, course = makeBendRecovery({bendDeg = 90, radius = 12, bendSteps = 16, outLen = 5, outStep = 5, secondBendDeg = -90})
        assert(r:downstream(course.bendStartIx + 1) == nil, 'S-bend exceeding 150 deg cumulative must be refused')
    end
end)

-- Real CpFieldWorkCoverage cross-bend recording & overflow audit invariants (in isolated sandbox).
test('real CpFieldWorkCoverage records 98.2 deg and 120 deg skipped bends faithfully and handles maxGaps overflow safely', function()
    local env = setmetatable({}, {__index = _G})
    local function include(file) setfenv(assert(loadfile(file)), env)() end
    env.CpObject = CpObject
    env.WorkAreaType = {PLOW = 1, DEFAULT = 3}
    env.ImplementUtil = {
        isFertilizingEnabled = no, isSowingMachineEnabled = yes,
        isSowingMachineEmpty = no, isSprayerEmpty = no
    }
    env.CpDemandPlanner = CpDemandPlanner
    env.CpMathUtil = CpMathUtil
    env.CpFieldBoundaryGuard = {onField = function(val) return val end, isLimitedToField = yes}
    env.CpFieldUtil = {isOnField = yes}
    env.CpUtil = {infoVehicle = noop, debugVehicle = noop}
    local nodes = {}
    env.entityExists = function(id) return nodes[id] ~= nil end
    env.getWorldTranslation = function(id) return nodes[id].x, 0, nodes[id].z end
    env.localDirectionToWorld = function(id) return nodes[id].dx, 0, nodes[id].dz end
    env.localDirectionToLocal = function(id) return nodes[id].dx, 0, nodes[id].dz end
    env.AIUtil = {isStopped = no, isReversing = no}
    include('scripts/ai/util/WorkWidthUtil.lua')
    include('scripts/ai/util/CpActiveWorkAreas.lua')
    include('scripts/ai/strategies/CpFieldWorkCoverage.lua')

    local function runCoverageBend(opts)
        opts = opts or {}
        local bendDeg = opts.bendDeg or 98.2
        local radius = opts.radius or 12.1
        local inLen = opts.inLen or 30
        local bendSteps = opts.bendSteps or 20
        local course = makeRoundedBendCourse({
            bendDeg = bendDeg, radius = radius, inLen = inLen, inStep = 5,
            bendSteps = bendSteps, outLen = 50, outStep = 5
        })
        env.g_time, env.g_currentMission = 1000, {time = 1000}
        nodes = {[1] = {x = 0, z = 0, dx = 1, dz = 0}, [2] = {x = 0, z = 0, dx = 1, dz = 0}}
        local tool = {
            rootNode = 2, spec_workArea = {workAreas = {}}, spec_plow = {},
            getIsWorkAreaActive = function(_, a) return a.active end,
            getIsWorkAreaProcessing = function(_, a) return a.processing end
        }
        local vehicle = {
            rootNode = 1, getAIDirectionNode = function() return 1 end, getCpSettings = function() return {} end,
            getChildVehicles = function() return {vehicle, tool} end
        }
        local w = opts.width or 9
        local ledger = setmetatable({}, {__index = env.CpFieldWorkCoverage})
        ledger:init(vehicle, course, w)
        local auditGaps = {}
        ledger.audit = {
            uncertain = false,
            registerGap = function(_, g) auditGaps[#auditGaps + 1] = g end
        }
        -- Simulate towed implement: tractor has turned ~85% around the bend while
        -- the active work bar(s) sit back on the incoming straight!
        local tractorWp = course:getWaypoint(course.bendStartIx + math.floor(bendSteps * 0.85))
        local ripperX = opts.ripperX or (inLen - 5)
        nodes[1] = {x = tractorWp.x, z = tractorWp.z, dx = tractorWp.dx, dz = tractorWp.dz}
        nodes[2] = {x = ripperX, z = 0, dx = 1, dz = 0}
        if opts.splitWings then
            nodes[10], nodes[11], nodes[12] = {x = ripperX + 1, z = -w / 2}, {x = ripperX + 1, z = 0}, {x = ripperX - 1, z = -w / 2}
            nodes[13], nodes[14], nodes[15] = {x = ripperX + 1, z = 0}, {x = ripperX + 1, z = w / 2}, {x = ripperX - 1, z = 0}
            tool.spec_workArea.workAreas = {
                {start = 10, width = 11, height = 12, type = 1, index = 1, lastProcessingTime = env.g_time, active = true, processing = true},
                {start = 13, width = 14, height = 15, type = 1, index = 2, lastProcessingTime = env.g_time, active = true, processing = true}
            }
        else
            nodes[10] = {x = ripperX + 1, z = -w / 2}
            nodes[11] = {x = ripperX + 1, z = w / 2}
            nodes[12] = {x = ripperX - 1, z = -w / 2}
            tool.spec_workArea.workAreas = {{
                start = 10, width = 11, height = 12, type = 1, index = 1,
                lastProcessingTime = env.g_time, active = true, processing = true
            }}
        end
        ledger:observe()
        assert(#ledger.history == 1 and ledger.kinds[1], 'coverage must record active frame')

        if opts.prefillGaps then
            for k = 1, opts.prefillGaps do
                ledger.gaps[#ledger.gaps + 1] = {
                    startIx = 1, endIx = 2, retryIx = 1, x = -100 - k * 10, z = -100,
                    dx = 1, dz = 0, rows = {{remaining = 1}}, remaining = 1, step = 1, attempts = 0
                }
            end
        end

        local targetIx = course.bendEndIx + (opts.outOffset or 3)
        -- Optional check: confirm the incoming area actually has positive projection on the rotated outgoing tangent!
        if opts.assertPositiveTailProjection then
            local eWp, pWp = course:getWaypoint(targetIx), course:getWaypoint(targetIx - 1)
            local ux, uz = eWp.x - pWp.x, eWp.z - pWp.z
            local sz = math.sqrt(ux * ux + uz * uz)
            ux, uz = ux / sz, uz / sz
            local proj = (ripperX - eWp.x) * ux + (0 - eWp.z) * uz
            assert(proj > 0, 'test geometry must exercise positive outgoing-tail projection, got ' .. tostring(proj))
        end
        local pending = ledger:interrupt(targetIx)
        return ledger, auditGaps, course, targetIx, pending
    end

    -- 1. 98.2 deg bend with towed ripper (tractor > 10 m laterally away from incoming edge):
    --    must reconstruct EVERY chord cleanly without unresolved fallback!
    do
        local ledger, auditGaps, course, targetIx, pending = runCoverageBend({bendDeg = 98.2, bendSteps = 20})
        assert(pending > 0 and #ledger.gaps > 1 and ledger.unresolved == 0,
                string.format('98.2 deg bend must record all strips cleanly (gaps=%d unresolved=%d)', #ledger.gaps, ledger.unresolved))
        assert(ledger.gaps[1].startIx <= course.bendStartIx and ledger.gaps[#ledger.gaps].endIx == targetIx,
                'recorded strips must span from incoming ripper edge through bend to targetIx')
        assert(#auditGaps == #ledger.gaps and not ledger.audit.uncertain)
        assert(ledger:firstPendingIx() <= course.bendStartIx)
    end

    -- 2. 115 deg acute bend at realistic ~1 m arc spacing (24 chords):
    --    must reconstruct EVERY chord cleanly without unresolved fallback!
    do
        local ledger, auditGaps, course, targetIx, pending = runCoverageBend({bendDeg = 115, bendSteps = 24})
        assert(pending > 0 and #ledger.gaps > 1 and ledger.unresolved == 0,
                string.format('115 deg bend must record all strips cleanly (gaps=%d unresolved=%d)', #ledger.gaps, ledger.unresolved))
        assert(ledger.gaps[1].startIx <= course.bendStartIx and ledger.gaps[#ledger.gaps].endIx == targetIx)
        assert(#auditGaps == #ledger.gaps and not ledger.audit.uncertain)
    end

    -- 3. 135 deg acute bend where incoming active bar has POSITIVE along(area, tail) on the
    --    rotated outgoing tangent: must STILL find the incoming edge and record every chord!
    do
        local ledger, auditGaps, course, targetIx, pending = runCoverageBend({
            bendDeg = 135, radius = 8, inLen = 30, bendSteps = 28,
            ripperX = 5, outOffset = 1, assertPositiveTailProjection = true
        })
        assert(pending > 0 and #ledger.gaps > 1 and ledger.unresolved == 0,
                string.format('135 deg positive-projection bend must record cleanly (gaps=%d unresolved=%d)', #ledger.gaps, ledger.unresolved))
        assert(ledger.gaps[1].startIx <= 3 and ledger.gaps[#ledger.gaps].endIx == targetIx)
        assert(#auditGaps == #ledger.gaps and not ledger.audit.uncertain)
    end

    -- 3b. Tight 145 deg acute bends (R=3, W=9, rx=22 and R=5, W=18, rx=15, single & split-wing):
    --     wide incoming bar near tight bend must NEVER falsely match the grazing outgoing straight
    --     (which would silently skip the entire bend); must anchor on the true incoming edge (< bendStartIx)!
    for _, acute in ipairs({
        {name = 'R=3 W=9 145deg single', bendDeg = 145, radius = 3, width = 9, ripperX = 22, splitWings = false},
        {name = 'R=5 W=18 145deg single', bendDeg = 145, radius = 5, width = 18, ripperX = 15, splitWings = false},
        {name = 'R=5 W=18 145deg split', bendDeg = 145, radius = 5, width = 18, ripperX = 15, splitWings = true},
        {name = 'R=3 W=18 145deg split', bendDeg = 145, radius = 3, width = 18, ripperX = 22, splitWings = true}
    }) do
        local ledger, auditGaps, course, targetIx, pending = runCoverageBend({
            bendDeg = acute.bendDeg, radius = acute.radius, width = acute.width,
            inLen = 30, bendSteps = 20, ripperX = acute.ripperX, outOffset = 3,
            splitWings = acute.splitWings
        })
        assert(pending > 0 and #ledger.gaps > 1, acute.name .. ': must record bend strips')
        assert(ledger.gaps[1].startIx < course.bendStartIx,
                string.format('%s: must anchor on incoming straight (<%d), got %d',
                        acute.name, course.bendStartIx, ledger.gaps[1].startIx))
        assert(auditGaps[#auditGaps].endIx == targetIx, acute.name .. ': audit must span through targetIx')
    end

    -- 4. maxGaps (16) overflow (both on a coarse 22-chord 120 deg bend AND with 12 pre-existing gaps):
    --    must cap ledger.gaps at 16, STILL register ALL remaining bend/outgoing chords in audit,
    --    increment unresolved, set unsupportedIx, and mark audit.uncertain = true!
    for _, case in ipairs({
        {name = 'coarse 120 deg bend', opts = {bendDeg = 120, bendSteps = 20}},
        {name = '98.2 deg with prefilled gaps', opts = {bendDeg = 98.2, bendSteps = 20, prefillGaps = 12}}
    }) do
        local ledger, auditGaps, _, targetIx, pending = runCoverageBend(case.opts)
        assert(#ledger.gaps == 16 and ledger.unresolved == 1 and pending == 17,
                string.format('%s: overflow must cap gaps at 16 and mark unresolved (gaps=%d unresolved=%d)', case.name, #ledger.gaps, ledger.unresolved))
        assert(ledger.audit.uncertain == true, case.name .. ': overflow must mark audit uncertain')
        assert(ledger.unsupportedIx ~= nil and ledger.unsupportedIx < targetIx, case.name .. ': unsupportedIx must point to earliest dropped chord')
        assert(#auditGaps > (case.opts.prefillGaps and 4 or 16) and auditGaps[#auditGaps].endIx == targetIx,
                case.name .. ': ALL remaining chords up to targetIx must still be registered in audit on maxGaps overflow')
    end

    -- 5. Straight pass where latest frame already passed endIx:
    --    must NOT falsely match endIx - 1; walks back to earlier frame before endIx (or marks unresolved + audit.uncertain).
    do
        local course = makeRoundedBendCourse({inLen = 40, inStep = 5, bendDeg = 10, bendSteps = 2, outLen = 10, outStep = 5})
        env.g_time, env.g_currentMission = 1000, {time = 1000}
        nodes = {[1] = {x = 22, z = 0, dx = 1, dz = 0}, [2] = {x = 22, z = 0, dx = 1, dz = 0}}
        local tool = {
            rootNode = 2, spec_workArea = {workAreas = {}}, spec_plow = {},
            getIsWorkAreaActive = function(_, a) return a.active end,
            getIsWorkAreaProcessing = function(_, a) return a.processing end
        }
        local vehicle = {
            rootNode = 1, getAIDirectionNode = function() return 1 end, getCpSettings = function() return {} end,
            getChildVehicles = function() return {vehicle, tool} end
        }
        local ledger = setmetatable({}, {__index = env.CpFieldWorkCoverage})
        ledger:init(vehicle, course, 9)
        ledger.audit = {uncertain = false, registerGap = noop}
        -- Bar sits at x in [20.2, 22.2], completely past wp 5 (x = 20)!
        nodes[10], nodes[11], nodes[12] = {x = 22.2, z = -4.5}, {x = 22.2, z = 4.5}, {x = 20.2, z = -4.5}
        tool.spec_workArea.workAreas = {{
            start = 10, width = 11, height = 12, type = 1, index = 1,
            lastProcessingTime = env.g_time, active = true, processing = true
        }}
        ledger:observe()
        local pending = ledger:interrupt(5) -- wp 5 is at x = 20
        assert(pending == 1 and ledger.unresolved == 1 and ledger.audit.uncertain == true and #ledger.gaps == 0,
                'frame completely past endIx must not fabricate a gap and must mark unresolved + audit.uncertain')
    end
end)

-- CpFieldMotionGuard Part A tests: forward lookAhead quantization refinement,
-- cautious curved tool-margin creep vs hard physical safety on tractor/straight/moving/sensor.
test('CpFieldMotionGuard refines forward lookAhead quantization and handles curved tool grazing without weakening hard stops', function()
    local origInit, origReset, origPose, origCheck = CpRigSweep.init, CpRigSweep.reset, CpRigSweep.currentPose, CpRigSweep.checkPose
    local function restoreSweep()
        CpRigSweep.init, CpRigSweep.reset, CpRigSweep.currentPose, CpRigSweep.checkPose = origInit, origReset, origPose, origCheck
    end

    local function makeGuardEnv(cfg)
        cfg = cfg or {}
        g_time = 1000
        local maxCmd = nil
        local pose = {x = cfg.x or 0, y = cfg.y or 0, t = cfg.t or 0, tTrailer = cfg.tTrailer or 0}
        local course = cfg.course or makeRoundedBendCourse(cfg.courseCfg or {inLen = 30, inStep = 5, bendDeg = 98.2, radius = 12.1})
        local relIx = cfg.relIx or 2
        local v = {
            radius = 10,
            lastSpeedReal = (cfg.speedMs or 0) / 1000,
            pose = pose,
            checkFn = cfg.checkFn,
            getAIDirectionNode = function() return {x = pose.x, z = -pose.y} end,
            getCpSettings = function() return {} end
        }
        CpRigSweep.init = function(self, vehicle)
            self.vehicle, self.available, self.samples = vehicle, true, 0
            self.geometry = {
                tool = cfg.tool ~= false, hitchX = 0, hitchZ = -2.6,
                axleLength = cfg.tool ~= false and 10.2 or 0,
                reach = 18.4, turnRadius = 10, margin = 0.2,
                boxes = {{part = 'tractor', front = 3.5, back = -3, left = 1.8, right = -1.8},
                         {part = 'tool', trailer = true, front = 0, back = -15.8, left = 4.5, right = -4.5}}
            }
        end
        CpRigSweep.reset = function(self) self.samples = 0 end
        CpRigSweep.currentPose = function(self)
            return {x = self.vehicle.pose.x, y = self.vehicle.pose.y, t = self.vehicle.pose.t, tTrailer = self.vehicle.pose.tTrailer}
        end
        CpRigSweep.checkPose = function(self, p)
            if self.vehicle.checkFn then return self.vehicle.checkFn(p) end
            return true
        end
        local s = {
            vehicle = v, frozen = false, isBeingHeld = no,
            ppc = {
                getCourse = function() return course end,
                isReversing = no,
                getRelevantWaypointIx = function() return relIx end,
                getCurrentWaypointIx = function() return relIx end
            },
            proximityController = {lastContact = nil},
            setMaxSpeed = function(_, sp) maxCmd = sp end,
            debug = noop
        }
        local g = CpFieldMotionGuard(s)
        return g, s, v, pose, function() local c = maxCmd; maxCmd = nil; return c end
    end

    local ok, err = pcall(function()
        -- 1. Forward lookAhead quantization refinement: obstacle at 1.75 m on a 2.4 m segment
        --    (n = 4, step = 0.6 m -> coarse lookAhead drops 0.55 m to 1.2 m, guard refines to ~1.75 m!).
        do
            local segCourse = {
                pts = {{x = 0, z = 0}, {x = 2.4, z = 0}, {x = 4.8, z = 0}},
                getNumberOfWaypoints = function(self) return #self.pts end,
                getWaypointPosition = function(self, i) return self.pts[i].x, 0, self.pts[i].z end,
                isReverseAt = no, switchingDirectionAt = no, isTemporary = no, isTurnStartAtIx = no
            }
            local g, s, v = makeGuardEnv({
                course = segCourse, relIx = 2, tool = false,
                checkFn = function(p)
                    if p.x >= 1.75 then return false, {kind = 'stationary', part = 'tool'} end
                    return true
                end
            })
            local coarse, _ = CpRigSweep(v, false):lookAhead(s.ppc, 6)
            assert(math.abs(coarse - 1.2) < 0.01, 'expected coarse 1.2 m quantization, got ' .. tostring(coarse))
            local refined, hit = g:probe(true, 6, false)
            assert(hit and hit.kind == 'stationary' and refined >= 1.73 and refined <= 1.76,
                    'refined forward lookAhead must recover ~1.75 m, got ' .. tostring(refined))

            -- Closer tractor obstacle discovered inside [1.2, 1.8] must NEVER be downgraded to tool!
            v.checkFn = function(p)
                if p.x >= 1.50 and p.x <= 1.65 then return false, {kind = 'stationary', part = 'tractor'} end
                if p.x >= 1.75 then return false, {kind = 'stationary', part = 'tool'} end
                return true
            end
            local refined2, hit2 = g:probe(true, 6, false)
            assert(hit2 and hit2.part == 'tractor' and refined2 <= 1.51,
                    'tractor hit inside bisection interval must not be downgraded, got part=' .. tostring(hit2 and hit2.part) .. ' d=' .. tostring(refined2))
        end

        -- 2. Curved bend + slow speed + stationary part=='tool' at 1.2 m:
        --    creeps cautiously (1..3.6 km/h) so turning inward can swing the tool clear!
        do
            local course = makeRoundedBendCourse({bendDeg = 98.2, radius = 12.1, bendSteps = 20})
            local wp = course:getWaypoint(course.bendStartIx + 10)
            local heading = math.atan2(-wp.dz, wp.dx)
            local obstacleCleared = false
            local sx, sy = wp.x, -wp.z
            local g, _, _, _, popCmd = makeGuardEnv({
                course = course, relIx = course.bendStartIx + 11,
                x = sx, y = sy, t = heading, tTrailer = heading - math.rad(22),
                speedMs = 0.5, -- 1.8 km/h slow curve creep
                checkFn = function(p)
                    if obstacleCleared then return true end
                    local dist = math.sqrt((p.x - sx) ^ 2 + (p.y - sy) ^ 2)
                    if dist >= 1.20 then return false, {kind = 'stationary', part = 'tool'} end
                    return true
                end
            })
            assert(not g:update(true, false, nil, false))
            local cmd = popCmd()
            assert(g.curved == true, 'bend with articulated hitch must be detected as curved')
            assert(cmd and cmd >= 1.0 and cmd <= 3.6 + 1e-6,
                    'slow curved tool hit at 1.2 m must creep at 1..3.6 km/h instead of halting, got ' .. tostring(cmd))
            assert(not g.blockedSince and not g.lastHit)

            -- Once steering inward pulls tool clear, next probe resumes seamlessly with no speed clamp!
            obstacleCleared = true
            g_time = g_time + 200
            assert(not g:update(true, false, nil, false))
            assert(popCmd() == nil and g.hit == nil, 'clearing obstacle must immediately release speed cap')

            -- Mounted/rigid rig (no trailer hitch, tTrailer == heading) must ALSO detect curvature from course waypoints!
            local gr, _, _, _, popR = makeGuardEnv({
                course = course, relIx = course.bendStartIx + 11, tool = false,
                x = sx, y = sy, t = heading, tTrailer = heading, speedMs = 0.5,
                checkFn = function(p)
                    local dist = math.sqrt((p.x - sx) ^ 2 + (p.y - sy) ^ 2)
                    if dist >= 1.25 then return false, {kind = 'stationary', part = 'tool'} end
                    return true
                end
            })
            assert(not gr:update(true, false, nil, false))
            local cmdR = popR()
            assert(gr.curved == true and cmdR and cmdR >= 1.0 and cmdR <= 3.6 + 1e-6,
                    'rigid/mounted rig on curved bend must also detect course curvature and creep safely')
        end

        -- 3. Closed-loop real trunk blocking tool on a curve:
        --    approaching at 10 km/h (2.78 m/s) smoothly decelerates, creeps below 1.6 m,
        --    halts strictly >= 0.90 m clear, locks blockedSince ONCE (zero chatter), reports persistent at 1800 ms!
        do
            local course = makeRoundedBendCourse({bendDeg = 98.2, radius = 12.1, bendSteps = 20})
            local wp = course:getWaypoint(course.bendStartIx + 8)
            local heading = math.atan2(-wp.dz, wp.dx)
            local distToTrunk = 4.5
            local g, _, v, _, popCmd = makeGuardEnv({
                course = course, relIx = course.bendStartIx + 9,
                x = wp.x, y = -wp.z, t = heading, tTrailer = heading - math.rad(20),
                speedMs = 2.78 -- 10 km/h
            })
            -- Use deterministic curved probe matching refined sweep distance to trunk.
            g.probe = function(self)
                self.curved = true
                return distToTrunk, {kind = 'stationary', part = 'tool'}
            end
            local vel, dt = 2.78, 50
            local blocked, blockedSinceSets, prevBS = false, 0, nil
            local sawCreepBelow16 = false
            for _ = 1, 200 do
                g_time = g_time + dt
                v.lastSpeedReal = vel / 1000
                blocked = g:update(true, false, nil, false)
                local cmd = popCmd()
                if distToTrunk < 1.55 and distToTrunk > 1.05 and cmd and cmd > 0 then
                    sawCreepBelow16 = true
                end
                if g.blockedSince and g.blockedSince ~= prevBS then
                    blockedSinceSets = blockedSinceSets + 1
                    prevBS = g.blockedSince
                end
                if blocked then break end
                local targetV = cmd and (cmd / 3.6) or 2.78
                if targetV < vel then
                    vel = math.max(targetV, vel - 2.5 * (dt / 1000))
                else
                    vel = math.min(targetV, vel + 1.5 * (dt / 1000))
                end
                distToTrunk = distToTrunk - vel * (dt / 1000)
            end
            assert(sawCreepBelow16, 'must smoothly creep below 1.6 m before halting')
            assert(blocked, 'genuine trunk blocking tool must report persistent block')
            assert(distToTrunk >= 0.90, 'must halt with >= 0.90 m swept clearance, got ' .. tostring(distToTrunk))
            assert(blockedSinceSets == 1, 'must lock blockedSince cleanly with zero chatter, got ' .. tostring(blockedSinceSets))
        end

        -- 4. Full 1.6 m / 2.6 m hard protection MUST stay intact for:
        --    (a) straight work row (straight=false, straight course, straight hitch),
        --    (b) high-speed sudden pop-up (>1.5 m/s) on curve,
        --    (c) part=='tractor' on curve,
        --    (d) moving vehicle on curve (2.6 m),
        --    (e) unknown/boundary hit on curve,
        --    (f) proximity sensor on curve (1.6 m, overrides relaxed tool sweep!),
        --    (g) straight=true forward probe.
        do
            -- (a) Straight work row with part=='tool' at 1.2 m MUST halt immediately (curved == false)!
            local straightCourse = {
                pts = {{x = 0, z = 0}, {x = 5, z = 0}, {x = 10, z = 0}, {x = 15, z = 0}, {x = 20, z = 0}},
                getNumberOfWaypoints = function(self) return #self.pts end,
                getWaypointPosition = function(self, i) return self.pts[i].x, 0, self.pts[i].z end,
                isReverseAt = no, switchingDirectionAt = no, isTemporary = no, isTurnStartAtIx = no
            }
            local g, _, _, _, popCmd = makeGuardEnv({
                course = straightCourse, relIx = 2, x = 0, y = 0, t = 0, tTrailer = 0, speedMs = 0,
                checkFn = function(p)
                    if p.x >= 1.20 then return false, {kind = 'stationary', part = 'tool'} end
                    return true
                end
            })
            assert(not g:update(true, false, nil, false))
            assert(g.curved == false and popCmd() == 0 and g.blockedSince == 1000,
                    'straight work row must keep full 1.6 m stop margin for tool hits')

            -- (b)-(g) Parameterized hard-stop assertions on a curved bend.
            local hardCases = {
                {name = 'high-speed curved pop-up', speed = 2.5, straight = false, d = 1.5, hit = {kind = 'stationary', part = 'tool'}},
                {name = 'curved tractor hit', speed = 0, straight = false, d = 1.2, hit = {kind = 'stationary', part = 'tractor'}},
                {name = 'curved moving hit', speed = 0, straight = false, d = 2.3, hit = {kind = 'moving', part = 'tool'}},
                {name = 'curved unknown hit', speed = 0, straight = false, d = 1.2, hit = {kind = 'unknown', part = 'tool'}},
                {name = 'curved boundary hit', speed = 0, straight = false, d = 1.2, hit = {kind = 'boundary', part = 'tool'}},
                {name = 'straight=true tool hit', speed = 0, straight = true, d = 1.2, hit = {kind = 'stationary', part = 'tool'}}
            }
            for _, c in ipairs(hardCases) do
                local gh, _, _, _, pop = makeGuardEnv({speedMs = c.speed})
                gh.probe = function(self)
                    self.curved = not c.straight
                    return c.d, c.hit
                end
                assert(not gh:update(true, c.straight, nil, false))
                assert(pop() == 0, c.name .. ' must command 0 km/h immediately')
                if c.speed == 0 then
                    assert(gh.blockedSince == 1000, c.name .. ' must latch blockedSince at standstill')
                end
            end

            -- (f) Proximity sensor at 1.4 m overrides relaxed curved tool sweep at 1.3 m!
            local gs, ss, _, _, pop = makeGuardEnv({speedMs = 0})
            gs.probe = function(self) self.curved = true; return 1.3, {kind = 'stationary', part = 'tool'} end
            ss.proximityController.lastContact = {time = g_time, forward = true, distance = 1.4, stopped = false}
            assert(not gs:update(true, false, nil, false))
            assert(pop() == 0 and gs.blockedSince == 1000, 'sensor at 1.4 m must override curved tool sweep')
            g_time = g_time + 4000
            ss.proximityController.lastContact.time = g_time
            local blk, mov, repD = gs:update(true, false, nil, false)
            assert(blk and not mov and math.abs(repD - 1.4) < 0.01 and gs.hit == nil,
                    'persistent sensor block must report 1.4 m and clear stale tool sweep hit')
        end

        -- 5. End-to-end monitor() -> onObstruction() -> interruptMain() -> downstream() -> rejoinAt()
        --    on a blocked 98.2 deg headland bend (mirroring real-game log lines 6992-6997):
        --    persistent stationary tool obstruction at 0.85 m halts rig, triggers cross-bend rejoin,
        --    and transitions cleanly into STOPPING_TO_REALIGN on the outgoing straight without aborting!
        do
            local s, v, r, course = makeBendRecovery({bendDeg = 98.2, radius = 12.1, bendSteps = 20, outLen = 50, outStep = 5})
            local stopIx = course.bendStartIx + 12
            local wp = course:getWaypoint(stopIx)
            local heading = math.atan2(-wp.dz, wp.dx)
            course.lastPassedIx, course.currentIx = stopIx, stopIx + 5
            s.ppc.getRelevantWaypointIx = function() return stopIx + 1 end
            s.ppc.getCurrentWaypointIx = function() return stopIx + 5 end
            v.pose = {x = wp.x, y = -wp.z, t = heading, tTrailer = heading - math.rad(20)}
            v.noReverse = true
            v.rolling = false
            v.lastSpeedReal = 0
            local sx, sy = wp.x, -wp.z
            v.checkFn = function(p)
                local dist = math.sqrt((p.x - sx) ^ 2 + (p.y - sy) ^ 2)
                if dist >= 0.85 then return false, {kind = 'stationary', part = 'tool'} end
                return true
            end
            g_time = 1000
            r:monitor(true)
            assert(s.speed == 0 and r.guard.blockedSince == 1000 and s.state == s.states.WORKING)
            g_time = 2800
            r:monitor(true)
            assert(s.state == s.states.RECOVERY_HOLD and r.action == 'rejoin' and r.nextIx and r.nextIx > course.bendEndIx,
                    'persistent bend obstruction must enter cross-bend rejoin instead of failing')
            assert(r.coverage.ix == r.nextIx and r.coverage:pendingCount() > 0)
            advance(s)
            assert(not v.stopped and s.state == s.states.STOPPING_TO_REALIGN and
                    s.turnContext.turnEndWpIx == r.rejoin.origin and s.turnContext.forwardOnlyRecovery)
        end
    end)
    restoreSweep()
    assert(ok, err)
end)

print(string.format('Fieldwork recovery: %d passed',count))
