-- Lua 5.1, run from the repository root. Replace the game scene and
-- equipment readings. Keep the generator, work sweep, hitch model,
-- reverse stop selector and runtime corner preflight in this test.
for _,dir in ipairs({'','test/','util/','pathfinder/','geometry/','courseGenerator/',
        'courseGenerator/genetic/','courseGenerator/geometry/'}) do
    package.path = package.path .. ';scripts/' .. dir .. '?.lua'
end
dofile('scripts/courseGenerator/test/require.lua')
Logger.log = function() end
g_time = 0
CpUtil = {infoVehicle=function() end}
CpVehicleSettings = {
    isSmartRaise=function() return true end, isSmartLower=function() return true end,
    raiseLate=function() return false end, lowerEarly=function() return false end
}
CpCourseGeneratorSettings = {HEADLAND_CORNER_MANUAL=2}
AIUtil = {
    getSteeringParameters=function(v) return v.rig.towLength > 0,v.rig.towLength end,
    getTurningRadius=function(v) return v.rig.requiredRadius end,
    canBackAtHeadland=function(v) return v.rig.canReverse end,
    getOffsetForTowBarLength=function(r,t) return math.sqrt(r*r+t*t)-r end
}
CpFieldDemand = {create=function(v) return {kind=v.kind} end}
overlapBox = function() error('unexpected scene query') end
dofile('scripts/ai/strategies/CpFieldWorkCoverage.lua')
dofile('scripts/ai/util/CpArcWorkCheck.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
dofile('scripts/ai/util/CpFieldRouteCheck.lua')
dofile('scripts/ai/strategies/CpFieldArcController.lua')

local function yes() return true end
local function needed() return true,'needed' end
local function noop() end
local function vehicle(width,tow,kind)
    local rig = {width=width,overlap=0.07,radius=10,requiredRadius=10,towLength=tow,
            canReverse=true,toolOffsetX=0,frontMarker=-5.2,backMarker=-18.4,
            frontExtent=4,backExtent=-18.4,rigLength=22.4,boundaryMode='smart',margin=0}
    local g = {direction=1,hitchX=0,hitchZ=tow>0 and -2.6 or 0,turnRadius=10,
            reach=16,tool=tow>0,axleLength=math.max(0,tow-2.6),towLength=tow,
            boxes={{front=4,back=-4,left=2,right=-2},
                   {front=0,back=-15,left=width/2,right=-width/2,trailer=tow>0}}}
    return {rig=rig,geometry=g,kind=kind or 'plow',isServer=true,getCpSettings=noop,
            guard={holes={},checkPose=yes,allowsContact=needed},clear=yes}
end
function CpRigSweep:init(v)
    self.geometry,self.available,self.checkPose,self.reset = v.geometry,true,v.clear,noop
end
function CpFieldBoundaryGuard(v) return v.guard end
CpActiveWorkAreas = {}
function CpActiveWorkAreas.read(v,g,mode)
    local width = v.rig.width
    local report = {valid=2,total=2,degenerate=0,disabled=0,auxiliary=0,quality='fixture',
            complete=true,folded=v.folded,consuming=v.consuming}
    local areas = {}
    for i=1,2 do
        areas[i] = {x=(i-2)*width/2,z=-9-g.hitchZ,ax=width/2,az=0,bx=0,bz=1.5,
                det=width/2*1.5,kind=v.kind,trailing=g.tool}
    end
    return areas,nil,report
end

local rectangle = {{x=0,y=0},{x=200,y=0},{x=200,y=160},{x=0,y=160}}
local function generate(v,mode,clockwise,boundary,passes)
    local field = CourseGenerator.Field('corner regression',1,boundary or rectangle)
    local rig = v.rig
    local ctx = CourseGenerator.FieldworkContext(field,rig.width,rig.radius,passes or 1)
    ctx:setHeadlandClockwise(clockwise):setStartLocation(90,0):setFieldCornerRadius(7)
    local check = CpFieldRouteCheck(v,rig,field:getBoundary())
    if mode == 'manual' then
        ctx:setHeadlandsWithRoundCorners(1)
    else
        ctx.cornerPolicy = {width=rig.width,towLength=rig.towLength,requiredRadius=rig.requiredRadius,
                canReverse=rig.canReverse,preferSharp=mode=='sharp',checkBends=true,routeCheck=check}
    end
    local course = setmetatable({logger=Logger('test')},CourseGenerator.FieldworkCourse)
    course:_setContext(ctx)
    assert(course:generateHeadlands()~=false and course:getNumberOfHeadlands()==(passes or 1))
    local path = CourseGenerator.HeadlandConnector.connectHeadlandsFromOutside(
            course:getHeadlands(),ctx.startLocation,rig.width,rig.radius)
    local marks = {}
    for i,p in ipairs(path) do
        if p:getAttributes():isHeadlandTurn() and p:getAttributes():getHeadlandPassNumber()==1 then
            assert(i>1 and i<#path)
            assert((p.dA<0)==clockwise,'concave corner')
            marks[#marks+1]=p
        end
    end
    return marks,check,path
end

local function count(v,mode,cw,expected,boundary)
    local marks,check,path = generate(v,mode,cw,boundary)
    if #marks ~= expected then
        for k,n in pairs(check.decisions or {}) do print(k,n) end
        for k,n in pairs(check.reasons or {}) do print(k,n) end
        error(string.format('%s, cw=%s, %d marks, expected %d',mode,tostring(cw),#marks,expected))
    end
    return marks,check,path
end
for _,cw in ipairs({true,false}) do
    for _,mode in ipairs({'auto','sharp','manual'}) do
        local v = vehicle(9,10.2)
        v.folded = true
        local marks,check = count(v,mode,cw,mode=='manual' and 0 or 4)
        for _,m in ipairs(marks) do
            assert(m:getAttributes().cpPreviewUncertain,'folded turn must be checked live')
            assert(math.abs(math.abs(m.dA)-math.pi/2)<0.001,'rounded tangent')
        end
        v.rig.canReverse=false
        count(v,mode,cw,0)
    end
end

-- As in the 80 degree field-41 turn, the folded profile spans the entire
-- work width, while the unshortened reverse would enter a protected verge.
local angle = math.rad(80)
local trap = {{x=0,y=0},{x=200,y=0},{x=200+160/math.tan(angle),y=160},{x=0,y=160}}
local apex = 200-4.5*math.tan(angle/2)
local function verge(_,p)
    if p.x>190 and p.y<4.7 and math.abs(p.t-angle)<0.15 then
        return false,{kind='boundary',reason='crop'}
    end
    return true
end
local function firstCorner(marks)
    for _,p in ipairs(marks) do
        if math.abs(p.x-apex)<0.05 and math.abs(p.y-4.5)<0.05 then return p end
    end
end
local trailer = vehicle(9,10.2)
trailer.folded,trailer.guard.checkPose=true,verge
local marked,check,connected = generate(trailer,'auto',false,trap)
local first = assert(firstCorner(marked),'80 degree corner reverted to an arc')
assert(first:getAttributes().cpPreviewUncertain and check.profileFolded)
local outer,_,multi = generate(trailer,'auto',false,trap,4)
assert(firstCorner(outer) and #multi>#connected,'lost outer turn when connecting four passes')
trailer.consuming=true
assert(not firstCorner(generate(trailer,'auto',false,trap)),'unverified fold shortening')
trailer.consuming=false
trailer.guard.checkPose=function(_,p)
    if p.x>190 and p.y<12 and math.abs(p.t-angle)<0.15 then
        return false,{kind='boundary',reason='terrain step'}
    end
    return true
end
assert(not firstCorner(generate(trailer,'auto',false,trap)),'terrain step')
trailer.guard.checkPose=yes
trailer.clear=function(_,p)
    if p.x>190 and p.y<14 and math.abs(p.t-angle)<0.15 then
        return false,{kind='stationary'}
    end
    return true
end
assert(not firstCorner(generate(trailer,'sharp',false,trap)),'blocked exit')

local lShape={{x=0,y=0},{x=200,y=0},{x=200,y=80},{x=100,y=80},{x=100,y=160},{x=0,y=160}}
count(vehicle(6,0,'roller'),'sharp',true,4)
count(vehicle(7,8,'cultivator'),'auto',false,5,lShape)
local round = {}
for _,center in ipairs({{165,35,-90},{165,125,0},{35,125,90},{35,35,180}}) do
    for a=center[3],center[3]+90,5 do
        round[#round+1] = {x=center[1]+35*math.cos(math.rad(a)),y=center[2]+35*math.sin(math.rad(a))}
    end
end
count(vehicle(6,0,'roller'),'auto',true,0,round)
count(vehicle(7,8,'weeder'),'sharp',false,0,round)

-- A square handoff on either side must leave a 0.90 m single-sided
-- overlap. The 7.50 m working front and 5.20 m marker are distinct.
local straight = CpArcWorkCheck.straightProfile(
        CpArcWorkCheck.measure(trailer,trailer.geometry,9,'preview'),trailer.geometry,9,0)
for _,sign in ipairs({-1,1}) do
    local lift,last = CpFieldRouteCheck.projectedLift(trailer.rig,straight,sign*math.pi/2,0,20)
    assert(math.abs(lift-3.9)<1e-6 and math.abs(last+3.6)<1e-6)
end

-- A skewed headland can put the lift reference beyond the vertex.
-- The fallback "raise late" marker must not add the entire trailer length.
for _,deg in ipairs({-145,-140,-40,-35,35,40,140,145}) do
    local t = math.rad(deg)
    local extra = 4.5*math.abs(math.cos(t)/math.sin(t))
    local v = vehicle(9,10.2)
    local profile = CpArcWorkCheck.straightProfile(
            CpArcWorkCheck.measure(v,v.geometry,9,true),v.geometry,9,0)
    local lift = CpFieldRouteCheck.projectedLift(v.rig,profile,t,extra,20)
    local expected = 7.5 + math.min(0,(4.5*math.abs(math.cos(t))-3.6)/math.abs(math.sin(t)))
    assert(math.abs(lift-expected)<1e-6,'skew lift at '..deg)
    local corner = {x=0,z=0,t=0,u=t,entry=20,exit=20}
    local ok,why,plan = CpFieldRouteCheck.checkCornerClearance(corner,v.rig,profile,CpRigSweep(v),
            v.guard,true,true,true,true,needed)
    assert(ok and math.abs(plan.lift-expected)<1e-6 and plan.stopLift<=plan.lift+0.350001,
            'skew stop at '..deg..': '..tostring(why))
end

-- Convert the connected ring to the same work waypoints read at runtime.
-- A live check must use the opened tool. The folded allowance is not saved.
g_currentMission = {mock=true,terrainRootNode=1}
getTerrainHeightAtWorldPos = function() return 0 end
dofile('scripts/Waypoint.lua')
dofile('scripts/Course.lua')
dofile('scripts/courseGenerator/CpDemandPlanner.lua')
local course = setmetatable({waypoints={},headlandClockwise=false,getOffset=function() return 0 end},Course)
for i,p in ipairs(connected) do course.waypoints[i] = Waypoint.initFromGeneratedWp(p) end
local ix = first.ix
assert(course:isTurnStartAtIx(ix-1) and course:isHeadlandTurnAtIx(ix))
local tc = {turnEndWpIx=ix,beforeTurnStartWp=course:getWaypoint(ix-2),turnStartWp=course:getWaypoint(ix-1),
        turnEndWp=course:getWaypoint(ix),afterTurnEndWp=course:getWaypoint(ix+1),
        frontMarkerDistance=-5.2,backMarkerDistance=-18.4}
local strategy = {demand={reader={kind='plow'}},workWidth=9,settings={},debug=noop,isTurnOnFieldActive=yes}
local arcs = setmetatable({s=strategy,course=course,vehicle=trailer,rig=trailer.rig,
        mode=1,boundaryMode='smart',margin=0},CpFieldArcController)
trailer.clear,trailer.guard.checkPose=yes,verge
assert(arcs:cornerPlan(tc)==nil,'folded tool at runtime')
trailer.folded=false
local plan = assert(arcs:cornerPlan(tc),'no live plan')
assert(not plan.blocked and not plan.interrupted and plan.shortening>0.5 and plan.shortening<1.5)
assert(plan.lift>4 and plan.lift<5,'wrong 80 degree tractor lift station')
assert(math.abs(plan.stopLift-plan.lift-0.35)<1e-6)
trailer.guard.checkPose = function(_,p)
    if p.x>apex+plan.lift+0.1 and p.y<5 then return false,{kind='boundary',reason='crop'} end
    return true
end
local limited = assert(arcs:cornerPlan(tc))
assert(not limited.interrupted and not limited.blocked and limited.stopLift==limited.lift)
trailer.guard.checkPose = function(_,p)
    if p.x>apex+2 and p.y<5 then return false,{kind='boundary',reason='crop'} end
    return true
end
local early = assert(arcs:cornerPlan(tc),'missing early stop')
assert(not early.blocked and early.interrupted and early.lift<plan.lift and early.stopLift==early.lift)
assert(math.abs(early.lift-(5.2-4.5+4.5/math.tan(angle)))<0.01)
trailer.guard.checkPose = yes
trailer.clear = function(_,p)
    if p.y>15 then return false,{kind='stationary'} end
    return true
end
local unsafe = assert(arcs:cornerPlan(tc))
assert(unsafe.blocked and unsafe.reason:find('stationary'))
local savedClear=trailer.clear
trailer.clear=function() return false,{kind='unknown',reason='scene query failed'} end
local uncertain=assert(arcs:cornerPlan(tc))
assert(uncertain.blocked and uncertain.interrupted and uncertain.lift<=early.lift+0.001)
trailer.clear=savedClear
arcs.mode=2
assert(not arcs:cornerPlan(tc),'manual mode must retain manual geometry')
arcs.mode=1
strategy.demand.reader.kind='sow'
assert(not arcs:cornerPlan(tc),'material application must not use soil-tool takeover')

-- An existing rounded assignment should keep its original indices while
-- the driver runs a private tangent reference with the same safe station.
MathUtil = {
    vector2Length=function(x,z) return math.sqrt(x*x+z*z) end,
    vector2Normalize=function(x,z) local d=math.sqrt(x*x+z*z) return x/d,z/d end,
    getPointPointDistance=function(x,z,a,b) return MathUtil.vector2Length(x-a,z-b) end,
    getYRotationFromDirection=math.atan2
}
CpUtil.debugVehicle=noop
CpActiveWorkAreas.signature=function() return 'setup',true end
CpVehicleSettings.getTurnBoundaryMode=function() return 'smart' end
CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode=function() return 1 end
CpHeadlandPlanner={measure=function(v) return v.rig end}
TurnContext=function() return {} end
CourseTurn=function() return {} end
local v = vehicle(9,10.2)
local _,_,old = generate(v,'manual',false,trap)
local points = {}
for i,p in ipairs(old) do points[i] = Waypoint.initFromGeneratedWp(p) end
local saved = Course(v,points,false)
saved.headlandClockwise,saved.cpFieldGenerated,saved.cpWorkArea=false,true,{}
v.getChildVehicles=function() return {} end
v.guard.insideWorkMargin,v.guard.allowsWork,v.guard.checkPose=yes,yes,verge
local lastLog
local s = {vehicle=v,course=saved,fieldWorkCourse=saved,settings={},workWidth=9,startWaypointIx=1,
        courseGeneratorSettings={multiTools={getValue=function() return 1 end},narrowField={getValue=noop}},
        demand={reader={kind='plow',sample=function() return 'needed' end},audit={record={},registerArc=yes}},
        ppc={getCourse=function() return saved end,setShortLookaheadDistance=noop},
        state=1,states={WORKING=1,TURNING=2},recovery={},isBeingHeld=noop,isTurnOnFieldActive=yes,
        getFrontAndBackMarkers=function() return -5.2,-18.4 end,setFrontAndBackMarkers=noop,
        resetApproachOffset=noop,updateFieldworkOffset=noop,getTurnEndSideOffset=noop,getTurnEndForwardOffset=noop,
        setMaxSpeed=noop,raiseImplements=noop,info=function(_,fmt,...) lastLog=string.format(fmt,...) end}
local controller = CpFieldArcController(s)
local bend = assert(controller.bends[1])
local start = bend.first-4
local wp = saved:getWaypoint(start)
s.ppc.getCurrentWaypointIx=function() return bend.first end
s.ppc.getRelevantWaypointIx=function() return start end
function CpRigSweep:currentPose() return {x=wp.x,y=-wp.z,t=0,tTrailer=0} end
for _=1,500 do
    controller:update(16)
    if s.state==s.states.TURNING or controller.active or controller.failure then break end
end
assert(s.state==s.states.TURNING,lastLog or 'arc review did not finish')
assert(s.turnContext.turnStartWpIx==bend.first and s.turnContext.turnEndWpIx==bend.last)
assert(s.turnContext.arcReference:isHeadlandTurnAtIx(3) and not saved:isHeadlandTurnAtIx(bend.first))
assert(math.abs(s.turnContext.cpCornerPlan.lift-plan.lift)<0.05)
assert(math.abs(s.turnContext.cpCornerPlan.shortening-plan.shortening)<0.05)
assert(math.abs(s.turnContext.cpCornerPlan.stopLift-plan.stopLift)<0.05)

-- The notice identifies the highest confirmed risk, retaining its site.
local function review(risk,kind)
    local path = Polyline({{x=0,y=0},{x=1,y=0},{x=2,y=0}})
    path[2]:getAttributes().clearanceRisk = risk
    local audit = CpFieldRouteCheck(vehicle(9,10.2),trailer.rig,rectangle)
    local i,level,links,reason = audit:review(path,false)
    assert(i==(risk and 2 or nil) and level==(risk or 0) and links==0 and reason==kind)
end
review(nil,nil)
review(1,'review')
review(2,'stationary')
review(3,'island')
local strict = vehicle(6,0,'roller')
strict.rig.boundaryMode = 'strict'
local path = Polyline({{x=150,y=30},{x=195,y=30},{x=210,y=30}})
path[2]:getAttributes():setRowEnd(true)
local i,risk,_,kind = CpFieldRouteCheck(strict,strict.rig,rectangle):review(path,false)
assert(i==2 and risk==1 and kind=='boundary')
print('fieldwork_corners OK')
