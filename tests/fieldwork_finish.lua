-- Run with Lua 5.1 from the repository root. Distances are measured
-- from the lift node. The swept tractor station is relative to the vertex.
dofile('scripts/CpObject.lua')
dofile('scripts/ai/turns/WorkEndHandler.lua')
dofile('scripts/field/CpDemandAudit.lua')
dofile('scripts/field/CpResumeRecord.lua')
dofile('scripts/field/CpResumeReview.lua')
local function noop() end
local function yes()return true end
local function no()return false end
local cases, position, vertex, stopped, approved, raised, gap, predicted, speed, passes
local vehicle = {getAIDirectionNode=function() return 3 end,raiseStateChange=noop}
local tool={aiImplementEndLine=function() raised=raised+1 end}
local tc, turn, strategy, ledger
WorkWidthUtil={getAIMarkers=function() return 4,nil,5 end}
function localToLocal(i)
    return 0,0,position+(i==4 and -5 or i==5 and -18 or 0)
end
function worldToLocal()return 0,0,vertex end
CpUtil={getName=function()return 'implement' end}
CpVehicleSettings={isSmartRaise=function(s)return s.smart end}
AIUtil={isStopped=function()return stopped end}
AIDriveStrategyCourse={}
VehicleStateChange={}
local function setup(w,angle)
    position,stopped,approved,raised,gap,predicted,speed,passes,g_time=0,false,false,0,nil,false,100,0,0
    vertex=w/2*(1-math.abs(math.cos(math.rad(angle))/math.sin(math.rad(angle))))
    tc={turnStartWpIx=10,turnEndWpIx=11,workEndNode=1,workStartNode=2,frontMarkerDistance=-5,
        cpCornerPlan={lift=3,stopLift=3.35},turnEndWp={getPosition=noop}}
    turn={guardedHeadland=true,turnContext=tc,getRaiseImplementNode=function()return 1 end,
        getLowerImplementNode=function()return 2 end}
    ledger={profile={},getWorkingExtents=function() return -4,-16 end,
        getWorkingProfile=function()return -6,-11 end,
        canFinishEarly=function() return approved,predicted,'test',vertex end,
        interrupt=function(_,ix,_,node)assert(ix==11);gap={ix=ix,node=node} end}
    strategy={settings={smart=true},workWidth=w,recovery={coverage=ledger},raiseControllerEvent=noop,
        demand={passed=function(_,ix)assert(ix==11);passes=passes+1 end}, getImplementRaiseLate=no,
        setMaxSpeed=function(_,v)speed=math.min(v,speed) end}
    return setmetatable({vehicle=vehicle,driveStrategy=strategy,objectsToRaise={[tool]=true},
        objectsAlreadyRaised={},nObjectsToRaise=1,nObjectsAlreadyRaised=0,logger={debug=noop,debugSparse=noop}},
        {__index=WorkEndHandler})
end
cases=0
local function step(handler,z,stop)
    position,stopped,g_time,speed=z,stop,g_time+75,100
    handler:raiseImplementsAsNeeded(1,turn)
end
for _,w in ipairs({2,4,6,9,12,18,36}) do
    for _,angle in ipairs({-112,-90,-80,40,65,80,90,98,120,140}) do
        local h=setup(w,angle)
        local target=vertex+3.35
        position=target-3
        assert(math.abs(h:distanceToLift(1,turn)-3)<1e-6)
        step(h,target-1,false)
        assert(raised==0 and speed>0 and speed<10)
        step(h,target-0.05,false)
        assert(speed==0 and raised==0)
        step(h,target,true)
        assert(raised==1 and h:allRaised() and gap and gap.node==nil and speed==0)
        h=setup(w,angle)
        predicted=true
        step(h,vertex+3,false)
        assert(raised==1 and gap and gap.node==1)
        h=setup(w,angle)
        approved=true
        step(h,vertex+2.8,false)
        assert(raised==1 and not gap)
        cases=cases+3
    end
end
-- The controller must recheck actual contact at rest even without
-- braking allowance. Never move past the stop to make up missing data.
for _,confirmed in ipairs({false,true}) do
    local stop=setup(9,80)
    tc.cpCornerPlan={lift=3,stopLift=3}
    step(stop,vertex+2.91,false)
    assert(speed==0 and not stop:allRaised())
    approved=confirmed
    step(stop,vertex+2.91,true)
    assert(speed==0 and stop:allRaised() and (gap==nil)==confirmed)
end
local h=setup(9,80)
tc.cpCornerPlan=nil
assert(math.abs(h:distanceToLift(1,turn)-vertex-6)<0.001)
ledger.getWorkingExtents=noop
assert(h:distanceToLift(1,turn)==5)
step(h,5,true)
assert(raised==1 and gap)
h=setup(9,80)
tc.cpCornerPlan={blocked=true,frontLimit=true,interrupted=true}
assert(h:distanceToLift(1,turn)==5)
step(h,5,true)
assert(raised==1 and gap and speed==0)
h=setup(9,80)
tc.arcReference={}
tc.cpCornerPlan={blocked=true,lift=0.5,interrupted=true}
step(h,vertex+0.5,true)
assert(raised==1 and passes==1 and not gap)
h=setup(9,80)
strategy.settings.smart=false
step(h,4,false)
assert(raised==0 and speed==100)
step(h,6,false)
assert(raised==1 and not gap)
h=setup(9,80)
ledger.profile.consuming=true
step(h,vertex+3.35,true)
assert(raised==0 and speed==100)
h=setup(9,80)
turn.getLowerImplementNode=function()return 6 end
step(h,vertex+3.35,true)
assert(raised==0 and speed==100)

-- An interrupted forecast is still pending after a save. It is eligible
-- for makeup only within the original task and after a matching soil read.
CpDemandPlanner={stripCount=function(n)return math.ceil(n) end}
local record=setmetatable({width=6,columns=3,offsets={-2,0,2},cells={[2]=4,[3]=4,[4]=3},
    byIx={[10]={x=0,z=0,dx=0,dz=1,count=1,length=8,base=0}},probes={},probeKeys={}},
    {__index=CpResumeRecord})
local audit=setmetatable({startIx=1,lastIx=20,course={},record=record,reader={contains=yes},
    width=6,gaps={}}, {__index=CpDemandAudit})
local forecast={startIx=10,endIx=11,step=1,rows={{}},x=0,z=0,dx=0,dz=1,
    probes={{x=0,z=0.5},{x=8,z=0.5}}}
audit:registerGap(forecast)
assert(#audit.gaps==1 and #record.probes==1 and record.cells[2]==5)
local function review(status,compatible,makeup,index)
    local r=setmetatable({record=record,boundary={sample=function()return status,'soil','token' end},
        sameDay=false,makeup=makeup,raw={canResumeTarget=compatible and yes or no},
        tokens={'token'},cells={},status={},remaining=0},{__index=CpResumeReview})
    r:inspect(index,0,0.5)
    return r
end
assert(review('needed',true,true,2).remaining==1)
assert(review('needed',true,true,3).remaining==0)
assert(review('needed',true,false,3).remaining==1)
assert(review('needed',true,false,4).remaining==0)
assert(review('done',true,true,2).cells[2]==3)
assert(review('unknown',true,false,2).unresolved)
assert(review('needed',false,false,2).unresolved)
print(string.format('Fieldwork finish: %d angled cases plus fallback and resume checks passed',cases))
