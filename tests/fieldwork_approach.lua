-- Run from the repository root, Lua 5.1. Exercise the real hitch integrator,
-- turn geometry, entry scoring, route acceptance and approach dispatch.
dofile('scripts/CpObject.lua')
local function yes() return true end
local function no() return false end
local function noop() end
local tested=0
local function check(value,name) assert(value,name) tested=tested+1 end
local function node(x,y,t)
    return {x=x,y=y,z=-y,t=t or 0,getPosition=function(self) return self.x,0,self.z end}
end
local function shift(p,side,along)
    return node(p.x+along*math.cos(p.t)-side*math.sin(p.t),p.y+along*math.sin(p.t)+side*math.cos(p.t),p.t)
end
function getWorldTranslation(p) return p.x,0,p.z end
function worldToLocal(p,x,_,z)
    local dx,dy=x-p.x,-z-p.y
    return dy*math.cos(p.t)-dx*math.sin(p.t),0,dx*math.cos(p.t)+dy*math.sin(p.t)
end
function localToLocal(a,b) return worldToLocal(b,getWorldTranslation(a)) end
function localDirectionToWorld(p) return math.cos(p.t),0,-math.sin(p.t) end
function localDirectionToLocal(a,b) return math.sin(a.t-b.t),0,math.cos(a.t-b.t) end
function localToWorld(p,x,_,z) return getWorldTranslation(shift(p,x,z)) end
CpDebug,CpUtil,Utils,VariableWorkWidth,AIDriveStrategyFieldCourse={},{},{overwrittenFunction=noop},{},{}
dofile('scripts/util/CpMathUtil.lua')
AIUtil={getSteeringParameters=function(v) return true,v.g.towLength end}
WorkWidthUtil={getAIMarkers=function(o)return o.left,o.right,o.back end}
CpDemandPlanner={isWorkEdge=function(c,i) return i>0 and i<#c.points and not c.points[i].connector end}
local function course(points)
    return {points=points,getWaypoint=function(self,i)return self.points[i]end,
        getWaypointPosition=function(self,i) return getWorldTranslation(self.points[i]) end,
        getNumberOfWaypoints=function(self) return #self.points end,
        isReverseAt=function(self,i) return self.points[i].rev end,
        getDistanceBetweenWaypoints=function(self,i,j) return self.points[j].x-self.points[i].x end,
        isTurnStartAtIx=function(self,i)return self.points[i].isTurn end,
        isHeadlandTurnAtIx=no,
        setNodeToWaypoint=function(self,out,i)
            local p=self.points[i]
            out.x,out.y,out.z,out.t=p.x,p.y,p.z,p.t
        end}
end
Course={createFromNode=function(v,n,_,first,last,step,rev)
    assert(not rev and last>first)
    return course({shift(n,0,first),shift(n,0,last)})
end}
dofile('scripts/ai/util/CpRigSweep.lua')
-- No game scene. Keep checkSegment and advance, stub only pose observations.
function CpRigSweep:init(v,stay)
    assert(stay)
    self.vehicle,self.geometry,self.available,self.samples=v,v.g,true,0
end
function CpRigSweep:reset() self.samples=0 end
function CpRigSweep:currentPose()return self.vehicle.pose end
function CpRigSweep:checkPose(p)
    if self.vehicle.block then return self.vehicle.block(p) end
    return true
end
dofile('scripts/ai/turns/WorkStartHandler.lua')
dofile('scripts/ai/turns/CpCornerApproach.lua')
dofile('scripts/ai/strategies/CpFieldWorkRecovery.lua')
dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')
Gear={Forward=1}
State3D=function(x,y,t)return node(x,y,t)end
dofile('scripts/pathfinder/Dubins.lua')
local function rig(length,angle,width,offset,front,pose)
    local p=pose or node(0,0)
    p.tTrailer=p.t+math.rad(angle)
    local v={pose=p,getAIDirectionNode=function(self)return self.pose end}
    local trailing=length>0
    local hitch=trailing and shift(p,0,-2) or p
    if trailing then hitch.t=p.tTrailer end
    local obj={rootNode=hitch,getAttacherVehicle=function()return v end}
    obj.left=shift(hitch,offset+width/2,front+(trailing and 2 or 0))
    obj.right=shift(hitch,offset-width/2,front+(trailing and 2 or 0))
    obj.back=shift(hitch,offset,front-length-1)
    v.objects={v,obj}
    v.getChildVehicles=function(self)return self.objects end
    v.g={vehicle=v,tool=trailing and obj or nil,axleLength=length,hitchZ=trailing and -2 or 0,
        hitchX=0,turnRadius=10,towLength=length+2,reach=math.max(width,length+5)}
    local s=setmetatable({vehicle=v,frontMarkerDistance=front,backMarkerDistance=front-length-1,
        workWidth=width,turningRadius=10,getImplementLowerEarly=yes,isTurnOnFieldActive=yes,
        turnNodes={entryCheck=node(0,0)},resetApproachOffset=noop,info=noop,debugSparse=function(_,_,why)error(why)end,
        getWorkStartApproachOffset=function()return -12 end,alignmentAttempts=1,
        states=AIDriveStrategyFieldWorkCourse.myStates,startCourseToWorkStart=function(self,c) self.accepted=c end},
        AIDriveStrategyFieldWorkCourse)
    s.recovery=setmetatable({s=s,vehicle=v,guard={reset=noop},cancelSearch=noop},CpFieldWorkRecovery)
    local function target(n,i)
        local wp=shift(n,offset,0)
        s.turnContext={turnEndWp=wp,turnEndWpIx=i or 4,workStartNode=n,forwardOnlyRecovery=true}
        s.recovery.rejoin={corner=s.turnContext,ix=i or 4,origin=i or 4,start=wp,alternatives=0}
        return n
    end
    return s,target,obj
end

-- Measured offsets and heading close to the first missed re-entry in the
-- log. Validate both directions. The selected cubic must move forward.
setmetatable(Course,{__call=function(_,vehicle,points) return course(points) end})
for _,sign in ipairs({-1,1}) do
    local start=node(0,sign*.38,math.rad(sign*9))
    local s,target=rig(10,sign*-50,9,0,-5.2,start)
    local short=s:inspectCornerEntry(target(node(5,0)),4)
    check(short.nearLine and not short.pull,'insufficient local correction')
    local corrected=s:inspectCornerEntry(target(node(30,0)),4)
    check(corrected.points and corrected.pull and corrected.yaw<3,'local correction instead of a loop')
    s:planWorkStartApproach()
    local x=-1
    for _,p in ipairs(s.accepted.points) do
        assert(not p.rev and p.x>x)
        x=p.x
    end
    check(s.recovery.rejoin.corner.approachBudget.pull==1,'correction budget')
    s.vehicle.block=function(p)
        if p.x>1.5 and p.x<3 then return false,{kind='stationary',part='tool'} end
        return true
    end
    local blocked=s:inspectCornerEntry(target(node(30,0)),4)
    check(not blocked.pull and blocked.canDetour,'swept cubic detects obstruction')
end

-- The terminal leg ends at the actual lowering line, without the appended
-- tracking extension. A long trailer must be given more room than a rigid tool.
for _,angle in ipairs({-32,-14,14,32}) do
    for _,width in ipairs({3,9,15,28}) do
        for _,offset in ipairs({-0.4,0,0.7}) do
            local s,target=rig(10,angle,width,offset,-5)
            local short=s:inspectCornerEntry(target(node(-2,0)),4)
            local long=s:inspectCornerEntry(target(node(36,0)),4)
            check(not short.aligned and short.run==3,'short approach')
            check(long.pull and long.yaw<3 and math.abs(long.toolX)<=.2,'long approach')
            s:planWorkStartApproach()
            check(s.accepted and s.recovery.rejoin.corner.approachBudget.pull==1,'use straight pull')
            local small,goal=rig(2,angle,width,offset,-3)
            check(small:inspectCornerEntry(goal(node(6,0)),4).pull,'short axle')
        end
    end
end
for _,front in ipairs({-3,3}) do
    local s,target,obj=rig(0,0,8,0.1,front)
    local m=s:inspectCornerEntry(target(node(20,0)),4)
    check(m.pull and math.abs(m.run-(20-front))<1e-6,'rigid leading marker')
    obj.left=shift(s.vehicle.pose,1,front)
    check(not s:inspectCornerEntry(target(node(20,0)),4).pull,'unbalanced sections')
    local other={rootNode=s.vehicle.pose,left=shift(s.vehicle.pose,4.1,front),right=shift(s.vehicle.pose,0,front)}
    s.vehicle.objects[3]=other
    check(s:inspectCornerEntry(target(node(20,0)),4).pull,'combined centre')
    other.rootNode=node(0,0,math.rad(4))
    check(not s:inspectCornerEntry(target(node(20,0)),4).pull,'other attachment yaw')
end

-- Rounded logged headings and relative distances, not recorded in-game
-- routes. Rebuild left-straight-left paths rather than assuming a path length.
for _,row in ipairs({{1.7,3,50},{8.2,8,19},{13.2,12.9,14}}) do
    local behind,run,angle=unpack(row)
    local start=node(0,0)
    local goal=node(-behind,0)
    local path=assert(DubinsSolver({DubinsSolver.PathType.LSL}):solve(start,goal,10))
    local pts=path:getWaypoints(start,10)
    for _,p in ipairs(pts) do p.z=-p.y end
    pts[#pts+1]=goal
    local route=course(pts)
    local s,target=rig(10,-angle,9,0,-5.2)
    local n=target(node(-behind+run-5.2,0))
    local m=s:inspectCornerEntry(n,4,route)
    check(m.rotation>340 and m.travel>60 and math.abs(m.run-run)<.001,'measured LSL and real run-in')
    check(not s:clearRecoveryApproach(route,n) and not s.recovery.rejoin.corner.approachBudget,
        'misaligned LSL cannot consume approach distance')
    local rigid,fixed=rig(0,0,4,0,2)
    local targetNode=fixed(node(-behind+run+2,0))
    local loop=rigid:inspectCornerEntry(targetNode,4,route)
    check(loop.reason=='unproductive staging loop','unneeded circle with rigid tool')
    if behind>8 then
        local bypass,at=rig(0,0,18,0,2)
        local dest=at(node(-behind+4,0))
        for _,type in ipairs({'boundary','stationary'}) do
            bypass.vehicle.block=function(p)
                if math.abs(p.y)<1 and math.abs(p.x+behind/2)<0.6 then return false,{kind=type,part='tractor'} end
                return true
            end
            local m=bypass:inspectCornerEntry(dest,4,route)
            check(m.aligned and m.rotation>340 and m.distance>70,'actual obstruction warrants detour')
        end
        check(bypass:clearRecoveryApproach(route,dest),'one verified bypass fits')
        check(not bypass:clearRecoveryApproach(route,dest),'repeating the same detour exceeds corner budget')
    end
    route.points[2].rev=true
    check(not rigid:clearRecoveryApproach(route,targetNode),'no curved reverse')
end

-- A 3 degree centre-line check alone misses the leading wing. A longer
-- clear straight fixes that case, without relaxing either live threshold.
for _,w in ipairs({9,28}) do
    local long,n=rig(10,14,w,0,-5.2)
    local short=long:inspectCornerEntry(n(node(15.47-5.2,0)),4)
    check(not short.pull and short.yaw>3,'leading wing crosses while yaw still excessive')
    local ok=long:inspectCornerEntry(n(node(18-5.2,0)),4)
    check(ok.pull and ok.tip<=WorkStartHandler.maxStartOverrun,'project actual leading wing')
    local near,goal=rig(10,0,w,0,-5.2)
    goal(node(.7-5.2,0))
    near:planWorkStartApproach()
    check(near.accepted and not near.recovery.rejoin.corner.approachBudget.search,'short aligned run-in')
    local backwards=course({node(0,0),node(-1,0),node(-2,0),node(10,0)})
    local reverse=near:inspectCornerEntry(goal(node(30,0)),4,backwards)
    check(not reverse.aligned and reverse.reason=='backward displacement on forward route','missing reverse flag')
end

-- A long lateral diversion with a straight finish around a real obstruction
-- is permissible. An unknown or blocked pose on the route itself is not.
local s,target=rig(0,0,4,0,2)
local points={node(0,0)}
for _,p in ipairs({{10,0},{15,8},{22,10},{30,7},{35,0},{42,0}}) do points[#points+1]=node(unpack(p)) end
local detour=course(points)
local endNode=target(node(49,0))
s.vehicle.block=function(p)
    if p.x>16 and p.x<30 and p.y<3 then return false,{kind='boundary',reason='island'} end
    return true
end
check(s:clearRecoveryApproach(detour,endNode),'island detour')
for _,kind in ipairs({'unknown','moving','stationary','boundary'}) do
    s.vehicle.block=function(p)
        if p.x>=43 then return false,{kind=kind,part='tool'} end
        return true
    end
    check(not s:clearRecoveryApproach(detour,endNode),'unsafe run-in '..kind)
end

-- The alignment proof can pick a point beyond the first 2 m of empty lane.
-- No progress is recorded while looking for or driving to a candidate.
local a,goal=rig(10,19,9,0,-5.2)
local waypoints={}
for i=1,12 do
    local p=node((i-1)*5-7,0)
    p.angle,p.dx,p.dz=90,1,0
    waypoints[i]=p
end
a.fieldWorkCourse=course(waypoints)
a.recovery.main=a.fieldWorkCourse
goal(waypoints[1],1)
local r=a.recovery.rejoin
a.state=a.states.STOPPING_TO_REALIGN
a.requestWorkStartRealignment=function(self,c,ix)
    self.turnContext.turnEndWpIx=ix
    self.turnContext.turnEndWp=waypoints[ix]
    self.turnContext.workStartNode=waypoints[ix]
    self.alignmentAttempts=1
end
a:planWorkStartApproach()
check(r.ix>2 and r.pending and not r.from and not r.corner.approachBudget,'choose an attainable later point')
a:planWorkStartApproach()
check(a.accepted and r.corner.approachBudget.pull==1 and not r.corner.approachBudget.search,'no search for a goal behind')
waypoints[2].connector=true
check(not a.recovery:nearestEntry(r),'stop at connector')
waypoints[2].connector=false
a.demand={patchByIx={[1]=1,[2]=2}}
check(not a.recovery:nearestEntry(r),'keep task mask')
a.demand=nil
waypoints[2].isTurn=true
check(not a.recovery:nearestEntry(r),'no pull through next corner')
print(string.format('Corner approach: %d checks passed',tested))
