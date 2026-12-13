-- Stopped headland recovery only. Measure the same left/right markers as
-- WorkStartHandler, in the tractor and trailer frames of this particular rig.
-- The far end of StartRowOnly's tracking extension is never a lowering target.
CpCornerApproach = {}

local function delta(a,b)
    return math.atan2(math.sin(b-a),math.cos(b-a))
end

local function frame(g,p,towed)
    if not towed then return p.x,p.y,p.t end
    local c,s = math.cos(p.t),math.sin(p.t)
    return p.x+c*g.hitchZ-s*g.hitchX,p.y+s*g.hitchZ+c*g.hitchX,p.tTrailer
end

local function heading(node)
    local x,_,z = localDirectionToWorld(node,0,0,1)
    if not (x*x+z*z>0.01) then return nil end
    return math.atan2(-z,x)
end

local function trailing(g,object)
    if not g.tool then return false end
    for _=1,16 do
        if object==g.tool then return true end
        if not object or object==g.vehicle then return false end
        object=object.getAttacherVehicle and object:getAttacherVehicle()
    end
end

local function dimensions(vehicle,g,pose)
    local sections={}
    for _,object in pairs(vehicle:getChildVehicles()) do
        local left,right,back=WorkWidthUtil.getAIMarkers(object,true)
        if left then
            if not right then return nil end
            local trailer=trailing(g,object)
            if trailer==nil then return nil end
            local x,y,t=frame(g,pose,trailer)
            local yaw=object==vehicle and t or
                    (WorkStartHandler and WorkStartHandler.getWorkingHeadingWorld and
                    WorkStartHandler.getWorkingHeadingWorld(object, vehicle, left, right, back) or heading(object.rootNode))
            if not t or not yaw then return nil end
            local c,s=math.cos(t),math.sin(t)
            local function marker(node)
                local mx,_,mz=getWorldTranslation(node)
                local dx,dy=mx-x,-mz-y
                return {side=dy*c-dx*s,along=dx*c+dy*s}
            end
            sections[#sections+1]={trailer=trailer,angle=delta(t,yaw),back=back and marker(back),
                    marker(left),marker(right)}
        end
    end
    if #sections>0 then return sections end
end

local function projection(m,p)
    local dx,dy=p.x-m.x,p.y-m.y
    return dy*m.c-dx*m.s,dx*m.c+dy*m.s
end

-- Combined centre and the worst individual heading are checked independently.
local function aligned(m,pose)
    local side=projection(m,pose)
    local yaw=math.abs(delta(m.t,pose.t))
    local left,right,ahead=-math.huge,math.huge,-math.huge
    for _,section in ipairs(m.sections) do
        local x,y,t=frame(m.g,pose,section.trailer)
        local rel=delta(m.t,t)
        yaw=math.max(yaw,math.abs(delta(m.t,t+section.angle)))
        local dx=(y-m.y)*m.c-(x-m.x)*m.s
        local dz=(x-m.x)*m.c+(y-m.y)*m.s
        local c,s=math.cos(rel),math.sin(rel)
        for _,marker in ipairs(section) do
            local x0=dx+c*marker.side+s*marker.along
            left,right=math.max(left,x0),math.min(right,x0)
            if m.early then ahead=math.max(ahead,dz+c*marker.along-s*marker.side) end
        end
        if not m.early then
            if not section.back then return false,math.huge,math.deg(yaw),math.huge end
            ahead=math.max(ahead,dz+c*section.back.along-s*section.back.side)
        end
    end
    local center=(left+right)/2-m.offset
    return WorkStartHandler.withinTolerance(side,yaw,center),center,math.deg(yaw),ahead
end

local function capture(s,node,ix,sharedSweep)
    local turnOnField = s:isTurnOnFieldActive() == true
    local canReuse = sharedSweep and sharedSweep.vehicle == s.vehicle and
            (sharedSweep.stayOnField == nil or sharedSweep.stayOnField == turnOnField)
    local sweep = canReuse and sharedSweep or CpRigSweep(s.vehicle, turnOnField)
    if canReuse and sweep.reset then sweep:reset() end
    local g=sweep.geometry
    -- Keep an 'outside' boundary guard attached in permissive headland mode.
    if not sweep.boundary and not turnOnField then
        sweep.boundary=CpFieldBoundaryGuard(s.vehicle,g,'outside')
    end
    local pose=sweep.available and sweep:currentPose()
    local t=heading(node)
    if not pose or not t or g.incomplete or (g.tool and not pose.tTrailer) then return end
    local sections=dimensions(s.vehicle,g,pose)
    if not sections then return end
    local x,_,z=getWorldTranslation(node)
    local tc=s.turnContext
    local wp=ix==tc.turnEndWpIx and tc.turnEndWp or s.fieldWorkCourse:getWaypoint(ix)
    local offset=worldToLocal(node,wp:getPosition())
    local early=s:getImplementLowerEarly()
    local finish=-(early and s.frontMarkerDistance or s.backMarkerDistance)
    local m={sweep=sweep,g=g,pose=pose,sections=sections,x=x,y=-z,t=t,c=math.cos(t),s=math.sin(t),
            offset=offset,finish=finish,early=early,radius=math.max(1,s.turningRadius)}
    m.dx,m.dz=projection(m,pose)
    m.error=delta(t,pose.t)
    m.onLine=WorkStartHandler.withinTolerance(m.dx,m.error,0)
    m.nearLine=math.abs(m.error)<=math.rad(15) and math.abs(m.dx)<=math.min(s.workWidth/4,m.radius/8)
    return m
end

-- Before a path exists, rank run-ins using a tangent arc at this rig's
-- turning radius. This estimate only ranks candidates. The actual path,
-- arrival hitch angle and exact straight leg must pass separately.
local function requiredRun(m)
    local p=m.pose
    local angle=delta(p.t,m.t)
    local n=math.max(1, math.ceil(math.abs(angle)*m.radius/0.5))
    if n>384 then return nil end
    for _=1,n do
        local yaw=p.t+angle/n
        local a=p.t+angle/(2*n)
        local step=math.abs(angle)*m.radius/n
        p=CpRigSweep.advance(m.g,p,p.x+step*math.cos(a),p.y+step*math.sin(a),yaw)
    end
    -- Translate the model to the row, keeping the computed hitch angle.
    -- Add a bounded slack margin on sharp turns for long towed rigs so candidate
    -- ranking and staging do not hug the 3.0 deg knife-edge after pathfinder discretization.
    local slack = (m.g.axleLength and m.g.axleLength > 0 and math.abs(angle) > math.rad(30))
            and math.min(3.0, m.g.axleLength * 0.25) or 0
    p={x=m.x,y=m.y,t=m.t,tTrailer=p.tTrailer}
    for i=0,120 do
        local ready,_,_,tip=aligned(m,p)
        if ready then return i/2+math.max(0,tip-i/2+m.finish-WorkStartHandler.maxStartOverrun)+slack end
        p=CpRigSweep.advance(m.g,p,p.x+m.c/2,p.y+m.s/2,m.t)
    end
end

local function obstruction(hit)
    return hit and (hit.kind=='stationary' or hit.kind=='boundary')
end

local function runIn(m,start)
    local _,z=projection(m,start)
    m.run=m.finish-z
    if m.run < 0 then m.reason='past work line' return end
    -- A yawed wide toolbar can cross the work line with one wing well
    -- before its centre. If that happens, require alignment at the earlier
    -- pose too. Never extend the run-in to make an overshoot look feasible.
    local station=m.finish
    for _=1,4 do
        local x,y=m.x+m.c*station,m.y+m.s*station
        if (x-start.x)*math.cos(start.t)+(y-start.y)*math.sin(start.t)<-0.02 then
            m.reason='run-in behind staging pose'
            return
        end
        local arrival,_,hit=m.sweep:checkSegment(start,x,-y,true)
        if not arrival then
            m.hit,m.reason=hit,'run-in blocked'
            return
        end
        m.distance=m.distance or arrival.d or 0
        local ok,toolX,yaw,tip=aligned(m,arrival)
        m.toolX,m.yaw,m.tip=toolX,yaw,tip
        if not ok then m.reason='rig not aligned at lowering line' return end
        if tip<=WorkStartHandler.maxStartOverrun then m.aligned=true return end
        station=station-(tip-WorkStartHandler.maxStartOverrun)-0.03
        if station<z then break end
    end
    m.reason='leading marker past lowering line'
end

local function checkRoute(m,course,corner)
    local p=m.pose
    local start=p
    local rotation=0
    local n=course:getNumberOfWaypoints()
    if n<2 or n>768 then m.reason='invalid approach length' return end
    for i=1,n do
        if course:isReverseAt(i) then m.reason='reverse approach' return end
        local x,_,z=course:getWaypointPosition(i)
        if (x-p.x)*math.cos(p.t)-(z+p.y)*math.sin(p.t)<-0.02 then
            m.reason='backward displacement on forward route'
            return
        end
        local nextPose,_,hit=m.sweep:checkSegment(p,x,z,true)
        if not nextPose then m.hit,m.reason=hit,'approach blocked' return end
        rotation=rotation+math.abs(delta(p.t,nextPose.t))
        p=nextPose
    end
    local dx,dy=p.x-start.x,p.y-start.y
    local chord=math.sqrt(dx*dx+dy*dy)
    local behind=dx*math.cos(start.t)+dy*math.sin(start.t)<0
    local distance=(p.d or 0)-(start.d or 0)
    m.travel,m.rotation,m.chord=distance,math.deg(rotation),chord
    runIn(m,p)
    if not m.aligned then return end
    m.distance=m.distance-(start.d or 0)
    -- A path to a close staging point can be almost a full revolution.
    -- Preserve actual detours, including island and building avoidance.
    local repeated=corner.lastApproachMiss and corner.lastApproachMiss>=m.ix
    local wrap=rotation>math.pi*1.5 and distance>chord+math.pi*m.radius
    if wrap and (behind or repeated or chord<2*m.radius) then
        m.sweep:reset()
        local _,_,hit=m.sweep:checkSegment(start,p.x,-p.y,true)
        if not obstruction(hit) then
            m.aligned=false
            m.reason='unproductive staging loop'
        end
    end
end

-- A missed entry can leave the tractor slightly skewed but already
-- moving along the right edge. Join that edge forward, never by curving
-- a reversing trailer. Bound the cubic's second derivative by 1 / radius.
-- This local path is checked and executed with the same intermediate points.
local function converge(m)
    local slope=math.tan(m.error)
    local r=math.max(m.radius,m.g.turnRadius)
    local b=2*r*math.abs(slope)
    local length=math.max(2,b+math.sqrt(b*b+6*r*math.abs(m.dx)))
    local reserve=math.max(0.5,math.sin(WorkStartHandler.maxHeadingError)*m.width/2)
    if length > m.run-reserve-0.5 then
        m.reason='no room to straighten tractor'
        return
    end
    local points={}
    local function append(z,x)
        local along=m.dz+z
        points[#points+1]={x=m.x+m.c*along-m.s*x,z=-(m.y+m.s*along+m.c*x)}
    end
    local steps=math.ceil(length/0.75)
    if steps>160 then return end
    for i=0,steps do
        local f=i/steps
        append(length*f,(1-f)^2*((1+2*f)*m.dx+slope*length*f))
    end
    append(m.run-reserve,0)
    local pose=m.pose
    for _,p in ipairs(points) do
        local nextPose,_,hit=m.sweep:checkSegment(pose,p.x,p.z,true)
        if not nextPose then
            m.hit,m.reason=hit,'correction blocked'
            return
        end
        pose=nextPose
    end
    runIn(m,pose)
    if m.aligned then m.points=points end
end

function CpCornerApproach.inspect(s,node,ix,course,sharedSweep)
    local m=capture(s,node,ix,sharedSweep)
    if not m then return {reason='incomplete marker geometry'} end
    m.ix,m.width=ix,s.workWidth
    if course then
        checkRoute(m,course,s.recovery.rejoin.corner)
    elseif m.onLine or m.nearLine then
        local ok,before,yaw=aligned(m,m.pose)
        m.run=m.finish-m.dz
        if m.run>=0.3 then
            if m.onLine then runIn(m,m.pose) else converge(m) end
            m.pull=m.aligned and (ok or math.abs(m.toolX)<math.abs(before) or m.yaw<yaw)
            if m.pull then m.distance=m.distance-(m.pose.d or 0) end
            m.canDetour=obstruction(m.hit)
        else
            m.reason=m.run<0 and 'past work line' or 'insufficient lowering room'
        end
    else
        m.required=requiredRun(m)
    end
    return m
end
