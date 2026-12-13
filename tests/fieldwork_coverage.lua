-- From the repository root: lua5.1 tests/fieldwork_coverage.lua
-- Exercise the real work-area selection, history and timing code with in-memory
-- scene nodes. No game assets, installed mod or original savegame required.
local env = setmetatable({}, {__index = _G})
local function include(file)
    setfenv(assert(loadfile(file)), env)()
end
local nodes, tool, vehicle, course, ledger, width
local passed = 0
local function check(name, ok, why)
    assert(ok, name .. ' failed: ' .. tostring(why))
    passed = passed + 1
end
local function near(a, b) return math.abs(a - b) < 1e-6 end
env.CpObject = function() return {} end
env.WorkAreaType = {PLOW=1, ROLLER=2, DEFAULT=3, CULTIVATOR=4, SOWINGMACHINE=5, SPRAYER=6}
env.ImplementUtil = {
    isFertilizingEnabled = function(t) return t.fertilizingEnabled == true end,
    isSowingMachineEnabled = function(t) return t.sowingEnabled ~= false end,
    isSowingMachineEmpty = function(t) return t.seedEmpty == true end,
    isSprayerEmpty = function(t) return t.sprayEmpty == true end
}
env.CpDemandPlanner = {isWorkEdge=function() return true end}
env.CpMathUtil = {isSameDirection=function() return true end}
env.CpFieldBoundaryGuard = {onField=function(value) return value end, isLimitedToField=function() return true end}
env.CpFieldUtil = {isOnField=function() return true end}
env.entityExists = function(id) return nodes[id] ~= nil end
env.getWorldTranslation = function(id) return nodes[id].x, 0, nodes[id].z end
env.localDirectionToWorld = function(id) return nodes[id].dx, 0, nodes[id].dz end
env.localDirectionToLocal = function(id) return nodes[id].dx, 0, nodes[id].dz end
env.AIUtil = {
    isStopped = function() return vehicle.stopped end,
    isReversing = function() return vehicle.reversing end
}
include('scripts/ai/util/WorkWidthUtil.lua')
include('scripts/ai/util/CpActiveWorkAreas.lua')
include('scripts/ai/strategies/CpFieldWorkCoverage.lua')

local function setup(w, angle)
    width = w
    local dx, dz = math.sin(math.rad(angle)), math.cos(math.rad(angle))
    local extra = w/2 * math.abs(dz/dx)
    nodes = {
        {x=0, z=-w/2+extra, dx=0, dz=1},
        {x=-(w/2+extra)*dx, z=-(w/2+extra)*dz, dx=dx, dz=dz},
        {x=0, z=0, dx=0, dz=1}, {x=0, z=0, dx=0, dz=1}
    }
    tool = {
        rootNode=4, spec_workArea={workAreas={}}, spec_plow={},
        getIsWorkAreaActive=function(_, area) return area.active end,
        getIsWorkAreaProcessing=function(_, area) return area.processing end
    }
    vehicle = {
        rootNode=3, getAIDirectionNode=function() return 3 end, getCpSettings=function() return {} end,
        getChildVehicles=function() return {vehicle,tool} end
    }
    course = {
        getWaypoint=function(_, i)
            local d = (i-3)*w
            return {x=i>3 and dx*d or 0, z=i>3 and dz*d or d, isHeadlandTurn=function() return false end}
        end,
        getNumberOfWaypoints=function() return 5 end, getOffset=function() return 0 end
    }
    ledger = setmetatable({}, {__index=env.CpFieldWorkCoverage})
    ledger:init(vehicle,course,w)
    ledger.audit = {}
    env.g_time, env.g_currentMission = 1000, {time=1000}
end

local function pose(z, elapsed)
    nodes[3].z = z
    tool.spec_workArea.workAreas = {}
    env.g_time = env.g_time + (elapsed or 80)
    env.g_currentMission.time = env.g_time
end

local function face(index, x,z, wx,wz, hx,hz, state, kind)
    local start, list = 10+3*index, tool.spec_workArea.workAreas
    nodes[start], nodes[start+1], nodes[start+2] = {x=x,z=z}, {x=wx,z=wz}, {x=hx,z=hz}
    list[#list+1] = {start=start, width=start+1, height=start+2, type=kind or 1, index=index,
        lastProcessingTime=env.g_time, active=state~='raised', processing=state~='idle'}
end

local function bar(id, left, right, front, depth, state, kind)
    face(id, left,front, right,front, left,front-depth, state, kind)
end

local function corner()
    return ledger:canFinishEarly(1,2,width,34,course)
end

-- Static x/z triples from the observed 13-shank plow. The last face is
-- degenerate. Lift, terrain deformation and the actual game's sensors are
-- outside this fixture. Simulate a 10.2 m tow and the 80 degree virtual turn.
local function ripper(dz, order, shift, yaw, drift)
    setup(9, 80)
    local shapes = {
        { 4.5,-2.09431, -4.5,-2.094,  4.5,-3.92888},
        { 4.5, 1.55,     0,-.267269,  4.5, .982169},
        {-4.5, 1.55,     0,-.267,    -4.5, .982},
        { 4.5,-2.89889,  0,-1.34465,  4.5,-3.66826},
        {-4.5,-2.899,    0,-1.345,   -4.5,-2.899}
    }
    for i = 130, 0, -1 do
        local tractorZ = nodes[1].z+dz+14.12888-i*.22
        pose(tractorZ)
        local lateral = shift * (drift and math.cos(.08*i) or 1)
        local t = math.rad(yaw * (drift and math.cos(.16*i) or 1))
        local c, s = math.cos(t), math.sin(t)
        nodes[4].dx, nodes[4].dz = s, c
        for _, index in ipairs(order) do
            local row, coords = shapes[index], {}
            for j = 1, 5, 2 do
                local x, z = row[j], row[j+1]+(index==1 and 0 or 2.92036761581)
                coords[j], coords[j+1] = lateral+x*c+z*s, tractorZ-10.2+z*c-x*s
            end
            face(index, unpack(coords))
        end
        ledger:observe()
    end
    assert(#ledger.history[ledger.latest].areas == 4)
    assert(ledger.history[ledger.latest].areas[1].source)
    local done, forecast, reason, finish, bounds = corner()
    assert(near(finish,4.5-4.5*math.tan(math.rad(10))))
    assert(bounds and math.abs(bounds.overlap-.9) < .015)
    return done, forecast, reason
end

local function permute(order, i)
    if i == 5 then
        for _, d in ipairs({-6,-4,-1}) do
            local done, forecast, why = ripper(d, order, 0, 0, false)
            check('face order '..table.concat(order)..' at '..d, done==(d==-1) and forecast==(d~=-1), why)
        end
        return
    end
    for j=i,4 do
        order[i],order[j] = order[j],order[i]
        permute(order,i+1)
        order[i],order[j] = order[j],order[i]
    end
end
local order = {1,2,3,4,5}
permute(order,1)
for _, shift in ipairs({-2e-5,-5e-6,-1e-6,0,1e-6,5e-6,2e-5}) do
    local done, forecast, why = ripper(-1,order,shift,0,false)
    check('microscopic cut '..shift, done and not forecast, why)
end
for _, yaw in ipairs({-.5,-.2,-.01,-.001,0,.001,.01,.1,.2,.5}) do
    local done, forecast, why = ripper(-4,order,.03,yaw,true)
    check('moving wing seam '..yaw, done or forecast, why)
end

-- Four neighbouring sections. The tractor varies its lateral position
-- relative to the course, and the tool can also yaw in the hitch.
local function wings(gap,shift,angle,depth,w,kind,front)
    setup(w,80)
    local size = w / 4
    for i=32,0,-1 do
        local z = (front or -w*0.27) - i*.22
        pose(z+6)
        nodes[3].x = shift
        local c,s = math.cos(math.rad(angle)),math.sin(math.rad(angle))
        local function coord(x,d) return shift+c*x+s*d, z-s*x+c*d end
        nodes[4].dx,nodes[4].dz = s,c
        for j=1,4 do
            local l,r = (j-3)*size+(j==1 and 0 or gap/2), (j-2)*size-(j==4 and 0 or gap/2)
            local x,z1 = coord(l,0)
            local wx,wz = coord(r,0)
            local hx,hz = coord(l,-depth)
            local state = j==2 and i<25 and kind or nil
            face(j,x,z1,wx,wz,hx,hz,state,state=='different' and 2 or 1)
        end
        ledger:observe()
    end
    return corner()
end
for _, gap in ipairs({0,.005,.020,.06,.0605,.065}) do
    for _, shift in ipairs({-.04,-.01,0,.01,.04}) do
        for _, p in ipairs({{0,.4},{2,1.8},{1.5,2.5},{-2,1.8},{-1.5,2.5}}) do
            local done,forecast,why = wings(gap,shift,p[1],p[2],9)
            local name = string.format('gap %.3f shift %.2f yaw %.1f depth %.1f',gap,shift,p[1],p[2])
            check(name,not done and forecast==(gap<=.06),why)
        end
    end
end
for _, change in ipairs({'idle','raised','different'}) do
    local done, forecast, why = wings(.005,.04,2,1.8,9,change)
    check('lost wing '..change,not done and not forecast,why)
end
for _, gap in ipairs({.005,.02}) do
    wings(gap,.04,0,.4,9)
    -- Valid separate implements can have the same operation, but the
    -- clearance between them does not describe a single hinge.
    for _, frame in ipairs(ledger.history) do
        frame.areas[2].source = '99:16:17:18'
    end
    local done, forecast, why = corner()
    check('different owners '..gap,not done and not forecast,why)
    setup(9,80)
    tool.spec_variableWorkWidth = {isActive=true,sections={false}}
    for i=20,0,-1 do
        local z = -2.5-i*.22
        pose(z+6)
        bar(1,-4.5,-gap/2,z,.4)
        bar(2,-gap/2,gap/2,z,.4)
        tool.spec_workArea.workAreas[2].sectionIndex = 1
        bar(3,gap/2,4.5,z,.4)
        ledger:observe()
    end
    done,forecast,why = corner()
    check('disabled centre section '..gap,not done and not forecast,why)
end
for _, gap in ipairs({-.12,-.01,.06,.061}) do
    local done, forecast, why = wings(gap,.04,0,.40,9)
    check('overlap or threshold '..gap,not done and forecast==(gap<=.06),why)
end
for _, gap in ipairs({0,.005,.02,.08}) do
    local done, forecast, why = wings(gap,.04,-2,1.8,18)
    check('wide tool outer tip '..gap,not done and forecast==(gap<.06),why)
end
for _, angle in ipairs({-1.5,1.5,2}) do
    local done, forecast, why = ripper(-4,order,.03,angle,true)
    -- At +1.5 degrees the moving tip crosses x=4.40 between frames
    -- 112 and 113. At +2 degrees a genuine hole falls outside the join.
    check('tip sweep '..angle,not done and forecast==(angle~=2),why)
end

-- Same single narrow strip as the stop trace, with one interval. In
-- one case the interval contains the anchor. In the other it starts
-- beyond it. The neighbouring faces cannot replace a real centre strip.
for _,continuous in ipairs({true,false}) do
    setup(9,80)
    local z = -2.5
    pose(z+6)
    bar(1,-4.5,0,z,2.5)
    bar(2,0,.015643,z,continuous and 2.3 or 2.15)
    bar(3,.015643,4.5,z,2.5)
    ledger:observe()
    local done,predicted,why = corner()
    local ok = continuous and predicted and not done or not continuous and not done and not predicted and
            why:find('band [0.000000, 0.015643] m, from -1.000 m, 1 intervals, first [-0.9435, 1.2065] m',1,true)
    check('narrow single contact '..tostring(continuous),ok,why)
end

-- Hinge tolerance permits a timing forecast, never confirmed coverage.
-- Retain the actual seam locations on the original course for soil audit.
wings(.02,.04,0,.4,9,nil,.10)
ledger.audit = nil
local verified, reserved, why = ledger:canFinishEarly(1,2,9,3)
check('seam needs ground verification',not verified and reserved and ledger.prediction and
        #ledger.prediction.probes>0,why)
local found = false
for _,p in ipairs(ledger.prediction.probes) do
    if near(p.x,.04) and p.z < -3.8 then found = true end
end
check('seam probes follow the displaced bar',found)
verified,reserved,why = ledger:canFinishEarly(1,nil,9)
check('no credit for nominal seam alone',not verified and not reserved,why)

-- Only a still-active face processed on this mission tick can contribute
-- the last fraction of a sample. A repeated stop never makes new history.
for _, state in ipairs({'fresh','stale','clock','idle','raised','reverse','old','detached','stationary'}) do
    setup(9,90)
    for i=20,0,-1 do
        local z = -3.67-i*.22
        pose(z+6)
        bar(1,-4.5,4.5,z,.30)
        ledger:observe()
    end
    local old = ledger.latest
    vehicle.stopped,vehicle.reversing = true,state=='reverse'
    local front = state=='stationary' and -3.67 or -3.55
    pose(front+6,state=='old' and 510 or 80)
    bar(state=='detached' and 2 or 1,-4.5,4.5,front,.30,state)
    if state=='stale' then tool.spec_workArea.workAreas[1].lastProcessingTime=env.g_time-80 end
    if state=='clock' then env.g_currentMission.time=env.g_time+4000 end
    ledger:observe()
    ledger:observe()
    local done,forecast,reason = corner()
    check('final observation '..state,ledger.latest==old+(state=='fresh' and 1 or 0)
            and not done and forecast==(state=='fresh'),reason)
end

-- The same measured 80 degree corner must survive the transition from
-- a generated lift station to actual AI_END_LINE, including reordered bars.
include('scripts/ai/util/CpFieldRouteCheck.lua')
include('scripts/ai/turns/WorkEndHandler.lua')
env.CpVehicleSettings={isSmartRaise=function()return true end}
env.AIDriveStrategyCourse={}
env.VehicleStateChange={}
env.CpUtil={getName=function()return 'tool' end}
env.localToLocal=function(from,to)return 0,0,nodes[from].z-nodes[to].z end
env.worldToLocal=function(to,x,y,z)return x,y,z-nodes[to].z end
for _,seq in ipairs({{1,2,3,4,5},{4,1,3,2,5},{2,3,1,4,5}}) do
    ripper(-4,seq,0,0,false)
    local bands,front,back,lo,hi=env.CpFieldWorkCoverage.makeBands(ledger.profile,width,0)
    local profile={bands=bands,front=front,back=back,lo=lo,hi=hi}
    local lift=env.CpFieldRouteCheck.projectedLift({width=width,backMarker=-18.4},profile,
            math.rad(80),width/2*math.tan(math.rad(10)),width)
    local endNodePosition=nodes[1].z
    local raised=0
    for _,extra in ipairs({-0.45,0.22}) do
        -- Plant the last live sample on either side of the projected handoff.
        ripper(lift+extra-14.12888-endNodePosition,seq,0,0,false)
        local tc={turnStartWpIx=19,turnEndWpIx=34,arcReference=course,workEndNode=1,workStartNode=2,
            turnEndWp={getPosition=function()return 0,0,0 end},frontMarkerDistance=-5.2,
            cpCornerPlan={lift=lift,stopLift=lift+0.35}}
        local turn={guardedHeadland=true,turnContext=tc,getLowerImplementNode=function()return 2 end}
        local s={recovery={coverage=ledger},settings={},workWidth=width,setMaxSpeed=function()end,
            raiseControllerEvent=function()end}
        vehicle.raiseStateChange=function()end
        tool.aiImplementEndLine=function()raised=raised+1 end
        local handler=setmetatable({vehicle=vehicle,driveStrategy=s,objectsToRaise={[tool]=true},nObjectsToRaise=1,
            objectsAlreadyRaised={},nObjectsAlreadyRaised=0,logger={debug=function()end}}, {__index=env.WorkEndHandler})
        assert(near(handler:distanceToLift(1,turn),.35-extra))
        handler:raiseImplementsAsNeeded(1,turn)
        check('live corner handoff '..extra..' '..table.concat(seq),
            raised==(extra<0 and 0 or 1),handler.lastDecision)
    end
end

-- Rear tools hand off only the inner side. Front tools finish at their
-- designated line without a forecast. The physical width stays unchanged.
local function straight(w, angle, edge, offset)
    setup(w,angle)
    for i=math.ceil((w+2)/.25),0,-1 do
        local front = edge - i*.25
        pose(front-offset)
        bar(1,-w/2,w/2,front,.35)
        ledger:observe()
    end
end
for _, w in ipairs({2,3,4.5,6,9,12,18,24,36}) do
    for _, side in ipairs({-1,1}) do
        for _, delta in ipairs({-.03,.03}) do
            straight(w,90*side,-.4*w+delta,-6)
            local done, forecast, why, _, bounds = corner()
            check('one-sided seam '..w..'/'..side..'/'..delta,
                    not done and forecast==(delta>0) and bounds and near(bounds.overlap,w*.1)
                    and near(bounds.high-bounds.low,w*.9) and (side>0 and near(bounds.low,-w/2)
                    or side<0 and near(bounds.high,w/2)), why)
            straight(w,90*side,-w/2+delta,3)
            done, forecast, why = ledger:canFinishEarly(1,nil,w)
            check('front tool '..w..'/'..side..'/'..delta, done==(delta>0) and not forecast, why)
        end
    end
end
for _, angle in ipairs({-80,80}) do
    straight(9,angle,-2.5,-6)
    local _, predicted, why = corner()
    check('skew join '..angle,predicted,why)
    nodes[2].x, nodes[2].z = -2*nodes[2].dx,-2*nodes[2].dz
    local done
    done, predicted, why = corner()
    check('short outgoing edge '..angle,not done and not predicted and why:find('outside outgoing length'),why)
end

-- A negative vertex station still needs a full metre of incoming history.
-- At 35/145 degrees the far edge cannot be handed off before the vertex.
for _, angle in ipairs({-145,-140,-40,-35,35,40,140,145}) do
    local a = math.rad(angle)
    local threshold = math.min(0,(4.5*math.abs(math.cos(a))-3.6)/math.abs(math.sin(a)))
    for _, change in ipairs({-.03,.03}) do
        straight(9,angle,threshold+change,-7.5)
        local done, predicted, reason, finish, bounds = corner()
        local valid = finish and finish<0 and bounds and near(bounds.high-bounds.low,8.1)
        if change < 0 then
            valid = valid and not done and not predicted and reason:find('outside one%-sided takeover')
        elseif threshold < 0 then
            valid = valid and predicted and not done
        else
            valid = valid and done and not predicted
        end
        check('signed vertex '..angle..'/'..change,valid,reason)
    end
end

-- Offset half-bars reach a given lateral seam at different times. Only
-- their continuous histories together can cover it. Keep real holes.
for _, hole in ipairs({0,.20}) do
    setup(9,90)
    for i=40,0,-1 do
        local z = nodes[1].z + .05 - .25*i
        local seam = .07 - .005*i
        pose(z)
        bar(1,-4.5,seam-hole/2,z,.30)
        bar(2,seam+hole/2,4.5,z+1.25,.30)
        ledger:observe()
    end
    local done, _, why = ledger:canFinishEarly(1,nil,9)
    check('staggered lateral strips '..hole,done==(hole==0),why)
end

-- Thin bars need an inter-frame sweep. No part of a lift, missing contact,
-- stop, reverse, long pause, change of bar or change of operation may count.
for _, event in ipairs({'moving','reorder','stopped','raised','idle','reversing','pause','different bar','different operation'}) do
    setup(9,90)
    for i=40,0,-1 do
        local z = nodes[1].z + .02 - .25*i
        local now = i==2
        vehicle.stopped, vehicle.reversing = now and event=='stopped', now and event=='reversing'
        pose(z,now and event=='pause' and 1000 or 80)
        local state = now and event or nil
        local function primary()
            bar(state=='different bar' and 3 or 1,-4.5,4.5,z,.07,state,state=='different operation' and 2 or 1)
        end
        if event=='reorder' and i%2==0 then bar(2,-4.5,4.5,z-2,.07) end
        primary()
        if event=='reorder' and i%2==1 then bar(2,-4.5,4.5,z-2,.07) end
        ledger:observe()
    end
    local done, forecast, why = ledger:canFinishEarly(1,nil,9)
    check('continuous same face '..event, done==(event=='moving' or event=='reorder') and not forecast,why)
end

-- An idle wing may only be excluded where every terrain sample is off-field.
-- The global profile stays available without certifying the idle area itself.
for _, field in ipairs({'outside','inside','unknown'}) do
    setup(9,90)
    env.CpFieldUtil.isOnField=function(x,z)
        if field=='unknown' then return nil end
        return field=='inside' or x<0
    end
    for i=40,0,-1 do
        local z = nodes[1].z + .02 - .25*i
        pose(z)
        bar(1,-4.5,0,z,.35)
        bar(2,0,4.5,z,.35,i<=10 and 'idle' or nil)
        ledger:observe()
    end
    local done, forecast, why = ledger:canFinishEarly(1,nil,9)
    check('idle area '..field, ledger.profile and done==(field=='outside') and not forecast,why)
end
env.CpFieldUtil.isOnField=function() return true end

-- Separate operations need separate evidence, even if the plow covered
-- every square metre and both tools had a measured profile earlier.
setup(9,90)
for i=40,0,-1 do
    local z = nodes[1].z + .02 - .25*i
    pose(z)
    bar(1,-4.5,4.5,z,.35)
    bar(2,-4.5,4.5,z,.35,i<=10 and 'idle' or nil,2)
    ledger:observe()
end
local done, forecast, why = ledger:canFinishEarly(1,nil,9)
check('different work types',not done and not forecast,why)

straight(9,90,-3,-6)
ledger.profile.consuming = true
done, forecast, why = corner()
check('no automatic material forecast',done and not forecast and why=='observed full coverage',why)
straight(9,90,-3,-6)
nodes[3].z = nodes[3].z + .8
done, forecast, why = corner()
check('stale observation',not done and not forecast and why=='stale working pose',why)
straight(9,90,-3,-6)
tool.spec_plow.rotationMax = true
done, forecast, why = corner()
check('rig configuration changed',not done and not forecast and not ledger.profile,why)
straight(9,90,-3,-6)
ledger.recorded['forecast:34'] = true
done, forecast, why = corner()
check('pending corner cannot be claimed again',not done and not forecast,why)

-- A real course corner, without an arc reference, records outgoing probes.
-- Neither the forecast nor a different operation may mark it complete.
straight(9,90,-2,-6)
local shortening = ledger:getSafeStartShortening(1,9,6,-6)
check('shortening from measured overlap',near(shortening,2.55),shortening)
ledger.audit = nil
course.isOnConnectingPath = function() return false end
course.shouldUsePathfinderToNextWaypoint = function() return false end
course.isTurnStartAtIx = function() return false end
env.CpUtil = {infoVehicle=function() end}
done, forecast, why = ledger:canFinishEarly(1,2,9,3)
check('record a real course handoff',not done and forecast and ledger.prediction and
        #ledger.prediction.probes > 0 and why=='pending outgoing verification',why)
local probes = #ledger.prediction.probes
check('forecast remains pending',ledger:interrupt(3,nil,1)==1 and ledger.gaps[1].remaining==probes)
pose(7)
bar(1,-4.5,4.5,.1,3,nil,2)
ledger:observe()
check('rolling does not discharge plow probes',#ledger.gaps==1 and ledger.gaps[1].remaining==probes)
pose(8)
bar(1,-4.5,4.5,.1,3)
ledger:observe()
check('active plow discharges its probes',ledger:pendingCount()==0)

-- Force both the history ring wrap and the finite clipping budget. No
-- prefix of a truncated scan may be mistaken for a successful handoff.
setup(12,90)
for i=300,0,-1 do
    local z = -3.8 - .21*i
    pose(z)
    for id=1,32 do bar(id,-6,6,z,.4) end
    ledger:observe()
end
assert(#ledger.history==256)
done, forecast, why = corner()
check('bounded history',not done and not forecast and why=='contact history budget',why)
-- If clipping exhausts its budget, the verified working depth still
-- bounds a shortened entry. No part of the truncated history may count.
nodes[1].z = -10
local fallback = ledger:getSafeStartShortening(1,12,6,0)
check('budget preserves measured rear only',near(fallback,.1),fallback)

-- No following interval exists. Credit just the confirmed outside prefix.
straight(9,90,-7,-6)
for _, terrain in ipairs({'outside','mixed','unknown','field','unavailable'}) do
    env.CpFieldUtil.isOnField = function(x,z)
        if terrain=='unknown' then return nil end
        if terrain=='unavailable' then error('field query unavailable') end
        return terrain=='field' or terrain=='mixed' and z>-3.25
    end
    local expected = terrain=='outside' and 4.05 or terrain=='mixed' and 1.25 or .05
    local limit = ledger:getSafeStartShortening(1,9,6,-6)
    check('entry prefix '..terrain,near(limit,expected),limit)
end
env.CpFieldUtil.isOnField = function() return true end

-- Regression suite: multi-row staggered implements, lateral shadowing,
-- front+rear same-op vs multi-op rigs, consuming tools, and signature changes.
local function faceOn(targetTool, index, x, z, wx, wz, hx, hz, state, kind, hectares)
    local start = 200 + 3 * index
    local list = targetTool.spec_workArea.workAreas
    nodes[start], nodes[start+1], nodes[start+2] = {x=x, z=z}, {x=wx, z=wz}, {x=hx, z=hz}
    list[#list+1] = {
        start=start, width=start+1, height=start+2, type=kind or 1, index=index,
        lastProcessingTime=env.g_time, lastWorkedHectares=hectares,
        active=state~='raised', processing=state~='idle'
    }
end

local function barOn(targetTool, id, left, right, front, depth, state, kind, hectares)
    faceOn(targetTool, id, left, front, right, front, left, front-depth, state, kind, hectares)
end

-- 1. Multi-row staggered implement (front angled wings + rear full-width bar +
-- degenerate 5th face): when front bars till soil first so rear bars are
-- active==true, processed==false on-field, live profile must retain rear depth
-- while history records strictly processed faces only.
do
    local shapes = {
        { 4.5,-2.09431, -4.5,-2.094,  4.5,-3.92888},
        { 4.5, 1.55,     0,-.267269,  4.5, .982169},
        {-4.5, 1.55,     0,-.267,    -4.5, .982},
        { 4.5,-2.89889,  0,-1.34465,  4.5,-3.66826},
        {-4.5,-2.899,    0,-1.345,   -4.5,-2.899}
    }
    for _, yaw in ipairs({0, 2.0}) do
        local function runStaggered(rearIdle)
            setup(9, 80)
            local t = math.rad(yaw)
            local c, s = math.cos(t), math.sin(t)
            nodes[4].dx, nodes[4].dz = s, c
            for step = 1, 12 do
                local tractorZ = -50 + step * 0.25
                pose(tractorZ)
                for idx = 1, 5 do
                    local row, coords = shapes[idx], {}
                    for j = 1, 5, 2 do
                        local x, z = row[j], row[j+1] + (idx == 1 and 0 or 2.92036761581)
                        coords[j], coords[j+1] = x*c + z*s, tractorZ - 10.2 + z*c - x*s
                    end
                    -- Rear bars (1 and 4) run over soil already tilled by front wings (2 and 3).
                    local state = rearIdle and (idx == 1 or idx == 4) and 'idle' or nil
                    face(idx, coords[1], coords[2], coords[3], coords[4], coords[5], coords[6], state)
                end
                ledger:observe()
            end
            nodes[1].x, nodes[1].z, nodes[1].dx, nodes[1].dz = 0, 20, 0, 1
            local wf, wb = ledger:getWorkingExtents()
            return ledger:getSafeStartShortening(1, 9, 25, -5.2), wf, wb, #ledger.history[ledger.latest].areas
        end
        local fullShorten, fullFront, fullBack, fullCount = runStaggered(false)
        local idleShorten, idleFront, idleBack, idleCount = runStaggered(true)
        check('staggered history strictly processed yaw='..yaw, fullCount == 4 and idleCount == 2,
                tostring(fullCount)..'/'..tostring(idleCount))
        check('staggered preserves rear extent yaw='..yaw,
                near(idleFront, fullFront) and near(idleBack, fullBack) and idleBack < -13.5,
                tostring(idleBack)..' vs '..tostring(fullBack))
        -- With rear bar retained: matches full-contact shortening to 1e-6
        -- (~8.6286 m at yaw=0, ~7.6422 m at yaw=2; vs ~0.80 m if rear bar dropped!).
        check('staggered shortening matches full contact yaw='..yaw,
                near(idleShorten, fullShorten) and idleShorten > 7.5 and
                (yaw ~= 0 or math.abs(idleShorten - 8.6286) < 1e-3),
                tostring(idleShorten)..' vs '..tostring(fullShorten))
    end
    -- Verify unprocessed rear bar NEVER credits soil gaps!
    setup(9, 90)
    ledger.audit = nil
    nodes[1].x, nodes[1].z, nodes[1].dx, nodes[1].dz = 0, 0, 0, 1
    pose(0)
    bar(1, -4.5, 4.5, -12, 2, 'idle') -- rear bar unprocessed at [-14, -12]
    bar(2, -4.5, 4.5, -5, 1)          -- front bar processed at [-6, -5]
    ledger:observe()
    -- Gap lies at [-14, -12], touched ONLY by unprocessed rear bar.
    assert(ledger:recordStrip(1, 2, 0, -14, 0, 1, 2))
    local initialRemaining = ledger.gaps[1].remaining
    -- Drive slightly forward so unprocessed rear bar sweeps across [-13.7, -11.7].
    pose(0.3)
    bar(1, -4.5, 4.5, -11.7, 2, 'idle')
    bar(2, -4.5, 4.5, -4.7, 1)
    ledger:observe()
    check('unprocessed rear bar does not credit gap',
            #ledger.gaps == 1 and ledger.gaps[1].remaining == initialRemaining and initialRemaining > 0)
    -- Partial-contact frame must never shrink an already-verified full-contact profile.
    setup(9, 90)
    for step = 1, 5 do
        local z = -30 + step * 0.25
        pose(z)
        bar(1, -4.5, 4.5, z - 12, 2) -- both processed -> fullContact
        bar(2, -4.5, 4.5, z - 5, 1)
        ledger:observe()
    end
    local _, fullBack = ledger:getWorkingExtents()
    check('full contact sets rear extent', near(fullBack, -14), fullBack)
    -- Subsequent partial-contact frames where rear bar goes idle must keep full depth.
    for step = 6, 12 do
        local z = -30 + step * 0.25
        pose(z)
        bar(1, -4.5, 4.5, z - 12, 2, 'idle')
        bar(2, -4.5, 4.5, z - 5, 1)
        ledger:observe()
    end
    local _, afterBack = ledger:getWorkingExtents()
    nodes[1].x, nodes[1].z, nodes[1].dx, nodes[1].dz = 0, 10, 0, 1
    local afterShorten = ledger:getSafeStartShortening(1, 9, 20, -5)
    check('partial contact never shrinks full profile',
            near(afterBack, -14) and near(afterShorten, 8.7), tostring(afterBack)..'/'..tostring(afterShorten))
    -- Normal lift during turn (signature unchanged) preserves profile & shortening.
    pose(-20)
    bar(1, -4.5, 4.5, -32, 2, 'raised')
    bar(2, -4.5, 4.5, -25, 1, 'raised')
    ledger:observe()
    local raisedShorten = ledger:getSafeStartShortening(1, 9, 20, -5)
    check('raised turn keeps verified profile', near(raisedShorten, 8.7), raisedShorten)
end

-- 2. Wide multi-row implement: merged union of 3 front sections shadows full
-- rear bar, while a missing middle front section rejects an unprocessed rear bar.
do
    setup(18, 90)
    pose(0)
    bar(1, -9, -3, -5, 1)
    bar(2, -3,  3, -5, 1)
    bar(3,  3,  9, -5, 1)
    bar(4, -9,  9, -12, 2, 'idle')
    ledger:observe()
    local _, back = ledger:getWorkingExtents()
    check('3-section front union shadows full rear bar', near(back, -14), back)

    setup(18, 90)
    pose(0)
    bar(1, -9, -3, -5, 1)
    bar(2, -3,  3, -5, 1, 'idle') -- missing middle front section!
    bar(3,  3,  9, -5, 1)
    bar(4, -9,  9, -12, 2, 'idle') -- rear bar should have hit fresh soil in [-3, 3]!
    ledger:observe()
    check('gap in front sections blocks shadowing of rear bar', ledger.profile == nil)
end

-- 3. Single-row broken/floating wings, unshadowed wider rear bars, and broken
-- front bars must still be strictly rejected.
do
    -- 2-wing single-row with dead right wing (never processed, on-field)
    setup(9, 90)
    pose(0)
    bar(1, -4.5, 0, -5, 1)
    bar(2, 0, 4.5, -5, 1, 'idle')
    ledger:observe()
    check('single-row dead right wing rejected', ledger.profile == nil and ledger:getSafeStartShortening(1, 9, 10, -5) == 0)

    -- 2-wing single-row with small 10 cm hinge overlap on dead right wing
    setup(9, 90)
    pose(0)
    bar(1, -4.5, 0.1, -5, 1)
    bar(2, 0, 4.5, -5, 1, 'idle')
    ledger:observe()
    check('single-row overlapping hinge dead wing rejected', ledger.profile == nil)

    -- 3-wing single-row with dead center wing
    setup(9, 90)
    pose(0)
    bar(1, -4.5, -1.5, -5, 1)
    bar(2, -1.5,  1.5, -5, 1, 'idle')
    bar(3,  1.5,  4.5, -5, 1)
    ledger:observe()
    check('single-row dead center wing rejected', ledger.profile == nil)

    -- Narrow dead center strip between processed wings
    setup(9, 90)
    pose(0)
    bar(1, -4.5, 0, -5, 1)
    bar(2, 0, 0.015, -5, 1, 'idle')
    bar(3, 0.015, 4.5, -5, 1)
    ledger:observe()
    check('narrow dead center strip rejected', ledger.profile == nil)

    -- Broken FRONT bar ahead of working REAR bar must NOT be shadowed by rear bar!
    setup(9, 90)
    pose(0)
    bar(1, -4.5, 4.5, -5, 1, 'idle') -- broken front bar
    bar(2, -4.5, 4.5, -12, 2)        -- working rear bar
    ledger:observe()
    local wf, wb = ledger:getWorkingExtents()
    check('rear bar cannot shadow broken front bar', near(wf, -12) and near(wb, -14), tostring(wf)..'/'..tostring(wb))

    -- Rear bar wider on BOTH sides than front bar (never processed) must NOT be shadowed!
    setup(9, 90)
    pose(0)
    bar(1, -4.3, 4.3, -5, 1)           -- 8.6 m front bar
    bar(2, -4.5, 4.5, -12, 2, 'idle')  -- 9.0 m rear bar sticks out 0.20 m on both sides
    ledger:observe()
    check('wider unshadowed rear bar rejected', ledger.profile == nil)
end

-- 4. Consuming tools stay strictly checked (no shadowing, no prior-processed
-- fallback, immediate invalidation on empty supply).
do
    -- Consuming multi-row seeder: unprocessed rear row must NOT be shadowed!
    setup(9, 90)
    tool.spec_plow = nil
    tool.spec_sowingMachine = {}
    pose(0)
    barOn(tool, 1, -4.5, 4.5, -5, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0.05)
    barOn(tool, 2, -4.5, 4.5, -12, 2, nil, env.WorkAreaType.SOWINGMACHINE, 0) -- lastWorkedHectares==0!
    ledger:observe()
    local _, back = ledger:getWorkingExtents()
    check('consuming rear row never shadowed', near(back, -6), back)

    -- Consuming single-row seeder with dead wing rejected
    setup(9, 90)
    tool.spec_plow = nil
    tool.spec_sowingMachine = {}
    pose(0)
    barOn(tool, 1, -4.5, 0, -5, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0.05)
    barOn(tool, 2, 0, 4.5, -5, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0)
    ledger:observe()
    check('consuming dead wing rejected', ledger.profile == nil)

    -- Consuming seeder builds profile, then empties -> immediate invalidation!
    setup(9, 90)
    tool.spec_plow = nil
    tool.spec_sowingMachine = {}
    pose(0)
    barOn(tool, 1, -4.5, 0, -5, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0.05)
    barOn(tool, 2, 0, 4.5, -5, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0.05)
    ledger:observe()
    check('consuming full contact builds profile', ledger.profile ~= nil)
    tool.seedEmpty = true
    check('consuming empty invalidates profile', ledger:getWorkingProfile() == nil and ledger.profile == nil)
    -- Refilling with wing 2 dead must NOT reuse cached processedSources!
    tool.seedEmpty = false
    pose(1)
    barOn(tool, 1, -4.5, 0, -4, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0.05)
    barOn(tool, 2, 0, 4.5, -4, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0)
    ledger:observe()
    check('consuming refill with dead wing stays rejected', ledger.profile == nil)

    -- Combination rig: 2-row non-consuming cultivator (rear bar shadowed) +
    -- rear consuming seeder (strictly processed)
    setup(6, 90)
    tool.spec_plow = nil
    tool.spec_cultivator = {isEnabled = true}
    tool.spec_sowingMachine = {}
    pose(0)
    barOn(tool, 1, -3, 3, -3, 1, nil, env.WorkAreaType.CULTIVATOR)
    barOn(tool, 2, -3, 3, -8, 1, 'idle', env.WorkAreaType.CULTIVATOR)
    barOn(tool, 3, -3, 3, -5, 1, nil, env.WorkAreaType.SOWINGMACHINE, 0.04)
    ledger:observe()
    local _, comboBack = ledger:getWorkingProfile()
    nodes[1].x, nodes[1].z, nodes[1].dx, nodes[1].dz = 0, 10, 0, 1
    local comboShort = ledger:getSafeStartShortening(1, 6, 15, -3)
    -- Cultivator bands reach -9, seeder bands reach -6 -> min across all kinds is -6 -> -3 - (-6) - 0.3 = 2.7 m!
    check('combo rig shadows cultivator while seeder bounds shortening',
            near(comboBack, -6) and near(comboShort, 2.7), tostring(comboBack)..'/'..tostring(comboShort))
end

-- 5. Front + rear mounted combinations (two separate implements):
--    same-op preserves rear depth; multi-op rejects unprocessed second op;
--    narrow front cannot shadow wider broken rear; raised or bent rear rejects.
do
    local function twoTools(w)
        setup(w, 90)
        nodes[5] = {x=0, z=0, dx=0, dz=1}
        local frontTool = {
            rootNode=4, spec_workArea={workAreas={}}, spec_cultivator={isEnabled=true},
            getIsWorkAreaActive=function(_, area) return area.active end,
            getIsWorkAreaProcessing=function(_, area) return area.processing end
        }
        local rearTool = {
            rootNode=5, spec_workArea={workAreas={}}, spec_cultivator={isEnabled=true},
            getIsWorkAreaActive=function(_, area) return area.active end,
            getIsWorkAreaProcessing=function(_, area) return area.processing end
        }
        vehicle.getChildVehicles = function() return {vehicle, frontTool, rearTool} end
        return frontTool, rearTool
    end

    -- Front + rear same-op cultivator (6 m front processed, 6 m rear idle on tilled soil)
    local ft, rt = twoTools(6)
    pose(0)
    barOn(ft, 1, -3, 3, 3, 1, nil, env.WorkAreaType.CULTIVATOR)
    barOn(rt, 2, -3, 3, -4, 1, 'idle', env.WorkAreaType.CULTIVATOR)
    ledger:observe()
    local wf, wb = ledger:getWorkingExtents()
    nodes[1].x, nodes[1].z, nodes[1].dx, nodes[1].dz = 0, 20, 0, 1
    local shorten = ledger:getSafeStartShortening(1, 6, 15, 3)
    check('front+rear same-op preserves full rear depth',
            near(wf, 3) and near(wb, -5) and near(shorten, 7.7) and #ledger.history[ledger.latest].areas == 1,
            tostring(wf)..'/'..tostring(wb)..'/'..tostring(shorten))

    -- Narrow front (3 m) + wide rear (6 m, idle/broken) same-op must be rejected!
    ft, rt = twoTools(6)
    pose(0)
    barOn(ft, 1, -1.5, 1.5, 3, 1, nil, env.WorkAreaType.CULTIVATOR)
    barOn(rt, 2, -3, 3, -4, 1, 'idle', env.WorkAreaType.CULTIVATOR)
    ledger:observe()
    check('narrow front cannot shadow wider broken rear',
            ledger.profile == nil and ledger:getSafeStartShortening(1, 6, 15, 3) == 0)

    -- Front + rear multi-op (front cultivator processed, rear roller idle) must be rejected!
    ft, rt = twoTools(6)
    rt.spec_cultivator = nil
    pose(0)
    barOn(ft, 1, -3, 3, 3, 1, nil, env.WorkAreaType.CULTIVATOR)
    barOn(rt, 2, -3, 3, -4, 1, 'idle', env.WorkAreaType.ROLLER)
    ledger:observe()
    check('front+rear multi-op rejects unprocessed second op', ledger.profile == nil)

    -- Front + rear same-op with rear tool RAISED -> rejected!
    ft, rt = twoTools(6)
    pose(0)
    barOn(ft, 1, -3, 3, 3, 1, nil, env.WorkAreaType.CULTIVATOR)
    barOn(rt, 2, -3, 3, -4, 1, 'raised', env.WorkAreaType.CULTIVATOR)
    ledger:observe()
    check('front+rear same-op rejects raised rear tool', ledger.profile == nil)

    -- Front + rear same-op with rear tool bent > 3 deg -> rejected!
    ft, rt = twoTools(6)
    nodes[5].dx, nodes[5].dz = math.sin(math.rad(6)), math.cos(math.rad(6))
    pose(0)
    barOn(ft, 1, -3, 3, 3, 1, nil, env.WorkAreaType.CULTIVATOR)
    barOn(rt, 2, -3, 3, -4, 1, 'idle', env.WorkAreaType.CULTIVATOR)
    ledger:observe()
    check('front+rear same-op rejects bent rear tool', ledger.profile == nil)
end

-- 6. Signature changes (folding, section shutoff, work mode, plow rotation)
-- invalidate BOTH cached profile AND processedSources so an idle wing cannot
-- survive across a configuration change.
for _, reason in ipairs({'fold', 'section', 'mode', 'plowRot'}) do
    setup(9, 90)
    local unfolded = true
    tool.getIsUnfolded = function() return unfolded end
    tool.spec_variableWorkWidth = {isActive = true, sections = {true}}
    tool.spec_workMode = {state = 1, stateMax = 2, workModes = {{workAreas = {}}, {workAreas = {}}}}
    -- Step 1: full contact with both wings builds profile and records processedSources.
    pose(0)
    bar(1, -4.5, 0, -5, 1)
    bar(2, 0, 4.5, -5, 1)
    tool.spec_workArea.workAreas[2].sectionIndex = 1
    ledger:observe()
    check('sig setup valid '..reason, ledger.profile ~= nil)
    -- Step 2: change configuration -> profile & processedSources must invalidate!
    if reason == 'fold' then
        unfolded = false
    elseif reason == 'section' then
        tool.spec_variableWorkWidth.sections[1] = false
    elseif reason == 'mode' then
        tool.spec_workMode.state = 2
    elseif reason == 'plowRot' then
        tool.spec_plow.rotationMax = true
    end
    check('sig change invalidates profile '..reason, ledger:getWorkingProfile() == nil and ledger.profile == nil)
    -- Step 3: restore fold/section/mode/plowRot with wing 2 now DEAD (idle) ->
    -- because processedSources was wiped, dead wing 2 must NOT be re-admitted!
    if reason == 'fold' then unfolded = true
    elseif reason == 'section' then tool.spec_variableWorkWidth.sections[1] = true
    elseif reason == 'mode' then tool.spec_workMode.state = 1
    elseif reason == 'plowRot' then tool.spec_plow.rotationMax = false end
    pose(1)
    bar(1, -4.5, 0, -4, 1)
    bar(2, 0, 4.5, -4, 1, 'idle')
    tool.spec_workArea.workAreas[2].sectionIndex = 1
    ledger:observe()
    check('sig change wiped processedSources '..reason, ledger.profile == nil)
end

-- 7. Same-signature prior processed bar survives momentary flicker while
-- still refusing to fabricate history for canFinishEarly.
do
    -- Same-signature prior processed bar survives momentary flicker while
    -- still refusing to fabricate history for canFinishEarly.
    setup(9, 90)
    for i = 10, 1, -1 do
        local z = -5 - i * 0.25
        pose(z)
        bar(1, -4.5, 0, z - 5, 1)
        bar(2, 0, 4.5, z - 5, 1)
        ledger:observe()
    end
    -- Rear/right bar flickers idle on already-worked strip under same signature.
    pose(-5)
    bar(1, -4.5, 0, -10, 1)
    bar(2, 0, 4.5, -10, 1, 'idle')
    ledger:observe()
    check('same-sig prior processed keeps profile', ledger.profile ~= nil and #ledger.history[ledger.latest].areas == 1)
    local done, forecast = ledger:canFinishEarly(1, nil, 9)
    check('flicker never fabricates finish coverage', not done and not forecast)
end

-- 8. Split-wing multi-row implement with 2-5 cm structural hinge seams on both
-- front and rear rows: shadowed rear wings keep full rear depth in self.profile
-- while frame.seamEligible in history stays strictly false on partial frames,
-- and a genuinely dead 4 cm center bar is still strictly rejected.
do
    -- 2-wing split frame (4 cm structural seam at center) on front & rear rows
    setup(9, 90)
    pose(0)
    bar(1, -4.5, -0.02, -5, 1)           -- front left (processed)
    bar(2,  0.02, 4.5,  -5, 1)           -- front right (processed)
    bar(3, -4.5, -0.02, -12, 2, 'idle')  -- rear left (shadowed, active, unprocessed)
    bar(4,  0.02, 4.5,  -12, 2, 'idle')  -- rear right (shadowed, active, unprocessed)
    ledger:observe()
    local pf, pb = ledger:getWorkingProfile()
    local wf, wb = ledger:getWorkingExtents()
    local latest = ledger.history[ledger.latest]
    check('split-wing 2-section shadowed seam keeps profile and rear depth',
            ledger.profile ~= nil and ledger.profile.seamEligible == true and
            latest.seamEligible == false and #latest.areas == 2 and
            near(pf, -5) and near(pb, -14) and near(wf, -5) and near(wb, -14),
            tostring(pf)..'/'..tostring(pb)..'/'..tostring(wb))

    -- 3-wing split frame (3 cm structural seams at +/-1.5) on front & rear rows
    setup(9, 90)
    pose(0)
    bar(1, -4.5, -1.515, -5, 1)
    bar(2, -1.485, 1.485, -5, 1)
    bar(3,  1.515, 4.5,  -5, 1)
    bar(4, -4.5, -1.515, -11, 2, 'idle')
    bar(5, -1.485, 1.485, -11, 2, 'idle')
    bar(6,  1.515, 4.5,  -11, 2, 'idle')
    ledger:observe()
    local _, pb3 = ledger:getWorkingProfile()
    check('split-wing 3-section shadowed seam keeps rear depth',
            ledger.profile ~= nil and near(pb3, -13) and ledger.history[ledger.latest].seamEligible == false, pb3)

    -- Dead 4 cm center bar (never processed) between wings must STILL be rejected!
    setup(9, 90)
    pose(0)
    bar(1, -4.5, -0.02, -5, 1)
    bar(2, -0.02, 0.02, -5, 1, 'idle') -- genuinely dead 4 cm center strip
    bar(3,  0.02, 4.5,  -5, 1)
    ledger:observe()
    check('dead 4cm center strip still rejected (profile nil)', ledger.profile == nil)

    -- Dead 4 cm center bar that processed earlier then went idle must NOT get
    -- history seam-bridged in canFinishEarly (frame.seamEligible stays false)!
    setup(9, 80)
    for i = 20, 0, -1 do
        local z = -2.5 - i * 0.22
        pose(z + 6)
        bar(1, -4.5, -0.02, z, 0.4)
        bar(2, -0.02, 0.02, z, 0.4, i <= 10 and 'idle' or nil)
        bar(3,  0.02, 4.5,  z, 0.4)
        ledger:observe()
    end
    local d4, f4 = corner()
    check('prior-processed 4cm center strip going idle never bridged in history',
            ledger.history[ledger.latest].seamEligible == false and not d4 and not f4)
end

print(string.format('fieldwork_coverage: %d cases passed', passed))
return passed
