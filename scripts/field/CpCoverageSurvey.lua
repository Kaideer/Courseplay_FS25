--- A field lattice independent of waypoint positions and tool passes.
--- Predicted colors never retire a ground target. Only a later live read
--- can do so. The generation request owns every in-progress cursor.
CpCoverageSurvey = {}
local MAX_CELLS = 160000
local C = {covered=1, overlap=2, missed=3, blocked=4, unknown=5, unreachable=6}

local function finite(n)
    return type(n)=='number' and n > -math.huge and n < math.huge
end

local function cleanMargin(margin)
    if not finite(margin) or margin < 1e-4 then return 0 end
    return margin
end

local function lattice(polygon,width)
    local x0,z0,x1,z1 = math.huge,math.huge,-math.huge,-math.huge
    for _,p in ipairs(polygon) do
        x0,z0 = math.min(x0,p.x),math.min(z0,p.z)
        x1,z1 = math.max(x1,p.x),math.max(z1,p.z)
    end
    local w,h = x1-x0,z1-z0
    if not finite(w+h) or w<=0 or h<=0 then return end
    local step = math.max(0.8,math.min(1.6,width/6),math.sqrt(w*h/32000))
    local columns,rows = math.ceil(w/step),math.ceil(h/step)
    while columns*rows > MAX_CELLS do
        step = step*1.05
        columns,rows = math.ceil(w/step),math.ceil(h/step)
    end
    return {minX=x0,minZ=z0,step=step,columns=columns,rows=rows,cells={},lines={},reasons={}}
end

local function center(grid,index)
    local k = index-1
    return grid.minX + (k%grid.columns+0.5)*grid.step,grid.minZ + (math.floor(k/grid.columns)+0.5)*grid.step
end

local function count(grid, reason)
    local counts = grid.reasons
    counts[reason] = (counts[reason] or 0)+1
end

local function summary(grid)
    local stats = {}
    for key in pairs(C) do stats[key]=0 end
    local keys = {'covered','overlap','missed','blocked','unknown','unreachable'}
    for _,code in pairs(grid.cells) do
        local key = keys[code]
        stats[key] = stats[key]+1
    end
    grid.stats = stats
    local reasons = grid.reasons
    local working = stats.covered+stats.overlap+stats.missed+stats.unreachable
    -- Boundary exclusions, prior completion and a failed query have
    -- different meanings, even with zero painted working cells.
    if working == 0 and (stats.unknown > 0 or not reasons.selected) then
        grid.state, grid.reason = 'unavailable', 'unknown'
    elseif working == 0 and (reasons.denied or reasons.protected or reasons.occupied) then
        grid.state = 'blocked'
        grid.reason = reasons['blocked:crop'] and 'crop' or 'blocked'
    elseif working == 0 and (reasons.done or reasons.none) then
        grid.state = 'empty'
    elseif working == 0 then
        grid.state, grid.reason = 'unavailable', 'unknown'
    elseif stats.missed+stats.unreachable+stats.unknown > 0 or reasons.denied or reasons.protected or reasons.occupied or
            reasons.noToken then
        grid.state = 'partial'
        if not grid.reason and (reasons.protected or reasons.denied or reasons.occupied) then
            grid.reason = reasons['blocked:crop'] and 'crop' or 'blocked'
        end
    else
        grid.state = 'estimated'
    end
end

local function options(settings)
    local selected = {}
    for i,option in ipairs(settings.settings) do selected[i]=tostring(option.current) end
    return table.concat(selected,'/')
end

local function workOptions(vehicle)
    local s=vehicle:getCpSettings()
    local values={CpVehicleSettings.getTurnBoundaryMode(s)}
    for _,name in ipairs({'raiseImplementLate','lowerImplementEarly','toolOffsetX',
            'allowReversePathfinding','loopTurnsOnHeadland','turnSpeed','fieldWorkSpeed'}) do
        local item=s[name]
        if item then
            values[#values+1]=tostring(item.current)..'/'..tostring(item:getValue())
        end
    end
    return table.concat(values,'|')
end

local function budget()
    local spent = 0
    return function(n)
        spent = spent + (n or 1)
        if spent >= 1800 then
            spent = 0
            return true
        end
    end
end

local function context(vehicle,course,reader,polygon,islands,margin,afterWork)
    margin = cleanMargin(margin)
    local rig = CpHeadlandPlanner.measure(vehicle,vehicle:getCourseGeneratorSettings())
    local sweep = CpRigSweep(vehicle,rig.stayOnField,rig)
    local guard = afterWork and CpFieldBoundaryGuard(vehicle,sweep.geometry,rig.boundaryMode) or
            CpFieldBoundaryGuard(vehicle,sweep.geometry,rig.boundaryMode,polygon,islands)
    -- The previous assignment remains installed during an asynchronous
    -- preview. Its field must not veto a proposal on a different field.
    if rig.stayOnField and not afterWork then sweep.boundary = guard end
    local base = afterWork and course:getOffset() or rig.toolOffsetX
    local areas,report = CpArcWorkCheck.measure(vehicle,sweep.geometry,rig.width,not afterWork and 'preview' or false)
    local profile,why = CpArcWorkCheck.straightProfile(areas,sweep.geometry,rig.width,base)
    local ctx = {vehicle=vehicle,course=course,reader=reader,polygon=polygon,islands=islands,
        margin=margin,rig=rig,geometry=sweep.geometry,areas=profile and areas,guard=guard,sweep=sweep,
        baseOffset=base,stepBudget=budget(),front=profile and profile.front,profile=profile,afterWork=afterWork,
        folded=report.folded == true, expandedReference=profile and report.expandedReference == true,
        deferred=report.folded and not report.unknownOperation and (report.valid or 0)>0,
        hardBlocked={},geometryReason=report.reason or why or report.quality}
    ctx.allowed = function(x,z)
        if guard.invalid then return nil,'boundary data' end
        if not guard:insideWorkMargin(x,z,margin) then return false,'scope' end
        return guard:allowsWork(x,z,reader)
    end
    ctx.contactAllowed = function(x,z,live)
        if guard.invalid then return nil,'boundary data' end
        return guard:allowsContact(x,z,reader,margin,live)
    end
    return ctx
end

-- The restricted mask is built only for an edited strip or touch-up.
-- Full-field targets never depend on a centerline or work-width buffer.
local function localIndex(job,record)
    local bins = job.bins
    local width = record.width/2
    local index, part = job.edge or 1,job.part or 1
    local budget = 4096
    while record.edges[index] do
        local e = record.edges[index]
        local n = math.ceil(e.length/8)
        local d = e.length*(part-0.5)/n
        local x,z,r = e.x+e.dx*d,e.z+e.dz*d,width+e.length/(2*n)
        for a=math.floor((x-r)/8),math.floor((x+r)/8) do
            for b=math.floor((z-r)/8),math.floor((z+r)/8) do
                local key = a*65536+b
                local list = bins[key] or {}
                bins[key] = list
                if list[#list] ~= e then list[#list+1] = e end
                if #list>256 then error('restricted work mask too dense') end
                budget=budget-1
            end
        end
        part=part+1
        if part>n then index,part=index+1,1 end
        if budget<=0 then job.edge,job.part=index,part return false end
    end
    job.localMask=function(x,z)
        local list = bins[math.floor(x/8)*65536+math.floor(z/8)]
        if not list then return false end
        for _,e in ipairs(list) do
            local i=record:indexAt(e,x,z)
            if i and record.cells[i] and record.cells[i]>=4 and record.cells[i]~=7 then return true end
        end
        return false
    end
    return true
end

local function observe(r,ctx,index,x,z,points)
    local grid,reader = ctx.grid,ctx.reader
    if r.unavailable or not reader then
        if r.unavailableReason == 'blocked' then
            count(grid,'protected')
            count(grid,'operationDisabled')
            ctx.hardBlocked[index] = true
            return C.blocked
        end
        count(grid,'readerUnavailable')
        return C.unknown
    end
    local allowed,why = ctx.guard:allowsWork(x,z,reader)
    if allowed ~= true then
        if type(why)=='string' and why:find('^work query:') then
            grid.accessError = grid.accessError or why:sub(1,200)
            why = 'work query'
        end
        count(grid,(allowed == false and 'excluded:' or 'accessUnknown:')..tostring(why))
        if allowed == false then
            if why ~= 'outside' and why ~= 'scope' then
                count(grid,'denied')
                ctx.hardBlocked[index] = true
            end
            return C.blocked
        end
        -- Unconfirmed access never creates an executable target.
        points[#points+1]={index=index,token='unknown'}
        return C.unknown
    end
    count(grid,'authorized')
    local status,detail,token = reader:sample(x,z,true)
    count(grid,status)
    count(grid,status..':'..tostring(detail))
    if not grid.example and (status=='blocked' or status=='unknown' or status=='needed') then
        local raw = reader.raw or reader
        grid.example = string.format('%s at %.2f/%.2f ground=%s fruit=%s growth=%s',tostring(detail),x,z,
                tostring(raw.lastGround),tostring(raw.lastFruit),tostring(raw.lastGrowth))
    end
    if status=='blocked' then
        count(grid,'protected')
        ctx.hardBlocked[index] = true
        return C.blocked
    elseif status=='outside' then
        return C.blocked
    elseif status=='done' or status=='none' then
        return nil
    end
    -- Neither a projection nor a parked object cancels an original need.
    -- Only a matching positive token may authorize supplemental work.
    points[#points+1]={index=index,token=token or 'unknown'}
    if status~='needed' then return C.unknown end
    -- The soil can be readable even if a contract lacks a stable ID.
    -- Keep an estimate for the assigned pass, never dispatch a new line
    -- or mark work done using the missing checkpoint identity.
    if not token then count(grid,'noToken') end
    if not ctx.areas then count(grid,'noProfile') return C.unknown end
    count(grid,'projectable')
    return C.missed
end

-- Establish authorization and initial crop state before projecting any
-- movement. Keep the counts of each stage separate from the map palette.
local function survey(r,job)
    local ctx,grid,points = job.ctx,job.ctx.grid,job.points
    local guard = ctx.guard
    local independent,localMask = job.independent,job.localMask
    local total = grid.columns*grid.rows
    local index,observed,scanned = job.index,0,0
    while index<=total and observed<1200 and scanned<12000 do
        local x,z = center(grid,index)
        if guard:insideOutline(x,z) then
            count(grid,'outline')
            if not independent and not (localMask and localMask(x,z)) then
                count(grid,'restricted')
            elseif not guard:insideWorkMargin(x,z,ctx.margin) then
                if guard:contains(x,z) then
                    count(grid,'margin')
                else
                    count(grid,'island')
                    grid.cells[index]=C.blocked
                    ctx.hardBlocked[index]=true
                end
            else
                count(grid,'selected')
                grid.cells[index] = observe(r,ctx,index,x,z,points)
                observed = observed+1
            end
        end
        index = index+1
        scanned = scanned+1
    end
    job.index = index
    r.percentage = 0.55*(job.index-1)/total
    return job.index>total
end

-- Rasterize a swept parallelogram in world coordinates so shallow work areas
-- never leave unpainted stripes between sample poses. Many substeps of one tool
-- pass must not count as repeated applications. Require all active operations
-- before painting green.
local function paint(ctx,prevFace,face,pass,uncertain,bendOnly)
    local shape = CpArcWorkCheck.sweptShape(prevFace, face)
    if not shape then return end
    local grid = ctx.grid
    local step,x0,z0 = grid.step,grid.minX,grid.minZ
    local left = math.max(1,math.ceil((shape.minX-x0)/step+0.5))
    local right = math.min(grid.columns,math.floor((shape.maxX-x0)/step+0.5))
    local top = math.max(1,math.ceil((shape.minZ-z0)/step+0.5))
    local bottom = math.min(grid.rows,math.floor((shape.maxZ-z0)/step+0.5))
    local seen = ctx.seen[face.kind]
    for row=top,bottom do
        local cz = z0+(row-0.5)*step
        for col=left,right do
            local index = (row-1)*grid.columns+col
            local color = grid.cells[index]
            if color and color<=C.missed and color~=C.overlap and seen[index]~=pass then
                local cx = x0+(col-0.5)*step
                if CpArcWorkCheck.inSweptShape(cx, cz, shape) then
                    if uncertain then
                        ctx.uncertain[index]=true
                        if bendOnly then
                            if ctx.bendUncertain[index] ~= false then ctx.bendUncertain[index]=true end
                        else
                            ctx.bendUncertain[index]=false
                        end
                    else
                        if not seen[index] then
                            ctx.complete[index] = (ctx.complete[index] or 0)+1
                        else
                            ctx.repeated[index] = true
                        end
                        seen[index]=pass
                        if ctx.complete[index] == ctx.areas.count then
                            grid.cells[index]=ctx.repeated[index] and C.overlap or C.covered
                        end
                    end
                end
            end
        end
    end
end

local function isProjectedWorkEdge(course, ix, a, b)
    if CpDemandPlanner.isWorkEdge(course, ix, a, b) then return true end
    if ix < 1 or ix >= course:getNumberOfWaypoints() then return false end
    a, b = a or course:getWaypoint(ix), b or course:getWaypoint(ix + 1)
    if not (a:isHeadlandTransition() or b:isHeadlandTransition()) then return false end
    return not a.rev and not b.rev and not a:isOnConnectingPath() and not b:isOnConnectingPath() and
            not course:shouldUsePathfinderToNextWaypoint(ix) and not a:isRowEnd() and not b:isRowStart()
end

local function trackPoint(course,ix,offset,heading,advance,refresh)
    local p = course:getWaypoint(ix)
    local side = offset+(not refresh and p.attributes.cpPreviewOffset or 0)
    return p.x+side*math.sin(heading)+advance*math.cos(heading),
            -p.z-side*math.cos(heading)+advance*math.sin(heading)
end

local function project(r,ctx)
    local course,g,areas = ctx.course,ctx.geometry,ctx.areas
    -- No green cells or touch-up lines from a folded pose. A previously
    -- measured deployed swath may inform the map, never the live ledger.
    if not areas or not ctx.sweep.available or (ctx.folded and not ctx.expandedReference) then return true end
    if not ctx.track then
        ctx.track={first=true,index=1,pass=0,travel=0}
        ctx.seen,ctx.complete,ctx.repeated,ctx.uncertain,ctx.bendUncertain = {},{},{},{},{}
        for kind=1,areas.count do ctx.seen[kind]={} end
    end
    local state = ctx.track
    local settings = ctx.vehicle:getCpSettings()
    local first,pass,pose,prevPose,travel = state.first,state.pass,state.pose,state.prevPose,state.travel
    local n = course:getNumberOfWaypoints()
    local width = ctx.rig.width
    for ix=state.index,n-1 do
        local a,b = course:getWaypoint(ix), course:getWaypoint(ix+1)
        if not isProjectedWorkEdge(course,ix,a,b) or a.dToNext<0.01 then
            first, prevPose = true, nil
        else
            local t = math.atan2(a.z-b.z,b.x-a.x)
            local corner = b:isHeadlandTurn()
            local last = corner or not isProjectedWorkEdge(course,ix+1)
            local startSample = 1
            if first and not state.from then
                pass = pass+1
                local shift = 0
                if a:isHeadlandTurn() and ix>1 then
                    local prev = course:getWaypoint(ix-1)
                    local angle = t-math.atan2(prev.z-a.z,a.x-prev.x)
                    shift = (ctx.rig.backMarker<0 and -1 or 1)*width/2 -
                            math.min(2*width,width/2*math.abs(math.cos(angle)/math.sin(angle)))
                end
                local start = shift-(CpVehicleSettings.lowerEarly(settings) and ctx.rig.frontMarker or ctx.rig.backMarker)
                if CpVehicleSettings.isSmartLower(settings) then start=shift-ctx.rig.frontMarker end
                local x,y = trackPoint(course,ix,ctx.baseOffset,t,start,r.displayOnly)
                pose, prevPose = {x=x,y=y,t=t,tTrailer=t}, nil
                travel = math.huge
                startSample = 0
            end
            local out = last and t or math.atan2(-b.dz,b.dx)
            local finish = 0
            if last then
                local angle,extra
                if corner then
                    angle = math.atan2(-b.dz,b.dx)-t
                    extra = math.min(2*width,width/2*math.abs(math.cos(angle)/math.sin(angle)))
                    finish=(ctx.rig.backMarker<0 and -1 or 1)*width/2 + extra
                end
                if CpVehicleSettings.isSmartRaise(settings) then
                    finish = finish-ctx.front
                    if corner and ctx.rig.backMarker<0 and ctx.reader and ctx.reader.kind~='sow' and
                            ctx.reader.kind~='lime' and ctx.reader.kind~='fertilizer' then
                        local reach = 0
                        for k=ix+1, math.min(ix+96,n-1) do
                            if not CpDemandPlanner.isWorkEdge(course,k) then break end
                            local wp = course:getWaypoint(k+1)
                            if math.abs((wp.x-b.x)*b.dz-(wp.z-b.z)*b.dx)>0.01 then break end
                            reach = course:getDistanceBetweenWaypoints(ix+1,k+1)
                            if wp:isHeadlandTurn() then reach=reach-width/2 break end
                            if reach>=width then break end
                        end
                        finish = CpFieldRouteCheck.projectedLift(ctx.rig,ctx.profile,angle,extra,reach)
                    end
                else
                    finish = finish-(CpVehicleSettings.raiseLate(settings) and ctx.rig.backMarker or ctx.rig.frontMarker)
                end
            end
            local x,y = trackPoint(course,ix+1,ctx.baseOffset,out,finish,r.displayOnly)
            local from = state.from or pose
            local dx,dy = x-from.x,y-from.y
            local d = math.sqrt(dx*dx+dy*dy)
            local change = math.atan2(math.sin(out-from.t),math.cos(out-from.t))
            local samples = math.max(1,math.ceil(d/math.min(0.85,ctx.grid.step)),math.ceil(math.abs(change)*g.reach/0.5))
            if samples>2048 then error('coverage segment exceeds budget') end
            -- Do not credit a reverse cut across a short row or the
            -- tractor run-in while the tool is still raised.
            if dx*math.cos(t)+dy*math.sin(t) >= 0 then
                for k=state.sample or startSample,samples do
                    if k > 0 then
                        local f=k/samples
                        pose=CpRigSweep.advance(g,pose,from.x+f*dx,from.y+f*dy,from.t+f*change)
                        travel = travel+d/samples
                    end
                    local cost = 1+#areas*0.5
                    local cadence = (not ctx.clear or math.abs(change)>0.005) and 0.85 or 1.5
                    if travel >= cadence then
                        ctx.clear,ctx.hit=ctx.sweep:checkPose(pose)
                        local outcome = ctx.clear and 'clear' or ctx.hit and ctx.hit.kind or 'unknown'
                        count(ctx.grid,'pose:'..outcome)
                        travel=0
                        cost = cost + 12
                    end
                    local poseUnknown = not ctx.clear and (not ctx.hit or ctx.hit.kind=='unknown')
                    local changedBend = r.displayOnly and (a.attributes.cpPreviewOffset or b.attributes.cpPreviewOffset)
                    local bendOnly = not poseUnknown and ctx.clear and
                            (a.attributes.cpPreviewUncertain == true or changedBend ~= nil and changedBend ~= false)
                    local unknown = bendOnly or poseUnknown or (ctx.folded and not ctx.clear)
                    if ctx.clear and not unknown then ctx.projected = true end
                    if ctx.clear or unknown then
                        for _,area in ipairs(areas) do
                            local currFace = CpArcWorkCheck.worldArea(g,pose,area)
                            local priorFace = prevPose and CpArcWorkCheck.worldArea(g,prevPose,area) or nil
                            paint(ctx,priorFace,currFace,pass,unknown,bendOnly)
                        end
                    end
                    prevPose = pose
                    if ctx.stepBudget(cost) then
                        state.index,state.from,state.sample=ix,from,k+1
                        state.first,state.pass,state.pose,state.prevPose,state.travel=first,pass,pose,prevPose,travel
                        return false
                    end
                end
            end
            first = last
            if first then prevPose = nil end
        end
        r.percentage=0.55+0.30*ix/n
        state.index,state.from,state.sample=ix+1,nil,nil
        if ctx.stepBudget(0.25) then
            state.first,state.pass,state.pose,state.prevPose,state.travel=first,pass,pose,prevPose,travel
            return false
        end
    end
    ctx.seen,ctx.complete,ctx.repeated=nil,nil,nil
    return true
end

local function correction(ctx,targets,maxLines)
    if #targets==0 then return true end
    if ctx.folded then return true end
    if not ctx.areas or not ctx.sweep.available or maxLines<1 then
        ctx.grid.reason = maxLines<1 and 'tooLarge' or 'unknown'
        return true
    end
    if not ctx.fixes then
        ctx.targets,ctx.maxLines = targets,math.min(maxLines,16)
        ctx.fixes = CpCoverageFixes.start(ctx)
    end
    local done,lines,reason = CpCoverageFixes.step(ctx.fixes)
    if not done then return false end
    ctx.grid.reason,ctx.grid.lines = reason,lines or {}
    return true
end

local function preview(r,course)
    local job=r.coverage
    if not job.ctx then
        local margin = cleanMargin(r.settings.fieldMargin:getValue())
        local ctx = context(r.vehicle,course,r.reader,r.polygon,r.islands,margin,false)
        local grid = lattice(r.polygon,ctx.rig.width)
        if not grid or ctx.guard.invalid then return true,nil,not grid and 'invalid lattice' or 'boundary data' end
        ctx.grid=grid
        job.independent = not r.originalTask and not r.makeup and not r.smart and r.source.cpFieldGenerated and
                not r.source:wasEditedByCourseEditor()
        job.ctx,job.points,job.index,job.bins = ctx,{},1,{}
    end
    local ctx,independent=job.ctx,job.independent
    local grid,margin,points=ctx.grid,ctx.margin,job.points
    if not independent and not job.localMask and r.record and not localIndex(job,r.record) then return false end
    if not job.surveyed then
        if not survey(r,job) then return false end
        job.surveyed=true
    end
    if not job.projected then
        if not r.noRows and grid.reasons.projectable then
            local ok,done = pcall(project,r,ctx)
            if not ok then
                -- Discard partial colors, retain the independently surveyed
                -- targets for review even when one segment exceeds budget.
                ctx.projectionFailed = true
                CpUtil.infoVehicle(r.vehicle,'Coverage projection unavailable: %s',tostring(done))
            elseif not done then return false end
        end
        job.projected,job.residual,job.index=true,{},1
    end
    local residual=job.residual
    local obstacleChecks = 0
    for i=job.index,math.min(#points,job.index+4095) do
        local p=points[i]
        if ctx.projectionFailed and grid.cells[p.index]<=C.missed then
            grid.cells[p.index]=C.unknown
            if ctx.bendUncertain then ctx.bendUncertain[p.index]=nil end
            count(grid,'uncertainProjection')
        elseif grid.cells[p.index]==C.missed then
            if not r.noRows and (not ctx.projected or ctx.uncertain and ctx.uncertain[p.index]) then
                grid.cells[p.index]=C.unknown
                if not ctx.projected and ctx.bendUncertain then ctx.bendUncertain[p.index]=nil end
                count(grid,'uncertainProjection')
            else
                local x,z=center(grid,p.index)
                local occupied,hit = ctx.sweep:cellObstacle(x,z,grid.step)
                obstacleChecks = obstacleChecks+1
                if occupied == nil or hit and hit.kind=='unknown' and not hit.node then
                    grid.cells[p.index]=C.unknown
                    count(grid,'obstacleUnknown')
                elseif occupied then
                    grid.cells[p.index]=C.blocked
                    ctx.hardBlocked[p.index]=true
                    count(grid,'occupied')
                    count(grid,'obstacle:'..tostring(hit and hit.kind))
                elseif p.token ~= 'unknown' then
                    residual[#residual+1]={x=x,z=z,index=p.index,token=p.token}
                end
            end
        end
        job.index=i+1
        if obstacleChecks >= 256 then break end
    end
    if job.index<=#points then return false end
    r.percentage=math.min(0.99,0.86+0.13*(1-1/(1+(job.iterations or 0)/50)))
    job.iterations=(job.iterations or 0)+1
    if not independent and #residual>0 then grid.reason='restricted' end
    if independent and not r.record and not r.displayOnly then grid.reason=r.unavailable and 'unknown' or 'tooLarge' end
    if independent and r.record and not r.unavailable then
        local ok,done = pcall(correction,ctx,residual,16)
        if not ok then
            grid.lines, grid.reason = {}, 'unknown'
            CpUtil.infoVehicle(r.vehicle,'Coverage touch-up preview unavailable: %s',tostring(done))
        elseif not done then return false end
        -- The checkpoint always receives the original survey, including
        -- predicted green cells. A failed optional save cannot erase the map.
        if not r.record:setCoverage(grid,points,margin) then
            grid.lines, grid.reason, grid.unsaved = {}, 'unknown', true
        end
        local hints = {}
        -- Repaint only after complete per-candidate permission, sweep and
        -- contact checks. Keep all original targets for post-work review.
        for i,line in ipairs(grid.lines) do
            line.id=i
            hints[i] = {x=line.x,z=line.z,dx=line.dx,dz=line.dz,length=line.length}
            for _,p in ipairs(line.points) do grid.cells[p.index]=C.covered end
            for _,index in ipairs(line.overlap or {}) do
                if grid.cells[index]==C.covered then grid.cells[index]=C.overlap end
            end
        end
        -- Keep no permission or stale collision result in the hints. The
        -- worker must check these proposed lines again after the main run.
        r.record.coverageHints = hints
        grid.lines=hints
    end
    for _,p in ipairs(residual) do
        if grid.cells[p.index]==C.missed and grid.reason=='blocked' then grid.cells[p.index]=C.unreachable end
    end
    summary(grid)
    grid.refreshable = independent and r.full and not r.unavailable and not r.noRows
    if ctx.deferred and not r.unavailable and not ctx.projectionFailed and not grid.unsaved and
            grid.reasons.needed and grid.state ~= 'blocked' and not grid.reasons.denied and
            not grid.reasons.protected and (r.record or r.displayOnly) then
        grid.deferred = true
        grid.reason = ctx.expandedReference and 'reference' or 'folded'
        grid.state = 'partial'
    end
    grid.vehicle,grid.settings,grid.reader = r.vehicle,r.setup,r.reader
    grid.polygon,grid.workOptions,grid.margin = r.polygon,r.workOptions,margin
    grid.count,grid.edited = course:getNumberOfWaypoints(),course:wasEditedByCourseEditor()
    local sig, sigReady = CpActiveWorkAreas.signature(r.vehicle)
    grid.signature, grid.signatureReady = sig, sigReady
    r.percentage=1
    return true,grid
end

-- Menu-owned, cancellable and display-only. A changed implement can be
-- surveyed against the same whole-field lines. Never expand a local task,
-- carry a changed boundary across fields, or write to the resume record.
local function refreshMap(vehicle,course,grid,request)
    if vehicle:cpIsFieldBoundaryDetectionRunning() then return nil,nil,true end
    if course:getNumberOfWaypoints()~=grid.count or course:wasEditedByCourseEditor()~=grid.edited or
            vehicle:cpGetFieldPolygon()~=grid.polygon then return end
    local settings = vehicle:getCourseGeneratorSettings()
    local sig, ready = CpActiveWorkAreas.signature(vehicle)
    local setup, work = options(settings), workOptions(vehicle)
    if not request and setup==grid.settings and work==grid.workOptions and ready==grid.signatureReady and
            sig==grid.signature and (not grid.reader or grid.reader:isCurrent()) then
        grid.nextValidation=(g_updateLoopIndex or 0)+12
        return grid
    end
    if not grid.refreshable or not course.cpFieldGenerated or course.cpDemand or grid.edited or
            course:getMultiTools()~=1 or
            cleanMargin(settings.fieldMargin:getValue())~=grid.margin then return end
    if not sig or not ready then return nil,nil,true end
    if not request or request.grid~=grid or request.equipment~=sig or request.setup~=setup or request.workOptions~=work then
        local islands = vehicle:cpGetIslandPolygons()
        local reader = CpDemandSession.previewReader(vehicle,grid.polygon,islands)
        if not reader then return nil,nil,true end
        request = {vehicle=vehicle,settings=settings,setup=setup,source=course,grid=grid,full=true,
                reader=reader,polygon=grid.polygon,islands=islands,displayOnly=true}
        CpCoverageSurvey.start(request,course)
    end
    request.frames=request.frames+1
    if request.frames>12000 or request.frames%16==1 and not request.reader:isCurrent() then return nil,nil,true end
    local done,result=CpCoverageSurvey.advance(request)
    if not done then return nil,request end
    if result==course and request.reader:isCurrent() and request.preview then
        course.cpCoveragePreview=request.preview
        return request.preview
    end
    return nil,nil,true
end

function CpCoverageSurvey.getPreview(vehicle,request)
    local course = vehicle and vehicle.getFieldWorkCourse and vehicle:getFieldWorkCourse()
    local grid = course and course.cpCoveragePreview
    if not grid or grid.vehicle~=vehicle or vehicle:getIsCpActive() then return end
    if not request and grid.nextValidation and (g_updateLoopIndex or 0)<grid.nextValidation then return grid end
    local ok,result,pending,retry = pcall(refreshMap,vehicle,course,grid,request)
    if ok and (result or pending) then return result,pending end
    -- A temporarily unavailable reader hides the old colors without
    -- erasing the identity needed to retry when reopening the overlay.
    if ok and retry then grid.nextValidation=nil else course.cpCoveragePreview=nil end
    if not ok then CpUtil.infoVehicle(vehicle,'Coverage refresh unavailable: %s',tostring(result)) end
end

function CpCoverageSurvey.start(r,course)
    r.result,r.percentage,r.frames = course,0,0
    local sig, sigReady = CpActiveWorkAreas.signature(r.vehicle)
    r.equipment, r.equipmentReady = sig, sigReady
    r.workOptions = workOptions(r.vehicle)
    r.coverage = {}
end

local function locator(r,x,z,dx,dz,length)
    local c = Course(r.vehicle,{{x=x,z=z},{x=x+length*dx,z=z+length*dz}},false)
    c:setWorkWidth(r.settings.workWidth:getValue())
    c.cpIndependentOnly=true
    c.cpDemandPatches={{firstIx=1,lastIx=2,samples={},audit={}}}
    return c
end

local function report(r, grid)
    local counts = {}
    for key,value in pairs(grid.reasons) do counts[#counts+1] = key..'='..value end
    table.sort(counts)
    local raw = r.reader and (r.reader.raw or r.reader)
    CpUtil.infoVehicle(r.vehicle,'Field coverage %.2f m: covered %d, repeated %d, missed %d, blocked %d, unknown %d, unreachable %d, extra lines %d (%s, %s)',
            grid.step,grid.stats.covered,grid.stats.overlap,grid.stats.missed,grid.stats.blocked,
            grid.stats.unknown,grid.stats.unreachable,#grid.lines,grid.state,tostring(grid.reason or 'survey'))
    CpUtil.infoVehicle(r.vehicle,'Coverage stages: reader=%s, geometry=%s, %s%s%s%s',
            tostring(raw and raw.kind or r.unavailableReason or 'unavailable'),tostring(r.coverage.ctx.geometryReason),
            table.concat(counts,', '), grid.example and ', sample '..grid.example or '',
            grid.accessError and ', '..grid.accessError or '',
            raw and raw.lastError and ', error '..raw.lastError:sub(1,200) or '')
end

-- A missing estimate cannot turn a selective request into the original
-- full course. Only an unchanged full-field request already owns it.
function CpCoverageSurvey.withoutPreview(r, reason)
    local sig, sigReady = CpActiveWorkAreas.signature(r.vehicle)
    if not r.full or not r.coverage or not r.result or not r.equipment or
            sigReady ~= r.equipmentReady or r.equipment ~= sig or r.workOptions ~= workOptions(r.vehicle) then
        return true,nil,'changed'
    end
    r.coverage, r.record, r.result.cpCoveragePreview = nil, nil, nil
    r.coverageMessage = 'CP_coverage_unavailable'
    CpUtil.infoVehicle(r.vehicle,'Full field course retained without coverage estimate: %s',tostring(reason))
    return true,r.result
end

function CpCoverageSurvey.advance(r)
    local sig, sigReady = CpActiveWorkAreas.signature(r.vehicle)
    if sigReady ~= r.equipmentReady or r.equipment ~= sig or r.workOptions ~= workOptions(r.vehicle) then
        return true,nil,'changed'
    end
    local ok,done,grid,why=pcall(preview,r,r.result)
    if not ok then
        CpUtil.infoVehicle(r.vehicle,'Coverage preview unavailable: %s',tostring(done))
        grid,why=nil,'unavailable'
    elseif not done then return false
    elseif grid then report(r,grid)
    else CpUtil.infoVehicle(r.vehicle,'Coverage preview unavailable: %s',tostring(why)) end
    r.coverage = nil
    if r.noRows then
        local line = grid and grid.lines[1]
        if not line then
            if grid and grid.state=='blocked' then return true,nil,'blocked' end
            if grid and grid.state=='empty' then return true,nil,r.noRows end
            return true,nil,'incomplete'
        end
        r.result = locator(r,line.x,line.z,line.dx,line.dz,line.length)
        grid.count,grid.edited = 2,false
    end
    if r.displayOnly then
        r.preview=grid
        return true,r.result
    end
    r.result.cpCoveragePreview = grid
    if grid and grid.state=='blocked' then
        r.coverageMessage = grid.reason=='crop' and 'CP_coverage_cropProtected' or
                grid.reasons.denied and not grid.reasons.protected and not grid.reasons.occupied and
                'CP_fieldwork_noAccess' or 'CP_demand_blocked'
    elseif grid and grid.deferred and not why then
        r.coverageMessage = grid.reason == 'reference' and 'CP_coverage_reference' or 'CP_coverage_folded'
    elseif not grid or why or not r.record or grid.unsaved or grid.state=='unavailable' then
        r.coverageMessage='CP_coverage_unavailable'
    elseif grid.state=='partial' then
        r.coverageMessage='CP_coverage_partial'
    elseif grid.state=='empty' then
        r.coverageMessage='CP_coverage_noDemand'
    end
    return true,r.result
end

-- Existing ground-audit reservations take precedence. A pass that was
-- merely predicted on the map is not a reservation.
local function reserved(gaps,p,width)
    for _,gap in ipairs(gaps) do
        local x,z = p.x-gap.x,p.z-gap.z
        local d = x*gap.dx+z*gap.dz
        if d>=0 and d<=gap.length and math.abs(x*gap.dz-z*gap.dx)<=width/2 then return true end
    end
    return false
end

local function checkOriginal(record,ctx,reader,gaps,final,owner)
    local coverage = record.coverage
    if not ctx.grid then
        local saved = coverage.grid
        ctx.grid = {minX=saved.minX,minZ=saved.minZ,columns=saved.columns,rows=saved.rows,
                step=saved.step,cells={},lines={}}
        ctx.kept,ctx.deficits,ctx.cursor,ctx.original = {},{},1,coverage
    end
    if ctx.original~=coverage then error('independent targets changed') end
    local grid = ctx.grid
    local sameDay = reader.sameDay
    if sameDay==nil then sameDay = record.meta.day==tostring(g_currentMission.environment.currentDay) end
    local remaining,targets = ctx.kept,ctx.deficits
    local total,reads = grid.columns*grid.rows,0
    for i=ctx.cursor,math.min(total,ctx.cursor+2047) do
        ctx.cursor=i+1
        local id = coverage.cells[i]
        if id then
            local p = {index=i,token=coverage.tokens[id]}
            local x,z = center(grid,p.index)
            local allowed,why = ctx.allowed(x,z)
            local status,detail,token
            if allowed then status,detail,token = ctx.reader:sample(x,z,true) end
            local keep = true
            if not allowed then
                grid.cells[p.index] = allowed == false and C.blocked or C.unknown
                if allowed == false and why ~= 'outside' and why ~= 'scope' then
                    ctx.hardBlocked[p.index] = true
                end
            elseif status=='blocked' or status=='outside' then
                grid.cells[p.index] = C.blocked
                if status=='blocked' then ctx.hardBlocked[p.index] = true end
            elseif status=='done' or status=='none' and detail~='notTargeted' then
                grid.cells[p.index],keep = C.covered,false
            elseif status=='needed' and p.token~='unknown' and ctx.reader.raw:canResumeTarget(p.token,token,sameDay) then
                p.x,p.z=x,z
                if not final and not reserved(gaps,p,ctx.rig.width) and
                        (not ctx.failed or reserved(ctx.failed,p,ctx.rig.width)) then
                    local occupied,hit = ctx.sweep:cellObstacle(x,z,grid.step)
                    if occupied==false then
                        targets[#targets+1] = p
                        grid.cells[p.index] = C.missed
                    else
                        local blocked = occupied and hit and (hit.kind~='unknown' or hit.node)
                        grid.cells[p.index] = blocked and C.blocked or C.unknown
                        if blocked then ctx.hardBlocked[p.index] = true end
                    end
                end
            else
                grid.cells[p.index] = C.unknown
            end
            if keep then remaining[#remaining+1]=p end
            reads=reads+1
            if reads>=128 then break end
        end
    end
    if owner then owner.percentage=0.75*(ctx.cursor-1)/total end
    if ctx.cursor<=total then return end
    if not final and not correction(ctx,targets,math.min(16-#gaps,ctx.remainingLines or 16)) then return end
    return grid,remaining
end

function CpCoverageSurvey.review(demand,final)
    local record,reader = demand.audit.record,demand.reader
    local vehicle,course = demand.s.vehicle,demand.course
    local ctx=demand.coverageReview
    if not ctx then
        demand.s:resetApproachOffset()
        local boundary = reader.boundary or reader
        local area = course.cpDemand or course.cpWorkArea or record
        ctx = context(vehicle,course,boundary,area.polygon or record.polygon,area.islands,
                record.coverage.margin,true)
        ctx.failed = demand.retryZones
        ctx.preferred = not ctx.failed and record.coverageHints or nil
        ctx.remainingLines = 16 - (demand.extraLines or 0)
        demand.coverageReview=ctx
    end
    local gaps = demand.ledger.gaps
    local grid,remaining = checkOriginal(record,ctx,reader,gaps,final and not ctx.failed)
    if not grid then return false end
    demand.coverageReview=nil
    if not reader:isCurrent() or not record:setCoverage(grid,remaining,ctx.margin) then return true,false end
    if not final or ctx.failed then
        record.meta.coverageAttempted='1'
        for i,line in ipairs(grid.lines) do
            line.id = (demand.extraLines or 0)+i
            local gap = CpCoverageFixes.asGap(line,course)
            if gap and gap.allowsWork and #gaps<16 then gaps[#gaps+1]=gap end
        end
        demand.extraLines = (demand.extraLines or 0)+#grid.lines
    end
    demand.s:info('Independent ground review: %d outstanding, %d supplemental lines, final %s (%s)',
            #remaining,#grid.lines,tostring(final),tostring(grid.reason or (#remaining==0 and 'complete' or 'pending')))
    return true,#remaining==0
end

-- With no remaining row, supply a navigation target only. Field work
-- starts in the stationary review task, never on the navigation stub.
local function independentEntry(r,ctx,grid,remaining)
    local record = r.record
    if not r.reader:isCurrent() then return nil,'changed' end
    if #remaining==0 then
        if r.reader.unresolved or r.reader.cornerPending then
            if r.reader.cornerPending then r.reader.arcUnresolved=true end
            return nil,'incomplete'
        end
        r.retiredGrid=grid
        return nil,'empty'
    end
    local line = grid.lines[1]
    -- When the parked implement is folded the actual sweep must be
    -- deferred to the stationary review after deployment.
    if not line and ctx.areas then return nil,'incomplete' end
    local point = line
    if point and (not point.x or not point.z or not ctx.allowed(point.x,point.z)) and line.points then
        for _,p in ipairs(line.points) do
            if p.x and p.z and ctx.allowed(p.x,p.z) then point = p break end
        end
    end
    if not point then
        for _,p in ipairs(remaining) do
            if p.x and grid.cells[p.index]==C.missed then point=p break end
        end
    end
    if not point then return nil,'incomplete' end
    if not point.x or not point.z or not ctx.allowed(point.x,point.z) then return nil,'incomplete' end
    local original = record.source:getWaypoint(1)
    local dx,dz = line and line.dx or original.dx,line and line.dz or original.dz
    local length = point == line and line.length or 1
    return locator(r,point.x,point.z,dx,dz,length)
end

function CpCoverageSurvey.resumeOnly(r)
    if not r.independent then
        r.independent=context(r.vehicle,r.source,r.reader.boundary,r.polygon,r.islands,r.record.coverage.margin,false)
        r.independent.afterWork=true
        r.frames=0
    end
    local grid,remaining=checkOriginal(r.record,r.independent,r.reader,{},false,r)
    if not grid then return false end
    return true,independentEntry(r,r.independent,grid,remaining)
end
