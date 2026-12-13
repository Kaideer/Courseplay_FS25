--- Additive, forward working strips for verified omissions. No edits to
--- the main route or to the caller's coverage/authorization grid.
CpCoverageFixes = {}

local maxLines, maxLength, maxTrials, maxGroupTrials = 16, 60, 48, 8
local maxTargets, maxGroups, maxWindow = 200000, 4096, 4096
local maxReads, maxPoses = 48000, 2400

local function finite(x)
    return type(x) == 'number' and x > -math.huge and x < math.huge
end

local function cell(grid, x, z)
    local i = math.floor((x-grid.minX)/grid.step)
    local j = math.floor((z-grid.minZ)/grid.step)
    if i >= 0 and j >= 0 and i < grid.columns and j < grid.rows then
        return j*grid.columns + i+1
    end
end

local phases = {}

local function finish(job, reason)
    job.phase, job.reason = 'done', reason
end

local function exhausted(job)
    return job.trials >= maxTrials or job.reads >= maxReads or job.poses >= maxPoses
end

-- Use a sparse index for pending points. Both indexing and flood fill are
-- incremental even for a single connected omission the size of the field.
function phases.index(job)
    local input = job.input
    for i=job.cursor,math.min(#input.targets,job.cursor+2047) do
        local p = input.targets[i]
        if not finite(p.x) or not finite(p.z) or not p.index or cell(input.grid,p.x,p.z) ~= p.index or
                input.grid.cells[p.index] ~= 3 or job.open[p.index] then return finish(job,'invalid') end
        job.open[p.index], job.targetsByIndex[p.index], job.cursor = p, p, i+1
    end
    if job.cursor > #input.targets then job.phase,job.cursor = 'cluster',1 end
end

-- A diagonal run is continuous only when there is an authorized neighbor
-- on at least one side of the shared corner.
function phases.cluster(job)
    local input,open,groups = job.input,job.open,job.groups
    local grid = input.grid
    local function reachable(ix)
        local n = grid.cells[ix]
        return n == 1 or n == 2 or n == 3
    end
    for _=1,1024 do
        local group = job.building
        if group and group[job.frontier] then
            local ix = group[job.frontier].index
            job.frontier = job.frontier+1
            local col = (ix-1)%grid.columns
            for dx = math.max(-1,-col), math.min(1,grid.columns-1-col) do
                for dz = -1,1 do
                    local row = dz*grid.columns
                    local id = ix + dx + row
                    if open[id] and (row == 0 or dx == 0 or reachable(ix+dx) or reachable(ix+row)) then
                        group[#group+1], open[id] = open[id], nil
                    end
                end
            end
        else
            local seed = input.targets[job.cursor]
            if not seed or #groups >= maxGroups then
                table.sort(groups, function(a,b)
                    if #a ~= #b then return #a > #b end
                    return a[1].index < b[1].index
                end)
                job.limited,job.open,job.building = next(open) ~= nil,nil,nil
                job.phase,job.groupIx,job.groupTrials,job.cursor = 'window',1,0,1
                return
            end
            job.cursor = job.cursor+1
            if open[seed.index] then
                job.building,job.frontier = {seed},1
                groups[#groups+1],open[seed.index] = job.building,nil
            end
        end
    end
end

function phases.window(job)
    local group = job.groups[job.groupIx]
    if not group or #job.lines >= job.limit or exhausted(job) then
        local reason
        if job.count < #job.input.targets then
            if job.limited or (group and exhausted(job)) or #job.lines>=job.limit then reason = 'tooLarge'
            elseif job.unknown then reason = 'unknown'
            elseif job.blocked then reason = 'blocked'
            else reason = 'unsupported' end
        end
        return finish(job,reason)
    end
    local points = job.points or {}
    job.points = points
    for _=1,maxWindow do
        local p = group[job.cursor]
        if not p or #points >= maxWindow then break end
        job.cursor = job.cursor+1
        if not job.used[p.index] then
            if #points == 0 then job.first = job.cursor-1 end
            points[#points+1] = p
        end
    end
    if #points < maxWindow and job.cursor <= #group then return end
    if #points == 0 then
        job.groupIx,job.groupTrials,job.cursor,job.points = job.groupIx+1,0,1,nil
        job.groupBlocked,job.groupUnknown = false,false
        return
    end
    if job.groupTrials >= maxGroupTrials then
        if job.groupUnknown then job.unknown = true
        elseif job.groupBlocked then job.blocked = true
        else job.limited = true end
        job.groupIx,job.groupTrials,job.cursor,job.points = job.groupIx+1,0,1,nil
        job.groupBlocked,job.groupUnknown = false,false
        return
    end
    job.boundary,job.row,job.ring,job.cursor,job.phase = nil,nil,1,1,'directions'
end

-- Closest point on a real work edge, or on the local boundary. Coordinates
-- are unshifted. The tractor offset is applied once, during verification.
local function nearest(seed, a, b, best)
    local x,z = b.x-a.x, b.z-a.z
    local d2 = x*x + z*z
    if d2 < 0.0001 then return best end
    local t = math.min(1,math.max(0,((seed.x-a.x)*x + (seed.z-a.z)*z)/d2))
    local dx,dz = a.x + t*x - seed.x, a.z + t*z - seed.z
    local error = dx*dx + dz*dz
    if not best or best.error > error then
        local length = math.sqrt(d2)
        return {error=error, dx=x/length, dz=z/length, side=(dx*z-dz*x)/length}
    end
    return best
end

function phases.directions(job)
    local course,seed = job.input.course,job.points[1]
    for _=1,1024 do
        local ring = job.rings[job.ring]
        local i = job.cursor
        if ring then
            if i <= #ring then
                job.boundary = nearest(seed,ring[i==1 and #ring or i-1],ring[i],job.boundary)
                job.cursor = i+1
            else
                job.ring,job.cursor = job.ring+1,1
            end
        elseif i < course:getNumberOfWaypoints() then
            if CpDemandPlanner.isWorkEdge(course,i) then
                job.row = nearest(seed,course:getWaypoint(i),course:getWaypoint(i+1),job.row)
            end
            job.cursor = i+1
        else
            job.phase = 'orient'
            return
        end
    end
end

local function principal(points)
    local seed = points[1]
    -- Principal direction of this omission, independent of the field angle.
    local x,z,xx,xz,zz = 0,0,0,0,0
    for i,p in ipairs(points) do
        local a,b = p.x-seed.x,p.z-seed.z
        x,z,xx,xz,zz = x+a,z+b,xx+a*a,xz+a*b,zz+b*b
    end
    local theta = 0.5*math.atan2(2*(xz-x*z/#points),xx-zz-(x*x-z*z)/#points)
    return math.cos(theta), math.sin(theta)
end

-- Keep the contiguous part containing the current seed. Projecting a
-- U-shaped cluster onto one axis must not join its two disconnected arms.
local function strip(input, points, dx, dz, shift, half)
    local grid, seed = input.grid, points[1]
    local selected = {}
    for i,p in ipairs(points) do
        local x,z = p.x-seed.x, p.z-seed.z
        local d = x*dx+z*dz
        if math.abs(d) < maxLength and math.abs(x*dz-z*dx-shift) <= half+0.0001 then
            selected[#selected+1] = {d=d,p=p}
        end
    end
    if #selected == 0 then return end
    table.sort(selected,function(a,b) return a.d < b.d end)
    local first,last,previous = 1,#selected,nil
    for i,p in ipairs(selected) do
        if previous and p.d-previous > 1.42*grid.step then
            if previous < 0 then first=i else last=i-1 break end
        end
        previous = p.d
    end
    local pad = math.min(0.5,grid.step/2)
    while selected[last].d-selected[first].d+2*pad > maxLength do
        if selected[first].d < -selected[last].d then first=first+1 else last=last-1 end
    end
    local start, targets = selected[first].d-pad, {}
    for i=first,last do targets[#targets+1] = selected[i].p end
    return {x=seed.x+shift*dz+start*dx, z=seed.z-shift*dx+start*dz, dx=dx,dz=dz,
            length=selected[last].d+pad-start, points=targets, shift=shift}
end

-- A preferred preview is only a hint. It must pass the same full check
-- as a fresh field-edge, original-row or locally shifted alternative.
function phases.orient(job)
    local input,points,boundary,row = job.input,job.points,job.boundary,job.row
    local dx,dz = principal(points)
    local half = input.rig.width/2 - math.min(0.1,input.grid.step/4)
    local tried = {}
    local function propose(x,z,offset)
        offset = math.min(half,math.max(-half,offset))
        for _, old in ipairs(tried) do
            local dot = old.dx*x + old.dz*z
            if math.abs(dot) > 0.9999 and math.abs(old.shift - offset*dot) < 0.05 then return end
        end
        tried[#tried+1] = {dx=x,dz=z,shift=offset}
    end
    if boundary and boundary.error < input.rig.width^2 then
        local inset = input.rig.width/2 + math.min(0.2,input.grid.step/4)
        local shift = boundary.side + (boundary.side < 0 and inset or -inset)
        propose(boundary.dx,boundary.dz,shift)
        propose(boundary.dx,boundary.dz,0)
    end
    if row then
        propose(row.dx,row.dz,row.side)
        propose(row.dx,row.dz,0)
    end
    propose(dx,dz,0)
    local lo,hi = 0,0
    for _,p in ipairs(points) do
        local side = (p.x-points[1].x)*dz-(p.z-points[1].z)*dx
        lo,hi = math.min(lo,side),math.max(hi,side)
    end
    propose(dx,dz,(lo+hi)/2)
    for sign=-1,1,2 do
        propose(dx,dz,sign*math.min(input.grid.step/2,half))
        propose(dx,dz,sign*half)
    end
    job.half,job.directions,job.proposals = half,tried,{}
    job.phase,job.cursor = 'propose',1
end

local function fromHint(hint,points,half)
    local selected = {}
    for i,p in ipairs(points) do
        local x,z = p.x-hint.x,p.z-hint.z
        local d = x*hint.dx+z*hint.dz
        if d>=0 and d<=hint.length and math.abs(x*hint.dz-z*hint.dx)<=half then
            selected[#selected+1]=p
        elseif i==1 then
            return
        end
    end
    return {x=hint.x,z=hint.z,dx=hint.dx,dz=hint.dz,length=hint.length,points=selected,preferred=true}
end

local function sameProposal(a, b)
    if a.preferred or b.preferred or #a.points ~= #b.points then return false end
    if math.abs(a.length - b.length) >= 0.25 then return false end
    local dot = a.dx*b.dx + a.dz*b.dz
    if math.abs(dot) <= 0.9995 then return false end
    local ax, az = a.x + 0.5*a.length*a.dx, a.z + 0.5*a.length*a.dz
    local bx, bz = b.x + 0.5*b.length*b.dx, b.z + 0.5*b.length*b.dz
    return (ax - bx)^2 + (az - bz)^2 < 0.15^2
end

function phases.propose(job)
    local hints = job.input.preferred or {}
    local n = math.min(#hints,maxLines)
    local result = job.proposals
    -- A trial sorts at most one window. Never sort all projected strips
    -- of a dense cluster in one update.
    for _=1,math.max(1,math.floor(maxWindow/#job.points)) do
        local ix,line = job.cursor
        if ix <= n then
            line = fromHint(hints[ix],job.points,job.half)
        else
            local d = job.directions[ix-n]
            if not d then break end
            line = strip(job.input,job.points,d.dx,d.dz,d.shift,job.half)
        end
        if line then
            local duplicate = false
            if not line.preferred then
                for _, old in ipairs(result) do
                    if sameProposal(old, line) then duplicate = true break end
                end
            end
            if not duplicate then
                line.order = ix
                result[#result+1] = line
            end
        end
        job.cursor = ix+1
    end
    if job.cursor <= n+#job.directions then return end
    table.sort(result,function(a,b)
        if a.preferred ~= b.preferred then return a.preferred == true end
        if #a.points ~= #b.points then return #a.points > #b.points end
        if a.length ~= b.length then return a.length < b.length end
        return a.order < b.order
    end)
    job.phase,job.candidate = 'candidate',1
end

local function nearSelected(grid, selected, used, x, z)
    local col = math.floor((x - grid.minX) / grid.step)
    local row = math.floor((z - grid.minZ) / grid.step)
    for dr = -1, 1 do
        local r = row + dr
        if r >= 0 and r < grid.rows then
            for dc = -1, 1 do
                local c = col + dc
                if c >= 0 and c < grid.columns then
                    local ix = r * grid.columns + c + 1
                    if selected[ix] or used[ix] then return true end
                end
            end
        end
    end
    return false
end

-- Check only non-consumptive operations. A full-width secondary pass may
-- overlap existing plowing or a genuinely clear mechanical-weeding margin.
-- No predicted credit is carried into the post-job decision.
local function ground(state, selected, x,z, target)
    local input = state.input
    if state.reads >= maxReads then return false end
    state.reads = state.reads+1
    local index = cell(input.grid,x,z)
    local code = index and input.grid.cells[index]
    if target then
        if code == 4 or code == 6 then state.groupBlocked = true return false end
        if code == 5 then state.groupUnknown = true return nil end
        local allowed,reason = input.allowed(x,z)
        if allowed == nil then state.groupUnknown = true return nil,reason end
        if not allowed then state.groupBlocked = true return false,reason end
        local status, detail, token = input.reader:sample(x,z,true)
        if status == 'unknown' then state.groupUnknown = true return nil,detail end
        if status == 'blocked' or status == 'outside' then state.groupBlocked = true return false,detail end
        if detail == 'dormant' or detail == 'notTargeted' then return false end
        return status == 'needed' and (not target.token or token == target.token)
    end
    if code == 6 or (code == 4 and (not input.hardBlocked or input.hardBlocked[index])) then
        state.groupBlocked = true
        return false
    end
    local bendUncertain = code == 5 and not input.afterWork and state.repeatable and
            input.bendUncertain and input.bendUncertain[index] == true
    if code == 5 and not bendUncertain then
        state.groupUnknown = true
        return nil
    end
    local check = input.contactAllowed or input.allowed
    local allowed,reason = check(x,z)
    if allowed == nil then state.groupUnknown = true return nil,reason end
    if not allowed then state.groupBlocked = true return false,reason end
    if reason == 'inert' then return true,'inert' end
    local kind = input.reader.kind
    if input.reader.contains and not input.reader:contains(x,z) then
        if reason == 'done' then
            return state.repeatable
        elseif reason == 'none' then
            return state.weeder or kind == 'stonePicker'
        elseif reason == 'needed' then
            if not input.afterWork and state.repeatable then return true end
            return state.repeatable and nearSelected(input.grid, selected, state.used, x, z)
        end
        state.groupBlocked = true
        return false,reason
    end
    local status, detail, token = input.reader:sample(x,z,true)
    if status == 'unknown' then state.groupUnknown = true return nil,detail end
    if status == 'blocked' or status == 'outside' then state.groupBlocked = true return false,detail end
    if detail == 'dormant' or detail == 'notTargeted' then state.groupBlocked = true return false,detail end
    if status == 'needed' then
        local p = selected[index]
        if p then return not p.token or token == p.token end
        if state.repeatable and index and state.used[index] then
            local prev = state.targetsByIndex and state.targetsByIndex[index]
            if prev and (not prev.token or token == prev.token) then return true end
        end
        if not input.afterWork and state.repeatable and (code == 1 or code == 2 or bendUncertain) then
            return true
        end
        if state.repeatable and code == nil and nearSelected(input.grid, selected, state.used, x, z) then
            return true
        end
        local q = index and state.targetsByIndex and state.targetsByIndex[index]
        if q and not state.used[index] and (not q.token or token == q.token) then
            local line = state.line
            local dx, dz = q.x - line.x, q.z - line.z
            local d = dx*line.dx + dz*line.dz
            local side = math.abs(dx*line.dz - dz*line.dx)
            if d >= 0 and d <= line.length and side <= input.rig.width/2 then
                state.extraTargets[index] = q
                return true
            end
        end
        state.groupBlocked = true
        return false
    end
    if state.weeder or kind == 'stonePicker' then
        return status == 'done' or status == 'none'
    end
    if state.repeatable then
        return status == 'done'
    end
    return false
end

local function reject(job, noReverse)
    local line = job.line
    if not noReverse and job.symmetric and not job.reversed then
        line.x,line.z = line.x+line.length*line.dx,line.z+line.length*line.dz
        line.dx,line.dz = -line.dx,-line.dz
        job.reversed = true
    else
        job.candidate,job.reversed = job.candidate+1,false
    end
    job.arc,job.raster,job.posesList,job.extraTargets,job.lastProbePose,job.phase = nil,nil,nil,nil,nil,'candidate'
end

function phases.candidate(job)
    local line = job.proposals[job.candidate]
    if not line or exhausted(job) or job.groupTrials >= maxGroupTrials then
        if line and exhausted(job) then job.limited = true
        elseif job.groupUnknown then job.unknown = true
        elseif job.groupBlocked then job.blocked = true
        elseif line then job.limited = true end
        job.phase,job.points,job.proposals = 'window',nil,nil
        job.groupIx,job.groupTrials,job.cursor,job.reversed = job.groupIx+1,0,1,false
        job.groupBlocked,job.groupUnknown = false,false
        return
    end
    job.line = line
    local depth = job.front-job.back
    -- At least one pose must allow lowering without overrunning the strip.
    if job.repeatable and line.length+depth < job.lead or
            not job.repeatable and line.length < depth+job.lead then
        job.groupBlocked = true
        return reject(job, true)
    end
    for _,failed in ipairs(job.input.failed or {}) do
        local side = (line.x-failed.x)*failed.dz-(line.z-failed.z)*failed.dx
        if math.abs(line.dx*failed.dx+line.dz*failed.dz)>0.999 and math.abs(side)<0.2 then
            job.groupBlocked = true
            return reject(job, true)
        end
    end
    job.trials = job.trials+1
    job.groupTrials = job.groupTrials+1
    job.phase,job.cursor,job.selected,job.extraTargets = 'targets',1,{},{}
end

function phases.targets(job)
    local points = job.line.points
    for i=job.cursor,math.min(#points,job.cursor+511) do
        local p = points[i]
        if job.used[p.index] or not ground(job,job.selected,p.x,p.z,p) then return reject(job, true) end
        job.selected[p.index],job.cursor = p,i+1
    end
    if job.cursor <= #points then return end
    job.start,job.finish = -job.front,job.line.length-job.back
    job.stop = job.line.length+math.max(1,math.ceil(-math.min(job.input.rig.backMarker,job.back)+0.5))
    job.d = math.min(job.start,-math.ceil(math.max(4,job.input.rig.frontMarker+3)))
    job.phase,job.verge,job.lastProbePose,job.posesList = 'approach',0,nil,{}
end

local function poseAt(job,d)
    local line = job.line
    local t = math.atan2(-line.dz,line.dx)
    return {x=line.x+line.dx*d-job.offset*line.dz,y=-line.z-line.dz*d-job.offset*line.dx,
            t=t,tTrailer=t}
end

local function probe(job,pose)
    if job.poses >= maxPoses then return false end
    job.poses = job.poses+1
    local guard = job.input.guard
    local clear,hit = job.sweep:checkPose(pose)
    if clear then clear,hit = guard:checkPose(pose) end
    if not clear then
        if not hit or hit.kind=='unknown' then job.groupUnknown = true else job.groupBlocked = true end
        return clear,hit
    end
    local stepDist = 0.5
    if job.lastProbePose then
        stepDist = math.sqrt((pose.x - job.lastProbePose.x)^2 + (pose.y - job.lastProbePose.y)^2)
    end
    job.lastProbePose = pose
    job.verge = guard.centerOutside and job.verge + stepDist or 0
    if job.verge > 2*guard.reach then
        job.groupBlocked = true
        return false, {kind='boundary', reason='off-field travel limit', part='tractor'}
    end
    return true
end

-- The shortest proposed raised approach and run-out are both checked.
-- Actual arrival and articulation are checked again by planMakeup.
function phases.approach(job)
    for _=1,32 do
        if job.d >= job.start then
            job.phase = 'initial'
            return
        end
        if not probe(job,poseAt(job,job.d)) then return reject(job) end
        job.d = job.d+0.5
    end
end

-- The common sweep verifies the initial footprint as well as every move.
function phases.initial(job)
    local input, line = job.input,job.line
    local first = poseAt(job,job.start)
    local function point(d) return {x=line.x+line.dx*d,z=line.z+line.dz*d} end
    local path = {point(job.start),point(job.finish),areas=input.areas,samples=line.points}
    local function allowed(x,z) return ground(job,job.selected,x,z) end
    local function working(pose)
        local clear,hit = probe(job,pose)
        if not clear then return clear,hit end
        job.posesList[#job.posesList+1] = pose
        return true
    end
    job.arc = CpArcWorkCheck.begin(input.vehicle,input.geometry,path,input.rig.width,
            job.offset,false,allowed,working,first)
    if not job.arc then return reject(job) end
    job.phase = 'sweep'
end

function phases.sweep(job)
    local done,clear,reason,info = CpArcWorkCheck.step(job.arc,24)
    if not done then return end
    job.arc = nil
    if not clear or not info or info.checked ~= #job.line.points or info.missing ~= 0 then
        if reason and reason:find('budget',1,true) then job.limited=true
        elseif not info or info.status=='unknown' then job.groupUnknown=true
        elseif info.status=='blocked' then job.groupBlocked=true end
        return reject(job)
    end
    job.phase,job.d = 'exit',job.finish
end

function phases.exit(job)
    for _=1,32 do
        if not probe(job,poseAt(job,math.min(job.d,job.stop))) then return reject(job) end
        if job.d >= job.stop then
            job.phase,job.poseIx,job.face = 'inspect',1,1
            job.seen,job.overlap,job.raster = {},{},nil
            return
        end
        job.d = job.d+0.5
    end
end

local function raster(grid,shape)
    if not shape then return {left=1, right=0, row=1, bottom=0, col=1} end
    local step,x0,z0 = grid.step,grid.minX,grid.minZ
    local left = math.max(1,math.ceil((shape.minX-x0)/step+0.5))
    local right = math.min(grid.columns,math.floor((shape.maxX-x0)/step+0.5))
    local row = math.max(1,math.ceil((shape.minZ-z0)/step+0.5))
    local bottom = math.min(grid.rows,math.floor((shape.maxZ-z0)/step+0.5))
    return {shape=shape, left=left, right=right, row=row, bottom=bottom, col=left}
end

local function accept(job)
    local line = job.line
    local extra = job.extraTargets
    if extra then
        for ix in pairs(extra) do
            if not job.seen[ix] or job.used[ix] then
                job.groupBlocked = true
                return reject(job)
            end
        end
        for ix, q in pairs(extra) do
            if not job.selected[ix] then
                line.points[#line.points+1] = q
            end
        end
    end
    line.overlap,line.id = job.overlap,#job.lines+1
    line.allowed,line.contactAllowed = job.input.allowed,job.input.contactAllowed
    line.halfWidth,line.depth = job.input.rig.width/2,job.front-job.back
    job.lines[line.id] = line
    job.count = job.count+#line.points
    for _,p in ipairs(line.points) do job.used[p.index] = true end
    job.posesList,job.seen,job.points,job.proposals,job.extraTargets,job.lastProbePose = nil,nil,nil,nil,nil,nil
    job.groupBlocked,job.groupUnknown = false,false
    job.phase,job.cursor,job.reversed = 'window',job.first,false
end

-- Check the original survey centres inside each swept face. A blocked cell can
-- be narrower than the distance between implement probes. Multiple contacts
-- by different bars of the same pass count just once.
function phases.inspect(job)
    local input, grid, reads = job.input,job.input.grid,job.reads
    for _=1,4096 do
        local p = job.posesList[job.poseIx]
        if not p then return accept(job) end
        local a = job.raster
        if not a then
            local currFace = CpArcWorkCheck.worldArea(input.geometry,p,input.areas[job.face])
            local prevPose = job.poseIx > 1 and job.posesList[job.poseIx - 1] or nil
            local prevFace = prevPose and CpArcWorkCheck.worldArea(input.geometry,prevPose,input.areas[job.face]) or nil
            a = raster(grid,CpArcWorkCheck.sweptShape(prevFace, currFace))
            job.raster = a
        end
        if a.row > a.bottom or a.left > a.right then
            job.raster,job.face = nil,job.face+1
            if job.face > #input.areas then job.face,job.poseIx = 1,job.poseIx+1 end
        else
            local ix = (a.row-1)*grid.columns+a.col
            if not job.seen[ix] then
                local x,z = grid.minX+(a.col-0.5)*grid.step,grid.minZ+(a.row-0.5)*grid.step
                if CpArcWorkCheck.inSweptShape(x, z, a.shape) then
                    if not ground(job,job.selected,x,z) then return reject(job) end
                    job.seen[ix] = true
                    if not input.afterWork and (grid.cells[ix]==1 or grid.cells[ix]==2 or job.used[ix]) then
                        job.overlap[#job.overlap+1] = ix
                    end
                end
            end
            a.col = a.col+1
            if a.col > a.right then a.col,a.row = a.left,a.row+1 end
            if job.reads-reads >= 640 then return end
        end
    end
end

local function unavailable(reason)
    return {phase='done',lines={},reason=reason}
end

function CpCoverageFixes.start(input)
    local grid, reader, g, rig = input.grid,input.reader,input.geometry,input.rig
    if #input.targets == 0 then return unavailable() end
    if #input.targets > maxTargets then return unavailable('tooLarge') end
    if not g or g.incomplete or not input.areas or not input.areas.complete or input.areas.count ~= 1 or not input.guard or
            not reader or not rig or not finite(rig.width) or rig.width < 0.5 or
            not finite(rig.frontMarker) or not finite(rig.backMarker) or
            not finite(grid.step) or grid.step <= 0 or input.course:getMultiTools() ~= 1 then
        return unavailable('unsupported')
    end
    if input.areas.report and input.areas.report.folded then
        return unavailable('unknown')
    end
    local kind = reader.kind
    local weeder = kind == 'weeder' and reader.repeatSafe == true
    local nonConsumptive = weeder or kind == 'plow' or kind == 'cultivator' or kind == 'roller' or kind == 'stonePicker'
    if not nonConsumptive then
        return unavailable('unsupported')
    end
    local offset = input.baseOffset or rig.toolOffsetX or 0
    local front,back = -math.huge, math.huge
    for _,a in ipairs(input.areas) do
        local z = a.z + (a.trailing and g.hitchZ or 0)
        front = math.max(front,z+math.max(0,a.az)+math.max(0,a.bz))
        back = math.min(back,z+math.min(0,a.az)+math.min(0,a.bz))
    end
    if not finite(offset) or not finite(front) or not finite(back) or front <= back or
            math.max(math.abs(front),math.abs(back),math.abs(rig.frontMarker),math.abs(rig.backMarker)) > 120 then
        return unavailable('unsupported')
    end
    local raw = reader.raw or reader
    local plow = raw.tool and raw.tool.spec_plow
    local lead = math.max(0.75,(0.1+AIUtil.findLoweringDurationMs(input.vehicle)/1000)*3/3.6+0.25)
    local state = {input=input,used={},reads=0,poses=0,trials=0,groupTrials=0,stepCount=0,offset=offset,front=front,back=back,lead=lead,
        sweep=CpRigSweep(input.vehicle,false,rig),weeder=weeder,repeatable=nonConsumptive,
        groupBlocked=false,groupUnknown=false,
        symmetric=math.abs(offset)<0.1 and not (plow and plow.rotationPart and plow.rotationPart.turnAnimation)}
    if not state.sweep.available then return unavailable('unknown') end
    local area = input.course.cpWorkArea
    state.rings = {input.polygon or area and area.polygon or {}}
    for _,ring in ipairs(input.islands or area and area.islands or {}) do
        state.rings[#state.rings+1] = ring
    end
    state.phase,state.cursor,state.open,state.targetsByIndex,state.groups = 'index',1,{},{},{}
    state.lines,state.count,state.limit = {},0,math.min(input.maxLines or maxLines,maxLines)
    return state
end

--- One bounded batch per update. Only fully validated strips are published.
function CpCoverageFixes.step(job)
    if job.phase ~= 'done' then
        job.stepCount = (job.stepCount or 0) + 1
        local reader = job.input.reader
        local checkCurrent = job.stepCount == 1 or job.stepCount % 16 == 0
        if checkCurrent and reader.isCurrent and not reader:isCurrent() then
            job.lines = {}
            finish(job,'changed')
        else
            local posesBefore, readsBefore = job.poses, job.reads
            for _ = 1, 24 do
                phases[job.phase](job)
                if job.phase == 'done' or job.poses - posesBefore >= 64 or job.reads - readsBefore >= 1500 then
                    break
                end
            end
            if job.phase == 'done' and not checkCurrent and reader.isCurrent and not reader:isCurrent() then
                job.lines = {}
                finish(job,'changed')
            end
        end
    end
    if job.phase == 'done' then return true,job.lines,job.reason end
    return false
end

-- No invented main-course waypoint, even for display. The caller uses
-- line.id for diagnostics. Every row retains the actual ground targets.
function CpCoverageFixes.asGap(line, course)
    local ordered, rows = {}, {}
    for _,p in ipairs(line.points) do
        local d = (p.x-line.x)*line.dx + (p.z-line.z)*line.dz
        if not finite(d) or d < 0 or d > line.length then return end
        ordered[#ordered+1] = {p=p,d=d}
    end
    if #ordered == 0 then return end
    table.sort(ordered,function(a,b) return a.d < b.d end)
    local row, first, previous
    for _,item in ipairs(ordered) do
        if not row or item.d-first > 0.4 then
            local boundary = row and (previous+item.d)/2 or 0
            if row then row.to = boundary end
            first, row = item.d, {from=boundary, to=line.length, targets={}, remaining=0}
            rows[#rows+1] = row
        end
        row.remaining = row.remaining+1
        row.targets[row.remaining] = item.p
        previous = item.d
    end
    local gap = {independent=true,ground=true,line=line,attempts=0,remaining=#ordered,
            x=line.x,z=line.z,dx=line.dx,dz=line.dz,length=line.length,rows=rows,step=line.length/#rows}
    function gap:allowsWork(x,z)
        local dx,dz = x-self.x,z-self.z
        local d = dx*self.dx + dz*self.dz
        if d < -line.depth or d > self.length+line.depth or math.abs(dx*self.dz-dz*self.dx) > line.halfWidth then
            return false,'scope'
        end
        return line.allowed(x,z)
    end
    function gap:allowsContact(x,z,live)
        local dx,dz = x-self.x,z-self.z
        local d = dx*self.dx + dz*self.dz
        if d < -line.depth or d > self.length+line.depth or math.abs(dx*self.dz-dz*self.dx) > line.halfWidth then
            return false,'scope'
        end
        if line.contactAllowed then return line.contactAllowed(x,z,live) end
        return line.allowed(x,z)
    end
    return gap
end
