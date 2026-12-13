--- Authorize only the live contact area of a selective job. The field reader
--- owns crop, soil, ownership and task scope. Vehicle collision checks remain
--- independent of this work gate.
---@class CpDemandGuard
CpDemandGuard = CpObject()

local maxFootprint = 160
-- A wide weeder's lead can occupy several complete strips. Leave room
-- for those and exact-target checks without ever thinning the sample grid.
local maxProbes = 320

function CpDemandGuard:init(strategy, reader)
    self.strategy, self.reader = strategy, reader
end

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function valid(node)
    return finite(node) and node > 0 and entityExists(node)
end

-- The implement is still raised at entry. Read the selected sections, not
-- getIsWorkAreaActive(), which also requires actual ground contact. A raised
-- projection may veto a lowering command but cannot confirm work was done.
local function toolPoints(raw, width)
    local tool = raw.tool
    if not tool or not valid(tool.rootNode) or not tool.spec_workArea then return nil, 'missing implement' end
    local faces, _, report = CpActiveWorkAreas.read(raw.vehicle, nil, false)
    if not report.complete then return nil, report.reason end
    local x, _, z = getWorldTranslation(tool.rootNode)
    local dx, _, dz = localDirectionToWorld(tool.rootNode, 0, 0, 1)
    local norm = math.sqrt(dx*dx + dz*dz)
    if not finite(norm) or norm < 0.01 then return nil, 'implement direction' end
    dx, dz = dx / norm, dz / norm
    local points, leading = {}, {}
    local lo, hi = math.huge, -math.huge
    local function point(px, pz)
        local side = (px - x)*dz - (pz - z)*dx
        local forward = (px - x)*dx + (pz - z)*dz
        local p = {x = px, z = pz, forward = forward}
        points[#points + 1] = p
        local column = math.floor(side + 0.5)
        if not leading[column] or leading[column].forward < forward then leading[column] = p end
        lo, hi = math.min(lo, side), math.max(hi, side)
    end
    local footprintLimit = math.max(maxFootprint, math.min(640, math.ceil(width * 8) + 96))
    for _, a in ipairs(faces) do
        if a.kind ~= raw.areaType then return nil, 'operation mismatch' end
        local span = math.sqrt(a.ax*a.ax + a.az*a.az)
        local columns = math.max(1, math.ceil(span / 1.25))
        local rows = math.max(1, math.ceil(math.sqrt(a.bx*a.bx + a.bz*a.bz) / 2))
        if #points + (columns + 1)*(rows + 1) > footprintLimit then return nil, 'footprint budget' end
        local inset = math.min(0.1 / span, 0.2)
        for i = 0, columns do
            local t = inset + (1 - 2*inset)*i/columns
            for j = 0, rows do
                point(a.x + a.ax*t + a.bx*j/rows, a.z + a.az*t + a.bz*j/rows)
            end
        end
    end
    if #points == 0 or hi - lo < width - 0.4 or hi - lo > width + 0.2 then
        return nil, 'working span mismatch'
    end
    return points, leading, dx, dz
end

-- Only look near the active work waypoint. In a long winding headland the
-- start and finish can coincide; using the nearest point globally could
-- accidentally authorize an adjacent row or end the pass immediately.
local function localEdges(s, patch, entering, plan)
    local course = plan and plan.course or s.fieldWorkCourse
    local first = plan and plan.workStartIx or patch.firstIx
    local last = plan and plan.workEndIx or patch.lastIx
    if not course or not first or not last or first >= last then return end
    local anchor
    if entering then
        anchor = plan and first or (s.turnContext and s.turnContext.turnEndWpIx) or s.startWaypointIx
    elseif s.ppc:getCourse() == course then
        anchor = s.ppc:getRelevantWaypointIx()
    elseif s.turnContext then
        -- While the PPC follows a temporary turn the newly lowered tool
        -- already belongs to the next row, not to the row just finished.
        local finishing = s.state == s.states.TURNING and s.aiTurn and s.aiTurn:isFinishingRow()
        anchor = finishing and s.turnContext.turnStartWpIx or s.turnContext.turnEndWpIx
    end
    if not anchor or anchor < first or (anchor > last + 1 and not plan) then return end
    anchor = math.min(last, anchor)
    local edges = {}
    for i = math.max(first, anchor - 36), math.min(last - 1, anchor + 16) do
        local a, b = course:getWaypoint(i), course:getWaypoint(i+1)
        local dx, dz = b.x-a.x, b.z-a.z
        local length = math.sqrt(dx*dx + dz*dz)
        if not finite(length) or length < 0.01 then return end
        edges[#edges + 1] = {x = a.x, z = a.z, dx = dx/length, dz = dz/length,
                length = length, first = i == first, last = i == last - 1,
                index = i, station = a.dToHere}
    end
    return edges
end

-- A weeder can straddle a spot shorter than its physical footprint. A
-- harmless margin is allowed only on the original contiguous working line,
-- never on a cropped-out transfer, another row or a different work order.
local function inSourceMargin(s, patch, plan, x, z, before)
    if plan and plan.gap.independent then
        if plan.gap.allowsContact then return plan.gap:allowsContact(x,z,true) == true end
        return plan.gap:allowsWork(x,z) == true
    end
    local main = s.fieldWorkCourse
    local source = plan and main or (main.cpDemand and main.cpDemand.source)
    if not source then return false end
    local first = plan and plan.gap.startIx or patch.sourceFirstIx
    local last = plan and plan.gap.endIx or patch.sourceLastIx
    if plan and main.cpDemand and main.cpDemand.source and s.demand then
        local original = s.demand.patchByIx[first]
        if not original or last > original.lastIx then return false end
        source = main.cpDemand.source
        first = original.sourceFirstIx + first - original.firstIx
        last = original.sourceFirstIx + last - original.firstIx
    end
    local backwards = before
    if plan and plan.reverseDirection then backwards = not backwards end
    local ix, step = backwards and first or last - 1, backwards and -1 or 1
    for n = 1, 8 do
        if not CpDemandPlanner.isWorkEdge(source, ix) then return false end
        if n > 1 and source:isHeadlandTurnAtIx(backwards and ix + 1 or ix) then return false end
        local a, b = source:getWaypoint(ix), source:getWaypoint(ix+1)
        local dx, dz = b.x - a.x, b.z - a.z
        local length = math.sqrt(dx*dx + dz*dz)
        if length < 0.01 then return false end
        local d = ((x-a.x)*dx + (z-a.z)*dz)/length
        local side = ((x-a.x)*dz - (z-a.z)*dx)/length
        if d >= 0 and d <= length and math.abs(side) <= s.workWidth / 2 then return true end
        ix = ix + step
    end
    return false
end

local function project(edges, x, z, halfWidth)
    local best, along, nearest, distance = nil, nil, nil, math.huge
    for _, edge in ipairs(edges) do
        local d = (x-edge.x)*edge.dx + (z-edge.z)*edge.dz
        local side = (x-edge.x)*edge.dz - (z-edge.z)*edge.dx
        local outside = math.max(-d, d-edge.length, 0)
        local error = side*side + outside*outside
        if math.abs(side) <= halfWidth + 0.05 and error < distance and
                (outside <= 0.01 or d < 0 and edge.first or d > edge.length and edge.last) then
            best, along, nearest, distance = edge, d, side, error
        end
    end
    if best then return best, along, nearest end
end

-- Recover the exact originally selected sample near a moving work-area
-- probe. Only used after the actual world position passed ownership and
-- crop checks. Never widen a previous job's target set.
local function targetAt(patch, plan, edge, along, x, z)
    local best, distance = nil, math.huge
    local function consider(p)
        local dx, dz = p.x-x, p.z-z
        local d = dx*dx + dz*dz
        if d < distance and math.abs(dx*edge.dx + dz*edge.dz) <= 0.51 and
                math.abs(dx*edge.dz - dz*edge.dx) <= 0.51 then
            best, distance = p, d
        end
    end
    if plan then
        local gap = plan.gap
        -- Adjacent source edges can have different sample spacing. Locate
        -- the original targets by projection, not a rounded average step.
        for i = plan.first, plan.last do
            local targets = gap.rows[i].targets
            if not targets or not targets[1] then return end
            local d = (targets[1].x-x)*gap.dx + (targets[1].z-z)*gap.dz
            if d > 0.6 then break end
            if d >= -0.6 then
                for _, p in ipairs(targets) do consider(p) end
            end
        end
    else
        local samples = patch.samples
        local sourceIx = patch.sourceFirstIx + edge.index - patch.firstIx
        local first = edge.first and patch.start.t or 0
        local last = edge.last and patch.finish.t or 1
        local t = first + (last-first)*((along-0.51) / edge.length)
        local lo, hi = 1, #samples + 1
        while lo < hi do
            local mid = math.floor((lo+hi)/2)
            local p = samples[mid]
            if p.sourceIx < sourceIx or p.sourceIx == sourceIx and p.t < t then lo = mid + 1 else hi = mid end
        end
        for i = lo, math.min(#samples, lo + 191) do
            local p = samples[i]
            if p.sourceIx ~= sourceIx or p.t > t + 1.02*(last-first)/edge.length then break end
            consider(p)
        end
    end
    return best
end

local function boundaryGuard(self)
    local s = self.strategy
    local mode = CpVehicleSettings.getTurnBoundaryMode(s.settings)
    local course = s.fieldWorkCourse
    if not self.boundaryGuard or self.boundaryMode ~= mode or self.boundaryCourse ~= course then
        self.boundaryGuard = CpFieldBoundaryGuard(s.vehicle, nil, mode)
        self.boundaryMode, self.boundaryCourse = mode, course
    end
    local record, area = course and course.cpResume, course and course.cpWorkArea
    local margin = record and record.coverage and record.coverage.margin or area and area.margin or 0
    if not finite(margin) or margin < 1e-4 then margin = 0 end
    return self.boundaryGuard, margin
end

-- Independent repairs may be entirely outside every row rectangle. Check
-- the reserved work zone and the clipped live reader, then compare the
-- original token of every still-needed cell. Existing mixed-footprint
-- rules continue to decide whether a completed neighbor can be crossed.
function CpDemandGuard.sampleIndependent(reader, record, gap, x, z, expectedToken, reserved, allowContact)
    if not record or not record:hasCoverageTargets(reader.makeup) or not gap.allowsWork then
        return 'blocked', 'scope'
    end
    local contact = allowContact == true and not expectedToken and gap.allowsContact ~= nil
    local allowed,why
    if contact then
        allowed,why = gap:allowsContact(x,z,true)
    else
        allowed,why = gap:allowsWork(x,z)
    end
    if allowed == nil then return 'unknown', why or 'permission' end
    if not allowed then return 'blocked', why or 'scope' end
    if contact and why == 'inert' then return 'inert', 'inert' end
    local boundary = reader.boundary or reader
    local edge = contact and boundary.contains and not boundary:contains(x,z)
    local status, detail, token
    if edge and reader.raw then
        status, detail, token = reader.raw:sample(x,z,true)
    else
        status, detail, token = boundary:sample(x,z)
    end
    if detail == 'dormant' or detail == 'notTargeted' then return 'blocked', detail end
    if status == 'needed' then
        local original, index = record:coverageTokenAt(x,z)
        local ok = original and (not reserved or reserved[index]) and
                (not expectedToken or expectedToken == original) and
                reader.raw:canResumeTarget(original,token,reader.sameDay ~= false)
        if not ok and edge and reserved and record.coverage then
            local grid = record.coverage.grid
            local col = math.floor((x - grid.minX) / grid.step)
            local row = math.floor((z - grid.minZ) / grid.step)
            for dr = -1, 1 do
                local r = row + dr
                if r >= 0 and r < grid.rows then
                    for dc = -1, 1 do
                        local c = col + dc
                        if c >= 0 and c < grid.columns then
                            local ix = r * grid.columns + c + 1
                            if reserved[ix] then
                                local id = record.coverage.cells[ix]
                                local tok = id and record.coverage.tokens[id]
                                if tok and reader.raw:canResumeTarget(tok, token, reader.sameDay ~= false) then
                                    ok = true
                                    break
                                end
                            end
                        end
                    end
                    if ok then break end
                end
            end
        end
        if not ok then
            return 'blocked', 'changed'
        end
    end
    return status, detail, token
end

function CpDemandGuard:sample(x, z, targetOnly)
    if self.budget <= 0 then
        self.detail = 'probe budget'
        return 'unknown', self.detail
    end
    self.budget = self.budget - 1
    local gap = self.scope and self.scope.gap
    local status, detail, token
    if gap and gap.independent then
        status,detail,token = CpDemandGuard.sampleIndependent(self.reader,self.strategy.demand.audit.record,
                gap,x,z,nil,self.reserved,not targetOnly)
    else
        status,detail,token = self.reader:sample(x, z)
        if not targetOnly and status == 'outside' then
            local guard, margin = boundaryGuard(self)
            local allowed, why = guard:allowsContact(x, z, self.reader.boundary or self.reader, margin, true)
            if allowed == true and why == 'inert' then
                status, detail = 'inert', 'inert'
            end
        end
    end
    -- Mechanical weeders can treat dormant weeds preventively. Forbid
    -- contact here too, including bridge, margin and exact-target probes.
    if detail == 'dormant' then status = 'blocked' end
    if status == 'unknown' or status == 'blocked' or status == 'outside' then
        self.detail = string.format('%s at %.2f/%.2f',tostring(detail),x,z)
    end
    return status, detail, token
end

-- A small weed patch can lie between the moving section probes. Re-read
-- exact planned targets, permitting a clear bridge only between two live
-- work locations on this same patch, never through an unselected section.
local function confirmWeed(self, patch, low, high, entering, plan)
    local maxChecks = math.min(64, math.max(12, 2 * math.ceil(self.strategy.workWidth + 2)))
    if plan then
        -- A tiny verified deficit may fall between the front and back bars.
        -- Only the reserved ground cells, never a nearby new weed, qualify.
        local a = plan.course:getWaypoint(plan.workStartIx)
        local checked = 0
        for i = plan.first, plan.last do
            local row = plan.gap.rows[i]
            if not row.targets then return false, 'unknown' end
            for _, p in ipairs(row.targets) do
                local d = a.dToHere + (p.x - a.x)*a.dx + (p.z - a.z)*a.dz
                if d >= low and d <= high then
                    local status, detail = self:sample(p.x, p.z, true)
                    if status == 'needed' then return true end
                    if status == 'unknown' then return false, 'unknown' end
                    if status == 'blocked' or status == 'outside' or status == 'inert' or detail == 'notTargeted' then
                        return false, 'blocked'
                    end
                    checked = checked + 1
                    if checked >= maxChecks then return false, 'unsafe' end
                end
            end
        end
        return false, 'done'
    end
    local course, samples = self.strategy.fieldWorkCourse, patch.samples
    local limit = high
    if not entering and self.lastWeed then
        limit = math.max(limit, self.lastWeed + self.strategy.workWidth + 1)
    end
    -- A long row can contain thousands of points before the implement,
    -- even inside the PPC window. Search the true along-course position
    -- of the first live strip. All bands of one strip share its station.
    local function station(p)
        local ix = patch.firstIx + p.sourceIx - patch.sourceFirstIx
        local a = course:getWaypoint(ix)
        local from = ix == patch.firstIx and patch.start.t or 0
        local to = ix + 1 == patch.lastIx and patch.finish.t or 1
        return a.dToHere + a.dToNext * (p.t - from) / (to - from)
    end
    local lo, hi = 1, #samples + 1
    while lo < hi do
        local mid = math.floor((lo + hi) / 2)
        if station(samples[mid]) < low then lo = mid + 1 else hi = mid end
    end
    local probes = 0
    for i = lo, math.min(#samples, lo + maxChecks - 1) do
        local p = samples[i]
        local d = station(p)
        if d > limit then break end
        if d >= low then
            local status, detail = self:sample(p.x, p.z, true)
            if status == 'needed' then
                if d <= high then self.lastWeed = d end
                return true
            end
            if status == 'unknown' then return false, 'unknown' end
            if status == 'blocked' or status == 'outside' or status == 'inert' or detail == 'notTargeted' then
                return false, 'blocked'
            end
            probes = probes + 1
            if probes >= maxChecks then return false, 'unsafe' end
        end
    end
    return false, 'done'
end

local function sameFootprint(previous, points)
    if not previous or #previous ~= #points then return false end
    for i, p in ipairs(points) do
        if (p.x-previous[i].x)^2 + (p.z-previous[i].z)^2 > 0.1^2 then return false end
    end
    return true
end

local function check(self, patch, entering, plan)
    local s, reader = self.strategy, self.reader
    if not reader or not (patch or plan) then return false, 'unknown' end
    local raw = reader.raw or reader
    local current, reason = reader:isCurrent()
    if not current then return false, reason == 'unknown' and 'unknown' or 'changed', reason end
    local scope = plan or patch
    if self.scope ~= scope then
        self.scope, self.from, self.through, self.lastWeed, self.previous = scope, nil, nil, nil, nil
        self.reserved = nil
    end
    if plan and plan.gap.independent and not self.reserved then
        -- An earlier pass can split the same candidate into disjoint runs.
        -- Never let the other run, or a neighboring line, authorize this one.
        local record, selected = s.demand.audit.record, {}
        for i = plan.first, plan.last do
            for _, p in ipairs(plan.gap.rows[i].targets) do
                local original, index = record:coverageTokenAt(p.x,p.z)
                if not original or p.token and original ~= p.token then return false, 'changed' end
                selected[index] = true
            end
        end
        self.reserved = selected
    end
    local points, leading, dx, dz = toolPoints(raw, s.workWidth)
    if not points then return false, 'unknown', leading end
    local edges = localEdges(s, patch, entering, plan)
    if not edges then return false, 'unsafe', 'missing work segment' end
    local speed = math.abs(s.vehicle.lastSpeedReal or 0) * 1000
    local lead = math.max(0.75, speed * (0.1 + s:getLoweringDurationMs()/1000) + 0.25)
    if not finite(lead) or lead > 24 then return false, 'unsafe' end
    -- Reuse at most one tenth of a metre of a successful lookahead. Every
    -- individual section must still match and the new lead must fit inside
    -- the previous margin. Always make fresh decisions before lowering.
    local now = g_currentMission.time
    if not entering and not self.reserved and self.previous and now - self.checkedAt < 60 and lead <= self.lead + 0.05
            and sameFootprint(self.previous, points) then return true end
    self.previous = nil
    local bridge = reader.kind == 'weeder' and reader.repeatSafe == true
    -- A long multi-bar plow (or an independent non-consumptive touch-up strip)
    -- can straddle an isolated deficit over already-worked soil on this line.
    local plow = reader.kind == 'plow'
    local repeatable = bridge or plow or (plan and plan.gap.independent and
            (reader.kind == 'cultivator' or reader.kind == 'roller' or reader.kind == 'stonePicker'))
    local before, finishing, needed, redundant = false, false, false, false
    local low, high, activeFront = math.huge, -math.huge, -math.huge
    local behind, beyond, inside = false, false, false
    local margin = math.min(8, math.max(1, s.workWidth / 2))
    if repeatable then
        local rear, front = math.huge, -math.huge
        for _, p in ipairs(points) do
            rear, front = math.min(rear, p.forward), math.max(front, p.forward)
        end
        margin = math.min(24, math.max(margin, front - rear + lead))
    end
    local confirmed = {}
    self.budget = math.max(maxProbes, math.min(2048, #points + math.ceil(s.workWidth + 4) * math.ceil(lead + 1) + 128))
    local function probe(x, z, ahead)
        local edge, d = project(edges, x, z, s.workWidth/2)
        local witness
        if not edge and not plan and s.demand.audit.sectors then
            -- Never extend either endpoint of a trimmed patch. A bend
            -- witness belongs to two adjacent edges of the same patch.
            for i = 1, #edges-1 do
                witness = s.demand.audit:sectorProbe(edges[i].index, x, z)
                if witness then edge, d = edges[i], edges[i].length break end
            end
        end
        if not edge then return 'alignment' end
        local short = edge.first and d < -0.01
        local past = edge.last and d > edge.length + 0.01
        if short or past then
            if not ahead then
                behind, beyond = behind or short, beyond or past
            end
            if repeatable and math.max(-d, d - edge.length) <= margin and
                    inSourceMargin(s, patch, plan, x, z, short) then
                local status, detail = self:sample(x, z)
                if status == 'unknown' then return 'unknown' end
                if status == 'blocked' or status == 'outside' or detail == 'notTargeted' then return 'blocked' end
                if status == 'inert' or (bridge and (status == 'done' or status == 'none')) or
                        (plow and status == 'done' and detail == 'processed') or
                        (not bridge and not plow and repeatable and
                            (status == 'done' or (status == 'none' and reader.kind == 'stonePicker'))) then
                    local station = edge.station + (short and 0 or edge.length)
                    low, high = math.min(low, station), math.max(high, station)
                    return
                end
            end
            if short and not entering then return 'blocked' end
            before, finishing = before or short, finishing or past
            return
        end
        local station = edge.station + d
        if not ahead then
            inside, activeFront = true, math.max(station, activeFront)
        end
        low, high = math.min(low, station), math.max(high, station)
        local status, detail, token = self:sample(x, z)
        if witness and status == 'needed' then
            local original = s.demand.audit.record.tokens[math.floor(witness.code/4)]
            if not raw:canResumeTarget(original, token, true) then return 'blocked' end
        end
        if detail == 'notTargeted' or (plan and not plan.gap.independent and status == 'needed') then
            local target = targetAt(patch, plan, edge, d, x, z)
            if not target then return 'blocked' end
            if confirmed[target] then
                status = 'needed'
            else
                status, detail = self:sample(target.x, target.z, true)
                -- A different live weed near a completed target cannot
                -- turn that target into a harmless bridge for makeup.
                if status == 'unknown' then return 'unknown' end
                if status ~= 'needed' or detail == 'notTargeted' then return 'blocked' end
                confirmed[target] = true
            end
        end
        if status == 'needed' then
            needed = true
            if bridge then self.lastWeed = math.max(self.lastWeed or -math.huge, station) end
        elseif status == 'inert' then
            -- Field-limited tool cannot modify non-field ground; never counts as needed.
        elseif status == 'done' or status == 'none' then
            -- The rear of an active implement legitimately crosses the work
            -- just completed by the front (including cleared stones/weeds).
            -- This exemption is never used for entry or new territory.
            local clearedHere = status == 'done' or (status == 'none' and
                    (reader.kind == 'stonePicker' or reader.kind == 'weeder' or reader.kind == 'herbicide'))
            local justWorked = not entering and self.from and station >= self.from and
                    station <= self.through and station <= activeFront + 0.25 and clearedHere
            local oldRepeatable = (plow and status == 'done' and detail == 'processed') or
                    (not bridge and not plow and repeatable and
                        (status == 'done' or (status == 'none' and reader.kind == 'stonePicker')))
            if not bridge and not justWorked and not oldRepeatable then redundant = true end
        elseif status == 'outside' or status == 'blocked' then
            return 'blocked'
        else
            return 'unknown'
        end
    end
    for _, point in ipairs(points) do
        local failed = probe(point.x, point.z, false)
        if failed then return false, failed end
    end
    -- Sample the leading boundary over the lift delay, not only the final
    -- pose. The front may be a different section on each side of the tool.
    local steps = math.ceil(lead)
    for _, point in pairs(leading) do
        for i = 1, steps do
            local d = lead*i/steps
            local failed = probe(point.x + d*dx, point.z + d*dz, true)
            if failed then return false, failed end
        end
    end
    if before then return false, finishing and 'unsafe' or 'approach' end
    if not inside and behind and not beyond then return false, entering and 'approach' or 'blocked' end
    if not inside and beyond and not behind then return false, entering and 'unsafe' or 'end' end
    if redundant and needed then return false, 'blocked' end
    if finishing then return false, entering and 'unsafe' or 'end' end
    if not needed then
        if not repeatable then return false, 'done' end
        local live, why = confirmWeed(self, patch, low, high, entering, plan)
        if not live then return false, why end
    end
    self.from, self.through = low - 0.1, high + 0.1
    self.previous, self.checkedAt, self.lead = points, now, lead
    return true
end

--- An unavailable node or a thrown mod callback cannot grant permission.
function CpDemandGuard:check(patch, entering, makeupPlan)
    self.detail = nil
    local ok, allowed, reason, detail = pcall(check, self, patch, entering, makeupPlan)
    if not ok then detail, reason, allowed = tostring(allowed), 'unknown', false end
    if not allowed and reason ~= 'end' and reason ~= 'done' and reason ~= 'approach' and
            g_time >= (self.nextLog or 0) then
        self.nextLog = g_time + 4000
        self.strategy:info('Selective work %s: %s (%s)', entering and 'entry' or 'contact',
                tostring(reason),tostring(detail or self.detail or 'work mask'))
    end
    return allowed, reason
end
