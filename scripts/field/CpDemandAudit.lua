--- Per-job ground audit. Geometry identifies where this job tried to work.
--- Only the operation-specific field reader can confirm the result.
---@class CpDemandAudit
CpDemandAudit = CpObject()

local maxTargets, maxQueries, maxGaps = 200000, 500000, 64

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function budgetFor(n)
    return math.max(0, math.min(2048, math.floor(n or 64)))
end

-- Patches are ordered by the filtered course, even when its source rows
-- were reordered. Do not walk the skipped part of a partial job at startup.
local function firstAt(items, key, value)
    local lo, hi = 1, #items + 1
    while lo < hi do
        local i = math.floor((lo + hi) / 2)
        if items[i][key] < value then lo = i + 1 else hi = i end
    end
    return lo
end

function CpDemandAudit:init(strategy, reader, record)
    self.strategy, self.vehicle, self.reader = strategy, strategy.vehicle, reader
    self.signature, self.course = reader.signature, strategy.fieldWorkCourse
    self.independentOnly = self.course.cpIndependentOnly == true
    self.record = record
    if self.record and reader.raw and self.record.meta.goal == reader.raw.goal and
            (self.course.cpDemandScope or self.record.meta.signature == reader.signature) then
        self.record.audit = self
    else
        self.record = nil
    end
    self.startIx = math.max(1, strategy.startWaypointIx or 1)
    self.lastIx = self.course:getNumberOfWaypoints()
    self.passed, self.progress = self.startIx - 1, self.startIx - 1
    self.targets, self.cells, self.remaining = {}, {}, {}
    self.outstanding = 0
    self.gaps, self.gapIx, self.queries, self.recheckIx = {}, 1, 0, 1
    self.preview, self.first, self.last = {}, 1, 0
    self.patches = self.course.cpDemandPatches
    self.width = strategy.workWidth
    self.offsets = CpDemandPlanner.sampleOffsets(self.width, reader.sections)
    self.edgeIx = self.startIx
    self.lookAhead = math.max(12, (strategy.frontMarkerDistance or 0) + 8)
    if self.independentOnly then
        -- The staging line is a private transfer, never a main work edge.
        -- The independent ground survey owns all targets on this job.
        self.sealed = true
    elseif self.patches then
        self.cursor = {patch = firstAt(self.patches, 'lastIx', self.startIx)}
    elseif (self.course.cpDemandScope and self.course.cpDemandScope ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL)
            or not self.offsets then
        -- Never interpret missing selective-course metadata as permission to
        -- audit the whole field.
        self.invalid = true
    end
end

function CpDemandAudit:current(force)
    if self.invalid or not self.strategy or self.vehicle ~= self.strategy.vehicle or
            self.strategy.fieldWorkCourse ~= self.course or self.reader.signature ~= self.signature then
        return false
    end
    local now = g_currentMission.time
    if not force and self.checkedAt and now >= self.checkedAt and now - self.checkedAt < 300 then
        return true
    end
    if self.reader.isCurrent then
        local ok, current, reason = pcall(self.reader.isCurrent, self.reader)
        if not ok or not current then
            local task = self.strategy.currentTask
            if task and task.waitingForRefillingActive == true and reason == 'material' then
                return false
            end
            self.invalid = true
            return false
        end
    end
    self.checkedAt = now
    return true
end

local function sample(reader, x, z)
    local ok, status, _, token = pcall(reader.sample, reader, x, z)
    return ok and status or 'unknown', token
end

local function edgeAt(course, ix)
    if not CpDemandPlanner.isWorkEdge(course, ix) then return end
    local a, b = course:getWaypoint(ix), course:getWaypoint(ix + 1)
    local dx, dz = b.x - a.x, b.z - a.z
    local length = math.sqrt(dx*dx + dz*dz)
    if not finite(length) or length < 0.01 then return end
    return {ix = ix, x = a.x, z = a.z, length = length, dx = dx/length, dz = dz/length,
            count = CpDemandPlanner.stripCount(length), slot = 1, column = 1}
end

-- Keep short spatial buckets for the next "touch-up only" scan. Only
-- attempted, originally needed points go into this index. The history never
-- grants another pass over the rest of a row or its pathfinder connector.
local function key(x, z)
    return math.floor(x/4) .. '/' .. math.floor(z/4)
end

function CpDemandAudit:remember(point)
    if point.uncertain then
        self.uncertain = true
        return
    end
    if self.arcEdges and self.arcEdges[point.edgeIx] then point.arc = true end
    if self.record then
        point.resumeIndex = point.resumeIndex or self.record:indexAt(self.record.byIx[point.sourceIx], point.x, point.z)
        if point.resumeIndex then self.record:mark(point.resumeIndex) end
    end
    local id = key(point.x, point.z)
    local bucket = self.cells[id]
    if not bucket then
        bucket = {}
        self.cells[id] = bucket
    end
    for i = 1, #bucket, 5 do
        if math.abs(bucket[i] - point.x) < 0.001 and math.abs(bucket[i+1] - point.z) < 0.001 then return end
    end
    if #self.targets >= maxTargets then
        self.exhausted = true
        return
    end
    point.recheckAt = g_currentMission.time + 1000
    self.targets[#self.targets + 1] = point
    self.outstanding = self.outstanding + 1
    -- Pack only the five numbers needed by matches(). Retaining the full
    -- working records after detach would keep a large table for every cell.
    local i = #bucket
    point.cellIx = i + 5
    bucket.live = (bucket.live or 0) + 1
    bucket[i+1], bucket[i+2] = point.x, point.z
    bucket[i+3], bucket[i+4], bucket[i+5] = point.dx, point.dz, point.halfStep
end

-- Retire in O(1) within the same budget as the authoritative ground read.
-- A partial review may be cancelled, so invalidate the spatial entry now,
-- without dropping the as-yet unexamined targets in this or other buckets.
local function retire(self, point)
    local id = key(point.x, point.z)
    local bucket = self.cells[id]
    bucket[point.cellIx] = 0
    bucket.live = bucket.live - 1
    if bucket.live == 0 then self.cells[id] = nil end
    self.outstanding = self.outstanding - 1
end

function CpDemandAudit:matches(x, z)
    if not finite(x) or not finite(z) then return false end
    -- A trimmed edge can have a different longitudinal sample phase. Stay
    -- within its original cell and never cross into an adjacent section.
    for i = math.floor((x - 0.6)/4), math.floor((x + 0.6)/4) do
        for j = math.floor((z - 0.6)/4), math.floor((z + 0.6)/4) do
            local bucket = self.cells[i .. '/' .. j]
            if bucket then
                for n = 1, #bucket, 5 do
                    local dx, dz = x - bucket[n], z - bucket[n+1]
                    local ux, uz = bucket[n+2], bucket[n+3]
                    if bucket[n+4] > 0 and math.abs(dx*ux + dz*uz) <= bucket[n+4] + 0.001 and
                            math.abs(dx*uz - dz*ux) <= 0.05 then return true end
                end
            end
        end
    end
    return false
end

function CpDemandAudit:markPassed(ix)
    if self.sealed or not finite(ix) or ix < self.startIx or ix > self.lastIx or ix % 1 ~= 0 then return end
    self.passed, self.progress = math.max(self.passed, ix), math.max(self.progress, ix)
    self:promoteArc()
end

-- Never read an index from a temporary finish, reverse, transfer or repair
-- course. For long custom edges also track the actually traversed fraction.
function CpDemandAudit:observeProgress()
    if self.independentOnly then return end
    local s = self.strategy
    if s.state ~= s.states.WORKING or s.course ~= self.course or s.ppc:getCourse() ~= self.course then return end
    self:markPassed(self.course:getLastPassedWaypointIx())
    local ix = s.ppc:getRelevantWaypointIx()
    if not ix or ix < self.startIx or ix >= self.lastIx then return end
    local edge = edgeAt(self.course, ix)
    if not edge then return end
    local x, _, z = getWorldTranslation(self.vehicle:getAIDirectionNode())
    local dx, dz = x - edge.x, z - edge.z
    if math.abs(dx*edge.dz - dz*edge.dx) <= self.width / 2 + 1 then
        local workOffset = math.min(0, s.frontMarkerDistance or 0)
        local d = dx*edge.dx + dz*edge.dz + workOffset
        if d >= 0 then
            self.progress = math.max(self.progress, ix + math.min(1, d/edge.length))
            self:promoteArc()
        end
    end
end

local function target(edge, x, z, wpIx, sourceIx, step)
    local dx, dz = x - edge.x, z - edge.z
    return {x = x, z = z, wpIx = wpIx, sourceIx = sourceIx, edgeIx = edge.ix,
            dx = edge.dx, dz = edge.dz, halfStep = math.min(0.5, step/2),
            t = (dx*edge.dx + dz*edge.dz) / edge.length, side = dx*edge.dz - dz*edge.dx}
end

-- Queue exact arc samples immediately. Only actual main-course progress
-- (including explicitly skipped work) may promote a future touch-up.
function CpDemandAudit:promoteArc()
    if not self.arcs then return end
    for i = self.firstArc,#self.arcs do
        local group = self.arcs[i]
        local p = group[group.cursor]
        while p and p.progress <= self.progress do
            p.probe.planned = nil
            self.record:mark(p.resumeIndex)
            if p.needed then self:remember(p) end
            group.cursor = group.cursor + 1
            p = group[group.cursor]
        end
        if not p and i == self.firstArc then self.firstArc = i + 1 end
    end
end

local function uncertainArc(self)
    self.uncertain, self.arcUncertain = true, true
    return false
end

local function selected(record, index)
    local code = record.cells[index]
    return code and code >= 4 and code ~= 7
end

-- Resolve the actual working edge first. A filtered course may have been
-- cropped, reordered or generated at a different width than its checkpoint.
local function arcTarget(self, group, p, firstIx, lastIx)
    local ix, x, z = p.edgeIx, p.x, p.z
    if not finite(x) or not finite(z) then return false end
    if finite(ix) and ix < self.startIx then return true end
    local boundary = self.reader.boundary or self.reader
    if not boundary:contains(x,z) then return true end
    local record = self.record
    if p.unmapped then
        if self.patches or self.course:wasEditedByCourseEditor() or (self.course:getName() or '') ~= '' then return true end
        if not self.course.cpFieldGenerated and not (record and record.source.cpFieldGenerated) then return true end
        if not record or not record.polygon or tonumber(record.meta.scope) ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL then
            return false
        end
        -- The complete corner may still cover this position. Keep a
        -- verification-only point until actual ground confirms the result.
        return record:probe(0,x,z,7,true,false) ~= nil
    end
    local edge = finite(ix) and ix%1 == 0 and ix >= math.max(self.startIx, firstIx-1) and
            ix < lastIx and edgeAt(self.course, ix)
    local sourceIx, index, neighbor = ix
    local patch = self.patches and edge and self.strategy.demand.patchByIx[ix]
    if self.patches and (not patch or ix >= patch.lastIx) then return true end
    if patch then sourceIx = patch.sourceFirstIx + ix - patch.firstIx end
    local original = record and edge and record.byIx[sourceIx]
    if record and self.reader.replanned and edge then
        index = self.reader:locate(x,z)
    elseif original then
        index = record:indexAt(original,x,z)
        if not index then index, neighbor = record:sectorIndex(original,x,z) end
    end
    if index and ix < firstIx and not neighbor then return true end
    if self.patches then
        -- A cropped end, a bridge or an omitted adjacent section cannot
        -- authorize new work in the outside sector of a bend.
        if not index or not selected(record,index) or (neighbor and
                (ix+1 >= patch.lastIx or not selected(record,neighbor) or
                 math.floor(record.cells[index]/4) ~= math.floor(record.cells[neighbor]/4))) then return true end
    end
    if not index then
        if record and (not record.source.cpFieldGenerated or record.source:wasEditedByCourseEditor() or
                (record.source:getName() or '') ~= '') then
            return true
        end
        -- A cut corner outside the saved work lines is verification-only.
        -- It may be cleared by another worker, never by widening this job.
        if self.queries >= maxQueries then return false end
        self.queries = self.queries + 1
        local status = sample(boundary,x,z)
        if status == 'outside' or status == 'done' or status == 'none' or status == 'blocked' then return true end
        if record and record.polygon and tonumber(record.meta.scope) == CpCourseGeneratorSettings.WORK_SCOPE_FULL then
            return record:probe(0,x,z,7,true,false) ~= nil
        end
        return false
    end
    self.arcEdges[ix] = true
    if not self.reader.replanned and not neighbor then
        local cx, cz = record:position(original, index)
        -- Ordinary samples at the same coordinates are already durable.
        if (cx-x)^2+(cz-z)^2 < 0.000001 then return true end
    end
    -- Retain the original mask's token even if the player saves before the
    -- first terrain read. Only an ordinary full job can start unsurveyed.
    local probe = record:probe(index,x,z,self.patches and record.cells[index] or 7,true,true)
    if not probe then return false end
    if probe.code < 4 or self.arcSeen[probe] then return true end
    local item = target(edge,x,z,ix,sourceIx,0.1)
    item.arc, item.sector, item.probe, item.resumeIndex = true, neighbor, probe, index
    item.progress = ix + math.max(0, math.min(1, item.t))
    self.arcSeen[probe] = true
    group[#group+1] = item
    return true
end

function CpDemandAudit:registerArc(firstIx, lastIx, points)
    if self.sealed or self.reviewIx or not self:current(true) or not finite(firstIx) or
            not finite(lastIx) or firstIx%1 ~= 0 or lastIx%1 ~= 0 or firstIx < 1 or
            firstIx >= lastIx or lastIx > self.lastIx or not points or #points > 6144 then
        return uncertainArc(self)
    end
    if not self.arcs then
        self.arcs, self.arcEdges, self.arcSeen, self.arcRead, self.firstArc = {}, {}, {}, 1, 1
    end
    local group, valid = {cursor=1, scan=1}, true
    for _, p in ipairs(points) do
        if not arcTarget(self,group,p,firstIx,lastIx) then valid = false end
    end
    if #group > 0 then
        table.sort(group,function(a,b) return a.progress < b.progress end)
        self.arcs[#self.arcs+1] = group
        self:promoteArc()
    end
    if not valid then return uncertainArc(self) end
    return true
end

-- A bounded read per collect step. Unsurveyed positions retain code 7
-- until a same-day reading provides a valid operation and crop token.
function CpDemandAudit:collectArc()
    local group = self.arcs and self.arcs[self.arcRead]
    if not group then return false end
    local p = group[group.scan]
    if not p then self.arcRead = self.arcRead + 1 return true end
    group.scan = group.scan + 1
    if self.queries >= maxQueries then self.exhausted = true return false end
    self.queries = self.queries + 1
    local reader = p.sector and self.reader.boundary or self.reader
    local status, token = sample(reader,p.x,p.z)
    local probe = p.probe
    if status == 'done' or status == 'none' then
        probe.code = 3
    elseif status == 'needed' then
        if probe.code == 7 then
            local code = self.record:code(status,token)
            if code >= 4 then probe.code = code end
        end
        if probe.code ~= 7 and self.reader.raw:canResumeTarget(
                self.record.tokens[math.floor(probe.code/4)], token, true) then
            p.needed = true
            if p.sector and self.reader.addSector then self.reader:addSector(p.sourceIx, probe) end
            if p.sector then
                self.sectors = self.sectors or {}
                local list = self.sectors[p.edgeIx] or {}
                self.sectors[p.edgeIx], list[#list+1] = list, p
            end
            if not probe.planned then self:remember(p) end
        end
    elseif (status == 'outside' or status == 'blocked') and not self.patches and probe.code == 7 then
        -- Unowned positions and protected crops were never work targets.
        probe.code = 3
    end
    -- Unknown status or a changed target stays on the final verification
    -- list. Neither condition permits dispatching an automatic touch-up.
    return true
end

-- Only a selected and surveyed sector may bridge the two local rectangles
-- in the live work guard. A point near some other bend is insufficient.
function CpDemandAudit:sectorProbe(ix, x, z)
    local list = self.sectors and self.sectors[ix]
    if not list then return end
    for _, p in ipairs(list) do
        if (p.x-x)^2 + (p.z-z)^2 <= 0.55^2 and
                self.record:sectorIndex(self.record.byIx[p.sourceIx],x,z) == p.resumeIndex then return p.probe end
    end
end

-- One bounded step over a patch list. A gap is an explicit attempted
-- interruption, but even then use only samples from the original work mask.
function CpDemandAudit:nextFiltered(cursor, limit, gap)
    local patch = self.patches[cursor.patch]
    if not patch or patch.firstIx > limit then return false end
    local points = patch.samples
    cursor.index = cursor.index or firstAt(points, 'wpIx', gap and gap.startIx or self.startIx)
    local p = points[cursor.index]
    if not p then
        cursor.patch, cursor.index = cursor.patch + 1, nil
        return true
    end
    local ix = patch.firstIx + p.sourceIx - patch.sourceFirstIx
    -- wpIx is a nearest-vertex label. On long custom lines, treating it as
    -- progress could register half a row that a cancelled job never reached.
    local from = ix == patch.firstIx and patch.start.t or 0
    local to = ix + 1 == patch.lastIx and patch.finish.t or 1
    if ix + (p.t - from)/(to - from) > limit then return false end
    cursor.index = cursor.index + 1
    if ix < self.startIx or (gap and (ix < gap.startIx or ix >= gap.endIx)) then return true end
    if gap then
        local dx, dz = p.x - gap.x, p.z - gap.z
        local d = dx*gap.dx + dz*gap.dz
        if d < -0.5 or d > gap.length + 0.5 or math.abs(dx*gap.dz - dz*gap.dx) > gap.width/2 then return true end
    end
    if not cursor.edge or cursor.edge.ix ~= ix then cursor.edge = edgeAt(self.course, ix) end
    local edge = cursor.edge
    if not edge then self.uncertain = true return true end
    local point = target(edge, p.x, p.z, p.wpIx, p.sourceIx, edge.length / edge.count)
    point.resumeIndex = p.resumeIndex
    local focus = self.reader.focus and self.reader.focus[p.resumeIndex]
    if self.record and focus and focus.arc and not self.reader.replanned and (focus.x-p.x)^2+(focus.z-p.z)^2 < 0.000001 then
        point.arc, point.sector = true, focus.sector
        point.probe = self.record:probe(p.resumeIndex, p.x, p.z, focus.code, true, false)
    end
    self:remember(point)
    return true
end

-- Pre-sample ahead of the implement while terrain still represents the
-- original task. Only promote observations after work reaches that position.
function CpDemandAudit:survey(edge, x, z, progress, step)
    if self.queries >= maxQueries then self.exhausted = true return end
    self.queries = self.queries + 1
    local status, token = sample(self.reader, x, z)
    local probe
    if self.record then
        local index = self.record:indexAt(self.record.byIx[edge.ix], x, z)
        if progress then self.record:capture(index, status, token)
        elseif status == 'needed' then probe = self.record:probe(index, x, z, self.record:code(status, token)) end
    end
    -- A blocked sample beside a full-width pass was never a work target.
    -- A known interruption, or a previously needed target becoming blocked
    -- during review, must instead remain unresolved.
    if status == 'done' or status == 'none' or status == 'outside' or
            (progress and status == 'blocked') then return end
    local point
    if status == 'needed' then
        local wpIx = edge.ix + (((x-edge.x)*edge.dx + (z-edge.z)*edge.dz > edge.length/2) and 1 or 0)
        point = target(edge, x, z, wpIx, edge.ix, step)
        point.probe = probe
    else
        point = {uncertain = true}
    end
    if not progress or progress <= self.progress then
        self:remember(point)
    else
        self.last = self.last + 1
        point.progress = progress
        self.preview[self.last] = point
    end
end

function CpDemandAudit:nextFull(review)
    local ix = self.edgeIx
    if ix >= self.lastIx then return false end
    local anchor = math.max(self.startIx, math.floor(self.progress))
    if ix > anchor + 96 or (review and ix >= self.progress) then return false end
    if not self.edge then
        self.edge = edgeAt(self.course, ix)
        if not self.edge then self.edgeIx = ix + 1 end
        return true
    end
    local e = self.edge
    local t = (e.slot - 0.5) / e.count
    if review and ix + t > self.progress then return false end
    local distance = t * e.length
    if ix >= anchor and not review then
        local progress = math.max(0, self.progress - anchor)
        local position = self.course:getDistanceBetweenWaypoints(anchor, ix) + distance -
                progress * self.course:getDistanceBetweenWaypoints(anchor, anchor + 1)
        if position > self.lookAhead then return false end
    end
    local side = self.offsets[e.column]
    self:survey(e, e.x + e.dx*distance + e.dz*side, e.z + e.dz*distance - e.dx*side,
            ix + t, e.length / e.count)
    e.column = e.column + 1
    if e.column > #self.offsets then
        e.column, e.slot = 1, e.slot + 1
        if e.slot > e.count then self.edge, self.edgeIx = nil, ix + 1 end
    end
    return true
end

-- Save the projected strip, not the coverage ledger's cell occupancy. A
-- footprint may miss soil or another machine may already have processed it.
function CpDemandAudit:registerGap(gap)
    if self.sealed or not self.course or not gap then return end
    local first, last = gap.startIx, gap.endIx
    if finite(last) and last <= self.startIx then return end
    if #self.gaps >= maxGaps or not finite(first) or not finite(last) or first % 1 ~= 0 or last % 1 ~= 0
            or first < self.startIx or first >= last or last > self.lastIx or last - first > 256
            or not finite(gap.x) or not finite(gap.z) or not finite(gap.dx) or not finite(gap.dz)
            or math.abs(gap.dx^2 + gap.dz^2 - 1) > 0.01 or not gap.rows or not finite(gap.step) then
        self.uncertain = true
        return
    end
    local length = #gap.rows * gap.step
    if length <= 0 or length > 120 then self.uncertain = true return end
    local g = {x = gap.x, z = gap.z, dx = gap.dx, dz = gap.dz, length = length, width = self.width,
            startIx = first, endIx = last, ix = first, slot = 1, column = 1,
            count = CpDemandPlanner.stripCount(length), probes = gap.probes}
    if self.patches then g.patch = firstAt(self.patches, 'lastIx', first) end
    self.gaps[#self.gaps + 1] = g
    if self.record then self.record:interrupt(self, g) end
end

function CpDemandAudit:nextGap(g)
    -- Preserve a narrow predicted wedge even when the strip's ordinary
    -- samples miss it. Only probes inside the selected patch can enter.
    if g.exact then
        local item = g.exact[g.exactIx or 1]
        if item then
            g.exactIx = (g.exactIx or 1) + 1
            local p, edge = item.probe, edgeAt(self.course, item.ix)
            if not edge then self.uncertain = true return true end
            local status, token = sample(self.reader, p.x, p.z)
            if status == 'done' or status == 'none' then
                p.code = 3
            elseif status == 'needed' and self.reader.raw:canResumeTarget(
                    self.record.tokens[math.floor(p.code/4)], token, true) then
                local point = target(edge, p.x, p.z, item.ix, item.sourceIx, 0.1)
                point.resumeIndex, point.probe = p.index, p
                self:remember(point)
            else
                self.uncertain = true
            end
            return true
        end
        g.exact = nil
    end
    if self.patches then return self:nextFiltered(g, g.endIx, g) end
    local x, z, step
    if g.probes then
        -- The outgoing pass may take over several incoming edges.
        local p = g.probes[g.slot]
        if not p then return false end
        if p.edgeIx and p.edgeIx ~= g.ix then g.ix, g.edge = p.edgeIx, nil end
        x, z, step = p.x, p.z, 0.1
    else
        if g.slot > g.count then return false end
        step = g.length / g.count
        local d, side = (g.slot - 0.5) * step, self.offsets[g.column]
        x, z = g.x + d*g.dx + side*g.dz, g.z + d*g.dz - side*g.dx
    end
    if not finite(x) or not finite(z) then self.uncertain = true return false end
    local edge = g.edge or edgeAt(self.course, g.ix)
    if not edge then self.uncertain = true return false end
    -- A collinear interrupted strip may span multiple original edges.
    if not g.probes and g.ix + 1 < g.endIx and (x-edge.x)*edge.dx + (z-edge.z)*edge.dz > edge.length then
        g.ix, g.edge = g.ix + 1, nil
        return true
    end
    g.edge = edge
    self:survey(edge, x, z, nil, step)
    g.column = g.column + 1
    if g.probes or g.column > #self.offsets then
        g.column, g.slot = 1, g.slot + 1
    end
    return true
end

-- At most one query or one cursor transition per unit of work. Lookahead
-- records beyond the attempted work frontier cannot enter the review.
function CpDemandAudit:collect(review)
    if self.sealed or self.exhausted then return false end
    if self:collectArc() then return true end
    local p = self.preview[self.first]
    if p and p.progress <= self.progress then
        self.preview[self.first], self.first = nil, self.first + 1
        self:remember(p)
        return true
    end
    local gap = self.gaps[self.gapIx]
    if gap then
        if not self:nextGap(gap) then self.gapIx = self.gapIx + 1 end
        return true
    end
    if self.patches then return self:nextFiltered(self.cursor, self.progress) end
    return self:nextFull(review)
end

function CpDemandAudit:update(budget)
    if self.sealed or self.reviewIx or not self:current() then return 0 end
    self:observeProgress()
    local used, limit = 0, budgetFor(budget)
    -- Allow the simulation to commit its ground changes. These reads are
    -- provisional and cannot replace the final review after each work pass.
    local reserved = math.ceil(limit / 3)
    while used < reserved do
        local p = self.targets[self.recheckIx]
        if not p or g_currentMission.time < p.recheckAt then break end
        p.observed = sample(self.reader, p.x, p.z)
        self.recheckIx, used = self.recheckIx + 1, used + 1
    end
    while used < limit and self:collect(false) do used = used + 1 end
    return used
end

function CpDemandAudit:beginReview()
    if self.reviewIx or not self.strategy then return end
    self.reviewIx, self.remaining, self.reviewUnknown, self.unverified = 1, {}, false, {}
    self.confirmedClear = false
    self.reviewArc = false
    -- Normally the worker's stop/raise hold already covers this interval.
    -- A caller resuming earlier must not retire a still-settling operation.
    self.reviewReadyAt = g_time + 800
end

--- Recheck outstanding and previously unreadable points after each repair.
--- Retired ground cannot become a new target in a later growth cycle.
function CpDemandAudit:stepReview(budget)
    if not self.reviewIx then self:beginReview() end
    if not self.reviewIx or not self:current(true) then return true, {}, true end
    if g_time < self.reviewReadyAt then return false, self.remaining, false end
    for _ = 1, budgetFor(budget) do
        if not self:collect(true) then
            -- All in-scope work and interruptions are drained. A makeup
            -- approach can never reopen the original survey frontier.
            self.sealed = true
            local p = self.targets[self.reviewIx]
            if not p then
                self.targets, self.unverified, self.reviewIx = self.unverified, nil, nil
                local uncertain = self.reviewUnknown or self.uncertain or self.exhausted or false
                self.confirmedClear = not uncertain and self.outstanding == 0
                return true, self.remaining, uncertain
            end
            local status = sample(self.reader, p.x, p.z)
            if self.record then self.record:confirm(p, status) end
            if status == 'done' or status == 'none' then
                retire(self, p)
            else
                if p.arc or self.arcEdges and self.arcEdges[p.edgeIx] then self.reviewArc = true end
                self.unverified[#self.unverified + 1] = p
                if status == 'needed' then
                    self.remaining[#self.remaining + 1] = p
                else
                    self.reviewUnknown = true
                end
            end
            self.reviewIx = self.reviewIx + 1
        end
    end
    return false, self.remaining, self.reviewUnknown or self.uncertain or self.exhausted or false
end

function CpDemandAudit:getRemaining()
    return self.remaining
end

function CpDemandAudit:hasTargets()
    return self.outstanding > 0
end

function CpDemandAudit:attempted()
    return self.progress >= self.startIx or (self.gaps and #self.gaps > 0) or self.hadGap == true
end

function CpDemandAudit:isConfirmedClear()
    return self.confirmedClear == true and self:attempted()
end

-- A stop can occur in the same frame as a main-course waypoint callback.
-- Drain only its eligible backlog, never unattempted lookahead. If a tool was
-- detached, we may still retain already observed points, but cannot survey
-- any new ground using the changed equipment.
function CpDemandAudit:drainBeforeDetach()
    if self.drained or not self.strategy then return end
    self.drained = true
    if self.sealed then return end
    local current = self:current(true)
    if current then self:observeProgress() end
    for _ = 1, 256 do
        if current or self.patches then
            if not self:collect(true) then break end
        else
            local p = self.preview[self.first]
            if not p or p.progress > self.progress then break end
            self.first = self.first + 1
            self:remember(p)
        end
    end
end

--- Retain only the task signature and the spatial record for the next scan.
--- In particular, do not retain a clipped reader referencing a previous job.
function CpDemandAudit:detach()
    self.checkedAt = nil
    self.hadGap = self.gaps and #self.gaps > 0
    self.strategy, self.vehicle, self.course, self.reader = nil, nil, nil, nil
    self.patches, self.cursor, self.preview, self.gaps, self.edge = nil, nil, nil, nil, nil
    self.targets, self.remaining, self.offsets, self.unverified = nil, nil, nil, nil
    self.arcs, self.arcEdges, self.arcSeen, self.sectors = nil, nil, nil, nil
end
