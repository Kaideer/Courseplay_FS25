--- Reconcile the saved work mask against today's ground, independently of
--- whether the current tool will follow the old lines or a new proposal.
--- The candidate remains private until the entire scan has succeeded.
CpResumeReview = CpObject()

local function tile(x, z)
    return math.floor(x/8)*65536 + math.floor(z/8)
end

-- Index short pieces of long custom lines, avoiding a bounding rectangle
-- over the whole field for every diagonal. Exact membership is tested below.
local function addEdge(self, edge)
    local radius = self.record.width/2
    local steps = math.ceil(edge.length/8)
    for step = 1, steps do
        local d = edge.length / steps
        local x, z = edge.x + (step-1)*d*edge.dx, edge.z + (step-1)*d*edge.dz
        local x2, z2 = x + d*edge.dx, z + d*edge.dz
        for ix = math.floor((math.min(x,x2)-radius)/8), math.floor((math.max(x,x2)+radius)/8) do
            for iz = math.floor((math.min(z,z2)-radius)/8), math.floor((math.max(z,z2)+radius)/8) do
                local id = ix*65536 + iz
                local list = self.bins[id] or {}
                self.bins[id] = list
                if list[#list] ~= edge then list[#list+1] = edge end
                if #list > 256 then self.invalid = true return end
            end
        end
    end
end

function CpResumeReview:locate(x, z)
    local list = self.bins[tile(x,z)]
    if not list then return end
    local best, distance
    for _, edge in ipairs(list) do
        local index, side = self.record:indexAt(edge, x, z)
        if index and (not best or side < distance) then best, distance = index, side end
    end
    if best or not self.sectors then return best end
    -- A sector is eligible only in the immediate neighborhood of an
    -- independently verified probe. Never round every vertex of the route.
    for _, edge in ipairs(list) do
        local sector = self.sectors[edge.ix]
        if sector then
            local index = self.record:sectorIndex(edge,x,z)
            for _, p in ipairs(sector) do
                if p.index == index and (p.x-x)^2 + (p.z-z)^2 <= 0.55^2 then return index, p end
            end
        end
    end
end

function CpResumeReview:addSector(ix, point)
    self.sectors = self.sectors or {}
    local list = self.sectors[ix] or {}
    self.sectors[ix] = list
    list[#list+1] = point
end

function CpResumeReview:init(record, boundary, sameDay, makeup, replanned)
    self.record, self.boundary, self.raw = record, boundary, boundary.raw
    self.epoch, self.field, self.signature = boundary.epoch, boundary.field, boundary.signature
    self.kind, self.sections, self.repeatSafe = boundary.kind, boundary.sections, boundary.repeatSafe
    self.sameDay, self.makeup, self.replanned = sameDay, makeup, replanned
    self.bins, self.cells, self.status = {}, {}, {}
    self.probes, self.probeIx, self.focus = {}, 1, {}
    self.unresolved = record.meta.probeLimit == '1'
    -- A cancelled review must leave even the token dictionary unchanged.
    self.tokens, self.dictionary = {}, {}
    for id, token in ipairs(record.tokens) do
        self.tokens[id], self.dictionary[token] = token, id
    end
    self.index, self.edgeIx, self.remaining = 1, 1, 0
end

function CpResumeReview:inspectProbe(p)
    if p.code < 4 then return end
    local status, _, token = self.boundary:sample(p.x,p.z)
    if status == 'done' or status == 'none' then return end
    if p.index == 0 or p.planned and self.makeup then
        self.probes[#self.probes+1] = p
        if p.index == 0 then self.cornerPending = true end
        return
    end
    local code = p.code
    if code == 7 and self.sameDay and status == 'needed' and token then
        local measured = CpResumeRecord.code(self, status, token)
        if measured >= 4 then code = measured end
    end
    local point = {x=p.x, z=p.z, code=code, index=p.index, arc=p.arc, planned=p.planned}
    self.probes[#self.probes+1] = point
    if status ~= 'needed' or code == 7 or
            not self.raw:canResumeTarget(self.tokens[math.floor(code/4)],token,self.sameDay) then
        self.unresolved = true
        if p.arc then self.arcUnresolved = true end
        return
    end
    point.code = code - code%4 + (p.planned and 0 or 2)
    if p.arc then
        local edge = self.record:edgeForIndex(p.index)
        if self.record:sectorIndex(edge,p.x,p.z) == p.index then
            point.sector = true
            self:addSector(edge.ix,point)
        end
    end
    -- A real missed sliver can lie beside a completed cell centre. Only
    -- operations already safe on a mixed footprint can act on that evidence.
    local centre = self.status[p.index]
    if centre == 'needed' then return end
    if not ((centre == 'done' and self.kind == 'plow') or
            ((centre == 'done' or centre == 'none') and self.repeatSafe)) then
        self.unresolved = true
        if p.arc then self.arcUnresolved = true end
        return
    end
    self.focus[p.index], self.status[p.index] = point, 'needed'
    self.remaining = self.remaining + 1
end

function CpResumeReview:isCurrent()
    return self.boundary:isCurrent()
end

function CpResumeReview:contains(x,z)
    return self.boundary:contains(x,z) and self:locate(x,z) ~= nil
end

-- A new need in a completed cell is not part of this operation. Keep
-- separate evidence for an attempted pass and a verified remaining target.
function CpResumeReview:inspect(index, x, z)
    local record = self.record
    local code = record.cells[index] or 0
    local status, detail, token = self.boundary:sample(x,z)
    local attempted = code >= 4 and code%4 > 0
    if status ~= 'outside' then self.inside = true end
    if code == 2 and (status == 'done' or status == 'none') then code = 3 end
    if code == 0 or code == 7 then
        -- Only full jobs authorize a yet-unsurveyed suffix. Never infer
        -- historic demand from a later day's new field state.
        if status == 'done' or status == 'none' then
            code = 3
        elseif status == 'outside' and detail == 'boundary' and not attempted and
                not self.boundary:inOriginal(x,z) then
            code = 1
        elseif code == 0 and self.sameDay and (status == 'outside' or status == 'blocked') then
            -- An unattempted full-job cell outside field soil or blocked by an
            -- excluded edge/crop is equivalent to an excluded cell (code 1).
            code = 1
        elseif self.sameDay and status == 'needed' and (attempted or not self.makeup) then
            code = CpResumeRecord.code(self, status, token)
            if code == 2 and attempted then
                code, self.unresolved = 7, true
            end
        elseif attempted or not self.makeup then
            self.unresolved = true
        end
    end
    local selected = code >= 4 and code ~= 7 and (not self.makeup or attempted)
    if code >= 4 and (status == 'done' or status == 'none') then
        code = 3
    elseif selected and status == 'needed' and
            self.raw:canResumeTarget(self.tokens[math.floor(code/4)], token, self.sameDay) then
        if attempted then code = code - code%4 + 2 end
        self.remaining = self.remaining + 1
    else
        if selected or (code == 2 and (attempted or not self.makeup)) then self.unresolved = true end
        if status == 'needed' then status = 'outside' end
    end
    if status == 'unknown' or detail == 'dormant' then status = 'outside' end
    if code ~= 0 then self.cells[index] = code end
    self.status[index] = status
end

function CpResumeReview:step(budget)
    local r = self.record
    local last = self.index + budget - 1
    for index = self.index, math.min(r.count, last) do
        local e = r.edges[self.edgeIx]
        if index > e.base + e.count*r.columns then
            self.edgeIx = self.edgeIx + 1
            e = r.edges[self.edgeIx]
        end
        if index == e.base + 1 then addEdge(self, e) end
        if self.invalid then return true, 'tooLarge' end
        self:inspect(index, r:position(e, index))
        self.index = index + 1
    end
    if self.index <= r.count then return false end
    for i = self.probeIx, math.min(#r.probes, self.probeIx + last - self.index) do
        self:inspectProbe(r.probes[i])
        self.probeIx = i + 1
    end
    if self.probeIx <= #r.probes then return false end
    self.coveragePending = r:hasCoverageTargets(self.makeup)
    if self.remaining == 0 and self.coveragePending then
        -- The caller must reconcile the independent field mask before it
        -- can mark this assignment empty, even when no route cells remain.
        return true, 'coverage'
    end
    if not self.inside then return true, 'invalidCourse' end
    if self.remaining == 0 then
        if self.cornerPending then self.arcUnresolved = true end
        return true, (self.unresolved or self.cornerPending) and 'incomplete' or 'empty'
    end
    return true
end

-- Runtime authorization is deliberately stricter than a nearest-position
-- match. Query actual ground and require the original need and crop state.
function CpResumeReview:sample(x, z)
    local index, sector = self:locate(x,z)
    if not index then return 'outside', 'boundary' end
    local status, detail, token = self.boundary:sample(x,z)
    if status == 'needed' then
        if self.status[index] ~= 'needed' then return 'blocked', 'excluded' end
        local code = sector and sector.code or self.focus[index] and self.focus[index].code or self.cells[index]
        if not self.raw:canResumeTarget(self.tokens[math.floor(code/4)], token, self.sameDay) then
            return 'blocked', 'changed'
        end
    end
    return status, detail, token, index
end

function CpResumeReview:planSample(x, z, ix, slot, column)
    local status, detail, token, index
    if self.replanned then
        status, detail, token, index = self:sample(x,z)
    else
        local edge = self.record.byIx[ix]
        index = edge.base + (slot-1)*self.record.columns + column
        status = self.status[index]
        if status == 'done' and self.kind == 'plow' then detail = 'processed' end
    end
    local focus = not self.replanned and self.focus[index]
    local unattempted = status == 'needed' and (focus and focus.planned or not focus and self.cells[index]%4 == 0)
    return status, detail, index, unattempted, focus
end

-- Recheck the *original* targets as well as the narrower/re-spaced plan.
-- No candidate, however well driven, proves that the old mask is complete.
function CpResumeReview:finish(budget)
    local r = self.record
    self.finalIndex, self.finalEdge = self.finalIndex or 1, self.finalEdge or 1
    for i = self.finalIndex, math.min(r.count + #r.probes, self.finalIndex + budget - 1) do
        local e = r.edges[self.finalEdge]
        if i <= r.count and i > e.base + e.count*r.columns then
            self.finalEdge = self.finalEdge + 1
            e = r.edges[self.finalEdge]
        end
        if i > r.count then
            local p = r.probes[i-r.count]
            if p.code >= 4 and not (self.makeup and p.planned) then
                local status = self.boundary:sample(p.x,p.z)
                if status == 'done' or status == 'none' then p.code = 3
                else
                    self.unresolved = true
                    if p.arc then self.arcUnresolved = true end
                end
            end
        elseif self.status[i] == 'needed' then
            local x,z = r:position(e,i)
            local status = self.boundary:sample(x,z)
            if status == 'done' or status == 'none' then r.cells[i] = 3
            else self.unresolved = true end
        end
        self.finalIndex = i + 1
    end
    return self.finalIndex > r.count + #r.probes, not self.unresolved and not r:hasCoverageTargets(self.makeup)
end

function CpResumeReview:commit()
    self.record.cells = self.cells
    self.record.tokens, self.record.dictionary = self.tokens, self.dictionary
    self.record.probes, self.record.probeKeys = {}, {}
    for _, p in ipairs(self.probes) do self.record:probe(p.index,p.x,p.z,p.code,p.arc,p.planned) end
    self.probes = nil
    if not self.makeup and not self.unresolved then self.record.surveyIx = self.record.count + 1 end
end
