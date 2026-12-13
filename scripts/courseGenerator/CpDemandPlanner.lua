--- Derive a work course from the user's ordered, unshifted work lines. The
--- caller owns scanning lifetime and live collision/pathfinder checks. This
--- planner never changes the source course, vehicle, reader or settings.
---@class CpDemandPlanner
CpDemandPlanner = CpObject()

local maxQueries, maxTargets, maxPatches, maxWaypoints = 500000, 200000, 2048, 24000

local function finite(value)
    return type(value) == 'number' and value > -math.huge and value < math.huge
end

local function distance(a, b)
    return math.sqrt((b.x - a.x)^2 + (b.z - a.z)^2)
end

-- A trimmed, re-scanned interval may be a few floating-point units longer
-- than its integral length. Keep the original sample lattice in that case.
function CpDemandPlanner.stripCount(length)
    return math.max(1, math.ceil(length - 0.0001))
end

local function copyMetadata(course, source)
    course:setName(source:getName())
    course:setWorkWidth(source:getWorkWidth())
    course.numberOfHeadlands = source:getNumberOfHeadlands()
    course.headlandClockwise = source.headlandClockwise
    course.islandHeadlandClockwise = source.islandHeadlandClockwise
    course.cpFieldGenerated = source.cpFieldGenerated
    -- A save/reload must not simplify a bend or renumber retained vertices.
    course.compacted = false
    return course
end

--- Snapshot a work scope, independent of current steering offsets, PPC cursor
--- and demand metadata. Course clones every waypoint and its attributes.
function CpDemandPlanner.cloneCourse(vehicle, source)
    if not source or source:getMultiTools() ~= 1 or source:isTemporary() or
            source:getNumberOfWaypoints() < 2 or source:getNumberOfWaypoints() > maxWaypoints then
        return nil
    end
    local clone = copyMetadata(Course(vehicle, source:getAllWaypoints(), false), source)
    if source:wasEditedByCourseEditor() then clone:setEditedByCourseEditor() end
    return clone
end

-- A headland corner is a real work vertex, whereas a row-end to row-start
-- jump is only a maneuver. Never sample a chord across that jump, a bypass
-- connector, a manually excluded section or a pathfinder transfer.
function CpDemandPlanner.isWorkEdge(course, ix, a, b)
    if ix < 1 or ix >= course:getNumberOfWaypoints() then return false end
    a, b = a or course:getWaypoint(ix), b or course:getWaypoint(ix + 1)
    if a.rev or b.rev or a:isOnConnectingPath() or b:isOnConnectingPath() or
            a:isHeadlandTransition() or b:isHeadlandTransition() or
            course:shouldUsePathfinderToNextWaypoint(ix) then return false end
    if a:isRowEnd() or b:isRowStart() then return false end
    local first, last = a.attributes, b.attributes
    if first:getHeadlandPassNumber() ~= last:getHeadlandPassNumber() then return false end
    local r1, r2 = first:getRowNumber(), last:getRowNumber()
    if r1 and r2 and r1 ~= r2 then return false end
    return true
end

-- Section offsets are signed distances left of the nominal *work* center.
-- A tractor steering correction must not shift the sampled crop a second time.
function CpDemandPlanner.sampleOffsets(width, sections)
    if not finite(width) or width <= 0 then return end
    local offsets = {}
    for _, section in ipairs(sections or {{left = width / 2, right = -width / 2}}) do
        local l, r = section.left, section.right
        if not finite(l) or not finite(r) or l <= r or l > width / 2 + 0.01 or r < -width / 2 - 0.01 then return end
        -- Probe both working edges inside the swath as well as its center.
        local margin = math.min(0.1, (l - r) / 4)
        local n = 2 * math.ceil((l - r - 2 * margin) / 2) + 1
        if #offsets + n > 96 then return end
        for i = 1, n do
            offsets[#offsets + 1] = r + margin + (i - 1) * (l - r - 2 * margin) / (n - 1)
        end
    end
    if #offsets > 0 then return offsets end
end

function CpDemandPlanner:init(vehicle, source, reader, rig, options)
    self.vehicle, self.source, self.reader, self.options = vehicle, source, reader, options or {}
    self.patches, self.skippedSamples = {}, {}
    self.stats = {queries = 0, needed = 0, blocked = 0, skipped = 0, samples = 0,
            patches = 0, workLength = 0, idleLength = 0, fullLength = 0, merged = 0, audit = 0,
            fullSeconds = 0, plannedSeconds = 0}
    if not source or source:getNumberOfWaypoints() < 2 or source:getMultiTools() ~= 1 or source:isTemporary() or
            not reader or not reader.sample or not rig or not finite(rig.width) or rig.width <= 0 then
        self.reason = 'invalid'
        return
    end
    self.width = rig.width
    self.offsets = CpDemandPlanner.sampleOffsets(rig.width, reader.sections)
    if not self.offsets then self.reason = 'invalid' return end
    self.offset = rig.offsetX or 0
    self.radius = math.max(rig.radius or 0, rig.requiredRadius or 0)
    self.tow = rig.towLength or 0
    self.clearance = math.max(0, -(rig.backMarker or 0), (rig.rigLength or 0) / 2)
    self.lead = math.max(self.radius, self.tow * 3 + (rig.frontMarker or 0), 3)
    self.shortLimit = math.max(4, 4 - (rig.frontMarker or 0))
    self.workSpeed = math.max(1, (rig.workSpeed or 10) / 3.6)
    self.travelSpeed = math.max(self.workSpeed, (rig.travelSpeed or 15) / 3.6)
    self.liftTime = math.max(0, (rig.lowerMs or 0) / 1000) * 2
    self.repeatSafe = reader.repeatSafe == true or (reader.repeatSafe == nil and reader.kind == 'weeder')
    self.fixedOrder = self.options.makeup or self.options.preserveOrder or source.cpDemandPatches ~= nil
    -- Only an explicitly harmless mechanical weeder may stay down across a
    -- short, confirmed clear gap. Never trade soil/crop damage for travel time.
    self.bridgeLimit = 0
    if self.repeatSafe and not self.fixedOrder and self.options.allowBridge ~= false then
        local stopCost = self.liftTime + (self.clearance + self.lead) / self.travelSpeed
        self.bridgeLimit = math.min(rig.width, 0.5 * self.workSpeed * stopCost)
    end
    self.index, self.phase = 1, 'scan'
end

function CpDemandPlanner:cancel()
    self.phase, self.reason, self.course = nil, 'cancelled', nil
    self.patches, self.skippedSamples, self.points = {}, {}, nil
    self.edge, self.patch, self.gap = nil, nil, nil
end

local function at(edge, t)
    return {x = edge.x + edge.dx * edge.length * t, z = edge.z + edge.dz * edge.length * t,
            dx = edge.dx, dz = edge.dz, t = t}
end

function CpDemandPlanner:endPatch()
    local patch = self.patch
    if not patch then return end
    patch.short = patch.length <= self.shortLimit
    self.patches[#self.patches + 1] = patch
    self.stats.workLength = self.stats.workLength + patch.length
    self.stats.patches = #self.patches
    self.patch, self.gap = nil, nil
    if #self.patches > maxPatches then self.reason = 'tooLarge' end
end

local function appendSamples(patch, points)
    for _, point in ipairs(points) do
        patch.audit[#patch.audit + 1] = point
        if point.status == 'needed' then patch.samples[#patch.samples + 1] = point end
    end
end

function CpDemandPlanner:acceptStrip(edge, strip)
    local stats, length = self.stats, edge.length / edge.count
    if strip.unsafe or (strip.needed > 0 and strip.mixed and not self.repeatSafe) then
        for _, point in ipairs(strip.points) do
            if point.status == 'needed' then self.skippedSamples[#self.skippedSamples + 1] = point end
        end
        stats.skipped = stats.skipped + strip.needed
        if stats.audit + stats.skipped > maxTargets then self.reason = 'tooLarge' return end
        self:endPatch()
    elseif strip.needed == 0 then
        if self.patch then
            self.gap = self.gap or {length = 0, points = {}}
            self.gap.length = self.gap.length + length
            if self.gap.length > self.bridgeLimit or #self.gap.points + #strip.points > 1024 then
                self:endPatch()
            else
                for _, p in ipairs(strip.points) do self.gap.points[#self.gap.points + 1] = p end
            end
        end
    else
        stats.audit = stats.audit + #strip.points + (self.gap and #self.gap.points or 0)
        if stats.audit + stats.skipped > maxTargets then self.reason = 'tooLarge' return end
        if not self.patch then
            self.patch = {id = #self.patches + 1, sourceFirstIx = self.index,
                    start = at(edge, (edge.slot - 1) / edge.count), length = 0, samples = {}, audit = {}}
        end
        local patch = self.patch
        if self.gap then
            appendSamples(patch, self.gap.points)
            patch.length = patch.length + self.gap.length
            self.gap = nil
            stats.merged = stats.merged + 1
        end
        appendSamples(patch, strip.points)
        if strip.unattempted then patch.unattempted = true end
        patch.finish, patch.sourceLastIx = at(edge, edge.slot / edge.count), self.index + 1
        patch.length = patch.length + length
        stats.samples = stats.samples + strip.needed
    end
end

-- One unit of work processes an edge boundary or one terrain query. Even
-- a long sparse row or a long chain of excluded waypoints yields to the UI.
function CpDemandPlanner:scan()
    local edge, stats = self.edge, self.stats
    if not edge then
        if self.index >= self.source:getNumberOfWaypoints() then
            self:endPatch()
            if self.reason then return end
            if #self.patches == 0 then
                self.reason = (stats.skipped > 0 or stats.blocked > 0) and 'blocked' or 'empty'
                return
            end
            -- Resume the outstanding main run before dispatching isolated
            -- misses. Preserve order and all surviving turns within each run.
            if self.options.resume then
                local main, earlier, repair = {}, {}, {}
                local frontier = self.reader.replanned and 0 or self.options.record.progress
                for _, patch in ipairs(self.patches) do
                    -- Nearest/last starts can leave untouched rows before
                    -- the saved frontier. Keep them in the task, after the
                    -- interrupted run and before the verified touch-ups.
                    local group = patch.unattempted and (patch.sourceLastIx > frontier and main or earlier) or repair
                    group[#group + 1] = patch
                end
                for _, patch in ipairs(earlier) do main[#main + 1] = patch end
                for _, patch in ipairs(repair) do main[#main + 1] = patch end
                self.patches = main
            end
            self.phase, self.index = 'order', 2
            return
        end
        local a, b = self.source:getWaypoint(self.index), self.source:getWaypoint(self.index + 1)
        if not finite(a.x) or not finite(a.z) or not finite(b.x) or not finite(b.z) then
            self.reason = 'invalid'
            return
        end
        local length = distance(a, b)
        if not finite(length) then self.reason = 'invalid' return end
        if length < 0.01 or not CpDemandPlanner.isWorkEdge(self.source, self.index, a, b) then
            self.transferPending = true
            self:endPatch()
            self.index = self.index + 1
            return
        end
        stats.fullLength = stats.fullLength + length
        stats.fullSeconds = stats.fullSeconds + length / self.workSpeed
        self.edge = {x = a.x, z = a.z, dx = (b.x - a.x) / length, dz = (b.z - a.z) / length,
                length = length, count = CpDemandPlanner.stripCount(length), slot = 1}
        if self.transferPending and self.previousFinish then
            stats.fullSeconds = stats.fullSeconds + self:transfer({finish = self.previousFinish}, {start = at(self.edge, 0)})
        end
        self.previousFinish, self.transferPending = at(self.edge, 1), false
        return
    end
    if stats.queries >= maxQueries then self.reason = 'tooLarge' return end
    local t = (edge.slot - 0.5) / edge.count
    local strip = edge.strip or {points = {}, needed = 0}
    edge.strip = strip
    local side = self.offsets[#strip.points + 1]
    local x = edge.x + edge.dx * edge.length * t + edge.dz * side
    local z = edge.z + edge.dz * edge.length * t - edge.dx * side
    local status, detail, token, index, unattempted, focus
    if self.reader.planSample then
        status, detail, index, unattempted, focus = self.reader:planSample(x, z, self.index, edge.slot, #strip.points + 1)
        if focus then x,z = focus.x, focus.z end
    else
        status, detail, token = self.reader:sample(x, z)
        local record = self.options.record
        if record then
            index = stats.queries + 1
            record:capture(index, status, token)
        end
    end
    stats.queries = stats.queries + 1
    if status == 'needed' then
        if unattempted then strip.unattempted = true end
        stats.needed, strip.needed = stats.needed + 1, strip.needed + 1
        if stats.needed > maxTargets then self.reason = 'tooLarge' return end
    elseif status == 'blocked' or status == 'outside' or detail == 'notTargeted' or detail == 'dormant' then
        -- A mechanical weeder could prevent dormant weeds from emerging.
        -- Exclude that strip even as a bridge. Dormancy alone is no demand,
        -- so it does not count as blocked on an entirely dormant field.
        strip.unsafe = true
        if status == 'blocked' then stats.blocked = stats.blocked + 1 end
    elseif status == 'none' or status == 'done' then
        -- Adjacent confirmed plowed soil can support a partial-width repair.
        -- This never bridges an entirely cleared interval or authorizes a
        -- second application of material.
        if not (self.reader.kind == 'plow' and status == 'done' and detail == 'processed') then
            strip.mixed = true
        end
    else
        self.reason, self.detail = 'unknown', detail
        return
    end
    strip.points[#strip.points + 1] = {x = x, z = z, status = status, sourceIx = self.index, t = t,
        side = side, resumeIndex = index}
    if #strip.points == #self.offsets then
        self:acceptStrip(edge, strip)
        edge.slot, edge.strip = edge.slot + 1, nil
        if edge.slot > edge.count then
            self.index, self.edge = self.index + 1, nil
        end
    end
end

-- Only retain an original row turn when both endpoint sections survived
-- intact. An omitted row or a trimmed end always needs a raised transfer.
local function nativeTurn(source, a, b)
    if not a or not b or a.short or b.short or a.finish.t ~= 1 or b.start.t ~= 0 then return false end
    local ix = a.sourceLastIx
    return ix + 1 == b.sourceFirstIx and source:getWaypoint(ix):isRowEnd()
            and source:getWaypoint(ix + 1):isRowStart() and source:isTurnStartAtIx(ix)
            and not source:shouldUsePathfinderToNextWaypoint(ix)
end

-- Cost in seconds, including travel from the lifted tractor position to the
-- next staging point and the heading change for a long towed implement.
function CpDemandPlanner:transfer(a, b)
    local p, q = a.finish, b.start
    local dx = q.x - p.x - q.dx * self.lead - p.dx * self.clearance + (p.dz - q.dz) * self.offset
    local dz = q.z - p.z - q.dz * self.lead - p.dz * self.clearance + (q.dx - p.dx) * self.offset
    local angle = math.acos(math.max(-1, math.min(1, p.dx * q.dx + p.dz * q.dz)))
    return self.liftTime + (math.sqrt(dx*dx + dz*dz) + (self.radius + self.tow) * angle) / self.travelSpeed
end

-- A bounded adjacent exchange within one field block, preserving entry,
-- exit, headland order, native turns, row direction and same-row sequencing.
function CpDemandPlanner:order()
    local p, i, source = self.patches, self.index, self.source
    if i + 2 > #p then
        self.index, self.phase, self.points = 1, 'assemble', {}
        return
    end
    self.index = i + 1
    local before, a, b, after = p[i - 1], p[i], p[i + 1], p[i + 2]
    if self.fixedOrder or self.stats.blocked > 0 or nativeTurn(source, before, a) or
            nativeTurn(source, a, b) or nativeTurn(source, b, after) then return end
    local aa, ba = source:getWaypoint(a.sourceFirstIx).attributes, source:getWaypoint(b.sourceFirstIx).attributes
    if aa:getHeadlandPassNumber() or ba:getHeadlandPassNumber() or not aa:getRowNumber() or
            not ba:getRowNumber() or aa:getRowNumber() == ba:getRowNumber() or
            aa:_getBlockNumber() ~= ba:_getBlockNumber() then return end
    local keep = self:transfer(before, a) + self:transfer(a, b) + self:transfer(b, after)
    local swap = self:transfer(before, b) + self:transfer(b, a) + self:transfer(a, after)
    if swap < keep then p[i], p[i + 1] = b, a end
end

-- Reproduce every retained source vertex, including sharp corner geometry.
-- The only new coordinates are the trimmed endpoints of a working section.
function CpDemandPlanner:assemble()
    local p = self.patches[self.index]
    if not p then
        self.phase = 'build'
        return
    end
    if not p.firstIx then
        p.firstIx = #self.points + 1
        p.lastIx = p.firstIx + p.sourceLastIx - p.sourceFirstIx
        if p.lastIx > maxWaypoints then self.reason = 'tooLarge' return end
        local previous = self.patches[self.index - 1]
        if previous then
            self.stats.idleLength = self.stats.idleLength + distance(previous.finish, p.start)
            self.stats.plannedSeconds = self.stats.plannedSeconds + self:transfer(previous, p)
            if self.options.forceTransfers or not nativeTurn(self.source, previous, p) then
                self.points[#self.points].attributes:setUsePathfinderToNextWaypoint()
                p.transfer = true
            end
        end
        self.sourceIx, self.sampleIx = p.sourceFirstIx, 1
    end
    if self.sourceIx <= p.sourceLastIx then
        local ix = self.sourceIx
        local first, last = ix == p.sourceFirstIx, ix == p.sourceLastIx
        local source = self.source:getWaypoint(ix)
        local pos = first and p.start or last and p.finish or source
        local a = source.attributes:clone()
        a.usePathfinderToNextWaypoint, a.usePathfinderToThisWaypoint = nil, nil
        a:setOnConnectingPath(nil)
        a:setRowStart(first or nil)
        a:setRowEnd(last or nil)
        if first or last then a:setHeadlandTurn(nil) end
        if first and p.transfer then a:setUsePathfinderToThisWaypoint() end
        self.points[#self.points + 1] = {x = pos.x, z = pos.z, attributes = a}
        self.sourceIx = ix + 1
        return
    end
    local sample = p.audit[self.sampleIx]
    if sample then
        local from = sample.sourceIx == p.sourceFirstIx and p.start.t or 0
        local to = sample.sourceIx + 1 == p.sourceLastIx and p.finish.t or 1
        sample.wpIx = p.firstIx + sample.sourceIx - p.sourceFirstIx + (sample.t > (from + to) / 2 and 1 or 0)
        self.sampleIx = self.sampleIx + 1
    else
        self.index = self.index + 1
    end
end

function CpDemandPlanner:build()
    -- Costs are diagnostics only. A dense mask never authorizes filling in a
    -- forbidden gap, even when the original course would have been faster.
    self.stats.plannedSeconds = self.stats.plannedSeconds + self.stats.workLength / self.workSpeed
    local course = copyMetadata(Course(self.vehicle, self.points, false), self.source)
    course:setWorkWidth(self.width)
    course.cpDemandPatches = self.patches
    self.points, self.course, self.phase = nil, course, nil
end

--- Returns finished, filtered course or nil, and failure reason or nil.
function CpDemandPlanner:step(budget)
    if self.phase and self.reader.isCurrent then
        local valid, detail = self.reader:isCurrent()
        if not valid then self.reason, self.detail = 'stale', detail end
    end
    for _ = 1, math.min(4096, math.max(0, math.floor(budget or 256))) do
        if self.reason or not self.phase then break end
        self[self.phase](self)
    end
    if self.reason then self.phase = nil end
    return self.phase == nil, self.course, self.reason
end
