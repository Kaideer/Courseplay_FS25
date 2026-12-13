--- A checkpoint belongs to one assigned course in one vehicle's savegame.
--- Positions are implicit in the original work edges, never in a turn, a
--- pathfinder approach, or a temporary repair course.
CpResumeRecord = {}
CpResumeRecord.__index = CpResumeRecord

-- 0 = not surveyed yet (full jobs only), 1 = excluded, 2 = no reliable
-- reading, 3 = retired. Code 7 is an interrupted, as yet unsurveyed cell.
-- Other codes >= 4 index a dictionary of pre-work states.
-- The low two bits distinguish unattempted, attempted and confirmed misses.
local MAX_CELLS, MAX_TOKENS = 500000, 4096
local MAX_PROBES = 32768
local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function machine(vehicle)
    local file = (vehicle.configFileName or ''):gsub('\\', '/'):match('([^/]+)$')
    return table.concat({vehicle.typeName or '', file or '', tostring(vehicle:getOwnerFarmId())}, '|')
end

local function vertices(polygon)
    if not polygon then return end
    local result = {}
    for i, point in ipairs(polygon) do result[i] = {x = point.x, z = point.z} end
    return result
end

local function layout(record)
    local source, width = record.source, record.source:getWorkWidth()
    local offsets = CpDemandPlanner.sampleOffsets(width)
    if not offsets then return false end
    local total = 0
    record.edges, record.byIx = {}, {}
    record.offsets, record.columns, record.width = offsets, #offsets, width
    for ix = 1, source:getNumberOfWaypoints() - 1 do
        if CpDemandPlanner.isWorkEdge(source, ix) then
            local a, b = source:getWaypoint(ix), source:getWaypoint(ix + 1)
            local dx, dz = b.x - a.x, b.z - a.z
            local length = math.sqrt(dx*dx + dz*dz)
            if not finite(length) then return false end
            if length >= 0.01 then
                local strips = CpDemandPlanner.stripCount(length)
                local edge = {ix = ix, base = total, x = a.x, z = a.z, length = length,
                    dx = dx/length, dz = dz/length, count = strips}
                total = total + strips * #offsets
                if total > MAX_CELLS then return false end
                record.edges[#record.edges + 1], record.byIx[ix] = edge, edge
            end
        end
    end
    record.count = total
    record.cells, record.tokens, record.dictionary = {}, {}, {}
    record.probes, record.probeKeys = {}, {}
    return total > 0
end

function CpResumeRecord:position(edge, index)
    local n = index - edge.base - 1
    local side = self.offsets[1 + n % self.columns]
    local t = (math.floor(n / self.columns) + 0.5) / edge.count
    local d = t * edge.length
    return edge.x + d*edge.dx + side*edge.dz, edge.z + d*edge.dz - side*edge.dx, t
end

function CpResumeRecord:indexAt(edge, x, z)
    if not edge then return end
    local dx, dz = x - edge.x, z - edge.z
    local along, side = dx*edge.dx + dz*edge.dz, dx*edge.dz - dz*edge.dx
    if along < -0.0001 or along > edge.length + 0.0001 or math.abs(side) > self.width/2 + 0.0001 then return end
    local row = math.max(0, math.min(edge.count - 1, math.floor(along * edge.count / edge.length)))
    local column = math.floor(0.5 + (side - self.offsets[1]) / (self.offsets[2] - self.offsets[1]))
    return edge.base + row * self.columns + 1 + math.max(0, math.min(self.columns - 1, column)), math.abs(side)
end

-- Outside a bend, the end of one rectangular swath and the start of
-- the next leave a sector. Both projections must be beyond their respective
-- end caps, on the outside of the turn and inside the shared half-width
-- disc. Keep this separate from indexAt: it grants no general headland mask.
function CpResumeRecord:sectorIndex(edge, x, z)
    local nextEdge = edge and self.byIx[edge.ix+1]
    if not nextEdge then return end
    local ix, course = nextEdge.ix, self.source
    local a, b, c = course:getWaypoint(ix-1), course:getWaypoint(ix), course:getWaypoint(ix+1)
    local pass = b.attributes:getHeadlandPassNumber()
    if not pass or not course:isOnHeadland(ix-1, pass) or not course:isOnHeadland(ix+1, pass) or
            a:getBoundaryId() ~= b:getBoundaryId() or b:getBoundaryId() ~= c:getBoundaryId() or
            a.attributes:isIslandBypass() or b.attributes:isIslandBypass() or c.attributes:isIslandBypass() or
            b:isHeadlandTurn() or b:isRowEnd() or b:isRowStart() then return end
    local dx, dz = x-nextEdge.x, z-nextEdge.z
    local radius2 = dx*dx + dz*dz
    if radius2 > (self.width/2)^2 or dx*edge.dx + dz*edge.dz <= 0 or
            dx*nextEdge.dx + dz*nextEdge.dz >= 0 then return end
    local cross = edge.dx*nextEdge.dz - edge.dz*nextEdge.dx
    if (dx*edge.dz - dz*edge.dx)*cross <= 0 or (dx*nextEdge.dz - dz*nextEdge.dx)*cross <= 0 then return end
    local side = math.sqrt(radius2) * (cross > 0 and 1 or -1)
    local index = self:indexAt(edge, nextEdge.x + side*edge.dz, nextEdge.z - side*edge.dx)
    local neighbor = self:indexAt(nextEdge, nextEdge.x + side*nextEdge.dz, nextEdge.z - side*nextEdge.dx)
    return index, neighbor
end

function CpResumeRecord:edgeForIndex(index)
    if not index or index < 1 or index > self.count then return end
    local lo, hi = 1, #self.edges
    while lo < hi do
        local mid = math.floor((lo+hi+1)/2)
        if self.edges[mid].base < index then lo = mid else hi = mid-1 end
    end
    return self.edges[lo]
end

-- Same object, including in-place edits by the editor. Vehicle assignments
-- loaded from XML are bound anew after ordinary row decompression.
local function shape(course)
    local sum = 0
    for ix = 1, course:getNumberOfWaypoints() do
        local p = course:getWaypoint(ix)
        sum = (sum*65599 + math.floor(p.x*10000)) % 2147483647
        sum = (sum*65599 + math.floor(p.z*10000)) % 2147483647
        sum = (sum*8 + (CpDemandPlanner.isWorkEdge(course, ix) and 1 or 0) +
                (p.rev and 2 or 0) + (p:isHeadlandTurn() and 4 or 0)) % 2147483647
    end
    return sum
end

function CpResumeRecord:bind(course)
    self.assignment, self.shape = course, shape(course)
    course.cpResume = self
end

function CpResumeRecord:matches(course)
    return course == self.assignment and course.cpResume == self and course:getMultiTools() == 1 and
            not course:isTemporary() and shape(course) == self.shape
end

local function create(vehicle, source, reader, scope, polygon, islands)
    local env, info = g_currentMission.environment, g_currentMission.missionInfo
    if not env or not finite(env.currentDay) or not finite(env.currentPeriod) or not info.mapId or
            not reader.raw or not reader.raw.goal or reader.kind == 'harvest' or
            vehicle:getCourseGeneratorSettings().narrowField:getValue() or
            AIUtil.getImplementOrVehicleWithSpecialization(vehicle, Combine) then return end
    local clone = CpDemandPlanner.cloneCourse(vehicle, source)
    if not clone then return end
    local width = vehicle:getCourseGeneratorSettings().workWidth:getValue()
    if clone:getWorkWidth() > 0 and math.abs(clone:getWorkWidth() - width) > 0.1 then return end
    clone:setWorkWidth(width)
    local record = setmetatable({source = clone, polygon = vertices(polygon), islands = {}}, CpResumeRecord)
    for i, hole in ipairs(islands or {}) do record.islands[i] = vertices(hole) end
    if not layout(record) then return end
    local x, z = vehicle:cpGetFieldPosition()
    if source.cpWorkArea then x,z = source.cpWorkArea.x, source.cpWorkArea.z end
    if not polygon or not finite(x) or not finite(z) or not reader:contains(x,z) then
        local e = record.edges[math.ceil(#record.edges/2)]
        x, z = e.x + e.dx*e.length/2, e.z + e.dz*e.length/2
    end
    if not reader:contains(x,z) then return end
    local field = CpFieldUtil.getFieldIdAtWorldPosition(x, z)
    record.meta = {map = tostring(info.mapId), vehicle = machine(vehicle), field = tostring(field),
        x = string.format('%.17g', x), z = string.format('%.17g', z), day = tostring(env.currentDay),
        period = tostring(env.currentPeriod), year = tostring(env.currentYear or 0),
        goal = reader.raw.goal, signature = reader.signature, scope = tostring(scope),
        id = table.concat({tostring(vehicle.id), tostring(g_time), tostring(env.currentDay), shape(clone)}, '-')}
    record.progress = 0
    return record
end

function CpResumeRecord.create(...)
    local ok, record = pcall(create, ...)
    if ok then return record end
    CpUtil.info('Cannot capture fieldwork scope: %s', tostring(record))
end

function CpResumeRecord:compatible(vehicle, raw)
    local meta, env = self.meta, g_currentMission.environment
    if not env or not finite(env.currentDay) or not finite(env.currentPeriod) or
            meta.map ~= tostring(g_currentMission.missionInfo.mapId) or meta.vehicle ~= machine(vehicle) or
            raw.goal ~= meta.goal or meta.field ~= tostring(CpFieldUtil.getFieldIdAtWorldPosition(
                tonumber(meta.x), tonumber(meta.z))) then return false end
    local days = env.currentDay - tonumber(meta.day)
    local savedPeriod, savedYear = tonumber(meta.period), tonumber(meta.year) or 0
    local currentYear = env.currentYear or 0
    -- Don't accept identical-looking ground from a later rotation. Only the
    -- next day can qualify (including across a year-end period 12 -> 1 rollover).
    if days < 0 or days > 1 then return false end
    if days == 0 then
        return currentYear == savedYear and env.currentPeriod == savedPeriod, true
    end
    local sameYear = currentYear == savedYear and (env.currentPeriod == savedPeriod or env.currentPeriod == savedPeriod + 1)
    local yearRollover = currentYear == savedYear + 1 and savedPeriod == 12 and env.currentPeriod == 1
    return sameYear or yearRollover, false
end

function CpResumeRecord:code(status, token)
    if status == 'unknown' then return 2 end
    if status ~= 'needed' then return 1 end
    if not token then return 2 end
    local id = self.dictionary[token]
    if not id then
        id = #self.tokens + 1
        if id > MAX_TOKENS then return 2 end
        self.tokens[id], self.dictionary[token] = token, id
    end
    return id * 4
end

function CpResumeRecord:capture(index, status, token)
    if not index then return end
    local previous = self.cells[index]
    if not previous or previous == 7 then
        local code = self:code(status, token)
        local attempted = previous == 7 or tonumber(self.meta.scope) == CpCourseGeneratorSettings.WORK_SCOPE_MAKEUP
        self.cells[index] = attempted and code >= 4 and code + 1 or code
    end
end

-- Normal full-field jobs are never delayed for a scan. Survey the untouched
-- suffix in small batches in parallel with approach and the near-tool audit.
function CpResumeRecord:survey(reader, budget)
    local nextIx = self.surveyIx or 1
    local edgeIx = self.surveyEdge or 1
    for index = nextIx, math.min(self.count, nextIx + budget - 1) do
        local edge = self.edges[edgeIx]
        if index > edge.base + edge.count*self.columns then
            edgeIx = edgeIx + 1
            edge = self.edges[edgeIx]
        end
        if not self.cells[index] or self.cells[index] == 7 then
            local x, z = self:position(edge, index)
            local status, _, token = reader:sample(x,z)
            self:capture(index, status, token)
        end
        self.surveyIx = index + 1
    end
    self.surveyEdge = edgeIx
end

function CpResumeRecord:mark(index, confirmed)
    local code = self.cells[index]
    if not code then
        self.cells[index] = 7
    elseif code >= 4 and code ~= 7 then
        self.cells[index] = code - code%4 + math.max(code%4, confirmed and 2 or 1)
    end
end

-- An actual interruption can be shorter than the normal one-metre sampling
-- step. Keep its exact probes too, tied to their authorized source cells.
function CpResumeRecord:probe(index, x, z, code, arc, planned)
    if not index or not code or code < 4 then return end
    local key = string.format('%d/%.3f/%.3f', index, x, z)
    local existing = self.probeKeys[key]
    if existing then
        if existing.code == 7 then existing.code = code end
        if not planned then existing.planned = nil end
        if arc then existing.arc = true end
        return existing
    end
    if #self.probes >= MAX_PROBES then
        self.meta.probeLimit = '1'
        return
    end
    local point = {index=index, x=x, z=z, code=code, arc=arc, planned=planned}
    self.probes[#self.probes+1], self.probeKeys[key] = point, point
    return point
end

-- Do not depend on the next audit update: the player can save or dismiss
-- the worker from the very frame which scheduled this bypass. This is a
-- review request only. It never certifies a deficit or expands a target.
function CpResumeRecord:interrupt(audit, gap)
    local function pending(ix, x, z)
        local index, sourceIx, sector
        if audit.patches then
            local patch = audit.strategy.demand.patchByIx[ix]
            if not patch or ix >= patch.lastIx then return end
            sourceIx = patch.sourceFirstIx + ix - patch.firstIx
            if audit.reader.replanned then
                index, sector = audit.reader:locate(x,z)
            else
                index = self:indexAt(self.byIx[sourceIx], x,z)
            end
        else
            index = self:indexAt(self.byIx[ix], x,z)
        end
        if index and audit.reader:contains(x,z) then
            self:mark(index)
            local probe = self:probe(index, x, z, audit.patches and self.cells[index] or 7, sector ~= nil)
            if probe and audit.patches and probe.code >= 4 and probe.code ~= 7 then
                gap.exact = gap.exact or {}
                gap.exact[#gap.exact+1] = {probe=probe, ix=ix, sourceIx=sourceIx}
            end
        end
    end
    if gap.probes then
        for _, p in ipairs(gap.probes) do pending(p.edgeIx or gap.startIx, p.x, p.z) end
        return
    end
    local ix = gap.startIx
    for slot = 1, gap.count do
        local d = (slot-0.5)*gap.length/gap.count
        local x,z = gap.x + d*gap.dx, gap.z + d*gap.dz
        while ix + 1 < gap.endIx do
            local b = audit.course:getWaypoint(ix + 1)
            if (x-b.x)*gap.dx + (z-b.z)*gap.dz <= 0 then break end
            ix = ix + 1
        end
        for _, side in ipairs(audit.offsets) do pending(ix, x+side*gap.dz, z-side*gap.dx) end
    end
end

function CpResumeRecord:confirm(point, status)
    local index = point.resumeIndex
    if not index then return end
    if status == 'needed' then
        self:mark(index, true)
        if point.probe and point.probe.code >= 4 and point.probe.code ~= 7 then
            point.probe.code = point.probe.code - point.probe.code%4 + 2
        end
    elseif status == 'done' or status == 'none' then
        if point.probe then point.probe.code = 3 end
        -- A changed width, cropped strip or corner probe may have mapped
        -- to a nearby sample. Only retire the exact original position.
        local e = self:edgeForIndex(index)
        if e and index > e.base and index <= e.base + e.count*self.columns then
            local x,z = self:position(e, index)
            if (point.x-x)^2 + (point.z-z)^2 < 0.000001 then self.cells[index] = 3 end
        end
    end
end

-- Map filtered strips back to the saved lattice, including interrupted ones
-- whose audit queue has not drained in the frame the player saves.
function CpResumeRecord:sync(audit)
    if not audit or audit.record ~= self or audit.independentOnly then return end
    audit:promoteArc()
    local limit = audit.progress
    if limit < audit.startIx then return end
    if not audit.patches then
        self.progress = math.max(self.progress, limit)
        for ix = math.max(audit.startIx, audit.syncedIx or 1), math.floor(limit) do
            local edge = self.byIx[ix]
            if edge then
                local n = math.min(edge.count, math.floor((limit - ix)*edge.count + 0.5))
                for index = edge.base + 1, edge.base + n*self.columns do self:mark(index) end
            end
        end
        audit.syncedIx = math.floor(limit)
        return
    end
    local patchIx, sampleIx = audit.syncedPatch or 1, audit.syncedSample or 1
    while audit.patches[patchIx] do
        local patch = audit.patches[patchIx]
        if patch.firstIx > limit then break end
        local p = patch.samples[sampleIx]
        if not p or patch.lastIx <= audit.startIx then
            patchIx, sampleIx = patchIx + 1, 1
        else
            local ix = patch.firstIx + p.sourceIx - patch.sourceFirstIx
            local from = ix == patch.firstIx and patch.start.t or 0
            local to = ix + 1 == patch.lastIx and patch.finish.t or 1
            if ix + (p.t - from)/(to - from) > limit then break end
            if ix >= audit.startIx then
                local index = p.resumeIndex or self:indexAt(self.byIx[p.sourceIx], p.x, p.z)
                if index then
                    self:mark(index)
                    local focus = audit.reader.focus and audit.reader.focus[index]
                    if focus and focus.arc and not audit.reader.replanned then
                        local probe = self.probeKeys[string.format('%d/%.3f/%.3f', index, p.x, p.z)]
                        if probe then probe.planned = nil end
                    end
                end
                if not audit.reader.replanned then self.progress = math.max(self.progress, p.sourceIx + p.t) end
            end
            sampleIx = sampleIx + 1
        end
    end
    audit.syncedPatch, audit.syncedSample = patchIx, sampleIx
end

-- Only the initial full-field generation may establish a grid. Giving a
-- previously surveyed course a name cannot add targets or erase its mask.
-- A single-cell run costs at most seven ASCII bytes. These 160k cells,
-- the 500k route cells, both token dictionaries and the capped probe list
-- fit within the existing 8 MiB checkpoint data budget.
local MAX_GRID = 160000

local function validGrid(record, grid, margin)
    local scope = tonumber(record.meta.scope)
    if not record.polygon or not record.source.cpFieldGenerated or record.source:wasEditedByCourseEditor() or
            (scope ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL and
            scope ~= CpCourseGeneratorSettings.WORK_SCOPE_DEMAND) then return false end
    return type(grid) == 'table' and finite(grid.minX) and finite(grid.minZ) and
            finite(grid.step) and grid.step > 0 and finite(margin) and margin >= 0 and margin <= 32768 and
            finite(grid.columns) and grid.columns >= 1 and grid.columns%1 == 0 and
            finite(grid.rows) and grid.rows >= 1 and grid.rows%1 == 0 and grid.columns*grid.rows <= MAX_GRID and
            grid.minX >= -32768 and grid.minZ >= -32768 and
            grid.minX + grid.step*grid.columns <= 32768 and grid.minZ + grid.step*grid.rows <= 32768
end

local function cleanMargin(margin)
    if finite(margin) and margin >= 0 and margin < 1e-4 then return 0 end
    return margin
end

local function copyGrid(grid)
    return {minX=grid.minX, minZ=grid.minZ, step=grid.step, columns=grid.columns, rows=grid.rows}
end

-- Publish atomically. An updated result may only remove targets, never
-- replace their original operation, crop, farm or treatment state.
function CpResumeRecord:setCoverage(grid, points, margin)
    if not validGrid(self,grid,margin) or type(points) ~= 'table' or #points > MAX_GRID then return false end
    margin = cleanMargin(margin)
    local old = self.coverage
    if old then
        if margin ~= cleanMargin(old.margin) then return false end
        for key, value in pairs(old.grid) do if value ~= grid[key] then return false end end
    elseif (self.source:getName() or '') ~= '' then
        return false
    end
    local result = {grid=copyGrid(grid), margin=margin, count=0, cells={}, tokens={}}
    local dictionary, total = {}, grid.columns*grid.rows
    for i = 1, #points do
        local p = points[i]
        if type(p) ~= 'table' or not finite(p.index) or p.index%1 ~= 0 or p.index < 1 or p.index > total or
                type(p.token) ~= 'string' or #p.token > 160 or not p.token:match('^[%w_%.%-]+$') then return false end
        if old and old.tokens[old.cells[p.index]] ~= p.token then return false end
        local id = dictionary[p.token]
        if not id then
            id = #result.tokens + 1
            if id > MAX_TOKENS then return false end
            result.tokens[id], dictionary[p.token] = p.token, id
        end
        if not result.cells[p.index] then
            result.count = result.count + 1
            result.cells[p.index] = id
        elseif result.cells[p.index] ~= id then return false end
    end
    for key in pairs(points) do
        if type(key) == 'number' and (key < 1 or key > #points or key%1 ~= 0) then return false end
    end
    self.coverage = result
    return true
end

function CpResumeRecord:getCoverage()
    local coverage = self.coverage
    if not coverage then return end
    local points = {}
    for index = 1, coverage.grid.columns*coverage.grid.rows do
        local id = coverage.cells[index]
        if id then points[#points+1] = {index=index, token=coverage.tokens[id]} end
    end
    return copyGrid(coverage.grid), points, cleanMargin(coverage.margin)
end

function CpResumeRecord:hasCoverageTargets(makeup)
    return self.coverage ~= nil and self.coverage.count > 0 and
            (not makeup or self.meta.coverageAttempted == '1')
end

function CpResumeRecord:coverageTokenAt(x,z)
    local coverage = self.coverage
    if not coverage or not finite(x) or not finite(z) then return end
    local grid = coverage.grid
    local col, row = math.floor((x-grid.minX)/grid.step), math.floor((z-grid.minZ)/grid.step)
    if col < 0 or col >= grid.columns or row < 0 or row >= grid.rows then return end
    local index = 1 + col + row*grid.columns
    return coverage.tokens[coverage.cells[index]], index
end

-- Optional versioned suffix. Its token dictionary is independent of the
-- main survey because a cancelled resume review can discard its own copy.
local function encodeCoverage(parts, coverage)
    local g = coverage.grid
    parts[#parts+1] = string.format('|G1:%.17g:%.17g:%.17g:%d:%d:%.17g|',
            g.minX,g.minZ,g.step,g.columns,g.rows,cleanMargin(coverage.margin))
    parts[#parts+1] = table.concat(coverage.tokens, ',')
    parts[#parts+1] = '|'
    local total, last, run = g.columns*g.rows, nil, 0
    for i = 1, total+1 do
        local id = coverage.cells[i] or 0
        if last and (id ~= last or i > total) then
            parts[#parts+1] = string.format('%x:%x,',run,last)
            run = 0
        end
        last, run = id, run+1
    end
end

local function decodeCoverage(record, data, pos)
    local stop = data:find('|',pos+1,true)
    if not stop or stop-pos > 144 then return false end
    local x,z,step,columns,rows,margin = data:sub(pos+1, stop-1):match(
            '^G1:([^:]+):([^:]+):([^:]+):(%d+):(%d+):([^:]+)$')
    local grid = {minX=tonumber(x), minZ=tonumber(z), step=tonumber(step), columns=tonumber(columns), rows=tonumber(rows)}
    margin = tonumber(margin)
    if not validGrid(record,grid,margin) then return false end
    margin = cleanMargin(margin)
    pos, stop = stop+1, data:find('|',stop+1,true)
    if not stop or stop-pos > MAX_TOKENS*161 then return false end
    local encoded, dictionary, tokens = data:sub(pos,stop-1), {}, {}
    for token in encoded:gmatch('[^,]+') do
        if #token > 160 or not token:match('^[%w_%.%-]+$') or #tokens >= MAX_TOKENS or dictionary[token] then
            return false
        end
        tokens[#tokens+1], dictionary[token] = token, true
    end
    if table.concat(tokens,',') ~= encoded then return false end
    local total, index, count, cells = grid.columns*grid.rows, 0, 0, {}
    pos = stop+1
    while pos <= #data do
        local first, last, run, value = data:find('(%x+):(%x+),',pos)
        if first ~= pos or last-first > 12 then return false end
        local n, id = tonumber(run,16), tonumber(value,16)
        if n < 1 or index+n > total or id ~= 0 and not tokens[id] then return false end
        if id ~= 0 then
            for i = index+1, index+n do cells[i] = id end
            count = count+n
        end
        index, pos = index+n, last+1
    end
    if index ~= total then return false end
    record.coverage = {grid=grid, margin=margin, count=count, cells=cells, tokens=tokens}
    return true
end

-- Run-length encoding keeps long homogeneous rows small. No Lua source or
-- expressions are deserialized. Require the exact number of lattice cells.
local function encode(record)
    local parts, last, run = {table.concat(record.tokens, ','), '|'}, nil, 0
    for i = 1, record.count + 1 do
        local code = record.cells[i] or 0
        if last and (code ~= last or i > record.count) then
            parts[#parts+1] = string.format('%x:%x,', run, last)
            run = 0
        end
        last, run = code, run + 1
    end
    parts[#parts+1] = '|'
    for _, p in ipairs(record.probes) do
        if p.code >= 4 then
            -- A planned arc is not yet a touch-up. Index zero is a read-only
            -- observation outside the route that can never authorize work.
            local tag = p.planned and ':p' or p.arc and ':a' or ''
            parts[#parts+1] = string.format('%d:%d:%.17g:%.17g%s,', p.index, p.code, p.x, p.z, tag)
        end
    end
    if record.coverage then encodeCoverage(parts, record.coverage) end
    return table.concat(parts)
end

local function decode(record)
    local data = record.data
    local split = data:find('|', 1, true)
    if not split or split > MAX_TOKENS*161 + 1 then return false end
    for token in data:sub(1, split - 1):gmatch('[^,]+') do
        if #token > 160 or not token:match('^[%w_%.%-]+$') or #record.tokens >= MAX_TOKENS or
                record.dictionary[token] then return false end
        record.tokens[#record.tokens + 1] = token
        record.dictionary[token] = #record.tokens
    end
    if table.concat(record.tokens, ',') ~= data:sub(1, split-1) then return false end
    local pos, index = split + 1, 0
    local stop = data:find('|', pos, true)
    if not stop then return false end
    while pos < stop do
        local first, last, run, value = data:find('(%x+):(%x+),', pos)
        if first ~= pos or last - first > 14 then return false end
        local n, code = tonumber(run, 16), tonumber(value, 16)
        if n < 1 or index + n > record.count or code >= 4 and code ~= 7 and
                (code%4 == 3 or not record.tokens[math.floor(code/4)]) then return false end
        if code > 0 then
            for i = index + 1, index + n do record.cells[i] = code end
        elseif tonumber(record.meta.scope) ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL then return false end
        index, pos = index + n, last + 1
    end
    if pos ~= stop or index ~= record.count then return false end
    pos = stop + 1
    local extra = data:find('|',pos,true) or #data+1
    while pos < extra do
        local last = data:find(',', pos, true)
        if not last or last >= extra or last-pos > 80 or #record.probes >= MAX_PROBES then return false end
        local id, value, x, z, tag = data:sub(pos, last-1):match('^(%d+):(%d+):([^:]+):([^:]+)(.*)$')
        id, value, x, z = tonumber(id), tonumber(value), tonumber(x), tonumber(z)
        if not id or id > record.count or not finite(x) or not finite(z) or
                (tag ~= '' and tag ~= ':a' and tag ~= ':p') or
                value ~= 7 and (value%4 == 3 or not record.tokens[math.floor(value/4)]) then return false end
        local edge = record:edgeForIndex(id)
        if id == 0 then
            if tag ~= ':a' or value ~= 7 or not record.polygon or not record.source.cpFieldGenerated or
                    record.source:wasEditedByCourseEditor() or math.abs(x) > 32768 or math.abs(z) > 32768 or
                    tonumber(record.meta.scope) ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL then return false end
        elseif record:indexAt(edge, x,z) ~= id and (tag == '' or record:sectorIndex(edge,x,z) ~= id) then
            return false
        end
        record:probe(id, x, z, value, tag ~= '', tag == ':p')
        pos = last + 1
    end
    if pos ~= extra or (extra <= #data and not decodeCoverage(record,data,extra)) then return false end
    record.data = nil
    return true
end

local function save(vehicle, course, xml, key)
    local record = course.cpResume
    if not record or not record:matches(course) then return true end
    local audit = record.audit
    if audit then
        if not audit.sealed then audit:observeProgress() end
        record:sync(audit)
    end
    record.meta.progress = string.format('%.17g', record.progress)
    return CpResumeStore.save(xml, key, {source = record.source, polygon = record.polygon, islands = record.islands,
            meta = record.meta, data = encode(record)})
end

function CpResumeRecord.save(vehicle, course, xml, key)
    local ok, saved = pcall(save, vehicle, course, xml, key)
    if not ok or not saved then CpUtil.infoVehicle(vehicle, 'Checkpoint save failed: %s', tostring(saved)) end
end

local function load(vehicle, xml, key)
    local id = CpCourseManager.getSpec(vehicle).resumeKey
    local course = vehicle:getFieldWorkCourse()
    if not id or not course or course:getMultiTools() ~= 1 then return end
    local record = CpResumeStore.load(xml, key, vehicle)
    if not record then return end
    setmetatable(record, CpResumeRecord)
    local m = record.meta
    record.progress = tonumber(m.progress)
    if m.id ~= id or not m.goal or not m.signature or not m.vehicle or not m.field or
            m.map ~= tostring(g_currentMission.missionInfo.mapId) or not finite(tonumber(m.day)) or
            not finite(tonumber(m.period)) or not finite(tonumber(m.year)) or
            not finite(tonumber(m.x)) or not finite(tonumber(m.z)) or
            not finite(record.progress) or record.progress < 0 or record.progress > record.source:getNumberOfWaypoints() or
            not (m.scope == '1' or m.scope == '2' or m.scope == '3') or
            not layout(record) or not decode(record) then return end
    record:bind(course)
end

function CpResumeRecord.load(vehicle, xml, key)
    local ok, reason = pcall(load, vehicle, xml, key)
    if not ok then CpUtil.infoVehicle(vehicle, 'Ignoring unreadable checkpoint: %s', tostring(reason)) end
end
