--- Savegame-only snapshot of the original task. Ordinary course XML rounds
--- positions and can reconstruct rows. Either change would move the sample
--- grid or change the edge numbers referenced by the saved progress.
CpResumeStore = {}

local version, chunkSize = 1, 2048
local maxBytes, maxData = 16 * 1024 * 1024, 8 * 1024 * 1024
local maxWaypoints, maxVertices, maxIslands = 24000, 32768, 1024

function CpResumeStore.register(schema, key)
    schema:register(XMLValueType.INT, key .. '#version', 'Resume record format')
    schema:register(XMLValueType.INT, key .. '#size', 'Encoded record size')
    schema:register(XMLValueType.STRING, key .. '#checksum', 'Adler-32 of the complete record')
    schema:register(XMLValueType.STRING, key .. '.part(?)#data', 'Resume record fragment')
end

-- Keep each sum small and avoid relying on a signed 32-bit XML integer.
local function checksum(s)
    local a, b, byte = 1, 0, string.byte
    for start = 1, #s, 128 do
        for i = start, math.min(start + 127, #s) do
            a = a + byte(s, i)
            b = b + a
        end
        a, b = a % 65521, b % 65521
    end
    return string.format('%04x%04x', b, a)
end

-- Chunks may split a UTF-8 sequence or land on whitespace. Emit printable
-- ASCII only and unescape after all parts have been checked and joined.
local function escape(s, limit)
    assert(type(s) == 'string' and #s <= limit)
    local unsafe = '[%z\1-\32\127-\255%%|<>&"\']'
    if not s:find(unsafe) then return s end
    return (s:gsub(unsafe, function(c)
        return string.format('%%%02X', string.byte(c))
    end))
end

local function unescape(s, limit)
    assert(#s <= 3 * limit)
    if #s <= limit and not s:find('%', 1, true) then return s end
    local result = s:gsub('%%(%x%x)', function(hex) return string.char(tonumber(hex, 16)) end)
    assert(#result <= limit)
    return result
end

local function integer(n, lo, hi)
    assert(type(n) == 'number' and n >= lo and n <= hi and n % 1 == 0)
    return n
end

local function coordinate(n)
    assert(type(n) == 'number' and n >= -32768 and n <= 32768)
    return n
end

-- Lua's length operator alone may silently truncate an array with a hole.
-- Dropping even one excluded island could enlarge the authorized area.
local function arraySize(list, lo, hi)
    local n = integer(#list, lo, hi)
    for key in pairs(list) do
        if type(key) == 'number' then integer(key, 1, n) end
    end
    return n
end

-- Three states are needed, e.g. leftSideWorked == false differs from nil.
-- The order of these lists is part of the on-disk version.
local courseFlags = {'headlandClockwise', 'islandHeadlandClockwise', 'editedByCourseEditor', 'cpFieldGenerated'}
local waypointFlags = {'rev', 'useTightTurnOffset', 'usePathfinderToThisWaypoint', 'usePathfinderToNextWaypoint',
    'headlandTransition'}
local attributeFlags = {'rowStart', 'rowEnd', 'headlandTurn', 'headlandTransition', 'onConnectingPath',
    'usePathfinderToThisWaypoint', 'usePathfinderToNextWaypoint', 'islandBypass', 'islandHeadland',
    'leftSideWorked', 'rightSideWorked', 'leftSideBlockBoundary', 'rightSideBlockBoundary'}

local function packFlags(object, keys)
    local n = 0
    for i = #keys, 1, -1 do
        local value = object[keys[i]]
        assert(value == nil or type(value) == 'boolean')
        n = n * 3 + (value == nil and 0 or value and 2 or 1)
    end
    return n
end

local function unpackFlags(n, object, keys)
    integer(n, 0, 3 ^ #keys - 1)
    for _, key in ipairs(keys) do
        local digit = n % 3
        if digit ~= 0 then object[key] = digit == 2 end
        n = math.floor(n / 3)
    end
end

-- Reject broken polygons and bound the cost of building the spatial index
-- even when a malformed ring repeatedly spans the entire map.
local function checkRing(points, budget)
    local n = arraySize(points, 3, budget.vertices)
    budget.vertices = budget.vertices - n
    local prev, area = points[n], 0
    for i = 1, n do
        local p = points[i]
        budget.span = budget.span - math.abs(p.z - prev.z)
        area = area + prev.x * p.z - p.x * prev.z
        prev = p
    end
    assert(budget.span >= 0 and math.abs(area) > 0.0001)
end

local function encode(record)
    local course, keys, fields = record.source, {}, {}
    assert(course:getMultiTools() == 1 and not course:isTemporary())
    for key in pairs(record.meta) do
        assert(type(key) == 'string' and #key > 0 and #keys < 128)
        keys[#keys + 1] = key
    end
    table.sort(keys)
    fields[1] = #keys
    local total = 0
    for _, key in ipairs(keys) do
        local value = record.meta[key]
        total = total + #value
        assert(total <= 262144)
        fields[#fields + 1] = escape(key, 256)
        fields[#fields + 1] = escape(value, 65536)
    end
    local function position(p)
        return string.format('%.17g|%.17g', coordinate(p.x), coordinate(p.z))
    end
    local budget = {vertices = maxVertices, span = 1000000}
    local function ring(points)
        checkRing(points, budget)
        fields[#fields + 1] = #points
        for i = 1, #points do fields[#fields + 1] = position(points[i]) end
    end
    if record.polygon then ring(record.polygon) else fields[#fields + 1] = 0 end
    local islands = record.islands or {}
    fields[#fields + 1] = arraySize(islands, 0, maxIslands)
    for i = 1, #islands do ring(islands[i]) end

    local width = course:getWorkWidth()
    assert(width > 0 and width <= 256)
    fields[#fields + 1] = string.format('%.17g', width)
    fields[#fields + 1] = escape(course:getName() or '', 4096)
    fields[#fields + 1] = integer(course:getNumberOfHeadlands() or 0, 0, maxWaypoints)
    fields[#fields + 1] = packFlags(course, courseFlags)
    local count = integer(course:getNumberOfWaypoints(), 2, maxWaypoints)
    fields[#fields + 1] = count
    local function index(n)
        return n == nil and '' or integer(n, 0, 1000000)
    end
    for i = 1, count do
        local p = course:getWaypoint(i)
        local a = p.attributes
        -- Turn control instructions belong to temporary maneuvers. The
        -- generator's atHeadland object is not used by the driving course.
        assert(not p.turnControls)
        fields[#fields + 1] = table.concat({position(p), packFlags(p, waypointFlags), packFlags(a, attributeFlags),
            index(a.headlandPassNumber), index(a.rowNumber), index(a.blockNumber),
            escape(a.boundaryId or '', 128), escape(a.atBoundaryId or '', 128)}, '|')
    end
    fields[#fields + 1] = escape(record.data, maxData)
    local payload = table.concat(fields, '|')
    assert(#payload <= maxBytes)
    return payload
end

local function decode(payload, vehicle)
    local cursor = 1
    local function field(limit)
        local stop = payload:find('|', cursor, true)
        assert(stop and stop - cursor <= (limit or 32))
        local value = payload:sub(cursor, stop - 1)
        cursor = stop + 1
        return value
    end
    local function number() return tonumber(field()) end
    local function position()
        local x = coordinate(number())
        return {x = x, z = coordinate(number())}
    end
    local record, total = {meta = {}, islands = {}}, 0
    for _ = 1, integer(number(), 0, 128) do
        local key = unescape(field(3 * 256), 256)
        local value = unescape(field(3 * 65536), 65536)
        total = total + #value
        assert(key ~= '' and not record.meta[key] and total <= 262144)
        record.meta[key] = value
    end
    local budget = {vertices = maxVertices, span = 1000000}
    local function ring(count)
        local points = {}
        for i = 1, integer(count, 3, budget.vertices) do points[i] = position() end
        checkRing(points, budget)
        return points
    end
    local vertices = number()
    if vertices ~= 0 then record.polygon = ring(vertices) end
    for i = 1, integer(number(), 0, maxIslands) do record.islands[i] = ring(number()) end

    local width = number()
    assert(width > 0 and width <= 256)
    local name = unescape(field(3 * 4096), 4096)
    local headlands = integer(number(), 0, maxWaypoints)
    local flags, points = number(), {}
    local function index()
        local value = field()
        if value ~= '' then return integer(tonumber(value), 0, 1000000) end
    end
    local function boundary()
        local id = field(3 * 128)
        if id ~= '' then return unescape(id, 128) end
    end
    for i = 1, integer(number(), 2, maxWaypoints) do
        local p, a = position(), CourseGenerator.WaypointAttributes()
        unpackFlags(number(), p, waypointFlags)
        unpackFlags(number(), a, attributeFlags)
        a.headlandPassNumber, a.rowNumber, a.blockNumber = index(), index(), index()
        a.boundaryId, a.atBoundaryId = boundary(), boundary()
        p.attributes, points[i] = a, p
    end
    record.data = unescape(payload:sub(cursor), maxData)
    local course = Course(vehicle, points, false)
    unpackFlags(flags, course, courseFlags)
    course:setWorkWidth(width)
    course:setName(name)
    course.numberOfHeadlands, course.compacted = headlands, false
    record.source = course
    return record
end

local function write(xml, key, record)
    local payload = encode(record)
    local function set(suffix, value)
        assert(xml:setValue(key .. suffix, value) ~= false)
    end
    for i = 1, #payload, chunkSize do
        set(string.format('.part(%d)#data', (i - 1) / chunkSize), payload:sub(i, i + chunkSize - 1))
    end
    set('#size', #payload)
    set('#checksum', checksum(payload))
    set('#version', version)
end

local function read(xml, key, vehicle)
    if xml:getValue(key .. '#version') ~= version then return nil end
    local size = integer(xml:getValue(key .. '#size'), 1, maxBytes)
    local parts = {}
    for i = 1, size, chunkSize do
        local chunk = xml:getValue(string.format('%s.part(%d)#data', key, (i - 1) / chunkSize))
        assert(type(chunk) == 'string' and #chunk == math.min(chunkSize, size - i + 1))
        parts[#parts + 1] = chunk
    end
    local payload = table.concat(parts)
    assert(xml:getValue(key .. '#checksum') == checksum(payload))
    return decode(payload, vehicle)
end

-- A damaged or unsupported optional record must never prevent the vehicle
-- or its normal assigned course from being saved or loaded.
function CpResumeStore.save(xml, key, record)
    local ok, err = pcall(write, xml, key, record)
    if not ok then CpUtil.info('Could not save resume record: %s', tostring(err)) end
    return ok
end

function CpResumeStore.load(xml, key, vehicle)
    local ok, record = pcall(read, xml, key, vehicle)
    if ok then return record end
    CpUtil.info('Ignoring invalid resume record: %s', tostring(record))
    return nil
end
