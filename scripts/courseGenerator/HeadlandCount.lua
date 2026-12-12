--- Refine the vehicle estimate on the usable field boundary, before building any
--- offsets. Distances are in metres in the course generator's x/y plane.
local HeadlandCount = {}
CourseGenerator.HeadlandCount = HeadlandCount

local function finite(x)
    return type(x) == 'number' and x > -math.huge and x < math.huge
end

local function validPolygon(polygon)
    if not polygon or #polygon < 3 then return false end
    for _, point in ipairs(polygon) do
        if not finite(point.x) or not finite(point.y) then return false end
    end
    return true
end

-- Center searches 181 directions and actually generates rows and blocks. Here
-- use its longest-edge preference and estimate the number of row segments:
-- twice the projected span for a convex field, more for split rows in a notch.
local function rowDirection(context, boundary, width)
    if not context.autoRowAngle and not context.useBaselineEdge and finite(context.rowAngle) then
        return context.rowAngle
    end
    local preferred = boundary.getLongestEdgeDirection and boundary:getLongestEdgeDirection() or 0
    if context.useBaselineEdge and context.baselineEdge and
            finite(context.baselineEdge.x) and finite(context.baselineEdge.y) then
        local nearest = math.huge
        for i, v in ipairs(boundary) do
            local d = (v.x - context.baselineEdge.x)^2 + (v.y - context.baselineEdge.y)^2
            if d < nearest then
                local following = boundary[i % #boundary + 1]
                nearest, preferred = d, math.atan2(following.y - v.y, following.x - v.x)
            end
        end
        return preferred
    end
    local best, bestScore = preferred, math.huge
    for i = 0, 12 do
        local angle = i == 0 and preferred or math.rad((i - 1) * 15)
        local c, s = math.cos(angle), math.sin(angle)
        local projected, last = 0, boundary[#boundary]
        for _, point in ipairs(boundary) do
            projected = projected + math.abs((point.y - last.y) * c - (point.x - last.x) * s)
            last = point
        end
        local score = projected / (2 * width) + 5 * math.abs(math.sin(angle - preferred))
        if score < bestScore then
            best, bestScore = angle, score
        end
    end
    return best
end

local function project(polygon, c, s)
    local result = {low = math.huge, high = -math.huge}
    for i, point in ipairs(polygon) do
        local y = point.y * c - point.x * s
        result[i] = {x = point.x * c + point.y * s, y = y}
        result.low, result.high = math.min(result.low, y), math.max(result.high, y)
    end
    return result
end

-- A half-open intersection counts a vertex on the scanline only once. Keep
-- the incidence angle so the same band can be evaluated at different depths.
local function addCrossings(points, y, hits, island)
    if y < points.low or y >= points.high then return end
    local a = points[#points]
    for _, b in ipairs(points) do
        if (a.y <= y) ~= (b.y <= y) then
            local dx, dy = b.x - a.x, b.y - a.y
            local length = math.sqrt(dx * dx + dy * dy)
            hits[#hits + 1] = {
                x = a.x + (y - a.y) * dx / dy, island = island,
                sin = math.abs(dy) / length, cos = math.abs(dx) / length
            }
        end
        a = b
    end
end

local function byPosition(a, b)
    return a.x < b.x
end

-- Sweep both the field and holes. A row through a U-shaped field or a large
-- island yields several disjoint working segments, never a bounding-box chord.
local function sampleSpans(boundary, islands, angle, width)
    local c, s = math.cos(angle), math.sin(angle)
    local field, holes = project(boundary, c, s), {}
    for i, polygon in ipairs(islands) do
        holes[i] = project(polygon, c, s)
    end
    local extent = field.high - field.low
    local count = math.min(25, 2 * math.ceil(extent / (2 * width)) + 1)
    local spans = {}
    for i = 1, count do
        local y = field.low + (i - 0.5) * extent / count
        local hits = {}
        addCrossings(field, y, hits)
        for j, polygon in ipairs(holes) do
            -- A thin obstacle can lie entirely between two samples. Project it
            -- onto the nearest strip so coarse sampling still reserves room.
            local mid = (polygon.low + polygon.high) / 2
            local narrow = polygon.high - polygon.low < extent / count
            local nearby = math.abs(mid - y) <= extent / (2 * count)
            addCrossings(polygon, narrow and nearby and mid or y, hits, j)
        end
        table.sort(hits, byPosition)
        local inside, active, blocked, first = false, {}, 0, nil
        for _, hit in ipairs(hits) do
            if hit.island then
                active[hit.island] = not active[hit.island]
                blocked = blocked + (active[hit.island] and 1 or -1)
            else
                inside = not inside
            end
            if inside and blocked == 0 then
                first = hit
            elseif first then
                if hit.x - first.x >= width then
                    spans[#spans + 1] = {a = first, b = hit, margin = math.min(y - field.low, field.high - y)}
                end
                first = nil
            end
        end
    end
    return spans, extent
end

-- Like FieldworkCourseHelper.adjustLengthAtEnd, advance a half swath on
-- slanted boundaries to cover the outside tip. For on-field turns allow for
-- the rig sweeping sideways towards the nearer edge on the way to the next row.
local function endpoint(hit, depth, rig, swing)
    if hit.island then
        -- The island bypass consumes space, but adding outer headlands cannot
        -- enlarge it. Reserve the island pass separately from the outer ones.
        return rig.islandMargin, 0
    end
    local incidence = math.max(math.sin(math.rad(15)), hit.sin)
    local advance = rig.width / 2 * hit.cos
    local required = rig.depth * incidence + advance + swing * hit.cos
    return (depth - advance) / incidence, required
end

local function centerRoom(spans, depth, rig, swing, reserve)
    local longest, needed = 0, 0
    for _, span in ipairs(spans) do
        if span.margin >= depth then
            local left, leftDepth = endpoint(span.a, depth, rig, swing)
            local right, rightDepth = endpoint(span.b, depth, rig, swing)
            local remaining = span.b.x - span.a.x - left - right
            if remaining >= reserve then
                longest = math.max(longest, remaining)
                needed = math.max(needed, leftDepth, rightDepth)
            end
        end
    end
    return longest, needed
end

---@param context CourseGenerator.FieldworkContext
---@param rig table measurements from CpHeadlandPlanner.measure
---@param boundary Polygon|nil cleaned boundary with the field margin applied
---@return number passes
---@return table diagnostics
function HeadlandCount.estimate(context, rig, boundary)
    local result = {limited = true, depth = 0, requiredDepth = 0, centerLength = 0, centerWidth = 0}
    local field = context and context.field
    boundary = boundary or (field and field.getBoundary and field:getBoundary())
    if not context or not validPolygon(boundary) then return 0, result end
    rig = rig or {}
    local width = finite(rig.width) and rig.width or context.workingWidth
    if not finite(width) or width <= 0 then return 0, result end
    local overlap = finite(rig.overlap) and rig.overlap or context.overlap
    local model = {width = width, overlap = finite(overlap) and math.max(0, math.min(0.25, overlap)) or 0}
    local maxCount = finite(rig.maxCount) and math.min(40, math.floor(rig.maxCount)) or 40
    local fallback = finite(rig.count) and math.min(maxCount, math.max(1, math.floor(rig.count))) or 1
    model.depth = finite(rig.depth) and rig.depth > 0 and rig.depth or CpHeadlandPlanner.depthForPasses(model, fallback)
    local islandPasses = finite(context.nIslandHeadlands) and math.max(1, context.nIslandHeadlands) or 1
    model.islandMargin = CpHeadlandPlanner.depthForPasses(model, islandPasses) - width / 2
    local radius = math.max(finite(rig.radius) and rig.radius or 0, finite(rig.requiredRadius) and rig.requiredRadius or 0)
    local tow = finite(rig.towLength) and math.max(0, rig.towLength) or 0
    local cutIn = math.sqrt(radius * radius + tow * tow) - radius
    local swing = rig.stayOnField and (radius + cutIn) or math.min(cutIn, width / 2)
    local islands = {}
    if context.bypassIslands and field and field.getIslands then
        for _, island in ipairs(field:getIslands() or {}) do
            local hole = island.getBoundary and island:getBoundary() or island.boundary
            if validPolygon(hole) then islands[#islands + 1] = hole end
        end
    end
    result.angle = rowDirection(context, boundary, width)
    local rows, across = sampleSpans(boundary, islands, result.angle, width)
    local cuts, along = sampleSpans(boundary, islands, result.angle + math.pi / 2, width)

    -- Only evaluate numbers against the cached spans. No offset polygons,
    -- pathfinding, field queries or trial course generation in this loop.
    local reserve = math.max(width, finite(rig.rigLength) and rig.rigLength / 2 or 0)
    local selected = 0
    for n = 1, maxCount do
        local depth = CpHeadlandPlanner.depthForPasses(model, n)
        if across < 2 * depth + width or along < 2 * depth + reserve then break end
        local length, required = centerRoom(rows, depth, model, swing, reserve)
        local breadth = centerRoom(cuts, depth, model, 0, width)
        if length == 0 or breadth == 0 then break end
        selected = n
        result.centerLength, result.centerWidth = length, breadth
        result.depth, result.requiredDepth = depth, required
        if depth + 1e-6 >= required then
            result.limited = false
            break
        end
    end
    -- In narrow fields retain the largest usable band instead of sacrificing
    -- the center. The actual offset and corner checks still have the final say.
    return selected, result
end
