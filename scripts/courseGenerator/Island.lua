local Island = CpObject()

---@class CourseGenerator.Island
CourseGenerator.Island = Island

-- grid spacing used for island detection. Consequently, this will be the grid spacing
-- of the island points.
Island.gridSpacing = 1
Island.logger = Logger('Island')

function Island:init(id, perimeterPoints)
    self.boundary = Polygon()
    self.id = id
    self.logger = Logger('Island ' .. self.id)
    self.headlands = {}
    self.circled = false
    self:createFromPerimeterPoints(perimeterPoints)
end

---@param id number
---@param boundary Polygon
---@return CourseGenerator.Island
function Island.createFromBoundary(id, boundary)
    local island = CourseGenerator.Island(id, {})
    island.boundary = boundary
    -- Giants polygons are usually just the corner vertices, our generator likes many vertices...
    island.boundary:splitEdges(CourseGenerator.cMaxEdgeLength)
    return island
end

function Island:getId()
    return self.id
end

function Island:__tostring()
    return self:getId()
end

------------------------------------------------------------------------------------------------------------------------
-- Functions to create an island as a polygon from a bunch of points (raster -> vector)
------------------------------------------------------------------------------------------------------------------------
local function getNumberOfIslandNeighbors(point, islandPoints, gridSpacing)
    local nNeighbors = 0
    -- the worst case, considering that our grid isn't really a grid as points can be offset between rows,
    -- so worst case is when the neighbor in the next row is offset by half grid spacing, plus 5% reserve
    local worstCase = 1.05 * (1.5 * gridSpacing * 1.5 * gridSpacing) + (gridSpacing * gridSpacing)
    for _, v in ipairs(islandPoints) do
        local dSquare = Vector.getDistanceSquared(point, v)
        -- > 0 to ignore own point
        if dSquare > 0 and dSquare < worstCase then
            nNeighbors = nNeighbors + 1
        end
    end
    return nNeighbors
end

local function findPointWithinDistance(point, otherPoints, d)
    for i, other in ipairs(otherPoints) do
        if (point - other):length() < d then
            return i, other
        end
    end
    return nil, nil
end

---@param islandPoints [{x, y}]
function Island.getIslandPerimeterPoints(islandPoints)
    local perimeterPoints = {}
    for _, v in ipairs(islandPoints) do
        -- a vertex on the perimeter has at least two non-island neighbors (out of the possible
        -- 8 neighbors at most 6 can be island vertices).
        local neighbors = getNumberOfIslandNeighbors(v, islandPoints, Island.gridSpacing)
        if neighbors <= 6 then
            table.insert(perimeterPoints, v)
            CourseGenerator.addDebugPoint(v, tostring(neighbors))
        end
    end
    return perimeterPoints
end

-- Accepts a list of perimeter points (vectors) and creates an island
-- polygon. The list may define multiple islands, in that
-- case, it creates one island, removing the vertices used 
-- for that island from perimeterPoints and returns the
-- remaining vertices.
---@param perimeterPoints Vector[]
function Island:createFromPerimeterPoints(perimeterPoints)
    if #perimeterPoints < 1 then
        return perimeterPoints
    end
    local currentPoint = perimeterPoints[1]
    self.boundary:append(currentPoint)
    table.remove(perimeterPoints, 1)
    local ix, otherPoint
    otherPoint = currentPoint
    while otherPoint do
        -- find the next vertex, try closest first. 3.01 so it is guaranteed to be closer than 3 * gridSpacing
        for _, d in ipairs({ self.gridSpacing * 1.01, 1.5 * self.gridSpacing, 2.3 * self.gridSpacing, 3.01 * self.gridSpacing }) do
            ix, otherPoint = findPointWithinDistance(currentPoint, perimeterPoints, d)
            if ix then
                self.boundary:append(otherPoint)
                table.remove(perimeterPoints, ix)
                -- next vertex found, continue from that vertex
                currentPoint = otherPoint
                break
            end
        end
    end
    self.boundary:calculateProperties()
    self.boundary:ensureMinimumEdgeLength(2)
    self.logger:debug("created with %d vertices, area %.0f", self.id, #self.boundary, self.boundary:getArea())
end

---@return Polygon
function Island:getBoundary()
    return self.boundary
end

--- Generate headlands around the island. May generate less than what the context requests if the island headland
--- would go outside the field boundary
---@param context CourseGenerator.FieldworkContext
---@param mustNotCross Polygon outermost headland of field or field boundary: island headlands must not cross this
--- otherwise the island headland will be out of the field
function Island:generateHeadlands(context, mustNotCross)
    self.context = context
    self.logger:debug('generating %d headland(s)', self.context.nIslandHeadlands, self.context.turningRadius)
    local headlands = {}
    self.boundary = CourseGenerator.FieldworkCourseHelper.createUsableBoundary(self.boundary, self.context.islandHeadlandClockwise)
    -- innermost headland is offset from the island by half width
    headlands[1] = CourseGenerator.IslandHeadland(self, self.boundary, self.context.islandHeadlandClockwise, 1,
            self.context:getHeadlandWorkingWidth() / 2)
    for i = 2, self.context.nIslandHeadlands do
        if not headlands[i - 1]:isValid() then
            self.logger:warning('headland %d is invalid, removing', i - 1)
            headlands[i - 1] = nil
            break
        end
        headlands[i] = CourseGenerator.IslandHeadland(self, headlands[i - 1]:getPolygon(), self.context.islandHeadlandClockwise,
                i, self.context:getHeadlandWorkingWidth() * (1 - self.context:getHeadlandOverlap()))
    end
    if headlands[1]:getPolygon():intersects(mustNotCross) then
        self.logger:error('First headland intersects field boundary!')
    end
    self.headlands = {headlands[1]}
    local i = 2
    -- make sure no headlands are outside of the field
    while i <= #headlands and not headlands[i]:getPolygon():intersects(mustNotCross) do
        table.insert(self.headlands, headlands[i])
        i = i + 1
    end
    if #self.headlands < self.context.nIslandHeadlands then
        self.logger:warning('Only %d headlands of %d could be generated as the rest would intersect the field boundary',
                #self.headlands, self.context.nIslandHeadlands)
    end
    self.bypassPolygon = nil
    self.bypassWidenedForTow = false
    self.smallIslandCanCircle = true
    local inner = self.headlands[1]
    if inner and inner:isValid() then
        local innerPoly = inner:getPolygon()
        local innerArea = math.max(0, innerPoly:getArea() or 0)
        local rWork = math.sqrt(innerArea / math.pi)
        local rBoundary = math.sqrt(math.max(0, self.boundary:getArea() or 0) / math.pi)
        local halfWidth = self.context:getHeadlandWorkingWidth() / 2
        local rImpl = math.max(rWork, rBoundary + halfWidth)
        local towLength = math.max(0, self.context.towLength or
                (self.context.cornerPolicy and self.context.cornerPolicy.towLength) or
                (self.context.countRig and self.context.countRig.towLength) or 0)
        local axleLength = math.max(0, self.context.axleLength or 0)
        local hitchLength = math.max(0, self.context.hitchLength or 0)
        -- Two-body hitch kinematics: hitch behind tractor swings outward (R_hitch = sqrt(R^2 + h^2))
        -- while trailer axle cuts inward (R_imp = sqrt(R_hitch^2 - a^2)), so the true effective
        -- off-tracking arm is sqrt(max(0, a^2 - h^2)). Fallback 0.80 * towLength matches real rigs.
        local effTow = 0
        if towLength > 0 then
            if axleLength > 0 then
                effTow = math.sqrt(math.max(0, axleLength * axleLength - hitchLength * hitchLength))
            else
                effTow = towLength * 0.80
            end
        end
        local turnRadius = math.max(0, self.context.turningRadius or 0)
        local clockwise = self.context.islandHeadlandClockwise
        local turnSign = clockwise and -1 or 1
        local fieldBoundary = self.context.field and self.context.field:getBoundary()
        local avoid = (mustNotCross and not innerPoly:intersects(mustNotCross)) and mustNotCross or fieldBoundary

        -- Classify island shape via PCA oriented bounding box on uniform boundary samples
        -- and innerPoly circularity, immune to 1 m grid quantization corners.
        local samples = {}
        local nb = #self.boundary
        for idx = 1, nb do
            local a, b = self.boundary[idx], self.boundary[idx % nb + 1]
            local d = (b - a):length()
            local steps = math.max(1, math.ceil(d / 0.5))
            for k = 0, steps - 1 do
                local f = k / steps
                samples[#samples + 1] = {x = a.x + (b.x - a.x) * f, y = a.y + (b.y - a.y) * f}
            end
        end
        local cx, cy = 0, 0
        for _, p in ipairs(samples) do cx, cy = cx + p.x, cy + p.y end
        if #samples > 0 then cx, cy = cx / #samples, cy / #samples end
        local cxx, cxy, cyy = 0, 0, 0
        for _, p in ipairs(samples) do
            local dx, dy = p.x - cx, p.y - cy
            cxx, cxy, cyy = cxx + dx * dx, cxy + dx * dy, cyy + dy * dy
        end
        local theta = 0.5 * math.atan2(2 * cxy, cxx - cyy)
        local ux, uy = math.cos(theta), math.sin(theta)
        local vx, vy = -uy, ux
        local minU, maxU, minV, maxV = math.huge, -math.huge, math.huge, -math.huge
        for _, p in ipairs(self.boundary) do
            local dx, dy = p.x - cx, p.y - cy
            local pu, pv = dx * ux + dy * uy, dx * vx + dy * vy
            if pu < minU then minU = pu end
            if pu > maxU then maxU = pu end
            if pv < minV then minV = pv end
            if pv > maxV then maxV = pv end
        end
        local spanU, spanV = maxU - minU, maxV - minV
        local aspectRatio = math.max(spanU, spanV) / math.max(0.1, math.min(spanU, spanV))
        local midU, midV = 0.5 * (minU + maxU), 0.5 * (minV + maxV)
        local ocx, ocy = cx + midU * ux + midV * vx, cy + midU * uy + midV * vy
        local rMaxBound = 0
        for _, p in ipairs(self.boundary) do
            local d = math.sqrt((p.x - ocx) ^ 2 + (p.y - ocy) ^ 2)
            if d > rMaxBound then rMaxBound = d end
        end
        local innerPerim = innerPoly:getLength()
        local circularity = innerPerim > 1e-4 and (4 * math.pi * innerArea / (innerPerim * innerPerim)) or 0
        local isCompact = aspectRatio <= 1.75 and circularity >= 0.60

        local function buildCirclePolygon(centerX, centerY, radius, cw)
            local nPts = math.max(16, math.min(64, math.ceil(2 * math.pi * radius / 2.2)))
            local pts = {}
            local stepSign = cw and -1 or 1
            for k = 0, nPts - 1 do
                local ang = stepSign * (2 * math.pi * k / nPts)
                pts[#pts + 1] = Vertex(centerX + radius * math.cos(ang), centerY + radius * math.sin(ang))
            end
            local poly = Polygon(pts)
            poly:calculateProperties()
            return poly
        end

        if isCompact and rWork > 0.1 then
            local rOff = effTow > 0 and math.sqrt(rImpl * rImpl + effTow * effTow) or rImpl
            local safeRadius = math.max(turnRadius, rMaxBound + math.min(1.5, halfWidth), rOff)
            local extraOffset = math.max(0, safeRadius - rWork)
            local trulyRound = aspectRatio <= 1.45 and circularity >= 0.72
            local minExtra = effTow > 0 and 0.05 or 0.25
            if extraOffset > minExtra or (trulyRound and rWork < turnRadius + 1.0 and safeRadius >= rWork) then
                local placed = false
                local offsetVec = CourseGenerator.FieldworkCourseHelper.getOffsetVectorForHeadland(clockwise, true)
                for _, frac in ipairs({1.0, 0.85, 0.70, 0.50, 0.25}) do
                    local targetR = rWork + extraOffset * frac
                    local candidate
                    if trulyRound then
                        candidate = buildCirclePolygon(ocx, ocy, targetR, clockwise)
                    else
                        candidate = CourseGenerator.Offset.generate(innerPoly:clone(), offsetVec, extraOffset * frac)
                        if candidate and #candidate >= 3 then
                            candidate:calculateProperties()
                            local candR = math.sqrt(math.max(0, candidate:getArea() or 0) / math.pi)
                            if candR < targetR - 0.25 then
                                local topUp = CourseGenerator.Offset.generate(candidate, offsetVec, (targetR - candR) * 0.85)
                                if topUp and #topUp >= 3 then candidate = topUp end
                            end
                            CourseGenerator.SplineHelper.smooth(candidate, 1, 1, #candidate)
                            candidate:ensureMaximumEdgeLength(CourseGenerator.cMaxEdgeLength)
                            candidate:calculateProperties()
                        end
                    end
                    if candidate and #candidate >= 3 then
                        local finalR = math.sqrt(math.max(0, candidate:getArea() or 0) / math.pi)
                        local crossesAvoid = avoid and candidate:intersects(avoid)
                        local crossesField = fieldBoundary and fieldBoundary ~= avoid and candidate:intersects(fieldBoundary)
                        local crossesIsland = self.boundary and candidate:intersects(self.boundary)
                        if not crossesAvoid and not crossesField and not crossesIsland and
                                (candidate:getArea() or 0) >= innerArea * 0.98 and
                                (candidate:isClockwise() == nil or candidate:isClockwise() == clockwise) then
                            self.bypassPolygon = candidate
                            self.bypassWidenedForTow = (towLength > 0)
                            if trulyRound then
                                candidate.circleCenter = {x = ocx, y = ocy}
                                candidate.circleRadius = targetR
                            end
                            candidate.widenedForTow = self.bypassWidenedForTow
                            if self.bypassWidenedForTow then
                                candidate:setAttribute(nil, CourseGenerator.WaypointAttributes.setIslandBypassWidened, turnSign)
                            end
                            self.smallIslandCanCircle = finalR >= math.min(safeRadius, turnRadius) - 0.6
                            placed = true
                            self.logger:debug('Widened compact island bypass (%s, aspect %.2f, circ %.2f): rWork %.1f -> safe %.1f (actual %.1f, circle %s)',
                                    trulyRound and 'circle' or 'offset', aspectRatio, circularity, rWork, safeRadius, finalR, tostring(self.smallIslandCanCircle))
                            break
                        end
                    end
                end
                if not placed then
                    self.smallIslandCanCircle = (rWork >= turnRadius * 0.95) and (effTow <= 0 or rOff <= rWork + 1.5)
                end
            else
                if trulyRound then
                    -- Even when no widening is needed (e.g. large round island with mounted tool),
                    -- attach circle metadata so entry/exit tangent fillets stay silky smooth.
                    innerPoly.circleCenter = {x = ocx, y = ocy}
                    innerPoly.circleRadius = rWork
                end
                self.smallIslandCanCircle = (rWork >= turnRadius * 0.95)
            end
        elseif rWork > 0.1 then
            -- Elongated / irregular island (aspectRatio > 1.75 or circularity < 0.60):
            -- Wide curvature window >= max(halfWidth, 5 m) + 2-pass smoothing keeps
            -- straight sides strictly on W/2 while flaring curved ends smoothly.
            local work = innerPoly:clone()
            work:splitEdges(2.5)
            work:calculateProperties()
            local n = #work
            local maxDelta = 0
            local rawDelta = {}
            if n >= 3 then
                local perim = work:getLength()
                local halfWin = math.min(perim * 0.35, math.max(halfWidth, 5.0))
                local cwSign = clockwise and -1 or 1
                local maxCurvRadius = math.max(2.5 * turnRadius, 3.0 * effTow, 12)
                for idx = 1, n do
                    local turnSum, dB, dF = 0, 0, 0
                    local function addVert(vIdx, weight)
                        local convex = work:at(vIdx).dA * cwSign
                        if convex > 0 then turnSum = turnSum + convex * weight end
                    end
                    addVert(idx, 1.0)
                    local kB = idx
                    while dB < halfWin and kB > idx - math.floor(n / 2) do
                        local eLen = work:at(kB - 1):getExitEdge():getLength()
                        if dB + eLen > halfWin * 1.15 and dB > 0 then break end
                        if kB < idx then addVert(kB, 0.5) end
                        dB = dB + eLen
                        kB = kB - 1
                        addVert(kB, 0.5)
                    end
                    local kF = idx
                    while dF < halfWin and kF < idx + math.floor(n / 2) do
                        local eLen = work:at(kF):getExitEdge():getLength()
                        if dF + eLen > halfWin * 1.15 and dF > 0 then break end
                        if kF > idx then addVert(kF, 0.5) end
                        dF = dF + eLen
                        kF = kF + 1
                        addVert(kF, 0.5)
                    end
                    local arcLen = dB + dF
                    local delta = 0
                    if arcLen > 0.5 and turnSum >= math.rad(12) then
                        local rLocal = arcLen / turnSum
                        if rLocal <= maxCurvRadius then
                            local rOff = effTow > 0 and math.sqrt(rLocal * rLocal + effTow * effTow) or rLocal
                            local rNeed = math.max(turnRadius, rOff)
                            delta = math.max(0, rNeed - rLocal)
                        end
                    end
                    rawDelta[idx] = delta
                    if delta > maxDelta then maxDelta = delta end
                end
            end
            if maxDelta > 0.25 and n >= 3 then
                local pass1, smoothDelta = {}, {}
                for idx = 1, n do
                    local sum, wsum = 0, 0
                    for k = -2, 2 do
                        local w = 3 - math.abs(k)
                        sum = sum + rawDelta[((idx - 1 + k) % n) + 1] * w
                        wsum = wsum + w
                    end
                    pass1[idx] = sum / wsum
                end
                for idx = 1, n do
                    local sum, wsum = 0, 0
                    for k = -2, 2 do
                        local w = 3 - math.abs(k)
                        sum = sum + pass1[((idx - 1 + k) % n) + 1] * w
                        wsum = wsum + w
                    end
                    smoothDelta[idx] = sum / wsum
                end
                local placed = false
                local normSign = clockwise and 1 or -1
                for _, frac in ipairs({1.0, 0.75, 0.5, 0.25}) do
                    local pts = {}
                    for idx = 1, n do
                        local v = work:at(idx)
                        local h1 = v:getEntryEdge():getHeading()
                        local h2 = v:getExitEdge():getHeading()
                        local nx = normSign * (-math.sin(h1) - math.sin(h2))
                        local ny = normSign * (math.cos(h1) + math.cos(h2))
                        local len = math.sqrt(nx * nx + ny * ny)
                        if len > 1e-6 then
                            nx, ny = nx / len, ny / len
                        else
                            nx, ny = normSign * (-math.sin(h1)), normSign * math.cos(h1)
                        end
                        local d = smoothDelta[idx] * frac
                        pts[idx] = Vertex(v.x + nx * d, v.y + ny * d)
                    end
                    local candidate = Polygon(pts)
                    candidate:calculateProperties()
                    candidate:removeSelfIntersections()
                    CourseGenerator.SplineHelper.smooth(candidate, 1, 1, #candidate)
                    candidate:ensureMinimumEdgeLength(CourseGenerator.cMinEdgeLength)
                    candidate:ensureMaximumEdgeLength(CourseGenerator.cMaxEdgeLength)
                    candidate:calculateProperties()
                    local crossesAvoid = avoid and candidate:intersects(avoid)
                    local crossesField = fieldBoundary and fieldBoundary ~= avoid and candidate:intersects(fieldBoundary)
                    local crossesIsland = self.boundary and candidate:intersects(self.boundary)
                    if #candidate >= 3 and not crossesAvoid and not crossesField and not crossesIsland and
                            (candidate:getArea() or 0) > innerArea and
                            (candidate:isClockwise() == nil or candidate:isClockwise() == clockwise) then
                        self.bypassPolygon = candidate
                        self.bypassWidenedForTow = (towLength > 0)
                        candidate.widenedForTow = self.bypassWidenedForTow
                        if self.bypassWidenedForTow then
                            candidate:setAttribute(nil, CourseGenerator.WaypointAttributes.setIslandBypassWidened, turnSign)
                        end
                        self.smallIslandCanCircle = true
                        placed = true
                        self.logger:debug('Widened elongated island bypass (aspect %.2f, maxDelta %.1f m, frac %.2f, circle true)',
                                aspectRatio, maxDelta, frac)
                        break
                    end
                end
                if not placed then
                    self.smallIslandCanCircle = (rWork >= turnRadius * 0.95)
                end
            else
                self.smallIslandCanCircle = (rWork >= turnRadius * 0.95)
            end
        end
    end
end

function Island:getSmallIslandBypassPolygon()
    return self.bypassPolygon or (self.headlands[1] and self.headlands[1]:getPolygon())
end

function Island:canCircleSmallIsland()
    return self.smallIslandCanCircle ~= false
end

function Island:getHeadlands()
    return self.headlands
end

function Island:getOutermostHeadland()
    return self.headlands[#self.headlands]
end

function Island:getBestHeadlandToBypass()
    return self.headlands[math.min(2, #self.headlands)]
end

function Island:getInnermostHeadland()
    return self.headlands[1]
end

--- Is this island too big to just bypass? If so, we can't just drive
--- around it, we actually have to end and turn the up/down rows
function Island:isTooBigToBypass(width)
    if self.headlands[1] and self.headlands[1]:isValid() then
        local area = self.headlands[1]:getPolygon():getArea() and self.headlands[1]:getPolygon():getArea() or 0
        local isTooBig = area > CourseGenerator.maxRowsToBypassIsland * width * CourseGenerator.maxRowsToBypassIsland * width
        self.logger:debug("isTooBigToBypass = %s (area = %.0f, width = %.1f", tostring(isTooBig), area, width)
        return isTooBig
    else
        return false
    end
end

--------------------------------------------------------------------------------------------------------- ---------------
-- Find islands in the game.
------------------------------------------------------------------------------------------------------------------------
function Island.findIslands(field)
    -- the idea here is to generate a simple up/down course without headland with 1 m working width
    -- to end up with a 1x1 grid of nodes covering the islands of the field.
    Island.logger:debug('Generating grid for field with grid spacing %.1f', Island.gridSpacing)
    local context = CourseGenerator.FieldworkContext(field, Island.gridSpacing, 5, 0)
    context:setAutoRowAngle(false):setRowAngle(0):setRowWaypointDistance(Island.gridSpacing)
    context:_setGenerateBlocksOnly():setSharpenCorners(false)
    local boundary = CourseGenerator.FieldworkCourseHelper.createUsableBoundary(context.field:getBoundary(), context.headlandClockwise)
    local center = CourseGenerator.Center(context, boundary, nil, context.startLocation, {}, true)

    center:generate()
    local islandVertices = {}
    for _, b in ipairs(center:getBlocks()) do
        for _, r in ipairs(b:getUnsequencedRows()) do
            r:splitEdges(Island.gridSpacing)
            for _, v in ipairs(r) do
                local isOnField, _ = FSDensityMapUtil.getFieldDataAtWorldPosition(v.x, 0, -v.y)
                if not isOnField then
                    -- add a vertex only if it is far enough from the field boundary
                    -- to filter false positives around the field boundary
                    local _, d, _ = field:getBoundary():findClosestVertexToPoint(v)
                    -- TODO: should calculate the closest distance to polygon edge, not
                    -- the vertices. This may miss an island close enough to the field boundary
                    if d > 8 * Island.gridSpacing then
                        table.insert(islandVertices, v)
                    end
                end
            end
        end
    end
    Island.logger:debug('    Found %d island vertices', #islandVertices)
    return islandVertices
end