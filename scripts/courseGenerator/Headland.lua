local Headland = CpObject()

--- Headlands around the field will always have a boundary ID starting with 'F' (for field)
Headland.boundaryIdPrefix = 'F'

--- Create a headland from a base polygon. The headland is a new polygon, offset by width, that is, inside
--- of the base polygon.
---
--- This is for headlands around a field boundary. For headlands around and island, use IslandHeadland()
---
---@param basePolygon Polygon
---@param clockwise boolean the direction of the headland. We want this explicitly stated and not derived from
--- basePolygon as on fields with odd shapes (complex polygons) headlands may intersect themselves making
--- a clear definition of clockwise/counterclockwise impossible. This is the required direction for all headlands.
---@param passNumber number of the headland pass, the outermost is 1
---@param width number
---@param outward boolean if true, the generated headland will be outside of the basePolygon, inside otherwise
---@param mustNotCross|nil Polygon the headland must not cross this polygon, if it does, it is invalid. This is usually
--- the outermost headland around the field, as when anything crosses that, it'll be at least partly outside of the field.
function Headland:init(basePolygon, clockwise, passNumber, width, outward, mustNotCross)
    self.logger = Logger('Headland ' .. passNumber or '', nil, CpDebug.DBG_COURSES)
    self.clockwise = clockwise
    self.passNumber = passNumber
    self.offsetVector = CourseGenerator.FieldworkCourseHelper.getOffsetVectorForHeadland(clockwise, outward)
    if width == 0 then
        self.logger:debug('cloning base polygon as width 0, base clockwise %s, desired clockwise %s',
                basePolygon:isClockwise(), self.clockwise)
        self.polygon = basePolygon:clone()
    else
        self.logger:debug('start generating, base clockwise %s, desired clockwise %s, width %.1f, outward: %s',
                basePolygon:isClockwise(), self.clockwise, width, outward)
        self.polygon = CourseGenerator.Offset.generate(basePolygon:clone(), self.offsetVector, width)
    end
    if self.polygon then
        self.polygon:calculateProperties()
        self.polygon:ensureMaximumEdgeLength(CourseGenerator.cMaxEdgeLength)
        self.polygon:calculateProperties()
        if mustNotCross and self.polygon:intersects(mustNotCross) then
            self.polygon = nil
            self.logger:warning('would intersect outermost headland, discarding.')
        else
            -- TODO: when removing loops, we may end up not covering the entire field on complex polygons
            -- consider making the headland invalid if it has loops, instead of removing them
            self.logger:debug('polygon with %d vertices generated, area %.1f, cw %s, desired cw %s',
                    #self.polygon, self.polygon:getArea(), self.polygon:isClockwise(), clockwise)
            if #self.polygon < 3 then
                self.logger:warning('invalid headland, polygon too small (%d vertices)', #self.polygon)
                self.polygon = nil
            elseif self.polygon:isClockwise() ~= nil and self.polygon:isClockwise() ~= clockwise and clockwise ~= nil then
                self.polygon = nil
                self.logger:warning('no room left for this headland')
            end
        end
    else
        self.logger:error('could not generate headland')
    end
end

---@return boolean true if this headland is around an island (and not around the field boundary)
function Headland:isIslandHeadland()
    return false
end

---@return boolean true if this headland was requested to be created clockwise (the actual polygon
--- may be undetermined if it has loops0
function Headland:getRequestedClockwise()
    return self.clockwise
end

---@return Polyline Headland vertices with waypoint attributes
function Headland:getPath()
    -- make sure all attributes are set correctly
    self.polygon:setAttribute(nil, CourseGenerator.WaypointAttributes.setHeadlandPassNumber, self.passNumber)
    self.polygon:setAttribute(nil, CourseGenerator.WaypointAttributes.setBoundaryId, self:getBoundaryId())
    -- mark corners as headland turns
    for _, v in ipairs(self.polygon) do
        if v.isCorner then
            v:getAttributes():setHeadlandTurn(true)
        end
    end
    return self.polygon
end

---@return number which headland is it? 1 is the outermost.
function Headland:getPassNumber()
    return self.passNumber
end

--- Manual mode and island headlands keep their original radius treatment.
function Headland:roundCorners(minimumRadius)
    self.logger:debug('round corners to radius %.1f', minimumRadius)
    self.polygon:ensureMinimumRadius(minimumRadius, false)
    self.polygon:calculateProperties()
end

-- Test the whole straight leg, not just the endpoint. A notch in the field can
-- cut across a maneuver even when both ends of it are inside the boundary.
local function hasRoomForLeg(field, apex, delta)
    local leg = CourseGenerator.LineSegment.fromVectors(apex, apex + delta)
    for _, edge in field:edges() do
        if leg:intersects(edge) then return false end
    end
    return true
end

-- The sliders lie on the two tangents a rounded turn would join. Test the
-- actual bend between them rather than just the angle at one sampled point.
local function backingCorner(entry, exit, clockwise, radius, policy, boundary, avoidObstacle)
    if not policy.canReverse then return end
    local change = CpMathUtil.getDeltaAngle(entry:getHeading(), exit:getHeading())
    local angle = math.abs(change)
    -- A concave kink, a gentle bend or a hairpin isn't a backing corner.
    -- TurnContext treats direction changes of 150 degrees or more as row turns.
    if (change < 0) ~= clockwise or angle < math.rad(30) or angle >= math.rad(150) then return end
    local s, t = entry:calculateIntersectionParameters(exit)
    if not s or s >= 0 or t <= 0 then return end
    local apex = entry:getBase() + t * entry.slope

    -- On the bisector, a tangent arc misses the apex by r * (sec(angle/2) - 1).
    -- Account for the setback of the actual pass from this theoretical apex.
    local setback = math.huge
    for ix = entry.ix + 1, exit.ix do
        setback = math.min(setback, (entry:vertex(ix) - apex):length())
    end
    local towLength, width = policy.towLength, policy.width
    local halfCos = math.cos(angle / 2)
    local arcCut = math.max(0, radius * (1 / halfCos - 1) - setback)
    -- Bound the steady-state axle cut-in by the tractor's lateral travel.
    local offTrack = radius - math.sqrt(math.max(0, radius * radius - towLength * towLength))
    local cutIn = math.min(offTrack, radius * (1 - math.cos(angle)))
    local reach = width / 2 * halfCos
    if not avoidObstacle and not policy.preferSharp and arcCut + cutIn <= reach then return end

    -- Don't extend an acute tip through a previous pass. Check room along the
    -- field for the backing leg and for pulling the tool straight after the arc.
    local field = policy.fieldBoundary or boundary
    local tangent = math.max(radius, policy.requiredRadius or radius) * math.tan(angle / 2)
    if not boundary:isVectorInside(apex) then return end
    -- A full rig preview can distinguish a raised overhang from a work
    -- area and follow the selected boundary mode. Without it stay inside.
    local check = policy.checkBends and policy.routeCheck
    -- When a body sweep is available it already contains the rear
    -- overhang. Only the centerline-only fallback needs that extra room.
    local reverse = check and tangent or tangent + 2 * towLength + 5
    if (not check or check.turnBudget <= 0) and
            (not hasRoomForLeg(field, apex, -reverse * entry.slope) or
             not hasRoomForLeg(field, apex, (tangent + 2 * towLength + 3) * exit.slope)) then return end

    -- Keep collinear samples on both sides. TurnContext uses the heading
    -- before the turn start and averages the two outgoing headings.
    local approach, departure = entry:vertex() - apex, exit:vertex(exit.ix + 1) - apex
    if math.min(approach:length(), departure:length()) < 2 * CourseGenerator.cMinEdgeLength then return end
    local vertices = {}
    local n = math.max(2, math.ceil(approach:length() / CourseGenerator.cMaxEdgeLength))
    for i = n - 1, 1, -1 do
        table.insert(vertices, Vertex.fromVector(apex + (i / n) * approach))
    end
    local corner = Vertex.fromVector(apex)
    corner.isCorner = true
    table.insert(vertices, corner)
    n = math.max(2, math.ceil(departure:length() / CourseGenerator.cMaxEdgeLength))
    for i = 1, n - 1 do
        table.insert(vertices, Vertex.fromVector(apex + (i / n) * departure))
    end
    return vertices, apex
end

-- A radius-constrained Dubins arc can have very little error at *each*
-- vertex. Collect the entire change of direction before judging coverage.
-- Keep vertex references, as inserting an earlier corner renumbers the ring.
local function bends(polygon, rig)
    local marks, result = {}, {}
    local scale = math.max(rig.requiredRadius, rig.towLength, rig.width)
    local join = math.max(CourseGenerator.cMinEdgeLength, math.min(CourseGenerator.cMaxEdgeLength, scale/2))
    local maxRelevantRadius = math.max(6 * rig.requiredRadius, 6 * rig.towLength, 80)
    local distance = 0
    for _, v in ipairs(polygon) do
        local edgeLen = v:getExitEdge():getLength()
        local absA = math.abs(v.dA)
        local localR = absA > 1e-6 and (0.5 * (v:getEntryEdge():getLength() + edgeLen) / absA) or math.huge
        if v.isCorner or (absA * scale > 0.02 and localR <= maxRelevantRadius) then
            marks[#marks+1] = {vertex = v, d = distance}
        end
        distance = distance + edgeLen
    end
    if #marks == 0 then return result end
    -- Start immediately after a break, including for a curve across index 1.
    local function separate(i)
        local prev, curr = marks[i == 1 and #marks or i-1], marks[i]
        local gap = curr.d - prev.d + (i == 1 and distance or 0)
        return curr.vertex.isCorner or prev.vertex.isCorner or curr.vertex.dA * prev.vertex.dA < 0 or
                (gap > join and curr.vertex.ix ~= polygon:getRawIndex(prev.vertex.ix + 1))
    end
    local start = 1
    for i = 1, #marks do if separate(i) then start = i break end end
    local group
    for n = 0, #marks - 1 do
        local i = (start - 1 + n) % #marks + 1
        local v = marks[i].vertex
        if not v.isCorner then
            local curLen = group and (marks[i].d - group.startD + (marks[i].d < group.startD and distance or 0)) or 0
            local overSpan = group and (math.abs(group.angle + v.dA) > math.rad(135) or
                    (group.count or 0) >= 24 or curLen > 60)
            if not group or separate(i) or overSpan then
                group = {first = v, angle = 0, count = 0, startD = marks[i].d}
                result[#result+1] = group
            end
            group.last, group.angle, group.count = v, group.angle + v.dA, group.count + 1
        end
    end
    -- Check the largest bends first when the field exhausts the preview budget.
    table.sort(result, function(a,b)
        if math.abs(a.angle) == math.abs(b.angle) then return a.first.ix < b.first.ix end
        return math.abs(a.angle) > math.abs(b.angle)
    end)
    return result
end

-- Retain the actual approach and run-out. A synthetic straight extension
-- could hide another turn, island or an articulation still unwinding.
local function workPath(polygon, first, last, rig)
    local function extend(ix, step, need, heading)
        local d = 0
        local maxTurn = math.max(math.atan2(rig.width/2, need), math.rad(45))
        for _ = 1, math.min(#polygon - (last-first) - 1, 96) do
            local v = polygon:at(ix)
            local edge = step < 0 and v:getEntryEdge() or v:getExitEdge()
            if math.abs(v.dA) > math.rad(15) and d > 0 then return end
            if math.abs(CpMathUtil.getDeltaAngle(heading, edge:getHeading())) > maxTurn then return end
            ix = ix + step
            if polygon:at(ix).isCorner then return end
            d = d + edge:getLength()
            if d >= need then return ix end
        end
    end
    local from = extend(first, -1, math.max(rig.width, 2*rig.towLength, rig.requiredRadius),
            polygon:at(first):getEntryHeading())
    local to = extend(last, 1, math.max(rig.width, 1.5*rig.towLength, -rig.backMarker) + 2,
            polygon:at(last):getExitHeading())
    if not from or not to or to-from >= #polygon or to-from > 256 then return end
    local path = {first = first-from+1, last = last-from+1, targets = {}, minimumRadius = rig.requiredRadius}
    for i = from, to do
        local v = polygon:at(i)
        path[#path+1] = {x=v.x,z=-v.y,vertex=v}
    end
    return path
end

local function uncertain(polygon, first, last)
    for ix = first,last do
        local a = polygon:at(ix):getAttributes()
        a.cpPreviewOffset, a.cpPreviewUncertain = nil, true
    end
end

-- Offset ramps extend onto the approach and exit, sometimes across the
-- ring seam. A later tangent replacement can renumber or remove a point.
-- Use only intact runs and reject incompatible votes on a shared straight.
local function previewOffsets(polygon, previews)
    local votes, conflicts = {}, {}
    for _, path in ipairs(previews) do
        local start, intact = path[1].vertex.ix, true
        for i,p in ipairs(path) do
            if not rawequal(p.vertex,polygon:at(start+i-1)) then intact = false break end
        end
        for _,p in ipairs(path) do
            local a, proposed = p.vertex:getAttributes(), p.offset or 0
            if not intact or conflicts[a] or
                    (votes[a] and math.abs(votes[a]-proposed) > 0.0001) then
                conflicts[a] = true
                a.cpPreviewOffset, a.cpPreviewUncertain = nil, true
            else
                votes[a] = proposed
                if p.offset and math.abs(p.offset) > 1e-4 then a.cpPreviewOffset = proposed end
            end
        end
    end
end

-- The smoothed arc alone does not describe the original outer edge. Sample
-- both ends of each raw chord, including the outer corner miter wedge.
local function originalTargets(path, raw, bend, width)
    local root, tip = raw:findClosestVertexToPoint(bend.first), raw:findClosestVertexToPoint(bend.last)
    if not root or not tip then return false end
    local side = (bend.angle < 0 and 1 or -1) * (width/2 - math.min(0.15, width/4))
    local function addMiter(v, tIn, tOut)
        local turn = CpMathUtil.getDeltaAngle(tIn, tOut)
        if turn * bend.angle <= 0 or math.abs(turn) < math.rad(15) then return true end
        local miter = math.min(width, math.abs(side) * math.tan(math.min(math.rad(140), math.abs(turn)) / 2))
        local steps = math.max(1, math.ceil(miter))
        if #path.targets + 2 * steps > 192 then return false end
        local cIn, sIn = math.cos(tIn), math.sin(tIn)
        local cOut, sOut = math.cos(tOut), math.sin(tOut)
        for k = 1, steps do
            local d = miter * k / steps
            path.targets[#path.targets+1] = {x = v.x + d*cIn - side*sIn, z = -v.y - d*sIn - side*cIn}
            path.targets[#path.targets+1] = {x = v.x - d*cOut - side*sOut, z = -v.y + d*sOut - side*cOut}
        end
        return true
    end
    local span = (tip.ix - root.ix) % #raw
    if span == 0 or span > #raw / 2 then
        local tIn, tOut = root:getEntryHeading(), root:getExitHeading()
        for _, t in ipairs({tIn, tOut}) do
            path.targets[#path.targets+1] = {x = root.x - side*math.sin(t), z = -root.y - side*math.cos(t)}
        end
        return addMiter(root, tIn, tOut)
    end
    local last = root.ix + span
    for i = root.ix, last - 1 do
        local v = raw:at(i)
        local t, length = v:getExitHeading(), v:getExitEdge():getLength()
        local c, s = math.cos(t), math.sin(t)
        local count = math.max(1, math.ceil(length))
        if #path.targets + count + 1 > 192 then return false end
        for k = 0, count do
            local d = length*k/count
            path.targets[#path.targets+1] = {x = v.x + d*c - side*s, z = -v.y - d*s - side*c}
        end
        if i > root.ix then
            if not addMiter(v, v:getEntryHeading(), t) then return false end
        end
    end
    return true
end

local function count(counts, key)
    if key then counts[key] = (counts[key] or 0) + 1 end
end

-- A marker or mapped preview can request an ordinary protected turn.
-- Flag its new work legs as pending so the survey cannot paint them done.
local function markConditional(points, entry)
    entry:vertex():getAttributes().cpPreviewUncertain = true
    for _, p in ipairs(points) do
        local a = p:getAttributes()
        a.cpPreviewUncertain = true
        if p.isCorner then a.clearanceRisk = 1 end
    end
end

local function isBudgetReason(why)
    return type(why) == 'string' and why:find('budget', 1, true) ~= nil
end

local function chooseCorner(self, policy, outer, radius, first, last, avoidObstacle)
    if not policy.canReverse then return nil, 'reverse unavailable' end
    local polygon, check = self.polygon, policy.routeCheck
    local reason = 'no room for tangents'
    local bendCap = math.min(check.turnBudget, 600)
    local spent, stopRetries = 0, false
    local function attempt(a, b)
        if a > b or b-a+3 >= #polygon or polygon:at(a-1).isCorner or polygon:at(b+1).isCorner then return end
        local entry = CourseGenerator.Slider(polygon, a-1, 0)
        local exit = CourseGenerator.Slider(polygon, b, 0)
        -- With no coverage profile retain the original cut-in criterion.
        -- Missing data alone must never make backing preferable.
        local points, apex = backingCorner(entry, exit, self.clockwise, radius, policy, outer, avoidObstacle)
        if not points then return end
        -- The apex alone can be inside while one tangent crosses a notch,
        -- a previous pass, or another arm of this very contour.
        local start, finish = polygon:at(a-1), polygon:at(b+1)
        if not hasRoomForLeg(outer, apex, start-apex) or not hasRoomForLeg(outer, apex, finish-apex) then return end
        local incoming = CourseGenerator.LineSegment.fromVectors(start, apex)
        local outgoing = CourseGenerator.LineSegment.fromVectors(apex, finish)
        for i = b+1, a+#polygon-2 do
            local edge = polygon:at(i):getExitEdge()
            if (i < a+#polygon-2 and incoming:intersects(edge)) or
                    (i > b+1 and outgoing:intersects(edge)) then return end
        end
        local limit
        if check.turnBudget > 0 then
            local remaining = bendCap - spent
            if remaining <= 0 then
                stopRetries = true
                return
            end
            limit = math.min(320, remaining)
        end
        local before = check.turnBudget
        local clear, why, conditional = check:backingBend(apex, entry, exit, limit)
        spent = spent + math.max(0, before - check.turnBudget)
        if not clear then
            reason = tostring(why or 'turn check unavailable')
            count(check.reasons, (clear == false and 'denied ' or 'unknown ') .. reason)
            if clear == nil or isBudgetReason(why) or spent >= bendCap then
                stopRetries = true
            end
            return
        end
        if conditional then markConditional(points, entry) end
        polygon:replace(a-1, b+1, points)
        polygon:calculateProperties()
        self.changedForClearance = true
        local name = a == first and b == last and 'full corner' or 'local corner'
        return conditional and name .. ' pending review' or name, why
    end
    local chosen, why = attempt(first, last)
    if chosen then return chosen, why end
    -- A short rounded shoulder can keep the apex inside a clipped tip.
    -- Only retain a shoulder if its own lateral deviation is within the
    -- normal tracking tolerance. Never turn at every chord of a large bend.
    local function trim(ix, step)
        local turn = 0
        for _ = 1, math.floor((last-first)/3) do
            turn = turn + polygon:at(ix).dA
            local absTurn = math.abs(turn)
            -- Account for both local arc sagitta AND tangent-skew amplification
            -- over the straight corner approach / implement half-width so a skewed
            -- local corner never drags the outer corner edge 1.5-2.5 m inward.
            local inwardShift = math.max(radius, policy.towLength) * (1 - math.cos(absTurn)) +
                    0.5 * (policy.towLength + policy.width * 0.5) * math.sin(absTurn)
            if inwardShift > CourseGenerator.cMaxCrossTrackError then break end
            ix = ix + step
        end
        return ix
    end
    if not stopRetries and check.turnBudget > 0 and check.samples > 0 then
        local a, b = trim(first, 1), trim(last, -1)
        if a > first or b < last then chosen, why = attempt(a, b) end
    end
    if not chosen then return nil, reason end
    return chosen, why
end

local function evaluateBend(self, bend, radius, policy, outer, raw, previews)
    local check, polygon = policy.routeCheck, self.polygon
    local rig, angle = check.rig, math.abs(bend.angle)
    local first, last = bend.first.ix, bend.last.ix
    if not rawequal(polygon[first], bend.first) or not rawequal(polygon[last], bend.last) then return end
    if last < first then last = last + #polygon end
    if first == last and bend.first:getXte(radius) <= CourseGenerator.cMaxCrossTrackError then return end
    local length = 0
    for i = first, last-1 do length = length + polygon:at(i):getExitEdge():getLength() end
    local r = length > 0 and length/angle or radius
    local offTrack = r - math.sqrt(math.max(0, r*r-rig.towLength^2))
    local response = rig.towLength > 0 and (1 - math.exp(-length / (1.5 * rig.towLength))) or 0
    local sagitta = r * (1 - math.cos(math.min(math.pi, angle) / 2))
    local cut = math.min(offTrack * response, sagitta)
    local tightLimit = 1.5 * math.max(radius, rig.requiredRadius)
    local setback = r <= tightLimit and math.min(r, radius) * (1 - math.cos(math.min(math.pi, angle) / 2)) or 0
    local overlap = self.passNumber == 1 and 0 or rig.width*rig.overlap
    local maxBendRadius = math.max(3.5 * math.max(radius, rig.requiredRadius), 5.5 * rig.towLength)
    local minorKink = angle < math.rad(15) and r >= 1.2 * rig.requiredRadius
    if r > maxBendRadius or minorKink or math.max(cut, setback) < math.max(CourseGenerator.cMaxCrossTrackError, overlap) then return end
    if check.bendBudget <= 0 then
        uncertain(polygon,first,last)
        bend.first:getAttributes().clearanceRisk = 1
        count(check.decisions, 'pending review')
        count(check.reasons, 'bend budget')
        return
    end
    check.bendBudget = check.bendBudget - 1
    check.lastLift = nil
    local path = workPath(polygon, first, last, rig)
    if path then
        path.signedTurn = bend.angle
        if self.clockwise ~= nil then
            path.convex = (bend.angle < 0) == self.clockwise
        end
        local g = check.geometry
        if g and g.axleLength and g.axleLength > 0 then
            local h = g.hitchZ or 0
            path.effTow = math.sqrt(math.max(0, g.axleLength * g.axleLength - h * h))
        end
    end
    local direct, why, info, corrected, whyOffset, offsetInfo, offset, decision, whyCorner
    local bestPartial
    local convexCorner = policy.canReverse and angle >= math.rad(30) and angle < math.rad(150) and
            (bend.angle < 0) == self.clockwise
    local preferCorner = policy.preferSharp and r <= tightLimit and convexCorner
    local sharpConvex = convexCorner and (angle >= math.rad(55) or r <= 1.25 * rig.requiredRadius)

    local function runCompensation()
        if not path or first >= last or not check.profile or check.arcBudget <= 0 or rig.towLength <= 0.1 then return end
        local directMissing = info and info.missing or math.huge
        local directInner = info and info.innerMissing or 0
        for _, scale in ipairs({1.0, 0.8, 0.6, 0.4, 0.25}) do
            if check.arcBudget <= 0 then break end
            local tryOffset = CpArcWorkCheck.compensate(path, path.first, path.last, bend.angle, r,
                    rig.towLength, rig.width, scale, rig.requiredRadius)
            if tryOffset > 0 then
                offset = offset or tryOffset
                local cOk, cWhy, cInfo = check:workBend(path, true)
                corrected, whyOffset, offsetInfo = cOk, cWhy, cInfo
                if cOk then
                    offset = tryOffset
                    return
                end
                local candInner = cInfo and cInfo.innerMissing or 0
                local preservesInner = candInner <= directInner
                if cInfo and cInfo.status == 'missed' and preservesInner and cInfo.missing < directMissing then
                    local worse = bestPartial and cInfo.missing > bestPartial.missing
                    if not bestPartial or cInfo.missing < bestPartial.missing or
                            (cInfo.missing == bestPartial.missing and candInner < (bestPartial.innerMissing or math.huge)) then
                        local snap = {}
                        for i, p in ipairs(path) do snap[i] = p.offset end
                        bestPartial = {scale = scale, offset = tryOffset, missing = cInfo.missing,
                                innerMissing = candInner, checked = cInfo.checked, snap = snap, reason = cWhy, info = cInfo}
                    end
                    if worse then break end
                end
                if cWhy == 'preview budget' or cWhy == 'no authorized targets' then break end
            end
        end
        for _, p in ipairs(path) do p.offset = nil end
    end

    if path and first < last and originalTargets(path, raw, bend, rig.width) then
        if preferCorner then
            decision, whyCorner = chooseCorner(self, policy, outer, radius, first, last, true)
            if decision then decision = 'preferred ' .. decision end
        end
        if not decision then
            if r >= 0.95 * rig.requiredRadius then
                direct, why, info = check:workBend(path, false)
            else
                why = 'below physical radius'
            end
        end
    else
        why = 'insufficient approach or run-out'
    end

    if not decision and not direct then
        if why == 'no authorized targets' then
            local targets = info
            whyCorner = targets and targets.exclusion or 'no outstanding targets'
            if targets and (targets.satisfied or 0) > 0 and targets.excluded == 0 then
                decision = 'no outstanding targets'
            end
        else
            -- On sharp convex corners, try chooseCorner BEFORE spending 4x arcBudget
            -- on multi-scale round-corner sweeps. Only evaluate round-corner sweeps
            -- when a sharp corner is ineligible or blocked (e.g. roadside tree, concave bend).
            local triedCorner = false
            if sharpConvex then
                triedCorner = true
                local allowAvoid = (info and (info.status == 'blocked' or info.status == 'missed')) or
                        (check.profile ~= nil and check.turnBudget > 0 and why ~= 'preview budget' and
                         (not info or info.status ~= 'unknown'))
                decision, whyCorner = chooseCorner(self, policy, outer, radius, first, last, allowAvoid)
            end
            if not decision then
                runCompensation()
                if corrected then
                    decision = 'compensated'
                    previews[#previews+1] = path
                elseif not triedCorner and angle < math.rad(150) and (bend.angle < 0) == self.clockwise then
                    local allowAvoid = (info and (info.status == 'blocked' or info.status == 'missed')) or
                            (offsetInfo and (offsetInfo.status == 'blocked' or offsetInfo.status == 'missed')) or
                            (check.profile ~= nil and check.turnBudget > 0 and why ~= 'preview budget' and
                             (not info or info.status ~= 'unknown'))
                    decision, whyCorner = chooseCorner(self, policy, outer, radius, first, last, allowAvoid)
                elseif not triedCorner then
                    whyCorner = 'concavity or hairpin'
                end
            end
        end
    elseif not decision and direct then
        decision = 'direct'
        previews[#previews+1] = path
    end

    if not decision then
        -- No unverified backing or displacement. Keep the work line for
        -- the live approach/coverage check and surface a route warning.
        -- If a safe partial wide-sweep passed collision/work-face checks and
        -- improved coverage, retain its preview offset for WYSIWYG map/3D display.
        if bestPartial and path then
            for i, p in ipairs(path) do p.offset = bestPartial.snap[i] end
            offset = bestPartial.offset
            whyOffset = string.format('partial %.0f%%', bestPartial.scale * 100)
            previews[#previews+1] = path
        end
        local arcBlocked = (info and info.status == 'blocked') or
                (not info and offsetInfo and offsetInfo.status == 'blocked')
        decision = arcBlocked and 'arc blocked, review required' or 'arc pending review'
        uncertain(polygon,first,last)
        bend.first:getAttributes().clearanceRisk = 1
    end
    count(check.decisions, decision)
    if not direct and why and decision ~= 'no outstanding targets' then
        count(check.reasons, 'direct ' .. tostring(why == 'no authorized targets' and info and info.exclusion or why))
    end
    if not corrected and whyOffset and decision ~= 'no outstanding targets' then
        count(check.reasons, 'offset ' .. tostring(whyOffset == 'no authorized targets' and offsetInfo and offsetInfo.exclusion or whyOffset))
    end
    if check.logBudget > 0 then
        check.logBudget = check.logBudget - 1
        local missing = info and (info.status == 'missed' or info.status == 'clear') and (info.checked or 0) > 0
                and info.missing and string.format('%d/%d', info.missing, info.checked) or 'not measured'
        self.logger:debug('Bend %d..%d: %.1f deg, radius %.1f, tow %.1f, width %.1f, estimated cut %.2f, missing %s, direct %s, offset %.2f %s, lift %s, corner %s -> %s',
                first, last, math.deg(bend.angle), r, rig.towLength, rig.width, cut,
                missing, tostring(why or 'not evaluated'), offset or 0, tostring(whyOffset or 'not evaluated'),
                check.lastLift and string.format('%.2f m', check.lastLift) or '-', tostring(whyCorner or '-'), decision)
    end
end

--- Plan each corner of a field headland independently. A failed local plan
--- requests a wider search from the slider, never a forced reverse maneuver.
---@return boolean true if a usable pass could be built
function Headland:optimizeCorners(radius, policy, boundary, useOriginalBends, raw)
    local polygon = self.polygon
    if not self:isValid() or not (radius > 0 and radius < math.huge) then return false end
    for _, v in ipairs(polygon) do
        v.isCorner = nil
        local a = v:getAttributes()
        a.cpPreviewOffset, a.cpPreviewUncertain = nil, nil
        a:setHeadlandTurn(nil)
    end
    -- A line collapsed by inward offsets cannot support another field pass.
    if polygon:getShortestEdgeLength() <= 0 or polygon:getLength() < 2 * math.pi * radius then return false end

    local function planArc(entry, exit, distance)
        -- A Dubins detour longer than the original bend indicates a loop or
        -- unsuitable tangents. Widen the gap and try a different pair instead.
        local arc, length = CourseGenerator.AnalyticHelper.getDubinsSolutionAsVertices(
                entry:getBaseAsState3D(), exit:getBaseAsState3D(), radius)
        if #arc < 2 or length > 2 * distance + CourseGenerator.cMinEdgeLength then return end
        -- A slider can finish exactly on the retained endpoint. Avoid duplicate
        -- vertices before the next bend reads their headings and edge lengths.
        if (arc[1] - entry:vertex()):length() < CourseGenerator.cMinEdgeLength then table.remove(arc, 1) end
        if (arc[#arc] - exit:vertex(exit.ix + 1)):length() < CourseGenerator.cMinEdgeLength then table.remove(arc) end
        if #arc == 0 then return end
        if not boundary:isVectorInside(arc[math.ceil(#arc / 2)]) then return end
        return arc
    end

    local function planBend(entry, exit, distance)
        local check = not useOriginalBends and policy.routeCheck
        if policy.checkBends then
            if policy.preferSharp and check then
                local points, apex = backingCorner(entry, exit, self.clockwise, radius, policy, boundary, true)
                if points then
                    local clear, reason, conditional = check:backingBend(apex, entry, exit)
                    if clear then
                        if conditional then markConditional(points, entry) end
                        count(check.decisions, conditional and 'preferred corner pending review' or 'preferred corner')
                        self.changedForClearance = true
                        return points
                    end
                    count(check.reasons, 'preferred ' .. tostring(reason or 'turn check unavailable'))
                end
            end
            -- First establish the complete radius-constrained contour. A
            -- slider sees only part of a bend assembled from several arcs.
            local arc = planArc(entry, exit, distance)
            if arc or not check then return arc end
            -- There may be no physically usable arc at this radius. Only
            -- accept a sharp alternative after checking both full legs.
            if not policy.preferSharp then
                local points, apex = backingCorner(entry, exit, self.clockwise, radius, policy, boundary, true)
                if points then
                    local clear, reason, conditional = check:backingBend(apex, entry, exit)
                    if clear then
                        if conditional then markConditional(points, entry) end
                        count(check.decisions, conditional and 'slider corner pending review' or 'slider corner')
                        self.changedForClearance = true
                        return points
                    end
                    count(check.reasons, 'slider ' .. tostring(reason or 'turn check unavailable'))
                end
            end
            return nil
        end
        local function planCorner(avoidObstacle)
            local corner, apex = backingCorner(entry, exit, self.clockwise, radius, policy, boundary, avoidObstacle)
            if corner and check then
                return corner, check:headlandRisk(apex, entry:getHeading(), exit:getHeading())
            end
            return corner
        end
        local corner, cornerRisk = planCorner(false)
        if corner and (not cornerRisk or cornerRisk == 0) then
            self.logger:debug('Backing turn at %d, tow length %.1f m, work width %.1f m',
                    entry.ix, policy.towLength, policy.width)
            return corner
        end
        local arc = planArc(entry, exit, distance)
        if not arc then return corner end
        if not check then return arc end
        local arcRisk = check:arcRisk(entry, exit, arc)
        if not arcRisk then return corner or arc end
        local preferredCorner = corner ~= nil
        if arcRisk > 0 and not corner then
            corner, cornerRisk = planCorner(true)
        end
        -- A local hazard must not drop a perimeter. Prefer the safer feasible
        -- option and preserve the original coverage preference on a tie.
        if corner and cornerRisk and (cornerRisk < arcRisk or preferredCorner and cornerRisk == arcRisk) then
            if not preferredCorner then self.changedForClearance = true end
            return corner
        end
        if preferredCorner then self.changedForClearance = true end
        if arcRisk > 0 then
            arc[math.ceil(#arc / 2)]:getAttributes().clearanceRisk = arcRisk
        end
        return arc
    end
    local threshold = policy.preferSharp and math.min(CourseGenerator.cMaxCrossTrackError, 0.034 * radius) or nil
    if not polygon:ensureMinimumRadius(radius, false, threshold, planBend) then return false end
    if policy.checkBends and not useOriginalBends then
        if policy.routeCheck and policy.routeCheck.beginHeadlandPass then
            policy.routeCheck:beginHeadlandPass()
        end
        local previews = {}
        for _, bend in ipairs(bends(polygon, policy.routeCheck.rig)) do
            evaluateBend(self, bend, radius, policy, boundary, raw, previews)
        end
        previewOffsets(polygon,previews)
    end
    return polygon:getShortestEdgeLength() > 0 and polygon:isClockwise() == self.clockwise
end

--- Make sure all corners are rounded to have at least minimumRadius radius.
function Headland:sharpenCorners(minimumRadius)
    self.logger:debug('sharpen corners under radius %.1f', minimumRadius)
    self.polygon:ensureMinimumRadius(minimumRadius, true)
    self.polygon:calculateProperties()
end

function Headland:isValid()
    return self.polygon ~= nil and #self.polygon > 2
end

function Headland:getPolygon()
    return self.polygon
end

--- Vertices with coordinates unpacked, to draw with love.graphics.polygon
function Headland:getUnpackedVertices()
    if not self.unpackedVertices then
        self.unpackedVertices = self.polygon:getUnpackedVertices()
    end
    return self.unpackedVertices
end

--- Bypassing big island differs from small ones as:
--- 1. no circling is needed as the big islands will have real headlands, so we always drive around them on the
---    shortest path
--- 2. if the headland starts or ends on the island, we move the headland start out of the island so we don't
---    have tricky situations when connecting headlands
function Headland:bypassBigIslands(bigIslands)
    for _, island in pairs(bigIslands) do
        self.logger:debug('Bypassing big island %d', island:getId())
        local islandHeadlandPolygon = island:getBestHeadlandToBypass():getPolygon()
        local intersections = self.polygon:getIntersections(islandHeadlandPolygon, 1)
        local is1, is2 = intersections[1], intersections[2]
        if #intersections > 0 then
            if islandHeadlandPolygon:isVectorInside(self.polygon[1]) then
                self.polygon:rebase(is1.ixA + 1)
            elseif islandHeadlandPolygon:isVectorInside(self.polygon[#self.polygon]) then
                self.polygon:rebase(is2.ixA - 1)
            end
            local startIx = 1
            while startIx ~= nil do
                _, startIx = self.polygon:goAround(islandHeadlandPolygon, startIx, false)
            end
        end
    end
end

--- Generate a path to switch from this headland to the other, starting as close as possible to the
--- given vertex on this headland and append this path to headland
---@param other CourseGenerator.Headland
---@param ix number vertex index to start the transition at
---@param workingWidth number
---@param turningRadius number
---@param headlandFirst boolean if true, work on headlands first and then transition to the middle of the field
--- for the up/down rows, if false start in the middle and work the headlands from the inside out
---@return number index of the vertex on other where the transition ends
function Headland:connectTo(other, ix, workingWidth, turningRadius, headlandFirst)
    local function ignoreIslandBypass(v)
        return not v:getAttributes():isIslandBypass()
    end
    local transitionPathTypes = self:_getTransitionPathTypes(headlandFirst)
    -- determine the theoretical minimum length of the transition (depending on the width and radius)
    local transitionLength, radius = CourseGenerator.HeadlandConnector.getTransitionLength(workingWidth, turningRadius)
    local transition = self:_continueUntilStraightSection(ix, transitionLength)
    -- index on the other polygon closest to the location where the transition will start
    local otherClosest = other:getPolygon():findClosestVertexToPoint(self.polygon:at(ix + #transition), ignoreIslandBypass)
    if not otherClosest then return nil end
    -- index on the other polygon where the transition will approximately end
    local transitionEndIx = other:getPolygon():moveForward(otherClosest.ix, transitionLength, ignoreIslandBypass)
    if transitionEndIx then
        -- try a few times to generate a Dubins path as depending on the orientation of the waypoints on
        -- the own headland and the next, we may need more room than the calculated, ideal transition length.
        -- In that case, the Dubins path generated will end up in a loop, so we use a target further ahead on the next headland.
        local tries = 5
        for i = 1, tries do
            CourseGenerator.addDebugPoint(self.polygon:at(ix + #transition))
            CourseGenerator.addDebugPoint(other.polygon:at(transitionEndIx))
            local connector, length = CourseGenerator.AnalyticHelper.getDubinsSolutionAsVertices(
                    self.polygon:at(ix + #transition):getExitEdge():getBaseAsState3D(),
                    other.polygon:at(transitionEndIx):getExitEdge():getBaseAsState3D(),
                    -- enable any path type on the very last try
                    radius, i < tries and transitionPathTypes or nil)
            CourseGenerator.addDebugPolyline(Polyline(connector))
            -- maximum length without loops
            local maxPlausiblePathLength = workingWidth + 4 * radius
            if #connector >= 2 and length < maxPlausiblePathLength then
                -- the whole transition is the straight section on the current headland and the actual connector between
                -- the current and the next
                transition:appendMany(connector)
                self.polygon:appendMany(transition)
                if #transition > 0 then
                    self.polygon:setAttributes(#self.polygon - #transition + 1, #self.polygon,
                            CourseGenerator.WaypointAttributes.setHeadlandTransition)
                end
                self.polygon:calculateProperties()
                self.logger:debug('Transition to next headland added, length %.1f, ix on next %d, try %d.',
                        length, transitionEndIx, i)
                return transitionEndIx
            else
                self.logger:debug('Generated path to next headland too long (%.1f > %.1f), try %d.',
                        length, maxPlausiblePathLength, i)
            end
            if 0.8 * radius > turningRadius then
                radius = 0.8 * radius
                self.logger:debug('Transition radius %.1f > turning radius %.1f, reducing transition radius.', radius, turningRadius)
            else
                transitionEndIx = transitionEndIx % #other.polygon + 1
                self.logger:debug('Can\'t generate a proper transition, try a little further.')
            end
        end
        self.logger:error('Could not connect to next headland after %d tries, giving up', tries)
    else
        self.logger:warning('Could not connect to next headland, can\'t find transition end')
    end
    return nil
end

--- If there is a single headland only, so there are no transitions, make the polygon overlap itself so
--- the path does not end at the last vertex, it must continue and reach the first for full coverage
function Headland:overlap()
    self.polygon:append(self.polygon[1]:clone())
end

---@param ix number the vertex to start the search
---@param straightSectionLength number how long at the minimum the straight section should be
---@param searchRange number how far should the search for the straight section should go
---@return Polyline array of vectors (can be empty) from ix to the start of the straight section
function Headland:_continueUntilStraightSection(ix, straightSectionLength, searchRange)
    local dTotal = 0
    local count = 0
    local waypoints = Polyline()
    searchRange = searchRange or 100
    while dTotal < searchRange and count < #self.polygon do
        dTotal = dTotal + self.polygon:at(ix):getExitEdge():getLength()
        local r = self.polygon:getSmallestRadiusWithinDistance(ix, straightSectionLength, 0)
        if r > self:_getHeadlandChangeMinRadius() then
            self.logger:debug('Added %d waypoint(s) to reach a straight section for the headland change after %.1f m, r = %.1f',
                    count, dTotal, r)
            return waypoints
        end
        local wp = self.polygon:at(ix):clone()
        wp.isCorner = nil
        wp:getAttributes():setHeadlandTurn(nil)
        waypoints:append(wp)
        ix = ix + 1
        count = count + 1
    end
    -- no straight section found, bail out here
    self.logger:debug('No straight section found after %.1f m for headland change to next', dTotal)
    return waypoints
end

---@param headlandFirst boolean In the context of an island, when headlandFirst is true, we want to
--- start working on the headlands around the island with the innermost headland, which is right on the
--- island boundary and work outwards
function Headland:_getTransitionPathTypes(headlandFirst)
    if (self.clockwise and headlandFirst) or (not self.clockwise and not headlandFirst) then
        -- Dubins path types to use when changing to the next headland
        self.transitionPathTypes = { DubinsSolver.PathType.LSR, DubinsSolver.PathType.LSL }
    else
        self.transitionPathTypes = { DubinsSolver.PathType.RSL, DubinsSolver.PathType.RSR }
    end
end

function Headland:_getHeadlandChangeMinRadius()
    return CourseGenerator.cHeadlandChangeMinRadius
end

--- A short ID to identify the boundary this headland is based on when serializing/deserializing. By default, this
--- is the field boundary.
function Headland:getBoundaryId()
   return Headland.boundaryIdPrefix
end

function Headland:__tostring()
    return 'Headland ' .. self.passNumber
end

---@class CourseGenerator.Headland
CourseGenerator.Headland = Headland

--- For headlands around islands, as there everything is backwards, at least the transitions
---@class IslandHeadland
local IslandHeadland = CpObject(CourseGenerator.Headland)

--- Headlands around the field will always have a boundary ID starting with 'I' (for island)
IslandHeadland.boundaryIdPrefix = 'I'

--- Create an island headland around a base polygon. The headland is a new polygon, offset by width, that is, outside
--- of the base polygon.
---
---@param basePolygon Polygon
---@param clockwise boolean This is the required direction for all headlands.
---@param passNumber number of the headland pass, the innermost (directly around the island) is 1
---@param width number
---@param mustNotCross Polygon the headland must not cross this polygon, if it does, it is invalid. This is usually
--- the outermost headland around the field, as when anything crosses that, it'll be at least partly outside of the field.
function IslandHeadland:init(island, basePolygon, clockwise, passNumber, width, mustNotCross)
    self.island = island
    CourseGenerator.Headland.init(self, basePolygon, clockwise, passNumber, width, true, mustNotCross)
end
---@return boolean true if this headland is around an island
function IslandHeadland:isIslandHeadland()
    return true
end

---@return CourseGenerator.Island the island this headland is around
function IslandHeadland:getIsland()
    return self.island
end

function IslandHeadland:_getTransitionPathTypes(headlandFirst)
    if (self.clockwise and headlandFirst) or (not self.clockwise and not headlandFirst) then
        -- Dubins path types to use when changing to the next headland
        self.transitionPathTypes = { DubinsSolver.PathType.RSL, DubinsSolver.PathType.RSR }
    else
        self.transitionPathTypes = { DubinsSolver.PathType.LSR, DubinsSolver.PathType.LSL }
    end
end

function IslandHeadland:_getHeadlandChangeMinRadius()
    -- headlands around are not very long, and as they are generated outwards, usually have no
    -- very sharp corners, and we don't have the luxury to pick a straight section for a transition
    return 0
end

--- A short ID in the form I<island ID> to identify the boundary this headland is based on when serializing/deserializing
function IslandHeadland:getBoundaryId()
    return IslandHeadland.boundaryIdPrefix .. self.island:getId()
end

function IslandHeadland:__tostring()
    return 'Island ' .. self.island:getId() .. ' headland ' .. self.passNumber
end

---@class CourseGenerator.IslandHeadland
CourseGenerator.IslandHeadland = IslandHeadland
