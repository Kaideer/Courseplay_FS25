--- Planning-time clearance estimates in generator coordinates (x, -z).
--- Preserve work points. Only a mapped obstacle on an intervening turn can
--- request a runtime pathfinder connection between two complete rows.
CpFieldRouteCheck = CpObject()

local CLEAR, EDGE, OBJECT, ISLAND = 0, 1, 2, 3
local BAND = 10
local function deltaAngle(a, b)
    -- Dubins uses [0, 2*pi), while a polyline heading can be negative.
    return math.atan2(math.sin(b - a), math.cos(b - a))
end

local function band(y)
    return math.floor(y / BAND)
end

-- Index edges once. A horizontal ray classifies the box centre, and a segment
-- vs oriented rectangle test also catches thin poles wholly inside a tool.
local function indexRing(points, hole)
    if not points or #points < 3 then return end
    for _, p in ipairs(points) do
        if not (math.abs(p.x) < 1e6 and math.abs(p.y) < 1e6) then return end
    end
    local ring = {hole = hole, rows = {}, minX = math.huge, maxX = -math.huge,
            minY = math.huge, maxY = -math.huge}
    local a = points[#points]
    for _, b in ipairs(points) do
        ring.minX, ring.maxX = math.min(ring.minX, b.x), math.max(ring.maxX, b.x)
        ring.minY, ring.maxY = math.min(ring.minY, b.y), math.max(ring.maxY, b.y)
        local first, last = band(math.min(a.y, b.y)), band(math.max(a.y, b.y))
        if last - first > 4096 then return end
        local edge = {a = a, b = b, first = first, dx = b.x - a.x, dy = b.y - a.y}
        for k = first, last do
            local row = ring.rows[k] or {}
            row[#row + 1] = edge
            ring.rows[k] = row
        end
        a = b
    end
    return ring
end

-- Separating axes of the box and the edge normal. The field limit is soft:
-- the outside implement tip normally runs exactly on the detected field edge.
local function intersects(ring, cx, cy, ux, uy, w, h)
    local pad = ring.hole and 0.25 or -0.25
    w, h = math.max(0.01, w + pad), math.max(0.01, h + pad)
    local rx, ry = math.abs(ux)*w + math.abs(uy)*h, math.abs(uy)*w + math.abs(ux)*h
    if cx + rx < ring.minX or cx - rx > ring.maxX or cy + ry < ring.minY or cy - ry > ring.maxY then
        return not ring.hole
    end
    local inside, first = false, band(cy - ry)
    for k = first, band(cy + ry) do
        local edges = ring.rows[k]
        if edges then
            for _, e in ipairs(edges) do
                -- Count each edge only in its first overlapping band.
                if k == first or k == e.first then
                    local x, y = e.a.x - cx, e.a.y - cy
                    if (e.a.y > cy) ~= (e.b.y > cy) and x - y * e.dx / e.dy > 0 then
                        inside = not inside
                    end
                    local a, b = x*ux + y*uy, y*ux - x*uy
                    local da, db = e.dx*ux + e.dy*uy, e.dy*ux - e.dx*uy
                    if math.abs(2*a + da) <= 2*w + math.abs(da) and
                            math.abs(2*b + db) <= 2*h + math.abs(db) and
                            math.abs(a*db - b*da) <= w*math.abs(db) + h*math.abs(da) then
                        return true
                    end
                end
            end
        end
    end
    return inside == ring.hole
end

-- Enclose all eight corners of consecutive poses in the current box axes.
-- This includes the strips swept by both tool tips, even between samples.
local function sweptBox(points, previous)
    local ux, uy = points[3] - points[1], points[4] - points[2]
    local width = math.sqrt(ux*ux + uy*uy)
    if width < 1e-5 then return end
    ux, uy = ux / width, uy / width
    local loX, hiX, loY, hiY = math.huge, -math.huge, math.huge, -math.huge
    for pass = 1, previous and 2 or 1 do
        local p = pass == 1 and points or previous
        for i = 1, 7, 2 do
            local x, y = p[i]*ux + p[i+1]*uy, p[i+1]*ux - p[i]*uy
            loX, hiX = math.min(loX, x), math.max(hiX, x)
            loY, hiY = math.min(loY, y), math.max(hiY, y)
        end
    end
    local x, y = (loX + hiX) / 2, (loY + hiY) / 2
    return x*ux - y*uy, x*uy + y*ux, ux, uy, (hiX - loX) / 2, (hiY - loY) / 2
end

function CpFieldRouteCheck:init(vehicle, rig, boundary, islands, outline)
    self.rig, self.vehicle = rig, vehicle
    self.radius = math.max(rig.requiredRadius, rig.radius)
    local settings = vehicle:getCpSettings()
    self.raiseMarker = CpVehicleSettings.raiseLate(settings) and rig.backMarker or rig.frontMarker
    self.smartLower = CpVehicleSettings.isSmartLower(settings)
    self.lowerEarly = CpVehicleSettings.lowerEarly(settings)
    self.sweep = vehicle.isServer and overlapBox and CpRigSweep(vehicle, false, rig) or nil
    self.sceneAvailable = self.sweep ~= nil
    self.geometry = self.sweep and self.sweep.geometry or CpRigSweep.measure(vehicle, rig)
    -- Turning outside never permits working outside the detected field.
    self.workField = indexRing(boundary, false)
    self.field = rig.boundaryMode == 'strict' and self.workField or nil
    if self.workField then
        self.guard = CpFieldBoundaryGuard(vehicle, self.geometry, rig.boundaryMode,
                outline or CpMathUtil.pointsToGame(boundary), islands)
    end
    self.holes = {}
    for _, island in ipairs(islands or {}) do
        local ring = indexRing(CpMathUtil.pointsFromGame(island), true)
        if ring then
            ring.first = band(ring.minY)
            for k = ring.first, band(ring.maxY) do
                local row = self.holes[k] or {}
                row[#row + 1] = ring
                self.holes[k] = row
            end
        else
            self.incompleteIslands = true
        end
    end
    self.samples, self.probes, self.turns = 48000, 48, 96
    local p, index = {}, 0
    self.corner = function(x, y, box)
        p[index+1], p[index+2] = x, y
        index = index + 2
        if index == 8 then
            index = 0
            local old = self.previous[box]
            local cx, cy, ux, uy, w, h = sweptBox(p, old)
            self.previous[box], p = p, old or {}
            if cx then
                if self.rig.boundaryMode == 'strict' then
                    local dy = math.abs(uy)*w + math.abs(ux)*h + 0.5
                    local first = band(cy - dy)
                    for k = first, band(cy + dy) do
                        local row = self.holes[k]
                        if row then
                            for _, hole in ipairs(row) do
                                if (k == first or k == hole.first) and intersects(hole, cx, cy, ux, uy, w, h) then
                                    self.risk = ISLAND
                                    return false
                                end
                            end
                        end
                    end
                end
                if not self.overhang and self.field and intersects(self.field, cx, cy, ux, uy, w, h) then
                    -- An unloaded tool can project well past the headland. The
                    -- full box still has to clear islands and scene obstacles.
                    self.overhang = true
                end
            end
        end
    end
end

-- The supported turn controller backs at most one trailing assembly. The
-- editor, groups and special layouts keep their existing radius treatment.
function CpFieldRouteCheck:canCheckBends()
    local function fallback(reason)
        CpUtil.infoVehicle(self.vehicle, 'Using geometric headland planner: %s', reason)
        return false
    end
    if not self.sweep or not self.sweep.available then return fallback('scene preview unavailable') end
    if not self.guard or self.guard.invalid or self.incompleteIslands then return fallback('invalid field geometry') end
    local ok, combine = pcall(AIUtil.getImplementOrVehicleWithSpecialization, self.vehicle, Combine)
    if not ok or combine then return fallback('specialized or unknown vehicle') end
    local tool = self.geometry.tool
    if not tool or not tool.getAttachedImplements then return true end
    local read, children = pcall(tool.getAttachedImplements, tool)
    if read and children == nil and not tool.spec_attacherJoints then return true end
    if read and type(children) == 'table' and not next(children) then return true end
    return fallback('unverified attachment chain')
end

-- A menu snapshot may describe raised or folded equipment. Use the shared
-- contiguous-span check once per generation. A missing profile prevents a
-- coverage prediction, but does not discard the independent collision model.
local function previewProfile(self)
    local rig = self.rig
    local areas, report = CpArcWorkCheck.measure(self.vehicle, self.geometry, rig.width, 'preview')
    local profile, why = CpArcWorkCheck.straightProfile(areas, self.geometry, rig.width, rig.toolOffsetX)
    return profile, report, why
end

function CpFieldRouteCheck:prepareBends()
    local reader, readerReason = CpFieldDemand.create(self.vehicle)
    local ok, profile, report, why = pcall(previewProfile, self)
    self.profile = ok and profile or nil
    self.profileFolded = ok and report and report.folded == true or false
    self.profileReason = not ok and tostring(profile) or why or (report and report.reason)
    self.smartFinish = CpVehicleSettings.isSmartRaise(self.vehicle:getCpSettings()) and
            self.rig.backMarker < 0 and report and not report.unknownOperation and not report.consuming
    local margin = self.rig.margin and math.abs(self.rig.margin) > 1e-4 and self.rig.margin or 0
    CpUtil.infoVehicle(self.vehicle, 'Bend preview: %s, profile %s, reader %s, boundary %s, margin %.2f m',
            tostring(report and report.quality or 'unknown'), self.profile and 'continuous' or
            tostring(self.profileReason or 'unavailable'), tostring(reader and reader.kind or readerReason),
            self.rig.boundaryMode, margin)
    -- The guard owns the selected field, original islands and metric work
    -- margin. A sharpened generator outline is not an authorization mask.
    self.allowed = function(x, z)
        return self.guard:allowsContact(x, z, reader, margin)
    end
    self.required = function(_, _, status)
        -- A legal transit over completed soil does not justify a new
        -- correction or a reverse turn solely to reach those samples.
        if status == 'needed' then return true end
        if status == 'done' or status == 'none' then return false end
        return nil, 'ground demand unavailable'
    end
    -- Separate budgets. A large number of row-end previews must not suppress
    -- the first perimeter check, nor consume the remaining physical checks
    -- before a complete lift/back/re-entry alternative can be evaluated.
    self.arcBudget, self.turnBudget, self.bendBudget, self.logBudget = 12000, 12000, 128, 48
    self.passBudgetTopUps = 0
    self.decisions, self.reasons = {}, {}
end

--- Ensure each headland pass starts with a fair preview budget floor so later
--- passes (e.g. headland 4..8 on large fields) never degrade to round arcs
--- because earlier passes spent budget on roadside obstacles.
function CpFieldRouteCheck:beginHeadlandPass()
    self.passBudgetTopUps = (self.passBudgetTopUps or 0) + 1
    if self.passBudgetTopUps > 12 then return end
    self.arcBudget = math.max(self.arcBudget or 0, 3000)
    self.turnBudget = math.max(self.turnBudget or 0, 3000)
    self.bendBudget = math.max(self.bendBudget or 0, 24)
    self.samples = math.max(self.samples or 0, 8000)
end

-- In the incoming frame the outgoing station and lateral coordinate of
-- (d, side) are d*cos + side*sin and -d*sin + side*cos respectively.
-- Reserve the overlap only on the joining side. If a band cannot hand off
-- all the way to the vertex, the incoming pass must finish it itself.
local function liftPosition(self, turn, extra, reach, earlyLift)
    local half = self.rig.width/2
    local finish = (self.rig.backMarker < 0 and -half or half) + extra
    -- At acute and obtuse corners the nominal lift node may lie beyond
    -- the vertex. A rear tool still hands off against the same tangent,
    -- even when its fallback setting would normally wait for the rear.
    if earlyLift or not self.smartFinish or self.rig.backMarker >= 0 then
        return finish - (earlyLift and self.rig.frontMarker or self.raiseMarker), finish
    end
    local profile = self.profile
    -- Without a measured handoff, estimate the earliest guarded finish.
    -- This route remains pending. It grants no early-lift permission.
    if not profile then return finish - self.rig.frontMarker, finish end
    local c, s = math.cos(turn), math.sin(turn)
    local low, high = profile.lo, profile.hi
    local overlap = (high-low)*CpFieldWorkCoverage.joinFraction
    if s > 0 then high = high-overlap else low = low+overlap end
    local start = -half-extra
    local function required(side)
        if not reach or math.abs(s) < 0.1 or side*c < low or side*c > high or
                side*s < start or side*s > reach then return 0 end
        local d = (side*c - (s > 0 and high or low))/s
        if c > 1e-6 then d = math.max(d, (start-side*s)/c)
        elseif c < -1e-6 then d = math.max(d, (reach-side*s)/c) end
        return math.min(0, d)
    end
    -- Use the least forward edge of each actual working section. A tine
    -- on a staggered rear bar may be the last one to reach its join line.
    local lift, last = -math.huge, -math.huge
    for _, strip in ipairs(profile.bands) do
        local left = strip.outerLeft and profile.lo or strip.left
        local right = strip.outerRight and profile.hi or strip.right
        local d = math.max(required(left), required(right))
        lift = math.max(lift, d - strip.front)
        last = math.max(last, d)
    end
    return lift, last
end

-- The final independent survey uses the same one-sided contact threshold
-- as the candidate comparison, including at non-square corners.
function CpFieldRouteCheck.projectedLift(rig,profile,angle,extra,reach)
    return liftPosition({rig=rig,profile=profile,smartFinish=true,raiseMarker=rig.backMarker},
            angle,extra,reach,false)
end

local function unknown(reason)
    return nil, {kind='unknown', reason=reason}
end

local function checkBody(self, pose, reserve)
    if self[self.checking] <= 0 then return unknown('preview budget') end
    self[self.checking] = self[self.checking] - 1
    if not self.sweep or not self.sweep.available then return unknown('unavailable rig') end
    local clear, hit = self.sweep:checkPose(pose, true)
    if not clear then
        if not hit or hit.kind == 'unknown' then return unknown(hit and hit.reason or 'physics unavailable') end
        return false, hit
    end
    if not reserve and self.guard and self.rig.boundaryMode ~= 'outside' then
        local inside, hit = self.guard:checkPose(pose)
        if not inside then
            if inside == nil or not hit or hit.kind == 'unknown' then
                return unknown(hit and hit.reason or 'boundary unavailable')
            end
            return false, hit
        end
        if self.rig.boundaryMode ~= 'outside' then
            if self.guard.centerOutside then
                self.vergeStart = self.vergeStart or pose.d or 0
                if (pose.d or 0) - self.vergeStart > 2 * self.guard.reach then
                    return false, {kind='boundary', reason='off-field travel limit'}
                end
            else
                self.vergeStart = nil
            end
        end
    end
    return true
end

-- The incoming and outgoing portions are part of the sweep. Starting with
-- a straight hitch at each chord would erase off-tracking on a dense arc.
function CpFieldRouteCheck:workBend(path, correction)
    if not self.profile then return nil, self.profileReason or 'working profile unavailable' end
    if self.arcBudget <= 0 then return nil, 'preview budget' end
    self.previous, self.risk, self.overhang = {}, CLEAR, false
    self.checking, self.vergeStart = 'arcBudget', nil
    local function probe(pose)
        if not CpRigSweep.corners(self.geometry, pose, self.corner) then
            if self.risk == ISLAND then return false, {kind='boundary', reason='island'} end
            return unknown('rig geometry')
        end
        return checkBody(self, pose)
    end
    path.areas, path.required = self.profile.areas, self.required
    local pass, reason, info = CpArcWorkCheck.evaluate(self.vehicle, self.geometry, path,
            self.rig.width, self.rig.toolOffsetX, correction, self.allowed, probe)
    self.checking = nil
    return pass, reason, info
end

function CpFieldRouteCheck:begin(x, y, t)
    self.previous, self.risk = {}, CLEAR
    self.overhang, self.unchecked = false, false
    self.pose = {x = x, y = y, t = t, tTrailer = t}
    self:sample()
end

function CpFieldRouteCheck:sample()
    if self.risk == ISLAND or self.samples <= 0 then return end
    self.samples = self.samples - 1
    if not CpRigSweep.corners(self.geometry, self.pose, self.corner) and self.risk ~= ISLAND then
        self.unchecked = true
    end
    -- A contour alternative needs a complete check. For the later route
    -- overview spend the remaining scene queries at critical poses only.
    if self.checking then
        if not self.skipBodyCheck and self.risk == CLEAR then
            local ok, hit = checkBody(self, self.pose)
            if not ok then
                self.risk, self.blocker = EDGE, hit.reason or hit.kind
                self.unchecked = self.unchecked or ok == nil
            end
        end
    elseif self.field and self.risk == CLEAR and intersects(self.field, self.pose.x, self.pose.y, 1, 0, 0, 0) then
        self.risk = EDGE
    end
end

-- A few server-side scene probes supplement the map at critical poses.
-- Moving objects and parked vehicles remain the live controller's decision.
function CpFieldRouteCheck:probe()
    if self.checking then return end
    if self.risk >= OBJECT then return end
    if not self.sweep or self.probes <= 0 or self.samples <= 0 then
        self.unchecked = self.unchecked or self.sceneAvailable
        return
    end
    self.probes = self.probes - 1
    local available, ok, obstruction = pcall(self.sweep.checkPose, self.sweep, self.pose)
    if not available then
        -- A missing scene query must not disable the geometric checks.
        CpUtil.infoVehicle(self.sweep.vehicle, 'Route preview using mapped obstacles only: %s', tostring(ok))
        self.sweep = nil
        self.unchecked = true
        return
    end
    if not ok and obstruction and obstruction.kind == 'stationary' and not obstruction.vehicle then
        self.risk = OBJECT
        self.blocker = 'stationary'
    elseif not ok and (not obstruction or obstruction.kind == 'unknown') then
        self.unchecked = true
    elseif self.guard and self.rig.boundaryMode ~= 'outside' then
        local inside, hit = self.guard:checkPose(self.pose)
        if inside == false then
            self.risk = math.max(self.risk, EDGE)
            self.blocker = hit and hit.reason or 'boundary'
        elseif inside == nil then
            self.unchecked = true
        end
    end
end

-- A client compares two geometric predictions. A server that used scene
-- queries for one option must never rate an unprobed alternative as clear.
local function candidateRisk(self)
    if self.risk > CLEAR then return self.risk end
    if self.samples <= 0 or self.unchecked then return nil end
    return self.risk
end

function CpFieldRouteCheck:move(x, y, t, reverse)
    if self.risk == ISLAND or self.samples <= 0 or (self.checking or self.reduced) and self.risk ~= CLEAR then return end
    local start = self.pose
    local dx, dy = x - start.x, y - start.y
    local da = deltaAngle(start.t, t)
    local length = math.sqrt(dx*dx + dy*dy)
    local spacing = reverse and self.geometry.tool and math.min(0.35, self.geometry.axleLength / 6) or 1
    if self.checking then spacing = math.min(spacing, 0.85) end
    local steps = math.ceil(math.max(length / math.max(0.15, spacing), math.abs(da) / math.rad(5),
            math.abs(da) * self.geometry.reach))
    for i = 1, math.min(steps, self.samples) do
        local px, py = start.x + dx*i/steps, start.y + dy*i/steps
        local heading = start.t + da*i/steps
        if reverse and self.geometry.tool then
            self.pose = CpRigSweep.backStep(self.geometry, start, self.pose, t, length / steps)
            if (self.checking or self.reduced) and math.abs(deltaAngle(self.pose.t, self.pose.tTrailer)) > math.rad(35) then
                self.risk, self.blocker = EDGE, 'hitch angle'
                return
            end
        else
            self.pose = CpRigSweep.advance(self.geometry, self.pose, px, py, heading)
        end
        self:sample()
        if self.risk == ISLAND or (self.checking or self.reduced) and self.risk ~= CLEAR then return end
    end
end

-- Representative forward transfer between two work sections. The driver may
-- choose another maneuver at runtime, so a failed preview is not a hard veto.
function CpFieldRouteCheck:transfer(ex, ey, out)
    if self.turns <= 0 or self.samples <= 0 or self.risk >= OBJECT then return false end
    self.turns = self.turns - 1
    local from = State3D(self.pose.x, self.pose.y, self.pose.t)
    local solution = DubinsSolver():solve(from, State3D(ex, ey, out), self.radius, true)
    if not solution or solution:getLength(self.radius) > 200 then return false end
    for _, p in ipairs(solution:getWaypoints(from, self.radius)) do
        self:move(p.x, p.y, p.t)
        if self.risk == ISLAND or self.samples <= 0 then break end
    end
    self:move(ex, ey, out)
    return true
end

local function startPosition(self, extra)
    local rig = self.rig
    local shift = rig.backMarker < 0 and -rig.width/2 or rig.width/2
    return shift - extra - ((self.smartLower or self.lowerEarly) and rig.frontMarker or rig.backMarker)
end

-- Folded geometry can inform a *conditional* route only when straightProfile
-- has already proved a contiguous full span. The live driver measures the
-- unfolded tool again and never inherits an allowance from the editor.
local function entryAllowance(self)
    local rig, profile = self.rig, self.profile
    if not profile or not profile.back or math.abs(rig.toolOffsetX) > 0.2 then return 0 end
    local report = profile.areas and profile.areas.report
    if (self.profileFolded or report and report.folded) and
            (not self.profileFolded or not profile.areas or not profile.areas.contiguousWidth or
            math.abs(profile.areas.contiguousWidth - rig.width) > 0.001 or
            not report or report.unknownOperation or report.consuming) then return 0 end
    local overlap = CpFieldWorkCoverage and CpFieldWorkCoverage.workOverlap or 0.3
    return math.max(0, math.min(rig.frontMarker - rig.backMarker + rig.width,
            rig.frontMarker - profile.back - overlap))
end

local function checkFacesAtPose(geometry, profile, pose, allowed)
    if not profile or not allowed then return true end
    if profile.areas and #profile.areas > 0 then
        local ok, x, z, reason = CpArcWorkCheck.workAllowed(geometry, profile.areas, pose, allowed, false, true)
        if ok then return true end
        if ok == false then
            return false, {kind = 'boundary', reason = reason or 'work contact', part = 'tool',
                    workContact = true, x = x, z = z}
        end
        return nil, {kind = 'unknown', reason = reason or 'work contact unavailable', part = 'tool'}
    end
    if not profile.faces or #profile.faces == 0 then return true end
    local c, s = math.cos(pose.t), math.sin(pose.t)
    local px, pz = pose.x, -pose.y
    for _, a in ipairs(profile.faces) do
        local w = math.sqrt(a.ax * a.ax + a.az * a.az)
        local h = math.sqrt(a.bx * a.bx + a.bz * a.bz)
        local n, m = math.max(1, math.ceil(w)), math.max(1, math.ceil(h))
        for i = 0, n do
            local u = i / n
            for j = 0, m do
                local v = j / m
                local side = a.x + u * a.ax + v * a.bx
                local along = a.z + u * a.az + v * a.bz
                local wx, wz = px + c * along - s * side, pz - s * along - c * side
                local ok, why = allowed(wx, wz)
                if ok == false then
                    return false, {kind = 'boundary', reason = why or 'work contact', part = 'tool',
                            workContact = true, x = wx, z = wz}
                end
                if ok ~= true then
                    return nil, {kind = 'unknown', reason = why or 'work contact unavailable', part = 'tool'}
                end
            end
        end
    end
    return true
end

-- Check whether the preview profile is a verified contiguous non-consuming span
-- eligible for geometric corner overlap or bounded fixed-obstacle entry preview.
local function hasVerifiedNonConsumingProfile(self)
    local rig, profile = self.rig, self.profile
    if not profile or not profile.back or math.abs(rig.toolOffsetX) > 0.2 then return false end
    local report = profile.areas and profile.areas.report
    if report and (report.unknownOperation or report.consuming) then return false end
    if self.profileFolded or (report and report.folded) then
        if not self.profileFolded or not profile.areas or not profile.areas.contiguousWidth or
                math.abs(profile.areas.contiguousWidth - rig.width) > 0.001 then
            return false
        end
    end
    return true
end

-- Conservative incoming-swath geometric overlap on the outgoing start prefix:
-- only credits distance strictly covered across EVERY outgoing band by the
-- incoming pass up to its actual lift station `lift` (dropping automatically if
-- earlyLift / interrupted finish shortens `lift`), minus a safety overlap margin.
local function cornerGeomOverlap(self, turn, extra, lift)
    if not hasVerifiedNonConsumingProfile(self) then return 0 end
    local rig, profile = self.rig, self.profile
    if rig.backMarker >= 0 or not profile.bands or #profile.bands == 0 or
            not profile.lo or not profile.hi or not turn or not extra or not lift then
        return 0
    end
    local absSin = math.abs(math.sin(turn))
    if absSin < 0.1 or math.abs(turn) >= math.rad(150) then return 0 end
    local c, s = math.cos(turn), math.sin(turn)
    local uStart = -rig.width / 2 - extra
    local dInMax = math.huge
    for _, inBand in ipairs(profile.bands) do
        if inBand.front then
            dInMax = math.min(dInMax, lift + inBand.front)
        end
    end
    if dInMax == math.huge then return 0 end
    local minLim = math.huge
    for _, outBand in ipairs(profile.bands) do
        local samples = {outBand.left, 0.5 * (outBand.left + outBand.right), outBand.right}
        for _, v in ipairs(samples) do
            local uLoSide, uHiSide
            if s > 0 then
                uLoSide, uHiSide = (profile.lo - v * c) / s, (profile.hi - v * c) / s
            else
                uLoSide, uHiSide = (profile.hi - v * c) / s, (profile.lo - v * c) / s
            end
            local uLoLong, uHiLong = -math.huge, math.huge
            if c > 1e-6 then
                uHiLong = (dInMax + v * s) / c
            elseif c < -1e-6 then
                uLoLong = (dInMax + v * s) / c
            elseif -v * s > dInMax then
                uLoLong, uHiLong = math.huge, -math.huge
            end
            local uEnter = math.max(uStart, uLoSide)
            local uTo = math.min(uHiSide, uHiLong)
            local lim = (uLoLong <= uEnter + 1e-4 and uTo > uEnter) and math.max(0, uTo - uStart) or 0
            if lim < minLim then minLim = lim end
            if minLim <= 0 then return 0 end
        end
    end
    local overlap = CpFieldWorkCoverage and CpFieldWorkCoverage.workOverlap or 0.3
    return math.max(0, math.min(rig.width, minLim - overlap))
end

-- Match the live reverse controller's full-entry preference, braking reserve
-- and obstacle classification. Only use the rear reach common to every band.
-- History can increase this allowance at runtime; generation preview adds only
-- proven geometric incoming overlap and (on confirmed fixed obstacles) the same
-- dynamic bounded small-gap cap that runtime AITurn:tryPlanBlockedEntry enforces,
-- always flagging such corners as conditional for live verification.
local function previewEntry(self, goal, heading, turn, extra, lift, exitReach)
    local baseAllow = entryAllowance(self)
    local geomOverlap = cornerGeomOverlap(self, turn, extra, lift)
    local maxSpan = self.rig.frontMarker - self.rig.backMarker + self.rig.width
    local allowance = math.min(maxSpan, baseAllow + geomOverlap)
    local adapter = {geometry=self.geometry, available=self.sweep and self.sweep.available}
    local start = self.vergeStart
    local lastD, savedVerge = -math.huge, start
    adapter.checkPose = function(_, pose, reserve)
        local d = pose and pose.d or 0
        if d < lastD then
            local prev = self.vergeStart
            self.vergeStart = savedVerge
            local ok, hit = checkBody(self, pose, reserve)
            self.vergeStart = prev
            return ok, hit
        end
        savedVerge = self.vergeStart
        lastD = d
        return checkBody(self, pose, reserve)
    end
    if self.allowed and self.profile then
        adapter.checkLowerPose = function(_, pose)
            return checkFacesAtPose(self.geometry, self.profile, pose, self.allowed)
        end
    end
    -- Run ONE single reverse sweep up to `allowance + maxBlockedExcess` (when the
    -- profile is a verified non-consuming span). CpSmartTurnEntry.select always
    -- returns the smallest valid shortening and immediately rejects moving/unknown
    -- hits, so a clear zero-gap stop wins with zero extra budget cost while a
    -- bounded fixed roadside obstacle stays `full corner pending review` instead
    -- of exhausting attemptBudget on a second sweep or degrading to a skewed local corner.
    local maxTotal = allowance
    if hasVerifiedNonConsumingProfile(self) and CpSmartTurnEntry.maxBlockedExcess then
        local rig, profile = self.rig, self.profile
        local workDepth = math.max(0, (profile.front or rig.frontMarker) - (profile.back or rig.backMarker))
        local maxExcess = CpSmartTurnEntry.maxBlockedExcess(rig.width, workDepth)
        if maxExcess > 0 then
            maxTotal = allowance + maxExcess
            if exitReach and exitReach > 0 and extra then
                local uStart = (rig.backMarker < 0 and -rig.width / 2 or rig.width / 2) - extra
                maxTotal = math.min(maxTotal, math.max(allowance, exitReach - uStart - 1.0))
            end
        end
    end
    local yaw = CpMathUtil.angleToGame(heading)
    local shortening, hit = CpSmartTurnEntry.select(adapter, self.pose, goal, yaw, maxTotal, allowance)
    -- The bisection and braking probes do not advance the actual sweep.
    self.vergeStart = start
    if not shortening then
        return nil, hit, false, false
    end
    local usedBlocked = shortening > allowance + 1e-4
    local usedOverlap = not usedBlocked and geomOverlap > 0 and shortening > baseAllow + 1e-4
    return shortening, nil, usedOverlap, usedBlocked
end

-- Reconstruct the *tractor* legs of HeadlandCornerTurnManeuver. PPC's first
-- and last reverse waypoints include offsets for the tool's reference node.
-- They are not the distance that the tractor must drive past the work line.
function CpFieldRouteCheck:headlandRisk(center, incoming, outgoing, earlyLift, reach, approach, liftBuffer)
    if self.samples <= 0 then return end
    local turn = deltaAngle(incoming, outgoing)
    local angle, rig = math.abs(turn), self.rig
    if angle < 0.01 or angle >= math.rad(150) then return end
    local r = rig.requiredRadius
    local tangent = r * math.tan(angle / 2)
    local half = rig.width / 2
    local extra = math.min(2 * rig.width, half * math.abs(math.cos(angle) / math.sin(angle)))
    local lift = liftPosition(self, turn, extra, reach, earlyLift) + (liftBuffer or 0)
    -- The tractor follows the intersection of the offset lines. Their
    -- longitudinal stations move in opposite directions at a corner.
    local stationShift = rig.toolOffsetX*math.tan(turn/2)
    local offset, mid = rig.toolOffsetX/math.cos(turn/2), incoming+turn/2
    local apex = {x=center.x + offset*math.sin(mid), y=center.y - offset*math.cos(mid)}
    self.lastLift, self.lastShortening, self.lastGeomOverlap, self.lastBlockedEntry, self.stage = lift, 0, false, false, 'approach'
    lift = lift - stationShift
    local c, s = math.cos(incoming), math.sin(incoming)
    local lead = math.max(tangent, rig.rigLength - lift)
    -- No artificial straight extension through the previous bend. Keep
    -- the entire reversing leg to the arc start even on a short approach.
    if approach then lead = math.max(tangent, math.min(lead, approach+stationShift)) end
    self:begin(apex.x - lead*c, apex.y - lead*s, incoming)
    -- Obstacles on the approach may already be behind the tractor at lift.
    local beforeLift = math.max(-lead, lift - math.max(2, rig.frontExtent))
    self:move(apex.x + beforeLift*c, apex.y + beforeLift*s, incoming)
    self:probe()
    self:move(apex.x + lift*c, apex.y + lift*s, incoming)
    self:probe()
    if (self.checking or self.reduced) and self.risk ~= CLEAR then return candidateRisk(self) end
    if not self.checking and not self.reduced and not self.smartFinish and not earlyLift and self.risk > CLEAR and
            rig.canReverse and self.raiseMarker < rig.frontMarker - 0.5 then
        -- A late lift may send the tractor far beyond the corner. Compare
        -- one earlier lift without moving the actual work endpoints. At run
        -- time the driver must still track and revisit any uncovered ground.
        local lateRisk = self.risk
        local alternative = self:headlandRisk(center, incoming, outgoing, true, reach, approach)
        return alternative and math.min(lateRisk, alternative) or lateRisk
    end
    if not rig.canReverse then
        -- Manual sharp corners can be driven as forward-only loop turns.
        local pull = lift + half + 0.5
        self:move(apex.x + pull*c, apex.y + pull*s, incoming)
        local start = -half - extra - rig.towLength
        if rig.frontMarker > 0 then start = -rig.frontMarker - rig.towLength end
        self:transfer(apex.x + start*math.cos(outgoing), apex.y + start*math.sin(outgoing), outgoing)
        return candidateRisk(self)
    end
    self.stage = 'turn'
    local x, y = apex.x - tangent*c, apex.y - tangent*s
    self:move(x, y, incoming, -tangent < lift)
    local signedRadius = turn > 0 and r or -r
    local n = math.ceil(math.max(angle / math.rad(5), r * angle))
    for i = 1, math.min(n, self.samples) do
        if self.risk == ISLAND or (self.checking or self.reduced) and self.risk ~= CLEAR then return candidateRisk(self) end
        local t = incoming + turn*i/n
        self:move(x + signedRadius * (math.sin(t) - s), y - signedRadius * (math.cos(t) - c), t)
    end
    c, s = math.cos(outgoing), math.sin(outgoing)
    local pullAheadDist = HeadlandCornerTurnManeuver and HeadlandCornerTurnManeuver.getPullAheadDistance and
            HeadlandCornerTurnManeuver.getPullAheadDistance(rig.towLength, math.deg(angle), false) or
            (2 * rig.towLength + (TurnManeuver and TurnManeuver.forwardBuffer or 3))
    local compactDist = 2 * rig.towLength + (TurnManeuver and TurnManeuver.forwardBuffer or 3)
    local savedPose, savedRisk, savedBlocker, savedVerge = self.pose, self.risk, self.blocker, self.vergeStart
    local pull = tangent + pullAheadDist
    self:move(apex.x + pull*c, apex.y + pull*s, outgoing)
    self:probe()
    if (self.checking or self.reduced) and self.risk ~= CLEAR and pullAheadDist > compactDist + 0.1 then
        -- Mirror CourseTurn:startTurn compact fallback when extra straightening hits a tight edge.
        self.pose, self.risk, self.blocker, self.vergeStart = savedPose, savedRisk, savedBlocker, savedVerge
        pull = tangent + compactDist
        self:move(apex.x + pull*c, apex.y + pull*s, outgoing)
        self:probe()
    end
    if math.abs(deltaAngle(self.pose.tTrailer, outgoing)) > math.rad(8) then
        -- The controller will not start straight backing with a bent hitch.
        if self.risk == CLEAR then self.blocker = 'hitch not straight at reversal' end
        self.risk = math.max(self.risk, EDGE)
    end
    if (self.checking or self.reduced) and self.risk ~= CLEAR then return candidateRisk(self) end
    self.stage = 're-entry'
    local lower = startPosition(self, extra) + stationShift
    local entryVerified = false
    if self.checking and self.smartLower then
        local goal = {x=apex.x + lower*c, z=-apex.y - lower*s}
        local shift, hit, usedOverlap, usedBlocked = previewEntry(self, goal, outgoing, turn, extra, self.lastLift, reach)
        if not shift then
            self.blocker = hit and (hit.reason or hit.kind) or 'entry unavailable'
            if not hit or hit.kind == 'unknown' then return nil end
            return EDGE
        end
        lower, self.lastShortening, self.lastGeomOverlap, self.lastBlockedEntry, entryVerified =
                lower + shift, shift, usedOverlap == true, usedBlocked == true, true
    end
    local prevSkip = self.skipBodyCheck
    self.skipBodyCheck = entryVerified
    self:move(apex.x + lower*c, apex.y + lower*s, outgoing, true)
    self.skipBodyCheck = prevSkip
    if entryVerified and self.checking and self.risk == CLEAR and self[self.checking] > 0 then
        -- previewEntry already swept the reverse leg (including continuous
        -- off-field travel limit) at 0.35 m resolution. Clear any stale
        -- pull-out vergeStart before verifying the exact final pose once.
        self.vergeStart = nil
        local ok, hit = checkBody(self, self.pose)
        if not ok then
            self.risk, self.blocker = EDGE, hit.reason or hit.kind
            self.unchecked = self.unchecked or ok == nil
        end
    elseif self.reduced and not self.smartLower then
        -- When smartLower was skipped due to reduced scene budget, do not
        -- reject via probe() at an unshortened re-entry pose; runtime
        -- CpSmartTurnEntry verifies exact clearance and shortening.
        self:probe()
    end
    if (self.checking or self.reduced) and self.risk == CLEAR and (lower > pull or
            math.abs(deltaAngle(self.pose.tTrailer, outgoing)) > math.rad(3) or
            math.abs(deltaAngle(self.pose.t, outgoing)) > math.rad(3) or
            math.abs((self.pose.x-apex.x)*s - (self.pose.y-apex.y)*c) > 0.2 or
            math.abs((self.pose.x-apex.x)*c + (self.pose.y-apex.y)*s - lower) > 0.2) then
        self.risk, self.blocker = EDGE, 'backing alignment'
    end
    return candidateRisk(self)
end

-- At a fixed lateral coordinate, a section sweeps forward up to its
-- leading edge at lift, and from its trailing edge at lowering. This is
-- independent of the raised tractor's path and the next pass's overlap.
local function edgesAt(faces, side)
    local back, front = math.huge, -math.huge
    local function intersect(x, z, dx, dz)
        if math.abs(dx) < 1e-8 then return end
        local t = (side-x)/dx
        if t < -1e-6 or t > 1+1e-6 then return end
        local d = z + t*dz
        back, front = math.min(back,d), math.max(front,d)
    end
    for _, a in ipairs(faces) do
        intersect(a.x, a.z, a.ax, a.az)
        intersect(a.x, a.z, a.bx, a.bz)
        intersect(a.x+a.ax, a.z+a.az, a.bx, a.bz)
        intersect(a.x+a.bx, a.z+a.bz, a.ax, a.az)
    end
    if back <= front then return back, front end
end

local function checkContacts(corner, rig, profile, allowed, lift, lower, markerPreview)
    local faces = profile and profile.faces
    if not markerPreview and (not faces or #faces == 0) then return nil, 'working profile unavailable' end
    -- Sample every vertex of each section as well as the intervening
    -- strips. Several bars on the same line share one permission query.
    local cuts = {}
    if markerPreview then
        cuts[1], cuts[2] = rig.toolOffsetX-rig.width/2, rig.toolOffsetX+rig.width/2
    else
        for _, a in ipairs(faces) do
            cuts[#cuts+1], cuts[#cuts+2] = a.x, a.x+a.ax
            cuts[#cuts+1], cuts[#cuts+2] = a.x+a.bx, a.x+a.ax+a.bx
        end
    end
    table.sort(cuts)
    local budget, contact = 4096, {}
    local function line(stage, t, side, from, to)
        if to < from then return true end
        local n = math.max(1, math.ceil(to-from))
        budget = budget - n - 1
        if budget < 0 then return nil, 'contact budget' end
        local c, s = math.cos(t), math.sin(t)
        for i = 0, n do
            local d = from + i * (to-from) / n
            local ok, why = allowed(corner.x+d*c-side*s, corner.z-d*s-side*c)
            if not ok then return ok, stage .. ' ' .. tostring(why or 'work restriction') end
            if why ~= 'inert' then contact[stage] = true end
        end
        return true
    end
    for k, x in ipairs(cuts) do
        local span = x - (cuts[k-1] or x)
        local steps = k == 1 and 1 or math.ceil(span)
        if steps > budget then return nil, 'contact budget' end
        for j = 1, steps do
            local lateral = x - span*(1-j/steps)
            local back, front = 0, 0
            if not markerPreview then back, front = edgesAt(faces, lateral) end
            if not back then return nil, 'section edge unavailable' end
            local side = lateral - rig.toolOffsetX
            local ok, why = line('incoming', corner.t, side, -corner.entry, lift+front)
            if not ok then return ok, why end
            ok, why = line('outgoing', corner.u, side, lower+back, corner.exit)
            if not ok then return ok, why end
        end
    end
    if not contact.incoming or not contact.outgoing then return nil, 'no working contact' end
    return true
end

-- The live controller can build a temporary corner from a stored arc.
-- It must apply the same contact test before requesting a guarded turn.
function CpFieldRouteCheck.checkTangents(corner, rig, profile, allowed, smartRaise, smartLower, raiseLate, lowerEarly, plan)
    local turn = deltaAngle(corner.t, corner.u)
    if math.abs(math.sin(turn)) < 0.1 or math.abs(turn) >= math.rad(150) then return false, 'invalid tangents' end
    local extra = math.min(2*rig.width, rig.width/2 * math.abs(math.cos(turn)/math.sin(turn)))
    local policy = {rig=rig, profile=profile, smartFinish=smartRaise and rig.backMarker < 0,
            raiseMarker=raiseLate and rig.backMarker or rig.frontMarker, smartLower=smartLower, lowerEarly=lowerEarly}
    -- Contact and body checks have to agree on one specific stop. Finding a
    -- different acceptable contact at some fraction of the allowance is not
    -- evidence that the selector will actually stop there.
    local lift = plan and plan.lift or liftPosition(policy, turn, extra, corner.exit)
    local lower = startPosition(policy, extra) + (plan and plan.shortening or 0)
    return checkContacts(corner, rig, profile, allowed, lift, lower)
end

-- Use the identical tractor sweep for a generated tangent, an explicit
-- headland waypoint and a temporary corner reconstructed from a saved arc.
-- Lift is the tractor AI node's station along the incoming work line, with
-- zero at the unshifted tangent intersection. It is never a coverage credit.
local function inspectTurn(self, corner)
    local incoming, outgoing, rig = corner.t, corner.u, self.rig
    local turn = deltaAngle(incoming, outgoing)
    local extra = math.min(2*rig.width, rig.width/2 * math.abs(math.cos(turn)/math.sin(turn)))
    local apex = {x=corner.x, y=-corner.z}
    local risk = self:headlandRisk(apex, incoming, outgoing, nil, corner.exit, corner.entry)
    local interrupted
    if risk == EDGE and self.stage == 'approach' and (self.turnBudget > 0 or (self.reduced and self.samples > 0)) and
            self.smartFinish and self.lastLift > extra - rig.width/2 - rig.frontMarker then
        -- An earlier finish must also admit the entire turn from that stop.
        interrupted = self.blocker or 'approach limit'
        self.blocker, self.vergeStart = nil, nil
        risk = self:headlandRisk(apex, incoming, outgoing, true, corner.exit, corner.entry)
    end
    local mapped = self.reduced and self.samples > 0 and self.risk == CLEAR
    if risk ~= CLEAR and not mapped then
        local reason = (self.stage or 'turn') .. ' ' .. tostring(self.blocker or (risk == ISLAND and 'island' or 'turn sweep'))
        if not risk or self.unchecked then return nil, reason end
        return false, reason
    end
    return true, interrupted, {lift=self.lastLift, shortening=self.lastShortening or 0,
            interrupted=interrupted ~= nil, blockedEntry=self.lastBlockedEntry == true}
end

-- Preflight physical and boundary clearance for a runtime headland corner
-- without touching TurnContext scene nodes or the active PPC controller.
function CpFieldRouteCheck.checkCornerClearance(corner, rig, profile, sweep, guard, smartRaise, smartLower, raiseLate, lowerEarly, allowed)
    if not corner or not rig or not sweep or not sweep.available then return nil, 'unavailable rig' end
    if rig.boundaryMode ~= 'outside' and (not guard or guard.invalid) then return nil, 'invalid field geometry' end
    local turn = deltaAngle(corner.t, corner.u)
    if math.abs(math.sin(turn)) < 0.1 or math.abs(turn) >= math.rad(150) then return false, 'invalid tangents' end
    if sweep.reset then sweep:reset() end
    local checker = setmetatable({
        rig = rig,
        radius = math.max(rig.requiredRadius or 0, rig.radius or 0),
        raiseMarker = raiseLate and rig.backMarker or rig.frontMarker,
        smartLower = smartLower == true,
        lowerEarly = lowerEarly == true,
        smartFinish = smartRaise and rig.backMarker < 0 or false,
        profile = profile,
        allowed = allowed,
        sweep = sweep,
        guard = guard,
        geometry = sweep.geometry,
        samples = 2400,
        probes = 0,
        turns = 0,
        turnBudget = 600,
        checking = 'turnBudget',
        holes = {},
        corner = function() end
    }, CpFieldRouteCheck)
    local ok, clear, why, plan = pcall(inspectTurn, checker, corner)
    if not ok then return nil, tostring(clear) end
    if not clear then return clear, why end
    -- A final sample can arrive slightly after the exact projected join.
    -- Only give the braking controller that room if the longer approach,
    -- the return from it, and the same entry all fit. Never move the target
    -- used for measuring coverage or extend a forced early finish.
    plan.stopLift = plan.lift
    if checker.smartFinish and not plan.interrupted and not plan.blockedEntry and allowed and profile and rig.canReverse then
        local function verifyBuffer()
            local apex = {x=corner.x,y=-corner.z}
            checker.blocker, checker.vergeStart = nil, nil
            local risk = checker:headlandRisk(apex,corner.t,corner.u,nil,corner.exit,corner.entry,0.35)
            if risk ~= CLEAR or math.abs(checker.lastShortening-plan.shortening) > 0.001 then return false end
            return CpFieldRouteCheck.checkTangents(corner,rig,profile,allowed,smartRaise,smartLower,raiseLate,
                    lowerEarly,{lift=checker.lastLift,shortening=plan.shortening})
        end
        local measured, fits = pcall(verifyBuffer)
        if measured and fits then plan.stopLift = checker.lastLift end
    end
    return true, plan.shortening, plan
end

local function checkCorner(self, apex, entry, exit)
    local incoming, outgoing = entry:getHeading(), exit:getHeading()
    local turn, rig = deltaAngle(incoming, outgoing), self.rig
    local extra = math.min(2*rig.width, rig.width/2 * math.abs(math.cos(turn)/math.sin(turn)))
    local corner = {x=apex.x, z=-apex.y, t=incoming, u=outgoing,
            entry=(apex-entry:vertex()):length(), exit=(exit:vertex(exit.ix+1)-apex):length()}
    local clear, interrupted, plan = inspectTurn(self, corner)
    if not clear then return clear, interrupted end
    local lift, lower = plan.lift, startPosition(self, extra) + plan.shortening
    if not self.profile then
        -- The full raised rig has already been swept. Without measured
        -- faces only check the nominal work lines defined by TurnContext.
        -- The distance between AI markers is not a working rectangle.
        if rig.frontMarker <= rig.backMarker then return nil, 'no usable markers' end
        local shift = rig.backMarker < 0 and -rig.width/2 or rig.width/2
        lift, lower = shift + extra, shift - extra
    end
    local ok, why = checkContacts(corner, rig, self.profile, self.allowed, lift, lower, not self.profile)
    if not ok then return ok, why end
    if self.reduced then return true, self.profile and 'map only (scene budget)' or 'map and AI markers only', true end
    if not self.profile then return true, 'AI markers only', true end
    if self.profileFolded then return true, 'folded preview only', true end
    if interrupted then return true, 'limited finish (' .. tostring(interrupted) .. ')', true end
    if self.lastBlockedEntry then
        return true, string.format('bounded blocked entry %.2f m', self.lastShortening), true
    end
    if self.lastGeomOverlap then
        return true, string.format('shortened entry %.2f m (corner overlap)', self.lastShortening), true
    end
    if self.lastShortening > 0 then
        return true, string.format('shortened entry %.2f m', self.lastShortening), true
    end
    return true
end

local TURN_ATTEMPT_BUDGET = 320

function CpFieldRouteCheck:backingBend(apex, entry, exit, attemptBudget)
    if self.samples <= 0 then return nil, 'geometry budget' end
    -- Reserve scarce scene queries for complete candidates. Beyond this
    -- budget still check the mapped sweep and actual working permissions.
    self.reduced = self.turnBudget <= 0
    local savedReserve = 0
    if not self.reduced then
        local limit = attemptBudget and math.max(1, math.floor(attemptBudget)) or TURN_ATTEMPT_BUDGET
        if self.turnBudget > limit then
            savedReserve = self.turnBudget - limit
            self.turnBudget = limit
        end
    end
    self.checking, self.blocker, self.vergeStart, self.skipBodyCheck = not self.reduced and 'turnBudget', nil, nil, nil
    local ok, clear, reason, conditional = pcall(checkCorner, self, apex, entry, exit)
    self.checking, self.reduced, self.skipBodyCheck = nil, nil, nil
    self.turnBudget = self.turnBudget + savedReserve
    if not ok then return nil, tostring(clear) end
    return clear, reason, conditional
end

-- A rounded work path must also clear the corner while the rear of the tool
-- is still swinging out on the straight following the last arc vertex.
function CpFieldRouteCheck:arcRisk(entry, exit, arc)
    if self.samples <= 0 then return end
    local first, last = entry:getBase(), exit:getBase()
    self:begin(first.x, first.y, entry:getHeading())
    local mid = math.ceil(#arc / 2)
    for i, v in ipairs(arc) do
        local a, b = arc[i-1] or first, arc[i+1] or last
        self:move(v.x, v.y, math.atan2(b.y-a.y, b.x-a.x))
        if self.risk == ISLAND then return ISLAND end
        if i == mid then self:probe() end
    end
    self:move(last.x, last.y, exit:getHeading())
    self:probe()
    local follow = last + math.max(self.rig.towLength, -self.rig.backMarker) * exit.slope
    self:move(follow.x, follow.y, exit:getHeading())
    return candidateRisk(self)
end

local function at(v, t, d)
    return v.x + d*math.cos(t), v.y + d*math.sin(t)
end

-- Finishing is checked separately: an obstruction before the lift point cannot
-- be solved by skipping directly to the next row. Preserve both work endpoints.
function CpFieldRouteCheck:rowEnd(v, nextV, mayRoute)
    local t, rig = v:getEntryHeading(), self.rig
    local x, y = at(v, t, -self.raiseMarker)
    local sx, sy = at(v, t, -self.raiseMarker - math.max(5, rig.rigLength))
    self:begin(sx, sy, t)
    self:move(x, y, t)
    self:probe()
    local finishRisk = self.risk
    local a, b = v:getAttributes(), nextV and nextV:getAttributes()
    if not b or not b:isRowStart() or b:isOnConnectingPath() or a:shouldUsePathfinderToNextWaypoint()
            or b:shouldUsePathfinderToThisWaypoint() or self.samples <= 0 then
        return finishRisk
    end
    local out = nextV:getExitHeading()
    local approach = rig.towLength > 0 and -math.abs(rig.frontMarker) or math.min(0, -rig.frontMarker)
    local ex, ey = at(nextV, out, approach)
    local distance = math.sqrt((ex-x)^2 + (ey-y)^2)
    -- Long transfers are already the runtime pathfinder's responsibility.
    local followed = distance <= 4 * math.max(self.radius, rig.width) and self:transfer(ex, ey, out)
    if followed and self.risk == ISLAND then
        -- Use existing serialized connectors only for confirmed mapped
        -- obstructions. A field edge alone may be solved with a K-turn.
        if mayRoute and not a:isOnConnectingPath() and not a:isIslandBypass() and not b:isIslandBypass() then
            a:setUsePathfinderToNextWaypoint()
            b:setUsePathfinderToThisWaypoint()
            self.connections = self.connections + 1
        end
        return ISLAND
    end
    if followed then
        -- Keep the hitch angle and previous footprint into the next row.
        self.risk = CLEAR
    else
        self:begin(ex, ey, out)
    end
    local lx, ly = at(nextV, out, -rig.frontMarker)
    self:move(lx, ly, out)
    self:probe()
    return math.max(finishRisk, self.risk)
end

-- Connection and island bypasses can shorten an originally straight leg.
-- Stop tracing at the next transfer, pass or change of direction.
local function outgoingReach(path, ix, width)
    local v, reach = path[ix], 0
    local t = v:getExitHeading()
    local c, s = math.cos(t), math.sin(t)
    for i = ix, math.min(#path-1, ix+95) do
        local p, q = path[i], path[i+1]
        local a, b = p:getAttributes(), q:getAttributes()
        if a:shouldUsePathfinderToNextWaypoint() or b:shouldUsePathfinderToThisWaypoint() or
                b:isOnConnectingPath() or b:isHeadlandTransition() or b:isIslandBypass() or
                a:getHeadlandPassNumber() ~= b:getHeadlandPassNumber() then break end
        local x,y = q.x-v.x, q.y-v.y
        local d = x*c + y*s
        if d <= reach or math.abs(x*s-y*c) > 0.01 then break end
        reach = d
        if b:isHeadlandTurn() then reach = reach-width/2 break end
        if reach > 2*width then break end
    end
    if reach > 0 then return reach end
end

-- Include late passes even after the per-corner trace limit. Keep one
-- summary per generation, with bounded output on highly irregular maps.
local function summary(counts)
    local keys, result = {}, {}
    for key in pairs(counts) do keys[#keys+1] = key end
    table.sort(keys, function(a,b)
        if counts[a] == counts[b] then return a < b end
        return counts[a] > counts[b]
    end)
    for i = 1, math.min(8,#keys) do
        local key = keys[i]
        result[i] = string.format('%s=%d', string.sub(key,1,100), counts[key])
    end
    if #keys > 8 then result[9] = string.format('+%d other reasons', #keys-8) end
    return #result > 0 and table.concat(result, ', ') or 'none'
end

-- Spend the final audit budget on maneuver sites first. Sample ordinary
-- working segments with what remains, carrying trailer heading along each row.
function CpFieldRouteCheck:review(path, mayRoute)
    if self.decisions then
        CpUtil.infoVehicle(self.vehicle, 'Bend candidates: %s. Rejections: %s',
                summary(self.decisions), summary(self.reasons))
    end
    -- Reserve part of the same 14k samples / 48 scene queries for ordinary
    -- work edges, even when the field has dozens of turns.
    self.samples, self.probes, self.turns, self.connections = 12000, 40, 96, 0
    local worst, first, reason = CLEAR, nil, nil
    local function record(ix, risk, detail)
        if not risk or risk <= CLEAR then return end
        local code = risk == ISLAND and 'island' or risk == OBJECT and 'stationary' or detail or 'boundary'
        -- A folded or budget-limited preview has less evidence than a
        -- measured conflict. Keep the first site of equal severity.
        if risk > worst or risk == worst and reason == 'review' and code ~= 'review' then
            worst, first, reason = risk, ix, code
        end
    end
    for i, v in ipairs(path) do
        local a = v:getAttributes()
        if a.clearanceRisk then record(i, a.clearanceRisk, 'review') end
        if self.samples > 0 and a:isRowEnd() then
            record(i, self:rowEnd(v, path[i+1], mayRoute))
        elseif self.samples > 0 and a:isHeadlandTurn() and i > 1 and i < #path then
            local reach = self.smartFinish and outgoingReach(path, i, self.rig.width)
            record(i, self:headlandRisk(v, v:getEntryHeading(), v:getExitHeading(), nil, reach))
        end
    end
    self.samples, self.probes = self.samples + 2000, self.probes + 8
    local stride = math.max(1, math.floor(#path / self.probes))
    local continuing, probeAt = false, math.ceil(stride / 2)
    for i = 1, #path - 1 do
        if self.samples <= 0 then break end
        local a, b = path[i]:getAttributes(), path[i+1]:getAttributes()
        if a:isRowEnd() or a:shouldUsePathfinderToNextWaypoint() or b:shouldUsePathfinderToThisWaypoint()
                or b:isRowStart() or a:isOnConnectingPath() or b:isOnConnectingPath()
                or b:isHeadlandTurn() or b:isRowEnd() then
            continuing = false
        else
            local v, nextV = path[i], path[i+1]
            if not continuing then self:begin(v.x, v.y, v:getExitHeading()) end
            self:move(nextV.x, nextV.y, nextV:getExitHeading())
            if self.probes > 0 and (i >= probeAt or (self.overhang and i >= probeAt - stride / 3)) then
                self:probe()
                probeAt = i + stride
            end
            if self.risk >= OBJECT then record(i, self.risk) end
            continuing = self.risk < OBJECT
        end
    end
    return first, worst, self.connections, reason
end
