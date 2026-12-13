--- Per-job record of interrupted work on the original course. Never infer
--- coverage from the tractor's position or the distance to a lift marker.
---@class CpFieldWorkCoverage
CpFieldWorkCoverage = CpObject()

local historySize, sampleDistance = 256, 0.2
-- Use the same minimum strip in the measured profile and in the history.
local stripEpsilon, maxFrameTravel, maxFrameTime = 1e-6, 1.5, 500
local maxGaps, maxLength, maxAttempts = 16, 60, 2
local cellLength, cellWidth = 0.4, 0.5
local workOverlap = 0.3
-- The entire overlap is on the side approached by the incoming pass.
-- It changes neither work-line positions nor physical or collision widths.
local joinFraction, maxPredictionProbes = 0.10, 1536
CpFieldWorkCoverage.joinFraction = joinFraction
CpFieldWorkCoverage.workOverlap = workOverlap

function CpFieldWorkCoverage:init(vehicle, course, width)
    self.vehicle, self.course, self.width = vehicle, course, width
    self.history, self.latest = {}, 0
    self.gaps, self.recorded = {}, {}
    self.unresolved = 0
    self.attemptsLeft = maxGaps * maxAttempts
    self.processedSources, self.processedSourcesSignature = {}, nil
end

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function validNode(node)
    return type(node) == 'number' and node > 0 and entityExists(node)
end


-- Signed distance along the original, unshifted work line. Project all four
-- vertices to limit the cell checks to the part crossed by this work area.
local function along(area, line)
    local start = (area.x - line.x) * line.dx + (area.z - line.z) * line.dz
    local a = area.ax * line.dx + area.az * line.dz
    local b = area.bx * line.dx + area.bz * line.dz
    return start + math.min(a, 0) + math.min(b, 0), start + math.max(a, 0) + math.max(b, 0)
end

local function credit(gap, areas)
    for _, area in ipairs(areas) do
        local bit = area.verified and gap.kinds[area.kind]
        local low, high = along(area, gap)
        local first = math.max(1, math.ceil(low / gap.step + 0.5))
        local last = math.min(#gap.rows, math.floor(high / gap.step + 0.5))
        local cross = (area.x - gap.x) * gap.dz - (area.z - gap.z) * gap.dx
        local a = area.ax * gap.dz - area.az * gap.dx
        local b = area.bx * gap.dz - area.bz * gap.dx
        local mid = (gap.columns + 1) / 2
        local left = math.max(1, math.ceil(mid + (cross + math.min(a, 0) + math.min(b, 0)) / gap.spacing))
        local right = math.min(gap.columns, math.floor(mid + (cross + math.max(a, 0) + math.max(b, 0)) / gap.spacing))
        for i = first, last do
            local row = gap.rows[i]
            if bit and row.remaining > 0 and left <= right then
                for j = left, right do
                    -- Rolling cannot certify seeding, even on a combination tool.
                    if math.floor((row[j] or 0) / bit) % 2 == 0 then
                        local side = (j - mid) * gap.spacing
                        local x = row.x + side * gap.dz - area.x
                        local z = row.z - side * gap.dx - area.z
                        local u = (x * area.bz - z * area.bx) / area.det
                        local v = (z * area.ax - x * area.az) / area.det
                        if u >= 0 and u <= 1 and v >= 0 and v <= 1 then
                            row[j] = (row[j] or 0) + bit
                            row.remaining, gap.remaining = row.remaining - 1, gap.remaining - 1
                        end
                    end
                end
            end
        end
    end
end

local function creditPrediction(gap, areas)
    for _, area in ipairs(areas) do
        local low, high = along(area, gap)
        if area.verified and high >= 0 and low <= gap.step * #gap.rows then
            for _, point in ipairs(gap.probes) do
                if not point.done and point.kind == area.kind then
                    local x, z = point.x - area.x, point.z - area.z
                    local u = (x * area.bz - z * area.bx) / area.det
                    local v = (z * area.ax - x * area.az) / area.det
                    if u >= 0 and u <= 1 and v >= 0 and v <= 1 then
                        point.done = true
                        local row = gap.rows[point.row or 1]
                        row.remaining = row.remaining - 1
                        gap.remaining = gap.remaining - 1
                    end
                end
            end
        end
    end
end

local function knownOutside(x, z)
    if not CpFieldUtil or not CpFieldUtil.isOnField or not CpFieldBoundaryGuard or
            not CpFieldBoundaryGuard.onField then return false end
    local ok, value = pcall(CpFieldUtil.isOnField, x, z)
    return ok and CpFieldBoundaryGuard.onField(value) == false
end

local shadowSampleFractions = {0.1, 0.5, 0.9}

local function areaStrictlyOffField(area)
    local x, z = area.x, area.z
    local ax, az, bx, bz = area.ax, area.az, area.bx, area.bz
    return knownOutside(x, z)
            and knownOutside(x + ax, z + az)
            and knownOutside(x + bx, z + bz)
            and knownOutside(x + ax + bx, z + az + bz)
            and knownOutside(x + 0.5 * (ax + bx), z + 0.5 * (az + bz))
end

local currentProfile, section, projectArea, seamTolerance, byStart

local function sourceKey(area)
    if area and area.source then
        return tostring(area.source) .. ':' .. tostring(area.kind)
    end
end

local function clearProfile(self)
    self.profile, self.workFront, self.workBack = nil, nil, nil
    self.processedSources, self.processedSourcesSignature = {}, nil
end

-- An active, non-consuming rear or overlapping bar can traverse soil already
-- worked by leading bar(s) of the exact same operation and therefore report
-- processed == false. Admit it to the working-geometry profile only when the
-- merged union of leading processed bars of the same kind spans it laterally
-- (within bounded hitch-yaw shift for straight rigs), never for dead wings.
local function shadowedByProcessed(area, axis, processedList, seamTol)
    if not processedList or #processedList == 0 then return false end
    local u = projectArea(area, axis)
    local uLo = u.x + math.min(0, u.ax) + math.min(0, u.bx)
    local uHi = u.x + math.max(0, u.ax) + math.max(0, u.bx)
    local uWidth = uHi - uLo
    if not finite(uWidth) or uWidth <= stripEpsilon then return false end
    local uLow, uHigh = along(area, axis)
    local spans, maxDz = {}, 0
    for _, p in ipairs(processedList) do
        local ovLo, ovHi = math.max(uLo, p.lo), math.min(uHi, p.hi)
        if ovHi > ovLo + stripEpsilon then
            local ovW = ovHi - ovLo
            local leads, checked = p.high >= uHigh - 0.05, false
            if leads then
                for _, t in ipairs(shadowSampleFractions) do
                    local xSample = ovLo + t * ovW
                    local _, pMaxZ = section(p, xSample)
                    local uMinZ, uMaxZ = section(u, xSample)
                    if pMaxZ and uMinZ and uMaxZ then
                        checked = true
                        -- Allow angled/chevron leading gangs whose inner edge overlaps the
                        -- front of a rear bar, while strictly rejecting rear bars behind u.
                        if pMaxZ < uMinZ - 0.05 then
                            leads = false
                            break
                        end
                    end
                end
            end
            if leads then
                spans[#spans + 1] = {p.lo, p.hi}
                maxDz = math.max(maxDz, math.max(0, p.high - uLow))
            end
        end
    end
    if #spans == 0 then return false end
    table.sort(spans, byStart)
    local coveredLo, coveredHi = spans[1][1], spans[1][2]
    local runLo, runHi = math.max(uLo, spans[1][1]), math.min(uHi, spans[1][2])
    local actualOverlap = runHi > runLo and (runHi - runLo) or 0
    for i = 2, #spans do
        local sLo, sHi = spans[i][1], spans[i][2]
        if sLo > coveredHi + seamTol + stripEpsilon then
            return false
        end
        coveredHi = math.max(coveredHi, sHi)
        local cLo, cHi = math.max(uLo, sLo), math.min(uHi, sHi)
        if cHi > cLo then
            if cLo > runHi then
                actualOverlap = actualOverlap + (cHi - cLo)
                runLo, runHi = cLo, cHi
            elseif cHi > runHi then
                actualOverlap = actualOverlap + (cHi - runHi)
                runHi = cHi
            end
        end
    end
    local leftOverhang = math.max(0, coveredLo - uLo)
    local rightOverhang = math.max(0, uHi - coveredHi)
    -- Straight rigs allow up to 3 deg hitch yaw, shifting staggered rear rows
    -- laterally to one side by at most dz * sin(3 deg). Rear finishing/closing
    -- bars may also overhang symmetrically by up to 12 cm per side without being
    -- a wider unshadowed implement.
    local yawShift = math.min(0.75, maxDz * math.sin(math.rad(3)))
    local edgeTol = math.max(0.12, yawShift + 0.02)
    if leftOverhang > edgeTol or rightOverhang > edgeTol then return false end
    if leftOverhang > 0.12 and rightOverhang > 0.12 then return false end
    if leftOverhang + rightOverhang > math.max(0.24, yawShift + 0.04) then return false end
    if actualOverlap < uWidth * 0.8 then return false end
    return true
end

local function buildProjectedSnapshot(areas, axis)
    local snap = {}
    local axX, axZ, c, s = axis.x, axis.z, axis.dz, axis.dx
    for i = 1, #areas do
        local area = areas[i]
        if area.verified then
            local x, z = area.x - axX, area.z - axZ
            snap[#snap + 1] = {
                kind = area.kind,
                x = x * c - z * s, z = x * s + z * c,
                ax = area.ax * c - area.az * s, az = area.ax * s + area.az * c,
                bx = area.bx * c - area.bz * s, bz = area.bx * s + area.bz * c,
            }
        end
    end
    return snap
end

local function matchesProjectedSnapshot(snap, areas, axis)
    if not snap then return false end
    local axX, axZ, c, s = axis.x, axis.z, axis.dz, axis.dx
    local k = 0
    for i = 1, #areas do
        local area = areas[i]
        if area.verified then
            k = k + 1
            local ref = snap[k]
            if not ref or ref.kind ~= area.kind then return false end
            local x, z = area.x - axX, area.z - axZ
            if math.abs((x * c - z * s) - ref.x) > 5e-4 or
                    math.abs((x * s + z * c) - ref.z) > 5e-4 or
                    math.abs((area.ax * c - area.az * s) - ref.ax) > 5e-4 or
                    math.abs((area.ax * s + area.az * c) - ref.az) > 5e-4 or
                    math.abs((area.bx * c - area.bz * s) - ref.bx) > 5e-4 or
                    math.abs((area.bx * s + area.bz * c) - ref.bz) > 5e-4 then
                return false
            end
        end
    end
    return k == #snap
end

local function kindsEqual(a, b)
    if a == b then return true end
    if not a or not b then return false end
    for k, v in pairs(a) do if b[k] ~= v then return false end end
    for k, v in pairs(b) do if a[k] ~= v then return false end end
    return true
end

-- An implement may have moved a few centimetres since the last sample
-- when braking ended. The processing flag can linger after a lift. Only
-- a fresh processing timestamp on the same active bar can close this gap.
local function finalContacts(areas, previous, time)
    for _, area in ipairs(areas) do
        local fresh = false
        if area.source and area.verified and area.processedAt == time then
            for _, old in ipairs(previous.areas) do
                if old.source == area.source and old.kind == area.kind and old.verified and
                        finite(old.processedAt) and old.processedAt < time then
                    fresh = true
                    break
                end
            end
        end
        if not fresh then return false end
    end
    return true
end

--- Called during real work, row finishing and makeup. Snapshots contain no
--- node references so lifting, folding or changing course cannot move them.
function CpFieldWorkCoverage:observe()
    local stopped = AIUtil.isStopped(self.vehicle)
    local recent = self.lastObservedAt and g_time >= self.lastObservedAt and g_time - self.lastObservedAt <= maxFrameTime
    local final = stopped and self.lastContinuous and not self.reverseSince and recent and
            g_currentMission and finite(g_currentMission.time)
    if (stopped and not final) or (self.inactiveUntil and g_time < self.inactiveUntil) then
        self.lastContinuous = false
        return
    end
    if AIUtil.isReversing(self.vehicle) then
        self.lastContinuous = false
        self.reverseSince = self.reverseSince or g_currentMission.time
    else
        self.reverseSince = nil
    end
    local direction = self.vehicle:getAIDirectionNode()
    local x, _, z = getWorldTranslation(direction)
    local previous = self.history[self.latest]
    local travel2 = previous and ((previous.x - x)^2 + (previous.z - z)^2)
    if final then
        self.lastContinuous = false
        if self.reverseSince or not travel2 or travel2 <= 0.001^2 or travel2 >= sampleDistance^2 then return end
        local dx, _, dz = localDirectionToWorld(direction, 0, 0, 1)
        if (x-previous.x)*dx + (z-previous.z)*dz <= 0 then return end
    elseif travel2 and travel2 < sampleDistance^2 then return end
    local areas, kinds, straight, consuming, report = CpActiveWorkAreas.capture(self.vehicle, self.reverseSince)
    if final and (not straight or not finalContacts(areas, previous, g_currentMission.time)) then return end
    if #areas == 0 then
        currentProfile(self)
        self.inactiveUntil = g_time + 50
        self.lastContinuous = false
        return
    end
    if not self.reverseSince then self.kinds = kinds end
    local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle)
    if not sigReady or not sig then
        clearProfile(self)
    else
        if self.processedSourcesSignature ~= sig then
            self.processedSources, self.processedSourcesSignature = {}, sig
        end
        if self.profile and self.profile.signature ~= sig then
            self.profile, self.workFront, self.workBack = nil, nil, nil
        end
        if not self.reverseSince and report and report.complete and not report.unknownOperation and not report.folded then
            for _, area in ipairs(areas) do
                local key = area.verified and sourceKey(area)
                if key then self.processedSources[key] = true end
            end
        end
    end
    local continuous = (final or self.lastContinuous == true) and previous ~= nil and recent and
            (previous.x - x)^2 + (previous.z - z)^2 <= maxFrameTravel^2
    local seamEligible = not consuming and not self.reverseSince and report and report.fullProcessed
            and (report.disabled or 0) == 0
    if straight and not self.reverseSince then
        local dx, _, dz = localDirectionToWorld(direction, 0, 0, 1)
        local norm = math.sqrt(dx * dx + dz * dz)
        if norm > 0.01 then
            local invNorm = 1 / norm
            local axis = self._axisScratch
            if not axis then
                axis = {}
                self._axisScratch = axis
            end
            axis.x, axis.z, axis.dx, axis.dz = x, z, dx * invNorm, dz * invNorm
            local fullContact = report and report.fullProcessed == true
            local existing = self.profile and sigReady and sig and self.profile.signature == sig and self.profile or nil
            -- Fast path: an existing fullContact profile for the same signature is never
            -- downgraded by a partial-contact frame as long as verified areas span non-zero depth.
            local skipProfileBuild = false
            if existing and existing.fullContact and not fullContact then
                local front, back = -math.huge, math.huge
                for i = 1, #areas do
                    local area = areas[i]
                    if area.verified then
                        local low, high = along(area, axis)
                        front, back = math.max(front, high), math.min(back, low)
                    end
                end
                if front > back then
                    skipProfileBuild = true
                end
            end
            if not skipProfileBuild then
                local profileAreas
                if fullContact then
                    profileAreas = areas
                elseif report and report.activeAreas then
                    local processedByKind = {}
                    local function addShadowCaster(area)
                        local p = projectArea(area, axis)
                        p.lo = p.x + math.min(0, p.ax) + math.min(0, p.bx)
                        p.hi = p.x + math.max(0, p.ax) + math.max(0, p.bx)
                        p.low, p.high = along(area, axis)
                        local list = processedByKind[area.kind] or {}
                        list[#list + 1] = p
                        processedByKind[area.kind] = list
                    end
                    local admitted = {}
                    for i, area in ipairs(report.activeAreas) do
                        local key = sourceKey(area)
                        if area.processed or (not area.consumes and (
                                (area.fieldLimited and areaStrictlyOffField(area)) or
                                (sigReady and sig and key and self.processedSources[key]))) then
                            admitted[i] = true
                            if not area.consumes then addShadowCaster(area) end
                        end
                    end
                    local seamTol = (report.disabled or 0) == 0 and seamTolerance(self.width) or 0
                    -- Multi-row chaining: row 1 can shadow row 2, and admitted rows 1+2 can shadow row 3.
                    for _ = 1, 3 do
                        local addedAny = false
                        for i, area in ipairs(report.activeAreas) do
                            if not admitted[i] and not area.consumes and
                                    shadowedByProcessed(area, axis, processedByKind[area.kind], seamTol) then
                                admitted[i] = true
                                addShadowCaster(area)
                                addedAny = true
                            end
                        end
                        if not addedAny then break end
                    end
                    profileAreas = {}
                    for i, area in ipairs(report.activeAreas) do
                        if admitted[i] then
                            profileAreas[#profileAreas + 1] = area
                        end
                    end
                else
                    profileAreas = areas
                end
                local front, back = -math.huge, math.huge
                for i = 1, #profileAreas do
                    local area = profileAreas[i]
                    if area.verified then
                        local low, high = along(area, axis)
                        front, back = math.max(front, high), math.min(back, low)
                    end
                end
                local signature = front > back and sigReady and sig or nil
                if signature then
                    local profileSeamEligible = not consuming and not self.reverseSince and report and report.complete
                            and (report.disabled or 0) == 0 and (fullContact or
                            (report.activeAreas ~= nil and #profileAreas == #report.activeAreas))
                    -- Skip redundant makeBands allocation/clipping when rig signature, contact flags,
                    -- and projected local work-area geometry are unchanged since the cached profile.
                    if existing and existing.fullContact == fullContact and
                            existing.consuming == consuming and existing.seamEligible == profileSeamEligible and
                            #profileAreas == #existing.areas and kindsEqual(existing.kinds, kinds) and
                            matchesProjectedSnapshot(existing._projected, profileAreas, axis) then
                        self.workFront, self.workBack = front, back
                    else
                        local storedAxis = {x = axis.x, z = axis.z, dx = axis.dx, dz = axis.dz}
                        local candidate = {axis = storedAxis, areas = profileAreas, kinds = kinds, consuming = consuming,
                                signature = signature, seamEligible = profileSeamEligible, fullContact = fullContact}
                        local validBands, candFront, candBack = CpFieldWorkCoverage.makeBands(candidate, self.width)
                        if validBands then
                            candidate.bandFront, candidate.bandBack = candFront, candBack
                            local keepExisting = false
                            if existing and not fullContact then
                                if existing.fullContact then
                                    keepExisting = true
                                elseif #profileAreas < #existing.areas or
                                        candBack > (existing.bandBack or math.huge) + 0.05 or
                                        candFront < (existing.bandFront or -math.huge) - 0.05 or
                                        back > (self.workBack or math.huge) + 0.05 or
                                        front < (self.workFront or -math.huge) - 0.05 then
                                    keepExisting = true
                                end
                            end
                            if not keepExisting then
                                candidate._projected = buildProjectedSnapshot(profileAreas, storedAxis)
                                self.workFront, self.workBack = front, back
                                self.profile = candidate
                            end
                        elseif self.profile and self.profile.signature ~= signature then
                            self.profile, self.workFront, self.workBack = nil, nil, nil
                        end
                    end
                else
                    self.profile, self.workFront, self.workBack = nil, nil, nil
                end
            end
        end
    end
    self.lastObservedX, self.lastObservedZ, self.lastObservedAt = x, z, g_time
    self.lastContinuous = not stopped and not self.reverseSince
    local inertAreas
    if report and report.partialContact and report.activeAreas then
        for _, area in ipairs(report.activeAreas) do
            if not area.processed and area.fieldLimited then
                inertAreas = inertAreas or {}
                inertAreas[#inertAreas + 1] = area
            end
        end
    end
    self.latest = self.latest % historySize + 1
    local slot = self.history[self.latest]
    if slot then
        slot.x, slot.z, slot.areas, slot.inertAreas = x, z, areas, inertAreas
        slot.continuous, slot.seamEligible = continuous, seamEligible
    else
        self.history[self.latest] = {x = x, z = z, areas = areas, inertAreas = inertAreas,
                continuous = continuous, seamEligible = seamEligible}
    end
    for i = #self.gaps, 1, -1 do
        local gap = self.gaps[i]
        if not gap.ground then
            if gap.probes then creditPrediction(gap, areas) else credit(gap, areas) end
        end
        if not gap.ground and gap.remaining == 0 then
            CpUtil.infoVehicle(self.vehicle, 'Work gap at waypoint %d covered by active tools', gap.endIx)
            table.remove(self.gaps, i)
        end
    end
end

function currentProfile(self)
    if self.profile or self.processedSourcesSignature then
        local sig, ready = CpActiveWorkAreas.signature(self.vehicle)
        if not ready or not sig then
            clearProfile(self)
        else
            if self.profile and self.profile.signature ~= sig then
                self.profile, self.workFront, self.workBack = nil, nil, nil
            end
            if self.processedSourcesSignature and self.processedSourcesSignature ~= sig then
                self.processedSources, self.processedSourcesSignature = {}, nil
            end
        end
    end
    return self.profile
end

--- Signed longitudinal extents of active work areas, excluding marker estimates.
function CpFieldWorkCoverage:getWorkingExtents()
    currentProfile(self)
    return self.workFront, self.workBack
end

-- Smart timing uses continuous intervals, not the coarser makeup grid.
-- For each lateral band, clip the two edges against each parallelogram.
-- Convexity guarantees the whole rectangle between the common limits lies
-- inside the active area. Never credit space between disconnected sections.
local function clip(base, slope, lo, hi)
    if math.abs(slope) < 1e-8 then
        if base < -1e-5 or base > 1.00001 then return end
        return lo, hi
    end
    local a, b = -base / slope, (1 - base) / slope
    lo, hi = math.max(lo, math.min(a, b)), math.min(hi, math.max(a, b))
    if lo <= hi then return lo, hi end
    -- Opposite half-planes can round the same rotated vertex to opposite
    -- sides. Keep a point for building the profile, never a worked interval.
    if lo - hi < 1e-8 then return lo, lo end
end

function section(a, x)
    local d = (x - a.x) / a.det
    local lo, hi = clip(d * a.bz, -a.bx / a.det, -math.huge, math.huge)
    if not lo then return end
    lo, hi = clip(-d * a.az, a.ax / a.det, lo, hi)
    if lo then return a.z + lo, a.z + hi end
end

function projectArea(area, axis)
    local x, z = area.x - axis.x, area.z - axis.z
    local c, s = axis.dz, axis.dx
    return {x = x*c - z*s, z = x*s + z*c, det = area.det,
        ax = area.ax*c - area.az*s, az = area.ax*s + area.az*c,
        bx = area.bx*c - area.bz*s, bz = area.bx*s + area.bz*c}
end

local function axisAt(node)
    if not validNode(node) then return end
    local x, _, z = getWorldTranslation(node)
    local dx, _, dz = localDirectionToWorld(node, 0, 0, 1)
    local norm = math.sqrt(dx * dx + dz * dz)
    if norm > 0.01 then return {x = x, z = z, dx = dx / norm, dz = dz / norm} end
end

function seamTolerance(width)
    return math.min(0.06, workOverlap / 3, width * 0.02)
end

local function makeBands(profile, width, center)
    if not profile or not finite(width) or width <= 0 or #profile.areas > 32 then return end
    local measureSwath = center ~= nil
    center = center or 0
    local bands, cuts = {}, {}
    -- Horizontal projection on slopes, a small yaw and hitch play move the
    -- outer edges. Allow at most 1/3 of the overlap for lateral drift, only
    -- if the measured working span itself is effectively full width. Never
    -- bridge a missing interior section. The longitudinal reserve is separate.
    local allowance = math.min(workOverlap / 3, width * 0.02)
    local half = width / 2 - allowance
    local count = math.min(32, 2 * math.ceil(width))
    for i = 0, count do cuts[#cuts + 1] = half * (2 * i/count - 1) end
    local spans, projectedAreas = {}, {}
    -- Split at section seams too. Two adjacent rollers may cover opposite
    -- halves of a band even though neither covers the entire band by itself.
    for _, area in ipairs(profile.areas) do
        if area.verified then
            local a = projectArea(area, profile.axis)
            a.x = a.x - center
            a.kind = area.kind
            projectedAreas[#projectedAreas + 1] = a
            local lo = a.x + math.min(0, a.ax) + math.min(0, a.bx)
            local hi = a.x + math.max(0, a.ax) + math.max(0, a.bx)
            local span = spans[area.kind] or {lo = lo, hi = hi}
            span.lo, span.hi = math.min(span.lo, lo), math.max(span.hi, hi)
            span[#span+1] = {lo, hi}
            spans[area.kind] = span
            if math.abs(lo) < half then cuts[#cuts + 1] = lo end
            if math.abs(hi) < half then cuts[#cuts + 1] = hi end
        end
    end
    table.sort(cuts)
    -- The sampling inset above is only for matching recorded footprints.
    -- Intersect the actual active sections of all operations at full scale.
    local workingLo, workingHi = -width/2, width/2
    local seamAllowance = seamTolerance(width)
    for kind in pairs(profile.kinds) do
        local span = spans[kind]
        if not span or span.hi - span.lo < width - 2 * allowance - 1e-6 then return end
        table.sort(span, byStart)
        local last = span.lo
        local seams = {}
        for _, part in ipairs(span) do
            if part[1] > last + seamAllowance + stripEpsilon then return end
            if part[1] > last + stripEpsilon then
                if profile.seamEligible == false or profile.consuming then return end
                seams[#seams + 1] = {last, part[1]}
                -- This is a nominal split, not an observed patch of soil.
                -- The run-time check also covers the strip in course coordinates.
                bands.seams = bands.seams or {}
                bands.seams[#bands.seams+1] = {kind=kind,left=last,right=part[1]}
            end
            last = math.max(last, part[2])
        end
        if measureSwath then
            workingLo, workingHi = math.max(workingLo, span.lo), math.min(workingHi, span.hi)
        end
        for i = 2, #cuts do
            if cuts[i] > cuts[i - 1] + stripEpsilon then
                local inSeam = false
                if cuts[i] - cuts[i - 1] <= seamAllowance + 1e-6 then
                    local mid = (cuts[i - 1] + cuts[i]) / 2
                    for _, s in ipairs(seams) do
                        if mid >= s[1] - 1e-6 and mid <= s[2] + 1e-6 then
                            inSeam = true
                            break
                        end
                    end
                end
                if not inSeam then
                    if #bands >= 96 then return end
                    bands[#bands + 1] = {kind = kind, left = cuts[i - 1], right = cuts[i],
                            outerLeft = cuts[i-1] == -half, outerRight = cuts[i] == half,
                            back = math.huge, front = -math.huge}
                end
            end
        end
    end
    for i = 1, #projectedAreas do
        local projected = projectedAreas[i]
        for j = 1, #bands do
            local band = bands[j]
            if projected.kind == band.kind then
                local l, h = section(projected, band.left)
                local r, k = section(projected, band.right)
                if l and r then
                    band.back = math.min(band.back, math.max(l, r))
                    band.front = math.max(band.front, math.min(h, k))
                end
            end
        end
    end
    local front, back = math.huge, -math.huge
    for _, band in ipairs(bands) do
        front, back = math.min(front, band.front), math.max(back, band.back)
    end
    if finite(front) and finite(back) and workingHi > workingLo then
        return bands, front, back, workingLo, workingHi
    end
end

CpFieldWorkCoverage.makeBands = makeBands

--- Signed distances from the tractor AI node in the last straight working
--- pose. Front is the least forward reach across the width and operations,
--- back is the least rearward reach. Missing evidence yields nil, nil.
function CpFieldWorkCoverage:getWorkingProfile()
    local _, front, back = makeBands(currentProfile(self), self.width)
    return front, back
end

-- Verify that every sampled point in [d1, d2] across a band lies strictly
-- outside field soil (never unknown). Used only for confirmed non-field edges.
local function strictlyOffField(axis, left, right, d1, d2)
    if d2 <= d1 then return false end
    local steps = math.max(1, math.ceil((d2 - d1) / 0.4))
    if steps > 16 then return false end
    local sides = {left, (left + right) / 2, right}
    for i = 0, steps do
        local d = d1 + (d2 - d1) * i / steps
        for _, side in ipairs(sides) do
            local px = axis.x + side * axis.dz + d * axis.dx
            local pz = axis.z - side * axis.dx + d * axis.dz
            if not knownOutside(px, pz) then return false end
        end
    end
    return true
end

-- Each contact covers one rectangle of a lateral band. Distinct bars of the
-- same operation can cross this band several metres apart. First take their
-- union in time at each lateral position, then intersect across the band.
function byStart(a, b)
    return a[1] < b[1]
end

-- Append in ascending longitudinal order. Do not bridge unobserved gaps.
local function appendInterval(ranges, first, last)
    local prev = ranges[#ranges]
    if prev and first <= prev[2] + 0.001 then
        prev[2] = math.max(prev[2], last)
    else
        ranges[#ranges + 1] = {first, last}
    end
end

local function intersection(a, b)
    local result, i, j = {}, 1, 1
    while a[i] and b[j] do
        local lo, hi = math.max(a[i][1], b[j][1]), math.min(a[i][2], b[j][2])
        if hi > lo then appendInterval(result, lo, hi) end
        if a[i][2] < b[j][2] then i = i + 1 else j = j + 1 end
    end
    return result
end

-- Contacts spanning the whole band need no subdivision. Only the bands
-- containing a moving section seam pay for the additional clipping.
local function mergePartial(band, budget)
    local parts = band.parts
    if not parts then return budget end
    local cuts = {band.left, band.right}
    for _, part in ipairs(parts) do
        if part.left > band.left + stripEpsilon then cuts[#cuts + 1] = part.left end
        if part.right < band.right - stripEpsilon then cuts[#cuts + 1] = part.right end
    end
    table.sort(cuts)
    table.sort(parts, byStart)
    local common, left = nil, cuts[1]
    for i = 2, #cuts do
        local right = cuts[i]
        if right > left + stripEpsilon then
            budget = budget - #parts
            if budget < 0 then return budget end
            local ranges = {}
            for _, p in ipairs(parts) do
                if p.left <= left + stripEpsilon and p.right >= right - stripEpsilon then
                    appendInterval(ranges, p[1], p[2])
                end
            end
            common = common and intersection(common, ranges) or ranges
            if #common == 0 then return budget end
            left = right
        end
    end
    for _, range in ipairs(common or {}) do
        band.intervals[#band.intervals + 1] = range
    end
    return budget
end

local function addContact(band, left, right, first, last)
    if left <= band.left + stripEpsilon and right >= band.right - stripEpsilon then
        band.intervals[#band.intervals + 1] = {first, last}
    else
        band.parts = band.parts or {}
        band.parts[#band.parts + 1] = {first, last, left = left, right = right}
    end
end

-- A bridge requires the same verified face in two consecutive working
-- samples. The ground between unrelated front/rear bars is not a sweep.
local function matchingFace(area, previous, frame)
    if not previous or not frame.continuous or not frame.x or not frame.z or not previous.x or not previous.z then return end
    local dx, dz = frame.x - previous.x, frame.z - previous.z
    if dx*dx + dz*dz > maxFrameTravel^2 then return end
    for _, old in ipairs(previous.areas) do
        if old.verified and old.kind == area.kind then
            local same = area.source and area.source == old.source
            if not area.source and not old.source then
                -- Older snapshots have no source key. Only accept a rigid translation.
                same = math.abs(area.ax - old.ax) + math.abs(area.az - old.az) +
                        math.abs(area.bx - old.bx) + math.abs(area.bz - old.bz) < stripEpsilon
                        and math.abs(area.x - old.x - dx) + math.abs(area.z - old.z - dz) < stripEpsilon
            end
            if same then
                local x, z = area.x - old.x, area.z - old.z
                local ax, az, bx, bz = area.ax - old.ax, area.az - old.az, area.bx - old.bx, area.bz - old.bz
                if math.max(x*x + z*z, (x+ax)^2 + (z+az)^2, (x+bx)^2 + (z+bz)^2,
                        (x+ax+bx)^2 + (z+az+bz)^2) <= maxFrameTravel^2 then return old end
            end
        end
    end
end

local function contactBounds(area)
    local lo = area.x + math.min(0, area.ax) + math.min(0, area.bx)
    local hi = area.x + math.max(0, area.ax) + math.max(0, area.bx)
    -- A yawed bar has zero depth at its two extreme corners. Keep the
    -- rectangle between the two inner vertices and check the seam separately.
    local tip = math.min(math.abs(area.ax), math.abs(area.bx))
    area.outerLo, area.outerHi = lo, hi
    return lo + tip, hi - tip
end

local function across(a, z)
    local d = (z - a.z) / a.det
    local lo, hi = clip(-d * a.bx, a.bz / a.det, -math.huge, math.huge)
    if not lo then return end
    lo, hi = clip(d * a.ax, -a.az / a.det, lo, hi)
    if lo then return a.x + lo, a.x + hi end
end

-- A projected tip is not a physical gap. Bound the actual gap at both
-- longitudinal ends, independently of how far the inner vertices moved.
-- Only simultaneous, verified sections can support a small hinge seam.
local function creditSeam(a, b, bands, tolerance, from, to, faces)
    -- For parallel yawed wings the horizontal chord is wider than the
    -- physical gap by 1/cos(yaw). Only compensate matching, near-vertical
    -- side edges, never an arbitrary pair of bars or separate implements.
    if a.owner ~= b.owner then tolerance = 0 end
    if tolerance > 0 and math.abs(a.bz) > stripEpsilon and math.abs(b.bz) > stripEpsilon then
        local sa, sb = a.bx/a.bz, b.bx/b.bz
        if math.abs(sa-sb) < 0.001 and math.abs(sa) < math.tan(math.rad(5)) then
            tolerance = tolerance * math.sqrt(1+math.min(sa*sa,sb*sb))
        end
    end
    if a.hi >= b.lo or b.outerLo - a.outerHi > tolerance + stripEpsilon then return end
    local p, q = section(a, a.hi)
    local u, v = section(b, b.lo)
    if not p or not u then return end
    -- Stay inside the edge instead of testing the zero-depth vertex
    -- itself (the two node triples can differ by fractions of a mm).
    local first, last = math.max(from, math.max(p, u) + 0.001), math.min(to, math.min(q, v) - 0.001)
    if first >= last then return end
    local checks
    for _, d in ipairs({first, last}) do
        local _, right = across(a, d)
        local left = across(b, d)
        if not right or not left or left - right > tolerance + stripEpsilon then return end
        if left > right + stripEpsilon then
            -- A separate centre strip must prove its own contact. Do not
            -- hide a missing or staggered section behind the two outer ones.
            for _, other in ipairs(faces) do
                if other ~= a and other ~= b and other.kind == a.kind and
                        other.outerLo > a.outerLo and other.outerHi < b.outerHi and
                        other.outerHi > right and other.outerLo < left then return end
            end
            checks = checks or {}
            checks[#checks+1] = {d=d, side=(left+right)/2, kind=a.kind}
        end
    end
    local used = false
    for _, band in ipairs(bands) do
        if band.kind == a.kind then
            local x1, x2 = math.max(band.left, a.hi), math.min(band.right, b.lo)
            if x2 > x1 + stripEpsilon then
                addContact(band, x1, x2, first, last)
                used = true
            end
        end
    end
    if used and checks then
        bands.seamChecks = bands.seamChecks or {}
        for _, check in ipairs(checks) do bands.seamChecks[#bands.seamChecks+1] = check end
    end
end

-- Keep the common rectangle of the two edge slices. In a sweep the two
-- samples must cover the same lateral interval. Shorten to their shared
-- width before extending in the direction of travel.
local function contactRange(area, left, right)
    local l, h = section(area, left)
    local r, k = section(area, right)
    if l and r then return math.max(l, r), math.min(h, k) end
end

-- Inner rectangles discard the tips of yawed bars. When those rectangles
-- leave a gap, subtract actual verified faces and the strips swept by their
-- corresponding edges from just that gap. Never join two different bars,
-- extrapolate a motion beyond its samples, or use a non-convex swept edge.
local function cross(a, b, p)
    return (b.x-a.x)*(p.z-a.z) - (b.z-a.z)*(p.x-a.x)
end

local function split(poly, a, b, sign)
    local inside, outside = {}, {}
    local p = poly[#poly]
    local d = sign*cross(a,b,p)
    for _, q in ipairs(poly) do
        local e = sign*cross(a,b,q)
        if (d < 0) ~= (e < 0) then
            local t = d/(d-e)
            local cut = {x=p.x+t*(q.x-p.x), z=p.z+t*(q.z-p.z)}
            inside[#inside+1], outside[#outside+1] = cut, cut
        end
        local side = e < 0 and outside or inside
        side[#side+1] = q
        p, d = q, e
    end
    return inside, outside
end

local function hasArea(poly)
    for i = 3, #poly do
        if math.abs(cross(poly[1],poly[i-1],poly[i])) > 1e-10 then return true end
    end
    return false
end

local function subtract(pieces, face, budget)
    local sign = cross(face[1],face[2],face[3]) >= 0 and 1 or -1
    for i = 1, 4 do
        if sign*cross(face[i], face[i%4+1], face[(i+1)%4+1]) < 1e-10 then return pieces end
    end
    local result = {}
    for _, poly in ipairs(pieces) do
        for i = 1, 4 do
            budget.left = budget.left - #poly
            if budget.left < 0 then return nil end
            local outside
            poly, outside = split(poly,face[i],face[i%4+1],sign)
            if hasArea(outside) then result[#result+1] = outside end
            if #poly < 3 then break end
        end
    end
    return result
end

local function corners(a)
    if not a.vertices then
        a.vertices = {{x=a.x,z=a.z}, {x=a.x+a.ax,z=a.z+a.az},
            {x=a.x+a.ax+a.bx,z=a.z+a.az+a.bz}, {x=a.x+a.bx,z=a.z+a.bz}}
    end
    return a.vertices
end

local function sweptGap(sweeps, band, first, last, budget)
    if not band.taper or budget.left <= 0 or last <= first or last > sweeps.high then return false end
    local left, right = band.left, band.right
    local pieces = {{{x=left,z=first}, {x=right,z=first}, {x=right,z=last}, {x=left,z=last}}}
    for _, a in ipairs(sweeps) do
        local b = a.prior or a
        if a.kind == band.kind and math.min(a.outerLo,b.outerLo) < right and math.max(a.outerHi,b.outerHi) > left
                and math.min(a.low,b.low) < last and math.max(a.high,b.high) > first then
            local current = corners(a)
            pieces = subtract(pieces, current, budget)
            if not pieces or #pieces == 0 then return pieces ~= nil end
            if a.prior then
                local old = corners(b)
                for i = 1, 4 do
                    local j = i%4+1
                    pieces = subtract(pieces, {old[i],old[j],current[j],current[i]}, budget)
                    if not pieces or #pieces == 0 then return pieces ~= nil end
                end
            end
        end
    end
    return false
end

-- At a skew handoff an outer tip may cover just the required prefix and
-- leave the rest to the next pass. Intersect its finite length and width
-- at BOTH sides. predictPiece still checks every residual interval.
local function requiredPrefix(h, band, from, to)
    if not h then return to end
    local a, b = h.axis, h.nextAxis
    local left = band.outerLeft and h.incomingLo or band.left
    local right = band.outerRight and h.incomingHi or band.right
    local width = h.high-h.low
    local first, last = from, to
    for _, x in ipairs({left, right}) do
        local px, pz = a.x + x*a.dz, a.z - x*a.dx
        local along = (px-b.x)*b.dx + (pz-b.z)*b.dz
        local lateral = (px-h.corner.x)*b.dz - (pz-h.corner.z)*b.dx
        first, last = clip(along/h.reach, (a.dx*b.dx+a.dz*b.dz)/h.reach, first, last)
        if not first then return to end
        first, last = clip((lateral-h.low)/width, (a.dx*b.dz-a.dz*b.dx)/width, first, last)
        if not first then return to end
    end
    return first
end

local function coveredUntil(self, axis, bands, from, to, skipLeadingOffField, handoff, allowSeams)
    local budget = 24000
    local sweeps, clipBudget = {high=-math.huge}, {left=12288}
    local tolerance = handoff and allowSeams and seamTolerance(self.width) or 0
    if bands.seams then
        if #bands + #bands.seams > 96 then return false end
        for _, seam in ipairs(bands.seams) do bands[#bands+1] = seam end
    end
    local previousFaces
    for _, band in ipairs(bands) do
        band.intervals, band.parts = {}, nil
    end
    local function addArea(area, inert, previous, frame, faces)
        budget = budget - 1
        if budget < 0 then return end
        local low, high = along(area, axis)
        if high < from - maxFrameTravel or low > to + maxFrameTravel then return end
        local a = projectArea(area, axis)
        local lo, hi = contactBounds(a)
        if not inert then
            a.lo, a.hi, a.kind = lo, hi, area.kind
            a.owner = type(area.source) == 'string' and area.source:match('^[^:]+:')
            faces[#faces + 1] = a
            faces[area] = a
        end
        local old = not inert and matchingFace(area, previous, frame)
        local prior = old and previousFaces[old]
        if not inert then
            a.low, a.high, a.prior = low, high, prior
            sweeps[#sweeps+1] = a
            sweeps.high = math.max(sweeps.high, high)
        end
        a.starts, a.ends = {}, {}
        budget = budget - #bands
        for i, band in ipairs(bands) do
            if area.kind == band.kind then
                if not inert and ((a.outerLo < band.right and lo > band.left) or
                        (a.outerHi > band.left and hi < band.right)) then band.taper = true end
                -- A tapered end may cover the *entire* requested slice even
                -- though part of it falls outside the inner rectangle.
                if not inert and band.left >= a.outerLo and band.right <= a.outerHi and
                        (band.left < lo or band.right > hi) then
                    local first, last = contactRange(a, band.left, band.right)
                    if first and last > first and last > from and first < to then
                        addContact(band, band.left, band.right, first, last)
                    end
                end
                local left, right = math.max(band.left, lo), math.min(band.right, hi)
                if right > left + stripEpsilon then
                    local start, finish = contactRange(a, left, right)
                    a.starts[i], a.ends[i] = start, finish
                    if start and finish > start and finish > from and start < to and
                            (not inert or strictlyOffField(axis, left, right, math.max(from, start), math.min(to, finish))) then
                        addContact(band, left, right, start, finish)
                    end
                    if prior then
                        local x1, x2 = math.max(left, prior.lo), math.min(right, prior.hi)
                        if x2 > x1 + stripEpsilon then
                            -- Reuse the previous frame's clips except where a
                            -- moving seam narrowed the shared lateral interval.
                            local p, q = prior.starts[i], prior.ends[i]
                            local u, v = start, finish
                            if x1 > math.max(band.left,prior.lo) or x2 < math.min(band.right,prior.hi) then
                                p, q = contactRange(prior, x1, x2)
                            end
                            if x1 > left or x2 < right then u, v = contactRange(a, x1, x2) end
                            if p and u and q > p and v > u and
                                    math.max(p, u) > math.min(q, v) and
                                    math.max(p, u) - math.min(q, v) <= maxFrameTravel then
                                addContact(band, x1, x2, math.min(q, v), math.max(p, u))
                            end
                        end
                    end
                end
            end
        end
    end
    local previous
    for age = #self.history - 1, 0, -1 do
        local frame = self.history[(self.latest - age - 1) % historySize + 1]
        local faces = {}
        for _, area in ipairs(frame.areas) do
            if area.verified then addArea(area, false, previous, frame, faces) end
            if budget < 0 then return false end
        end
        local allowance = frame.seamEligible ~= false and tolerance or 0
        for i, a in ipairs(faces) do
            for j = 1, i-1 do
                local b = faces[j]
                if a.kind == b.kind then
                    if a.hi < b.lo then creditSeam(a, b, bands, allowance, from, to, faces)
                    elseif b.hi < a.lo then creditSeam(b, a, bands, allowance, from, to, faces) end
                end
            end
        end
        if frame.inertAreas then
            for _, area in ipairs(frame.inertAreas) do
                addArea(area, true)
                if budget < 0 then return false end
            end
        end
        previous, previousFaces = frame, faces
    end
    local sliceBudget = 65536
    for _, band in ipairs(bands) do
        sliceBudget = mergePartial(band, sliceBudget)
        if sliceBudget < 0 then return false end
        local limit, required = from, band.taper and handoff and requiredPrefix(handoff, band, from, to)
        table.sort(band.intervals, byStart)
        for _, interval in ipairs(band.intervals) do
            if limit >= to then break end
            if interval[1] > limit + 0.001 then
                if required and required < interval[1] and required > limit then break end
                if sweptGap(sweeps, band, limit, math.min(interval[1],to), clipBudget) or
                        (skipLeadingOffField and limit == from and interval[1] - limit <= 4.0 and
                        strictlyOffField(axis, band.left, band.right, limit, interval[1])) then
                    limit = interval[1]
                else
                    break
                end
            end
            limit = math.max(limit, interval[2])
        end
        if required and required > limit and sweptGap(sweeps, band, limit, required, clipBudget) then
            limit = required
        end
        if skipLeadingOffField and limit == from then
            -- An outside prefix may end before the next contact, or there
            -- may be none. Stop on the first field or unknown terrain sample.
            for _ = 1, 10 do
                local nextLimit = math.min(to, limit + 0.4)
                if not strictlyOffField(axis, band.left, band.right, limit, nextLimit) then break end
                limit = nextLimit
            end
        end
        band.limit = math.min(to, limit)
    end
    return true
end

--- Maximum forward displacement from the nominal tractor target at
--- -frontMarkerDistance. Collision checks still decide whether to move.
function CpFieldWorkCoverage:getSafeStartShortening(node, width, maxShortening, frontMarkerDistance)
    local axis = axisAt(node)
    local bands = makeBands(currentProfile(self), width or self.width)
    if not frontMarkerDistance and bands then
        local ref = self.vehicle:getAIDirectionNode()
        for _, tool in pairs(self.vehicle:getChildVehicles()) do
            if tool.getAIMarkers or WorkWidthUtil.hasWorkAreas(tool) then
                local left, right = WorkWidthUtil.getAIMarkers(tool,true)
                if validNode(left) and validNode(right) then
                    frontMarkerDistance = math.max(frontMarkerDistance or -math.huge,
                            ImplementUtil.getDistanceToImplementNode(ref, tool, left),
                            ImplementUtil.getDistanceToImplementNode(ref, tool, right))
                end
            end
        end
    end
    if not axis or not bands or bands.seams or not finite(frontMarkerDistance) or math.abs(self.course:getOffset()) > 0.2 then return 0 end
    local limit = finite(maxShortening) and math.min(maxLength, maxShortening) or maxLength
    if limit <= 0 then return 0 end
    local measured = coveredUntil(self, axis, bands, 0, limit, true)
    for _, band in ipairs(bands) do
        -- After lowering the trailing edge must still reach the first
        -- unworked point, leaving a small overlap for steering and settling.
        limit = math.min(limit, (measured and band.limit or 0) + frontMarkerDistance - band.back - workOverlap)
    end
    return math.max(0, limit)
end

local function station(p, axis)
    return (p.x - axis.x)*axis.dx + (p.z - axis.z)*axis.dz
end

local function lateral(p, axis)
    return (p.x - axis.x)*axis.dz - (p.z - axis.z)*axis.dx
end

-- Course XML stores centimeters. When the preceding tangent and the last
-- edge differ only by rounding, use the actual last edge for both projection
-- and the pending probes. Keep the original node's longitudinal station.
local function incomingAxis(axis, corner, previous, finish)
    local dx, dz = corner.x - previous.x, corner.z - previous.z
    local length = math.sqrt(dx*dx + dz*dz)
    if not finite(length) or length < 0.01 or math.abs(dx*axis.dz - dz*axis.dx) > 0.03 or
            dx*axis.dx + dz*axis.dz < length * math.cos(math.rad(1)) then return end
    dx, dz = dx/length, dz/length
    return {x = corner.x - finish*dx, z = corner.z - finish*dz, dx = dx, dz = dz}
end

-- Bound the projected sweep by the actual outgoing work, not an infinite
-- tangent. A connector, omitted strip or bend cannot take over this corner.
local function outgoingReach(course, ix, axis, width)
    if not ix or not axis then return end
    local start, reach = course:getWaypoint(ix)
    for i = ix, math.min(course:getNumberOfWaypoints() - 1, ix + 95) do
        if not CpDemandPlanner.isWorkEdge(course, i) then break end
        local b = course:getWaypoint(i + 1)
        local d = station(b, axis)
        if math.abs((b.x-start.x)*axis.dz - (b.z-start.z)*axis.dx) > 0.01 or
                d <= (reach or station(start, axis)) then break end
        reach = d
        if b:isHeadlandTurn() then
            -- The following corner may finish up to half a swath before
            -- its vertex. This is a bound on the far end of the next leg.
            reach = reach - width/2
            break
        end
        if reach >= maxLength then break end
    end
    if reach and reach > 0 then return reach end
end

-- Project onto the normal of the actual outgoing line. The incoming
-- velocity points from the joining edge towards the opposite edge, so
-- reversing the turn swaps the two bounds without moving the centerline.
local function handoffGeometry(course, ix, axis, nextAxis, offset, lo, hi, width)
    local corner = course:getWaypoint(ix)
    local cross = axis.dx*nextAxis.dz - axis.dz*nextAxis.dx
    if not finite(cross) or math.abs(cross) < 0.1 or not CpDemandPlanner.isWorkEdge(course, ix-1) then
        return nil, 'ambiguous incoming direction'
    end
    -- The nodes follow the offset tractor path. Express the working edges
    -- relative to the unshifted corner, compensating for that offset once.
    local shift = offset - lateral(corner, nextAxis)
    if not finite(shift) or math.abs(shift) > 0.2 then return nil, 'changing implement offset' end
    local reach = outgoingReach(course, ix, nextAxis, width)
    if not reach then return nil, 'no straight outgoing work' end
    local overlap = (hi-lo)*joinFraction
    local low, high = lo + shift, hi + shift
    if cross > 0 then low = low + overlap else high = high - overlap end
    return {axis = axis, nextAxis = nextAxis, corner = corner, reach = reach, probes = {},
            low = low, high = high, overlap = overlap, join = cross > 0 and 'negative' or 'positive',
            incomingLo = lo, incomingHi = hi}
end

-- Both the missing piece and the next straight sweep are convex. Testing
-- every corner proves containment of the entire piece, including a slanted
-- outer edge. Interior probes are for subsequent verification only.
local function predictPiece(prediction, band, first, last)
    local axis, nextAxis = prediction.axis, prediction.nextAxis
    -- Include the physical edges in the containment proof. The history
    -- sampling inset must not reduce the required width at a skew corner.
    local left = band.outerLeft and prediction.incomingLo or band.left
    local right = band.outerRight and prediction.incomingHi or band.right
    for _, side in ipairs({left, right}) do
        for _, d in ipairs({first, last}) do
            local x = axis.x + side*axis.dz + d*axis.dx
            local z = axis.z - side*axis.dx + d*axis.dz
            local s = (x-nextAxis.x)*nextAxis.dx + (z-nextAxis.z)*nextAxis.dz
            if s < -0.001 or s > prediction.reach + 0.001 then
                return string.format('outside outgoing length at (%.2f, %.2f), station %.2f m, excess %.3f m',
                        x,z,s,math.max(-s,s-prediction.reach))
            end
            local t = (x-prediction.corner.x)*nextAxis.dz - (z-prediction.corner.z)*nextAxis.dx
            if t < prediction.low - 0.001 or t > prediction.high + 0.001 then
                return string.format('outside one-sided takeover at (%.2f, %.2f), lateral %.3f m, excess %.3f m',
                        x,z,t,math.max(prediction.low-t,t-prediction.high))
            end
        end
    end
    local rows = math.max(2, math.ceil((last-first)/cellLength))
    -- Probe just inside a physical outer edge to avoid querying the other
    -- side of a field boundary. This does not change either acceptance bound.
    local inset = math.min(0.01, (right-left)/4)
    if band.outerLeft then left = left + inset end
    if band.outerRight then right = right - inset end
    local cols = math.max(1, math.ceil((right-left)/cellWidth))
    local probes = prediction.probes
    local spanW = math.max(1, (prediction.incomingHi or 0) - (prediction.incomingLo or 0))
    local probeLimit = math.max(maxPredictionProbes, math.min(6144, math.ceil(spanW * spanW * 12)))
    if #probes + (rows+1)*(cols+1) > probeLimit then return 'verification limit' end
    for i = 0, rows do
        local d = first + (last-first)*i/rows
        for j = 0, cols do
            local side = left + (right-left)*j/cols
            probes[#probes+1] = {x = axis.x + side*axis.dz + d*axis.dx,
                z = axis.z - side*axis.dx + d*axis.dz, kind = band.kind, d = d}
        end
    end
end

-- Keep the real extent of the forecast, including a tail that crosses
-- multiple short course edges. The audit consumes probes in travel order.
local function preparePrediction(self, prediction, ix)
    local probes, axis, course = prediction.probes, prediction.axis, self.course
    if #probes == 0 then return false end
    table.sort(probes, function(a,b) return a.d < b.d end)
    local first, last = probes[1].d, probes[#probes].d
    if last > station(course:getWaypoint(ix), axis) + 0.001 then return false end
    local edge = ix - 1
    while edge >= math.max(1, ix - 128) do
        if not CpDemandPlanner.isWorkEdge(course, edge) then return false end
        local a, b = course:getWaypoint(edge), course:getWaypoint(edge+1)
        if math.abs((a.x-b.x)*axis.dz - (a.z-b.z)*axis.dx) > 0.01 or
                station(a, axis) >= station(b, axis) then return false end
        if station(a, axis) <= first + 0.001 then break end
        edge = edge - 1
    end
    if edge < math.max(1, ix - 128) or self.audit and edge < self.audit.startIx then return false end
    local n = math.ceil((last-first)/cellLength)
    if n < 1 then return false end
    local rows, step = {}, (last-first)/n
    for i = 1, n do rows[i] = {remaining = 0} end
    prediction.gap = {x = axis.x + first*axis.dx, z = axis.z + first*axis.dz, dx = axis.dx, dz = axis.dz,
        step = step, startIx = edge, endIx = ix, retryIx = edge, attempts = 0,
        probes = probes, rows = rows, remaining = #probes}
    for _, p in ipairs(probes) do
        while edge + 1 < ix and p.d > station(course:getWaypoint(edge+1), axis) do edge = edge + 1 end
        p.edgeIx, p.row = edge, math.min(n, 1 + math.floor((p.d-first)/step))
        rows[p.row].remaining = rows[p.row].remaining + 1
    end
    return true
end

--- A conventional finish ends at the lift node. At a rear-tool corner
--- that node is already half a pass (less overshoot) before the vertex.
--- Review through the vertex so crossing the old node alone cannot end work.
function CpFieldWorkCoverage:canFinishEarly(workEndNode, nextWorkStartNode, width, cornerIx, arcReference)
    self.prediction = nil
    width = width or self.width
    local axis, nextAxis = axisAt(workEndNode), axisAt(nextWorkStartNode)
    local profile = currentProfile(self)
    if not axis or not profile then return false, false, 'no active working pose' end
    if nextWorkStartNode and not nextAxis then return false, false, 'invalid outgoing work node' end
    local corner, offset
    local reference, vertex = arcReference or self.course, arcReference and 3 or cornerIx
    if nextAxis and cornerIx and not profile.consuming then
        corner = reference:getWaypoint(vertex)
        offset = lateral(corner, axis)
        if not finite(offset) or math.abs(offset - self.course:getOffset()) > 0.2 then
            return false, false, 'inconsistent work offset'
        end
    elseif math.abs(self.course:getOffset()) > 0.2 then
        return false, false, 'offset or node'
    end
    local bands, front, _, lo, hi = makeBands(profile, width, offset)
    if not bands then return false, false, 'no continuous active working profile' end
    local finish = corner and station(corner, axis) or 0
    -- TurnContext caps skew overshoot at two widths. At turns outside
    -- 45..135 degrees the vertex lies behind the nominal lift node.
    if not finite(finish) or finish < -1.5*width-0.001 or finish > width then
        return false, false, 'invalid corner extent'
    end
    local handoff, why
    if corner then
        -- The steering node includes tool offset. Only the local geometry
        -- for comparing actual footprints uses the original line center.
        axis = incomingAxis(axis, corner, reference:getWaypoint(vertex-1), finish)
        if not axis then return false, false, 'incoming bend', finish end
        handoff, why = handoffGeometry(reference, vertex, axis, nextAxis, offset, lo, hi, width)
    end
    local tractor = self.vehicle:getAIDirectionNode()
    if not CpMathUtil.isSameDirection(tractor, workEndNode, 5) then return false, false, 'heading', finish, handoff end
    local x, _, z = getWorldTranslation(tractor)
    local latest = self.history[self.latest]
    local ox, oz = self.lastObservedX or (latest and latest.x), self.lastObservedZ or (latest and latest.z)
    if not latest or not ox or not oz or (ox - x)^2 + (oz - z)^2 > 0.6^2 then
        return false, false, 'stale working pose', finish, handoff
    end
    local dx, _, dz = localDirectionToWorld(tractor, 0, 0, 1)
    local norm = math.sqrt(dx * dx + dz * dz)
    local pose = norm > 0.01 and {x = x, z = z, dx = dx / norm, dz = dz / norm} or profile.axis
    -- Start inside the observed contact, using its least advanced side.
    -- The 0.3 m overlap anchors the history check, not a limit on how much
    -- unworked ground a following pass may safely cover.
    local cosine, sine = pose.dx*axis.dx + pose.dz*axis.dz, pose.dx*axis.dz - pose.dz*axis.dx
    local from = math.min(-1, finish-1,
            station(pose, axis) + front*cosine - (offset or 0)*sine - math.abs(sine)*width/2 - workOverlap)
    if from < -maxLength then return false, false, 'outside history window', finish, handoff end
    local allowSeams = profile.seamEligible ~= false and latest.seamEligible ~= false
    if not coveredUntil(self, axis, bands, from, finish, false, handoff, allowSeams) then
        return false, false, 'contact history budget', finish, handoff
    end
    local prediction
    for _, band in ipairs(bands) do
        if band.limit < finish then
            if band.limit <= from then
                local first = band.intervals[1]
                local sample = first and string.format(', first [%.4f, %.4f] m',first[1],first[2]) or ''
                return false, false, string.format('no continuous incoming contact: %s band [%.6f, %.6f] m, ' ..
                        'from %.3f m, %d intervals%s', tostring(band.kind), band.left, band.right, from, #band.intervals, sample),
                        finish, handoff
            end
            if not prediction then
                if profile.consuming then return false, false, 'material application', finish end
                if not handoff then return false, false, why or 'no outgoing work', finish end
                if #self.gaps >= maxGaps or self.recorded['forecast:' .. cornerIx] then
                    return false, false, 'pending verification limit', finish, handoff
                end
                prediction = handoff
                prediction.node = workEndNode
            end
            -- Subtract every observed interval. A later crossing can fill
            -- part of the tail, but never certify the hole before it.
            local cursor = band.limit
            for _, interval in ipairs(band.intervals) do
                if interval[1] >= finish then break end
                if interval[1] > cursor + 0.001 then
                    local reason = predictPiece(prediction, band, cursor, interval[1])
                    if reason then return false, false, reason, finish, handoff end
                end
                cursor = math.max(cursor, interval[2])
                if cursor >= finish then break end
            end
            if cursor < finish then
                local reason = predictPiece(prediction, band, cursor, finish)
                if reason then return false, false, reason, finish, handoff end
            end
        end
    end
    if bands.seamChecks then
        -- A hinge tolerance is only a timing allowance. Retain its actual
        -- locations for ground verification, even when the tail is complete.
        if #self.gaps >= maxGaps or self.recorded['forecast:' .. cornerIx] then
            return false, false, 'pending verification limit', finish, handoff
        end
        prediction = handoff
        prediction.node = workEndNode
        for _, check in ipairs(bands.seamChecks) do
            if #prediction.probes >= 6144 then return false, false, 'verification limit', finish, handoff end
            local d, side = check.d, check.side
            prediction.probes[#prediction.probes+1] = {kind=check.kind, d=d,
                x=axis.x+side*axis.dz+d*axis.dx, z=axis.z-side*axis.dx+d*axis.dz}
        end
    end
    if not prediction then return true, false, 'observed full coverage', finish, handoff end
    if arcReference and self.audit then
        -- All original arc edges and outer sectors were registered before
        -- the temporary turn began. Never save virtual tangent indices.
        return false, true, 'pending original arc review', finish, handoff
    end
    if not preparePrediction(self, prediction, cornerIx) then return false, false, 'not on incoming work', finish, handoff end
    self.prediction = prediction
    return false, true, 'pending outgoing verification', finish, handoff
end

function CpFieldWorkCoverage:pendingCount()
    return self.unresolved + #self.gaps
end

function CpFieldWorkCoverage:firstPendingIx()
    local ix = self.unsupportedIx
    for _, gap in ipairs(self.gaps) do
        if gap.retryIx and not gap.independent then ix = math.min(ix or gap.retryIx, gap.retryIx) end
    end
    return ix
end

function CpFieldWorkCoverage:recordStrip(startIx, endIx, x, z, dx, dz, length, retryIx)
    if not finite(length) or length < 0.01 or length > maxLength then return false end
    -- A delayed re-entry can report a section already queued by the original
    -- obstruction. Don't give the same ground another set of retries.
    for _, existing in ipairs(self.gaps) do
        local alongStart = (x - existing.x) * existing.dx + (z - existing.z) * existing.dz
        local across = (x - existing.x) * existing.dz - (z - existing.z) * existing.dx
        -- A corner forecast contains only specific residual pieces. Its
        -- bounding interval cannot stand in for a full-width interruption.
        if not existing.probes and dx * existing.dx + dz * existing.dz > 0.999999 and math.abs(across) < 0.05 and
                alongStart >= -0.05 and alongStart + length <= #existing.rows * existing.step + 0.05 then
            existing.retryIx = math.min(existing.retryIx, retryIx or startIx)
            return true
        end
    end
    local kinds, n = {}, 0
    for kind in pairs(self.kinds or {}) do
        kinds[kind], n = 2 ^ n, n + 1
    end
    if n == 0 or n > 12 then return false end
    local rows = math.ceil(length / cellLength)
    local columns = math.max(1, math.min(48, math.ceil(self.width / cellWidth)))
    local gap = {
        startIx = startIx, endIx = endIx, retryIx = retryIx or startIx,
        x = x, z = z, dx = dx, dz = dz, rows = {},
        columns = columns, spacing = self.width / columns, step = length / rows,
        kinds = kinds, remaining = rows * columns * n, attempts = 0
    }
    for i = 1, rows do
        local d = (i - 0.5) * gap.step
        gap.rows[i] = {x = x + d * dx, z = z + d * dz, remaining = columns * n}
    end
    if self.audit then self.audit:registerGap(gap) end
    for _, frame in ipairs(self.history) do
        credit(gap, frame.areas)
        if gap.remaining == 0 then return true end
    end
    if #self.gaps >= maxGaps then return false end
    self.gaps[#self.gaps + 1] = gap
    CpUtil.infoVehicle(self.vehicle, 'Work gap near waypoint %d: %d of %d samples still uncovered',
            endIx, gap.remaining, rows * columns * n)
    return true
end

local function position(course, ix)
    local wp = course:getWaypoint(ix)
    return wp.x, wp.z
end

local function isWorkEdge(course, ix)
    return not course:isOnConnectingPath(ix) and not course:isOnConnectingPath(ix + 1)
            and not course:shouldUsePathfinderToNextWaypoint(ix)
            and not (course:isTurnStartAtIx(ix) and not course:isHeadlandTurnAtIx(ix + 1))
end

-- Turn nodes include the plow/tractor's side offset. Only project their
-- longitudinal displacement onto the original, unshifted working centerline.
local function projectLine(node, x, z, dx, dz)
    local nx, nz
    if type(node) == 'table' then
        nx, nz = node.x, node.z
    elseif validNode(node) then
        local wx, _, wz = getWorldTranslation(node)
        nx, nz = wx, wz
    end
    if not finite(nx) or not finite(nz) then return end
    local shift = (nx - x) * dx + (nz - z) * dz
    if not finite(shift) or math.abs(shift) > maxLength then return end
    return x + shift * dx, z + shift * dz, shift
end

local function isOutgoingWorkEdge(course, ix)
    if not course or ix < 1 or ix >= course:getNumberOfWaypoints() then return false end
    if CpDemandPlanner and CpDemandPlanner.isWorkEdge and not CpDemandPlanner.isWorkEdge(course, ix) then
        return false
    end
    if course.isOnConnectingPath and (course:isOnConnectingPath(ix) or course:isOnConnectingPath(ix + 1)) then
        return false
    end
    if course.shouldUsePathfinderToNextWaypoint and course:shouldUsePathfinderToNextWaypoint(ix) then
        return false
    end
    if course.isTurnStartAtIx and course:isTurnStartAtIx(ix) and
            not (course.isHeadlandTurnAtIx and course:isHeadlandTurnAtIx(ix + 1)) then
        return false
    end
    return true
end

--- Measure the exact uncovered strip left at the start of an outgoing straight
--- work leg when a strictly aligned, pose-clear reverse entry is genuinely
--- blocked past its zero-gap shortening allowance. Does not mutate coverage
--- state; commit only after lowering and final alignment are confirmed.
function CpFieldWorkCoverage:planBlockedStart(originIx, startNode, yaw, frontMarkerDistance, distance, allowance, width, maxIx)
    local course = self.course
    width = width or self.width
    if not course or not finite(width) or width <= 0 or not finite(originIx) or originIx % 1 ~= 0 or
            originIx < 1 or originIx >= course:getNumberOfWaypoints() or
            not finite(yaw) or not finite(frontMarkerDistance) or not finite(distance) or distance <= 0 then
        return nil, 'invalid geometry'
    end
    local allowed = finite(allowance) and math.max(0, allowance) or 0
    local excess = distance - allowed
    if excess <= 0 then return nil, 'within allowance' end
    local maxExcess = math.min(6, math.max(2.5, width * 0.5))
    if excess > maxExcess then return nil, 'excess too large' end
    local lastLimitIx = course:getNumberOfWaypoints()
    if finite(maxIx) then lastLimitIx = math.min(lastLimitIx, math.floor(maxIx)) end
    if originIx >= lastLimitIx or not isOutgoingWorkEdge(course, originIx) then
        return nil, 'no outgoing work edge'
    end
    local ax, az = position(course, originIx)
    local bx, bz = position(course, originIx + 1)
    if not finite(ax) or not finite(az) or not finite(bx) or not finite(bz) then
        return nil, 'missing waypoint coordinates'
    end
    local ux, uz = bx - ax, bz - az
    local firstLen = math.sqrt(ux * ux + uz * uz)
    if not finite(firstLen) or firstLen < 0.01 then return nil, 'degenerate outgoing edge' end
    local dx, dz = ux / firstLen, uz / firstLen
    -- Outgoing edge must match the lowering line's direction (reject virtual arcs/bends).
    local yx, yz = math.sin(yaw), math.cos(yaw)
    if yx * dx + yz * dz < math.cos(math.rad(5)) then
        return nil, 'outgoing direction mismatch'
    end
    -- Project the lowering node onto the unshifted main-course centerline so
    -- tool/plow steering offsets never shift the registered ground strip.
    local sx, sz, shift = projectLine(startNode, ax, az, dx, dz)
    if not shift then return nil, 'invalid start projection' end

    -- Walk outgoing work edges (tolerating gentle headland curvature <= 6 deg
    -- and <= 0.5 m while stopping before any sharp bend, corner or connector)
    -- to bound reach and resolve exact [startIx, endIx] for coverage and audit.
    local maxLat = math.min(0.5, width * 0.1)
    local minSegDot = math.cos(math.rad(6))
    local reach, edges = 0, {}
    local prevX, prevZ = ax, az
    for i = originIx, math.min(lastLimitIx - 1, originIx + 95) do
        if not isOutgoingWorkEdge(course, i) then break end
        local p = course:getWaypoint(i + 1)
        if not p or not finite(p.x) or not finite(p.z) then break end
        local alongDist = (p.x - ax) * dx + (p.z - az) * dz
        local lat = (p.x - ax) * dz - (p.z - az) * dx
        local sdx, sdz = p.x - prevX, p.z - prevZ
        local sLen = math.sqrt(sdx * sdx + sdz * sdz)
        if not finite(sLen) or sLen < 0.01 or (sdx * dx + sdz * dz) / sLen < minSegDot or
                math.abs(lat) > maxLat or alongDist <= reach + 0.01 then break end
        reach = alongDist
        prevX, prevZ = p.x, p.z
        edges[#edges + 1] = {ix = i, endIx = i + 1, endS = alongDist}
        if p.isHeadlandTurn and p:isHeadlandTurn() then
            -- Never lower across or into the next headland corner's sweep.
            reach = reach - width / 2
            break
        end
        if i + 1 >= lastLimitIx or reach - shift >= maxLength then break end
    end
    if #edges == 0 or reach <= shift + 0.3 then
        return nil, 'insufficient outgoing straight work'
    end

    -- Compute exact uncovered length forward from startNode (projected at shift):
    -- When a verified seamless working profile exists on an unshifted work line,
    -- the least-rearward active working edge (profileBack) lands at
    -- distance - frontMarkerDistance + profileBack ahead of startNode; adding
    -- workOverlap retains the steering/settling overlap reserve for audit/credit.
    -- Without a valid profile (or with seam/offset fallback), register the full
    -- [0 .. distance] interval so unworked soil is never understated.
    local uncoveredLen
    local offset = course.getOffset and course:getOffset() or 0
    if finite(offset) and math.abs(offset) <= 0.2 then
        local bands, _, profileBack = makeBands(currentProfile(self), width)
        if bands and not bands.seams and finite(profileBack) then
            uncoveredLen = math.max(excess, distance - frontMarkerDistance + profileBack + workOverlap)
        end
    end
    if not finite(uncoveredLen) then
        uncoveredLen = distance
    end
    uncoveredLen = math.max(0.01, uncoveredLen)
    if uncoveredLen > maxLength then
        return nil, 'uncovered strip exceeds limit'
    end

    local stripStartS = shift
    local stripEndS = shift + uncoveredLen
    local frontMarkerS = shift + distance
    -- Must stay strictly inside the straight outgoing work leg before any bend,
    -- corner, connector or selective-patch boundary.
    if stripEndS > reach - 0.3 or frontMarkerS > reach - 0.3 then
        return nil, 'past outgoing straight work'
    end

    local stripStartIx, stripEndIx
    for _, edge in ipairs(edges) do
        if not stripStartIx and edge.endS > stripStartS + 0.01 then
            stripStartIx = edge.ix
        end
        if stripStartIx and edge.endS >= stripEndS - 0.01 then
            stripEndIx = edge.endIx
            break
        end
    end
    if not stripStartIx or not stripEndIx or stripStartIx >= stripEndIx then
        return nil, 'strip outside collinear edges'
    end
    local retryIx = stripStartIx
    if stripStartS < -0.01 and stripStartIx == originIx and
            course.isHeadlandTurnAtIx and course:isHeadlandTurnAtIx(originIx) then
        retryIx = math.max(1, originIx - 1)
    end
    return {
        originIx = originIx,
        startIx = stripStartIx,
        endIx = stripEndIx,
        retryIx = retryIx,
        x = sx,
        z = sz,
        dx = dx,
        dz = dz,
        length = uncoveredLen,
        excess = excess,
        distance = distance,
    }
end

--- Commit a staged blocked-start strip once lowering and final alignment are
--- confirmed in WAITING_FOR_LOWER. Never silently drop unworked soil.
function CpFieldWorkCoverage:commitBlockedStart(plan)
    if not plan then return false end
    local ok = self:recordStrip(plan.startIx, plan.endIx, plan.x, plan.z, plan.dx, plan.dz, plan.length, plan.retryIx)
    if not ok then
        self.unresolved = self.unresolved + 1
        local ix = finite(plan.retryIx) and plan.retryIx or (finite(plan.startIx) and plan.startIx or 1)
        ix = math.max(1, math.min(self.course:getNumberOfWaypoints(), math.floor(ix)))
        self.unsupportedIx = math.min(self.unsupportedIx or ix, ix)
        if self.audit then self.audit.uncertain = true end
        CpUtil.infoVehicle(self.vehicle, 'Cannot record blocked work-start gap at waypoint %d (%.2f m); marking unresolved',
                plan.originIx or plan.startIx, plan.length or 0)
        return false
    end
    return true
end

-- A headland's outgoing work can start behind its corner. For front tools
-- the start can instead fall several samples beyond it. Never plan a strip
-- backwards if that start is past the entire skipped range or around a bend.
local function outgoingStart(course, startIx, endIx, startNode)
    local x, z = position(course, startIx)
    local tx, tz = position(course, startIx + 1)
    local dx, dz = tx - x, tz - z
    local length = math.sqrt(dx * dx + dz * dz)
    if not finite(length) or length < 0.01 then return end
    dx, dz = dx / length, dz / length
    local sx, sz, shift = projectLine(startNode, x, z, dx, dz)
    if not shift then return end
    for ix = startIx, endIx - 1 do
        if not isWorkEdge(course, ix) then return end
        tx, tz = position(course, ix + 1)
        if math.abs((tx - x) * dz - (tz - z) * dx) > 0.1 then return end
        if (tx - x) * dx + (tz - z) * dz > shift + 0.01 then
            return ix, sx, sz, shift
        end
    end
end

-- A downstream re-entry point may sit several edges beyond the blockage,
-- including past a curved headland bend. Find the work edge still occupied
-- by the active working footprint, ranking by centroid distance to each
-- segment so a wide bar near a tight 135..150 deg bend never matches a
-- grazing outgoing edge before walking back to the true incoming edge.
local function tailStart(course, endIx, frame, width, endX, endZ)
    if not frame or not frame.areas or #frame.areas == 0 then return end
    local maxDist = width * 0.6 + 0.5
    local sumCx, sumCz = 0, 0
    for _, area in ipairs(frame.areas) do
        sumCx = sumCx + area.x + 0.5 * (area.ax + area.bx)
        sumCz = sumCz + area.z + 0.5 * (area.az + area.bz)
    end
    local meanCx, meanCz = sumCx / #frame.areas, sumCz / #frame.areas
    local bestIx, bestX, bestZ, bestDist
    local fallbackIx, fallbackX, fallbackZ, fallbackDist
    for ix = endIx - 1, math.max(1, endIx - 128), -1 do
        if not isWorkEdge(course, ix) then break end
        local x, z = position(course, ix)
        local tx, tz = position(course, ix + 1)
        local dx, dz = tx - x, tz - z
        local length = math.sqrt(dx * dx + dz * dz)
        if not finite(length) or length < 0.01 then break end
        dx, dz = dx / length, dz / length
        local edge = {x = x, z = z, dx = dx, dz = dz}
        local endPos = ix == endIx - 1 and endX and endZ and ((endX - x) * dx + (endZ - z) * dz) or length
        local start, lowMin, highMax = math.huge, math.huge, -math.huge
        local minCenterDist, startAreaDist = math.huge, math.huge
        for _, area in ipairs(frame.areas) do
            local low, high = along(area, edge)
            local s = low - cellLength
            local cx = area.x + 0.5 * (area.ax + area.bx)
            local cz = area.z + 0.5 * (area.az + area.bz)
            local proj = math.max(0, math.min(length, (cx - x) * dx + (cz - z) * dz))
            local d = math.sqrt((cx - (x + proj * dx)) ^ 2 + (cz - (z + proj * dz)) ^ 2)
            if s < start then
                start, startAreaDist = s, d
            elseif s == start and d < startAreaDist then
                startAreaDist = d
            end
            lowMin = math.min(lowMin, low)
            highMax = math.max(highMax, high)
            if d < minCenterDist then minCenterDist = d end
        end
        local mProj = math.max(0, math.min(length, (meanCx - x) * dx + (meanCz - z) * dz))
        local meanDist = math.sqrt((meanCx - (x + mProj * dx)) ^ 2 + (meanCz - (z + mProj * dz)) ^ 2)
        local rankDist = math.min(meanDist, startAreaDist)
        local nearEdge = minCenterDist <= maxDist or meanDist <= maxDist
        local beforeEnd = ix < endIx - 1 or lowMin <= endPos
        if nearEdge and beforeEnd and start >= 0 and start < length then
            if rankDist <= 0.5 then
                return ix, x + start * dx, z + start * dz
            end
            if not bestDist or rankDist < bestDist then
                bestIx, bestX, bestZ, bestDist = ix, x + start * dx, z + start * dz, rankDist
            end
        elseif nearEdge and beforeEnd and start < 0 and highMax >= -cellLength then
            if ix == 1 or (course.isTurnEndAtIx and course:isTurnEndAtIx(ix)) or not isWorkEdge(course, ix - 1) then
                if rankDist <= 0.5 then
                    return ix, x, z
                end
                if not bestDist or rankDist < bestDist then
                    bestIx, bestX, bestZ, bestDist = ix, x, z, rankDist
                end
            elseif not fallbackDist or rankDist <= fallbackDist then
                fallbackIx, fallbackX, fallbackZ, fallbackDist = ix, x, z, rankDist
            end
        end
    end
    if bestIx then
        return bestIx, bestX, bestZ
    end
    if fallbackIx then
        return fallbackIx, fallbackX, fallbackZ
    end
end

--- Register the trailing part of a row, or an explicit section skipped for a
--- blocked route. Optional end/start lines are node IDs or saved {x,z} positions.
--- Never bridge a turn or transfer. Return the total number of unresolved gaps.
function CpFieldWorkCoverage:interrupt(endIx, startIx, endNode, startNode)
    local prediction = self.prediction
    self.prediction = nil
    if prediction and prediction.node ~= endNode then prediction = nil end
    local key = tostring(startIx or (prediction and 'forecast' or 'tail')) .. ':' .. tostring(endIx) .. (startNode and ':outgoing' or '')
    if self.recorded[key] then return self:pendingCount() end
    self.recorded[key] = true
    local course = self.course
    local retryIx = startIx
    local function unresolved()
        self.unresolved = self.unresolved + 1
        local ix = finite(retryIx) and retryIx or (finite(endIx) and endIx - 1 or 1)
        ix = math.max(1, math.min(course:getNumberOfWaypoints(), math.floor(ix)))
        self.unsupportedIx = math.min(self.unsupportedIx or ix, ix)
        if self.audit then self.audit.uncertain = true end
        CpUtil.infoVehicle(self.vehicle, 'Cannot safely reconstruct interrupted work section %s', key)
        return self:pendingCount()
    end
    if not finite(self.width) or self.width <= 0 or not finite(endIx) or endIx % 1 ~= 0 or
            endIx < 2 or endIx > course:getNumberOfWaypoints() or not isWorkEdge(course, endIx - 1) or
            (startIx and (not finite(startIx) or startIx % 1 ~= 0 or startIx < 1 or startIx >= endIx or
                    endIx - startIx > 256)) then return unresolved() end
    -- Keep the exact unworked pieces until a subsequent active footprint
    -- hits the probes. The ground audit independently checks the result.
    if prediction then
        if #self.gaps >= maxGaps or prediction.gap.endIx ~= endIx then return unresolved() end
        self.gaps[#self.gaps + 1] = prediction.gap
        if self.audit then self.audit:registerGap(prediction.gap) end
        return self:pendingCount()
    end
    local endX, endZ = position(course, endIx)
    local prevX, prevZ = position(course, endIx - 1)
    local ux, uz = endX - prevX, endZ - prevZ
    local size = math.sqrt(ux * ux + uz * uz)
    if not finite(size) or size < 0.01 then return unresolved() end
    ux, uz = ux / size, uz / size
    if endNode then
        endX, endZ = projectLine(endNode, endX, endZ, ux, uz)
        if not endX then return unresolved() end
    end
    local firstX, firstZ
    if startNode then
        if not startIx then return unresolved() end
        local shift
        startIx, firstX, firstZ, shift = outgoingStart(course, startIx, endIx, startNode)
        if not startIx then return unresolved() end
        -- Retrying from the bare turn-end waypoint would omit the wedge again.
        if shift < -0.01 and course:isHeadlandTurnAtIx(retryIx) then
            retryIx = math.max(1, retryIx - 1)
        end
    elseif not startIx then
        -- Start behind the most recent active area and replay the whole
        -- history. The lift trigger may lie well behind already worked ground.
        local tail = {x = endX, z = endZ, dx = ux, dz = uz}
        -- If the whole footprint is already past the end, walk back to the
        -- last observation which still touches an incoming work edge.
        -- With no such evidence, don't invent a tiny gap or assume completion.
        for age = 0, #self.history - 1 do
            local frame = self.history[(self.latest - age - 1) % historySize + 1]
            local eligible = not endNode
            if not eligible then
                for _, area in ipairs(frame.areas) do
                    if along(area, tail) <= 0 then
                        eligible = true
                        break
                    end
                end
            end
            if eligible then
                local foundIx, fx, fz = tailStart(course, endIx, frame, self.width, endX, endZ)
                if foundIx then
                    startIx, firstX, firstZ = foundIx, fx, fz
                    break
                end
            end
        end
        if not startIx then return unresolved() end
        retryIx = startIx
    end
    -- Merge only collinear course edges. Keep actual bends as separate
    -- work sections so a shortcut cannot cross a field corner or island.
    local i, failed, failIx = startIx, false, nil
    while i < endIx do
        if not isWorkEdge(course, i) then return unresolved() end
        local x, z = position(course, i)
        if i == startIx and firstX then x, z = firstX, firstZ end
        local j = i + 1
        local ex, ez = position(course, j)
        local dx, dz = ex - x, ez - z
        local length = math.sqrt(dx * dx + dz * dz)
        if not finite(length) or length < 0.01 then return unresolved() end
        dx, dz = dx / length, dz / length
        while j < endIx and isWorkEdge(course, j) do
            local tx, tz = position(course, j + 1)
            local distance = (tx - x) * dx + (tz - z) * dz
            if distance <= length or distance > maxLength or math.abs((tx - x) * dz - (tz - z) * dx) > 0.1 then break end
            length, j = distance, j + 1
        end
        if j == endIx then length = (endX - x) * dx + (endZ - z) * dz end
        local stripRetry = i == startIx and retryIx or i
        if not self:recordStrip(i, j, x, z, dx, dz, length, stripRetry) then
            failed = true
            failIx = failIx or stripRetry
        end
        i = j
    end
    if failed then
        retryIx = failIx
        return unresolved()
    end
    return self:pendingCount()
end

--- A pass is complete only when every sample in its selected run was swept.
function CpFieldWorkCoverage:isCovered(plan)
    for i = plan.first, plan.last do
        if plan.gap.rows[i].remaining > 0 then return false end
    end
    return true
end

--- Build a forward-only tractor trajectory. The caller must validate the
--- approach, working leg and run-out with the live vehicle collision model.
function CpFieldWorkCoverage:nextPass(front, back, runIn, offsetX, allowOpposite)
    if self.attemptsLeft <= 0 or not finite(front) or not finite(back) or not finite(runIn or 0)
            or not finite(offsetX or 0) or math.max(math.abs(front), math.abs(back), math.abs(runIn or 0)) > 120 then
        return nil, self:pendingCount()
    end
    local symmetric = allowOpposite == true and math.abs(offsetX or 0) < 0.1
    for _, gap in ipairs(self.gaps) do
        -- When a tool cannot approach from the opposite direction, only
        -- retry after coverage has progressed. Never repeat a blocked pass.
        local reversible = symmetric and (not gap.independent or gap.oppositeSafe)
        if gap.remaining > 0 and gap.attempts < maxAttempts and (reversible or gap.remaining ~= gap.lastAttemptRemaining) then
            local first = 1
            while gap.rows[first].remaining == 0 do first = first + 1 end
            local last = first
            while last < #gap.rows and gap.rows[last + 1].remaining > 0 do last = last + 1 end
            gap.attempts = gap.attempts + 1
            gap.lastAttemptRemaining = gap.remaining
            self.attemptsLeft = self.attemptsLeft - 1
            local opposite = reversible and gap.attempts == 2
            local sign = opposite and -1 or 1
            local from = gap.rows[first].from or (first - 1) * gap.step
            local to = gap.rows[last].to or last * gap.step
            local start = opposite and to or from
            local length = to - from
            local waypoints = {}
            local function append(d)
                local s = start + sign * d
                waypoints[#waypoints + 1] = {x = gap.x + s * gap.dx, z = gap.z + s * gap.dz}
                return #waypoints
            end
            local approach = math.max(3, math.abs(runIn or 0), front + 3)
            local tail = math.max(3, -back + 2, -(self.workBack or 0) + 2)
            if not finite(tail) or tail > 122 then return nil, self:pendingCount() end
            for i = math.ceil(approach), 1, -1 do append(-i) end
            local workStartIx = append(0)
            local steps = math.ceil(length)
            for i = 1, steps do append(length * i / steps) end
            local workEndIx = #waypoints
            for i = 1, math.ceil(tail) do append(length + i) end
            local course = Course(self.vehicle, waypoints, true)
            course:setOffset(offsetX or 0, 0)
            course:setWorkWidth(self.width)
            CpUtil.infoVehicle(self.vehicle, 'Makeup at %s %d: %.1f m, opposite direction %s, attempt %d/%d',
                    gap.independent and 'coverage line' or 'waypoint', gap.independent and gap.line.id or gap.endIx,
                    length, tostring(opposite), gap.attempts, maxAttempts)
            return {course = course, gap = gap, first = first, last = last, length = length,
                    startIx = gap.startIx, endIx = gap.endIx, workStartIx = workStartIx, workEndIx = workEndIx,
                    reverseDirection = opposite}, self:pendingCount()
        end
    end
    return nil, self:pendingCount()
end
