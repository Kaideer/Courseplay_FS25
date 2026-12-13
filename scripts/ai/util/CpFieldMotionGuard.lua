--- Merge the fast proximity sensors with a rate-limited prediction of the
--- complete articulated footprint. This controller can only reduce speed.
CpFieldMotionGuard = CpObject()

function CpFieldMotionGuard:init(strategy)
    self.strategy = strategy
    self.vehicle = strategy.vehicle
    self:reset()
end

function CpFieldMotionGuard:reset()
    self.sweep = nil
    self.course, self.forward, self.hit = nil, nil, nil
    self.boundaryMargin = nil
    self.curved = false
    self.blockedSince, self.lastHit, self.movingUntil, self.playerYield = nil, nil, nil, nil
    self.vergeX, self.vergeZ, self.vergeRun = nil, nil, 0
    self.nextProbe = 0
    self.refreshAt = 0
    self.pendingFarProbe = nil
end

local toolCurveMargin = 0.9
local toolCurveMaxSpeed = 1.5 -- m/s (5.4 km/h)
local toolCurveCrawlKmh = 3.6 -- cautious creep speed while steering inward around a bend

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function angleChange(from, to)
    return math.atan2(math.sin(to - from), math.cos(to - from))
end

local function isMoving(hit)
    if not hit then return false end
    local vehicle = hit.vehicle
    return hit.kind == 'moving' or (vehicle and vehicle.lastSpeedReal and math.abs(vehicle.lastSpeedReal) > 0.00015)
end

local function stepStraightReverse(g, start, prev, baseDist, delta)
    if g.tool then
        return CpRigSweep.backStep(g, start, prev, start.t, delta)
    end
    local d = baseDist + delta
    return CpRigSweep.advance(g, prev, start.x - d * math.cos(start.t),
            start.y - d * math.sin(start.t), start.t)
end

-- CpRigSweep:checkSegment steps in up to 0.6 m increments without bisection.
-- During controlled smart-entry reversing, refine a boundary hit to < 1 cm so
-- coarse step quantization does not falsely subtract up to 0.6 m of clearance.
local function refineStraightReverseBoundary(sweep, distance, clear, hit)
    local g = sweep and sweep.geometry
    if not g or not sweep.currentPose or not sweep.checkPose then return clear, hit end
    local start = sweep:currentPose()
    if not start then return clear, hit end
    local bend = 0
    if g.axleLength and g.axleLength > 0 then
        bend = distance * math.abs(math.sin(start.t - (start.tTrailer or start.t))) / g.axleLength
    end
    local n = math.max(1, math.ceil(distance / 0.6), math.ceil(bend * (g.reach or 1) / 0.55))
    local step = distance / n
    if step <= 0.02 then return clear, hit end
    local k = math.max(0, math.min(n - 1, math.floor(clear / step + 1e-6)))
    if k == 0 then
        local startOk, startHit = sweep:checkPose(start, false, true)
        if not startOk then return 0, startHit or hit end
    end
    local basePose = start
    for i = 1, k do
        basePose = stepStraightReverse(g, start, basePose, (i - 1) * step, step)
    end
    local baseDist = k * step
    local maxDelta = math.min(step, distance - baseDist)
    if maxDelta <= 0.01 then return clear, hit end
    local low, high, bestHit = 0, maxDelta, hit
    local pad = g.margin or 0.2
    local baseVerge = start.vergeRun or 0
    for _ = 1, 6 do
        local mid = (low + high) / 2
        local trial = stepStraightReverse(g, start, basePose, baseDist, mid)
        local valid, blocker = true, nil
        if g.tool then
            local hitchDiff = math.atan2(math.sin(trial.t - (trial.tTrailer or trial.t)),
                    math.cos(trial.t - (trial.tTrailer or trial.t)))
            if math.abs(hitchDiff) > math.rad(35) then
                valid, blocker = false, {kind = 'unknown', reason = 'hitch angle'}
            end
        end
        if valid then
            valid, blocker = sweep:checkPose(trial, false, (baseDist + mid) < pad)
        end
        if valid and sweep.boundary and sweep.boundary.centerOutside then
            if baseVerge + baseDist + mid > sweep.boundary.reach * 2 then
                valid, blocker = false, {kind = 'boundary', reason = 'off-field travel limit', part = 'tractor'}
            end
        end
        if valid then
            low = mid
        else
            if not blocker or blocker.kind ~= 'boundary' then
                -- Never downgrade a non-boundary obstacle discovered during refinement.
                return baseDist + low, blocker or bestHit
            end
            high, bestHit = mid, blocker
        end
    end
    return math.max(clear, baseDist + low), bestHit
end

-- Check whether the forward lookahead is genuinely curving (either an active
-- course bend ahead or an articulated hitch angle). Straight work rows with a
-- straight rig always return false and keep the full 1.6 m forward margin.
local function isCurvedLookAhead(sweep, ppc, distance)
    local g = sweep and sweep.geometry
    local start = sweep and sweep.currentPose and sweep:currentPose()
    if not start or not finite(start.x) or not finite(start.y) or not finite(start.t) then
        return false
    end
    if g and g.tool and finite(start.tTrailer) and
            math.abs(angleChange(start.t, start.tTrailer)) >= math.rad(5) then
        return true
    end
    local course = ppc and ppc.getCourse and ppc:getCourse()
    local index = ppc and ((ppc.getRelevantWaypointIx and ppc:getRelevantWaypointIx()) or
            (ppc.getCurrentWaypointIx and ppc:getCurrentWaypointIx()))
    if not course or not index or not course.getNumberOfWaypoints or not course.getWaypointPosition then
        return false
    end
    local last = course:getNumberOfWaypoints()
    local prevX, prevY, prevT = start.x, start.y, start.t
    local walked = 0
    local checkLimit = math.min(math.max(distance or 6, 8), 14)
    for ix = index, math.min(last, index + 24) do
        if course.isReverseAt and course:isReverseAt(ix) == true then break end
        local x, _, z = course:getWaypointPosition(ix)
        if not finite(x) or not finite(z) then break end
        local dx, dy = x - prevX, -z - prevY
        local segLen = math.sqrt(dx * dx + dy * dy)
        if segLen > 0.05 then
            local along = dx * math.cos(prevT) + dy * math.sin(prevT)
            local across = -dx * math.sin(prevT) + dy * math.cos(prevT)
            if walked > 0 or along > math.max(0.05, math.abs(across)) then
                local segT = math.atan2(dy, dx)
                if math.abs(angleChange(start.t, segT)) >= math.rad(8) then
                    return true
                end
                walked = walked + segLen
                prevX, prevY, prevT = x, -z, segT
                if walked >= checkLimit then break end
            end
        end
        if (course.switchingDirectionAt and course:switchingDirectionAt(ix)) or
                (course.isTemporary and not course:isTemporary() and
                        course.isTurnStartAtIx and course:isTurnStartAtIx(ix)) then
            break
        end
    end
    return false
end

-- CpRigSweep:checkSegment steps in up to 0.6 m increments without bisection.
-- Refine near-margin forward lookahead stationary/boundary hits to < 1 cm so
-- coarse step quantization does not falsely subtract up to 0.6 m of clearance.
local function refineForwardLookAhead(sweep, ppc, distance, coarseClear, coarseHit)
    local g = sweep and sweep.geometry
    if not g or not sweep.currentPose or not sweep.checkPose or not CpRigSweep or not CpRigSweep.advance then
        return coarseClear, coarseHit
    end
    local course = ppc and ppc.getCourse and ppc:getCourse()
    local index = ppc and ((ppc.getRelevantWaypointIx and ppc:getRelevantWaypointIx()) or
            (ppc.getCurrentWaypointIx and ppc:getCurrentWaypointIx()))
    if not course or not index or not course.getNumberOfWaypoints or not course.getWaypointPosition then
        return coarseClear, coarseHit
    end
    local start = sweep:currentPose()
    if not start or not finite(start.x) or not finite(start.y) or not finite(start.t) then
        return coarseClear, coarseHit
    end
    local last = course:getNumberOfWaypoints()
    local pose, total = start, 0
    local baseVerge = start.vergeRun or 0
    for ix = index, math.min(last, index + 96) do
        if course.isReverseAt and course:isReverseAt(ix) == true then break end
        local x, _, z = course:getWaypointPosition(ix)
        if not finite(x) or not finite(z) then break end
        local along = (x - pose.x) * math.cos(pose.t) + (-z - pose.y) * math.sin(pose.t)
        local across = -(x - pose.x) * math.sin(pose.t) + (-z - pose.y) * math.cos(pose.t)
        if total > 0 or along > math.max(0.05, math.abs(across)) then
            local dx, dy = x - pose.x, -z - pose.y
            local segDist = math.sqrt(dx * dx + dy * dy)
            local limit = math.min(segDist, distance - total)
            if not finite(segDist) or limit < 0 then break end
            local turn = 0
            if segDist > 0.001 and limit > 0 then
                local heading = math.atan2(dy, dx)
                turn = angleChange(pose.t, heading)
                local yawLimit = 1.25 * limit / (g.turnRadius or 1)
                turn = math.max(-yawLimit, math.min(yawLimit, turn))
                dx, dy = dx * limit / segDist, dy * limit / segDist
            else
                dx, dy = 0, 0
            end
            local bend = math.abs(turn)
            if g.axleLength and g.axleLength > 0 then
                bend = bend + limit * math.abs(math.sin(pose.t - (pose.tTrailer or pose.t))) / g.axleLength
            end
            local n = math.max(1, math.ceil(limit / 0.6), math.ceil(bend * (g.reach or 1) / 0.55))
            local step = limit / n
            if total + limit <= coarseClear + 1e-6 then
                local prev = pose
                for i = 1, n do
                    local frac = i / n
                    prev = CpRigSweep.advance(g, prev, pose.x + dx * frac, pose.y + dy * frac, pose.t + turn * frac)
                end
                pose = prev
                total = total + limit
                if total >= distance - 0.001 then return coarseClear, coarseHit end
            else
                if step <= 0.02 then return coarseClear, coarseHit end
                local k = math.max(0, math.min(n - 1, math.floor((coarseClear - total) / step + 1e-6)))
                if total == 0 and k == 0 then
                    local startOk, startHit = sweep:checkPose(pose, false, false)
                    if not startOk then return 0, startHit or coarseHit end
                end
                local basePose = pose
                for i = 1, k do
                    local frac = i / n
                    basePose = CpRigSweep.advance(g, basePose, pose.x + dx * frac, pose.y + dy * frac, pose.t + turn * frac)
                end
                local baseDist = total + k * step
                local low, high, bestHit = 0, 1, coarseHit
                for _ = 1, 6 do
                    local mid = (low + high) / 2
                    local frac = (k + mid) / n
                    local trial = CpRigSweep.advance(g, basePose, pose.x + dx * frac, pose.y + dy * frac, pose.t + turn * frac)
                    local valid, blocker = sweep:checkPose(trial, false, false)
                    if valid and sweep.boundary and sweep.boundary.centerOutside then
                        if baseVerge + baseDist + mid * step > sweep.boundary.reach * 2 then
                            valid, blocker = false, {kind = 'boundary', reason = 'off-field travel limit', part = 'tractor'}
                        end
                    end
                    if valid then
                        low = mid
                    else
                        -- Never downgrade a more severe obstacle or non-tool hit discovered during refinement.
                        if not blocker or blocker.kind ~= coarseHit.kind or
                                (coarseHit.part == 'tool' and blocker.part ~= 'tool') then
                            return math.max(coarseClear, baseDist + low * step), blocker or bestHit
                        end
                        high, bestHit = mid, blocker
                    end
                end
                return math.max(coarseClear, baseDist + low * step), bestHit
            end
        end
        if (course.switchingDirectionAt and course:switchingDirectionAt(ix)) or
                (course.isTemporary and not course:isTemporary() and
                        course.isTurnStartAtIx and course:isTurnStartAtIx(ix)) then
            break
        end
    end
    return coarseClear, coarseHit
end

--- Check a physical straight leg regardless of where PPC's lookahead ends.
--- In particular the work-end marker can still be many metres behind the tractor.
function CpFieldMotionGuard:probe(forward, distance, straight, gx, gz, nearDistance)
    -- Fold/rotation and variable-width tools can change during one course.
    -- Reuse the existing sweep and boundary guard whenever cached geometry is unchanged.
    if not self.sweep then
        self.sweep = CpRigSweep(self.vehicle, self.stay)
        self.refreshAt = g_time + 1000
    elseif g_time >= (self.refreshAt or 0) then
        local g = CpRigSweep.measure and CpRigSweep.measure(self.vehicle)
        local boundaryMismatch = self.stay and (
            (self.sweep.stayOnField == true and not self.sweep.boundary) or
            (self.sweep.boundary and (self.sweep.boundary.mode ~= self.mode or self.sweep.boundary.invalid))
        )
        if not g or g ~= self.sweep.geometry or not self.sweep.available or
                (self.sweep.stayOnField ~= nil and self.sweep.stayOnField ~= (self.stay == true)) or
                boundaryMismatch then
            self.sweep = CpRigSweep(self.vehicle, self.stay)
        end
        self.refreshAt = g_time + 1000
    end
    self.pendingFarProbe = nil
    -- Rolling the lookahead forward must not renew the allowance for an
    -- entire trip parallel to the edge. A new checked retreat is separate.
    if self.mode == 'smart' and self.sweep.boundary then
        local x, _, z = getWorldTranslation(self.vehicle:getAIDirectionNode())
        if self.sweep.boundary:contains(x,z) and CpFieldBoundaryGuard.onField(CpFieldUtil.isOnField(x,z)) then
            self.vergeX, self.vergeZ, self.vergeRun = nil, nil, 0
        else
            if self.vergeX then
                self.vergeRun = self.vergeRun + math.sqrt((x-self.vergeX)^2+(z-self.vergeZ)^2)
            end
            self.vergeX, self.vergeZ = x,z
        end
        self.sweep.vergeRun = self.vergeRun
    end
    if gx and gz then
        self.curved = false
        self.sweep:reset()
        local _,clear,hit = self.sweep:checkSegment(self.sweep:currentPose(),gx,gz,forward,distance)
        return clear,hit
    end
    if straight or forward ~= (not self.strategy.ppc:isReversing()) then
        self.curved = false
        local clear, hit = self.sweep:probeStraight(distance, forward, not forward)
        if not forward and self.boundaryMargin and hit and hit.kind == 'boundary'
                and hit.reason ~= 'off-field travel limit' and clear < distance - 0.01 then
            clear, hit = refineStraightReverseBoundary(self.sweep, distance, clear, hit)
        end
        return clear, hit
    end
    local splitFar = nearDistance and forward and not straight and not self.hit and
            distance > nearDistance + 1.0 and self.sweep.continueLookAhead ~= nil
    local probeDist = splitFar and nearDistance or distance
    local clear, hit, resume = self.sweep:lookAhead(self.strategy.ppc, probeDist)
    self.curved = forward and isCurvedLookAhead(self.sweep, self.strategy.ppc, distance) or false
    if not hit and splitFar and resume and clear < distance - 0.05 then
        self.pendingFarProbe = {
            resume = resume, distance = distance,
            startedAt = g_time, course = self.course
        }
    end
    if forward and hit and (hit.kind == 'stationary' or hit.kind == 'boundary')
            and hit.reason ~= 'off-field travel limit' and clear < probeDist - 0.01 and clear < 3.5 then
        clear, hit = refineForwardLookAhead(self.sweep, self.strategy.ppc, probeDist, clear, hit)
    end
    return clear, hit
end

--- Returns true only for a persistent contact after coming to a standstill.
--- A moving contact is waited out; a non-clearing queue is bounded as well.
--- Optional boundaryMargin applies ONLY to pure geometric/field/crop boundary
--- hits during controlled smart-entry reverse, never to stationary, moving,
--- unknown, or proximity-sensor obstacles.
function CpFieldMotionGuard:update(forward, straight, distanceLimit, stayOnField, gx, gz, boundaryMargin)
    local s = self.strategy
    local course = s.ppc:getCourse()
    if not course or s.frozen or s:isBeingHeld() then
        self:reset()
        return false
    end
    local margin = forward and 1.6 or 1.9
    local effectiveBoundaryMargin = (not forward and type(boundaryMargin) == 'number'
            and boundaryMargin > 0 and boundaryMargin < math.huge)
            and math.min(margin, boundaryMargin) or nil
    local mode = stayOnField and CpVehicleSettings.getTurnBoundaryMode(s.vehicle:getCpSettings())
    if course ~= self.course or forward ~= self.forward or straight ~= self.straight or
            self.stay ~= stayOnField or self.mode ~= mode or self.boundaryMargin ~= effectiveBoundaryMargin then
        self:reset()
        self.course, self.forward, self.straight = course, forward, straight
        self.stay, self.mode, self.boundaryMargin = stayOnField, mode, effectiveBoundaryMargin
    end
    local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
    local horizon = math.min(20, math.max(6, margin + speed * 1.3 + speed * speed / 5))
    if distanceLimit then horizon = math.min(horizon, math.max(0.5, distanceLimit)) end
    local nearHorizon = math.min(horizon, math.max(6, margin + speed * 0.6 + speed * speed / 5))
    local freshProbe = false
    if g_time >= self.nextProbe then
        freshProbe = true
        local ok, distance, hit = pcall(self.probe, self, forward, horizon, straight, gx, gz, nearHorizon)
        if not ok then
            distance, hit = 0, {kind='unknown', reason='sweep unavailable'}
            self.sweep = nil
            self.pendingFarProbe = nil
        end
        -- A boundary reason describes a positive veto, not missing data.
        -- Retry missing geometry, but do not let any mode drive blindly.
        if hit and hit.kind == 'unknown' and hit.reason == 'unavailable' then
            self.sweep = nil
            self.pendingFarProbe = nil
        end
        self.distance, self.hit = distance, hit
        self.probedAt = g_time
        self.nextProbe = g_time + (self.hit and 160 or 250)
    elseif self.pendingFarProbe then
        local pending = self.pendingFarProbe
        self.pendingFarProbe = nil
        if pending.course == course and g_time - pending.startedAt <= 120 and
                self.sweep and self.sweep.continueLookAhead then
            local ok, farDist, farHit = pcall(self.sweep.continueLookAhead, self.sweep, pending.resume, pending.distance)
            if not ok then
                self.distance, self.hit = 0, {kind='unknown', reason='sweep unavailable'}
                self.probedAt = g_time
                self.sweep = nil
            elseif farHit then
                if farHit.kind == 'unknown' and farHit.reason == 'unavailable' then
                    self.sweep = nil
                end
                self.distance, self.hit = farDist, farHit
                self.probedAt = pending.startedAt
                self.nextProbe = math.min(self.nextProbe, g_time + 160)
            else
                self.distance, self.hit = farDist, nil
            end
        end
    end
    local sweepD = self.hit and math.max(0, self.distance - speed * (g_time - self.probedAt) / 1000) or math.huge
    local sensor = s.proximityController.lastContact
    if sensor and (sensor.time ~= g_time or sensor.forward ~= forward) then sensor = nil end
    local sensorD = (sensor and type(sensor.distance) == 'number') and sensor.distance or math.huge
    local hitMoving = isMoving(self.hit)
    local sensorMoving = isMoving(sensor)
    local hitIsPlayer = hitMoving and self.hit and self.hit.reason == 'player'
    if hitMoving or sensorMoving then
        if hitIsPlayer and not sensorMoving then
            -- Keep a short probe-interval window for player pedestrians so
            -- stepping clear of the safe zone resumes immediately without a 3 s wait.
            self.playerYield = true
            self.movingUntil = g_time + 400
        else
            self.playerYield = nil
            self.movingUntil = g_time + 3000
        end
    elseif freshProbe and self.playerYield then
        self.movingUntil = nil
        self.playerYield = nil
        if not self.hit and not (sensor and sensor.stopped) then
            self.lastHit = nil
            self.blockedSince = nil
        end
    end
    local moving = self.movingUntil and g_time < self.movingUntil
    local toolCurve = forward and not straight and not moving and self.curved and speed <= toolCurveMaxSpeed and
            self.hit and self.hit.kind == 'stationary' and self.hit.part == 'tool'
    local sweepMargin = margin
    if effectiveBoundaryMargin and not moving and self.hit and self.hit.kind == 'boundary' then
        sweepMargin = effectiveBoundaryMargin
    elseif toolCurve then
        sweepMargin = toolCurveMargin
    end
    local sweepRoom = sweepD - sweepMargin - speed * 0.35
    local sensorRoom = sensorD - margin - speed * 0.35
    if moving then
        sweepRoom = sweepRoom - 1
        sensorRoom = sensorRoom - 1
    end
    local room = math.min(sweepRoom, sensorRoom)
    -- Once braking or holding for a contact, require > 0.12 m of clearance
    -- (exceeding 1 km/h crawl braking 0.278 * 0.35 ≈ 0.10 m) before releasing,
    -- preventing zero-hysteresis stop-start chatter at the exact margin wall.
    local holdRoom = (self.blockedSince or self.lastHit) and 0.12 or 0
    if room <= holdRoom or (sensor and sensor.stopped) then
        s:setMaxSpeed(0)
        self.lastHit = g_time
        if AIUtil.isStopped(self.vehicle) then
            local sensorLimiting = sensor and (not self.hit or sensorRoom < sweepRoom or (sensor.stopped and sweepRoom > 0))
            local obstacle = not sensorLimiting and self.hit or nil
            local reportD = obstacle and sweepD or sensorD
            if not self.blockedSince then
                self.blockedSince = g_time
                s:debug('Holding for %s obstacle, %.1f m, forward %s, part %s, reason %s',
                        obstacle and obstacle.kind or 'sensor', reportD, tostring(forward),
                        obstacle and obstacle.part or '-', obstacle and obstacle.reason or '-')
            end
            local elapsed = g_time - self.blockedSince
            local wait = moving and 15000 or (obstacle and obstacle.kind == 'stationary' and 1800 or 4000)
            if elapsed >= wait then
                if sensorLimiting then self.hit = nil end
                return true, moving, reportD
            end
        end
    elseif self.lastHit and g_time - self.lastHit < 350 then
        s:setMaxSpeed(0)
    else
        self.blockedSince, self.lastHit = nil, nil
        if room < math.huge then
            local limitKmh = math.sqrt(2 * 2.5 * room) * 3.6
            if toolCurve then
                local normalRoom = math.max(0, sweepD - margin - speed * 0.35)
                local normalKmh = math.sqrt(2 * 2.5 * normalRoom) * 3.6
                limitKmh = math.min(limitKmh, math.max(normalKmh, toolCurveCrawlKmh))
            end
            s:setMaxSpeed(math.max(1, limitKmh))
        end
    end
    return false
end
