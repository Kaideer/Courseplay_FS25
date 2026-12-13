--- Select a stop on the final straight reverse of a headland turn.
--- Distances are measured along the outgoing work line from the full
--- front-marker target. The coverage planner alone can authorize shortening.
CpSmartTurnEntry = {}

-- Live motion guard and reverse-stop selection share these reserves so a
-- certified boundary stop is not prematurely halted by its own live guard,
-- while physical obstacles keep the full strict sensor/collision clearance.
CpSmartTurnEntry.boundaryGuardMargin = 0.6
CpSmartTurnEntry.brakeMargin = 0.75
CpSmartTurnEntry.obstacleMargin = 2.2
CpSmartTurnEntry.contactMargin = 0.30
CpSmartTurnEntry.swayLateral = 0.20
CpSmartTurnEntry.swayYaw = math.rad(1.0)
-- Bounded settle tolerances applied only *after* a stopped entry has passed
-- the strict initial gate. Heavy implements hitting the ground can briefly
-- rock the chassis or settle a few centimetres without genuine rolling/drift.
CpSmartTurnEntry.settleLongitudinalMargin = 0.1
CpSmartTurnEntry.settleDistance = 0.2 + CpSmartTurnEntry.settleLongitudinalMargin
CpSmartTurnEntry.settleMaxDrift = 0.2
CpSmartTurnEntry.settleMaxSpeed = 0.00018 -- ~0.65 km/h transient chassis-rock ceiling
CpSmartTurnEntry.settleRockGraceMs = 400
local minimumHitchCos = math.cos(math.rad(35))
local swayOffsets = {
    {lat = 1, yaw = 1},
    {lat = -1, yaw = -1},
    {lat = 1, yaw = -1},
    {lat = -1, yaw = 1},
}

local function rigRearExtent(geometry)
    local back = 0
    for _, box in ipairs(geometry and geometry.boxes or {}) do
        local b = (box.back or 0) + (box.trailer and (geometry.hitchZ or 0) or 0)
        if b < back then back = b end
    end
    return back
end

-- Perturb pose by lateral offset and yaw pivoted around the rear extent so
-- the rear center shifts by exact (0, lat) and rotates by dyaw without
-- amplifying trailer length into an unrealistic lateral swing.
local function makeSwayPose(pose, c, s, lat, dyaw, pivot)
    local sd, cd = math.sin(dyaw), math.cos(dyaw)
    local along = pivot * (1 - cd)
    local side = lat - pivot * sd
    return {
        x = pose.x + along * c - side * s,
        y = pose.y + along * s + side * c,
        t = pose.t + dyaw,
        tTrailer = pose.tTrailer and (pose.tTrailer + dyaw) or nil,
        d = (pose.d or 0) - 1e-4,
        vergeRun = pose.vergeRun
    }
end

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function unavailable(reason)
    return nil, {kind = 'unknown', reason = reason}
end

-- State3D is in (x, -z), whereas fullGoal and the heading are in game
-- coordinates. Positive distance is *ahead* of the complete work start.
local function workLine(pose, goal, yaw)
    if not pose or not goal or not finite(yaw) or not finite(goal.x) or not finite(goal.z)
            or not finite(pose.x) or not finite(pose.y) or not finite(pose.t)
            or (pose.tTrailer ~= nil and not finite(pose.tTrailer)) then return end
    local t = CpMathUtil.angleFromGame(yaw)
    local c, s = math.cos(t), math.sin(t)
    local x, y = pose.x - goal.x, pose.y + goal.z
    return x * c + y * s, y * c - x * s, t, c, s
end

local function allowance(maxShortening)
    return finite(maxShortening) and math.max(0, maxShortening) or 0
end

--- Dynamic rig-scaled small-gap ceiling for preflight, switch and live
--- blocked-in-place lowering when a confirmed fixed boundary or stationary
--- obstacle sits slightly past the zero-gap shortening allowance.
--- Strictly bounded within CpFieldWorkCoverage:planBlockedStart's cap
--- (min(6, max(2.5, width * 0.5))) so preflight and runtime never disagree.
function CpSmartTurnEntry.maxBlockedExcess(width, workDepth)
    if not finite(width) or width <= 0 then return 0 end
    local depth = (finite(workDepth) and workDepth > 0) and workDepth or 0
    local widthTerm = math.max(1.0, width * 0.25)
    local depthTerm = math.min(0.5, depth * 0.04)
    local coverageCap = math.min(6.0, math.max(2.5, width * 0.5))
    return math.min(3.5, coverageCap, widthTerm + depthTerm)
end

-- Positive while the tractor must still back up. All consumers use the
-- same unshifted work-start frame and the currently approved shortening.
function CpSmartTurnEntry.distance(vehicle, entry)
    local x, _, z = getWorldTranslation(vehicle:getAIDirectionNode())
    return (x - entry.full.x) * math.sin(entry.yaw) + (z - entry.full.z) * math.cos(entry.yaw)
            - entry.shortening
end

-- A contact from the previous drive update is still relevant before the
-- next sensor pass. Do not treat a queue or moving obstacle as a new start.
function CpSmartTurnEntry.movingContact(strategy)
    local guard = strategy and strategy.recovery and strategy.recovery.guard
    local proximity = strategy and strategy.proximityController
    -- Missing controllers or an invalid live contact cannot certify a safe
    -- direction change. An installed sensor with no hit is a clear reading.
    if not guard or not proximity or not finite(g_time) then return true end
    if guard.movingUntil and (not finite(guard.movingUntil) or g_time < guard.movingUntil) then return true end
    if guard.hit and guard.hit.kind ~= 'stationary' and guard.hit.kind ~= 'boundary' then return true end
    local sensor = proximity.lastContact
    if not sensor then return false end
    if type(sensor) ~= 'table' or not finite(sensor.time) or sensor.time > g_time then return true end
    if g_time - sensor.time > 500 then return false end
    if not sensor.vehicle then return sensor.stopped == true and not guard.hit end
    if type(sensor.vehicle) ~= 'table' then return true end
    local speed = sensor.vehicle.lastSpeedReal
    return not finite(speed) or math.abs(speed) > 0.00015
end

--- Called only once stopped and aligned. No braking distance is required
--- when no further reversing is requested. Still check the entire footprint.
function CpSmartTurnEntry.stopped(sweep, pose, fullGoal, headingRadGame, maxShortening)
    local distance, side = workLine(pose, fullGoal, headingRadGame)
    if not sweep or not finite(distance) or not finite(side) or math.abs(side) > 0.2 or distance < -0.2
            or distance > allowance(maxShortening) then
        return unavailable('outside covered start')
    end
    local clear, hit = sweep:checkPose(pose)
    if not clear then return nil, hit end
    if sweep.checkLowerPose then
        local lowerOk, lowerHit = sweep:checkLowerPose(pose)
        if not lowerOk then return nil, lowerHit end
    end
    return math.max(0, distance)
end

--- Prefer the entire entry. If clearance runs out, find the first contact
--- along that same path. Never search for a free endpoint beyond a blocker.
---@return number|nil shortening metres, zero for a complete entry
---@return table|nil obstruction that prevented a safe entry
---@return number|nil minimum shortening demanded by a fixed obstacle beyond the covered limit
---@param softMaximum number|nil optional zero-gap ceiling capping the extra contactMargin buffer
function CpSmartTurnEntry.select(sweep, startPose, fullGoal, headingRadGame, maxShortening, softMaximum)
    local distance, side, t, c, s = workLine(startPose, fullGoal, headingRadGame)
    if not sweep or not sweep.available or not finite(distance) or not finite(side)
            or math.abs(side) > 1 + 0.1 * distance then
        return unavailable('invalid reverse geometry')
    end
    if distance <= 0 then
        return CpSmartTurnEntry.stopped(sweep, startPose, fullGoal, headingRadGame, maxShortening)
    end
    local maximum = math.min(distance, allowance(maxShortening))
    local geometry = sweep.geometry
    if math.cos(startPose.t - t) <= 0 or (geometry.tool and
            (not startPose.tTrailer or math.cos(startPose.t - startPose.tTrailer) < minimumHitchCos)) then
        return unavailable('invalid reverse heading')
    end
    -- The reverse controller follows the work line, even if braking left
    -- the tractor slightly off it. Keep the actual initial hitch angle.
    local axis = {x = fullGoal.x + distance * c, y = -fullGoal.z + distance * s}
    local function remaining(pose)
        return (pose.x - fullGoal.x) * c + (pose.y + fullGoal.z) * s
    end
    local function advance(pose, step)
        if geometry.tool then
            return CpRigSweep.backStep(geometry, axis, pose, t, step)
        end
        local fraction = math.min(1, step / math.max(step, remaining(pose)))
        local lateral = ((pose.y - axis.y) * c - (pose.x - axis.x) * s) * fraction
        local yaw = math.atan2(math.sin(t - pose.t), math.cos(t - pose.t))
        local limit = step / geometry.turnRadius
        return CpRigSweep.advance(geometry, pose, pose.x - step * c + lateral * s,
                pose.y - step * s - lateral * c, pose.t + math.max(-limit, math.min(limit, yaw)))
    end

    local clear, hit = sweep:checkPose(startPose)
    if not clear then return nil, hit end
    local pose, minimum = startPose, 0
    local pastBoundary = false
    local history = {startPose}
    local pivot = rigRearExtent(geometry)

    local function checkSwayAt(basePose, offset)
        local lat = offset.lat * CpSmartTurnEntry.swayLateral
        local dyaw = offset.yaw * CpSmartTurnEntry.swayYaw
        return sweep:checkPose(makeSwayPose(basePose, c, s, lat, dyaw, pivot), false)
    end

    -- Verify realistic reverse tracking sway (lateral offset + heading micro-sway)
    -- against the rear boundary only. Any perturbation already blocked ~2 m ahead
    -- on the same centerline belongs to a parallel side boundary (e.g. outer
    -- headland pass #1) and is ignored rather than falsely rejecting the leg.
    local function applyBoundarySway(clearPose, baseHit)
        local bestPose, bestHit = clearPose, baseHit
        local bestRem = remaining(clearPose)
        local function findRefIdx(targetRem)
            for i = #history, 1, -1 do
                if remaining(history[i]) >= targetRem + 2.0 then return i end
            end
            return 1
        end
        for _, offset in ipairs(swayOffsets) do
            local ok, swayHit = checkSwayAt(bestPose, offset)
            if not ok then
                if not swayHit or (swayHit.kind ~= 'boundary' and swayHit.kind ~= 'stationary') then
                    return nil, swayHit
                end
                if swayHit.kind == 'boundary' then
                    local refIdx = findRefIdx(bestRem)
                    local refOk, refHit = checkSwayAt(history[refIdx], offset)
                    if not refOk and (not refHit or (refHit.kind ~= 'boundary' and refHit.kind ~= 'stationary')) then
                        return nil, refHit
                    end
                    if refOk then
                        local loIdx = refIdx
                        local hiIdx = #history
                        while hiIdx > loIdx and remaining(history[hiIdx]) <= bestRem do
                            hiIdx = hiIdx - 1
                        end
                        local failPose = bestPose
                        if hiIdx > loIdx then
                            local hiOk, hiHit = checkSwayAt(history[hiIdx], offset)
                            if not hiOk then
                                if not hiHit or (hiHit.kind ~= 'boundary' and hiHit.kind ~= 'stationary') then
                                    return nil, hiHit
                                end
                                if hiHit.kind == 'boundary' then swayHit = hiHit end
                                local lo, hi = loIdx, hiIdx
                                while hi - lo > 1 do
                                    local mid = math.floor((lo + hi) / 2)
                                    local mOk, mHit = checkSwayAt(history[mid], offset)
                                    if mOk then
                                        lo = mid
                                    else
                                        if not mHit or (mHit.kind ~= 'boundary' and mHit.kind ~= 'stationary') then
                                            return nil, mHit
                                        end
                                        hi = mid
                                        if mHit.kind == 'boundary' then swayHit = mHit end
                                    end
                                end
                                loIdx = lo
                                failPose = history[hi]
                            else
                                loIdx = hiIdx
                            end
                        end
                        local startSeg = history[loIdx]
                        local segDist = remaining(startSeg) - remaining(failPose)
                        if segDist > 0.001 then
                            local low, high, lastGood = 0, segDist, startSeg
                            for _ = 1, 6 do
                                local mid = (low + high) / 2
                                local trial = advance(startSeg, mid)
                                if remaining(trial) >= remaining(startSeg) then break end
                                local tOk, tHit = checkSwayAt(trial, offset)
                                if tOk then
                                    low, lastGood = mid, trial
                                else
                                    if not tHit or (tHit.kind ~= 'boundary' and tHit.kind ~= 'stationary') then
                                        return nil, tHit
                                    end
                                    high = mid
                                    if tHit.kind == 'boundary' then swayHit = tHit end
                                end
                            end
                            local r = remaining(lastGood)
                            if r > bestRem then
                                bestPose, bestRem, bestHit = lastGood, r, swayHit
                            end
                        else
                            local r = remaining(startSeg)
                            if r > bestRem then
                                bestPose, bestRem, bestHit = startSeg, r, swayHit
                            end
                        end
                    end
                end
            end
        end
        return bestPose, bestHit
    end

    local function poseAtRemaining(targetRem)
        if targetRem >= remaining(history[1]) - 1e-4 then
            return history[1]
        end
        local ref = history[1]
        for i = #history, 1, -1 do
            if remaining(history[i]) >= targetRem - 1e-4 then
                ref = history[i]
                break
            end
        end
        local delta = remaining(ref) - targetRem
        if delta <= 1e-4 then return ref end
        return advance(ref, delta)
    end

    -- Physical transit (and braking reserve) may legally borrow flat neighbouring land.
    -- Before accepting the final lowering stop, verify that the implement's real working
    -- faces at that pose stay strictly inside authorized work ground.
    local function verifyLoweringContact(minPhys)
        if not sweep.checkLowerPose then return minPhys end
        local stopPose = poseAtRemaining(minPhys)
        local ok, lHit = sweep:checkLowerPose(stopPose)
        if ok then return minPhys end
        if not lHit or (lHit.kind ~= 'boundary' and lHit.kind ~= 'stationary') then
            return nil, lHit
        end
        local startRem = remaining(history[1])
        local startOk, startHit = sweep:checkLowerPose(history[1])
        if not startOk then
            return nil, startHit or lHit
        end
        local loIdx, hiIdx = 1, #history
        while hiIdx > loIdx and remaining(history[hiIdx]) < minPhys - 1e-4 do
            hiIdx = hiIdx - 1
        end
        local failPose = stopPose
        if hiIdx > loIdx then
            local hiOk, hiHit = sweep:checkLowerPose(history[hiIdx])
            if hiOk then
                loIdx = hiIdx
            else
                if not hiHit or (hiHit.kind ~= 'boundary' and hiHit.kind ~= 'stationary') then
                    return nil, hiHit
                end
                lHit = hiHit
                local lo, hi = loIdx, hiIdx
                while hi - lo > 1 do
                    local mid = math.floor((lo + hi) / 2)
                    local mOk, mHit = sweep:checkLowerPose(history[mid])
                    if mOk then
                        lo = mid
                    else
                        if not mHit or (mHit.kind ~= 'boundary' and mHit.kind ~= 'stationary') then
                            return nil, mHit
                        end
                        hi, lHit = mid, mHit
                    end
                end
                loIdx, failPose = lo, history[hi]
            end
        end
        local startSeg = history[loIdx]
        local segDist = remaining(startSeg) - remaining(failPose)
        local lastGood = startSeg
        if segDist > 0.001 then
            local low, high = 0, segDist
            for _ = 1, 7 do
                local mid = (low + high) / 2
                local trial = advance(startSeg, mid)
                if remaining(trial) >= remaining(startSeg) then break end
                local tOk, tHit = sweep:checkLowerPose(trial)
                if tOk then
                    low, lastGood = mid, trial
                else
                    if not tHit or (tHit.kind ~= 'boundary' and tHit.kind ~= 'stationary') then
                        return nil, tHit
                    end
                    high, lHit = mid, tHit
                end
            end
        end
        local exactMin = math.max(minPhys, remaining(lastGood))
        local contactMargin = CpSmartTurnEntry.contactMargin or 0.30
        if exactMin > maximum then
            return nil, lHit, exactMin + contactMargin
        end
        local bufferCap = (finite(softMaximum) and exactMin <= softMaximum + 1e-4) and softMaximum or maximum
        local buffered = math.min(bufferCap, startRem, exactMin + contactMargin)
        if buffered > exactMin + 1e-4 then
            local bufOk = sweep:checkLowerPose(poseAtRemaining(buffered))
            if bufOk then return buffered end
        end
        return exactMin
    end

    -- At most 134 m of reverse travel. Refine only the interval where
    -- clearance first fails, to within 0.35 / 2^6 metres.
    for _ = 1, 384 do
        local position = remaining(pose)
        local left = position - minimum + CpSmartTurnEntry.obstacleMargin
        if left <= 0.0001 then return verifyLoweringContact(minimum) end
        local step = math.min(0.35, left)
        -- Test the exact braking limit before moving on to the longer
        -- sensor reserve. A clear full entry must win even at a tight edge.
        local brakeLimit = position + CpSmartTurnEntry.brakeMargin
        if not pastBoundary and brakeLimit > 0.0001 then step = math.min(step, brakeLimit) end
        local nextPose = advance(pose, step)
        if remaining(nextPose) >= position or
                (geometry.tool and math.cos(nextPose.t - nextPose.tTrailer) < minimumHitchCos) then
            return unavailable('unstable backing')
        end
        clear, hit = sweep:checkPose(nextPose, pastBoundary)
        if clear then
            pose = nextPose
            if not pastBoundary then
                history[#history + 1] = pose
                if remaining(pose) <= -CpSmartTurnEntry.brakeMargin + 0.0001 then
                    local swayClear, swayHit = applyBoundarySway(pose, nil)
                    if not swayClear then return nil, swayHit end
                    if swayHit then
                        minimum = math.max(minimum, remaining(swayClear) + CpSmartTurnEntry.brakeMargin)
                        if minimum > maximum then return nil, swayHit, minimum end
                        pose = swayClear
                    end
                    pastBoundary = true
                end
            end
        else
            -- A moving contact must be waited out. Missing measurements
            -- never justify an early work start.
            if not hit or (hit.kind ~= 'stationary' and hit.kind ~= 'boundary') then return nil, hit end
            local low, high, lastClear = 0, step, pose
            for _ = 1, 6 do
                local mid = (low + high) / 2
                local trial = advance(pose, mid)
                local valid, blocker = sweep:checkPose(trial, pastBoundary)
                if valid then
                    low, lastClear = mid, trial
                else
                    if not blocker or (blocker.kind ~= 'stationary' and blocker.kind ~= 'boundary') then
                        return nil, blocker
                    end
                    high, hit = mid, blocker
                end
            end
            local fieldEdge = hit.kind == 'boundary'
            if fieldEdge then
                if pastBoundary then return nil, hit end
                local swayClear, swayHit = applyBoundarySway(lastClear, hit)
                if not swayClear then return nil, swayHit end
                lastClear, hit = swayClear, swayHit or hit
            end
            local reserve = fieldEdge and CpSmartTurnEntry.brakeMargin or CpSmartTurnEntry.obstacleMargin
            minimum = math.max(minimum, remaining(lastClear) + reserve)
            if minimum > maximum then return nil, hit, minimum end
            if not fieldEdge then return verifyLoweringContact(minimum) end
            -- The field limit is now fixed. Probe the sensor reserve beyond
            -- it for physical obstructions only. No accepted pose can cross it.
            pastBoundary, pose = true, lastClear
        end
    end
    return unavailable('reverse probe budget')
end

-- A single pull-ahead may straighten a slightly skewed hitch or recover
-- from braking a few centimetres short. Both legs must fit before starting.
-- The normal reverse driver will recheck the actual switch pose afterwards.
function CpSmartTurnEntry.correction(sweep, entry, steeringLength)
    local pose = sweep:currentPose()
    local distance, side, t, c, s = workLine(pose, entry.full, entry.yaw)
    local slack = math.cos(math.rad(8))
    if not finite(distance) or not finite(side) or math.abs(side) > 0.5 or
            math.abs(distance - entry.shortening) > CpSmartTurnEntry.obstacleMargin or
            math.cos(pose.t - t) < slack or (sweep.geometry.tool and
            (not pose.tTrailer or math.cos(pose.tTrailer - pose.t) < slack)) then
        return unavailable('outside local correction range')
    end
    local pull = math.min(5, math.max(2.5, (steeringLength or 0) / 3))
    local target = distance + pull
    local x, z = entry.full.x + target*c, entry.full.z - target*s
    local finish, _, hit = sweep:checkSegment(pose, x, z, true)
    if not finish then return nil, hit end
    local margin = CpSmartTurnEntry.brakeMargin
    local reserve, _, obstacle = sweep:checkSegment(finish, x + margin*c, z - margin*s, true)
    if not reserve then return nil, obstacle end
    local shift, blocker = CpSmartTurnEntry.select(sweep, finish, entry.full, entry.yaw, entry.maximum)
    if not shift or shift >= target - margin then return nil, blocker end
    return {target = target, totalDistance = pull + target - shift, started = g_time, course = Course.createFromTwoWorldPositions(
            sweep.vehicle, pose.x, -pose.y, x, z, 0, 0, 0, 0.75, false)}
end
