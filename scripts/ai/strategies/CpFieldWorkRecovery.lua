--- Per-job recovery for a single ordinary field worker. The main course is
--- never replaced by a reverse, approach or makeup path. All stored indices
--- and work gaps refer to the main course.
CpFieldWorkRecovery = CpObject()

function CpFieldWorkRecovery:init(strategy)
    self.s, self.vehicle = strategy, strategy.vehicle
    self.main = strategy.fieldWorkCourse
    self.coverage = CpFieldWorkCoverage(self.vehicle, self.main, strategy.workWidth)
    self.guard = CpFieldMotionGuard(strategy)
    self.failures = {}
end

function CpFieldWorkRecovery:notify(key, ...)
    local text = string.format(g_i18n:getText(key), ...)
    self.s:info('%s', text)
    if self.vehicle.isClient and g_localPlayer and g_localPlayer:getCurrentVehicle() == self.vehicle then
        g_currentMission:showBlinkingWarning(text, 6000)
    end
end

function CpFieldWorkRecovery:observe()
    local s = self.s
    if s.state == s.states.WORKING or s.state == s.states.MAKEUP or
            (self.plan and s.state == s.states.DRIVING_TO_WORK_START_WAYPOINT and
                s.workStarter and s.workStarter.workStartHandler:oneLowered()) or
            (s.state == s.states.TURNING and s.aiTurn and s.aiTurn:isFinishingRow()) or
            AIUtil.isReversing(self.vehicle) then
        self.coverage:observe()
    end
end

-- Look up to the last lift trigger before driving the finishing leg.
-- The rolling horizon then tracks changes in the obstacle's position.
function CpFieldWorkRecovery:reviewFinish(turn)
    local remaining = turn.workEndHandler:distanceToLift(turn:getRaiseImplementNode(), turn)
    self.finishPreview = nil
    if remaining <= 0 then return end
    local sweep = CpRigSweep(self.vehicle, self.s:isTurnOnFieldActive())
    local distance, hit = sweep:probeStraight(math.min(65, remaining), true)
    if hit then
        self.finishPreview = turn
        self.s:debug('Finish at main waypoint %d: %s blocks %s in %.1f m (%s, mode %s), limiting approach',
                turn.turnContext.turnStartWpIx, hit.kind, hit.part or 'rig', distance, hit.reason or 'physical contact',
                CpVehicleSettings.getTurnBoundaryMode(self.s.settings))
    end
end

function CpFieldWorkRecovery:cancelSearch()
    local s = self.s
    s.pathfinderController:cancel()
    s.pathfinder, s.pathfindingDoneObject, s.pathfindingDoneCallbackFunc = nil, nil, nil
end

function CpFieldWorkRecovery:delete()
    self:cancelSearch()
    local s = self.s
    if s.aiTurn and s.ppc.waypointListener == s.aiTurn then
        s.aiTurn:releaseTurnListeners()
    end
    self.action, self.turn, self.plan, self.rejoin = nil, nil, nil, nil
end

--- Changes of direction and new searches are deferred to the next stationary
--- update, outside the PPC, proximity or pathfinder callback that requested one.
function CpFieldWorkRecovery:hold(action, mayBack)
    local s = self.s
    self:cancelSearch()
    self.action, self.mayBack = action, mayBack
    self.readyAt = g_time + math.max(750, s:getLoweringDurationMs())
    self.guard:reset()
    s.state = s.states.RECOVERY_HOLD
    s:setMaxSpeed(0)
    s.pendingWorkEntry, s.initialTurnIx, s.alignmentWatch = nil, nil, nil
    s.aiOffsetZ, s.tightTurnOffset = 0, 0
    s:raiseImplements()
end

function CpFieldWorkRecovery:queueMakeup()
    local prior = self.plan
    self.plan, self.rejoin, self.turn = nil, nil, nil
    local demand = self.s.demand
    if demand then
        if not demand.reviewed then
            demand:review(false)
            return
        elseif prior and prior.gap.ground then
            demand:spotCheck(prior, false)
            return
        end
    end
    self:hold('makeup', false)
end

function CpFieldWorkRecovery:unfinished()
    local n = self.coverage:pendingCount()
    if n > 0 then
        self:notify('CP_fieldwork_unfinished', n)
        return true
    end
    return false
end

function CpFieldWorkRecovery:stop(reason)
    local s = self.s
    self:cancelSearch()
    s:setMaxSpeed(0)
    s:info('Fieldwork recovery stopped: %s', reason)
    s:raiseImplements()
    local message = self:unfinished() and AIMessageCpWorkIncomplete or
            (self.rejoin and self.rejoin.corner and AIMessageCpBoundaryUnsafe or AIMessageCpErrorNoPathFound)
    self.vehicle:stopCurrentAIJob(message.new())
end

local function finiteNumber(value)
    return type(value) == 'number' and value > -math.huge and value < math.huge
end

local function waypointAngleRad(course, ix, wp)
    if wp and finiteNumber(wp.angle) then
        return math.rad(wp.angle)
    end
    local nxt = wp and course:getWaypoint(ix + 1)
    if wp and nxt and finiteNumber(wp.x) and finiteNumber(wp.z) and finiteNumber(nxt.x) and finiteNumber(nxt.z) then
        local dx, dz = nxt.x - wp.x, nxt.z - wp.z
        if dx * dx + dz * dz > 1e-6 then
            return math.atan2(dx, dz)
        end
    end
end

-- Check whether edge (i - 1) -> i stays on the same continuous working pass
-- without crossing a turn, connector, headland transition, reverse switch,
-- island bypass/headland change, boundary change, or selective-demand patch.
local function sameWorkStep(course, i, start, prev, point, patches, patch, crossBend)
    if not prev or not point then return false end
    if course:isTurnStartAtIx(i - 1) or
            (course.isHeadlandTurnAtIx and course:isHeadlandTurnAtIx(i)) or
            course:isOnConnectingPath(i) or course:isHeadlandTransition(i) or
            course:shouldUsePathfinderToNextWaypoint(i - 1) then
        return false
    end
    if prev.rev or point.rev or (course.isReverseAt and (course:isReverseAt(i - 1) or course:isReverseAt(i))) then
        return false
    end
    if (prev.isRowEnd and prev:isRowEnd()) or (point.isRowStart and point:isRowStart()) then
        return false
    end
    if patches and patch ~= patches[i] then
        return false
    end
    if start.getBoundaryId or point.getBoundaryId then
        local sb = start.getBoundaryId and start:getBoundaryId()
        local pb = point.getBoundaryId and point:getBoundaryId()
        if sb ~= pb then return false end
    end
    local sa, pa = start.attributes, point.attributes
    if sa and pa then
        if sa.getHeadlandPassNumber and pa.getHeadlandPassNumber and
                sa:getHeadlandPassNumber() ~= pa:getHeadlandPassNumber() then
            return false
        end
        if sa.getRowNumber and pa.getRowNumber then
            local r1, r2 = sa:getRowNumber(), pa:getRowNumber()
            if r1 and r2 and r1 ~= r2 then return false end
        end
        local sBypass = sa.isIslandBypass and sa:isIslandBypass() == true or false
        local pBypass = pa.isIslandBypass and pa:isIslandBypass() == true or false
        if sBypass ~= pBypass or (crossBend and pBypass) then return false end
        local sIsland = sa.isIslandHeadland and sa:isIslandHeadland() == true or false
        local pIsland = pa.isIslandHeadland and pa:isIslandHeadland() == true or false
        if sIsland ~= pIsland then return false end
    end
    return true
end

local function straightRunAhead(course, i, angleI, start, patches, patch, minAhead, maxWp)
    local ahead = 0
    local prev = course:getWaypoint(i)
    for k = i + 1, math.min(i + 24, maxWp) do
        local pt = course:getWaypoint(k)
        if not sameWorkStep(course, k, start, prev, pt, patches, patch, true) then
            break
        end
        local d = course:getDistanceBetweenWaypoints(i, k)
        if not finiteNumber(d) then break end
        ahead = d
        if ahead >= minAhead then return true end
        if course:isTurnStartAtIx(k) or (course.isHeadlandTurnAtIx and course:isHeadlandTurnAtIx(k)) then
            break
        end
        local ptAngle = waypointAngleRad(course, k, pt)
        if not ptAngle or math.abs(CpMathUtil.getDeltaAngle(angleI, ptAngle)) > math.rad(12) then
            break
        end
        prev = pt
    end
    return ahead >= minAhead
end

--- Find a downstream entry with enough space for a straight run-in. Never
--- jump over a turn, connector, headland transfer or a change of row.
--- When blocked inside a continuous curved headland bend, continue past the
--- bend onto a bounded straight outgoing work section on the same pass.
function CpFieldWorkRecovery:downstream(ix)
    local s, course = self.s, self.main
    local lead = math.max(5, -s:getWorkStartApproachOffset(), s.turningRadius)
    local distance = lead + math.max(s.turningRadius, s.workWidth)
    local lastWp = course:getNumberOfWaypoints()
    local start = course:getWaypoint(ix)
    if not start or course:isOnConnectingPath(ix) then return end
    local startAngle = waypointAngleRad(course, ix, start)
    if not startAngle then return end
    local patches = s.demand and s.demand.patchByIx
    local patch = patches and patches[ix]
    if s.demand and s.demand.patches and not patch then return end
    local maxBendDistance = math.min(90, math.max(60, distance * 2))
    local minAhead = math.min(12, math.max(4, -(s.frontMarkerDistance or 0) + 1, (s.workWidth or 0) * 0.5))
    local prev, prevAngle = start, startAngle
    local bent, cumTurn = false, 0
    for i = ix + 1, math.min(ix + 96, lastWp - 1) do
        local point = course:getWaypoint(i)
        if not sameWorkStep(course, i, start, prev, point, patches, patch, bent) then break end
        local angle = waypointAngleRad(course, i, point)
        if not angle then break end
        cumTurn = cumTurn + math.abs(CpMathUtil.getDeltaAngle(prevAngle, angle))
        local d = course:getDistanceBetweenWaypoints(ix, i)
        if not finiteNumber(d) then break end
        local deltaFromStart = math.abs(CpMathUtil.getDeltaAngle(startAngle, angle))
        if not bent and deltaFromStart > math.rad(18) then
            bent = true
            local pa = point.attributes
            if pa and pa.isIslandBypass and pa:isIslandBypass() then break end
        end
        if not bent then
            if d >= distance and not course:isTurnStartAtIx(i) and
                    not (course.isHeadlandTurnAtIx and course:isHeadlandTurnAtIx(i)) then
                return i
            end
        else
            if cumTurn > math.rad(150) or d > maxBendDistance then break end
            if d >= distance and not course:isTurnStartAtIx(i) and
                    not (course.isHeadlandTurnAtIx and course:isHeadlandTurnAtIx(i)) then
                local backRun = 0
                for k = i - 1, ix, -1 do
                    local pt = course:getWaypoint(k)
                    local ptAngle = pt and waypointAngleRad(course, k, pt)
                    if not ptAngle or math.abs(CpMathUtil.getDeltaAngle(angle, ptAngle)) > math.rad(12) then
                        break
                    end
                    backRun = course:getDistanceBetweenWaypoints(k, i)
                    if backRun >= lead then break end
                end
                if backRun >= lead and straightRunAhead(course, i, angle, start, patches, patch, minAhead, lastWp) then
                    return i
                end
            end
        end
        prev, prevAngle = point, angle
    end
end

function CpFieldWorkRecovery:rejoinAt(ix)
    local s = self.s
    self.action, self.turn, self.nextIx = nil, nil, nil
    s:resetApproachOffset()
    s.alignmentAttempts = 0
    s:requestWorkStartRealignment(self.main, ix)
    s.turnContext.forwardOnlyRecovery = true
    local wp = self.main:getWaypoint(ix)
    self.rejoin = wp and {ix = ix, origin = ix, start = {x = wp.x, z = wp.z}, alternatives = 0} or {ix = ix, shifted = true}
end

function CpFieldWorkRecovery:rememberReentry(turn, originalNode)
    local ix = turn.turnContext.turnEndWpIx
    local r = self.rejoin
    if r and r.corner and r.origin == ix and turn.guardedHeadland then
        -- Rebuilding a rejected turn does not grant a new set of attempts
        -- or move the beginning of the original, still unworked wedge.
        return
    end
    local entry = turn.turnContext.smartEntry
    if entry and entry.targetIx then originalNode = turn.turnContext.workStartNode end
    local x, _, z = getWorldTranslation(originalNode or turn:getLowerImplementNode())
    -- The original corner owns the retreat and traffic budgets even when a
    -- nearby entry gets a fresh RowStartOrFinishContext and alignment counter.
    self.rejoin = {ix = ix, origin = ix, start = {x = x, z = z}, alternatives = 0,
            corner = turn.guardedHeadland and turn.turnContext or nil}
end

local attemptLimits = {search=6, route=2, pull=2, correction=1, extension=1, retreat=1}
local function finite(value)
    return type(value) == 'number' and value > -math.huge and value < math.huge
end

-- Count searches separately from actual commands. A rejected candidate
-- doesn't consume travel, but moving the entry must not restart the budget.
function CpFieldWorkRecovery:reserveApproach(kind, distance)
    local s = self.s
    local corner = self.rejoin and self.rejoin.corner
    if (kind == 'correction' or kind == 'extension') and s.aiTurn and s.aiTurn.guardedHeadland then
        -- A turn may need local alignment before the first path search.
        corner = corner or s.aiTurn.turnContext
    end
    if not corner then return true end
    local limit = attemptLimits[kind]
    if not limit or not finite(distance) or distance < 0 or (kind ~= 'search' and distance <= 0) then return false end
    if not corner.approachBudget then
        local front, back = corner.frontMarkerDistance or s.frontMarkerDistance, corner.backMarkerDistance or s.backMarkerDistance
        if not finite(front) or not finite(back) or not finite(s.turningRadius) or s.turningRadius <= 0 or
                not finite(s.workWidth) or s.workWidth <= 0 then return false end
        local reach = math.max(math.abs(front), math.abs(back))
        -- Allow one verified detour around the corner, with space to
        -- straighten the hitch before and after it, not repeated loops.
        local length = 2 * math.pi * s.turningRadius + 2 * reach + s.workWidth
        corner.approachBudget = {distance=0, limit=math.max(40, length)}
    end
    local budget = corner.approachBudget
    local n = (budget[kind] or 0) + 1
    if n > limit or budget.distance + distance > budget.limit then
        s:info('Corner %d: refusing %s %d/%d, total travel %.1f + %.1f m, limit %.1f m',
                corner.turnEndWpIx, kind, n, limit, budget.distance, distance, budget.limit)
        return false
    end
    budget[kind], budget.distance = n, budget.distance + distance
    return true
end

-- A moving obstacle may leave. Hold still, then repeat the actual clearance
-- check. The wait budget follows the corner across all approach candidates.
function CpFieldWorkRecovery:waitForTraffic(corner)
    corner.trafficWaits = (corner.trafficWaits or 0) + 1
    if corner.trafficWaits > 5 then
        self.mayBack, self.action = false, 'failed'
        return
    end
    self.readyAt = math.max(self.readyAt, g_time + 3000)
end

-- The finish event and coverage accounting have already run. An unsafe
-- complete maneuver says nothing about the shorter, straight retreat.
-- Release the turn listeners once and test that retreat only after braking.
function CpFieldWorkRecovery:recoverRejectedCorner(turn, stage, hit)
    local s, tc = self.s, turn.turnContext
    if self.plan or turn.callbackFunction or not turn.guardedHeadland or stage == 'generation' then return false end
    local moving = (hit and hit.kind == 'moving') or CpSmartTurnEntry.movingContact(s)
    if not moving then
        -- The checked shortening / alignment alternatives on the outgoing
        -- leg are exhausted. Retreating on the incoming line cannot remove
        -- a crop boundary or a fixed obstacle at that same final stop.
        if stage == 'entry reverse' and hit and (hit.kind == 'boundary' or hit.kind == 'stationary') then
            s:info('Corner %d: fixed exit obstruction, keep straight retreat available for a blocked approach',
                    tc.turnEndWpIx)
            return false
        end
        if tc.retreatAttempted or tc.retreatBlocked or not AIUtil.canBackAtHeadland(self.vehicle) then return false end
    end
    turn.replanning, tc.smartEntry = true, nil
    turn:releaseTurnListeners()
    s.aiTurn, self.turn = nil, turn
    self:rememberReentry(turn)
    self:hold('finishTurn', not moving)
    if moving then self:waitForTraffic(tc) end
    return true
end

local function probeForward(s, sweep)
    return sweep:probeStraight(math.max(2, math.min(12, 0.7 * s.turningRadius)), true)
end

-- A short search alone does not establish that the start is obstructed.
-- Confirm a contact on the actual rig's forward sweep, not at the goal.
function CpFieldWorkRecovery:onBlockedApproachStart(maxDistance, trailerOnly)
    local s, r = self.s, self.rejoin
    if not r or not r.corner or self.plan or s.state ~= s.states.WAITING_FOR_PATHFINDER then return false end
    local sweep = CpRigSweep(self.vehicle, s:isTurnOnFieldActive())
    local clear, hit = probeForward(s, sweep)
    local moving = (hit and hit.kind == 'moving') or CpSmartTurnEntry.movingContact(s)
    if not moving and (trailerOnly or not hit or (hit.kind ~= 'stationary' and hit.kind ~= 'boundary')) then
        return false
    end
    s:info('Corner %d: search reached %.1f m, forward sweep %s at %.1f m, retreat tried %s',
            r.origin, maxDistance, hit and hit.kind or 'traffic', clear, tostring(r.corner.retreatAttempted == true))
    if moving then
        self:hold('retryApproach', false)
        self:waitForTraffic(r.corner)
    elseif not r.corner.retreatAttempted and not r.corner.retreatBlocked and AIUtil.canBackAtHeadland(self.vehicle) then
        self:hold('retryApproach', true)
    elseif clear < 2 then
        -- Repeating the search for another goal from this same stopped
        -- position cannot clear an immediate obstruction at the tractor.
        self:hold('failed', false)
    else
        return false
    end
    return true
end

-- A bypass can share a headland pass number with the outer work line.
-- A recovery search on that line must not jump onto or across the bypass.
local function samePerimeter(origin, point)
    if not point then return false end
    if origin.getBoundaryId and (not point.getBoundaryId or point:getBoundaryId() ~= origin:getBoundaryId()) then
        return false
    end
    local a = point.attributes
    return not (a and ((a.isIslandBypass and a:isIslandBypass()) or
            (a.isIslandHeadland and a:isIslandHeadland())))
end

-- A failed entry is different from an obstacle in the middle of a working
-- pass. Run-in distance belongs *behind* the entry. It must never be used
-- as a minimum amount of work to skip.
function CpFieldWorkRecovery:nearestEntry(rejoin, requested)
    local s, course = self.s, self.main
    local origin = rejoin.origin
    local a = course:getWaypoint(origin)
    if not a or not rejoin.start then return end
    local patches = s.demand and s.demand.patchByIx
    local patch = patches and patches[origin]
    local node = s.turnNodes.entryCheck or CpUtil.createNode('entryCheck', 0, 0, 0)
    s.turnNodes.entryCheck = node
    s:resetApproachOffset()
    local scoreEntry = rejoin.corner and s.scoreCornerEntry
    local offset = s:getWorkStartApproachOffset()
    local radius = math.min(28, math.max(12, s.workWidth, 2 * s.turningRadius, -offset + 6))
    if scoreEntry then
        local reach = math.abs(rejoin.corner.backMarkerDistance or s.backMarkerDistance or 0)
        radius = math.min(55, math.max(radius, 2 * s.turningRadius + reach, -offset + reach + s.workWidth))
    end
    local sharedSweep = CpRigSweep and CpRigSweep(self.vehicle, s:isTurnOnFieldActive()) or nil
    local best, distance, score
    -- A best-fit candidate can be beyond an earlier viable one. A failed
    -- approach never commits the interval or rules out that shorter option.
    for i = origin + 1, math.min(origin + 36, course:getNumberOfWaypoints()-1) do
        local point = course:getWaypoint(i)
        local d = course:getDistanceBetweenWaypoints(origin,i)
        if not point or not finite(d) or d > radius or not CpDemandPlanner.isWorkEdge(course, i-1) or
                not CpDemandPlanner.isWorkEdge(course, i) or course:isTurnStartAtIx(i) or
                course:isHeadlandTurnAtIx(i) or patches and patch ~= patches[i] or
                math.abs(CpMathUtil.getDeltaAngle(math.rad(point.angle), math.rad(a.angle))) > math.rad(35) then
            break
        end
        local nextPoint = course:getWaypoint(i + 1)
        if rejoin.corner and (not samePerimeter(a, point) or not samePerimeter(a, nextPoint)) then break end
        local straight = nextPoint and
                math.abs(CpMathUtil.getDeltaAngle(math.rad(nextPoint.angle), math.rad(point.angle))) <= math.rad(12)
        -- A front implement's lateWorkStartNode may already lie beyond
        -- the next vertex. Do not reverse the skipped interval.
        local ahead = (point.x-rejoin.start.x)*a.dx + (point.z-rejoin.start.z)*a.dz
        local unused = i ~= rejoin.ix and not (rejoin.tried and rejoin.tried[i]) and i > (rejoin.from or origin)
        if straight and ahead > 0.1 and ahead <= 60 and unused and (not requested or requested == i) then
            course:setNodeToWaypoint(node, i)
            if sharedSweep and sharedSweep.reset then sharedSweep:reset() end
            if scoreEntry then
                local cost = s:scoreCornerEntry(rejoin, node, i, d, sharedSweep)
                if finite(cost) and (not score or cost < score) then
                    best, distance, score = i, d, cost
                end
            elseif i > rejoin.ix and s:limitWorkStartApproach(node, math.min(offset, -s.frontMarkerDistance-3), sharedSweep) then
                return i,d
            end
        end
    end
    return best,distance
end

local function stageEntry(r, ix)
    r.tried = r.tried or {}
    r.tried[r.ix], r.tried[ix] = true, true
    r.ix, r.pending, r.alternatives = ix, true, r.alternatives + 1
end

-- The turn itself has reached a checked, shifted stop on the outgoing
-- tangent. Preserve the ORIGINAL start, not the shifted lowering node.
-- No path search is needed and the pending interval is not yet committed.
function CpFieldWorkRecovery:stageCornerEntry(turn, target)
    local tc, course = turn.turnContext, self.main
    local origin = tc.turnEndWpIx
    if self.plan or not turn.guardedHeadland or tc.arcReference or not tc.workStartNode or
            target ~= origin + 1 or not CpDemandPlanner.isWorkEdge(course, origin) or
            not CpDemandPlanner.isWorkEdge(course, target) or course:isTurnStartAtIx(target) or
            course:isHeadlandTurnAtIx(target) then return false end
    local patches = self.s.demand and self.s.demand.patchByIx
    if patches and patches[origin] ~= patches[target] then return false end
    local a = course:getWaypoint(origin)
    if not a or not samePerimeter(a, course:getWaypoint(target)) or
            not samePerimeter(a, course:getWaypoint(target+1)) then return false end
    self:rememberReentry(turn, tc.workStartNode)
    local r = self.rejoin
    if r.pending and r.ix == target then return true end
    if r.ix ~= origin or r.alternatives >= 4 or (r.tried and r.tried[target]) then return false end
    stageEntry(r, target)
    return true
end

function CpFieldWorkRecovery:shiftEntry(r, target, reason)
    local s = self.s
    if not r or r.shifted or (self.rejoin and self.rejoin ~= r) or
            not s.turnContext or s.turnContext.turnEndWpIx ~= r.ix or r.alternatives >= 4 then return false end
    local ix, distance = self:nearestEntry(r, target)
    if not ix then return false end
    s:info('Original entry %d unavailable (%s), trying nearby main waypoint %d, %.1f m along work line',
            r.origin, tostring(reason), ix, distance)
    self:cancelSearch()
    self.guard:reset()
    stageEntry(r, ix)
    self.rejoin, self.turn, self.action = r, nil, nil
    s.course, s.alignmentAttempts = self.main, 0
    s:requestWorkStartRealignment(self.main, ix)
    s.turnContext.forwardOnlyRecovery = true
    return true
end

-- Account for the skipped work only once the new entry is aligned and lowered.
-- A rejected candidate, like a reversing PPC cursor, conveys no progress.
function CpFieldWorkRecovery:commitEntry(ix)
    local r = self.rejoin
    if not r or not r.pending or r.ix ~= ix then return end
    self.coverage:interrupt(ix, r.from or r.origin, nil, r.from and self.main:getWaypoint(r.from) or r.start)
    if self.s.demand then self.s.demand:passed(ix) end
    r.pending, r.from = nil, ix
end

function CpFieldWorkRecovery:onFailedApproach(reason)
    if self.plan then
        self:queueMakeup()
        return true
    end
    local s, r = self.s, self.rejoin
    local tc = s.turnContext
    local turn = s.state == s.states.TURNING and s.aiTurn
    if turn then
        if turn.callbackFunction or turn:isFinishingRow() or turn.replanning then return false end
        if turn.tryRecoverSmartEntry and turn:tryRecoverSmartEntry(reason) then return true end
        if not turn.guardedHeadland or turn.state ~= turn.states.ENDING_TURN then return false end
        -- Preserve the actual corner (half-width, overshoot, plow side and
        -- late start). A fresh row context here would lose all four.
        self:cancelSearch()
        self.guard:reset()
        s:info('Retry original corner entry at main waypoint %d: %s', tc.turnEndWpIx, reason)
        turn:requestWorkStartRealignment()
        return true
    end
    if not tc or s.state == s.states.RECOVERY_HOLD or s.state == s.states.RECOVERY_BACKING or
            s.state == s.states.RETURNING_TO_START or s.demand and s.demand.reviewed then return false end
    if s.state ~= s.states.STOPPING_TO_REALIGN and s.state ~= s.states.WAITING_FOR_PATHFINDER and
            s.state ~= s.states.DRIVING_TO_WORK_START_WAYPOINT and s.state ~= s.states.REVERSING_TO_REALIGN and
            s.state ~= s.states.DEMAND_ADVANCE then return false end
    if s.state ~= s.states.STOPPING_TO_REALIGN and s:canRetryWorkStart() then
        self:cancelSearch()
        s:requestWorkStartRealignment(self.main, tc.turnEndWpIx, tc)
        return true
    end
    if not r and s.demand and s.demand.patches then
        local ix = tc.turnEndWpIx
        local x, _, z = getWorldTranslation(tc.recoveryTarget or tc.workStartNode)
        r = {ix = ix, origin = ix, start = {x=x, z=z}, alternatives = 0}
    end
    return self:shiftEntry(r, nil, reason)
end

function CpFieldWorkRecovery:interruptTurn(turn, forward)
    local s, tc = self.s, turn.turnContext
    local finishing = turn:isFinishingRow() or turn.state == turn.states.INITIALIZING
    if finishing then
        local finishIx = tc:isHeadlandCorner() and tc.turnEndWpIx or tc.turnStartWpIx
        turn.workEndHandler:registerInterruptedFinish(turn, finishIx)
        if s.demand then s.demand:passed(finishIx) end
        self:notify('CP_fieldwork_finish_blocked', finishIx)
        s:info('Interrupted row finish on main course at %d, pending work sections: %d',
                finishIx, self.coverage:pendingCount())
    end
    turn:releaseTurnListeners()
    s.aiTurn = nil
    self.turn = turn
    self:rememberReentry(turn)
    self:hold(finishing and 'finishTurn' or 'approach', forward)
    if finishing then
        s:raiseControllerEvent(AIDriveStrategyCourse.onFinishRowEvent, tc:isHeadlandCorner())
    end
end

function CpFieldWorkRecovery:interruptMain()
    local s, course = self.s, self.main
    local ix = course:getLastPassedWaypointIx() or s.ppc:getRelevantWaypointIx() or course:getCurrentWaypointIx()
    local target = self:downstream(ix)
    if target then
        -- Include the still-unworked tail behind the tractor.
        self.coverage:interrupt(target)
        self.nextIx = target
        self:hold('rejoin', true)
        return
    end
    -- A stopped tractor may never reach PPC's turn-start trigger. Use the
    -- same context as a normal turn and record the real remaining footprint.
    for i = ix, math.min(ix + 96, course:getNumberOfWaypoints() - 1) do
        if course:isOnConnectingPath(i) then
            self:hold('failed', false)
            return
        end
        if course:isOnConnectingPath(i + 1) or course:shouldUsePathfinderToNextWaypoint(i) then
            s:resetApproachOffset()
            s.turnContext = RowStartOrFinishContext(self.vehicle, course, i, i, s.turnNodes, s.workWidth,
                    s.frontMarkerDistance, s.backMarkerDistance, 0, 0)
            local finish = FinishRowOnly(self.vehicle, s, s.ppc, s.proximityController, s.turnContext)
            finish:registerTurnEndCallback(s, course:isOnConnectingPath(i + 1) and s.startConnectingPath
                    or s.startPathfindingToNextWaypoint)
            self:interruptTurn(finish, true)
            return
        end
        if course:isTurnStartAtIx(i) then
            s:resetApproachOffset()
            s:startTurn(i)
            self:interruptTurn(s.aiTurn, true)
            return
        end
    end
    if course:getNumberOfWaypoints() - ix <= 96 and course:getDistanceToLastWaypoint(ix) < 60 then
        self.coverage:interrupt(course:getNumberOfWaypoints())
        if s.demand then s.demand:passed(course:getNumberOfWaypoints()) end
        self:queueMakeup()
        self.mayBack = self.coverage:pendingCount() > 0
    else
        self:hold('failed', false)
    end
end

--- Only a short, checked straight retreat. Trailer reversing through a
--- curved path is never enabled by this maneuver.
function CpFieldWorkRecovery:backAway()
    local s, vehicle = self.s, self.vehicle
    self.mayBack = false
    if not AIUtil.isStopped(vehicle) then return false, 'braking' end
    if not AIUtil.canBackAtHeadland(vehicle) then return false, 'capability' end
    if CpSmartTurnEntry.movingContact(s) then return false, 'moving' end
    local tractor = vehicle:getAIDirectionNode()
    local rear = s.ppc:getReverserNode(true)
    local sweep = CpRigSweep(vehicle, s:isTurnOnFieldActive())
    if not sweep.available or (sweep.geometry.tool and (not rear or rear == 0 or rear == tractor)) then
        return false, 'missing rear reference'
    end
    rear = rear or tractor
    if rear == 0 or not CpMathUtil.isSameDirection(rear, tractor, 6) then return false, 'hitch angle' end
    local pose = sweep:currentPose()
    if not pose or (sweep.geometry.tool and (not pose.tTrailer or
            math.cos(pose.t - pose.tTrailer) < math.cos(math.rad(6)))) then
        return false, 'hitch pose'
    end
    local _, aheadHit = probeForward(s, sweep)
    if aheadHit and aheadHit.kind == 'moving' then return false, 'moving' end
    if self.action == 'retryApproach' and not aheadHit then return false, 'start cleared' end
    if self.action == 'retryApproach' and aheadHit.kind ~= 'stationary' and aheadHit.kind ~= 'boundary' then
        return false, 'unknown obstruction'
    end
    local distance = math.min(10, math.max(4, 0.7 * s.turningRadius))
    if self.action == 'finishTurn' and self.turn.turnContext:isHeadlandCorner() then
        local tc = self.turn.turnContext
        local _, _, ahead = localToLocal(tc.turnEndWpNode.node, tractor, 0, 0, 0)
        local tangent = s.turningRadius * math.tan(math.rad(math.abs(tc.directionChangeDeg)) / 2)
        if ahead < 0 then
            -- Leave room for stopping just before the tangent. Passing it
            -- would put the original first reverse target ahead of us.
            distance = math.min(20, tangent - ahead - CpSmartTurnEntry.brakeMargin)
        else
            distance = math.min(distance, tangent - ahead - 1)
        end
    end
    if distance < 2 then return false, 'already behind tangent' end
    -- Leave enough reserve for the live rear sensor and braking at the
    -- recovery speed. Never shorten through a moving or unmeasured hazard.
    local reserve = CpSmartTurnEntry.obstacleMargin + 0.3
    local clear, hit = sweep:probeStraight(distance + reserve, false, true)
    if hit and hit.kind ~= 'stationary' and hit.kind ~= 'boundary' then return false, hit.kind end
    distance = math.min(distance, clear - reserve)
    if distance < 2 then return false, 'rear clearance' end
    local x, _, z = localToWorld(rear, 0, 0, -distance - reserve)
    local tx, _, tz = getWorldTranslation(tractor)
    local rx, _, rz = getWorldTranslation(rear)
    sweep:reset()
    local safe, _, obstacle = sweep:checkSegment(pose, tx + x - rx, tz + z - rz, false, nil, true)
    if not safe then return false, obstacle and obstacle.kind or 'rear sweep' end
    if not self:reserveApproach('retreat', distance) then return false, 'distance budget' end
    s:debug('Clear rear and sides, backing %.1f m before replanning', distance)
    s.state = s.states.RECOVERY_BACKING
    s.ppc:setShortLookaheadDistance()
    s:startCourse(Course.createFromNode(vehicle, rear, 0, 0, -distance, -1, true), 1)
    return true
end

function CpFieldWorkRecovery:endBacking(blocked)
    local s = self.s
    s:setMaxSpeed(0)
    s.state = s.states.RECOVERY_HOLD
    if blocked and self.action == 'finishTurn' then self.action = 'approach' end
    if blocked and self.action == 'retryApproach' then self.action = 'failed' end
    self.readyAt = g_time + 350
    self.guard:reset()
end

function CpFieldWorkRecovery:continueTurn(action)
    local s, turn = self.s, self.turn
    self.turn = nil
    local tc = turn.turnContext
    s.course = self.main
    s:resetApproachOffset()
    if turn.callbackFunction and turn.callbackObject then
        -- FinishRowOnly owns the connector. Its caller knows the next work point.
        self.rejoin = nil
        turn.callbackFunction(turn.callbackObject, tc.turnEndWpIx)
    elseif action == 'finishTurn' and turn.guardedHeadland and AIUtil.canBackAtHeadland(self.vehicle) then
        -- Rebuild from the *actual* stopped pose. The normal guarded turn
        -- preflight can still reject this candidate and request a forward path.
        s.aiTurn = CourseTurn(self.vehicle, s, s.ppc, s.proximityController, tc, self.main, s.workWidth)
        s.state = s.states.TURNING
        s.aiTurn:startTurn()
    else
        -- An interrupted shifted reverse has not handed off to the new
        -- waypoint. Replan from the original line, never its temporary node.
        if tc.smartEntry and tc.smartEntry.targetIx then tc.smartEntry = nil end
        tc.forwardOnlyRecovery = true
        tc.recoveryTarget = turn:getLowerImplementNode()
        s:requestWorkStartRealignment(self.main, tc.turnEndWpIx, tc)
    end
end

function CpFieldWorkRecovery:continueAfterStop()
    if self.mayBack then
        local corner = self.rejoin and self.rejoin.corner
        local backing, reason
        if corner and (corner.retreatAttempted or corner.retreatBlocked) then
            self.mayBack, reason = false, corner.retreatBlocked or 'retreat already tried'
        else
            backing, reason = self:backAway()
        end
        if corner then
            if backing then
                corner.retreatAttempted = true
            elseif reason == 'moving' or reason == 'braking' then
                self.mayBack = true
                self:waitForTraffic(corner)
                return
            elseif reason == 'already behind tangent' then
                -- No incoming leg is needed here. The forward pathfinder
                -- may subsequently discover a real obstacle at its start.
                self.action = 'approach'
            elseif reason == 'start cleared' then
                -- A transient contact can clear during braking. Do not
                -- consume the one actual retreat or reset the search count.
                corner.clearedStarts = (corner.clearedStarts or 0) + 1
                if corner.clearedStarts > 2 then self.action = 'failed' end
            else
                corner.retreatBlocked = reason
                self.s:info('Corner %d: straight retreat unavailable (%s)', self.rejoin.origin, reason)
                if self.action == 'finishTurn' then self.action = 'approach' end
                if self.action == 'retryApproach' or reason == 'distance budget' then self.action = 'failed' end
            end
        end
        if backing then return end
    end
    local action = self.action
    self.action = nil
    if action == 'ground' then
        self.s.state = self.s.states.DEMAND_CHECK
    elseif action == 'demand' then
        self.s.demand:continueAfterStop()
    elseif action == 'finishTurn' or action == 'approach' then
        self:continueTurn(action)
    elseif action == 'retryApproach' then
        local s = self.s
        s.course, s.alignmentAttempts = self.main, 0
        s:requestWorkStartRealignment(self.main, s.turnContext.turnEndWpIx, s.turnContext)
    elseif action == 'rejoin' then
        self:rejoinAt(self.nextIx)
    elseif action == 'makeup' then
        self:planMakeup()
    else
        self:stop('No safe continuation available')
    end
end

--- Working the neighboring pass may already have covered a gap
--- by the time we return. Re-read the ledger before reserving each attempt.
function CpFieldWorkRecovery:planMakeup(confirmedPlan)
    local s = self.s
    if not s.demand and self.coverage:pendingCount() > 0 then
        -- Unknown operations can be consumptive or destructive. The original
        -- full-field job is allowed, but geometry alone cannot authorize a
        -- second application after an interruption.
        self:stop('No reliable ground-state reader for an automatic repair')
        return
    end
    s:resetApproachOffset()
    local offset = self.main:getOffset()
    local symmetric = math.abs(offset) < 0.1 and not (s.haveRotatablePlow and s:haveRotatablePlow())
    local runIn = math.max(5, -s:getWorkStartApproachOffset())
    local plan, remaining = confirmedPlan, self.coverage:pendingCount()
    if not plan then
        plan, remaining = self.coverage:nextPass(s.frontMarkerDistance, s.backMarkerDistance, runIn, offset, symmetric)
        if plan and plan.gap.ground and s.demand then
            s.demand:spotCheck(plan, true)
            return
        end
    end
    if not plan then
        if s.demand and not s.demand.verified then
            s.demand:review(true)
        elseif remaining > 0 then
            self:stop('No more feasible makeup passes')
        else
            self:notify('CP_fieldwork_makeup_done')
            s.course = self.main
            s:finishFieldWork()
        end
        return
    end
    self.plan = plan
    local ix, course = plan.workStartIx, plan.course
    local yaw = course:getWaypointYRotation(ix)
    -- AI back markers can be far behind the last active tine. Use the
    -- measured working footprint for run-out, not the rear bumper.
    local _, back = self.coverage:getWorkingExtents()
    local runOut = math.max(1, math.ceil(-(back or s.backMarkerDistance) + 0.5))
    plan.stopIx = math.min(course:getNumberOfWaypoints(), plan.workEndIx + runOut)
    -- Try a long straight run-in first. If the edge is obstructed we can
    -- shorten the lead, but never relax the accuracy or collision checks.
    local check = CpHeadlandTurnCheck(self.vehicle, s:isTurnOnFieldActive())
    local stage
    for _, first in ipairs({1, math.max(1, ix - math.ceil(math.max(4, s.frontMarkerDistance + 3)))}) do
        local sx, _, sz = course:getWaypointPosition(first)
        local pose = State3D(sx, -sz, CpMathUtil.angleFromGame(yaw))
        pose:setTrailerHeading(pose.t)
        check:reset()
        if check:forwardClear(course, first, plan.stopIx, pose) then
            stage = first
            break
        end
    end
    if not stage then
        s:debug('No safe run-in or run-out for makeup at %d', plan.gap.independent and plan.gap.line.id or plan.endIx)
        self:queueMakeup()
        return
    end
    if plan.gap.independent then
        self:notify('CP_coverage_makeup_start', plan.gap.line.id)
    else
        self:notify('CP_fieldwork_makeup_start', plan.endIx)
    end
    plan.stage = stage
    s.turnContext = RowStartOrFinishContext(self.vehicle, course, ix, ix, s.turnNodes,
            s.workWidth, s.frontMarkerDistance, s.backMarkerDistance, 0, 0)
    s.turnContext.forwardOnlyRecovery = true
    s.state = s.states.WAITING_FOR_PATHFINDER
    local context = PathfinderContext(self.vehicle):allowReverse(false):mustBeAccurate(true)
            :ignoreFruit(not s.settings.avoidFruit:getValue())
    if s:isTurnOnFieldActive() then
        local mode = CpVehicleSettings.getTurnBoundaryMode(s.settings)
        local guard = check.boundary
        if not guard or guard.mode ~= mode then
            local geometry = check.geometry or CpRigSweep.measure(self.vehicle)
            guard = CpFieldBoundaryGuard(self.vehicle, geometry, mode)
        end
        context:offFieldPenalty(100):boundaryGuard(guard)
    end
    local stageDist = 0
    if course.getDistanceBetweenVehicleAndWaypoint then
        local d = course:getDistanceBetweenVehicleAndWaypoint(self.vehicle, stage)
        if finite(d) then stageDist = d end
    else
        local sx, _, sz = course:getWaypointPosition(stage)
        local vx, _, vz = getWorldTranslation(self.vehicle:getAIDirectionNode())
        if finite(sx) and finite(sz) and finite(vx) and finite(vz) then
            stageDist = math.sqrt((sx - vx) ^ 2 + (sz - vz) ^ 2)
        end
    end
    local makeupMaxIter = math.min(15000, math.max(4000, math.floor(stageDist * 50 + (s.turningRadius or 10) * 150)))
    if context.maxIterations then context:maxIterations(makeupMaxIter) end
    if context.yieldMs then context:yieldMs(6) end
    if context.maxTimeMs then context:maxTimeMs(4000) end
    s.pathfinderController:registerListeners(self, self.onMakeupPath)
    s.pathfinderController:findPathToWaypoint(context, course, stage, offset, 0, 0)
end

-- StartRowOnly appends a straight leg extending beyond the work start. For
-- tiny patches the tractor can reach the planned stop before handing over.
function CpFieldWorkRecovery:atMakeupLimit()
    local plan, s = self.plan, self.s
    if not plan or not s.workStarter or s.workStarter.state == s.workStarter.states.DRIVING_TO_ROW then
        return false
    end
    local _, _, dz = plan.course:getWaypointLocalPosition(self.vehicle:getAIDirectionNode(), plan.stopIx)
    local _, _, rowZ = localToLocal(self.vehicle:getAIDirectionNode(), s.turnContext.workStartNode, 0, 0, 0)
    local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
    if rowZ > 0 then s:setMaxSpeed(math.min(6, math.max(1, dz * 2))) end
    return self.coverage:isCovered(plan) or (rowZ > 0 and dz <= 0.2 + speed * 0.25 + speed^2 / 5)
end

function CpFieldWorkRecovery:onMakeupPath(controller, success, course)
    local s, plan = self.s, self.plan
    if not plan or s.state ~= s.states.WAITING_FOR_PATHFINDER then return end
    local check = CpHeadlandTurnCheck(self.vehicle, s:isTurnOnFieldActive())
    if not success or not course or self.coverage:isCovered(plan) then
        self:queueMakeup()
        return
    end
    local ok, arrival = check:forwardClear(course, 1, course:getNumberOfWaypoints())
    if not ok or not check:forwardClear(plan.course, plan.stage, plan.stopIx, arrival) then
        self:queueMakeup()
        return
    end
    s:startCourseToWorkStart(course)
end

--- Called after StartRowOnly's normal strict heading/offset/marker gate.
function CpFieldWorkRecovery:resumeMakeup()
    local s, plan = self.s, self.plan
    local ix, found = plan.course:getNextFwdWaypointIxFromVehiclePosition(plan.workStartIx,
            self.vehicle:getAIDirectionNode(), math.max(0.5, s.workWidth / 2), plan.stopIx - plan.workStartIx)
    if not found or ix > plan.stopIx then
        self:queueMakeup()
        return
    end
    s:startWaitingForLower()
    s:lowerImplements()
    s:startCourse(plan.course, ix)
end

function CpFieldWorkRecovery:checkMakeup()
    local s, plan = self.s, self.plan
    if not plan then return end
    local ix = s.ppc:getLastPassedWaypointIx()
    local _, _, remaining = plan.course:getWaypointLocalPosition(self.vehicle:getAIDirectionNode(), plan.stopIx)
    local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
    if self.coverage:isCovered(plan) or (ix and ix >= plan.stopIx) or remaining <= 0.2 + speed * 0.25 + speed^2 / 5 then
        self:queueMakeup()
    else
        s:setMaxSpeed(math.min(6, s.settings.fieldWorkSpeed:getValue(), math.max(1, remaining * 2)))
    end
end

function CpFieldWorkRecovery:onObstruction(forward, moving)
    local s = self.s
    if self.plan then
        self:queueMakeup()
    elseif s.state == s.states.DEMAND_ADVANCE then
        if not s.demand:failedEntry(s.demand.advanceIx) then s.demand:abort('blocked before authorized strip') end
    elseif s.state == s.states.RECOVERY_BACKING then
        self:endBacking(true)
    elseif s.state == s.states.TURNING and s.aiTurn then
        local turn = s.aiTurn
        if turn:isFinishingRow() and not moving and CpVehicleSettings.isSmartRaise(s.settings) then
            -- A new contact may have stopped us between coverage updates.
            -- Retry the actual working edge, never infer an early lift from
            -- a short collision distance or the remaining AI marker travel.
            turn.workEndHandler.nextCheck = nil
            turn:finishRow(0)
            if s.aiTurn ~= turn or s.state ~= s.states.TURNING or not turn:isFinishingRow() then
                self.guard:reset()
                return
            end
        end
        if turn.guardedHeadland and turn.state == turn.states.ENDING_TURN and not turn.callbackFunction then
            if moving then
                turn:releaseTurnListeners()
                self:hold('failed', false)
            elseif not self:onFailedApproach('blocked') then
                self:interruptTurn(turn, false)
            end
            return
        end
        local ix = s.aiTurn.turnContext.turnStartWpIx
        self.failures[ix] = (self.failures[ix] or 0) + 1
        if self.failures[ix] > 2 then
            s.aiTurn:releaseTurnListeners()
            self:hold('failed', false)
        else
            self:interruptTurn(s.aiTurn, forward and not moving)
        end
    elseif s.state == s.states.WORKING and s.course == self.main then
        self:interruptMain()
        if moving then self.mayBack = false end
    elseif s.state == s.states.DRIVING_TO_WORK_START_WAYPOINT or s.state == s.states.REVERSING_TO_REALIGN then
        local tc = s.turnContext
        s:requestWorkStartRealignment(self.main, tc.turnEndWpIx, tc)
        s.turnContext.forwardOnlyRecovery = true
    elseif s.state == s.states.RETURNING_TO_START then
        self:hold('failed', false)
    end
end

--- Called after fast proximity checks. Sensor-only obstacles must be
--- actionable even when the physics snapshot did not contain a shape.
function CpFieldWorkRecovery:monitor(forward,gx,gz)
    local s = self.s
    local turn = s.state == s.states.TURNING and s.aiTurn
    local finishing = turn and turn:isFinishingRow()
    if turn and turn.turnContext.smartEntry and turn.turnContext.smartEntry.stopped then
        self.guard:reset()
        s:setMaxSpeed(0)
        return
    end
    if s.state ~= s.states.WORKING and s.state ~= s.states.MAKEUP and s.state ~= s.states.DEMAND_ADVANCE and
            s.state ~= s.states.RECOVERY_BACKING and s.state ~= s.states.REVERSING_TO_REALIGN and
            s.state ~= s.states.DRIVING_TO_WORK_START_WAYPOINT and s.state ~= s.states.RETURNING_TO_START and
            not (turn and turn.state ~= turn.states.WAITING_FOR_PATHFINDER) then
        self.guard:reset()
        return
    end
    local straight = finishing or s.state == s.states.RECOVERY_BACKING or s.state == s.states.REVERSING_TO_REALIGN
    local limit = finishing and turn.workEndHandler:distanceToLift(turn:getRaiseImplementNode(), turn) or nil
    local boundaryMargin = nil
    if turn and turn.turnContext.smartEntry and not forward and turn.state == turn.states.ENDING_TURN then
        -- The rest of the reverse line is a tracking extension only. Keep
        -- live rear sensors, and probe up to the selected stop plus runout.
        local remaining = math.max(0, CpSmartTurnEntry.distance(self.vehicle, turn.turnContext.smartEntry))
        local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
        boundaryMargin = CpSmartTurnEntry.boundaryGuardMargin
        limit = math.max(remaining + CpSmartTurnEntry.brakeMargin,
                boundaryMargin + speed * 1.3 + speed * speed / 5)
        straight = true
    end
    if finishing and self.finishPreview == turn then
        s:setMaxSpeed(math.min(s.settings.turnSpeed:getValue(), 7))
    end
    local approach = s.state == s.states.DRIVING_TO_WORK_START_WAYPOINT and s.turnContext and
            (s.turnContext.forwardOnlyRecovery or s.workStarter and s.workStarter.workStartHandler:oneLowered())
    local localWork = turn or approach or self.plan or
            s.state == s.states.REVERSING_TO_REALIGN or s.state == s.states.RECOVERY_BACKING or
            s.state == s.states.DEMAND_ADVANCE or s.state == s.states.WORKING and s.fieldArcs ~= nil
    local stay = localWork and s:isTurnOnFieldActive() or false
    -- A K-turn commands a local goal instead of following the previous
    -- row's stale PPC path. Sweep that actual command while it is active.
    local steering = turn and turn.name=='KTurn' and not finishing and turn.state~=turn.states.ENDING_TURN
    local blocked, moving, distance = self.guard:update(forward, straight == true, limit, stay,
            steering and gx or nil, steering and gz or nil, boundaryMargin)
    if blocked then
        local hit = self.guard.hit
        s:info('Persistent %s at %.1f m (%s), finishing %s, active main waypoint %d',
                hit and hit.kind or 'proximity contact', distance, hit and (hit.reason or hit.part) or 'sensor',
                tostring(finishing == true), self.main:getCurrentWaypointIx())
        -- No approach can restore a missing physics or ground query.
        -- MotionGuard has already stopped and retried for several seconds.
        if hit and hit.kind == 'unknown' and not hit.node and s.fieldArcs and
                hit.reason ~= 'hitch angle' and hit.reason ~= 'reverse direction' then
            s.fieldArcs:stop(hit.reason or 'motion data unavailable',true,'CP_fieldwork_unverified')
        else
            self:onObstruction(forward, moving)
        end
    end
end
