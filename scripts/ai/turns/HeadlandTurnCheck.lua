--- Clearance for a single field-perimeter maneuver. The reverse driver follows
--- a node on the tool, while the collision model expects the tractor position.
--- Keep the actual tractor legs separately from PPC's extended waypoints.
CpHeadlandTurnCheck = CpObject(CpRigSweep)

function CpHeadlandTurnCheck:init(vehicle, stayOnField, driveStrategy)
    self.driveStrategy = driveStrategy
    CpRigSweep.init(self, vehicle, stayOnField)
    self:refreshLowerCheck()
end

function CpHeadlandTurnCheck:refreshLowerCheck()
    local arcs = self.driveStrategy and self.driveStrategy.fieldArcs
    if arcs and arcs.makeLowerContactCheck then
        self.lowerCheck = arcs:makeLowerContactCheck(self)
    else
        self.lowerCheck = nil
    end
end

function CpHeadlandTurnCheck:refreshSweep()
    -- Keep the maneuver's tractor legs, refresh only the measured bodies.
    CpRigSweep.init(self, self.vehicle, self.stayOnField)
    self:refreshLowerCheck()
end

function CpHeadlandTurnCheck:checkLowerPose(pose)
    if not self.lowerCheck then return true end
    return self.lowerCheck(pose)
end

-- Choose the last leg before rejecting a blocked full entry. A shortened
-- pose is allowed only if the active tool's entire swath supports it.
function CpHeadlandTurnCheck:selectEntry(pose, candidate)
    local entry = candidate or self.legs.entry
    entry.plannedBlockedExcess = nil
    entry.plannedBlockedHit = nil
    local shift, hit, required = CpSmartTurnEntry.select(self, pose, entry.full, entry.yaw, entry.maximum)
    entry.required = required
    if not shift then
        self.lastEntryHit = hit
        return false
    end
    entry.selected = shift
    self.lastEntryHit = nil
    return true
end

-- Re-verify the complete reverse leg (including rear-boundary sway and the
-- physical-obstacle sensor reserve) up to an explicit bounded shortening limit.
function CpHeadlandTurnCheck:selectEntryWithin(pose, entry, limit)
    local target = entry or (self.legs and self.legs.entry)
    if not pose or not target then return nil, {kind = 'unknown', reason = 'missing entry'} end
    local shift, hit, required = CpSmartTurnEntry.select(self, pose, target.full, target.yaw, limit)
    if not shift then
        self.lastEntryHit = hit
        return nil, hit, required
    end
    self.lastEntryHit = nil
    return shift
end

-- The approach, arc and original pull have already passed in this update.
-- Extend that same straight line, retaining the actual articulated pose.
-- Verify braking room separately and start the reverse at the intended stop.
function CpHeadlandTurnCheck:extendExit(entry, extra)
    local origin, start = self.legs.pullAhead, self.pullPose
    if not start or not origin or extra < 2.5 or extra > 5 then return false end
    local dx, dz = math.sin(entry.yaw), math.cos(entry.yaw)
    local x, z = origin.x + extra*dx, origin.z + extra*dz
    local pose, n = start, math.ceil(extra / TurnManeuver.wpDistance)
    for i = 1, n do
        local d = extra*i/n
        local nextPose, _, hit = self:checkSegment(pose, origin.x+d*dx, origin.z+d*dz, true)
        if not nextPose then return false, hit end
        pose = nextPose
    end
    local reserve = CpSmartTurnEntry.brakeMargin
    local stop, _, blocker = self:checkSegment(pose, x+reserve*dx, z+reserve*dz, true)
    if not stop then return false, blocker end
    local savedRequired = entry.required
    local savedExcess = entry.plannedBlockedExcess
    local savedHit = entry.plannedBlockedHit
    if not self:selectEntry(pose, entry) then
        entry.required = savedRequired
        entry.plannedBlockedExcess = savedExcess
        entry.plannedBlockedHit = savedHit
        return false, self.lastEntryHit
    end
    return true
end

function CpHeadlandTurnCheck:forwardClear(course, first, last, start)
    local pose = start or self:currentPose()
    if not pose or not course or first > last then return false, nil, {kind='unknown', reason='forward geometry'} end
    for ix = first, last do
        if course:isReverseAt(ix) then return false, nil, {kind='unknown', reason='reverse waypoint'}, ix end
        local x, _, z = course:getWaypointPosition(ix)
        local arrival, _, hit = self:checkSegment(pose, x, z, true)
        if not arrival then return false, nil, hit, ix end
        pose = arrival
    end
    return true, pose
end

--- Preflight before handing control to PPC. Test the arc and its entire
--- pull-ahead, including the part skipped when the tool aligns early.
---@return boolean clear
---@return string|nil rejectedStage
---@return table|nil obstruction
function CpHeadlandTurnCheck:canFollow(course, legs)
    self:reset()
    self.legs, self.pullPose, self.lastEntryHit = legs, nil, nil
    if not course then return false, 'generation', {kind='unknown', reason='missing course'} end
    if not legs then
        local ok, _, hit = self:forwardClear(course, 1, course:getNumberOfWaypoints())
        if not ok then return false, 'forward loop', hit end
        return true
    end
    local start = self:currentPose()
    local arc, _, firstHit = self:checkSegment(start, legs.arcStart.x, legs.arcStart.z, not legs.firstReverse, nil, true)
    if not arc then return false, legs.firstReverse and 'first reverse' or 'approach', firstHit end
    local ok, last, hit, ix = self:forwardClear(course, legs.firstForward, legs.lastForward, arc)
    if not ok then return false, ix and legs.lastArc and ix > legs.lastArc and 'pull ahead' or 'arc', hit end
    -- Propagate the trailer's exit heading instead of snapping it parallel
    -- with the tractor. Recheck at the actual (possibly earlier) switch.
    local pullAhead, _, pullHit = self:checkSegment(last, legs.pullAhead.x, legs.pullAhead.z, true)
    if not pullAhead then return false, 'pull ahead', pullHit end
    if legs.entry then
        self.pullPose = pullAhead
        if not self:selectEntry(pullAhead) then return false, 'entry reverse', self.lastEntryHit end
    else
        local finish, _, entryHit = self:checkSegment(pullAhead, legs.finish.x, legs.finish.z, false)
        if not finish then return false, 'entry reverse', entryHit end
    end
    return true
end

--- The controller can shorten either leg. Re-check the actual remaining
--- distance after braking, and reject a folding hitch while moving backwards.
function CpHeadlandTurnCheck:reverseClear(ppc, entering)
    local legs = self.legs
    if not legs then return false end
    local tractor = self.vehicle:getAIDirectionNode()
    local trailer = self.constraints.vehicleData:getTowedImplement()
    if trailer then
        local node = ppc:getReverserNode(true)
        if not node or node == 0 or not CpMathUtil.isSameDirection(node, tractor, entering and 8 or 15) then
            return false
        end
    end
    if not entering then return true end
    if not AIUtil.canBackAtHeadland(self.vehicle) then return false end
    local first = ppc:getCurrentWaypointIx() < legs.firstForward
    if not first and legs.entry then
        return self:selectEntry(self:currentPose())
    end
    local goal = first and legs.arcStart or legs.finish
    local dx, _, dz = worldToLocal(tractor, goal.x, getTerrainHeightAtWorldPos(
            g_currentMission.terrainRootNode, goal.x, 0, goal.z), goal.z)
    if dz > 1 or math.abs(dx) > 1 + 0.1 * math.abs(dz) then return false end
    self:reset()
    if dz >= -0.2 then return true end
    return self:checkSegment(self:currentPose(), goal.x, goal.z, false, nil, first) ~= nil
end
