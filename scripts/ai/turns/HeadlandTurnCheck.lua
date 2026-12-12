--- Clearance for a single field-perimeter maneuver. The reverse driver follows
--- a node on the tool, while the collision model expects the tractor position.
--- Keep the actual tractor legs separately from PPC's extended waypoints.
CpHeadlandTurnCheck = CpObject()

function CpHeadlandTurnCheck:init(vehicle, stayOnField)
    self.vehicle = vehicle
    self.stayOnField = stayOnField
    self.constraints = PathfinderConstraints(PathfinderContext(vehicle))
    self.samples = 0
end

local function finite(v)
    return v and v > -math.huge and v < math.huge
end

--- Check a segment at intervals of at most one metre. Bound the work even if
--- a malformed saved corner or an extreme radius produces a very long leg.
function CpHeadlandTurnCheck:checkSegment(start, x, z, forward, firstRetreat)
    if not finite(x) or not finite(z) or not finite(start.x) or not finite(start.y) then
        return nil
    end
    local dx, dy = x - start.x, -z - start.y
    local distance = math.sqrt(dx * dx + dy * dy)
    local n = math.max(1, math.ceil(distance))
    self.samples = self.samples + n
    if self.samples > 384 then return nil end
    local t = forward and distance > 0.001 and math.atan2(dy, dx) or start.t
    local hitch = math.max(0.1, self.constraints.trailerHitchLength)
    local previous = start
    -- A late lift can leave the tractor beyond the line before the maneuver
    -- even starts. Only permit a straight return through the same field edge.
    local returning = firstRetreat and not forward and self.stayOnField and not CpFieldUtil.isOnField(start.x, -start.y)
    for i = 1, n do
        local pose = State3D(start.x + dx * i / n, start.y + dy * i / n, t)
        pose.d = start.d + distance * i / n
        if forward then
            pose:setTrailerHeading(previous:getNextTrailerHeading(distance / n, hitch))
        else
            -- Only straight backing is supported. The reverse controller
            -- steers to keep the trailer on this axis.
            pose:setTrailerHeading(start.tTrailer)
        end
        if self.stayOnField then
            if CpFieldUtil.isOnField(pose.x, -pose.y) then
                returning = false
            elseif not returning then
                return nil
            end
        end
        if not self.constraints:isValidNode(pose) then return nil end
        previous = pose
    end
    if returning then return nil end
    return previous
end

function CpHeadlandTurnCheck:currentPose()
    local pose = PathfinderUtil.getVehiclePositionAsState3D(self.vehicle)
    PathfinderUtil.initializeTrailerHeading(pose, self.constraints.vehicleData)
    return pose
end

function CpHeadlandTurnCheck:forwardClear(course, first, last, start)
    local pose = start or self:currentPose()
    for ix = first, last do
        if course:isReverseAt(ix) then return false end
        local x, _, z = course:getWaypointPosition(ix)
        pose = self:checkSegment(pose, x, z, true)
        if not pose then return false end
    end
    return true
end

--- Preflight before handing control to PPC. Test the arc and its entire
--- pull-ahead, including the part skipped when the tool aligns early.
function CpHeadlandTurnCheck:canFollow(course, legs)
    self.samples = 0
    self.legs = legs
    if not legs then
        return self:forwardClear(course, 1, course:getNumberOfWaypoints())
    end
    local start = self:currentPose()
    local arc = self:checkSegment(start, legs.arcStart.x, legs.arcStart.z, not legs.firstReverse, true)
    if not arc or not self:forwardClear(course, legs.firstForward, legs.lastForward, arc) then
        return false
    end
    -- The planned switch is straight. Recheck with the real pose at the cusp.
    local heading = CpMathUtil.angleFromGame(math.rad(legs.exitAngle))
    local pullAhead = State3D(legs.pullAhead.x, -legs.pullAhead.z, heading)
    pullAhead:setTrailerHeading(heading)
    return self:checkSegment(pullAhead, legs.finish.x, legs.finish.z, false) ~= nil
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
    local goal = first and legs.arcStart or legs.finish
    local dx, _, dz = worldToLocal(tractor, goal.x, getTerrainHeightAtWorldPos(
            g_currentMission.terrainRootNode, goal.x, 0, goal.z), goal.z)
    if dz > 1 or math.abs(dx) > 1 + 0.1 * math.abs(dz) then return false end
    self.samples = 0
    return self:checkSegment(self:currentPose(), goal.x, goal.z, false, first) ~= nil
end
