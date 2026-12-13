--- Handle all implements at the end of the row (or wherever the vehicle must stop working and raise implements)
---@class WorkEndHandler
WorkEndHandler = CpObject()

---@param vehicle table
---@param driveStrategy AIDriveStrategyFieldWorkCourse
function WorkEndHandler:init(vehicle, driveStrategy)
    self.logger = Logger('WorkEndHandler', Logger.level.debug, CpDebug.DBG_TURN)
    self.vehicle = vehicle
    self.driveStrategy = driveStrategy
    self.objectsAlreadyRaised = {}
    self.nObjectsAlreadyRaised = 0
    self.objectsToRaise = {}
    self.nObjectsToRaise = 0
    for _, object in pairs(vehicle:getChildVehicles()) do
        local aiLeftMarker, aiRightMarker, aiBackMarker = WorkWidthUtil.getAIMarkers(object, true)
        if aiLeftMarker then
            self.objectsToRaise[object] = true
            self.nObjectsToRaise = self.nObjectsToRaise + 1
            self.logger:debug(self.vehicle, '%s has AI markers, will raise', CpUtil.getName(object))
        else
            self.logger:debug(self.vehicle, '%s has no AI markers, no need to raise', CpUtil.getName(object))
        end
    end
end

---@return boolean true if all implements are being raised (they not necessarily have been completely raised yet)
function WorkEndHandler:allRaised()
    return self.nObjectsAlreadyRaised == self.nObjectsToRaise
end

---@return boolean true if at least one implement has been raised
function WorkEndHandler:oneRaised()
    return self.nObjectsAlreadyRaised > 0
end

-- Only a rear-tool headland finish hands its inner seam to the next pass.
-- A front implement already uses the late node, a full working width ahead.
local function handoffCorner(self, node, turn)
    local s = self.driveStrategy
    return turn and turn.guardedHeadland and s.recovery and CpVehicleSettings.isSmartRaise(s.settings)
            and not (s.recovery.coverage.profile and s.recovery.coverage.profile.consuming)
            and node == turn.turnContext.workEndNode and turn:getLowerImplementNode() == turn.turnContext.workStartNode
end

local function vertexDistance(node, turn)
    local _, _, d = worldToLocal(node, turn.turnContext.turnEndWp:getPosition())
    return d
end

-- A hard stop may happen between the old marker and the overlap. The
-- original main vertex (nil end override) is the last in-scope position.
function WorkEndHandler:registerInterruptedFinish(turn, ix)
    if turn.turnContext.arcReference and self.driveStrategy.demand then
        self.driveStrategy.demand:passed(ix)
        return
    end
    local node = turn:getRaiseImplementNode()
    if handoffCorner(self, node, turn) then node = nil end
    self.driveStrategy.recovery.coverage:interrupt(ix, nil, node)
end

-- The whole turn was swept from a particular tractor station. Losing
-- contact evidence must never extend that approach to the rearmost bar.
-- For an older corner without a plan, use the leading edge common to all
-- active strips. The nominal front marker bounds an unmeasured finish.
local function approachRemaining(self, node, turn)
    local tc = turn.turnContext
    local plan, coverage = tc.cpCornerPlan, self.driveStrategy.recovery.coverage
    local vertex = vertexDistance(node, turn)
    local _, _, tractorZ = localToLocal(self.vehicle:getAIDirectionNode(), node, 0, 0, 0)
    local limit = plan and plan.lift and vertex + (plan.stopLift or plan.lift)
    local measured = coverage:getWorkingExtents()
    if not measured or plan and plan.frontLimit then
        local front = tc.frontMarkerDistance
        if front then limit = math.min(limit or math.huge, -front) end
    elseif not limit then
        -- A fresh set of bands is already built on each contact check.
        -- Only recompute the fallback for a changed measured profile.
        if self.limitProfile ~= coverage.profile then
            self.limitProfile = coverage.profile
            self.leading = coverage:getWorkingProfile()
        end
        limit = vertex - (self.leading or measured)
    end
    if limit then return limit - tractorZ end
end

--- The motion guard and the lift controller must aim at the same stop.
function WorkEndHandler:distanceToLift(node, turn)
    local remaining = 0
    local isHandoff = handoffCorner(self, node, turn)
    if isHandoff then
        local d = approachRemaining(self, node, turn)
        if d then return math.max(0, d) end
    end
    for object in pairs(self.objectsToRaise) do
        if not self.objectsAlreadyRaised[object] then
            local front, _, back = WorkWidthUtil.getAIMarkers(object, true)
            local useRear = (not isHandoff) and (self.hasWorkingProfile or self.driveStrategy:getImplementRaiseLate())
            local marker = useRear and back or front
            if marker then
                local _, _, dz = localToLocal(marker, node, 0, 0, 0)
                remaining = math.max(remaining, -dz)
            end
        end
    end
    return remaining
end

--- Smart lifting uses the observed working swath, not the collision outline
--- or the remaining distance to the AI back marker. Keep predicted areas in
--- the ledger until the next pass actually processes them.
function WorkEndHandler:checkWorkingEdge(node, turn)
    local s = self.driveStrategy
    if not turn or not s.recovery or not CpVehicleSettings.isSmartRaise(s.settings) then
        self.hasWorkingProfile, self.nextCheck, self.handoffActive = nil, nil, nil
        return false
    end
    if self.nextCheck and self.nextCheck > g_time then return false end
    local coverage = s.recovery.coverage
    local tc = turn.turnContext
    local nextStart = handoffCorner(self, node, turn) and turn:getLowerImplementNode() or nil
    self.handoffActive = nextStart ~= nil
    self.nextCheck = g_time + (nextStart and 60 or 180)
    local verified, predicted, reason, finish, handoff = coverage:canFinishEarly(node, nextStart, s.workWidth,
            tc.turnEndWpIx, tc.arcReference)
    self.hasWorkingProfile = finish ~= nil
    self.lastDecision = reason
    local function trace(decision)
        if handoff then
            self.logger:debug(self.vehicle, 'Smart lift %s at main waypoint %d: %s, outgoing [%.2f, %.2f] m, ' ..
                    'join %s, overlap %.2f m, vertex %.2f m past lift node',
                    decision, tc.turnStartWpIx, reason, handoff.low, handoff.high,
                    handoff.join, handoff.overlap, finish)
        else
            self.logger:debug(self.vehicle, 'Smart lift %s at main waypoint %d: %s', decision, tc.turnStartWpIx, reason)
        end
    end
    if not verified and not predicted then
        if turn.guardedHeadland and g_time >= (self.nextExplanation or 0) then
            self.nextExplanation = g_time + 1500
            trace('deferred')
        end
        return false
    end
    if predicted and not tc.arcReference then
        -- A viable outgoing strip is only a forecast. An obstructed turn
        -- or inactive section must never silently clear its pending cells.
        coverage:interrupt(tc.turnEndWpIx, nil, node)
    end
    trace('approved')
    return true
end

--- Call this in update loop while the vehicle is approaching the end of the row. This will raise the implements
--- individually as they reach the work end node. Call until WorkEndHandler:allRaised() returns true.
---@param workEndNode number same as turn start node as in TurnContext, a node pointing into same direction as the row just ended
--- positioned where the worked area ends.
function WorkEndHandler:raiseImplementsAsNeeded(workEndNode, turn)
    local distance
    if handoffCorner(self, workEndNode, turn) then
        distance = approachRemaining(self, workEndNode, turn)
        if distance then
            -- Approach progressively, allowing for controller response and
            -- braking at 2.5 m/s². Keep a minimum creep floor so heavy
            -- ground-engaging implements do not stall out GIANTS cruise PID,
            -- and never force motion past a sensor/motion-guard stop.
            local s = self.driveStrategy
            local turnSpeed = s.settings and s.settings.turnSpeed and s.settings.turnSpeed:getValue() or 8
            local creepFloor = math.min(turnSpeed, 2.5)
            local room = math.max(0, distance - 0.05)
            self.braking = self.braking or distance <= 0.10
            if not self.braking then
                local stallZone = math.max(0.60, 0.08 * (s.workWidth or 3))
                local held = s.frozen or (s.isBeingHeld and s:isBeingHeld())
                local guard = s.recovery and s.recovery.guard
                local guardBlocked = guard and (guard.blockedSince ~= nil or
                        (guard.movingUntil ~= nil and g_time < guard.movingUntil))
                local prox = s.proximityController and s.proximityController.lastContact
                local proxStopped = prox and prox.time == g_time and prox.stopped == true
                if distance <= stallZone and not held and not guardBlocked and not proxStopped then
                    local speedKmh = math.abs(self.vehicle.lastSpeedReal or 0) * 3600
                    if not self.stallBestDist or distance < self.stallBestDist - 0.03 then
                        self.stallBestDist = distance
                        self.stallSince = speedKmh < 0.6 and g_time or nil
                    elseif speedKmh < 0.6 then
                        self.stallSince = self.stallSince or g_time
                        if g_time - self.stallSince >= 1000 then
                            self.braking = true
                            self.logger:debug(self.vehicle, 'Near-limit draft stall at %.2f m (%.2f km/h for %d ms), stopping to lift',
                                    distance, speedKmh, g_time - self.stallSince)
                        end
                    else
                        self.stallSince = nil
                    end
                else
                    self.stallBestDist, self.stallSince = nil, nil
                end
            end
            local approachKmh = 3.6 * (math.sqrt(0.25 + 5 * room) - 0.5)
            s:setMaxSpeed(self.braking and 0 or math.max(creepFloor, approachKmh))
            if self.braking then
                if not AIUtil.isStopped(self.vehicle) then return end
                -- The final pose may have filled a gap between two samples.
                self.nextCheck = nil
            end
        end
    end
    local complete = self:checkWorkingEdge(workEndNode, turn)
    local interrupted = not complete and distance and self.braking
    if interrupted then
        local tc = turn.turnContext
        self.logger:debug(self.vehicle, 'Stop at guarded lift limit, main waypoint %d, remaining %.2f m, ' ..
                'contact %s, turn %s. Retaining unconfirmed work.', tc.turnStartWpIx, distance,
                tostring(self.lastDecision), tostring(tc.cpCornerPlan and tc.cpCornerPlan.reason or 'recheck'))
    end
    -- Reaching the stop requests a lift, never coverage credit.
    for object in pairs(self.objectsToRaise) do
        local shouldRaiseThis = complete or interrupted or not distance and self:shouldRaiseThisImplement(object, workEndNode)
        -- only when _all_ implements can be raised will we raise them all, hence the 'and'
        if shouldRaiseThis and not self.objectsAlreadyRaised[object] then
            self.objectsAlreadyRaised[object] = true
            self.nObjectsAlreadyRaised = self.nObjectsAlreadyRaised + 1
            self.logger:debug(self.vehicle, 'Raising implement %s, %d left', CpUtil.getName(object),
                    self.nObjectsToRaise - self.nObjectsAlreadyRaised)
            object:aiImplementEndLine()
            if self:oneRaised() then
                self.driveStrategy:raiseControllerEvent(AIDriveStrategyCourse.onRaisingEvent)
            end
            if self:allRaised() then
                self.vehicle:raiseStateChange(VehicleStateChange.AI_END_LINE)
                -- A marker fallback can occur between two coverage checks.
                -- Reconcile any uncertain corner against actual work samples.
                if not complete and handoffCorner(self, workEndNode, turn) then
                    self:registerInterruptedFinish(turn, turn.turnContext.turnEndWpIx)
                elseif not complete and self.hasWorkingProfile and turn and turn.guardedHeadland then
                    local ledger = self.driveStrategy.recovery.coverage
                    if not ledger:canFinishEarly(workEndNode, nil, self.driveStrategy.workWidth) then
                        ledger:interrupt(turn.turnContext.turnEndWpIx, nil, workEndNode)
                    end
                end
            end
        end
    end
end

---@param turnStartNode number at the last waypoint of the row, pointing in the direction of travel. This is where
--- the implement should be raised when beginning a turn
function WorkEndHandler:shouldRaiseThisImplement(object, turnStartNode)
    local aiFrontMarker, _, aiBackMarker = WorkWidthUtil.getAIMarkers(object, true)
    -- if something (like a combine) does not have an AI marker it should not prevent from raising other implements
    -- like the header, which does have markers), therefore, return true here
    if not aiBackMarker or not aiFrontMarker then
        return true
    end
    local s = self.driveStrategy
    if self.handoffActive and s.recovery and CpVehicleSettings.isSmartRaise(s.settings) then
        -- A custom turn context may lack a measured or nominal station.
        local _, _, dz = localToLocal(aiFrontMarker, turnStartNode, 0, 0, 0)
        self.logger:debugSparse(self.vehicle, '%s: shouldRaiseImplements (front fallback): dz = %.1f',
                CpUtil.getName(object), dz)
        return dz > 0
    end
    local useRear = self.hasWorkingProfile or s:getImplementRaiseLate()
    local marker = useRear and aiBackMarker or aiFrontMarker
    -- turn start node in the back marker node's coordinate system
    local _, _, dz = localToLocal(marker, turnStartNode, 0, 0, 0)
    self.logger:debugSparse(self.vehicle, '%s: shouldRaiseImplements: dz = %.1f', CpUtil.getName(object), dz)
    return dz > 0
end
