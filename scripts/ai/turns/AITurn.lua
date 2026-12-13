--[[
This file is part of Courseplay (https://github.com/Courseplay/courseplay)
Copyright (C) 2019 - 2023 Courseplay Dev Team

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.
]]

--[[

All turns have three phases:

1. Finishing Row

Keep driving until it is time to raise the implements.

2. Turn

The actual turn maneuver starts at the moment when the implements are raised. The turn maneuver can be dynamically
controlled based on the vehicle's current position or follow a calculated course. Not all turns can be run dynamically,
and this also has to be enabled by the vehicle.cp.settings.useAiTurns.

Turn courses are calculated by the code in turn.lua (which historically also did the driving) and passed on the
PPC to follow.

3. Ending Turn

In this phase we put the vehicle on a path to align with the course following the turn and initiate the lowering
of implements when needed. From this point on, control is passed back to the AIDriver.

]]

---@class AITurn
AITurn = CpObject()
AITurn.debugChannel = CpDebug.DBG_TURN

---@field ppc PurePursuitController
---@field turnContext TurnContext
function AITurn:init(vehicle, driveStrategy, ppc, proximityController, turnContext, workWidth, name)
    self:addState('INITIALIZING')
    self:addState('FINISHING_ROW')
    self:addState('TURNING')
    self:addState('ENDING_TURN')
    self:addState('REVERSING_AFTER_BLOCKED')
    self:addState('WAITING_FOR_PATHFINDER')
    self.vehicle = vehicle
    self.workEndHandler = WorkEndHandler(vehicle, driveStrategy)
    self.workStartHandler = WorkStartHandler(vehicle, driveStrategy, turnContext)
    self.settings = vehicle:getCpSettings()
    self.turningRadius = AIUtil.getTurningRadius(self.vehicle)
    ---@type PurePursuitController
    self.ppc = ppc
    self.workWidth = workWidth
    ---@type AIDriveStrategyFieldWorkCourse
    self.driveStrategy = driveStrategy
    ---@type ProximityController
    self.proximityController = proximityController
    self.proximityController:registerBlockingObjectListener(self, AITurn.onBlocked)
    -- turn handles its own waypoint changes
    self.ppc:registerListeners(self, 'onWaypointPassed', 'onWaypointChange')
    ---@type TurnContext
    self.turnContext = turnContext
    self.reversingImplement, self.steeringLength = AIUtil.getSteeringParameters(self.vehicle)
    self.state = self.states.INITIALIZING
    self.name = name or 'AITurn'
    self.blocked = false
    self.hasChainedAttachments = AIUtil.hasChainedAttachments(self.vehicle)
end

function AITurn:addState(state)
    if not self.states then
        self.states = {}
    end
    self.states[state] = { name = state }
end

function AITurn:debug(...)
    CpUtil.debugVehicle(self.debugChannel, self.vehicle, self.name .. ' state: ' .. self.state.name .. ' ' .. string.format(...))
end

--- Register a function to call when the turn ends. If no function is registered, calls
--- self.driveStrategy:resumeFieldworkAfterTurn() by default
---@param callbackObject table default is
---@param callbackFunction function(object: table, ix) where ix is the index of the turn end waypoint. Default is
function AITurn:registerTurnEndCallback(callbackObject, callbackFunction)
    self.callbackObject = callbackObject
    self.callbackFunction = callbackFunction
end

--- Start the actual turn maneuver after the row is finished
function AITurn:startTurn()
    -- implement in derived classes
    -- self.vehicle:raiseAIEvent("onAIFieldWorkerStartTurn", "onAIImplementStartTurn", self.turnContext:isLeftTurn(), turnStrategy)
end

--- Stuff we need to do during the turn no matter what turn type we are using
function AITurn:turn()
    return nil, nil, nil, self.ppc:isReversing() and self:getReverseSpeed() or self:getForwardSpeed()
end

function AITurn:startRecoveryTurn(...)
    -- clean up before giving back the control to the drive strategy
    -- unregister here before the AITurn object is destructed
    self.proximityController:unregisterBlockingObjectListener()
    -- restore onWaypoint* listeners before giving back control to the drive strategy, otherwise they'll be lost
    -- when the recovery turn is instantiated and registers its own listeners
    self.ppc:restorePreviouslyRegisteredListeners()
    self.driveStrategy:startRecoveryTurn(...)
end

function AITurn:onBlocked()
    -- The fieldwork controller sees the same accepted sensor hit after
    -- getDriveData. It owns the stop, lift, coverage and recovery sequence.
    if self.driveStrategy.recovery then return end
    if self.guardedHeadland then
        -- The generic recovery backs up first when reverse pathfinding is
        -- disabled. Do not send a trailer back along a blocked corner.
        -- Until the current edge is complete keep the worker at the obstacle.
        -- The no-progress timer will stop it if the obstruction persists.
        if self.cornerCheck then self.blockedCorner = true end
        return
    end
    self:startRecoveryTurn(1 * self.turningRadius)
end

function AITurn:onWaypointChange(ix)
    self:debug('onWaypointChange %d', ix)
    if self.driveStrategy and self.driveStrategy.isWorking and self.driveStrategy:isWorking() then
        -- make sure to set the proper X offset if applicable (for turning plows for example)
        self.driveStrategy:setOffsetX()
    end
end

function AITurn:onWaypointPassed(ix, course)
    self:debug('onWaypointPassed %d', ix)
    if ix == course:getNumberOfWaypoints() and self.state == self.states.ENDING_TURN then
        if self.turnContext.smartEntry then
            -- Reaching PPC's tracking extension is never a substitute for
            -- standstill, alignment and hydraulic readiness.
            self.entryLimit = true
            return
        end
        self:debug('Last waypoint reached, resuming fieldwork')
        self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
    end
end

--- Is a K turn allowed.
---@param vehicle table
---@param turnContext TurnContext
---@param workWidth number
---@param turnOnField boolean is turn on field allowed
---@return boolean
function AITurn.canMakeKTurn(vehicle, turnContext, workWidth, turnOnField)
    if turnContext:isHeadlandCorner() then
        CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Headland turn, not doing a 3 point turn.')
        return false
    end
    local turningRadius = AIUtil.getTurningRadius(vehicle)
    if math.abs(turnContext.dx) > 2 * turningRadius then
        CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Next row is too far (%.1f, turning radius is %.1f), no 3 point turn',
                turnContext.dx, turningRadius)
        return false
    end
    if not AIVehicleUtil.getAttachedImplementsAllowTurnBackward(vehicle) then
        CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Not all attached implements allow for reversing, use generated course turn')
        return false
    end
    if SpecializationUtil.hasSpecialization(ArticulatedAxis, vehicle.specializations) then
        CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Has articulated axis, use generated course turn')
        return false
    end
    local reversingImplement, _ = AIUtil.getSteeringParameters(vehicle)
    if reversingImplement then
        CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Have a towed implement, use generated course turn')
        return false
    end

    if turnOnField and
            not AITurn.canTurnOnField(turnContext, vehicle, workWidth, turningRadius) then
        CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Turn on field is on but there is not enough room to stay on field with a 3 point turn')
        return false
    end
    CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Can make a 3 point turn')
    return true
end

---@param turnContext TurnContext
---@return boolean, number True if there's enough space to make a forward turn on the field. Also return the
---distance to reverse in order to be able to just make the turn on the field
function AITurn.canTurnOnField(turnContext, vehicle, workWidth, turningRadius)
    local spaceNeededOnFieldForTurn = turningRadius + workWidth / 2
    local distanceToFieldEdge = turnContext:getDistanceToFieldEdge(turnContext.vehicleAtTurnStartNode)
    CpUtil.debugVehicle(AITurn.debugChannel, vehicle, 'Space needed to turn on field %.1f m', spaceNeededOnFieldForTurn)
    if distanceToFieldEdge then
        return (distanceToFieldEdge > spaceNeededOnFieldForTurn), spaceNeededOnFieldForTurn - distanceToFieldEdge
    else
        return false, 0
    end
end

function AITurn:getForwardSpeed()
    return self.settings.turnSpeed:getValue()
end

function AITurn:getReverseSpeed()
    return self.settings.reverseSpeed:getValue()
end

function AITurn:isForwardOnly()
    return false
end

function AITurn:isFinishingRow()
    return self.state == self.states.FINISHING_ROW
end

function AITurn:isEndingTurn()
    -- include the direction too because some turns go to the ENDING_TURN state very early, while still driving
    -- perpendicular to the row. This way this returns true really only when we are about to end the turn
    return self.state == self.states.ENDING_TURN and self.turnContext:isDirectionCloseToEndDirection(self.vehicle:getAIDirectionNode(), 15)
end

-- get a virtual goal point position for a turn performed with full steering angle to the left or right (or straight)
---@param moveForwards boolean move forward when true, backwards otherwise
---@param isLeftTurn boolean turn to the right or left, or straight when nil
function AITurn:getGoalPointForTurn(moveForwards, isLeftTurn)
    local dx, dz
    if isLeftTurn == nil then
        dx = 0
        dz = moveForwards and self.ppc:getLookaheadDistance() or -self.ppc:getLookaheadDistance()
    else
        dx = isLeftTurn and self.ppc:getLookaheadDistance() or -self.ppc:getLookaheadDistance()
        dz = moveForwards and 1 or -1
    end
    local gx, _, gz = localToWorld(self.vehicle:getAIDirectionNode(), dx, 0, dz)
    return gx, gz
end

function AITurn:getDriveData(dt)
    if self.blockedCorner then
        if self.tryRecoverSmartEntry and self:tryRecoverSmartEntry('blocked') then
            self.blockedCorner = nil
        else
            self:requestWorkStartRealignment()
        end
        return nil, nil, nil, 0
    end
    if self.entryCorrection then return self:updateEntryCorrection() end
    if self.cornerCheck and not self:canContinueCorner() then
        return nil, nil, nil, 0
    end
    local maxSpeed = self.ppc:isReversing() and self:getReverseSpeed() or self:getForwardSpeed()
    local gx, gz, moveForwards
    if self.state == self.states.INITIALIZING then
        local rowFinishingCourse = self.turnContext:createFinishingRowCourse(self.vehicle, self:getRaiseImplementNode())
        self.ppc:setCourse(rowFinishingCourse)
        self.ppc:initialize(1)
        self.state = self.states.FINISHING_ROW
        if self.driveStrategy.recovery then self.driveStrategy.recovery:reviewFinish(self) end
        -- Finishing the current row
    elseif self.state == self.states.FINISHING_ROW then
        self:finishRow(dt)
    elseif self.state == self.states.ENDING_TURN then
        -- Ending the turn (starting next row)
        local allowedToDrive = self:endTurn(dt)
        if not allowedToDrive then
            maxSpeed = 0
        end
    elseif self.state == self.states.WAITING_FOR_PATHFINDER then
        maxSpeed = 0
    else
        -- Performing the actual turn
        gx, gz, moveForwards, maxSpeed = self:turn(dt)
    end
    return gx, gz, moveForwards, maxSpeed
end

function AITurn:getRaiseImplementNode()
    if not self.raiseImplementNode then
        self.raiseImplementNode, self.lowerImplementNode = self:setRaiseLowerNodes()
    end
    return self.raiseImplementNode
end

function AITurn:getLowerImplementNode()
    local entry = self.turnContext.smartEntry
    if entry and entry.node then return entry.node end
    if not self.lowerImplementNode then
        self.raiseImplementNode, self.lowerImplementNode = self:setRaiseLowerNodes()
    end
    return self.lowerImplementNode
end

---@return number, number the node where the implements should be raised when finishing work, the node where the
--- implements should be lowered when starting work
function AITurn:setRaiseLowerNodes()
    if self.turnContext:isHeadlandCorner() then
        -- in headland corners, we want to stay on the field as much as possible to avoid hitting obstacles around the field.
        local _, backMarkerDistance = self.driveStrategy:getFrontAndBackMarkers()
        if backMarkerDistance < 0 then
            if self.hasChainedAttachments then
                -- implements on the back of the vehicle, we'll make a loop turn forward only, so before the corner,
                -- we work all the way to the headland pass edge and then make a 270 turn to continue after the corner.
                return self.turnContext.workEndNode, self.turnContext.workStartNode

            else
                -- implement on the back of the vehicle, so before the corner, we don't work all the way to the field edge,
                -- stop a work width before it, then make the turn, back up until the implement reaches the field edge,
                -- lower, and continue on the new headland direction
                return self.turnContext.workEndNode, self.turnContext.workStartNode
            end
        else
            -- implement on the front of the vehicle, so we can work all the way to the field edge, then make the turn
            -- and back up only until the implement reaches the already worked part, work width from the field edge
            return self.turnContext.lateWorkEndNode, self.turnContext.lateWorkStartNode
        end
    else
        -- default for 180 turns: we need to raise the implement (when finishing a row) when we reach the
        -- workEndNode.
        return self.turnContext.workEndNode, self.turnContext.workStartNode
    end
end

function AITurn:finishRow(dt)
    -- keep driving straight until we need to raise our implements
    self.workEndHandler:raiseImplementsAsNeeded(self:getRaiseImplementNode(), self)
    if self.workEndHandler:allRaised() then
        if self.driveStrategy.demand then
            local tc = self.turnContext
            self.driveStrategy.demand:passed(tc:isHeadlandCorner() and tc.turnEndWpIx or tc.turnStartWpIx)
        end
        self.driveStrategy:raiseControllerEvent(AIDriveStrategyCourse.onFinishRowEvent, self.turnContext:isHeadlandCorner())
        self:debug('Row finished, starting turn.')
        self:startTurn()
    end
end

---@return boolean true if it is ok the continue driving, false when the vehicle should stop
function AITurn:endTurn(dt)
    -- keep driving on the turn ending temporary course until we need to lower our implements
    -- check implements only if we are more or less in the right direction (next row's direction)
    if self.turnContext:isDirectionCloseToEndDirection(self.vehicle:getAIDirectionNode(), 30) then
        local _, missedStart = self.workStartHandler:lowerImplementsAsNeeded(self.turnContext.turnEndWpNode.node, false)
        if self.workStartHandler.waitForStop then return false end
        if missedStart then
            self:requestWorkStartRealignment(self.workStartHandler.lastMissReason)
            return false
        end
        if self.workStartHandler:allLowered() then
            self:debug('Turn ended, resume fieldwork')
            self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
        end
    end
    return true
end

function AITurn:releaseTurnListeners()
    if self.proximityController then
        self.proximityController:unregisterBlockingObjectListener()
        -- StartRowOnly leaves the strategy's listeners in place.
        self.ppc:restorePreviouslyRegisteredListeners()
    end
end

function AITurn:requestWorkStartRealignment(reason)
    if self.replanning then return end
    self.replanning = true
    self.entryCorrection = nil
    self.turnContext.smartEntry = nil
    if self.guardedHeadland then
        -- Keep the exact turn end and never retry the rejected backing leg.
        self.turnContext.forwardOnlyRecovery = true
        self.turnContext.recoveryTarget = self:getLowerImplementNode()
        if self.driveStrategy.recovery then self.driveStrategy.recovery:rememberReentry(self) end
    end
    if reason then
        self:debug('Missed work start alignment at waypoint %d (%s), requesting another approach',
                self.turnContext.turnEndWpIx, tostring(reason))
    else
        self:debug('Missed work start alignment at waypoint %d, requesting another approach', self.turnContext.turnEndWpIx)
    end
    self:releaseTurnListeners()
    self.driveStrategy:requestWorkStartRealignment(self.driveStrategy.fieldWorkCourse, self.turnContext.turnEndWpIx, self.turnContext)
end

--- Give back control to the drive strategy
function AITurn:resumeFieldworkAfterTurn(ix)
    local s = self.driveStrategy
    if s.fieldArcs and (s.fieldArcs.failure or s.fieldArcs.heldAt) then
        s:setMaxSpeed(0)
        return
    end
    -- With no usable AI markers the per-implement loop never requested
    -- permission. An empty lowering list must not authorize contact.
    if not self.callbackFunction and s.fieldArcs and self.workStartHandler.nObjectsToLower == 0 and
            not s.fieldArcs:protectWork(true) then return end
    if not self.callbackFunction and s.demand and (s.demand.patches or s.recovery.plan) and
            (not self.workStartHandler.demandAuthorized or self.workStartHandler.nObjectsToLower == 0) then
        -- A markerless tool must not get through the all-lowered (0 == 0)
        -- fallback without a live permission and footprint decision.
        s.demand:abort('unverified work entry')
        return
    end
    -- Also guard the last-waypoint fallback, where the normal lowering phase can be skipped.
    if not self.callbackFunction and self.workStartHandler.requireAlignment then
        local node = self:getLowerImplementNode()
        local settled = self.workStartHandler.reverseLoweredAt ~= nil
        local errors = {}
        local lowered = self.workStartHandler:allLowered()
        if not lowered or not self.workStartHandler:isAligned(node, settled, errors) then
            local reason = not lowered and 'implements not lowered at handoff' or
                    string.format('handoff alignment lost (tractor %.2f deg/%.3f m, tool %.2f deg/%.3f m, settled %s)',
                            errors.yaw or 0, errors.x or 0, errors.toolYaw or 0, errors.toolX or 0, tostring(settled))
            self:requestWorkStartRealignment(reason)
            return
        end
        local context, entry = self.turnContext, self.turnContext.smartEntry
        if entry and entry.targetIx then
            -- Keep the original corner until the stopped, aligned handoff.
            -- The strategy records the omitted wedge only after hydraulics
            -- and alignment are confirmed again in WAITING_FOR_LOWER.
            if not s.recovery:stageCornerEntry(self,entry.targetIx) then
                self:requestWorkStartRealignment('failed to stage shifted corner entry')
                return
            end
            ix, context = entry.targetIx, nil
        end
        self.driveStrategy.pendingWorkEntry = {
            node = node, offset = self.workStartHandler.xOffset, ix = ix, context = context,
            settled = settled, blockedGap = entry and entry.blockedGap or nil
        }
    end
    -- just in case, raise this event so plows are rotated to the working position. Should really never end up
    -- here though, as the course should be long enough for the normal turn end processing to be triggered.
    self.driveStrategy:raiseControllerEvent(AIDriveStrategyCourse.onTurnEndProgressEvent,
            self:getLowerImplementNode(), self.ppc:isReversing(), true, self.turnContext:isLeftTurn())

    self:releaseTurnListeners()
    if self.callbackFunction and self.callbackObject then
        self:debug('Triggering turn end callback function')
        self.callbackFunction(self.callbackObject, ix)
    else
        self.driveStrategy:resumeFieldworkAfterTurn(ix)
    end
end

function AITurn:drawDebug()
end

--[[
A K (3 point) turn to make a 180 to continue on the next row. This is a hybrid maneuver, starting with
the forward (and reverse if there's not enough room) leg, then using a course leading into the next row
in the turn end phase.
]]

---@class KTurn : AITurn
KTurn = CpObject(AITurn)

function KTurn:init(vehicle, strategy, ppc, proximityController, turnContext, workWidth)
    AITurn.init(self, vehicle, strategy, ppc, proximityController, turnContext, workWidth, 'KTurn')
    self:addState('FORWARD')
    self:addState('REVERSE')
    self:addState('FORWARD_ARC')
end

function KTurn:onWaypointChange(ix)
    -- ending part of the K turn is driving on the course end, so revert to the default
    if self.state == self.states.ENDING_TURN then
        AITurn.onWaypointChange(self, ix)
    end
end

function KTurn:onWaypointPassed(ix, course)
    -- ending part of the K turn is driving on the course end, so revert to the default
    if self.state == self.states.ENDING_TURN then
        AITurn.onWaypointPassed(self, ix, course)
    end
end

function KTurn:startTurn()
    self.state = self.states.FORWARD
end

function KTurn:turn(dt)
    -- we end the K turn with a temporary course leading straight into the next row. During this turn the
    -- AI driver's state remains TURNING and thus calls AITurn:drive() which wil take care of raising the implements
    local endTurn = function(course)
        self.state = self.states.ENDING_TURN
        self.ppc:setCourse(course)
        self.ppc:initialize(1)
    end

    local gx, gz, maxSpeed, moveForwards
    if self.state == self.states.FORWARD then
        local dx, _, dz = self.turnContext:getLocalPositionFromTurnEnd(self.vehicle:getAIDirectionNode())
        maxSpeed = self:getForwardSpeed()
        moveForwards = true
        if dz > -math.max(0, math.max(2, self.turnContext.frontMarkerDistance)) then
            -- drive straight until we are beyond the turn end (or, if the implement is mounted on the front,
            -- make sure we end up at least 2 meters before the row start to have time to straighten out, so there
            -- is no fruit missed)
            gx, gz = self:getGoalPointForTurn(moveForwards, nil)
        elseif not self.turnContext:isDirectionPerpendicularToTurnEndDirection(self.vehicle:getAIDirectionNode()) then
            -- full turn towards the turn end waypoint
            gx, gz = self:getGoalPointForTurn(moveForwards, self.turnContext:isLeftTurn())
        else
            -- drive straight ahead until we cross turn end line
            gx, gz = self:getGoalPointForTurn(moveForwards, nil)
            if self.turnContext:isLateralDistanceGreater(dx, self.turningRadius * 1.05) then
                -- no need to reverse from here, we can make the turn
                self.endingTurnCourse = TurnEndingManeuver(self.vehicle, self.turnContext,
                        self.vehicle:getAIDirectionNode(), self.turningRadius, self.workWidth, 0):getCourse()
                self:debug('K Turn: dx = %.1f, r = %.1f, no need to reverse.', dx, self.turningRadius)
                endTurn(self.endingTurnCourse)
            else
                -- reverse until we can make turn to the turn end point
                self.vehicle:raiseAIEvent("onAIFieldWorkerTurnProgress", "onAIImplementTurnProgress", 0.5, self.turnContext:isLeftTurn())
                self:debug('Turn progress 50')
                self.state = self.states.REVERSE
                self.endingTurnCourse = TurnEndingManeuver(self.vehicle, self.turnContext,
                        self.vehicle:getAIDirectionNode(), self.turningRadius, self.workWidth, 0):getCourse()
                self:debug('K Turn: dx = %.1f, r = %.1f, reversing now.', dx, self.turningRadius)
            end
        end
    elseif self.state == self.states.REVERSE then
        -- reversing parallel to the direction between the turn start and turn end waypoints
        moveForwards = false
        maxSpeed = self:getReverseSpeed()
        gx, gz = self:getGoalPointForTurn(moveForwards, nil)
        local _, _, dz = self.endingTurnCourse:getWaypointLocalPosition(self.vehicle:getAIDirectionNode(), 1)
        if dz > 0 then
            -- we can make the turn from here
            self:debug('K Turn ending turn')
            endTurn(self.endingTurnCourse)
        end
    end
    return gx, gz, moveForwards, maxSpeed
end

--[[
A turn maneuver following a course (waypoints created by turn.lua)
]]

---@class CourseTurn : AITurn
CourseTurn = CpObject(AITurn)
---@param fieldWorkCourse Course needed only when generating a pathfinder turn, this is where it gets the headland
function CourseTurn:init(vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse, workWidth, name)
    AITurn.init(self, vehicle, driveStrategy, ppc, proximityController, turnContext, workWidth, name or 'CourseTurn')

    self.forceTightTurnOffset = false
    self.enableTightTurnOffset = false
    self.fieldWorkCourse = fieldWorkCourse
    local boundary = turnContext.turnEndWp:getBoundaryId()
    self.guardedHeadland = self.name == 'CourseTurn' and fieldWorkCourse:getMultiTools() == 1 and
            turnContext:isHeadlandCorner() and turnContext.turnEndWp:isHeadlandTurn() and
            (not boundary or boundary == CourseGenerator.Headland.boundaryIdPrefix)
    if self.guardedHeadland and driveStrategy.fieldArcs and not turnContext.arcReference then
        turnContext.cpCornerPlan = driveStrategy.fieldArcs:cornerPlan(turnContext)
    end
end

--- Check both the automatic and the shortened direction changes. PPC can
--- switch to the last reverse leg directly in ENDING_TURN.
function CourseTurn:canContinueCorner()
    local reverse = self.ppc:isReversing() == true
    local changing = self.cornerReversing ~= reverse
    if changing and (not AIUtil.isStopped(self.vehicle) or g_time < self.cornerReadyAt) then
        return false
    end
    if reverse and changing and self.turnContext.smartEntry and
            self.ppc:getCurrentWaypointIx() > self.cornerCheck.legs.lastForward then
        -- The implement may rotate or change sections during the turn.
        self.turnContext.smartEntry.maximum = self:entryAllowance()
        self.cornerCheck:refreshSweep()
        self.cornerCheck.lastEntryHit = nil
    end
    if reverse and not self.cornerCheck:reverseClear(self.ppc, changing) then
        -- Do not trust the planned reversal pose after the actual pull.
        -- A hitch or direction rejection has no current entry contact and
        -- may never be converted to permission to reverse.
        local hit = self.cornerCheck.lastEntryHit
        if not changing or not hit or not self.turnContext.smartEntry or
                self.ppc:getCurrentWaypointIx() <= self.cornerCheck.legs.lastForward or
                not self:tryAlternateExit(hit,true) then
            self:debug('Headland backing leg no longer clear or aligned')
            self:requestWorkStartRealignment()
            return false
        end
    end
    if reverse and changing and self.turnContext.smartEntry and
            self.ppc:getCurrentWaypointIx() > self.cornerCheck.legs.lastForward then
        if not self:applyEntrySelection(true) then
            self:requestWorkStartRealignment()
            return false
        end
    end
    self.cornerReversing = reverse
    return true
end

function CourseTurn:entryAllowance(candidate)
    local s, tc = self.driveStrategy, self.turnContext
    if math.abs(self.workStartHandler.xOffset) > 0.2 then return 0 end
    local entry = candidate or tc.smartEntry
    local limit = math.max(0, tc.frontMarkerDistance - tc.backMarkerDistance) + self.workWidth
    if entry and entry.maxForward then limit = math.min(limit,entry.maxForward) end
    return s.recovery.coverage:getSafeStartShortening(entry and entry.node or self:getLowerImplementNode(),
            self.workWidth, limit, tc.frontMarkerDistance) or 0
end

function CourseTurn:prepareSmartEntry()
    local s, tc = self.driveStrategy, self.turnContext
    tc.smartEntry = nil
    if not s.recovery or not CpVehicleSettings.isSmartLower(self.settings)
            or self.settings.loopTurnsOnHeadland:getValue() then return end
    local node = self:getLowerImplementNode()
    local x, z, yaw = PathfinderUtil.getNodePositionAndDirection(node, 0, -tc.frontMarkerDistance)
    tc.smartEntry = {full = {x = x, z = z}, yaw = yaw, maximum = self:entryAllowance(), shortening = 0}
end

function CourseTurn:applyEntrySelection(atSwitch)
    local entry = self.turnContext.smartEntry
    if not entry or not entry.selected or (entry.selected == entry.shortening and not entry.changed) then return true end
    self:debug('Smart entry: shortening %.2f m, verified limit %.2f m', entry.selected, entry.maximum)
    self.turnCourse = self.entryManeuver:setEntryShortening(entry.selected)
    if not self.turnCourse then return false end
    entry.changed = nil
    if atSwitch then
        self.driveStrategy:setMaxSpeed(0)
        self.ppc:setCourse(self.turnCourse)
        self.ppc:initializeForReversing(self.cornerCheck.legs.lastForward + 1)
    end
    return true
end

-- Log actual motion separately from the requested speed. The sensor pass
-- runs after the turn update, so only retain a recent reading.
function CourseTurn:traceEntry(reason, decision)
    if not decision and self.nextEntryLog and g_time < self.nextEntryLog then return end
    self.nextEntryLog = g_time + 2500
    local entry, s, errors = self.turnContext.smartEntry, self.driveStrategy, {}
    if not entry then return end
    local guard = s.recovery and s.recovery.guard
    local sensor = s.proximityController and s.proximityController.lastContact
    if sensor and (type(sensor.time) ~= 'number' or g_time - sensor.time > 500) then sensor = nil end
    local settled = entry.stopped == true
    local aligned = WorkStartHandler and WorkStartHandler.isAlignedForWork and
            WorkStartHandler.isAlignedForWork(self.vehicle, self:getLowerImplementNode(),
                    self.workStartHandler.xOffset, errors, settled)
    if aligned == nil and self.workStartHandler and self.workStartHandler.isAligned then
        aligned = self.workStartHandler:isAligned(self:getLowerImplementNode(), settled, errors)
    end
    self:debug('Smart entry %s at %d, actual %.2f km/h, remaining %.3f m, shortening %.3f/%.3f m, ' ..
            'tractor %.2f deg/%.3f m, tool %.2f deg/%.3f m, aligned %s, sensor %.2f m stopped %s, guard %s',
            reason, self.turnContext.turnEndWpIx, math.abs(self.vehicle.lastSpeedReal or 0)*3600,
            CpSmartTurnEntry.distance(self.vehicle, entry), entry.shortening, entry.maximum,
            errors.yaw or 0, errors.x or 0, errors.toolYaw or 0, errors.toolX or 0, tostring(aligned),
            sensor and sensor.distance or -1, tostring(sensor and sensor.stopped or false),
            guard and guard.hit and (guard.hit.reason or guard.hit.kind) or 'clear')
end

local function hasSelectedWorkArea(tool, areas, settings)
    if not CpActiveWorkAreas.selection then
        return next(areas) ~= nil
    end
    for _, area in pairs(areas) do
        if CpActiveWorkAreas.selection(tool, area, settings) == true then
            return true
        end
    end
    return false
end

local function hasFoldedWorkTool(vehicle)
    if not CpActiveWorkAreas or not CpActiveWorkAreas.foldState or not vehicle or not vehicle.getChildVehicles then
        return false
    end
    local settings = vehicle.getCpSettings and vehicle:getCpSettings()
    for _, tool in pairs(vehicle:getChildVehicles()) do
        local areas = tool.spec_workArea and tool.spec_workArea.workAreas
        if areas and hasSelectedWorkArea(tool, areas, settings) and CpActiveWorkAreas.foldState(tool) == 'folded' then
            return true
        end
    end
    return false
end

-- The current pose must stand on its own merits, even if PPC reached its
-- last point or a static obstacle prevented the last few centimetres.
function CourseTurn:acceptStoppedEntry()
    local entry = self.turnContext.smartEntry
    if not entry or self.state ~= self.states.ENDING_TURN or not self.ppc:isReversing() or
            not AIUtil.isStopped(self.vehicle) or
            not self.workStartHandler:isAligned(self:getLowerImplementNode()) then return false end
    entry.maximum = self:entryAllowance()
    self.cornerCheck:refreshSweep()
    local stopped = CpSmartTurnEntry.stopped(self.cornerCheck, self.cornerCheck:currentPose(),
            entry.full, entry.yaw, entry.maximum)
    if stopped == nil then return false end
    -- No further movement on this tracking leg. Reinitializing PPC here
    -- would reset its last-passed index and can issue another reverse goal.
    entry.selected, entry.shortening, entry.stopped = stopped, stopped, true
    entry.blockedExcess, entry.blockedGap = nil, nil
    entry.plannedBlockedExcess, entry.plannedBlockedHit = nil, nil
    entry.approvedMaximum = entry.maximum
    entry.approvedRemaining = CpSmartTurnEntry.distance(self.vehicle, entry)
    entry.rockingSince = nil
    if CpActiveWorkAreas and CpActiveWorkAreas.signature then
        entry.approvedSignature, entry.approvedSigReady = CpActiveWorkAreas.signature(self.vehicle, true)
    else
        entry.approvedSignature, entry.approvedSigReady = nil, nil
    end
    entry.checkedAt = g_time
    return true
end

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function entryWorkDepth(tc)
    if not tc or not finite(tc.frontMarkerDistance) or not finite(tc.backMarkerDistance) then
        return 0
    end
    return math.max(0, tc.frontMarkerDistance - tc.backMarkerDistance)
end

-- Only called when reversing in ENDING_TURN was halted by a confirmed,
-- persistent fixed boundary or stationary obstacle past entry.maximum,
-- or when reaching a preflight/switch-approved bounded short-gap stop.
-- Never relaxes alignment, pose clearance, dynamic excess bounds, or
-- work-contact/demand gates, and stages the exact uncovered start strip
-- for commit in WAITING_FOR_LOWER.
function CourseTurn:acceptBlockedEntry(hit, planned)
    local s, tc = self.driveStrategy, self.turnContext
    local entry = tc and tc.smartEntry
    local guard = s and s.recovery and s.recovery.guard
    local coverage = s and s.recovery and s.recovery.coverage
    if not entry or not guard or not coverage or not coverage.planBlockedStart or
            not hit or (hit.kind ~= 'boundary' and hit.kind ~= 'stationary') or
            self.state ~= self.states.ENDING_TURN or not self.ppc:isReversing() or
            not AIUtil.isStopped(self.vehicle) or CpSmartTurnEntry.movingContact(s) then
        return false
    end
    if planned then
        if not finite(entry.plannedBlockedExcess) or entry.plannedBlockedExcess <= 0 or not entry.plannedBlockedHit then
            return false
        end
    elseif not guard.blockedSince then
        return false
    end
    local lowerNode = self:getLowerImplementNode()
    if not self.workStartHandler:isAligned(lowerNode) then
        return false
    end
    self.cornerCheck:refreshSweep()
    local pose = self.cornerCheck:currentPose()
    if not pose or not entry.full or not finite(entry.yaw) or
            not finite(pose.x) or not finite(pose.y) or not finite(pose.t) or
            not finite(entry.full.x) or not finite(entry.full.z) then
        return false
    end
    local t = CpMathUtil.angleFromGame(entry.yaw)
    local c, sinT = math.cos(t), math.sin(t)
    local dx, dy = pose.x - entry.full.x, pose.y + entry.full.z
    local distance = dx * c + dy * sinT
    local side = dy * c - dx * sinT
    if not finite(distance) or not finite(side) or math.abs(side) > 0.2 then
        return false
    end
    if planned and distance - (entry.shortening or 0) > 0.30 then
        -- Tractor stalled too far ahead of its planned short-gap stop.
        return false
    end
    local liveMax = self:entryAllowance()
    entry.maximum = liveMax
    if distance <= liveMax then
        return false
    end
    local maxExcess = CpSmartTurnEntry.maxBlockedExcess(self.workWidth, entryWorkDepth(tc))
    local excessLimit = planned and (maxExcess + 0.20) or maxExcess
    if not finite(maxExcess) or maxExcess <= 0 or distance - liveMax > excessLimit then
        return false
    end
    -- Current stopped pose must pass the full unstripped collision, boundary,
    -- and lowering work-contact checks.
    local clear = self.cornerCheck:checkPose(pose)
    if not clear then
        return false
    end
    if self.cornerCheck.checkLowerPose and not self.cornerCheck:checkLowerPose(pose) then
        return false
    end
    -- Re-verify live that a fixed boundary/stationary obstruction genuinely prevents backing further.
    local probeDist
    if hit.kind == 'boundary' then
        probeDist = math.min(CpSmartTurnEntry.obstacleMargin,
                CpSmartTurnEntry.brakeMargin + (planned and 0.55 or 0.35))
    else
        probeDist = CpSmartTurnEntry.obstacleMargin + (planned and 0.35 or 0)
    end
    local _, liveHit = self.cornerCheck:probeStraight(probeDist, false, true)
    if liveHit and liveHit.kind ~= 'boundary' and liveHit.kind ~= 'stationary' then
        return false
    end
    if planned then
        -- Also re-verify via the exact reverse selector from the stopped pose so
        -- cleared rear space, moving contacts in sensor reserve, or premature
        -- open-space stops are strictly rejected while sway-bounded edges pass.
        local canReachZero, selHit, selRequired = CpSmartTurnEntry.select(
                self.cornerCheck, pose, entry.full, entry.yaw, liveMax)
        if canReachZero ~= nil then
            return false
        end
        if not selHit or (selHit.kind ~= 'boundary' and selHit.kind ~= 'stationary') then
            return false
        end
        if not finite(selRequired) or distance - selRequired > 0.35 then
            return false
        end
        liveHit = liveHit or selHit
    end
    if not liveHit or (liveHit.kind ~= 'boundary' and liveHit.kind ~= 'stationary') then
        return false
    end
    local originIx = entry.targetIx or tc.turnEndWpIx
    local maxIx
    local patches = s.demand and s.demand.patchByIx
    if patches then
        local patch = patches[originIx]
        if not patch then return false end
        maxIx = patch.lastIx
    end
    local blockedGap = coverage:planBlockedStart(originIx, lowerNode, entry.yaw,
            tc.frontMarkerDistance, distance, liveMax, self.workWidth, maxIx)
    if not blockedGap then
        return false
    end
    entry.selected, entry.shortening, entry.stopped = distance, distance, true
    entry.blockedExcess = blockedGap.excess
    entry.blockedGap = blockedGap
    entry.plannedBlockedExcess, entry.plannedBlockedHit = nil, nil
    entry.approvedMaximum = distance
    entry.approvedRemaining = CpSmartTurnEntry.distance(self.vehicle, entry)
    entry.rockingSince = nil
    if CpActiveWorkAreas and CpActiveWorkAreas.signature then
        entry.approvedSignature, entry.approvedSigReady = CpActiveWorkAreas.signature(self.vehicle, true)
    else
        entry.approvedSignature, entry.approvedSigReady = nil, nil
    end
    entry.checkedAt = g_time
    s:info('Corner %d: blocked by %s (%s), lowering in place at %.2f m (%.2f m past %.2f m allowance), registering %.2f m uncovered strip',
            tc.turnEndWpIx, tostring(liveHit.kind), tostring(liveHit.reason or liveHit.part or hit.reason or 'obstacle'),
            distance, blockedGap.excess, liveMax, blockedGap.length)
    return true
end

-- Called both by the normal final approach and by the no-progress watchdog.
-- Success owns the stop until the next turn update. Never consume a timeout
-- twice while waiting for the same hydraulic or material controller.
function CourseTurn:tryRecoverSmartEntry(reason)
    local s, entry = self.driveStrategy, self.turnContext.smartEntry
    if not entry or entry.stopped or self.entryCorrection or self.replanning or not self.cornerCheck or not self.cornerCheck.legs or
            not s.recovery or self.state ~= self.states.ENDING_TURN or not self.ppc:isReversing() or
            self.ppc:getCourse() ~= self.turnCourse or self.ppc:getCurrentWaypointIx() <= self.cornerCheck.legs.lastForward or
            self.workStartHandler:oneLowered() or self.workStartHandler.reverseLoweredAt or
            self.workStartHandler.nObjectsToLower == 0 or s.frozen or s:isBeingHeld() or not AIUtil.isStopped(self.vehicle) then
        return false
    end
    local guard = s.recovery.guard
    local hit, sensor = guard.hit, s.proximityController.lastContact
    if CpSmartTurnEntry.movingContact(s) or (hit and hit.kind ~= 'boundary' and hit.kind ~= 'stationary')
            or (not hit and (reason == 'blocked' or (sensor and sensor.stopped and g_time - sensor.time <= 500))) then
        self:traceEntry('unconfirmed or moving obstruction', true)
        return false
    end
    local remaining = CpSmartTurnEntry.distance(self.vehicle, entry)
    if reason ~= 'blocked' and remaining > CpSmartTurnEntry.obstacleMargin then return false end
    s:setMaxSpeed(0)
    local plannedHit = entry.plannedBlockedExcess and entry.plannedBlockedHit and (hit or entry.plannedBlockedHit) or nil
    if self:acceptStoppedEntry() then
        self:traceEntry('verified stop: ' .. tostring(reason), true)
        entry.confirmedHit = hit
    elseif reason == 'blocked' and self:acceptBlockedEntry(hit, false) then
        self:traceEntry('verified blocked stop: ' .. tostring(hit and (hit.reason or hit.kind) or reason), true)
        entry.confirmedHit = hit
    elseif plannedHit and (reason == 'target' or reason == 'stalled') and self:acceptBlockedEntry(plannedHit, true) then
        self:traceEntry('verified planned blocked stop: ' .. tostring(plannedHit.reason or plannedHit.kind or reason), true)
        entry.confirmedHit = hit
    else
        -- A detected physical obstruction is never cleared by a local retry.
        if reason == 'blocked' or guard.blockedSince or entry.plannedBlockedExcess or entry.corrected or not AIUtil.canBackAtHeadland(self.vehicle) then
            self:traceEntry('cannot lower: ' .. tostring(reason), true)
            return false
        end
        self.cornerCheck:refreshSweep()
        entry.maximum = self:entryAllowance()
        local correction, blocker = CpSmartTurnEntry.correction(self.cornerCheck, entry, self.steeringLength)
        if not correction then
            self:traceEntry('no local path: ' .. (blocker and (blocker.reason or blocker.kind) or 'clearance'), true)
            return false
        end
        if not s.recovery:reserveApproach('correction',correction.totalDistance) then return false end
        self:traceEntry('local pull-ahead: ' .. tostring(reason), true)
        entry.corrected, entry.best, entry.braking = true, nil, nil
        self.entryLimit, self.cornerReversing, self.entryCorrection = nil, false, correction
        self.ppc:setCourse(correction.course)
        self.ppc:initialize(1)
    end
    s.alignmentWatch = nil
    guard:reset()
    return true
end

-- One bounded forward leg, with the same field, body and proximity guards
-- as the rest of the turn. Never advance the main course cursor here.
function CourseTurn:updateEntryCorrection()
    local c, entry, s = self.entryCorrection, self.turnContext.smartEntry, self.driveStrategy
    if s.frozen or s:isBeingHeld() then
        c.started = g_time
        return nil, nil, true, 0
    end
    local left = c.target - CpSmartTurnEntry.distance(self.vehicle, entry) - entry.shortening
    local speed = math.abs(self.vehicle.lastSpeedReal or 0)*1000
    c.braking = c.braking or self.entryLimit or left <= 0.1 + speed*0.25 + speed*speed/5
    if g_time - c.started > 15000 or self.ppc:getCourse() ~= c.course or self.ppc:isReversing() then
        self:requestWorkStartRealignment()
    elseif not c.braking then
        return nil, nil, true, math.min(2.5, self.settings.turnSpeed:getValue())
    elseif AIUtil.isStopped(self.vehicle) then
        self.entryCorrection, self.entryLimit = nil, nil
        self.cornerReadyAt = g_time + 250
        self.ppc:setCourse(self.turnCourse)
        self.ppc:initializeForReversing(self.cornerCheck.legs.lastForward + 1)
        -- canContinueCorner rechecks the actual hitch, clearance and full
        -- reverse path before releasing the brake at this direction change.
        s.alignmentWatch = nil
    end
    return nil, nil, true, 0
end

function CourseTurn:maintainEntryStop(entry, finalCheck)
    local remaining = CpSmartTurnEntry.distance(self.vehicle, entry)
    local fullDistance = entry.shortening + remaining
    local lowering = self.workStartHandler.reverseLoweredAt ~= nil
    local proximity = self.driveStrategy.proximityController
    local sensor = proximity and proximity.lastContact
    local speed = self.vehicle.lastSpeedReal
    local speedFinite = type(speed) == 'number' and speed > -math.huge and speed < math.huge
    local absSpeed = speedFinite and math.abs(speed) or nil
    local maxAllowed = entry.approvedMaximum or entry.maximum or 0
    local function reject(reason, detail)
        local msg = detail and (reason .. ': ' .. detail) or reason
        self:traceEntry('stop rejected (' .. msg .. ')', true)
        return false, msg
    end

    -- Hard safety checks: never relaxed during stationary hold or lowering.
    if sensor and sensor.stopped and type(sensor.time) == 'number' and
            g_time - sensor.time <= 500 and not entry.confirmedHit then
        return reject('unconfirmed sensor stop', string.format('dist=%.2f m age=%d ms',
                sensor.distance or -1, g_time - sensor.time))
    end
    if not self.ppc:isReversing() then
        return reject('left reverse')
    end
    if CpSmartTurnEntry.movingContact(self.driveStrategy) then
        local guard = self.driveStrategy.recovery and self.driveStrategy.recovery.guard
        local hit = guard and guard.hit
        return reject('moving or invalid contact', hit and (hit.reason or hit.kind) or 'sensor/guard')
    end

    -- Standstill with bounded transient chassis-rock grace during hold/lowering.
    -- Final handoff and WorkStartHandler:readyAfterReverse() still require true standstill.
    local stopped = AIUtil.isStopped(self.vehicle)
    if stopped then
        entry.rockingSince = nil
    else
        if finalCheck then
            return reject('not stopped at handoff',
                    absSpeed and string.format('speed=%.2f km/h', absSpeed * 3600) or 'speed=unknown')
        end
        if not absSpeed then
            return reject('not stopped', 'speed=unknown')
        end
        if absSpeed > CpSmartTurnEntry.settleMaxSpeed then
            return reject('excessive speed', string.format('%.2f > %.2f km/h',
                    absSpeed * 3600, CpSmartTurnEntry.settleMaxSpeed * 3600))
        end
        if not entry.rockingSince or g_time < entry.rockingSince then
            entry.rockingSince = g_time
        elseif g_time - entry.rockingSince > CpSmartTurnEntry.settleRockGraceMs then
            return reject('sustained motion', string.format('%.2f km/h for %d ms',
                    absSpeed * 3600, g_time - entry.rockingSince))
        end
    end

    -- Bounded longitudinal displacement around the strictly approved stop.
    if type(remaining) ~= 'number' or remaining ~= remaining or remaining <= -math.huge or remaining >= math.huge or
            type(fullDistance) ~= 'number' or fullDistance ~= fullDistance or
            type(maxAllowed) ~= 'number' or maxAllowed ~= maxAllowed then
        return reject('invalid entry distance')
    end
    local drift = remaining - (entry.approvedRemaining or 0)
    if not (math.abs(drift) <= CpSmartTurnEntry.settleMaxDrift) then
        return reject('longitudinal drift', string.format('drift=%.3f m remaining=%.3f m', drift, remaining))
    end
    if not (fullDistance >= -CpSmartTurnEntry.settleDistance) then
        return reject('backed past work line', string.format('full=%.3f m', fullDistance))
    end
    if not (math.abs(remaining) <= CpSmartTurnEntry.settleDistance) then
        return reject('remaining out of bounds', string.format('remaining=%.3f m', remaining))
    end
    if not (fullDistance <= maxAllowed + CpSmartTurnEntry.settleLongitudinalMargin) then
        return reject('shortening exceeded', string.format('full=%.3f m > max=%.3f+%.2f m',
                fullDistance, maxAllowed, CpSmartTurnEntry.settleLongitudinalMargin))
    end

    -- Bounded alignment settle hysteresis (initial approval remains strict).
    local alignErrors = {}
    if not self.workStartHandler:isAligned(self:getLowerImplementNode(), true, alignErrors) then
        return reject('alignment lost', string.format('tractor %.2f deg/%.3f m tool %.2f deg/%.3f m',
                alignErrors.yaw or 0, alignErrors.x or 0, alignErrors.toolYaw or 0, alignErrors.toolX or 0))
    end

    -- Periodic (and final) full sweep + configuration check; also check live pose immediately if rocking.
    if finalCheck or g_time - entry.checkedAt >= 150 then
        entry.checkedAt = g_time
        self.cornerCheck:refreshSweep()
        if fullDistance > 0 then
            if lowering then
                -- Do not let mid-lowering entryAllowance() / fold-animation jitter
                -- revoke a committed lower, while still rejecting genuine config/supply changes.
                if entry.approvedSigReady and CpActiveWorkAreas and CpActiveWorkAreas.signature then
                    local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle, true)
                    if not sigReady or sig ~= entry.approvedSignature or hasFoldedWorkTool(self.vehicle) then
                        return reject('implement config changed', string.format('ready=%s', tostring(sigReady)))
                    end
                end
            else
                if entry.blockedExcess and entry.approvedSigReady and CpActiveWorkAreas and CpActiveWorkAreas.signature then
                    local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle, true)
                    if not sigReady or sig ~= entry.approvedSignature or hasFoldedWorkTool(self.vehicle) then
                        return reject('implement config changed', string.format('ready=%s', tostring(sigReady)))
                    end
                end
                local liveMax = self:entryAllowance()
                entry.maximum = liveMax
                entry.approvedMaximum = liveMax + (entry.blockedExcess or 0)
                maxAllowed = entry.approvedMaximum
                if fullDistance > maxAllowed + CpSmartTurnEntry.settleLongitudinalMargin then
                    return reject('allowance shrank before lower', string.format('full=%.3f m > max=%.3f+%.2f m',
                            fullDistance, maxAllowed, CpSmartTurnEntry.settleLongitudinalMargin))
                end
            end
        end
        local pose = self.cornerCheck:currentPose()
        if not pose then
            return reject('pose unavailable')
        end
        local clear, hit = self.cornerCheck:checkPose(pose)
        if not clear then
            return reject('pose blocked', hit and string.format('%s/%s/%s',
                    tostring(hit.kind), tostring(hit.reason or '-'), tostring(hit.part or '-')) or 'unknown')
        end
    elseif not stopped then
        local pose = self.cornerCheck:currentPose()
        if not pose then
            return reject('pose unavailable while rocking')
        end
        local clear, hit = self.cornerCheck:checkPose(pose)
        if not clear then
            return reject('pose blocked while rocking', hit and string.format('%s/%s/%s',
                    tostring(hit.kind), tostring(hit.reason or '-'), tostring(hit.part or '-')) or 'unknown')
        end
    end
    return true
end

function CourseTurn:getForwardSpeed()
    if self.guardedHeadland then return AITurn.getForwardSpeed(self) end
    if self.turnCourse then
        local currentWpIx = self.turnCourse:getCurrentWaypointIx()
        if self.turnCourse:getDistanceFromFirstWaypoint(currentWpIx) > 10 and
                -- TODO: Instead of a fixed value for DistanceToLastWaypoint, consider the radius of the waypoints to calculate the maximum speed.
                self.turnCourse:getDistanceToLastWaypoint(currentWpIx) > 20 then
            -- in the middle of a long turn maneuver we can drive faster...
            return self.settings.fieldSpeed:getValue()
        else
            return AITurn.getForwardSpeed(self)
        end
    end
    return AITurn.getForwardSpeed(self)
end

-- This is a different work start, not extra permission to shorten the
-- original one. Only a complete generated field assignment can retain the
-- skipped wedge for audit. Never cross a patch, bypass, corner or transfer.
local function adjacentStart(turn,entry)
    local tc,s,c = turn.turnContext,turn.driveStrategy,turn.fieldWorkCourse
    local recovery,demand = s.recovery,s.demand
    local reader = demand and demand.reader
    if tc.arcReference or tc.backMarkerDistance >= 0 or turn.callbackFunction or recovery.plan or
            not reader or not demand.audit or demand.patches or not s.fieldArcs or
            not c.cpFieldGenerated or c.cpDemandScope or c.cpDemand or c:wasEditedByCourseEditor() or
            (c:getName() or '') ~= '' or math.abs(c:getOffset()) > 0.2 then return end
    if reader.kind ~= 'plow' and reader.kind ~= 'cultivator' and reader.kind ~= 'roller' and
            reader.kind ~= 'weeder' and reader.kind ~= 'stonePicker' then return end
    local origin,target = tc.turnEndWpIx,tc.turnEndWpIx+1
    local prior = recovery.rejoin
    if prior and (prior.ix ~= origin or prior.pending or prior.alternatives >= 4 or
            prior.tried and prior.tried[target]) then return end
    if target>=c:getNumberOfWaypoints() or not c:isHeadlandTurnAtIx(origin) or
            not CpDemandPlanner.isWorkEdge(c,origin) or not CpDemandPlanner.isWorkEdge(c,target) or
            c:isHeadlandTurnAtIx(target) or c:isTurnStartAtIx(target) then return end
    local a,b,nextPoint = c:getWaypoint(origin), c:getWaypoint(target), c:getWaypoint(target+1)
    for _, p in ipairs({a,b,nextPoint}) do
        if p:getBoundaryId() ~= CourseGenerator.Headland.boundaryIdPrefix or
                p.attributes:isIslandBypass() or p.attributes:isIslandHeadland() then return end
    end
    local distance = c:getDistanceBetweenWaypoints(origin,target)
    if distance < 0.1 or distance > math.min(12,turn.workWidth+2) or b.dToNext < 0.5 then return end
    -- Reconstruct the actual waypoint node, including steering offset.
    -- Its two straight tangents must match the arc's outgoing orientation.
    local node = s.turnNodes.cornerEntry or CpUtil.createNode('cornerEntry',0,0,0)
    s.turnNodes.cornerEntry = node
    c:setNodeToWaypoint(node,target)
    local x,z,yaw = PathfinderUtil.getNodePositionAndDirection(node,0,-tc.frontMarkerDistance)
    local dx,dz = x-entry.full.x,z-entry.full.z
    local lateral = dx*math.cos(entry.yaw)-dz*math.sin(entry.yaw)
    local along = dx*math.sin(entry.yaw)+dz*math.cos(entry.yaw)
    if math.abs(lateral)>0.02 or along<=0 or along>2*turn.workWidth+2 or
            math.cos(yaw-entry.yaw)<math.cos(math.rad(0.1)) then return end
    local candidate = {node=node,targetIx=target,full={x=x,z=z},yaw=yaw,shortening=0,
            maxForward=math.min(b.dToNext-0.3,turn.workWidth/2),changed=true}
    candidate.maximum = turn:entryAllowance(candidate)
    -- Never derive authority from the menu estimate or a vanished profile.
    if not recovery.coverage:getWorkingProfile() then return end
    return candidate
end

-- Try approving a bounded short-gap reverse stop at the current outgoing work
-- start when a real fixed boundary/stationary obstacle sits slightly past the
-- zero-gap allowance. Never relaxes safety, alignment, or gap accounting; the
-- actual stop is re-verified at standstill and the uncovered strip is only
-- committed in WAITING_FOR_LOWER.
function CourseTurn:tryPlanBlockedEntry(hit, atSwitch)
    local s, tc, check = self.driveStrategy, self.turnContext, self.cornerCheck
    local entry = tc and tc.smartEntry
    local coverage = s and s.recovery and s.recovery.coverage
    local function rejectBlocked(reason)
        if s and s.debug and tc then
            s:debug('Corner %d: bounded blocked reverse rejected (%s)', tc.turnEndWpIx or -1, tostring(reason))
        end
        return false, hit
    end
    if not entry or entry.targetIx or not finite(entry.required) or not finite(entry.maximum) or
            not hit or (hit.kind ~= 'boundary' and hit.kind ~= 'stationary') or
            not coverage or not coverage.planBlockedStart or
            self.callbackFunction or s.recovery.plan or
            CpSmartTurnEntry.movingContact(s) or not AIUtil.canBackAtHeadland(self.vehicle) or
            not self.workStartHandler or not self.workStartHandler.requireAlignment or
            (self.workStartHandler.nObjectsToLower or 0) == 0 or
            math.abs(self.workStartHandler.xOffset or 0) > 0.2 then
        return rejectBlocked('precondition')
    end
    local maxExcess = CpSmartTurnEntry.maxBlockedExcess(self.workWidth, entryWorkDepth(tc))
    local requiredExcess = entry.required - entry.maximum
    if not finite(maxExcess) or maxExcess <= 0 or requiredExcess <= 0 or requiredExcess > maxExcess then
        return rejectBlocked(string.format('excess %.3f > %.3f', requiredExcess or -1, maxExcess or -1))
    end
    local pose = atSwitch and check:currentPose() or check.pullPose
    if not pose then return rejectBlocked('missing pose') end
    local originIx = tc.turnEndWpIx
    local maxIx
    local patches = s.demand and s.demand.patchByIx
    if patches then
        local patch = patches[originIx]
        if not patch then return rejectBlocked('outside patch') end
        maxIx = patch.lastIx
    end
    local lowerNode = self:getLowerImplementNode()
    local selected, selectHit = check:selectEntryWithin(pose, entry, entry.maximum + maxExcess)
    if not selected then
        if s and s.debug and tc then
            s:debug('Corner %d: bounded blocked reverse rejected (selectEntryWithin: %s/%s)',
                    tc.turnEndWpIx or -1, tostring(selectHit and selectHit.kind), tostring(selectHit and selectHit.reason))
        end
        return false, selectHit or hit
    end
    local plannedExcess = math.max(0, selected - entry.maximum)
    if plannedExcess > maxExcess + 1e-6 then
        return rejectBlocked(string.format('selected excess %.3f > %.3f', plannedExcess, maxExcess))
    end
    if plannedExcess > 0 then
        local plan, planReason = coverage:planBlockedStart(originIx, lowerNode, entry.yaw,
                tc.frontMarkerDistance, selected, entry.maximum, self.workWidth, maxIx)
        if not plan then
            return rejectBlocked('planBlockedStart: ' .. tostring(planReason))
        end
    end
    entry.selected = selected
    entry.plannedBlockedExcess = plannedExcess > 0 and plannedExcess or nil
    entry.plannedBlockedHit = plannedExcess > 0 and hit or nil
    entry.changed = true
    if plannedExcess > 0 then
        s:info('Corner %d: accepting bounded blocked reverse at %.3f m (+%.3f m over %.3f m zero-gap limit due to %s); uncovered strip will be registered on lower',
                tc.turnEndWpIx, selected, plannedExcess, entry.maximum, tostring(hit.reason or hit.kind))
    end
    return true
end

-- A failure on the final reverse cannot be cured by backing farther on
-- the incoming line. Keep the verified arc and try a bounded extra pull,
-- then a bounded short-gap stop on the original work start, then one
-- separately measured start on the same outgoing work line.
function CourseTurn:tryAlternateExit(hit,atSwitch)
    local s,tc,check = self.driveStrategy,self.turnContext,self.cornerCheck
    local entry = tc.smartEntry
    if not entry or entry.targetIx or not entry.required or (not atSwitch and not check.pullPose) or not self.entryManeuver or
            not hit or (hit.kind ~= 'boundary' and hit.kind ~= 'stationary') or
            not s.recovery or CpSmartTurnEntry.movingContact(s) or not AIUtil.canBackAtHeadland(self.vehicle) then
        return false,hit
    end
    local plan = tc.cpCornerPlan
    s:info('Corner %d: reverse needs %.3f m shortening, live limit %.3f m, preflight %.3f m, ' ..
            'contact %s at %s/%s, field %s, fruit %s stage %s',tc.turnEndWpIx,
            entry.required,entry.maximum,plan and plan.shortening or -1,tostring(hit.reason or hit.kind),
            tostring(hit.x),tostring(hit.z),tostring(hit.field),tostring(hit.fruit),tostring(hit.growth))
    if not atSwitch and self.steeringLength>0 and check.geometry.tool and not entry.extension then
        local extra = math.max(2.5,math.min(5,self.steeringLength/3))
        local savedRequired,savedSelected = entry.required,entry.selected
        local longer,blocker = check:extendExit(entry,extra)
        if longer and s.recovery:reserveApproach('extension',2*extra) then
            entry.extension,entry.changed = extra,true
            entry.plannedBlockedExcess,entry.plannedBlockedHit = nil,nil
            s:info('Corner %d: verified %.2f m longer pull before reversing',tc.turnEndWpIx,extra)
            return true
        end
        entry.required,entry.selected = savedRequired,savedSelected
        if blocker and blocker.kind=='moving' then return false,blocker end
    end
    local planned,planHit = self:tryPlanBlockedEntry(hit,atSwitch)
    if planned then return true end
    if planHit and planHit.kind=='moving' then return false,planHit end
    local candidate = adjacentStart(self,entry)
    if not candidate then return false,hit end
    local pose = check.pullPose
    if atSwitch then pose = check:currentPose() end
    if not pose or not check:selectEntry(pose,candidate) then return false,check.lastEntryHit or hit end
    tc.smartEntry,check.legs.entry = candidate,candidate
    s:info('Corner %d: verified reverse to next work start %d, skipped strip pending confirmation',
            tc.turnEndWpIx,candidate.targetIx)
    return true
end

-- this turn starts when the vehicle reached the point where the implements are raised.
-- Types of Turns
--
-- 1. 3 point (K) turn (forward)
--    This turn does not use a course, instead it drives by steering only, first forward (left or right),
--    then straight backwards, and then forward again (left or right)
--
-- 2. Calculated turn
--    This is using a precalculated curve to get from the turn start to the turn end. Calculation is based on
--    the geometry only, it does not take obstacles or fruit in account. We use two different algorithms to
--    calculate the path: Dubins (forward only) and Reeds-Shepp (forward or reverse).
--
-- 3. Pathfinder turn
--    We use the hybrid A* pathfinding algorithm to generate the path between the turn start and turn end. This
--    algorithm can avoid collisions and fruit. There are two variations:
--    a) free pathfinding from turn start to end, where the path is determined only by obstacles and fruit on the field
--    b) drive as much as possible on the outermost headland between turn start and end
--
-- Which 180° turn we use when (headland turns are different):
--
-- * First, we check if we can make a 3 point turn (canMakeKTurn()):
--   - the lateral distance to the next row is less than the turn diameter
--   - can reverse with the attached implements (nothing towed allowed here)
--   - not an articulated axis vehicle (we can't yet reverse correctly with those)
--   - there's enough room on the field to make the turn, that is, turning radius + half work width
--
-- * If there is no 3 point turn possible, then:
--   - if the turn end is very far and there are headlands, we always use the pathfinder to find a way
--     to the turn end through the outermost headland
--   - if there's enough room to turn on the field:
--      = if pathfinder turns are enabled in the settings, use the pathfinder to generate the turn path
--      = otherwise, use a calculated turn
--   - if there's not enough room to turn on the field (no or not enough headlands):
--      = if turn on field setting is on, always use calculated turns
--      = if turn on field setting is off, use pathfinder turns if enabled in settings, calculated turns otherwise
--
function CourseTurn:startTurn()
    local canTurnOnField = AITurn.canTurnOnField(self.turnContext, self.vehicle, self.workWidth, self.turningRadius)
    if self.turnContext:isHeadlandCorner() then
        self:debug('Starting a headland corner turn')
        if self.guardedHeadland then
            if not self.settings.loopTurnsOnHeadland:getValue() and not AIUtil.canBackAtHeadland(self.vehicle) then
                self:debug('Current rig cannot back at this saved corner, plan a forward approach')
                self:requestWorkStartRealignment()
                return
            end
            self.driveStrategy:setMaxSpeed(0)
            self.cornerCheck = CpHeadlandTurnCheck(self.vehicle, self.driveStrategy:isTurnOnFieldActive(), self.driveStrategy)
            self:prepareSmartEntry()
            local legs = self:generateCalculatedTurn(false)
            local clear, stage, hit = self.cornerCheck:canFollow(self.turnCourse, legs)
            if not clear and stage == 'pull ahead' and self.steeringLength > 0 and
                    not self.settings.loopTurnsOnHeadland:getValue() then
                -- If extra forward straightening room hits a tight boundary/obstacle,
                -- fall back cleanly to the compact 2*steeringLength pull-ahead.
                legs = self:generateCalculatedTurn(true)
                clear, stage, hit = self.cornerCheck:canFollow(self.turnCourse, legs)
            end
            if not clear and stage == 'entry reverse' then clear,hit = self:tryAlternateExit(hit) end
            if not clear then
                self.driveStrategy:info('Headland turn at %d rejected at %s: %s (%s, part %s, node %s)',
                        self.turnContext.turnEndWpIx, stage, hit and hit.kind or 'unknown',
                        hit and hit.reason or 'contact', hit and hit.part or '-', tostring(hit and hit.node))
                local recovery = self.driveStrategy.recovery
                if recovery and recovery:recoverRejectedCorner(self, stage, hit) then return end
                self:requestWorkStartRealignment()
                return
            end
            if not self:applyEntrySelection(false) then
                self:requestWorkStartRealignment()
                return
            end
            self.cornerReadyAt = g_time + math.max(500, self.driveStrategy:getLoweringDurationMs())
        else
            self:generateCalculatedTurn()
        end
        self.state = self.states.TURNING
    elseif self.turnContext:isPathfinderTurn(2 * self.turningRadius, self.workWidth) then
        self:debug('Starting a pathfinder turn on headland')
        self:generatePathfinderTurn(true)
    elseif canTurnOnField then
        if self.settings.allowPathfinderTurns:getValue() then
            self:debug('Starting a pathfinder turn: plenty of room on field to turn and pathfinder turns are enabled')
            self:generatePathfinderTurn(false)
        else
            self:debug('Starting a calculated turn: plenty of room on field to turn and pathfinder turns are disabled')
            self:generateCalculatedTurn()
            self.state = self.states.TURNING
        end
    else
        if self.driveStrategy:isTurnOnFieldActive() then
            self:debug('Starting a calculated turn: not enough room on field to turn but turn on field is on, can not use pathfinder turn, even if it is enabled')
            self:generateCalculatedTurn()
            self.state = self.states.TURNING
        elseif not self.settings.allowPathfinderTurns:getValue() then
            self:debug('Starting a calculated turn: not enough room on field to turn but turn on field is off and pathfinder turns are disabled')
            self:generateCalculatedTurn()
            self.state = self.states.TURNING
        else
            self:debug('Starting a pathfinder turn: not enough room on field to turn, turn on field is off, and pathfinder turns are enabled')
            self:generatePathfinderTurn(false)
        end
    end
    if self.state == self.states.TURNING then
        if not self.turnCourse then
            self:requestWorkStartRealignment()
            return
        end
        self.ppc:setCourse(self.turnCourse)
        self.ppc:initialize(1)
    end
end

function CourseTurn:isForwardOnly()
    return self.turnCourse and self.turnCourse:isForwardOnly()
end

function CourseTurn:getCourse()
    return self.entryCorrection and self.entryCorrection.course or self.turnCourse
end

function CourseTurn:turn()

    local gx, gz, moveForwards, maxSpeed = AITurn.turn(self)

    self:changeDirectionWhenAligned()
    self:changeToFwdWhenWaypointReached()

    if TurnManeuver.hasTurnControl(self.turnCourse, self.turnCourse:getCurrentWaypointIx(),
            TurnManeuver.LOWER_IMPLEMENT_AT_TURN_END) then
        self.state = self.states.ENDING_TURN
        self:debug('About to end turn')
    end
    return gx, gz, moveForwards, maxSpeed
end

function CourseTurn:isReadyToResumeFieldwork()
    return true
end

---@return boolean true if it is ok the continue driving, false when the vehicle should stop
function CourseTurn:endTurn(dt)
    local entry = self.turnContext.smartEntry
    if entry and (self.driveStrategy.frozen or self.driveStrategy:isBeingHeld()) then
        entry.best, entry.braking, entry.rockingSince = nil, nil, nil
        return false
    end
    if entry and (not self.ppc:isReversing() or not CpVehicleSettings.isSmartLower(self.settings)) then
        self:requestWorkStartRealignment(not self.ppc:isReversing() and 'left reverse' or 'smart lower disabled')
        return false
    end
    if entry and self.ppc:isReversing() and not entry.stopped then
        local remaining = CpSmartTurnEntry.distance(self.vehicle, entry)
        local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
        local braking = speed * 0.25 + speed * speed / 5
        -- Progress here is a tractor displacement, not a PPC waypoint on
        -- the rear tracking extension and not the commanded speed.
        if not entry.best or remaining < entry.best - 0.03 then
            entry.best, entry.progressAt = remaining, g_time
        end
        self:traceEntry('reverse')
        if remaining > 0 and not self.entryLimit then
            local reverseLimit = self:getReverseSpeed()
            local approachSpeed = math.max(1, (math.sqrt(0.33 * 0.33 + 2.2 * remaining) - 0.33) * 3.6)
            self.driveStrategy:setMaxSpeed(math.min(reverseLimit, approachSpeed))
            -- Prefer the full entry while still advancing. A small positive
            -- residual after braking is only a cue to evaluate the pose.
            local close = remaining <= 0.2 and entry.shortening + remaining <= entry.maximum
            -- Finish an already requested brake instead of immediately
            -- giving the engine another 1 km/h command at near-zero speed.
            entry.braking = close and (entry.braking or (remaining <= braking and speed >= 0.2))
            local wait = close and 750 or 2500
            if not entry.braking and (remaining > CpSmartTurnEntry.obstacleMargin or g_time - entry.progressAt < wait) then
                return remaining > braking or speed < 0.2
            end
        end
        if not AIUtil.isStopped(self.vehicle) then return false end
        -- The motion guard owns its contact timer. Never bypass a moving
        -- obstruction or the delay used to classify a stationary obstacle.
        if self.driveStrategy.recovery.guard.blockedSince or CpSmartTurnEntry.movingContact(self.driveStrategy) then
            return false
        end
        if not self:tryRecoverSmartEntry(remaining <= 0 and 'target' or 'stalled') then
            self:requestWorkStartRealignment()
        end
        return false
    end
    if entry and entry.stopped then
        self:traceEntry('waiting for implements')
        local ok, reason = self:maintainEntryStop(entry)
        if not ok then
            self:requestWorkStartRealignment(reason)
            return false
        end
    end
    -- keep driving on the turn course until we need to lower our implements
    local dz, missedStart = self.workStartHandler:lowerImplementsAsNeeded(self:getLowerImplementNode(), self.ppc:isReversing())
    if missedStart then
        if entry and entry.stopped then
            self:traceEntry('lower rejected (' .. tostring(self.workStartHandler.lastMissReason or 'missed start') .. ')', true)
        end
        self:requestWorkStartRealignment(self.workStartHandler.lastMissReason)
        return false
    end
    if self.workStartHandler.waitForStop then return false end

    if self.workStartHandler:allLowered() and self:isReadyToResumeFieldwork() then
        if self.ppc:isReversing() then
            if not self.workStartHandler:readyAfterReverse() then return false end
            if entry then
                local ok, reason = self:maintainEntryStop(entry, true)
                if not ok then
                    self:requestWorkStartRealignment(reason)
                    return false
                end
            end
            self:debug('Turn ending in reverse')
            -- when ending a turn in reverse, don't drive the rest of the course, switch right back to fieldwork
            self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
            return false
        else
            -- implements already lowering, making sure we check if they are lowered, the faster we go, the earlier,
            -- for those people who set insanely high turn speeds...
            local implementCheckDistance = math.max(1, 0.1 * self.vehicle:getLastSpeed())
            if dz and dz > -implementCheckDistance then
                if self.driveStrategy:getCanContinueWork() then
                    self:debug("implements lowered, resume fieldwork")
                    self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
                else
                    self:debug('waiting for lower at dz=%.1f', dz)
                    -- we are almost at the start of the row but still not lowered everything,
                    -- hold.
                    return false
                end
            end
        end
    end
    return not (entry and entry.stopped)
end

function CourseTurn:onWaypointChange(ix)
    AITurn.onWaypointChange(self, ix)
    if self.turnCourse then
        -- A cusp is not a tight bend. Applying the previous arc's lateral
        -- correction here would move the trailer's straight backing line.
        if self.guardedHeadland or (self.forceTightTurnOffset and
                (self.turnCourse:isReverseAt(ix) or self.turnCourse:switchingDirectionAt(ix))) then
            -- The tool is raised and backed into place. Shifting this arc for
            -- cut-in would move it outside the area checked for obstacles.
            self.tightTurnOffset = 0
            self.turnCourse:setOffset(0, 0)
        elseif self.forceTightTurnOffset or (self.enableTightTurnOffset and self.turnCourse:getUseTightTurnOffset(ix)) then
            -- adjust the course a bit to the outside in a curve to keep a towed implement on the course
            self.tightTurnOffset = AIUtil.calculateTightTurnOffsetForTurnManeuver(self.vehicle, self.steeringLength,
                    self.turnCourse, self.turnCourse:getCurrentWaypointIx(), self.tightTurnOffset)
            self.turnCourse:setOffset(self.tightTurnOffset, 0)
        else
            -- reset offset to 0 if tight turn offset is not on
            self.tightTurnOffset = 0
            self.turnCourse:setOffset(0, 0)
        end
    end
end

--- When switching direction during a turn, especially when switching to reverse we want to make sure
--- that a towed implement is aligned with the reverse direction (already straight behind the tractor when
--- starting to reverse). Turn courses are generated with a very long alignment section to allow for this with
--- the changeDirectionWhenAligned property set, indicating that we don't have to travel along the path, we can
--- change direction as soon as the implement is aligned.
--- So check that here and force a direction change when possible.
function CourseTurn:changeDirectionWhenAligned()
    -- Do not discard the pull-ahead that made a tight entry possible.
    local entry = self.turnContext.smartEntry
    if entry and (entry.extension or entry.targetIx or entry.shortening > 0 or entry.plannedBlockedExcess) then return end
    if self.ppc:getLastPassedWaypointIx() and
            TurnManeuver.hasTurnControl(self.turnCourse, self.ppc:getLastPassedWaypointIx(),
                    TurnManeuver.CHANGE_DIRECTION_WHEN_ALIGNED) then
        local aligned = self.driveStrategy:areAllImplementsAligned(self.turnContext.turnEndWpNode.node)
        if self.steeringLength > 0 and self.turnContext:isHeadlandCorner() then
            aligned = aligned and self.workStartHandler:isAligned(self.turnContext.turnEndWpNode.node)
        end
        self:debug('aligned: %s', tostring(aligned))
        if aligned then
            -- find the next direction switch and continue course from there
            local nextDirectionChangeIx = self.turnCourse:getNextDirectionChangeFromIx(self.turnCourse:getCurrentWaypointIx())
            if nextDirectionChangeIx then
                self:debug('skipping to next direction change at %d', nextDirectionChangeIx + 1)
                if self.turnCourse:isReverseAt(nextDirectionChangeIx + 1) then
                    self.ppc:initializeForReversing(nextDirectionChangeIx + 1)
                else
                    self.ppc:initialize(nextDirectionChangeIx + 1)
                end
            end
        end
    end
end

--- Check if we reached a waypoint where we should change to forward. This is useful when backing up to reach a point
--- where we can start driving on an arc, for example in a headland corner of when backing up from the field edge
--- before we make a U turn
function CourseTurn:changeToFwdWhenWaypointReached()
    local changeWpIx = TurnManeuver.hasTurnControl(self.turnCourse, self.turnCourse:getCurrentWaypointIx(), TurnManeuver.CHANGE_TO_FWD_WHEN_REACHED)
    if changeWpIx and self.ppc:isReversing() then
        local _, _, dz = self.turnCourse:getWaypointLocalPosition(self.vehicle:getAIDirectionNode(), changeWpIx)
        -- is the change waypoint now in front of us?
        if dz > 0 then
            -- find the next direction switch and continue course from there
            local getNextFwdWaypointIx = self.turnCourse:getNextFwdWaypointIx(self.turnCourse:getCurrentWaypointIx())
            if getNextFwdWaypointIx then
                self:debug('skipping to next forward waypoint at %d (dz: %.1f)', getNextFwdWaypointIx, dz)
                self.ppc:initialize(getNextFwdWaypointIx)
            end
        end
    end
end

function CourseTurn:generateCalculatedTurn(compactPullAhead)
    local turnManeuver
    if self.turnContext:isHeadlandCorner() then
        self:debug('This is a headland turn')
        if self.settings.loopTurnsOnHeadland:getValue() or
                (self.reversingImplement and not AIUtil.canBackStraight(self.vehicle)) then
            -- do a 270° turn forward only
            turnManeuver = LoopTurnManeuver(self.vehicle, self.turnContext, self.vehicle:getAIDirectionNode(),
                    self.turningRadius, self.workWidth, self.steeringLength)
            self.enableTightTurnOffset = true
        else
            turnManeuver = HeadlandCornerTurnManeuver(self.vehicle, self.turnContext, self.vehicle:getAIDirectionNode(),
                    self.turningRadius, self.workWidth, self.reversingImplement, self.steeringLength, compactPullAhead)
            self.entryManeuver = turnManeuver
            -- adjust turn course for tight turns only for headland corners by default
            self.forceTightTurnOffset = self.steeringLength > 0
        end
    else
        local distanceToFieldEdge = self.turnContext:getDistanceToFieldEdge(self.vehicle:getAIDirectionNode())
        local turnOnField = self.driveStrategy:isTurnOnFieldActive()
        -- if don't have to turn on field then pretend we have a lot of space
        distanceToFieldEdge = turnOnField and distanceToFieldEdge or math.huge
        self:debug('This is NOT a headland turn, turnOnField=%s distanceToFieldEdge=%.1f', turnOnField, distanceToFieldEdge)
        if distanceToFieldEdge > self.workWidth or self.steeringLength > 0 then
            -- if there's plenty of space or it is a towed implement, stick with Dubins, that's easier
            -- TODO: the generated Dubins turn may not fit on the field and we we'll move it back, forcing the
            -- vehicle to reverse at the start and at the end of the turn. This will be very slow, and if the
            -- vehicle is able to reverse, a Reeds-Shepp would be lot faster
            turnManeuver = DubinsTurnManeuver(self.vehicle, self.turnContext, self.vehicle:getAIDirectionNode(),
                    self.turningRadius, self.workWidth, self.steeringLength, distanceToFieldEdge)
        else
            turnManeuver = ReedsSheppTurnManeuver(self.vehicle, self.turnContext, self.vehicle:getAIDirectionNode(),
                    self.turningRadius, self.workWidth, self.steeringLength, distanceToFieldEdge)
        end
        -- only use tight turn offset if we are towing something
        if self.steeringLength > 0 then
            self:debug('Enabling tight turn offset')
            self.enableTightTurnOffset = true
        end
    end
    self.turnCourse = turnManeuver:getCourse()
    return turnManeuver.tractorLegs
end

function CourseTurn:generatePathfinderTurn(useHeadland)
    self.pathfindingStartedAt = g_currentMission.time
    local result
    local turnEndNode, goalOffset = self.turnContext:getTurnEndNodeAndOffsets(self.steeringLength)
    local _, backMarkerDistance = self.driveStrategy:getFrontAndBackMarkers()
    self:debug('Pathfinder turn (useHeadland: %s): generate turn with hybrid A*, goal offset %.1f', useHeadland, goalOffset)
    self.driveStrategy.pathfinder, result = PathfinderUtil.findPathForTurn(self.vehicle, 0, turnEndNode, goalOffset,
            self.turningRadius, self.driveStrategy:getAllowReversePathfinding(),
            useHeadland and self.fieldWorkCourse or nil,
            self.driveStrategy:getWorkWidth(), backMarkerDistance,
            self.driveStrategy:isTurnOnFieldActive(), self.turnContext:getBoundaryId())
    if result.done then
        return self:onPathfindingDone(result.path)
    else
        self.state = self.states.WAITING_FOR_PATHFINDER
        self.driveStrategy:setPathfindingDoneCallback(self, self.onPathfindingDone)
    end
end

function CourseTurn:onPathfindingDone(path)
    if path and #path > 2 then
        self:debug('Pathfinding finished with %d waypoints (%d ms)', #path, g_currentMission.time - (self.pathfindingStartedAt or 0))
        self.turnCourse = Course(self.vehicle, CpMathUtil.pointsToGameInPlace(path), true)
        -- make sure we use tight turn offset towards the end of the course so a towed implement is aligned with the new row
        self.turnCourse:setUseTightTurnOffsetForLastWaypoints(15)
        local endingTurnLength = self.turnContext:appendEndingTurnCourse(self.turnCourse, nil)
        self.turnCourse:setUseTightTurnOffsetForLastWaypoints(endingTurnLength)
        local x = AIUtil.getDirectionNodeToReverserNodeOffset(self.vehicle)
        self:debug('Extending course at direction switch for reversing to %.1f m (or at least 1m)', -x)
        self.turnCourse:adjustForReversing(math.max(1, -x))
        TurnManeuver.setLowerImplements(self.turnCourse, endingTurnLength, true)
    else
        self:debug('No path found in %d ms, falling back to normal turn course generator', g_currentMission.time - (self.pathfindingStartedAt or 0))
        self:generateCalculatedTurn()
        if not self.turnCourse then
            self:requestWorkStartRealignment()
            return
        end
    end
    self.ppc:setCourse(self.turnCourse)
    self.ppc:initialize(1)
    self.state = self.states.TURNING
end

function CourseTurn:drawDebug()
    if self.turnCourse and self.turnCourse:isTemporary() and CpDebug:isChannelActive(CpDebug.DBG_TURN, self.vehicle) then
        self.turnCourse:draw()
    end
end

--[[
  Headland turn for combines:
  1. drive forward to the field edge or the headland path edge
  2. start turning forward
  3. reverse straight and then align with the direction after the
     corner while reversing
  4. forward to the turn start to continue on headland
]]
---@class CombineHeadlandTurn : CourseTurn
CombineHeadlandTurn = CpObject(CourseTurn)

function CombineHeadlandTurn:init(vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse,
                                  workWidth, name)
    CourseTurn.init(self, vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse,
            workWidth, name or 'CombineHeadlandTurn')
end

function CombineHeadlandTurn:startTurn()
    self:debug('Starting a combine headland turn')
    self.turnCourse = ReedsSheppHeadlandTurnManeuver(self.vehicle, self.turnContext,
            self.vehicle:getAIDirectionNode(), self.turningRadius):getCourse()
    self.state = self.states.TURNING
    self.ppc:setCourse(self.turnCourse)
    self.ppc:initialize(1)
end

--- A turn maneuver to recover when the vehicle is blocked by an object (tree, fence, etc) during the turn
--- This should only be initiated when the state is TURNING, so after the row is finished and before starting
--- the new row.
--- The recovery turn will back up the vehicle a bit and then attempt to find a path to the work start node
--- of the turn context, just as a pathfinder turn would do.
---@class RecoveryTurn : CourseTurn
RecoveryTurn = CpObject(CourseTurn)
---@param reverseDistance number|nil distance to back up before retrying pathfinding, default 10 m
---@param retryCount number|nil this attempt's retry count, that is how many times so far have this turn tried to
--- recover? First call should be 0 (default)
function RecoveryTurn:init(vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse, workWidth,
                           reverseDistance, retryCount, name)
    CourseTurn.init(self, vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse, workWidth, name or 'RecoveryTurn')
    -- we could also just unregister, but this way we'll have a log entry in case the recovery is
    -- blocked too, indicating that we give up.
    self.proximityController:registerBlockingObjectListener(self, RecoveryTurn.onBlocked)
    self.retryCount = retryCount or 0
    if self.driveStrategy:getAllowReversePathfinding() then
        self:debug('Starting a pathfinder turn to recover after being blocked without reversing first')
        self:generatePathfinderTurn(false)
    else
        reverseDistance = reverseDistance or 10
        self:debug('reverse pathfinding not allowed, reversing before pathfinding, retry count %d, reverse distance %.1f',
                self.retryCount, reverseDistance)
        self.state = self.states.REVERSING_AFTER_BLOCKED
        self.turnCourse = Course.createStraightReverseCourse(self.vehicle, reverseDistance)
        self.ppc:setCourse(self.turnCourse)
        self.ppc:initialize(1)
    end
end

function RecoveryTurn:turn()
    if self.state == self.states.REVERSING_AFTER_BLOCKED then
        return AITurn.turn(self)
    else
        return CourseTurn.turn(self)
    end
end

function RecoveryTurn:onWaypointPassed(ix, course)
    AITurn.onWaypointPassed(self, ix, course)
    if self.turnCourse and self.turnCourse:isLastWaypointIx(ix) then
        if self.state == self.states.REVERSING_AFTER_BLOCKED then
            self:debug('Starting a pathfinder turn to recover after being blocked')
            self:generatePathfinderTurn(false)
        end
    end
end

function RecoveryTurn:onBlocked()
    if self.retryCount < 1 then
        self:debug('Recovering from blocked turn unsuccessful after %d tries, trying again.', self.retryCount + 1)
        -- back up a bit more and see if that works
        self:startRecoveryTurn(0.5 * self.turningRadius, self.retryCount + 1)
    else
        self:debug('Recovering from blocked turn unsuccessful, giving up after %d tries.', self.retryCount + 1)
        self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
    end
end

--[[
  Headland turn for combines on the outermost headland:
  1. drive forward to the field edge or the headland path edge
  2. start turning forward
  3. reverse straight and then align with the direction after the
     corner while reversing
  4. forward to the turn start to continue on headland
]]
---@class CombinePocketHeadlandTurn : CourseTurn
CombinePocketHeadlandTurn = CpObject(CourseTurn)

---@param driveStrategy AIDriveStrategyCombineCourse
---@param turnContext TurnContext
function CombinePocketHeadlandTurn:init(vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse, workWidth)
    CourseTurn.init(self, vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse,
            workWidth, 'CombinePocketHeadlandTurn')
    -- The header cuts into the next pass while the combine is still turning.
    self.workStartHandler.requireAlignment = false
end

--- Create a pocket in the next row at the corner to stay on the field during the turn maneuver.
---@param turnContext TurnContext
function CombinePocketHeadlandTurn:generatePocketHeadlandTurn(turnContext)
    local cornerWaypoints = {}
    -- this is how far we have to cut into the next headland (the position where the header will be after the turn)
    local offset = math.min(self.turningRadius + turnContext.frontMarkerDistance, self.workWidth)
    local corner = turnContext:createCorner(self.vehicle, self.turningRadius)
    local d = -self.workWidth / 2 + turnContext.frontMarkerDistance
    local reverseDistance = 2 * offset
    local wp
    if reverseDistance / 2 > d + 2 then
        -- drive forward only if we aren't there yet
        wp = corner:getPointAtDistanceFromCornerStart(d + 2)
        table.insert(cornerWaypoints, wp)
        -- drive forward up to the field edge
        wp = corner:getPointAtDistanceFromCornerStart(d)
        table.insert(cornerWaypoints, wp)
    end
    -- drive back to prepare for making a pocket
    wp = corner:getPointAtDistanceFromCornerStart(reverseDistance / 2)
    wp.rev = true
    table.insert(cornerWaypoints, wp)
    wp = corner:getPointAtDistanceFromCornerStart(reverseDistance)
    wp.rev = true
    table.insert(cornerWaypoints, wp)
    -- now make a pocket in the inner headland to make room to turn
    wp = corner:getPointAtDistanceFromCornerStart(reverseDistance * 0.75, -offset * 0.6)
    table.insert(cornerWaypoints, wp)
    wp = corner:getPointAtDistanceFromCornerStart(reverseDistance * 0.5, -offset * 0.7)
    if not CpFieldUtil.isOnField(wp.x, wp.z) then
        self:debug('No field where the pocket would be, this seems to be a 270 corner')
        corner:delete()
        return nil
    end
    table.insert(cornerWaypoints, wp)
    -- drive forward to the field edge on the inner headland
    wp = corner:getPointAtDistanceFromCornerStart(d, -offset * 0.7)
    table.insert(cornerWaypoints, wp)
    wp = corner:getPointAtDistanceFromCornerStart(reverseDistance / 1.5)
    wp.rev = true
    table.insert(cornerWaypoints, wp)
    wp = corner:getPointAtDistanceFromCornerEnd(self.turningRadius / 3, self.turningRadius / 2)
    table.insert(cornerWaypoints, wp)
    wp = corner:getPointAtDistanceFromCornerEnd(self.turningRadius, self.turningRadius / 4)
    table.insert(cornerWaypoints, wp)
    corner:delete()
    return Course(self.vehicle, cornerWaypoints, true), turnContext.turnEndWpIx
end

function CombinePocketHeadlandTurn:startTurn()
    self.turnCourse = self:generatePocketHeadlandTurn(self.turnContext)
    if not self.turnCourse then
        self:debug('Could not create pocket course, falling back to normal headland corner')
        self:generateCalculatedTurn()
    end
    self.ppc:setCourse(self.turnCourse)
    self.ppc:initialize(1)
    self.state = self.states.TURNING
end

--- When making a pocket we need to lower the header whenever driving forward
function CombinePocketHeadlandTurn:turn(dt)
    local gx, gy, moveForwards, maxSpeed = AITurn.turn(self)
    if self.ppc:isReversing() then
        self.driveStrategy:raiseImplements()
        self.implementsLowered = nil
    elseif not self.implementsLowered then
        self.driveStrategy:lowerImplements()
        self.implementsLowered = true
    end
    return gx, gy, moveForwards, maxSpeed
end

--- No turn ending phase here, we just have one course for the entire turn and when it ends, we are done
function CombinePocketHeadlandTurn:onWaypointPassed(ix, course)
    if ix == course:getNumberOfWaypoints() then
        self:debug('onWaypointPassed %d', ix)
        self:debug('Last waypoint reached, resuming fieldwork')
        self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
    end
end

--- A turn type which isn't really a turn, we only use this to finish a row (drive straight until the implement
--- reaches the end of the row, don't drive towards the next waypoint until then) and then call the
--- user supplied callback.
---@class FinishRowOnly : AITurn
FinishRowOnly = CpObject(AITurn)

function FinishRowOnly:init(vehicle, driveStrategy, ppc, proximityController, turnContext)
    AITurn.init(self, vehicle, driveStrategy, ppc, proximityController, turnContext, 0, 'FinishRow')
end

-- don't perform the actual turn, just give back control to the strategy
function FinishRowOnly:startTurn()
    self:debug('Row finished, ending turn')
    self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
end

--- A turn which really isn't a turn just a course to start a field work row using the supplied course and
--- making sure we start working at the start point defined by the turn context with all implements lowered in time.
--- This does not actually drive the course like the other AITurn derivates to keep full control in the strategy
--- (like not registering its own onWaypoint* callbacks). It only provides a getDriveData() for limiting
--- the speed, and probably should not even be a turn.
---@class StartRowOnly: CourseTurn
StartRowOnly = CpObject(CourseTurn)
---@param turnContext RowStartOrFinishContext a turn context holding all data about the work start location and
--- the implement configuration
---@param startRowCourse Course course leading to the first waypoint of the row to start
function StartRowOnly:init(vehicle, driveStrategy, ppc, turnContext, startRowCourse)
    -- not yet reached a TurnManeuver.LOWER_IMPLEMENT_AT_TURN_END marker
    self:addState('DRIVING_TO_ROW')
    -- close to the work start point, ready to lower at the right moment
    self:addState('APPROACHING_ROW')
    -- implements are now lowering, maneuver ends when they are completely lowered
    self:addState('IMPLEMENTS_LOWERING')
    self.vehicle = vehicle
    self.workStartHandler = WorkStartHandler(vehicle, driveStrategy, turnContext)
    self.settings = vehicle:getCpSettings()
    self.turningRadius = AIUtil.getTurningRadius(self.vehicle)
    ---@type PurePursuitController
    self.ppc = ppc
    ---@type AIDriveStrategyFieldWorkCourse
    self.driveStrategy = driveStrategy
    ---@type TurnContext
    self.turnContext = turnContext
    self.name = 'StartRowOnly'

    self.turnCourse = startRowCourse

    self.forceTightTurnOffset = false
    local _, steeringLength = AIUtil.getSteeringParameters(self.vehicle)
    self.enableTightTurnOffset = steeringLength > 0
    -- TODO: do we need tight turn offset here?
    self.turnCourse:setUseTightTurnOffsetForLastWaypoints(15)
    -- add a turn ending section into the row to make sure the implements are lowered correctly
    local endingTurnLength = self.turnContext:appendEndingTurnCourse(self.turnCourse, 3, true)
    self.turnCourse:setUseTightTurnOffsetForLastWaypoints(endingTurnLength)
    TurnManeuver.setLowerImplements(self.turnCourse, endingTurnLength, true)
    self.turnCourse:adjustForReversing(2)
    self.state = self.states.DRIVING_TO_ROW
end

function StartRowOnly:getCourse()
    return self.turnCourse
end

--- Implements the usual getDriveData() interface, only ever sets the maximum speed though
function StartRowOnly:getDriveData()
    if self.workStartHandler.reverseLoweredAt then
        if self.workStartHandler:readyAfterReverse() then
            self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
        end
        return nil, nil, nil, 0
    end
    if self.state == self.states.DRIVING_TO_ROW then
        if TurnManeuver.hasTurnControl(self.turnCourse, self.turnCourse:getCurrentWaypointIx(),
                TurnManeuver.LOWER_IMPLEMENT_AT_TURN_END) then
            self.state = self.states.APPROACHING_ROW
            self:debug('Approaching row')
        end
    elseif self.state == self.states.APPROACHING_ROW then
        local _, missedStart = self.workStartHandler:lowerImplementsAsNeeded(self:getLowerImplementNode(), self.ppc:isReversing())
        if self.workStartHandler.waitForStop or self.workStartHandler.reverseLoweredAt then
            return nil, nil, nil, 0
        end
        if missedStart then
            self:requestWorkStartRealignment(self.workStartHandler.lastMissReason)
            return nil, nil, nil, 0
        end
        if self.workStartHandler:allLowered() then
            -- have not started lowering implements yet
            self:debug('All implements lowering')
            self.state = self.states.IMPLEMENTS_LOWERING
            if self.ppc:isReversing() then
                -- when ending a turn in reverse, don't drive the rest of the course, switch right back to fieldwork
                self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
            end
        end
        return nil, nil, nil, self:getForwardSpeed()
    elseif self.state == self.states.IMPLEMENTS_LOWERING then
        local dz, missedStart = self.workStartHandler:lowerImplementsAsNeeded(self:getLowerImplementNode(), self.ppc:isReversing())
        if missedStart then
            self:requestWorkStartRealignment(self.workStartHandler.lastMissReason)
            return nil, nil, nil, 0
        end
        -- implements already lowering, making sure we check if they are lowered, the faster we go, the earlier,
        -- for those people who set insanely high turn speeds...
        local implementCheckDistance = math.max(1, 0.1 * self.vehicle:getLastSpeed())
        if dz and dz > -implementCheckDistance then
            if self.driveStrategy:getCanContinueWork() then
                self:debug("implements lowered, resume fieldwork")
                self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
            else
                self:debug('waiting for lower at dz=%.1f', dz)
                -- we are almost at the start of the row but still not lowered everything, hold.
                return nil, nil, nil, 0
            end
        end
        return nil, nil, nil, self:getForwardSpeed()
    end
    return nil, nil, nil, nil
end

function StartRowOnly:onLastWaypoint()
    self:debug('Last waypoint reached before all implements are lowered, resuming fieldwork')
    self:resumeFieldworkAfterTurn(self.turnContext.turnEndWpIx)
end

--- A turn for working between vine rows.
---@class VineTurn : CourseTurn
VineTurn = CpObject(CourseTurn)
function VineTurn:init(vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse, workWidth)
    CourseTurn.init(self, vehicle, driveStrategy, ppc, proximityController, turnContext, fieldWorkCourse, workWidth, 'VineTurn')
end

function VineTurn:startTurn()
    local turnManeuver = VineTurnManeuver(self.vehicle, self.turnContext, self.vehicle:getAIDirectionNode(),
            self.turningRadius, self.workWidth, self.ppc:getLookaheadDistance())
    self.turnCourse = turnManeuver:getCourse()
    self.ppc:setCourse(self.turnCourse)
    self.ppc:initialize(1)
    self.state = self.states.TURNING
end

function VineTurn:isReadyToResumeFieldwork()
    local directionNode = self.vehicle:getAIDirectionNode()
    local rowStartNode = self.turnContext.turnEndWpNode.node
    local lateralError, _, distanceIntoRow = localToLocal(directionNode, rowStartNode, 0, 0, 0)
    local intakeOffset = math.max(0, self.turnContext.frontMarkerDistance)
    local intakeError = localToLocal(directionNode, rowStartNode, 0, 0, intakeOffset)
    -- Keep the straight approach active until the steering reference reaches the row.
    -- Check both the reference and the intake against the row axis.
    return distanceIntoRow >= 0 and math.abs(lateralError) <= 0.25 and math.abs(intakeError) <= 0.25
            and self.turnContext:isDirectionCloseToEndDirection(directionNode, 5)
end

function VineTurn:onWaypointPassed(ix, course)
    if course == self.turnCourse and ix == course:getNumberOfWaypoints() and not self:isReadyToResumeFieldwork() then
        self:debug('End of turn reached before a centered row entry, stopping fieldwork')
        self.vehicle:stopCurrentAIJob(AIMessageCpError.new())
        return
    end
    AITurn.onWaypointPassed(self, ix, course)
end
