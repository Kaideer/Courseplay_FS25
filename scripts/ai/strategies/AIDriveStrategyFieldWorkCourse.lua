--[[
This file is part of Courseplay (https://github.com/Courseplay/Courseplay_FS25)
Copyright (C) 2021 Peter Vaiko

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

Drive strategy for driving a field work course

]]--

---@class AIDriveStrategyFieldWorkCourse : AIDriveStrategyCourse
AIDriveStrategyFieldWorkCourse = CpObject(AIDriveStrategyCourse)

AIDriveStrategyFieldWorkCourse.myStates = {
    WORKING = {},
    PREPARING = {},
    WAITING_FOR_LOWER = {},
    WAITING_FOR_LOWER_DELAYED = {},
    WAITING_FOR_STOP = {},
    WAITING_FOR_WEATHER = {},
    TURNING = { showTurnContextDebug = true },
    TEMPORARY = {},
    RETURNING_TO_START = {},
    DRIVING_TO_WORK_START_WAYPOINT = { showTurnContextDebug = true },
    STOPPING_TO_REALIGN = {},
    REVERSING_TO_REALIGN = {},
    RECOVERY_HOLD = {},
    RECOVERY_BACKING = {},
    MAKEUP = {},
    DEMAND_CHECK = {},
    DEMAND_ADVANCE = {},
}

AIDriveStrategyFieldWorkCourse.normalFillLevelFullPercentage = 99.5
local maxAlignmentAttempts = 2

function AIDriveStrategyFieldWorkCourse:init(task, job)
    AIDriveStrategyCourse.init(self, task, job)
    AIDriveStrategyCourse.initStates(self, AIDriveStrategyFieldWorkCourse.myStates)
    self.state = self.states.INITIAL
    -- cache for the nodes created by TurnContext
    self.turnNodes = {}
    -- course offsets dynamically set by the AI and added to all tool and other offsets
    self.aiOffsetX, self.aiOffsetZ = 0, 0
    self.debugChannel = CpDebug.DBG_FIELDWORK
    self.waitingForPrepare = CpTemporaryObject(false)
    self.alignmentAttempts = 0
end

function AIDriveStrategyFieldWorkCourse:delete()
    if self.fieldArcs then self.fieldArcs:clear() end
    if self.demand then self.demand:delete() end
    if self.recovery then
        local r = self.recovery.rejoin
        self.unconfirmedEntryIx = r and r.pending and (r.from or r.origin) or nil
        self.recovery:delete()
    end
    AIDriveStrategyCourse.delete(self)
    self:raiseImplements()
    TurnContext.deleteNodes(self.turnNodes)
    self:rememberWaypointToContinueFieldWork()
end

--- Start a fieldwork course. We expect that something else dropped us off close enough to startIx so
--- the most we need is an alignment course to lower the implements
function AIDriveStrategyFieldWorkCourse:start(course, startIx, jobParameters)
    self:showAllInfo('Starting field work at waypoint %d', startIx)
    self:updateFieldworkOffset(course)
    self.fieldWorkCourse = course
    self.fieldWorkCourse:setCurrentWaypointIx(startIx)
    self.remainingTime = CpRemainingTime(self.vehicle, course, startIx)
    -- remember at which waypoint we started, especially for the convoy
    self.startWaypointIx = startIx
    self.vehiclesInConvoy = {}
    -- Special harvesters, vines and convoys have their own work/traffic
    -- protocols. Never commandeer their unloading, pocket or shared courses.
    if course:getMultiTools() == 1 and not self:is_a(AIDriveStrategyVineFieldWorkCourse) and
            not self:is_a(AIDriveStrategyCombineCourse) and self.workWidth > 0 then
        self.recovery = CpFieldWorkRecovery(self)
    end
    if not CpDemandSession.validate(self.vehicle, course) or (course.cpDemandScope and not self.recovery) then
        self.invalidScope = true
        self.state = self.states.DEMAND_CHECK
        self:startCourse(course, startIx)
        return
    end
    if self.recovery then
        local ok, reader = pcall(CpDemandSession.readerForWork, self.vehicle, course)
        if ok and reader then
            self.demand = CpDemandWork(self, reader)
        elseif course.cpDemandScope then
            self.invalidScope = true
            self.state = self.states.DEMAND_CHECK
            self:startCourse(course, startIx)
            return
        end
        self.fieldArcs = CpFieldArcController(self)
    end

    if course.cpIndependentOnly then
        -- The two points only locate the field. Do not drive or lower on
        -- them. Redeploy, recheck the target grid, then select a safe pass.
        self:startCourse(course,1)
        self.job:setStartFieldWorkCourse(nil,nil)
        self.demand:review(false)
        return
    end

    local distance = course:getDistanceBetweenVehicleAndWaypoint(self.vehicle, startIx)

    ---@type CpAIJobFieldWork
    local job = self.vehicle:getJob()
    local alignmentCourse, alignmentCourseStartIx = job:getStartFieldWorkCourse()

    if alignmentCourse then
        -- there is an alignment course already created by the AIDriveStrategyDriveToFieldWorkStart,
        -- and we are supposed to continue on that one
        self:debug('Continuing the alignment course at %d to start work.', alignmentCourseStartIx)
        -- make sure the alignment course is used only once
        job:setStartFieldWorkCourse(nil, nil)
        self.course = course
        self:startAlignmentTurn(course, startIx, alignmentCourse, alignmentCourseStartIx)
    elseif distance > 2 * self.turningRadius then
        self:debug('Start waypoint is far (%.1f m), use alignment course to get there.', distance)
        self.course = course
        self:startAlignmentTurn(course, startIx)
    else
        self:debug('Near waypoint %d, check alignment after preparing the tools', startIx)
        self:startCourse(course, startIx)
        self.state = self.states.INITIAL
    end
    --- Store a reference to the original generated course
    self.originalGeneratedFieldWorkCourse = self.vehicle:getFieldWorkCourse()
end

--- Make sure all implements are in the working state
function AIDriveStrategyFieldWorkCourse:prepareForFieldWork()
    if self.aiWorkStart then
        -- Alignment setup can reach here before the start event was processed.
        return
    end
    self.vehicle:raiseAIEvent('onAIFieldWorkerPrepareForWork', 'onAIImplementPrepareForWork')
end

--- Event raised when the driver has finished.
function AIDriveStrategyFieldWorkCourse:onFinished(hasFinished)
    AIDriveStrategyCourse.onFinished(self, hasFinished)
    self.remainingTime:reset()
end

function AIDriveStrategyFieldWorkCourse:update(dt)
    if self.demand then self.demand:update() end
    if self.recovery then self.recovery:observe() end
    if self.fieldArcs then self.fieldArcs:update(dt) end
    AIDriveStrategyCourse.update(self, dt)
    if CpDebug:isChannelActive(CpDebug.DBG_TURN, self.vehicle) then
        if self.state == self.states.TURNING then
            if self.aiTurn then
                self.aiTurn:drawDebug()
            end
        end
        if self.state.properties.showTurnContextDebug then
            if self.turnContext then
                self.turnContext:drawDebug()
            end
        end
        -- TODO_22 check user setting
        if self.course:isTemporary() then
            self.course:draw()
        elseif self.ppc:getCourse():isTemporary() then
            self.ppc:getCourse():draw()
        end
    end
    if CpDebug:isChannelActive(CpDebug.DBG_PATHFINDER, self.vehicle) then
        if self.pathfinder then
            PathfinderUtil.showNodes(self.pathfinder)
        end
    end
    if self.fieldWorkerProximityController then
        self.fieldWorkerProximityController:draw()
    end
    self:updateImplementControllers(dt)
    self.remainingTime:update(dt)
end

--- This is the interface to the Giant's AIFieldWorker specialization, telling it the direction and speed
function AIDriveStrategyFieldWorkCourse:getDriveData(dt, vX, vY, vZ)
    if self.fieldArcs and self.fieldArcs.failure then
        local x, _, z = self.ppc:getGoalPointPosition()
        self:setMaxSpeed(0)
        self:raiseImplements()
        local message = self.fieldArcs.failure.new()
        message.reasonKey = self.fieldArcs.reasonKey
        self.vehicle:stopCurrentAIJob(message)
        return x, z, true, 0, 100
    end
    if self.invalidScope or self.state == self.states.DEMAND_CHECK then
        local x, _, z = self.ppc:getGoalPointPosition()
        self:setMaxSpeed(0)
        if self.invalidScope then
            self.vehicle:stopCurrentAIJob(AIMessageCpDemandChanged.new())
        elseif not self.frozen and not self:isBeingHeld() then
            self.demand:stepCheck()
        end
        return x, z, true, 0, 100
    end
    if not self:updateAIWorkStart() then
        return self:getAIWorkStartDriveData()
    end
    if self:workStartTimedOut() then
        local x, _, z = self.ppc:getGoalPointPosition()
        self:stopForFailedAlignment('No progress during work start')
        return x, z, true, 0, 100
    end
    -- Approach paths already target the offset tractor line. Do not apply the
    -- tool offset twice, or keep an incoming bend's offset on a straight leg.
    if self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT then
        self.course:setOffset(self.tightTurnOffset or 0, 0)
    elseif self.state ~= self.states.DEMAND_ADVANCE and self.state ~= self.states.REVERSING_TO_REALIGN and self.state ~= self.states.RECOVERY_HOLD and
            self.state ~= self.states.RECOVERY_BACKING and not (self.recovery and self.recovery.plan) and
            self.state ~= self.states.STOPPING_TO_REALIGN and self.state ~= self.states.WAITING_FOR_PATHFINDER then
        self:updateFieldworkOffset(self.course)
    end
    self:updateLowFrequencyImplementControllers()
    Markers.refreshMarkerNodes(self.vehicle, self.measuredBackDistance)

    if self.state == self.states.RECOVERY_HOLD then
        local x, _, z = self.ppc:getGoalPointPosition()
        self:setMaxSpeed(0)
        if not self.frozen and not self:isBeingHeld() and AIUtil.isStopped(self.vehicle) and
                g_time >= self.recovery.readyAt then
            self.recovery:continueAfterStop()
        end
        return x, z, true, 0, 100
    elseif self.state == self.states.STOPPING_TO_REALIGN then
        local x, _, z = self.ppc:getGoalPointPosition()
        local forward = not self.ppc:isReversing()
        self:setMaxSpeed(0)
        if not self.frozen and not self:isBeingHeld() and AIUtil.isStopped(self.vehicle) and
                g_time >= self.alignmentReadyAt then
            self:planWorkStartApproach()
        end
        -- Planning may have stopped the AI or replaced the course.
        return x, z, forward, 0, 100
    end
    local moveForwards = not self.ppc:isReversing()
    local gx, gz

    ----------------------------------------------------------------
    if not moveForwards then
        local maxSpeed
        gx, gz, maxSpeed = self:getReverseDriveData()
        self:setMaxSpeed(maxSpeed)
    else
        gx, _, gz = self.ppc:getGoalPointPosition()
    end
    ----------------------------------------------------------------
    if self.state == self.states.INITIAL then
        -- We need a separate phase for preparing to make sure that the
        --   * onAIFieldWorkerStart,
        --   * onAIFieldWorkerPrepareForWork,
        --   * onAIImplementStartLine
        -- events are generated one by one, one in each update loop so that at the end of the loop,
        -- AIFieldWorker:updateAIFieldWorker() triggers a onAIFieldWorkerActive event.
        -- This makes sure that all implements are lowered and started correctly in multiplayer as well.
        self:setMaxSpeed(0)
        if not self.aiWorkStartPrepared then
            self:prepareForFieldWork()
        end
        self.state = self.states.PREPARING
    elseif self.state == self.states.PREPARING then
        self:setMaxSpeed(0)
        self:beginWorkAtWaypoint(self.startWaypointIx)
    elseif self.state == self.states.DEMAND_ADVANCE then
        self.demand:advanceRaised()
    elseif self.state == self.states.RECOVERY_BACKING then
        local node = self.ppc:getReverserNode(true) or self.vehicle:getAIDirectionNode()
        if moveForwards or not CpMathUtil.isSameDirection(node, self.vehicle:getAIDirectionNode(), 12) then
            self.recovery:endBacking(true)
        else
            local revSpeed = self.settings.reverseSpeed:getValue()
            local rem = self.course and self.course.getDistanceToLastWaypoint and
                    self.course:getDistanceToLastWaypoint(self.ppc:getCurrentWaypointIx())
            if type(rem) == 'number' and rem >= 0 and rem < math.huge then
                revSpeed = math.min(revSpeed, math.max(1, (math.sqrt(0.33 * 0.33 + 2.2 * rem) - 0.33) * 3.6))
            end
            self:setMaxSpeed(revSpeed)
        end
    elseif self.state == self.states.REVERSING_TO_REALIGN then
        local node = self.ppc:getReverserNode(true)
        if not node or not CpMathUtil.isSameDirection(node, self.vehicle:getAIDirectionNode(), 15) then
            self:debug('Stopping alignment reverse, trailer no longer straight')
            self.state = self.states.STOPPING_TO_REALIGN
            self:setMaxSpeed(0)
        else
            local revSpeed = self.settings.reverseSpeed:getValue()
            local rem = self.course and self.course.getDistanceToLastWaypoint and
                    self.course:getDistanceToLastWaypoint(self.ppc:getCurrentWaypointIx())
            if type(rem) == 'number' and rem >= 0 and rem < math.huge then
                revSpeed = math.min(revSpeed, math.max(1, (math.sqrt(0.33 * 0.33 + 2.2 * rem) - 0.33) * 3.6))
            end
            self:setMaxSpeed(revSpeed)
        end
    elseif self.state == self.states.WAITING_FOR_LOWER then
        self:setMaxSpeed(0)
        if self:getCanContinueWork() then
            -- Braking while lowering can move a long rig off the target after
            -- the first alignment check. Do not enter WORKING on that pose.
            -- An already-verified stopped-lowered reverse entry carries settled=true
            -- so small hydraulic-drop ground settle does not cancel a completed lower.
            local entry = self.pendingWorkEntry
            if entry then
                local errors = {}
                if not WorkStartHandler.isAlignedForWork(self.vehicle, entry.node, entry.offset, errors, entry.settled) then
                    self:debug('Work start alignment lost in WAITING_FOR_LOWER at %d (tractor %.2f deg/%.3f m, tool %.2f deg/%.3f m, settled %s)',
                            entry.ix, errors.yaw or 0, errors.x or 0, errors.toolYaw or 0, errors.toolX or 0, tostring(entry.settled == true))
                    self:requestWorkStartRealignment(self.fieldWorkCourse, entry.ix, entry.context)
                    return gx, gz, moveForwards, 0, 100
                end
            end
            local passedAfterEntry
            if self.recovery and self.recovery.rejoin then
                local r = self.recovery.rejoin
                -- An accepted route or a lowering request is not yet a
                -- handoff. Commit only after the final alignment check.
                local ix = entry and entry.ix or self.turnContext and self.turnContext.turnEndWpIx
                if r.pending and r.ix ~= ix then
                    self.recovery:stop('Unconfirmed replacement entry')
                    return gx, gz, moveForwards, 0, 100
                end
                if ix then self.recovery:commitEntry(ix) end
                passedAfterEntry = r.deferredPassed
            end
            if entry and entry.blockedGap and self.recovery and self.recovery.coverage and
                    self.recovery.coverage.commitBlockedStart then
                self.recovery.coverage:commitBlockedStart(entry.blockedGap)
            end
            self.pendingWorkEntry = nil
            self:debug('all tools ready, start working')
            self.alignmentAttempts = 0
            self.state = self.recovery and self.recovery.plan and self.states.MAKEUP or self.states.WORKING
            if self.recovery then self.recovery.rejoin = nil end
            if passedAfterEntry then
                if self.demand then self.demand:passed(passedAfterEntry) end
                if self.fieldWorkCourse:isLastWaypointIx(passedAfterEntry) then
                    self:onLastWaypointPassed()
                    return gx, gz, moveForwards, 0, 100
                end
            end
            if self.initialTurnIx then
                local ix = self.initialTurnIx
                self.initialTurnIx = nil
                if self.course:shouldUsePathfinderToNextWaypoint(ix) then
                    self:onWaypointChange(ix, self.course)
                else
                    self:startTurn(ix)
                end
            end
        else
            self:debugSparse('waiting for all tools to lower')
        end
    elseif self.state == self.states.WAITING_FOR_LOWER_DELAYED then
        -- getCanAIVehicleContinueWork() seems to return false when the implement being lowered/raised (moving) but
        -- true otherwise. Due to some timing issues it may return true just after we started lowering it, so this
        -- here delays the check for another cycle.
        self.state = self.states.WAITING_FOR_LOWER
        self:setMaxSpeed(0)
    elseif self.state == self.states.WAITING_FOR_PATHFINDER then
        self:setMaxSpeed(0)
    elseif self.state == self.states.WORKING then
        self:setMaxSpeed(self.settings.fieldWorkSpeed:getValue())
    elseif self.state == self.states.MAKEUP then
        self.recovery:checkMakeup()
    elseif self.state == self.states.TURNING then
        local turnGx, turnGz, turnMoveForwards, turnMaxSpeed = self.aiTurn:getDriveData(dt)
        self:setMaxSpeed(turnMaxSpeed)
        -- if turn tells us which way to go, use that, otherwise just do whatever PPC tells us
        gx, gz = turnGx or gx, turnGz or gz
        if turnMoveForwards ~= nil then
            moveForwards = turnMoveForwards
        end
    elseif self.state == self.states.RETURNING_TO_START then
        local isReadyToDrive, blockingVehicle = self.vehicle:getIsAIReadyToDrive()
        if isReadyToDrive or not self.waitingForPrepare:get() then
            -- ready to drive or we just timed out waiting to be ready
            self:setMaxSpeed(self.settings.fieldSpeed:getValue())
        else
            self:debugSparse('Not ready to drive because of %s, preparing ...', CpUtil.getName(blockingVehicle))
        end
    elseif self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT then
        if self.recovery and self.recovery:atMakeupLimit() then
            self.recovery:queueMakeup()
            return gx, gz, moveForwards, 0, 100
        end
        self:setMaxSpeed(self.settings.fieldSpeed:getValue())
        -- Long tools extend the approach course well past the start line,
        -- so remaining course length alone is not a reliable braking cue.
        local _, _, dz = localToLocal(self.vehicle:getAIDirectionNode(), self.turnContext.workStartNode, 0, 0, 0)
        if math.abs(dz + self.frontMarkerDistance) < 8 and not self:is_a(AIDriveStrategyVineFieldWorkCourse) and
                not (AIDriveStrategyCombineCourse and self:is_a(AIDriveStrategyCombineCourse)) then
            self:setMaxSpeed(math.min(6, self.settings.turnSpeed:getValue()))
        end
        local _, _, _, maxSpeed = self.workStarter:getDriveData()
        if maxSpeed ~= nil then
            self:setMaxSpeed(maxSpeed)
        end
    end

    self:setAITarget()
    if self.fieldArcs then self.fieldArcs:limitSpeed() end
    self:limitSpeed()
    self:checkProximitySensors(moveForwards)
    if self.fieldArcs and not self.fieldArcs:protectWork(false) then return gx,gz,moveForwards,0,100 end
    if self.recovery then self.recovery:monitor(moveForwards,gx,gz) end
    self:checkDistanceToOtherFieldWorkers()

    return gx, gz, moveForwards, self.maxSpeed, 100
end

function AIDriveStrategyFieldWorkCourse:checkDistanceToOtherFieldWorkers()
    -- keep away from others working on the same course
    self:setMaxSpeed(self.fieldWorkerProximityController:getMaxSpeed(self.settings.convoyDistance:getValue(), self.maxSpeed))
end

-- Seems like the Giants AIDriveStrategyCollision needs these variables on the vehicle to be set
-- to calculate an accurate path prediction
function AIDriveStrategyFieldWorkCourse:setAITarget()
    --local dx, _, dz = localDirectionToWorld(self.vehicle:getAIDirectionNode(), 0, 0, 1)
    local wp = self.ppc:getCurrentWaypoint()
    --- TODO: For some reason wp.dx and wp.dz are nil sometimes
    local dx, dz = wp.dx or 0, wp.dz or 0
    if wp.dx ~= 0 or wp.dz ~= 0 then
        local length = MathUtil.vector2Length(dx, dz)
        dx = dx / length
        dz = dz / length
    end
    self.vehicle.aiDriveDirection = { dx, dz }
    local x, _, z = getWorldTranslation(self.vehicle:getAIDirectionNode())
    self.vehicle.aiDriveTarget = { x, z }
end

-----------------------------------------------------------------------------------------------------------------------
--- Implement handling
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:initializeImplementControllers(vehicle)

    local defaultDisabledStates = {
        self.states.TEMPORARY,
        self.states.TURNING,
        self.states.DRIVING_TO_WORK_START_WAYPOINT
    }
    self:addImplementController(vehicle, BalerController, Baler, {})
    self:addImplementController(vehicle, BaleWrapperController, BaleWrapper, defaultDisabledStates)
    self:addImplementController(vehicle, BaleLoaderController, BaleLoader, defaultDisabledStates)
    self:addImplementController(vehicle, APalletAutoLoaderController, nil, {}, "spec_aPalletAutoLoader")
    self:addImplementController(vehicle, UniversalAutoloadController, nil, {}, "spec_universalAutoload")

    self:addImplementController(vehicle, CombineController, Combine, defaultDisabledStates)
    self:addImplementController(vehicle, FertilizingSowingMachineController, FertilizingSowingMachine, defaultDisabledStates)
    self:addImplementController(vehicle, ForageWagonController, ForageWagon, defaultDisabledStates)
    self:addImplementController(vehicle, SowingMachineController, SowingMachine, defaultDisabledStates)
    self:addImplementController(vehicle, FertilizingCultivatorController, FertilizingCultivator, defaultDisabledStates)
    self:addImplementController(vehicle, MowerController, Mower, defaultDisabledStates)

    self:addImplementController(vehicle, RidgeMarkerController, RidgeMarker, defaultDisabledStates)
    self:addImplementController(vehicle, PlowController, Plow, defaultDisabledStates)

    self:addImplementController(vehicle, PickupController, Pickup, defaultDisabledStates)
    self:addImplementController(vehicle, SprayerController, Sprayer, {})
    self:addImplementController(vehicle, CutterController, Cutter, {})
    --- Makes sure the cutter timer gets reset always.
    self:addImplementController(vehicle, StonePickerController, StonePicker, defaultDisabledStates)

    self:addImplementController(vehicle, FoldableController, Foldable, {})
    self:addImplementController(vehicle, MotorController, Motorized, {})
    self:addImplementController(vehicle, WearableController, Wearable, {})
    self:addImplementController(vehicle, VineCutterController, VineCutter, defaultDisabledStates)
    self:addImplementController(vehicle, PalletFillerController, nil, defaultDisabledStates, "spec_pdlc_premiumExpansion.palletFiller")

    self:addImplementController(vehicle, SoilSamplerController, nil, defaultDisabledStates, CpUtil.getSoilSamplerSpecName())
    self:addImplementController(vehicle, StumpCutterController, StumpCutter, defaultDisabledStates)
    self:addImplementController(vehicle, TreePlanterController, TreePlanter, {})

end

--- Start waiting for the implements to lower
-- getCanAIVehicleContinueWork() seems to return false when the implement being lowered/raised (moving) but
-- true otherwise. Due to some timing issues it may return true just after we started lowering it, so we
-- set a different state for those implements
function AIDriveStrategyFieldWorkCourse:startWaitingForLower()
    -- TODO 25 looks like we always need to wait that extra cycle with FS25
    if true or AIUtil.hasAIImplementWithSpecialization(self.vehicle, SowingMachine) or self.ppc:isReversing() then
        -- sowing machines want to stop while the implement is being lowered
        -- also, when reversing, we assume that we'll switch to forward, so stop while lowering, then start forward
        self.state = self.states.WAITING_FOR_LOWER_DELAYED
        self:debug('waiting for lower delayed')
    else
        self.state = self.states.WAITING_FOR_LOWER
        self:debug('waiting for lower')
    end
end

--- Are all implements now aligned with the node? Can be used to find out if we are for instance aligned with the
--- turn end node direction in a question mark turn and can start reversing.
function AIDriveStrategyFieldWorkCourse:areAllImplementsAligned(node)
    -- see if the vehicle has AI markers -> has work areas (built-in implements like a mower or cotton harvester)
    local allAligned = self:isThisImplementAligned(self.vehicle, node)
    -- and then check all implements
    for _, implement in ipairs(AIUtil.getAllAIImplements(self.vehicle)) do
        -- _all_ implements must be aligned, hence the 'and'
        allAligned = allAligned and self:isThisImplementAligned(implement.object, node)
    end
    return allAligned
end

function AIDriveStrategyFieldWorkCourse:isThisImplementAligned(object, node)
    local aiFrontMarker, _, _ = WorkWidthUtil.getAIMarkers(object, true)
    if not aiFrontMarker then
        return true
    end
    return CpMathUtil.isSameDirection(aiFrontMarker, node, 5)
end

-----------------------------------------------------------------------------------------------------------------------
--- Event listeners
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:onWaypointChange(ix, course)
    self:calculateTightTurnOffset()
    if course == self.fieldWorkCourse and course.cpDemandScope and
            course:shouldUsePathfinderToNextWaypoint(ix) and self.state ~= self.states.WORKING then
        if self.state == self.states.INITIAL or self.state == self.states.PREPARING or
                self.state == self.states.WAITING_FOR_LOWER or self.state == self.states.WAITING_FOR_LOWER_DELAYED then
            self.initialTurnIx = ix
        end
        return
    end
    if course == self.fieldWorkCourse and course:isTurnStartAtIx(ix) then
        self:resetApproachOffset()
        if self.state == self.states.WORKING then
            self:startTurn(ix)
        elseif self.state == self.states.INITIAL or self.state == self.states.PREPARING or
                self.state == self.states.ROTATING_PLOW or self.state == self.states.UNFOLDING_PLOW or
                self.state == self.states.WAITING_FOR_LOWER or self.state == self.states.WAITING_FOR_LOWER_DELAYED then
            -- PPC may report a corner while the AI is still unfolding tools.
            -- Do not lower or start the turn before the entry check.
            self.initialTurnIx = ix
        end
    elseif self.state == self.states.WORKING then
        if (self.course:isOnConnectingPath(ix + 1) and not self.course:isOnConnectingPath(ix)) or
                self.course:shouldUsePathfinderToNextWaypoint(ix) then
            self:resetApproachOffset()
            local fm, bm = self:getFrontAndBackMarkers()
            self.turnContext = RowStartOrFinishContext(self.vehicle, self.course, ix, ix, self.turnNodes, self:getWorkWidth(),
                    fm, bm, 0, 0)
            self.aiTurn = FinishRowOnly(self.vehicle, self, self.ppc, self.proximityController, self.turnContext)
            self.state = self.states.TURNING
            if self.course:isOnConnectingPath(ix + 1) then
                self:debug('finishing work before starting on the connecting path')
                self.aiTurn:registerTurnEndCallback(self, AIDriveStrategyFieldWorkCourse.startConnectingPath)
            else
                -- the generated course instructs the vehicle to use the pathfinder to the next waypoint
                self:debug('finishing work before starting pathfinding to the next waypoint')
                self.aiTurn:registerTurnEndCallback(self, AIDriveStrategyFieldWorkCourse.startPathfindingToNextWaypoint)
            end
        end
        -- towards the end of the field course make sure the implement reaches the last waypoint
        -- TODO: this needs refactoring, for now don't do this for temporary courses like a turn as it messes up reversing
        if ix > self.course:getNumberOfWaypoints() - 3 and not self.course:isTemporary() then
            local _, bm = self:getFrontAndBackMarkers()
            self:debug('adding offset (%.1f front marker) to make sure we do not miss anything when the course ends', bm)
            self.aiOffsetZ = -bm
        end
    end
end

function AIDriveStrategyFieldWorkCourse:onWaypointPassed(ix, course)
    if self.state == self.states.DEMAND_CHECK or self.state == self.states.STOPPING_TO_REALIGN or self.state == self.states.RECOVERY_HOLD or
            self.state == self.states.WAITING_FOR_PATHFINDER then
        return
    end
    local r = self.recovery and self.recovery.rejoin
    if r and r.pending and (self.state == self.states.WAITING_FOR_LOWER or self.state == self.states.WAITING_FOR_LOWER_DELAYED) then
        -- PPC may already be following the main line while the implement
        -- is coming down. Neither its cursor nor its last point proves work.
        if course == self.fieldWorkCourse then r.deferredPassed = math.max(ix,r.deferredPassed or 0) end
        return
    end
    if self.demand and course == self.fieldWorkCourse and (self.state == self.states.WORKING or
            self.state == self.states.WAITING_FOR_LOWER or self.state == self.states.WAITING_FOR_LOWER_DELAYED) then
        self.demand:passed(ix)
    end
    if course:isLastWaypointIx(ix) then
        if self.state == self.states.DEMAND_ADVANCE then
            if self.recovery.plan then
                self.recovery:queueMakeup()
            elseif not self.demand:failedEntry(self.demand.advanceIx) then
                self.demand:abort('no authorized work within raised approach')
            end
        elseif self.state == self.states.RECOVERY_BACKING then
            self.recovery:endBacking(false)
        elseif self.recovery and self.recovery.plan and course == self.recovery.plan.course then
            self.recovery:queueMakeup()
        elseif self.state == self.states.REVERSING_TO_REALIGN then
            self.state = self.states.STOPPING_TO_REALIGN
        else
            self:onLastWaypointPassed()
        end
    end
end

--- Called when the last waypoint of a course is passed
function AIDriveStrategyFieldWorkCourse:onLastWaypointPassed()
    -- reset offset we used for the course ending to not miss anything
    self.aiOffsetZ = 0
    self:debug('Last waypoint of the course reached.')
    if self.state == self.states.RETURNING_TO_START then
        self:debug('Returned to first waypoint after fieldwork done, stopping job')
        self.vehicle:stopCurrentAIJob(AIMessageSuccessFinishedJob.new())
    elseif self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT then
        self.workStarter:onLastWaypoint()
    else
        -- by default, stop the job
        self:finishFieldWork()
    end
end

-----------------------------------------------------------------------------------------------------------------------
--- Turn
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:startTurn(ix)
    self:debug('Starting a turn at waypoint %d', ix)
    if self.recovery and (CpVehicleSettings.isSmartRaise(self.settings) or CpVehicleSettings.isSmartLower(self.settings)) then
        -- The first measurements can predate unfolding and variable-width changes.
        self:setFrontAndBackMarkers()
    end
    local fm, bm = self:getFrontAndBackMarkers()
    self.ppc:setShortLookaheadDistance()
    self.turnContext = TurnContext(self.vehicle, self.course, ix, ix + 1, self.turnNodes, self:getWorkWidth(), fm, bm,
            self:getTurnEndSideOffset(self.course:isHeadlandTurnAtIx(ix + 1)), self:getTurnEndForwardOffset())
    if AITurn.canMakeKTurn(self.vehicle, self.turnContext, self.workWidth, self:isTurnOnFieldActive()) then
        self.aiTurn = KTurn(self.vehicle, self, self.ppc, self.proximityController, self.turnContext, self.workWidth)
    else
        self.aiTurn = CourseTurn(self.vehicle, self, self.ppc, self.proximityController, self.turnContext, self.course, self.workWidth)
    end
    self.state = self.states.TURNING
end

function AIDriveStrategyFieldWorkCourse:isTurning()
    return self.state == self.states.TURNING
end

-- switch back to fieldwork after the turn ended.
---@param ix number waypoint to resume fieldwork after
function AIDriveStrategyFieldWorkCourse:resumeFieldworkAfterTurn(ix)
    self.ppc:setNormalLookaheadDistance()
    if self.recovery and self.recovery.plan then
        self.recovery:resumeMakeup()
        return
    end
    local turn = self.state == self.states.TURNING and self.aiTurn or self.workStarter
    local alreadyLowered = turn and turn.workStartHandler and turn.workStartHandler.reverseLoweredAt
    self:startWaitingForLower()
    if not alreadyLowered then self:lowerImplements() end
    local startIx, found = self.fieldWorkCourse:getNextFwdWaypointIxFromVehiclePosition(ix,
            self.vehicle:getAIDirectionNode(), self.workWidth / 2)
    local patch = self.demand and self.demand.active
    if patch then
        -- PPC's lookahead can already be past a short strip. Never jump
        -- to a different work patch with the implement still lowered.
        startIx, found = math.min(patch.lastIx, found and startIx or (ix + 1)), true
        if startIx == patch.lastIx and self.fieldWorkCourse:shouldUsePathfinderToNextWaypoint(startIx) then
            self.initialTurnIx = startIx
        end
    end
    -- if we can't found a waypoint in front of us, just use the next (ix would be the turn end, this is after that)
    -- ix may be problematic, especially if the next waypoint is a headland corner with > 90 degrees angle, PPC
    -- may never advance to the next waypoint
    self:startCourse(self.fieldWorkCourse, found and startIx or ix + 1)
end

--- Attempt to recover from a turn where the vehicle got blocked. This replaces the current turn with a
--- RecoveryTurn, which just backs up a bit and then uses the pathfinder to create a turn back to the
--- start of the next row.
---@param reverseDistance number|nil distance to back up before retrying pathfinding (default 10 m)
---@param retryCount number|nil how many times have we tried to recover so far? (to limit the number of retries)
---@return boolean true if a recovery turn could be created
function AIDriveStrategyFieldWorkCourse:startRecoveryTurn(reverseDistance, retryCount)
    self:debug('Blocked in a turn, attempt to recover')
    if self.turnContext then
        self.aiTurn = RecoveryTurn(self.vehicle, self, self.ppc, self.proximityController, self.turnContext,
                self.course, self.workWidth, reverseDistance, retryCount)
        self.state = self.states.TURNING
        return true
    else
        self:debug('Lost turn context to recover, remain blocked.')
        return false
    end
end

-----------------------------------------------------------------------------------------------------------------------
--- State changes
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:finishFieldWork()
    if self.demand and not self.demand.verified then
        if not self.demand.reviewed then
            self.demand:review(false)
        else
            self.demand:review(true)
        end
        return
    end
    if self.recovery and self.recovery.coverage:pendingCount() > 0 then
        self.recovery:queueMakeup()
        return
    end
    if (self.settings.returnToStart:getValue() and self.fieldWorkCourse:startsWithHeadland()) or
            (self.settings.restartCourseAtEnd:getValue() and not self.fieldWorkCourse.cpDemandScope) then
        self:debug('Fieldwork ended, returning to first waypoint.')
        self.vehicle:prepareForAIDriving()
        self:returnToStartAfterDone()
    else
        self:debug('Fieldwork ended, stopping job.')
        self.vehicle:stopCurrentAIJob(AIMessageSuccessFinishedJob.new())
    end
end

function AIDriveStrategyFieldWorkCourse:changeToFieldWork()
    self:debug('change to fieldwork')
    self:startWaitingForLower()
    self:lowerImplements(self.vehicle)
end

--- Start alignment turn, that is, a course to the waypoint of fieldWorkCourse where the
--- fieldwork should begin. This is performed as a turn maneuver, more specifically the end of the
--- turn maneuver where the work is started and has the logic to lower the implements exactly
--- where it needs to be.
---
--- (It is called alignment because it makes sure the vehicle is aligned with the start waypoint so
--- that it points to the right direction and the implements can start working exactly at the waypoint)
---
--- The caller can pass in an already created alignment course with an index. In that case, we'll use
--- that course, starting at alignmentStartIx for the turn, otherwise a new course is created from
--- the vehicle's current position to startIx in fieldWorkCourse.
---
---@param fieldWorkCourse Course fieldwork course
---@param startIx number index of waypoint of fieldWorkCourse where the work should start
---@param alignmentCourse Course an optional course if the caller already has one
---@param alignmentStartIx number index to start the alignment course (if supplied)
function AIDriveStrategyFieldWorkCourse:startAlignmentTurn(fieldWorkCourse, startIx, alignmentCourse, alignmentStartIx)
    self:resetApproachOffset()
    if alignmentCourse then
        -- there is an alignment course, use that one, if there is a start ix, then only
        -- the part starting at startIx
        alignmentCourse = alignmentCourse:copy(self.vehicle, alignmentStartIx)
    else
        -- no alignment course given, generate one
        alignmentCourse = self:createAlignmentCourse(fieldWorkCourse, startIx)
    end
    self.ppc:setShortLookaheadDistance()
    if alignmentCourse then
        self:prepareForFieldWork()
        local fm, bm = self:getFrontAndBackMarkers()
        self.turnContext = RowStartOrFinishContext(self.vehicle, fieldWorkCourse, startIx, startIx, self.turnNodes,
                self:getWorkWidth(), fm, bm, self:getTurnEndSideOffset(false), self:getTurnEndForwardOffset())
        self.workStarter = StartRowOnly(self.vehicle, self, self.ppc, self.turnContext, alignmentCourse)
        self.state = self.states.DRIVING_TO_WORK_START_WAYPOINT
        self:startCourse(self.workStarter:getCourse(), 1)
    else
        self:debug('No alignment course, check position before starting')
        self.startWaypointIx = startIx
        self:startCourse(fieldWorkCourse, startIx)
        self.state = self.states.INITIAL
    end
end

-- Tight-turn compensation belongs to the incoming bend only. Keep the true
-- tool offset when measuring the next row and building its turn context.
function AIDriveStrategyFieldWorkCourse:resetApproachOffset()
    self.tightTurnOffset = 0
    if self.fieldArcs then self.fieldArcs:clear() end
    self:updateFieldworkOffset(self.fieldWorkCourse)
end

--- Validate even the short start which bypassed the transfer pathfinder. A folded
--- tool or a reversible plow must be in its working configuration before this check.
function AIDriveStrategyFieldWorkCourse:beginWorkAtWaypoint(ix)
    self:resetApproachOffset()
    local node = self.turnNodes.entryCheck or CpUtil.createNode('entryCheck', 0, 0, 0)
    self.turnNodes.entryCheck = node
    self.fieldWorkCourse:setNodeToWaypoint(node, ix)
    if not self:is_a(AIDriveStrategyVineFieldWorkCourse) and
            not (AIDriveStrategyCombineCourse and self:is_a(AIDriveStrategyCombineCourse)) then
        local offset = self.fieldWorkCourse:getOffset()
        local _, _, dz = localToLocal(self.vehicle:getAIDirectionNode(), node, 0, 0, 0)
        local marker = self:getImplementLowerEarly() and self.frontMarkerDistance or self.backMarkerDistance
        local aligned = WorkStartHandler.isAlignedForWork(self.vehicle, node, offset)
        if aligned and ix == 1 and dz + self.frontMarkerDistance < -2 then
            -- Being lined up before the boundary is not a reason to lower yet.
            -- Use the same distance-based lowering as the long approach.
            if self:limitWorkStartApproach(node, dz) ~= dz then
                self:requestWorkStartRealignment(self.fieldWorkCourse, ix)
                return
            end
            local approach = Course.createFromNode(self.vehicle, node, 0, dz, -self.frontMarkerDistance - 1, 1, false)
            self:startAlignmentTurn(self.fieldWorkCourse, ix, approach, 1)
            return
        end
        if not aligned or
                (ix == 1 and dz + marker > WorkStartHandler.maxStartOverrun) then
            self:requestWorkStartRealignment(self.fieldWorkCourse, ix)
            return
        end
        self.pendingWorkEntry = {node = node, offset = offset, ix = ix}
    end
    if self.fieldArcs and not self.fieldArcs:protectWork(true) then return end
    if self.demand and not self.demand:allowLower(ix, false) then return end
    self:startWaitingForLower()
    self:lowerImplements()
end

--- The engine's blocked timer is disabled when CP requests zero speed. Bound
--- the time spent waiting on a correction, including a blocked reverse leg.
--- Frozen/held workers are deliberately stationary and should not time out.
function AIDriveStrategyFieldWorkCourse:workStartTimedOut()
    local corner = self.state == self.states.TURNING and self.aiTurn and (self.recovery or self.aiTurn.guardedHeadland)
    local moving = self.state == self.states.DEMAND_ADVANCE or self.state == self.states.REVERSING_TO_REALIGN or
            self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT or self.state == self.states.RECOVERY_BACKING or
            self.state == self.states.MAKEUP or corner
    local waiting = self.state == self.states.RECOVERY_HOLD or self.state == self.states.STOPPING_TO_REALIGN or
            (self.state == self.states.WAITING_FOR_PATHFINDER and (self.alignmentAttempts > 0 or self.recovery))
    if self.frozen or self:isBeingHeld() or not (moving or waiting or self.pendingWorkEntry) then
        self.alignmentWatch = nil
        return false
    end
    local ix = moving and self.ppc:getLastPassedWaypointIx() or 0
    local course = self.ppc:getCourse()
    local watch = self.alignmentWatch
    local phase = corner and self.aiTurn.state
    if not watch or watch.state ~= self.state or watch.phase ~= phase or watch.course ~= course or ix > watch.ix then
        self.alignmentWatch = {state = self.state, phase = phase, course = course, ix = ix, since = g_time}
        return false
    end
    local backing = self.state == self.states.REVERSING_TO_REALIGN or self.state == self.states.RECOVERY_BACKING or
            (corner and self.ppc:isReversing())
    local limit = backing and 20000 or 60000
    if g_time - watch.since <= limit then return false end
    self:info('No approach progress for %.1f s, main target %s, PPC waypoint %d, reversing %s, actual %.2f km/h',
            (g_time - watch.since)/1000, tostring(self.turnContext and self.turnContext.turnEndWpIx), ix,
            tostring(self.ppc:isReversing()), math.abs(self.vehicle.lastSpeedReal or 0)*3600)
    return true
end

function AIDriveStrategyFieldWorkCourse:stopForFailedAlignment(reason)
    if self.recovery then
        if not self.recovery:onFailedApproach(reason) then self.recovery:stop(reason) end
        return
    end
    self:setMaxSpeed(0)
    self:info('%s, stopping with tools raised', reason)
    self:raiseImplements()
    self.vehicle:stopCurrentAIJob(AIMessageCpErrorNoPathFound.new())
end

function AIDriveStrategyFieldWorkCourse:canRetryWorkStart()
    return self.alignmentAttempts < maxAlignmentAttempts
end

--- Queue rather than starting another pathfinder inside a PPC/pathfinder callback.
--- Retain a corner's actual work start (including overshoot and plow side).
function AIDriveStrategyFieldWorkCourse:requestWorkStartRealignment(course, ix, turnContext)
    if self.recovery and self.recovery.plan then
        -- A makeup index belongs to the temporary pass, never the main course.
        self.recovery:queueMakeup()
        return
    end
    self:setMaxSpeed(0)
    self.pendingWorkEntry = nil
    self.initialTurnIx = nil
    self.tightTurnOffset = 0
    self.aiOffsetZ = 0
    self:raiseImplements()
    self.alignmentReadyAt = g_time + math.max(500, self:getLoweringDurationMs())
    self.alignmentWatch = nil
    self.alignmentAttempts = self.alignmentAttempts + 1
    local r = self.recovery and self.recovery.rejoin
    if r then r.deferredPassed = nil end
    if r and r.corner and self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT then
        r.corner.lastApproachMiss = ix
    end
    self.alignmentBackedUp = false
    local forwardOnly = turnContext and turnContext.forwardOnlyRecovery
    local firstIgnoredFruit = nil
    if self.alignmentAttempts > 1 and turnContext then
        firstIgnoredFruit = turnContext.firstAttemptIgnoredFruit
    end
    if r and r.corner and r.pending and r.ix == ix then
        -- A shifted entry can drift while lowering. Its old corner node
        -- describes the saved origin, not the position to try again.
        forwardOnly = true
        if turnContext and turnContext.turnEndWpIx ~= ix then turnContext = nil end
    end
    if turnContext then turnContext.smartEntry = nil end
    if turnContext and turnContext.turnStartWpIx == turnContext.turnEndWpIx then
        -- The original start may have been planned before a plow unfolded
        -- and its actual side offset became known.
        self:resetApproachOffset()
        turnContext = nil
    end
    self.turnContext = turnContext or RowStartOrFinishContext(self.vehicle, course, ix, ix, self.turnNodes,
            self:getWorkWidth(), self.frontMarkerDistance, self.backMarkerDistance, 0, self:getTurnEndForwardOffset())
    self.turnContext.forwardOnlyRecovery = forwardOnly
    self.turnContext.firstAttemptIgnoredFruit = firstIgnoredFruit
    self.state = self.states.STOPPING_TO_REALIGN
    self:debug('Work start at %d missed, stopping to realign (attempt %d)', ix, self.alignmentAttempts)
end

--- Hybrid A* cannot reverse a trailer through a curve. If we overshot on a
--- nearly straight approach, first back along the implement axis under the
--- normal reverse driver and rear proximity sensors. Never back an angled rig
--- blindly around a corner. Check both collision boxes along the retreat.
function AIDriveStrategyFieldWorkCourse:tryBackingForAlignment(target, steeringLength)
    if self.alignmentBackedUp or self.alignmentAttempts > 1 or steeringLength <= 0 or
            not AIUtil.canBackStraight(self.vehicle) then
        return false
    end
    local reverserNode = self.ppc:getReverserNode(true)
    local tractor = self.vehicle:getAIDirectionNode()
    local dx, _, dz = localToLocal(tractor, target, 0, 0, 0)
    if not reverserNode or not CpMathUtil.isSameDirection(tractor, target, 8) or
            not CpMathUtil.isSameDirection(reverserNode, tractor, 8) or math.abs(dx) > 1 or
            dz + self.frontMarkerDistance < -steeringLength then
        return false
    end
    local distance = math.min(12, math.max(4, steeringLength + dz + self.frontMarkerDistance))
    local sweep = CpRigSweep(self.vehicle, self:isTurnOnFieldActive())
    local _, hit = sweep:probeStraight(distance + 1, false, true)
    if hit then return false end
    local tx, _, tz = getWorldTranslation(tractor)
    local ux, _, uz = localDirectionToWorld(reverserNode, 0, 0, -1)
    sweep:reset()
    if not sweep:checkSegment(sweep:currentPose(), tx + distance * ux, tz + distance * uz, false, nil, true) then
        return false
    end
    self:debug('Backing %.1f m to regain a straight approach', distance)
    self.alignmentBackedUp = true
    self.state = self.states.REVERSING_TO_REALIGN
    self.ppc:setShortLookaheadDistance()
    self:startCourse(Course.createFromNode(self.vehicle, reverserNode, 0, 0, -distance, -1, true), 1)
    return true
end

-- Keep the original start, vineyard, ordinary transfers and makeup on
-- their own protocols. Only a rejected perimeter corner owns this model.
function AIDriveStrategyFieldWorkCourse:inspectCornerEntry(node, ix, course, sharedSweep)
    local ok, result = pcall(CpCornerApproach.inspect, self, node, ix, course, sharedSweep)
    if ok then return result end
    self:debugSparse('Corner approach measurement unavailable: %s', tostring(result))
    return {reason='unverified approach'}
end

function AIDriveStrategyFieldWorkCourse:scoreCornerEntry(r, node, ix, distance, sharedSweep)
    local sweep = sharedSweep or (CpRigSweep and CpRigSweep(self.vehicle, self:isTurnOnFieldActive()))
    if sweep and sweep.reset then sweep:reset() end
    local m = self:inspectCornerEntry(node, ix, nil, sweep)
    -- Prefer a straight pull over every path search, even when the next
    -- usable point is several waypoints ahead of a short, blocked entry.
    if m.pull then return distance / (1 + distance) end
    if not m.finish or (m.onLine or m.nearLine) and not m.canDetour then return end
    local requested = math.min(self:getWorkStartApproachOffset(), m.finish - (m.required or 0))
    if sweep and sweep.reset then sweep:reset() end
    local clear = self:limitWorkStartApproach(node, requested, sweep)
    if not clear then return end
    local shortfall = math.max(0, (m.required or 0) - (m.finish - clear))
    -- Clearance at a parallel pose is a staging hint only. A route which
    -- arrives with a different hitch angle must still pass the full sweep.
    return 1 + distance + shortfall * 2 + (m.canDetour and self.turningRadius or 0)
end

local function directEntry(s, r, target, model)
    if model.pull then
        if not s.recovery:reserveApproach('pull', model.distance) then
            s.recovery:stop('Straight approach budget exhausted')
            return true
        end
        local approach = model.points and Course(s.vehicle,model.points,true) or
                Course.createFromNode(s.vehicle, target, 0, model.dz, model.finish - math.min(0.5,model.run/2), 1, false)
        s:info('Corner %d: straight pull to %d, %.1f m to work, predicted centre %.2f m, yaw %.1f deg',
                r.origin, r.ix, model.distance, model.toolX, model.yaw)
        s:startCourseToWorkStart(approach)
        return true
    end
    if model.hit and model.hit.kind == 'moving' then
        s.recovery:hold('retryApproach', false)
        s.recovery:waitForTraffic(r.corner)
        return true
    end
    if (model.onLine or model.nearLine) and not model.canDetour then
        -- If we have passed the line or the implement is still converging,
        -- select an attainable work start, not a staging point behind us.
        s:stopForFailedAlignment(model.reason or 'Insufficient straightening distance')
        return true
    end
end

function AIDriveStrategyFieldWorkCourse:planWorkStartApproach()
    local target = self.turnContext.recoveryTarget or self.turnContext.workStartNode
    local forwardOnly = self.turnContext.forwardOnlyRecovery
    local rejoin = forwardOnly and self.recovery and self.recovery.rejoin
    local sharedSweep
    local function getSharedSweep()
        if not sharedSweep and CpRigSweep then
            sharedSweep = CpRigSweep(self.vehicle, self:isTurnOnFieldActive())
        end
        if sharedSweep and sharedSweep.reset then
            sharedSweep:reset()
        end
        return sharedSweep
    end
    local model
    if rejoin and rejoin.corner then
        model = self:inspectCornerEntry(target, self.turnContext.turnEndWpIx, nil, getSharedSweep())
        if directEntry(self, rejoin, target, model) then return end
    end
    if self.alignmentAttempts > maxAlignmentAttempts then
        self:stopForFailedAlignment('Cannot align at waypoint ' .. self.turnContext.turnEndWpIx)
        return
    end
    local _, steeringLength = AIUtil.getSteeringParameters(self.vehicle)
    if not forwardOnly and self:tryBackingForAlignment(target, steeringLength) then
        return
    end
    local tractor = self.vehicle:getAIDirectionNode()
    local dx, _, dz = localToLocal(tractor, target, 0, 0, 0)
    local stopZ = -self.frontMarkerDistance - 1
    if not model and self.alignmentAttempts == 1 and math.abs(dx) < 0.5 and
            CpMathUtil.isSameDirection(tractor, target, 5) and dz < stopZ - 3 and
            self:limitWorkStartApproach(target, dz, getSharedSweep()) == dz then
        -- If already behind the line, follow it forward to pull the implement
        -- straight. StartRowOnly appends the remaining segment past the start.
        local approach = Course.createFromNode(self.vehicle, target, 0, dz, stopZ, 1, false)
        if not forwardOnly or self:clearRecoveryApproach(approach, target, getSharedSweep()) then
            self:startCourseToWorkStart(approach)
            return
        end
    end
    local allowReverse = not forwardOnly and self:getAllowReversePathfinding() and AIUtil.canReverse(self.vehicle)
    local corner = rejoin and rejoin.corner
    local ignoreFruit = (not self.settings.avoidFruit:getValue() or
            (forwardOnly and (self.alignmentAttempts >= 2 or (corner and corner.ignoreFruit == true)))) == true
    if self.alignmentAttempts == 1 then
        self.turnContext.firstAttemptIgnoredFruit = ignoreFruit
    end
    local context = PathfinderContext(self.vehicle):allowReverse(allowReverse):mustBeAccurate(true)
            :ignoreFruit(ignoreFruit)
    local lead = math.max(4, self.turningRadius * 0.5, steeringLength)
    local offset = math.min(self:getWorkStartApproachOffset(), -self.frontMarkerDistance - lead)
    if model and model.required then offset = math.min(offset,model.finish-model.required) end
    local clear = self:limitWorkStartApproach(target, offset - lead, getSharedSweep())
    if not clear then
        self:stopForFailedAlignment('No clear run-in to waypoint ' .. self.turnContext.turnEndWpIx)
        return
    end
    local firstOffset = math.max(offset, clear)
    if self.alignmentAttempts == 2 and (not forwardOnly or self.turnContext.firstAttemptIgnoredFruit) then
        -- Use more straightening distance if available, otherwise stage closer
        -- to the line rather than driving further beyond a boundary, ensuring
        -- attempt 2 does not repeat the exact same staging point when possible.
        -- When attempt 1 failed because avoidFruit blocked the turn, attempt 2
        -- switches ignoreFruit=true and keeps the full straightening run-in.
        local alt = clear < offset - 1 and clear or math.min(stopZ - 1, clear + lead / 2)
        if math.abs(alt - firstOffset) < 0.5 and clear < stopZ - 1.5 then
            alt = math.min(stopZ - 1, firstOffset + math.max(2, lead / 3))
        end
        offset = alt
    else
        offset = firstOffset
    end
    if forwardOnly and self:isTurnOnFieldActive() then
        local mode = CpVehicleSettings.getTurnBoundaryMode(self.settings)
        local guard = sharedSweep and sharedSweep.boundary
        if not guard or guard.mode ~= mode then
            local geometry = sharedSweep and sharedSweep.geometry or CpRigSweep.measure(self.vehicle)
            guard = CpFieldBoundaryGuard(self.vehicle, geometry, mode)
        end
        context:offFieldPenalty(100):boundaryGuard(guard)
    end
    -- Bound local alignment and corner recovery searches so blocked local poses
    -- never burn 40,000 iterations or lock frame times at 20+ ms/frame.
    local directDist = math.sqrt(dx * dx + (dz - offset) * (dz - offset))
    if forwardOnly or rejoin or directDist < 120 then
        local radius = self.turningRadius or 10
        local localMaxIter = math.min(8000, math.max(2500, math.floor(directDist * 60 + radius * 120)))
        if context.maxIterations then context:maxIterations(localMaxIter) end
        if context.yieldMs then context:yieldMs(5) end
        if context.maxTimeMs then context:maxTimeMs(2500) end
    end
    if model and not self.recovery:reserveApproach('search', 0) then
        self.recovery:stop('Corner search budget exhausted')
        return
    end
    self.state = self.states.WAITING_FOR_PATHFINDER
    self.pathfinderController:cancel()
    -- The same controller handles transfers, retries and makeup paths.
    -- A late completion must not claim a later search in the same state.
    local function finished(strategy, controller, success, course)
        if controller:getCurrentContext() == context then
            strategy:onWorkStartApproachFound(controller, success, course)
        end
    end
    self.pathfinderController:registerListeners(self, finished, nil,
            rejoin and rejoin.corner and self.onCornerApproachBlocked or nil)
    self.pathfinderController:findPathToNode(context, target, 0, offset, 0)
end

function AIDriveStrategyFieldWorkCourse:onCornerApproachBlocked(controller, context, maxDistance, trailerOnly)
    if self.state ~= self.states.WAITING_FOR_PATHFINDER or controller ~= self.pathfinderController or
            not context or context ~= controller:getCurrentContext() then return end
    if not self.recovery:onBlockedApproachStart(maxDistance, trailerOnly) then
        self:onWorkStartApproachFound(controller, false)
    end
end

-- Follow the approach with the actual hitch angle and check the final
-- approach to the lowering line, including the part appended by StartRowOnly.
function AIDriveStrategyFieldWorkCourse:clearRecoveryApproach(course, target, sharedSweep)
    local r = self.recovery and self.recovery.rejoin
    if r and r.corner then
        local m = self:inspectCornerEntry(target, self.turnContext.turnEndWpIx, course, sharedSweep)
        if not m.aligned then
            self:info('Corner %d: reject path to %d (%s), path %.1f m, chord %.1f m, rotation %.0f deg, ' ..
                    'run-in %.1f m, tool %.2f m/%.1f deg', r.origin, r.ix, tostring(m.reason), m.travel or 0,
                    m.chord or 0, m.rotation or 0, m.run or 0, m.toolX or 0, m.yaw or 0)
            return false, m
        end
        if not self.recovery:reserveApproach('route',m.distance) then
            return false, {exhausted=true}
        end
        return true
    end
    local check = CpHeadlandTurnCheck(self.vehicle, self:isTurnOnFieldActive())
    local ok, arrival = check:forwardClear(course, 1, course:getNumberOfWaypoints())
    if not ok then return false end
    local x, _, z = localToWorld(target, 0, 0, -self.frontMarkerDistance)
    return check:checkSegment(arrival, x, z, true) ~= nil
end

function AIDriveStrategyFieldWorkCourse:onWorkStartApproachFound(controller, success, course)
    if self.state ~= self.states.WAITING_FOR_PATHFINDER or controller ~= self.pathfinderController then return end
    controller:cancel()
    if success and self.turnContext.forwardOnlyRecovery then
        -- The pathfinder penalizes leaving the field but does not forbid it.
        local failure
        success, failure = self:clearRecoveryApproach(course, self.turnContext.recoveryTarget or self.turnContext.workStartNode)
        if failure then
            if failure.exhausted then
                self.recovery:stop('Corner travel budget exhausted')
                return
            end
            local r = self.recovery.rejoin
            if failure.hit and failure.hit.kind == 'moving' then
                self.recovery:hold('retryApproach', false)
                self.recovery:waitForTraffic(r.corner)
                return
            end
            if failure.run and self.recovery:shiftEntry(r,nil,failure.reason) then return end
        end
    end
    if success then
        self:startCourseToWorkStart(course)
    elseif not self:canRetryWorkStart() then
        self:stopForFailedAlignment('Cannot align at waypoint ' .. self.turnContext.turnEndWpIx)
    else
        local r = self.recovery and self.recovery.rejoin
        if r and r.corner and self.turnContext and self.turnContext.forwardOnlyRecovery and
                not self.turnContext.firstAttemptIgnoredFruit then
            r.corner.ignoreFruit = true
        end
        self:requestWorkStartRealignment(self.fieldWorkCourse, self.turnContext.turnEndWpIx, self.turnContext)
    end
end

--- Back to the start waypoint after done
function AIDriveStrategyFieldWorkCourse:returnToStartAfterDone()
    if not self.pathfinder or not self.pathfinder:isActive() then
        self.pathfindingStartedAt = g_currentMission.time
        self:debug('Return to first waypoint')
        local context = PathfinderContext(self.vehicle)
                :allowReverse(self:getAllowReversePathfinding())
                :ignoreFruit(not self.settings.avoidFruit:getValue())
        local result
        self.pathfinder, result = PathfinderUtil.startPathfindingFromVehicleToWaypoint(
                self.fieldWorkCourse, 1, 0, 0, context)
        if result.done then
            return self:onPathfindingDoneToReturnToStart(result.path)
        else
            self.state = self.states.WAITING_FOR_PATHFINDER
            self:setPathfindingDoneCallback(self, self.onPathfindingDoneToReturnToStart)
        end
    else
        self:debug('Pathfinder already active, stopping job')
        self.vehicle:stopCurrentAIJob(AIMessageSuccessFinishedJob.new())
    end
end

function AIDriveStrategyFieldWorkCourse:onPathfindingDoneToReturnToStart(path)
    if path and #path > 2 then
        self:debug('Pathfinding to return to start finished with %d waypoints (%d ms)',
                #path, g_currentMission.time - (self.pathfindingStartedAt or 0))
        local returnCourse = Course(self.vehicle, CpMathUtil.pointsToGameInPlace(path), true)
        if self.settings.restartCourseAtEnd:getValue() and not self.fieldWorkCourse.cpDemandScope then
            self:debug('Returning to the first waypoint and then restarting the fieldwork course')
            if self.recovery then
                if self.demand then self.demand:delete() end
                self.recovery = CpFieldWorkRecovery(self)
                self.startWaypointIx = 1
                local reader = CpDemandSession.readerForWork(self.vehicle, self.fieldWorkCourse)
                self.demand = reader and CpDemandWork(self, reader)
                self.fieldArcs = CpFieldArcController(self)
            end
            self:startAlignmentTurn(self.fieldWorkCourse, 1, returnCourse)
        else
            self:debug('Returning to the first waypoint and stopping there')
            self.state = self.states.RETURNING_TO_START
            self.waitingForPrepare:set(true, 10000)
            self:startCourse(returnCourse, 1)
        end
    else
        self:debug('No path found to return to fieldwork start after work is done (%d ms), stopping job',
                g_currentMission.time - (self.pathfindingStartedAt or 0))
        self.vehicle:stopCurrentAIJob(AIMessageSuccessFinishedJob.new())
    end
end
local function boundTransferContext(self, context, targetNode, zOffset)
    local dist = 60
    if targetNode and self.vehicle and self.vehicle.getAIDirectionNode and getWorldTranslation and localToWorld then
        local vx, _, vz = getWorldTranslation(self.vehicle:getAIDirectionNode())
        local gx, _, gz = localToWorld(targetNode, 0, 0, zOffset or 0)
        if type(vx) == 'number' and type(vz) == 'number' and type(gx) == 'number' and type(gz) == 'number' then
            local d = math.sqrt((gx - vx) ^ 2 + (gz - vz) ^ 2)
            if d == d and d < math.huge then dist = d end
        end
    end
    local radius = self.turningRadius or 10
    local maxIter = math.min(18000, math.max(3500, math.floor(dist * 60 + radius * 140)))
    if context.maxIterations then context:maxIterations(maxIter) end
    if context.yieldMs then context:yieldMs(5) end
    if context.maxTimeMs then context:maxTimeMs(3000) end
end

local function rejoinTransferTarget(self, ix)
    if self.recovery and not self.recovery.plan and ix then
        self.recovery:rejoinAt(ix)
        return
    end
    self:requestWorkStartRealignment(self.fieldWorkCourse, ix, self.turnContext)
end

-----------------------------------------------------------------------------------------------------------------------
--- Use pathfinder to next waypoint
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:startPathfindingToNextWaypoint(ix)
    self:debug('start pathfinding to waypoint %d', ix + 1)
    if self.demand and self.demand.patches then
        -- The selected work strips need not be adjacent. Keep fruit avoidance
        -- and the same full rig preflight as an interrupted field re-entry.
        self.demand:passed(ix)
        self.demand:transfer({firstIx = ix + 1})
        return
    end
    local fm, bm = self:getFrontAndBackMarkers()
    self.turnContext = RowStartOrFinishContext(self.vehicle, self.fieldWorkCourse, ix + 1, ix + 1,
            self.turnNodes, self:getWorkWidth(), fm, bm, self:getTurnEndSideOffset(false), self:getTurnEndForwardOffset())
    local _, steeringLength = AIUtil.getSteeringParameters(self.vehicle)
    local targetNode, zOffset = self.turnContext:getTurnEndNodeAndOffsets(steeringLength)
    local context = PathfinderContext(self.vehicle)
            :allowReverse(self:getAllowReversePathfinding())
            :ignoreFruit(not self.settings.avoidFruit:getValue())
    boundTransferContext(self, context, targetNode, zOffset)
    self.waypointToContinueOnFailedPathfinding = ix + 1
    self.pathfinderController:registerListeners(self, self.onPathfindingDoneToNextWaypoint,
            self.onPathfindingFailedToNextWaypoint)
    self:debug('Start pathfinding to target waypoint %d, zOffset %.1f', ix + 1, zOffset)
    self.state = self.states.WAITING_FOR_PATHFINDER
    -- to have a course set while waiting for the pathfinder
    self:startCourse(self.fieldWorkCourse, self.waypointToContinueOnFailedPathfinding)
    self.pathfinderController:findPathToNode(context, targetNode, 0, zOffset, 1)
end

function AIDriveStrategyFieldWorkCourse:onPathfindingFailedToNextWaypoint(controller, lastContext, wasLastRetry, currentRetryAttempt)
    if wasLastRetry then
        rejoinTransferTarget(self, self.waypointToContinueOnFailedPathfinding)
    else
        self:debug('Retry to next waypoint without fruit penalty, retaining collision checks')
        lastContext:ignoreFruit(true):mustBeAccurate(true)
        controller:retry(lastContext)
    end
end

function AIDriveStrategyFieldWorkCourse:onPathfindingDoneToNextWaypoint(controller, success, course, goalNodeInvalid)
    if success then
        self:debug('Pathfinding to next waypoint finished')
        self:startCourseToWorkStart(course)
    else
        rejoinTransferTarget(self, self.waypointToContinueOnFailedPathfinding)
    end
end

-----------------------------------------------------------------------------------------------------------------------
--- Connecting path
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:startConnectingPath(ix)
    -- ix was the last waypoint to work before the connecting path, ix + 1 is the first on the connecting path
    self:debug('Row finished before starting on a connecting path at waypoint %d.', ix + 1)
    -- gather the connecting path waypoints
    local connectingPath = {}
    local targetWaypointIx
    for i = ix + 1, self.fieldWorkCourse:getNumberOfWaypoints() do
        if self.fieldWorkCourse:isOnConnectingPath(i) then
            local x, _, z = self.fieldWorkCourse:getWaypointPosition(i)
            table.insert(connectingPath, { x = x, z = z })
        else
            targetWaypointIx = i
            break
        end
    end
    if targetWaypointIx == nil then
        self:debug('Can\'t find end of connecting path, continuing work')
        self:startCourse(self.fieldWorkCourse, ix + 1)
        self:beginWorkAtWaypoint(ix + 1)
    else
        -- set up the turn context for the work starter to use when the pathfinding succeeds
        local fm, bm = self:getFrontAndBackMarkers()
        self.turnContext = RowStartOrFinishContext(self.vehicle, self.fieldWorkCourse, targetWaypointIx, targetWaypointIx,
                self.turnNodes, self:getWorkWidth(), fm, bm, self:getTurnEndSideOffset(false), self:getTurnEndForwardOffset())
        local _, steeringLength = AIUtil.getSteeringParameters(self.vehicle)
        local targetNode, zOffset = self.turnContext:getTurnEndNodeAndOffsets(steeringLength)
        local context = PathfinderContext(self.vehicle):allowReverse(self:getAllowReversePathfinding())
        context:preferredPath(connectingPath):mustBeAccurate(true):ignoreFruit(not self.settings.avoidFruit:getValue())
        boundTransferContext(self, context, targetNode, zOffset)
        if #connectingPath < 2 then
            self:debug('Connecting path has only %d waypoint, use an alignment course instead', #connectingPath)
            self.workStarterCourse = self:createAlignmentCourse(self.fieldWorkCourse, targetWaypointIx)
            if not self.workStarterCourse then
                rejoinTransferTarget(self, targetWaypointIx)
                return
            end
        else
            self.workStarterCourse = Course(self.vehicle, connectingPath, true)
        end
        self.pathfinderController:registerListeners(self, self.onPathfindingDoneToConnectingPathEnd,
                self.onPathfindingFailedToConnectingPathEnd)
        self:debug('Connecting path has %d waypoints, start pathfinding to target waypoint %d, zOffset %.1f',
                #connectingPath, targetWaypointIx, zOffset)
        self.state = self.states.WAITING_FOR_PATHFINDER
        -- to have a course set while waiting for the pathfinder and make sure that the course known to the PPC
        -- is the same as the one we are using
        self:startCourse(self.workStarterCourse, 1)
        self.pathfinderController:findPathToNode(context, targetNode, 0, zOffset, 1)
    end
end

function AIDriveStrategyFieldWorkCourse:onPathfindingFailedToConnectingPathEnd(controller, lastContext, wasLastRetry, currentRetryAttempt)
    if wasLastRetry then
        rejoinTransferTarget(self, self.turnContext.turnEndWpIx)
    else
        self:debug('Retry connecting path without fruit penalty, retaining collision checks')
        lastContext:ignoreFruit(true):mustBeAccurate(true)
        controller:retry(lastContext)
    end
end

function AIDriveStrategyFieldWorkCourse:onPathfindingDoneToConnectingPathEnd(controller, success, course, goalNodeInvalid)
    if success then
        self:debug('Pathfinding to end of connecting path finished')
        self:startCourseToWorkStart(course)
    else
        rejoinTransferTarget(self, self.turnContext.turnEndWpIx)
    end
end

function AIDriveStrategyFieldWorkCourse:startCourseToWorkStart(course)
    self.workStarter = StartRowOnly(self.vehicle, self, self.ppc, self.turnContext, course)
    self.state = self.states.DRIVING_TO_WORK_START_WAYPOINT
    self:raiseImplements()
    self.ppc:setShortLookaheadDistance()
    self:startCourse(self.workStarter:getCourse(), 1)
end

-----------------------------------------------------------------------------------------------------------------------
--- Static parameters (won't change while driving)
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:setAllStaticParameters()
    AIDriveStrategyCourse.setAllStaticParameters(self)
    self:setFrontAndBackMarkers()
    self.loweringDurationMs = AIUtil.findLoweringDurationMs(self.vehicle)
    self.fieldWorkerProximityController = FieldWorkerProximityController(self.vehicle, self.workWidth)
end

-----------------------------------------------------------------------------------------------------------------------
--- Dynamic parameters (may change while driving)
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:getTurnEndSideOffset(isHeadlandTurn)
    return 0
end

function AIDriveStrategyFieldWorkCourse:getTurnEndForwardOffset()
    return 0
end

function AIDriveStrategyFieldWorkCourse:getLoweringDurationMs()
    return self.loweringDurationMs
end

function AIDriveStrategyFieldWorkCourse:getImplementRaiseLate()
    return CpVehicleSettings.raiseLate(self.settings)
end

function AIDriveStrategyFieldWorkCourse:getImplementLowerEarly()
    if self.recovery and CpVehicleSettings.isSmartLower(self.settings) and
            (self.recovery.plan or self.recovery.coverage.profile) then return true end
    return CpVehicleSettings.lowerEarly(self.settings)
end

function AIDriveStrategyFieldWorkCourse:rememberWaypointToContinueFieldWork()
    -- A filtered execution cursor cannot index the ordinary assignment.
    if self.fieldWorkCourse.cpIndependentOnly or self.fieldWorkCourse.cpDemand and self.fieldWorkCourse.cpDemand.smart then return end
    local ix = self:getBestWaypointToContinueFieldWork()
    self.vehicle:rememberCpLastWaypointIx(ix)
end

function AIDriveStrategyFieldWorkCourse:getBestWaypointToContinueFieldWork()
    local bestKnownCurrentWpIx = self.fieldWorkCourse:getLastPassedWaypointIx() or self.fieldWorkCourse:getCurrentWaypointIx()
    if self.recovery then
        local r = self.recovery.rejoin
        local unconfirmed = r and r.pending and (r.from or r.origin) or self.unconfirmedEntryIx
        if unconfirmed then bestKnownCurrentWpIx = math.min(bestKnownCurrentWpIx, unconfirmed) end
        local pending = self.recovery.coverage:firstPendingIx()
        if pending then bestKnownCurrentWpIx = math.min(bestKnownCurrentWpIx, pending) end
    end
    -- after we return from a refill/unload, continue a bit before the point where we left to
    -- make sure not leaving any unworked patches
    local bestWpIx = self.fieldWorkCourse:getPreviousWaypointIxWithinDistanceOrToTurnEnd(bestKnownCurrentWpIx, 10)
    self:debug('Best return to fieldwork waypoint is %s (back from %d)', bestWpIx, bestKnownCurrentWpIx)
    return bestWpIx or bestKnownCurrentWpIx
end

function AIDriveStrategyFieldWorkCourse:setOffsetX()
    -- do nothing by default
end

function AIDriveStrategyFieldWorkCourse:updateFieldworkOffset(course)
    local curve = self.fieldArcs and self.fieldArcs:steering(course)
    if curve then
        course:setOffset(self.settings.toolOffsetX:getValue() + (self.aiOffsetX or 0), self.aiOffsetZ or 0, curve)
    else
        AIDriveStrategyCourse.updateFieldworkOffset(self, course)
    end
end

function AIDriveStrategyFieldWorkCourse:calculateTightTurnOffset()
    if self.fieldArcs and self.fieldArcs:steering(self.course) then
        self.tightTurnOffset = 0
        return
    end
    if self.course and self.course.waypoints then
        local ix = self.course:getCurrentWaypointIx()
        local n = self.course:getNumberOfWaypoints()
        local curWp = self.course.waypoints[ix]
        local widenedTurn
        if curWp and curWp.attributes and curWp.attributes.isIslandBypassWidened and curWp.attributes:isIslandBypassWidened() then
            widenedTurn = curWp.attributes.getIslandBypassWidenedTurn and curWp.attributes:getIslandBypassWidenedTurn() or 0
        elseif curWp and curWp.attributes and curWp.attributes.isIslandBypass and curWp.attributes:isIslandBypass() then
            for k = math.max(1, ix - 1), math.min(n, ix + 1) do
                local wp = self.course.waypoints[k]
                if wp and wp.attributes and wp.attributes.isIslandBypassWidened and wp.attributes:isIslandBypassWidened() then
                    widenedTurn = wp.attributes.getIslandBypassWidenedTurn and wp.attributes:getIslandBypassWidenedTurn() or 0
                    break
                end
            end
        end
        if widenedTurn ~= nil then
            -- Only suppress tightTurnOffset while turning WITH the widened island circle.
            -- When turning in the OPPOSITE direction (entering or re-merging onto the straight row),
            -- allow normal tightTurnOffset so towed implements straighten onto the row without triangular gaps!
            local oppositeMerge = false
            if widenedTurn ~= 0 and ix < n and self.course.getWaypointAngleDeg then
                local curDeg = self.course:getWaypointAngleDeg(ix)
                local nextDeg = self.course:getWaypointAngleDeg(ix + 1)
                if curDeg and nextDeg then
                    local dTurn = CpMathUtil.getDeltaAngle(math.rad(curDeg), math.rad(nextDeg))
                    if dTurn * widenedTurn < -math.rad(1.5) then
                        oppositeMerge = true
                    end
                end
            end
            if not oppositeMerge then
                self.tightTurnOffset = (4 * (self.tightTurnOffset or 0)) / 5
                if math.abs(self.tightTurnOffset) < 0.02 then self.tightTurnOffset = 0 end
                return
            end
        end
    end
    if self.state == self.states.WORKING or (self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT
            and not self.turnContext.forwardOnlyRecovery) then
        -- when rounding small islands or to start on a course with curves
        self.tightTurnOffset = AIUtil.calculateTightTurnOffset(self.vehicle, self.turningRadius, self.course,
                self.tightTurnOffset)
    else
        self.tightTurnOffset = 0
    end
end

--- Check resources separately from controller update restrictions. A missing
--- required seed/fertilizer supply must also be noticed while preparing/lowering.
function AIDriveStrategyFieldWorkCourse:getIsRequiredMaterialMissing()
    for _, controller in pairs(self.controllers) do
        if controller:getIsRequiredMaterialMissing() then
            return true
        end
    end
    return false
end

function AIDriveStrategyFieldWorkCourse:getIsMaterialCheckActive()
    return self.state == self.states.INITIAL or self.state == self.states.PREPARING or
        self.state == self.states.WAITING_FOR_LOWER or self.state == self.states.WAITING_FOR_LOWER_DELAYED or
        self.state == self.states.WORKING or self.state == self.states.MAKEUP or self.state == self.states.TURNING or
        self.state == self.states.DRIVING_TO_WORK_START_WAYPOINT
end

function AIDriveStrategyFieldWorkCourse:isWorking()
    return self.state == self.states.WORKING or self.state == self.states.MAKEUP or self.state == self.states.TURNING
end

--- Gets the current ridge marker state.
function AIDriveStrategyFieldWorkCourse:getRidgeMarkerState()
    return self.course:getRidgeMarkerState(self.ppc:getCurrentWaypointIx()) or 0
end

function AIDriveStrategyFieldWorkCourse:showAllInfo(note, ...)
    self:debug('%s: work width %.1f, turning radius %.1f, front marker %.1f, back marker %.1f',
            string.format(note, ...), self.workWidth, self.turningRadius, self.frontMarkerDistance, self.backMarkerDistance)
    self:debug(' - map: %s, field %s', g_currentMission.missionInfo.mapTitle,
            CpFieldUtil.getFieldNumUnderVehicle(self.vehicle))
    for _, implement in pairs(self.vehicle:getAttachedImplements()) do
        self:debug(' - %s', CpUtil.getName(implement.object))
    end
end

--- Updates the status variables.
---@param status CpStatus
function AIDriveStrategyFieldWorkCourse:updateCpStatus(status)
    ---@type Course
    if self.fieldWorkCourse then
        local ix = self.fieldWorkCourse:getCurrentWaypointIx()
        local numWps = self.fieldWorkCourse:getNumberOfWaypoints()
        status:setWaypointData(ix, numWps, self.remainingTime:getText())
    end
end

function AIDriveStrategyFieldWorkCourse:isTurnOnFieldActive()
    return self.settings.turnOnField:getValue()
end

-----------------------------------------------------------------------------------------------------------------------
--- Convoy management
-----------------------------------------------------------------------------------------------------------------------
function AIDriveStrategyFieldWorkCourse:getProgress()
    local progress, ix, done = self.fieldWorkCourse:getProgress()
    if done and not self:isDone() then
        -- The main route is exhausted but verified makeup is still pending.
        return math.min(progress, 0.99), ix, false
    end
    return progress, ix, done
end

function AIDriveStrategyFieldWorkCourse:isDone()
    if self.demand then return self.demand.verified == true end
    if self.recovery then
        return not self.recovery.plan and self.recovery.coverage:pendingCount() == 0 and
                self.fieldWorkCourse:getLastPassedWaypointIx() == self.fieldWorkCourse:getNumberOfWaypoints()
    end
    return self.fieldWorkCourse:getCurrentWaypointIx() == self.fieldWorkCourse:getNumberOfWaypoints()
end

function AIDriveStrategyFieldWorkCourse:getFieldWorkProximity(node)
    return self.fieldWorkerProximityController:getFieldWorkProximity(node)
end

-----------------------------------------------------------------------------------------------------------------------
--- Overwrite implement functions, to enable a different cp functionality compared to giants fieldworker.
--- TODO: might have to find a better solution for these kind of problems.
-----------------------------------------------------------------------------------------------------------------------
local function emptyFunction(object, superFunc, ...)
    local rootVehicle = object.rootVehicle
    if rootVehicle.getJob then
        if rootVehicle:getIsCpActive() then
            return
        end
    end
    return superFunc(object, ...)
end
--- Makes sure the automatic work width isn't being reset.
VariableWorkWidth.onAIFieldWorkerStart = Utils.overwrittenFunction(VariableWorkWidth.onAIFieldWorkerStart, emptyFunction)
VariableWorkWidth.onAIImplementStart = Utils.overwrittenFunction(VariableWorkWidth.onAIImplementStart, emptyFunction)

-- TODO 25
-- This seems to be called when the Giants AI is done generating a field course, but we don't want the stock
-- AI to do anything when the course is loaded, so we just return if the vehicle is a CP vehicle.
local function noOpWhenCpActive(self, superFunc, ...)
    -- TODO this also comes when we just stopped a CP vehicle right after it was started
    if self.vehicle:getIsCpActive() then
        return
    end
    return superFunc(self, ...)
end
AIDriveStrategyFieldCourse.onFieldCourseLoadedCallback = Utils.overwrittenFunction(AIDriveStrategyFieldCourse.onFieldCourseLoadedCallback, noOpWhenCpActive)

-- TODO 25
-- The other thing messing us up is the delete() when we remove the Giants strategies in CpAITaskFieldWork,
-- because it triggers an AI end line event, raising all implements

AIDriveStrategyFieldCourse.delete = Utils.overwrittenFunction(AIDriveStrategyFieldCourse.delete, noOpWhenCpActive)
