--- Server-side gate for the road transfer, approach and field work tasks.
--- No drive strategy or implement startup events are installed during review.
---@class CpAITaskSmartResume : CpAITask
CpAITaskSmartResume = CpObject(CpAITask)

function CpAITaskSmartResume:start()
    self.markAsFinished = false
    CpAITask.start(self)
    self.approvedCourse = nil
    self.scanning, self.aborting, self.elapsed = false, false, 0
    if self.isServer then
        self.vehicle:setCruiseControlState(Drivable.CRUISECONTROL_STATE_OFF, true)
        self.vehicle:stopVehicle()
        self.vehicle:cpBrakeToStop()
    end
end

-- A generic task skip must never authorize a transfer to an unchecked field.
function CpAITaskSmartResume:skip()
end

function CpAITaskSmartResume:cancel()
    if self.scanning then
        self.scanning = false
        CpDemandSession.cancelResume(self)
    end
end

function CpAITaskSmartResume:stop(wasJobStopped)
    self:cancel()
    CpAITask.stop(self, wasJobStopped)
end

function CpAITaskSmartResume:delete()
    self:cancel()
end

function CpAITaskSmartResume:isCurrentPlan()
    local course = self.approvedCourse
    return course and course.cpResume and course.cpDemand and course.cpDemand.owner == self and
            course == CpCourseManager.getSpec(self.vehicle).resumeCourse and self.vehicle:getFieldWorkCourse() == course
end

-- Called before each CP strategy is installed. Removing or replacing a
-- course during a road transfer must never expose the ordinary assignment
-- to a job that was authorized to work only the reviewed sections.
function CpAITaskSmartResume.checkHandoff(task, hasVines)
    task.invalidResume = nil
    if not task.isServer or not task.job.smartResumeActive then return true end
    local review = task.job.smartResumeTask
    if not hasVines and review:isCurrentPlan() and CpDemandSession.validate(task.vehicle, review.approvedCourse) then
        return true
    end
    -- Report the failure on update, outside the AI task installation stack.
    task.invalidResume, task.markAsFinished = true, false
    task.vehicle:cpBrakeToStop()
    CpAITask.start(task)
    return false
end

local function advance(self, dt)
    local vehicle = self.vehicle
    if self.job.restoredJob then return true, false, 'CP_resume_cancelled' end
    if self.elapsed > 600000 then return true, false, 'CP_resume_timeout' end
    if not AIUtil.isStopped(vehicle) then
        vehicle:cpBrakeToStop()
        if self.elapsed > 15000 then return true, false, 'CP_resume_uncertain' end
        return false
    end
    if not self.scanning then
        vehicle:updateAIFieldWorkerImplementData()
        self.scanning = true
        local started, key = CpDemandSession.beginResume(vehicle, self)
        if not started then return true, false, key end
        -- A manually operated tool may still be down or dispensing when
        -- the player starts the worker. Stop it before the first terrain read.
        for _, implement in pairs(vehicle:getAttachedAIImplements()) do
            implement.object:aiImplementEndLine()
        end
        vehicle:raiseStateChange(VehicleStateChange.AI_END_LINE)
        for _, tool in pairs(vehicle:getChildVehicles()) do
            if tool.spec_workArea and tool.spec_turnOnVehicle and tool:getIsTurnedOn() then
                tool:setIsTurnedOn(false)
                if tool:getIsTurnedOn() then return true, false, 'CP_resume_uncertain' end
            end
        end
        g_currentMission:showBlinkingWarning(g_i18n:getText('CP_resume_checking'), 4000)
    end
    return CpDemandSession.stepResume(self, dt)
end

function CpAITaskSmartResume:update(dt)
    if not self.isServer or not self.isRunning or self.isFinished or self.aborting then return end
    self.elapsed = self.elapsed + dt
    if self.vehicle.brake then self.vehicle:brake(1) end
    local ok, done, success, key = pcall(advance, self, dt)
    if not self.isRunning then return end
    if not ok then
        CpUtil.infoVehicle(self.vehicle, 'Smart resume stopped: %s', tostring(done))
        done, success, key = true, false, 'CP_resume_uncertain'
    end
    if not done then return end
    if success then
        self.approvedCourse = CpCourseManager.getSpec(self.vehicle).resumeCourse
        if not self:isCurrentPlan() then success, key = false, 'CP_resume_uncertain' end
    end
    if success then
        -- The temporary plan now belongs to the job until its final stop.
        self.scanning, self.isFinished = false, true
        if key then g_currentMission:showBlinkingWarning(g_i18n:getText(key), 6000) end
    else
        self.aborting = true
        self:cancel()
        local message = AIMessageCpResume.new()
        message.reasonKey = key
        self.vehicle:stopCurrentAIJob(message)
    end
end
