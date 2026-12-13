
---@class CpAITaskDriveTo : CpAITask
CpAITaskDriveTo = CpObject(CpAITask)

function CpAITaskDriveTo:start()
    if not CpAITaskSmartResume.checkHandoff(self) then return end
    if self.isServer then
        self:debug('CP drive to task started')
        local strategy = AIDriveStrategyDriveToFieldWorkStart(self, self.job)
        strategy:setAIVehicle(self.vehicle, self.job:getCpJobParameters())
        self.vehicle:startCpWithStrategy(strategy)
    end
    CpAITask.start(self)
end

function CpAITaskDriveTo:update(dt)
    if self.invalidResume then self.vehicle:stopCurrentAIJob(AIMessageCpDemandChanged.new()) end
end

function CpAITaskDriveTo:stop(wasJobStopped)
    if self.isServer and not self.invalidResume then
        self:debug('CP drive to task stopped')
        self.vehicle:stopCpDriver(wasJobStopped)
    end
    CpAITask.stop(self)
end
