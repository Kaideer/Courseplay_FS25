--- AI job derived of CpAIJob.
if CpAIJobFieldWork == nil then
    -- create class only on game load once, otherwise just overwrite the members, so the class can be reloaded without
    -- restarting the game
    ---@class CpAIJobFieldWork : CpAIJob
    CpAIJobFieldWork = CpObject(CpAIJob)
end
CpAIJobFieldWork.name = "FIELDWORK_CP"
CpAIJobFieldWork.jobName = "CP_job_fieldWork"
CpAIJobFieldWork.GenerateButton = "FIELDWORK_BUTTON"
function CpAIJobFieldWork:init(isServer)
    CpAIJob.init(self, isServer)
    self.foundVines = nil
    self.selectedFieldPlot = FieldPlot(true)
    self.selectedFieldPlot:setVisible(false)
    self.selectedFieldPlot:setBrightColor(true)
    self.courseGeneratorInterface = CourseGeneratorInterface()
end

function CpAIJobFieldWork:setupTasks(isServer)
    -- this will add a standard driveTo task to drive to the target position selected by the user
    CpAIJob.setupTasks(self, isServer)
    -- then we add our own driveTo task to drive from the target position to the waypoint where the
    -- fieldwork starts (first waypoint or the one we worked on last)
    self.attachHeaderTask = CpAITaskAttachHeader(isServer, self)
    self.smartResumeTask = CpAITaskSmartResume(isServer, self)
    self.driveToFieldWorkStartTask = CpAITaskDriveTo(isServer, self)
    self.fieldWorkTask = CpAITaskFieldWork(isServer, self)
end

function CpAIJobFieldWork:isSmartResume()
    -- Keep a running job independent of later changes to the HUD selector.
    if self.smartResumeActive ~= nil then return self.smartResumeActive end
    return self.cpJobParameters.startAt:getValue() == CpFieldWorkJobParameters.START_AT_SMART_RESUME
end

-- Only the transfer destination can be changed for a saved job. Keep the
-- player's manual field marker available when changing back to normal starts.
function CpFieldWorkJobParameters:isResumeFieldFixed()
    if not self.job or self.startAt:getValue() ~= CpFieldWorkJobParameters.START_AT_SMART_RESUME then
        return false
    end
    local vehicle = self.job:getVehicle()
    local course = vehicle and vehicle:getFieldWorkCourse()
    return course ~= nil and course.cpResume ~= nil
end

function CpFieldWorkJobParameters:onStartingPointChanged()
    if not self.job or self.job:getIsHudJob() or self.job.isRunning then return end
    local vehicle = self.job:getVehicle()
    if not vehicle then return end
    if self:isResumeFieldFixed() then
        local course = vehicle:getFieldWorkCourse()
        local record = course and course.cpResume
        local rx, rz = record and record.meta and tonumber(record.meta.x), record and record.meta and tonumber(record.meta.z)
        if not record or not rx or not rz then return end
        self.manualField = self.manualField or {self.fieldPosition:getPosition()}
        self.fieldPosition:setPosition(rx, rz)
        self.job.selectedFieldPlot:setVisible(record.polygon ~= nil)
        if record.polygon then self.job.selectedFieldPlot:setWaypoints(record.polygon) end
    elseif self.manualField then
        self.fieldPosition:setPosition(self.manualField[1], self.manualField[2])
        self.manualField = nil
        local field = vehicle:cpGetFieldPolygon()
        self.job.selectedFieldPlot:setVisible(field ~= nil)
        if field then self.job.selectedFieldPlot:setWaypoints(field) end
    end
end

function CpAIJobFieldWork:onPreStart()
    CpAIJob.onPreStart(self)
    self:removeTask(self.smartResumeTask)
    self:removeTask(self.driveToTask)
    self:removeTask(self.attachHeaderTask)
    self:removeTask(self.driveToFieldWorkStartTask)
    self:removeTask(self.fieldWorkTask)
    local vehicle = self:getVehicle()
    self.startFieldWorkCourse, self.startFieldWorkCourseIx = nil, nil
    local assigned = vehicle and vehicle:getFieldWorkCourse()
    if assigned then assigned.cpCoveragePreview = nil end
    self.smartResumeActive = nil
    self.smartResumeActive = self:isSmartResume()
    if self.smartResumeActive then
        -- Run even before the optional road transfer. The saved field may
        -- already be complete, or the attachment may belong to a new job.
        self.smartResumeTask:setVehicle(vehicle)
        self:addTask(self.smartResumeTask)
        if not self.isDirectStart and self.driveToTask.x ~= nil and not self:isTargetReached() then
            self:addTask(self.driveToTask)
        end
    else
        self:addTask(self.driveToTask)
    end
    if not self.smartResumeActive and vehicle and (AIUtil.hasCutterOnTrailerAttached(vehicle)
        or AIUtil.hasCutterAsTrailerAttached(vehicle)) then
        --- Only add the attach header task, if needed.
        self:addTask(self.attachHeaderTask)
    end
    self:addTask(self.driveToFieldWorkStartTask)
    self:addTask(self.fieldWorkTask)
end

function CpAIJobFieldWork:getStartTaskIndex()
    if self.smartResumeActive then return self.smartResumeTask.taskIndex end
    return CpAIJob.getStartTaskIndex(self)
end

function CpAIJobFieldWork:canContinueWork()
    if self.isServer and self.smartResumeActive and self.smartResumeTask.approvedCourse and
            not self.smartResumeTask:isCurrentPlan() then
        return false, AIMessageCpDemandChanged.new()
    end
    return CpAIJob.canContinueWork(self)
end

function CpAIJobFieldWork:setupJobParameters()
    CpAIJob.setupJobParameters(self)
    self:setupCpJobParameters(CpFieldWorkJobParameters(self))
end

function CpAIJobFieldWork:isFinishingAllowed(message)
    if self.smartResumeTask.isRunning then return true end
    local nextTaskIndex = self:getNextTaskIndex()
	if message:isa(AIMessageErrorOutOfFill) then
        --- At least one implement type needs to be refilled.

        local vehicle = self:getVehicle()
        local setting = vehicle:getCpSettings().refillOnTheField

        if setting:getValue() == CpVehicleSettings.REFILL_ON_FIELD_DISABLED then
            return true
        elseif setting:getValue() == CpVehicleSettings.REFILL_ON_FIELD_WAITING then
            if self.currentTaskIndex == self.fieldWorkTask.taskIndex then
                self.fieldWorkTask:setWaitingForRefillingActive()
            end
        elseif setting:getValue() == CpVehicleSettings.REFILL_ON_FIELD_ACTIVE then
            --- TODO_25 Add driving to trailer for refilling here and so on ..
            self.fieldWorkTask:skip()
        end
        return false
    end
    return CpAIJob.isFinishingAllowed(self, message)
end

function CpAIJobFieldWork:loadFromXMLFile(xmlFile, key)
    -- Loading the previous job restores the selection only. It is never
    -- permission to start the scan or move an unattended vehicle.
    self.restoredJob = true
    return CpAIJob.loadFromXMLFile(self, xmlFile, key)
end

---@param vehicle table
---@param mission table
---@param farmId number
---@param isDirectStart boolean disables the drive to by giants
---@param resetToVehiclePosition boolean resets the drive to target position by giants and the field position to the vehicle position.
function CpAIJobFieldWork:applyCurrentState(vehicle, mission, farmId, isDirectStart, resetToVehiclePosition)
    self.restoredJob = nil
    CpAIJob.applyCurrentState(self, vehicle, mission, farmId, isDirectStart)
    if resetToVehiclePosition then
        -- set the start and the field position to the vehicle's position (
        local x, _, z = getWorldTranslation(vehicle.rootNode)
        local dirX, _, dirZ = localDirectionToWorld(vehicle.rootNode, 0, 0, 1)
        local angle = MathUtil.getYRotationFromDirection(dirX, dirZ)

        self.cpJobParameters.startPosition:setPosition(x, z)
        self.cpJobParameters.startPosition:setAngle(angle)

        self.cpJobParameters.fieldPosition:setPosition(x, z)
    else
        local x, z = self.cpJobParameters.fieldPosition:getPosition()
        if x == nil or z == nil then
            -- Reopening the menu after the rig moved must not replace a
            -- selective task's boundary with the tractor's parking position.
            local course = vehicle:getFieldWorkCourse()
            if course and course.cpDemand and course.cpDemand.polygon == vehicle:cpGetFieldPolygon() then
                x, z = vehicle:cpGetFieldPosition()
            end
            if x == nil or z == nil then
                local px, _, pz = getWorldTranslation(vehicle.rootNode)
                x, z = px, pz
            end
            self.cpJobParameters.fieldPosition:setPosition(x, z)
        end
    end
    local fieldPolygon = vehicle:cpGetFieldPolygon()
    if fieldPolygon then
        -- if we already have a field polygon, show it
        self.selectedFieldPlot:setWaypoints(fieldPolygon)
        self.selectedFieldPlot:setVisible(true)
    end
    self.cpJobParameters:onStartingPointChanged()
end

function CpAIJobFieldWork:onFieldBoundaryDetectionFinished(vehicle, fieldPolygon, islandPolygons)
    -- An earlier preview can finish after the selector changed. Its field
    -- may be the parking place rather than the original work area.
    if self:isSmartResume() then return end
    if fieldPolygon then
        local x, z = vehicle:cpGetFieldPosition()
        self.foundVines = g_vineScanner:findVineNodesInField(fieldPolygon, x, z, self.customField ~= nil)
        self.vineScanError = g_vineScanner:getScanError()
        if self.vineScanError then
            self.selectedFieldPlot:setVisible(false)
            self:callFieldBoundaryDetectionFinishedCallback(false, self.vineScanError)
            return
        end
        if self.foundVines then
            CpUtil.debugVehicle(CpDebug.DBG_FIELDWORK, vehicle, "Found vine nodes, generating a vine field border.")
            fieldPolygon = g_vineScanner:getCourseGeneratorVertices(0, x, z)
        end
        self.selectedFieldPlot:setWaypoints(fieldPolygon)
        self.selectedFieldPlot:setVisible(true)
    else
        self.selectedFieldPlot:setVisible(false)
        self:callFieldBoundaryDetectionFinishedCallback(false, 'CP_error_field_detection_failed')
        return
    end
    self:callFieldBoundaryDetectionFinishedCallback(true)
end

function CpAIJobFieldWork:setValues()
    CpAIJob.setValues(self)
    local vehicle = self.vehicleParameter:getVehicle()
    self.smartResumeTask:setVehicle(vehicle)
    self.driveToFieldWorkStartTask:reset()
    self.driveToFieldWorkStartTask:setVehicle(vehicle)
    self.attachHeaderTask:setVehicle(vehicle)
    self.fieldWorkTask:setVehicle(vehicle)
end

--- Called when parameters change, scan field
---@param farmId number not used
function CpAIJobFieldWork:validate(farmId)
    local isValid, errorMessage = CpAIJob.validate(self, farmId)
    if not isValid then
        return isValid, errorMessage
    end
    local vehicle = self.vehicleParameter:getVehicle()

    if self:isSmartResume() then
        local usable, key = CpDemandSession.canResume(vehicle)
        if not usable then return false, g_i18n:getText(key or 'CP_resume_missing') end
        return true, ''
    end

    --- Only check the valid field boundary in the in game menu.
    if not self.isDirectStart then
        local isRunning
        isValid, isRunning, errorMessage = self:detectFieldBoundary()
        if not isValid and not isRunning then
            self:debug("no boundary and no field detection is running");
            return isValid, errorMessage
        end
        self.cpJobParameters:validateSettings()
    end

    if not vehicle:hasCpCourse() then
        return false, g_i18n:getText("CP_error_no_course")
    end
    local usable, key = CpDemandSession.validate(vehicle, vehicle:getFieldWorkCourse())
    if not usable then return false, g_i18n:getText(key) end
    return true, ''
end

function CpAIJobFieldWork:draw(map, isOverviewMap)
	CpAIJob.draw(self, map, isOverviewMap)
    if not isOverviewMap then
        if self.selectedFieldPlot then
            self.selectedFieldPlot:draw(map)
        end
    end
end

function CpAIJobFieldWork:getCanGenerateFieldWorkCourse()
    local vehicle = self:getVehicle()
    return vehicle and not self:isSmartResume() and not self.vineScanError and
            vehicle:cpGetFieldPolygon() ~= nil and not vehicle:cpIsFieldBoundaryDetectionRunning()
end

-- To pass an alignment course from the drive to fieldwork start to the fieldwork, so the
-- fieldwork strategy can continue the alignment course set up by the drive to fieldwork start strategy.
function CpAIJobFieldWork:setStartFieldWorkCourse(course, ix)
    self.startFieldWorkCourse = course
    self.startFieldWorkCourseIx = ix
end

function CpAIJobFieldWork:getStartFieldWorkCourse()
    return self.startFieldWorkCourse, self.startFieldWorkCourseIx
end

--- Is course generation allowed ?
function CpAIJobFieldWork:isCourseGenerationAllowed()
    local vehicle = self:getVehicle()
    --- Disables the course generation for bale loaders and wrappers.
    local baleFinderAllowed = vehicle and vehicle:getCanStartCpBaleFinder()
    return self:getCanGenerateFieldWorkCourse() and not baleFinderAllowed
end

function CpAIJobFieldWork:getCanStartJob()
    local vehicle = self:getVehicle()
    if self:isSmartResume() then return vehicle and CpDemandSession.canResume(vehicle) end
    return vehicle and vehicle:hasCpCourse() and CpDemandSession.validate(vehicle, vehicle:getFieldWorkCourse())
end

function CpAIJobFieldWork:updateCourseGeneration(dt)
    CpDemandSession.update(self.courseGeneratorInterface)
end

function CpAIJobFieldWork:cancelCourseGeneration()
    CpDemandSession.cancel(self.courseGeneratorInterface)
end

function CpAIJobFieldWork:getCourseGenerationProgress()
    return CpDemandSession.progress(self.courseGeneratorInterface)
end

--- Button callback to generate a field work course.
function CpAIJobFieldWork:onClickGenerateFieldWorkCourse(callback)
    local vehicle = self.vehicleParameter:getVehicle()
    local settings = vehicle:getCourseGeneratorSettings()

    local tx, tz = self.cpJobParameters.fieldPosition:getPosition()
    -- The scanner is shared between job previews. Refresh it for this vehicle before use.
    self.foundVines = g_vineScanner:findVineNodesInField(vehicle:cpGetFieldPolygon(), tx, tz, self.customField ~= nil)
    self.vineScanError = g_vineScanner:getScanError()
    if self.vineScanError then
        self:callFieldBoundaryDetectionFinishedCallback(false, self.vineScanError)
        callback(nil)
        return false
    end
    local ok, course
    if self.foundVines then
        if CpCourseGeneratorSettings.getWorkScope(settings) ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL then
            callback(nil, 'CP_demand_special')
            return false
        end
        local vineSettings = vehicle:getCpVineSettings()
        local vertices, width, startingPoint, rowAngleDeg = g_vineScanner:getCourseGeneratorVertices(
                vineSettings.vineCenterOffset:getValue(),
                tx, tz
        )
        if not vertices then
            self.vineScanError = g_vineScanner:getScanError()
            self:callFieldBoundaryDetectionFinishedCallback(false, self.vineScanError)
            callback(nil)
            return false
        end
        ok, course = self.courseGeneratorInterface:generateVineCourse(
                vertices,
                startingPoint,
                vehicle,
                width,
                CpCourseGeneratorSettings.getEffectiveTurningRadius(vehicle, settings),
                rowAngleDeg,
                vineSettings.vineRowsToSkip:getValue(),
                -- no multitools until we fix the generation for vines
                1,
                g_vineScanner:getLines(),
                vineSettings.vineCenterOffset:getValue())
        callback(course)
    else
        self.courseGeneratorInterface:startGeneration(
            { x = tx, z = tz },
            vehicle,
            settings,
            nil,
            callback,
            -- this button is only enabled if we already detected the field boundary, so use the existing polygons
            vehicle:cpGetFieldPolygon(),
            vehicle:cpGetIslandPolygons())
    end
    return true
end

function CpAIJobFieldWork:isPipeOnLeftSide(vehicle)
    local pipeObject = AIUtil.getImplementOrVehicleWithSpecialization(vehicle, Pipe)
    if pipeObject and SpecializationUtil.hasSpecialization(Combine, pipeObject.specializations) then
        --- The controller measures the pipe attributes on creation.
        local controller = PipeController(vehicle, pipeObject, true)
        local isPipeOnLeftSide = controller:isPipeOnTheLeftSide()
        controller:delete()
        return isPipeOnLeftSide
    else
        return true
    end
end

function CpAIJobFieldWork:getIsAvailableForVehicle(vehicle, cpJobsAllowed)
    return CpAIJob.getIsAvailableForVehicle(self, vehicle, cpJobsAllowed) and vehicle.getCanStartCpFieldWork and vehicle:getCanStartCpFieldWork() -- TODO_25
end

--- Ugly hack to fix a mp problem from giants, where the helper is not always reset correctly on the client side.
function CpAIJobFieldWork:stop(aiMessage)
    local vehicle = self.vehicleParameter:getVehicle()
    CpAIJob.stop(self, aiMessage)

    if self.smartResumeActive and self.isServer and vehicle then
        self.smartResumeTask:cancel()
        CpDemandSession.endResume(vehicle, self.smartResumeTask)
        self.smartResumeTask.approvedCourse = nil
    end
    self.smartResumeActive = nil
    if vehicle and vehicle.spec_aiFieldWorker.isActive then
        vehicle.spec_aiFieldWorker.isActive = false
    end
end

function CpAIJobFieldWork:hasFoundVines()
    return self.foundVines
end

function CpAIJobFieldWork:setStartPosition(startPosition)
    if self.fieldWorkTask then
        self.fieldWorkTask:setStartPosition(startPosition)
    end
end

--- Gets the additional task description shown.
function CpAIJobFieldWork:getDescription()
	local desc = CpAIJob.getDescription(self)
	local currentTask = self:getTaskByIndex(self.currentTaskIndex)
    if currentTask == self.smartResumeTask then
        local progress = CpDemandSession.progress(self.smartResumeTask)
        local percent = progress and string.format('%d%% ', math.max(0, math.min(99, math.floor(100*progress)))) or ''
        desc = desc .. " - " .. percent .. g_i18n:getText("CP_resume_checking")
    elseif currentTask == self.driveToTask then
		desc = desc .. " - " .. g_i18n:getText("ai_taskDescriptionDriveToField")
	elseif currentTask == self.fieldWorkTask then
		desc = desc .. " - " .. g_i18n:getText("ai_taskDescriptionFieldWork")
	elseif currentTask == self.attachHeaderTask then
		desc = desc .. " - " .. g_i18n:getText("CP_ai_taskDescriptionAttachHeader")
	end
	return desc
end
