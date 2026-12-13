--[[
    CourseGenerator settings
]]--

---@class CpCourseGeneratorSettings
CpCourseGeneratorSettings = {}

CpCourseGeneratorSettings.MOD_NAME = g_currentModName
CpCourseGeneratorSettings.SETTINGS_KEY = ".settings"
CpCourseGeneratorSettings.VINE_SETTINGS_KEY = ".vineSettings"
CpCourseGeneratorSettings.NAME = ".cpCourseGeneratorSettings"
CpCourseGeneratorSettings.SPEC_NAME = CpCourseGeneratorSettings.MOD_NAME .. CpCourseGeneratorSettings.NAME
CpCourseGeneratorSettings.KEY = "." .. CpCourseGeneratorSettings.MOD_NAME .. CpCourseGeneratorSettings.NAME

function CpCourseGeneratorSettings.initSpecialization()
	local schema = Vehicle.xmlSchemaSavegame
    --- Old save format
    CpSettingsUtil.registerXmlSchema(schema, 
        "vehicles.vehicle(?)"..CpCourseGeneratorSettings.KEY.."(?)")
    
    --- Normal course generator settings.
    CpSettingsUtil.registerXmlSchema(schema, 
        "vehicles.vehicle(?)"..CpCourseGeneratorSettings.KEY..CpCourseGeneratorSettings.SETTINGS_KEY.."(?)")
    
    --- Vine course generator settings.
    CpSettingsUtil.registerXmlSchema(schema, 
        "vehicles.vehicle(?)"..CpCourseGeneratorSettings.KEY..CpCourseGeneratorSettings.VINE_SETTINGS_KEY.."(?)")
    CpCourseGeneratorSettings.loadSettingsSetup()

    CpCourseGeneratorSettings.registerConsoleCommands()
end

function CpCourseGeneratorSettings.register(typeManager,typeName,specializations)
	if CpCourseGeneratorSettings.prerequisitesPresent(specializations) then
		typeManager:addSpecialization(typeName, CpCourseGeneratorSettings.SPEC_NAME)
	end
end

function CpCourseGeneratorSettings.prerequisitesPresent(specializations)
    return SpecializationUtil.hasSpecialization(CpAIWorker, specializations) 
end

function CpCourseGeneratorSettings.registerEvents(vehicleType)
 --   SpecializationUtil.registerEvent(vehicleType,"cpUpdateGui")
end

function CpCourseGeneratorSettings.registerEventListeners(vehicleType)	
	SpecializationUtil.registerEventListener(vehicleType, "onLoad", CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onUpdate", CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onLoadFinished",CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onCpUnitChanged", CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onReadStream", CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onWriteStream", CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onReadUpdateStream", CpCourseGeneratorSettings)
    SpecializationUtil.registerEventListener(vehicleType, "onWriteUpdateStream", CpCourseGeneratorSettings)
end
function CpCourseGeneratorSettings.registerFunctions(vehicleType)
    SpecializationUtil.registerFunction(vehicleType, 'getCourseGeneratorSettings', CpCourseGeneratorSettings.getSettings)
    SpecializationUtil.registerFunction(vehicleType, 'getCourseGeneratorSettingsTable', CpCourseGeneratorSettings.getSettingsTable)
    SpecializationUtil.registerFunction(vehicleType, 'getCpVineSettings', CpCourseGeneratorSettings.getCpVineSettings)
    SpecializationUtil.registerFunction(vehicleType, 'getCpVineSettingsTable', CpCourseGeneratorSettings.getCpVineSettingsTable)
    SpecializationUtil.registerFunction(vehicleType, 'validateCourseGeneratorSettings', CpCourseGeneratorSettings.validateSettings)
end

-- shortcut to access the spec
function CpCourseGeneratorSettings.getSpec(self)
    return self["spec_" .. CpCourseGeneratorSettings.SPEC_NAME]
end

--- Gets all settings.
---@return table
function CpCourseGeneratorSettings:getSettings()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return spec
end

--- Gets all settings.
---@return table
function CpCourseGeneratorSettings:getSettingsTable()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return spec.settings
end

-- Only an absent selector (e.g. legacy settings) implies a full-field request.
-- The selected scope applies to new generation, not to an already saved course.
function CpCourseGeneratorSettings.getWorkScope(settings)
    if not settings or not settings.workScope then return CpCourseGeneratorSettings.WORK_SCOPE_FULL end
    return settings.workScope:getValue()
end

--- Gets all vine settings.
---@return table
function CpCourseGeneratorSettings:getCpVineSettings()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return spec.vineSettings
end

--- Gets all settings.
---@return table
function CpCourseGeneratorSettings:getCpVineSettingsTable()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return spec.vineSettings.settings
end

function CpCourseGeneratorSettings:onLoad(savegame)
    local spec = CpCourseGeneratorSettings.getSpec(self) 
    spec.turningRadiusDirtyFlag = self:getNextDirtyFlag()

    --- Clones the generic settings to create different settings containers for each vehicle. 
    CpSettingsUtil.cloneSettingsTable(spec,CpCourseGeneratorSettings.settings,self,CpCourseGeneratorSettings)

    spec.vineSettings = {}
    --- Clones the generic settings to create different settings containers for each vehicle. 
    CpSettingsUtil.cloneSettingsTable(spec.vineSettings,CpCourseGeneratorSettings.vineSettings.settings,self,CpCourseGeneratorSettings)

    CpCourseGeneratorSettings.loadSettings(self,savegame)
end

-- Display the minimum conservatively so 10.04 m cannot yield a warning
-- comparing two identical 10.0 m labels. Planning keeps its exact value.
local function minimumRadiusText(radius)
    return AIParameterSettingList.getDistanceText(math.ceil(radius * 10) / 10)
end

-- Only change the per-vehicle labels. The setting's data table is shared by all vehicles.
local function updateTurningRadiusTexts(spec)
    if not spec.requiredTurningRadius then return end
    local requiredText = minimumRadiusText(spec.requiredTurningRadius)
    local mode, manual = spec.autoTurningRadius, spec.turningRadius
    mode.texts[2] = string.format('%s (%s)', mode.data.texts[2], requiredText)
    local warning = g_i18n:getText('CP_vehicle_courseGeneratorSetting_turningRadius_tooSmall')
    for i, radius in ipairs(manual.values) do
        local text = AIParameterSettingList.getDistanceText(radius)
        manual.texts[i] = radius < spec.requiredTurningRadius and string.format(warning, text, requiredText) or text
    end
end

-- AIUtil measures the whole attachment tree. GIANTS' getMaxToolRadius is server-only,
-- so clients use the server measurement instead of replacing it with a tractor-only estimate.
local function refreshTurningRadius(vehicle, spec)
    if vehicle.isServer or not spec.requiredTurningRadius then
        local radius = AIUtil.getTurningRadius(vehicle)
        if radius ~= spec.requiredTurningRadius then
            spec.requiredTurningRadius = radius
            updateTurningRadiusTexts(spec)
            if vehicle.isServer then
                vehicle:raiseDirtyFlags(spec.turningRadiusDirtyFlag)
            end
        end
    end
    return spec.requiredTurningRadius
end

function CpCourseGeneratorSettings.refreshRadiusForDisplay(vehicle)
    local spec = CpCourseGeneratorSettings.getSpec(vehicle)
    refreshTurningRadius(vehicle, spec)
    updateTurningRadiusTexts(spec)
end

-- Specialized layouts keep the old count and corner controls without changing
-- the automatic preferences saved for ordinary fields.
local function usesSpecialHeadlandLayout(settings)
    return settings.multiTools:getValue() > 1 or settings.narrowField:getValue()
end

function CpCourseGeneratorSettings.isAutoHeadlandCount(settings)
    return settings.autoHeadlandCount:getValue() and not usesSpecialHeadlandLayout(settings)
end

local function updateHeadlandCountText(settings)
    local mode = settings.autoHeadlandCount
    local estimate, result = settings.headlandEstimate, settings.headlandResult
    if estimate and result then
        mode.texts[2] = string.format(mode:getSubText("validated"), estimate, result.total)
    elseif estimate then
        mode.texts[2] = string.format(mode:getSubText("estimate"), estimate)
    else
        mode.texts[2] = mode.data.texts[2]
    end
end

-- The estimate and the field-specific outcome are local, transient UI data.
-- Never write them into numberOfHeadlands, which also stores an intentional zero.
function CpCourseGeneratorSettings.setHeadlandResult(vehicle, settings, rig, total)
    settings.headlandEstimate = rig and rig.count
    settings.headlandResult = nil
    if rig and total ~= nil then
        settings.headlandResult = {
            signature = rig.signature, total = total, polygon = vehicle:cpGetFieldPolygon()
        }
    end
    updateHeadlandCountText(settings)
end

function CpCourseGeneratorSettings.refreshHeadlandEstimate(vehicle)
    local settings = CpCourseGeneratorSettings.getSpec(vehicle)
    if not CpCourseGeneratorSettings.isAutoHeadlandCount(settings) then
        CpCourseGeneratorSettings.setHeadlandResult(vehicle, settings, nil, nil)
        return
    end
    local rig = CpHeadlandPlanner.measure(vehicle, settings)
    local result = settings.headlandResult
    if result and (not rig or result.signature ~= rig.signature or vehicle:cpIsFieldBoundaryDetectionRunning()
            or result.polygon ~= vehicle:cpGetFieldPolygon()) then
        settings.headlandResult = nil
    end
    settings.headlandEstimate = rig and rig.count
    updateHeadlandCountText(settings)
end

-- DETACH can fire before the old tool has been removed from the root's child list.
function CpCourseGeneratorSettings.requestTurningRadiusUpdate(object)
    local vehicle = object.rootVehicle or object
    local spec = CpCourseGeneratorSettings.getSpec(vehicle)
    if spec then
        spec.turningRadiusUpdateLoop = g_updateLoopIndex
    end
end

--- Apply automatic measurements after everything is loaded.
function CpCourseGeneratorSettings:onLoadFinished()
    CpCourseGeneratorSettings.setAutomaticWorkWidthAndOffset(self, nil, true)
    refreshTurningRadius(self, CpCourseGeneratorSettings.getSpec(self))
end

--- Resets the work width to a saved value after all implements are loaded and attached.
function CpCourseGeneratorSettings:onUpdate(savegame)
    if self.propertyState == VehiclePropertyState.SHOP_CONFIG then 
        return
    end
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    if not spec.finishedFirstUpdate then
        spec.workWidth:resetToLoadedValue()
    end
    if not spec.finishedFirstUpdate or
            (spec.turningRadiusUpdateLoop and spec.turningRadiusUpdateLoop ~= g_updateLoopIndex) then
        spec.turningRadiusUpdateLoop = nil
        refreshTurningRadius(self, spec)
        -- On first update the saved work width and attachments are both available.
        CpCourseGeneratorSettings.refreshHeadlandEstimate(self)
    end
    spec.finishedFirstUpdate = true
end

function CpCourseGeneratorSettings:onReadStream(streamId, connection)
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    for i, setting in ipairs(spec.settings) do 
        setting:readStream(streamId, connection)
    end
    if connection:getIsServer() then
        spec.requiredTurningRadius = streamReadFloat32(streamId)
        updateTurningRadiusTexts(spec)
        CpCourseGeneratorSettings.refreshHeadlandEstimate(self)
    end
end

function CpCourseGeneratorSettings:onWriteStream(streamId, connection)
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    for i, setting in ipairs(spec.settings) do 
        setting:writeStream(streamId, connection)
    end
    if not connection:getIsServer() then
        -- A client can join during a deferred attachment refresh.
        streamWriteFloat32(streamId, AIUtil.getTurningRadius(self))
    end
end

function CpCourseGeneratorSettings:onWriteUpdateStream(streamId, connection, dirtyMask)
    local spec = CpCourseGeneratorSettings.getSpec(self)
    if not connection:getIsServer() and streamWriteBool(streamId, bitAND(dirtyMask, spec.turningRadiusDirtyFlag) ~= 0) then
        streamWriteFloat32(streamId, spec.requiredTurningRadius or AIUtil.getTurningRadius(self))
    end
end

function CpCourseGeneratorSettings:onReadUpdateStream(streamId, timestamp, connection)
    if connection:getIsServer() and streamReadBool(streamId) then
        local spec = CpCourseGeneratorSettings.getSpec(self)
        spec.requiredTurningRadius = streamReadFloat32(streamId)
        updateTurningRadiusTexts(spec)
        CpCourseGeneratorSettings.refreshHeadlandEstimate(self)
    end
end

function CpCourseGeneratorSettings:isManualTurningRadiusVisible()
    return not CpCourseGeneratorSettings.getSpec(self).autoTurningRadius:getValue()
end

function CpCourseGeneratorSettings:isHeadlandCountModeVisible()
    return not usesSpecialHeadlandLayout(CpCourseGeneratorSettings.getSpec(self))
end

function CpCourseGeneratorSettings:isManualHeadlandCountVisible()
    return not CpCourseGeneratorSettings.isAutoHeadlandCount(CpCourseGeneratorSettings.getSpec(self))
end

function CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode(settings)
    if usesSpecialHeadlandLayout(settings) then
        return CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL
    end
    return settings.headlandCornerMode:getValue()
end

function CpCourseGeneratorSettings:isHeadlandCornerModeVisible()
    local settings = CpCourseGeneratorSettings.getSpec(self)
    return CpCourseGeneratorSettings.hasHeadlandsSelected(self) and not usesSpecialHeadlandLayout(settings)
end

function CpCourseGeneratorSettings:areManualHeadlandCornersVisible()
    local settings = CpCourseGeneratorSettings.getSpec(self)
    -- The two-sided generator joins its own headland blocks. Only the multi-vehicle
    -- layout still uses both manual values, even if the single-vehicle mode is Auto.
    if not CpCourseGeneratorSettings.hasHeadlandsSelected(self) then return false end
    if settings.multiTools:getValue() > 1 then return true end
    return not settings.narrowField:getValue() and
            settings.headlandCornerMode:getValue() == CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL
end

function CpCourseGeneratorSettings:isRowsToSkipVisible()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    local rowPatternNumber = spec.centerMode:getValue()
    return rowPatternNumber == CourseGenerator.RowPattern.ALTERNATING
end

function CpCourseGeneratorSettings:isNumberOfCirclesVisible()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    local rowPatternNumber = spec.centerMode:getValue()
    return rowPatternNumber == CourseGenerator.RowPattern.RACETRACK
end

function CpCourseGeneratorSettings:isRowsPerLandVisible()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    local rowPatternNumber = spec.centerMode:getValue()
    return rowPatternNumber == CourseGenerator.RowPattern.LANDS
end

function CpCourseGeneratorSettings:isSpiralFromInsideVisible()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    local rowPatternNumber = spec.centerMode:getValue()
    return rowPatternNumber == CourseGenerator.RowPattern.SPIRAL
end

function CpCourseGeneratorSettings:isManualRowAngleVisible()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return spec.autoRowAngle:getValue() == false
end

--- Makes sure the automatic work width gets recalculated after the variable work width was changed by the user.
function CpCourseGeneratorSettings.onVariableWorkWidthSectionChanged(object)
    CpVehicleSettings.requestWorkWidthUpdate(object, true)
end
VariableWorkWidth.updateSections = Utils.appendedFunction(VariableWorkWidth.updateSections,CpCourseGeneratorSettings.onVariableWorkWidthSectionChanged)

--- For fertilizer/lime spreaders the spray mode also changes the AI base setup
--- and may disable variable sections. Observe the completed GIANTS mode change.
function CpCourseGeneratorSettings.onSprayTypeChanged(object, activeSprayType)
    if activeSprayType ~= nil then
        CpVehicleSettings.requestWorkWidthUpdate(object, false)
    end
end
Sprayer.onSprayTypeChange = Utils.appendedFunction(Sprayer.onSprayTypeChange,
    CpCourseGeneratorSettings.onSprayTypeChanged)

function CpCourseGeneratorSettings:setAutomaticWorkWidthAndOffset(setting, noEventSend)
    CpVehicleSettings.updateAutomaticWorkWidthAndOffset(self, nil, noEventSend)
end

-- Only an explicit reset changes the manual value. Never round the automatic radius
-- to a list item or cap it at the maximum of the manual selector.
function CpCourseGeneratorSettings:setDefaultTurningRadius(setting, noEventSend)
    local required = refreshTurningRadius(self, CpCourseGeneratorSettings.getSpec(self))
    setting:setValue(CpMathUtil.clamp(math.ceil(required), setting.data.min, setting.data.max), noEventSend)
end

function CpCourseGeneratorSettings.getEffectiveTurningRadius(vehicle, settings)
    local required = refreshTurningRadius(vehicle, settings)
    if settings.autoTurningRadius:getValue() then
        return required
    end
    local manual = settings.turningRadius:getValue()
    if manual < required then
        CpUtil.infoVehicle(vehicle, 'Manual course radius %.2f m is below the required %.2f m', manual, required)
        if vehicle.isClient then
            g_currentMission:showBlinkingWarning(string.format(
                g_i18n:getText('CP_vehicle_courseGeneratorSetting_turningRadius_warning'),
                AIParameterSettingList.getDistanceText(manual), minimumRadiusText(required)), 5000)
        end
    end
    return manual
end

--- Loads the generic settings setup from an xmlFile.
function CpCourseGeneratorSettings.loadSettingsSetup()
    local filePath = Utils.getFilename("config/CourseGeneratorSettingsSetup.xml", g_Courseplay.BASE_DIRECTORY)
    CpSettingsUtil.loadSettingsFromSetup(CpCourseGeneratorSettings,filePath)
    CpCourseGeneratorSettings.vineSettings = {}
    filePath = Utils.getFilename("config/VineCourseGeneratorSettingsSetup.xml", g_Courseplay.BASE_DIRECTORY)
    CpSettingsUtil.loadSettingsFromSetup(CpCourseGeneratorSettings.vineSettings,filePath)
end

function CpCourseGeneratorSettings.getSettingSetup()
    return CpCourseGeneratorSettings.settingsBySubTitle, 
        CpCourseGeneratorSettings.pageTitle
end

function CpCourseGeneratorSettings.getVineSettingSetup(vehicle)
    return CpCourseGeneratorSettings.vineSettings.settingsBySubTitle,
        CpCourseGeneratorSettings.vineSettings.pageTitle
end

-- Old saves can store settings directly on the specialization or under .settings.
-- Check names in both formats: legacy index-only entries do not set loadedValue.
-- Migrate the total count and the corner controls independently. A saved zero
-- count or disabled sharpening is still a manual preference.
local function migrateHeadlandSettings(spec, xmlFile, baseKey)
    local saved = {}
    local function inspect(_, key)
        local name = xmlFile:getValue(key .. "#name")
        if name then saved[name] = true end
    end
    xmlFile:iterate(baseKey, inspect)
    xmlFile:iterate(baseKey .. CpCourseGeneratorSettings.SETTINGS_KEY, inspect)
    if saved.numberOfHeadlands and not saved.autoHeadlandCount then
        spec.autoHeadlandCount:setValue(false, true)
    end
    if (saved.sharpenCorners or saved.headlandsWithRoundCorners) and not saved.headlandCornerMode then
        spec.headlandCornerMode:setValue(CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL, true)
    end
end

function CpCourseGeneratorSettings:loadSettings(savegame)
    if savegame == nil or savegame.resetVehicles then return end
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    --- Old save format
	savegame.xmlFile:iterate(savegame.key..CpCourseGeneratorSettings.KEY, function (ix, key)
		local name = savegame.xmlFile:getValue(key.."#name")
        local setting = spec[name] or spec.vineSettings[name]
        if setting then
            setting:loadFromXMLFile(savegame.xmlFile, key)
            CpUtil.debugVehicle(CpUtil.DBG_HUD,self,"Loaded setting: %s, value:%s, key: %s",setting:getName(),setting:getValue(),key)
        end
    end)

    --- Loads the normal course generator settings.
    CpSettingsUtil.loadFromXmlFile(spec, savegame.xmlFile, 
                        savegame.key .. CpCourseGeneratorSettings.KEY ..  CpCourseGeneratorSettings.SETTINGS_KEY, self)

    if spec.autoHeadlandCount.loadedValue == nil or spec.headlandCornerMode.loadedValue == nil then
        migrateHeadlandSettings(spec, savegame.xmlFile, savegame.key .. CpCourseGeneratorSettings.KEY)
    end

    --- Loads the vine course generator settings.
    CpSettingsUtil.loadFromXmlFile(spec.vineSettings, savegame.xmlFile, 
                        savegame.key .. CpCourseGeneratorSettings.KEY .. CpCourseGeneratorSettings.VINE_SETTINGS_KEY, self)
end

function CpCourseGeneratorSettings:saveToXMLFile(xmlFile, baseKey, usedModNames)
    local spec = CpCourseGeneratorSettings.getSpec(self)  

    --- Saves the normal course generator settings.
    CpSettingsUtil.saveToXmlFile(spec.settings, xmlFile, 
    baseKey .. CpCourseGeneratorSettings.SETTINGS_KEY, self, nil)

    --- Saves the vine course generator settings.
    CpSettingsUtil.saveToXmlFile(spec.vineSettings.settings, xmlFile, 
    baseKey .. CpCourseGeneratorSettings.VINE_SETTINGS_KEY, self, nil)

end

--- Callback raised by a setting and executed as an vehicle event.
---@param callbackStr string event to be raised
---@param setting AIParameterSettingList setting that raised the callback.
function CpCourseGeneratorSettings:raiseCallback(callbackStr, setting, ...)
    SpecializationUtil.raiseEvent(self, callbackStr, setting, ...)
end

function CpCourseGeneratorSettings:raiseDirtyFlag(setting)
    CourseGeneratorSettingsEvent.sendEvent(self, setting)
end 

function CpCourseGeneratorSettings:validateSettings()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    for i,setting in ipairs(spec.settings) do 
        setting:refresh()
    end
    for i,setting in ipairs(spec.vineSettings.settings) do 
        setting:refresh()
    end
    updateTurningRadiusTexts(spec)
    updateHeadlandCountText(spec)
end

function CpCourseGeneratorSettings:onCpUnitChanged()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    for i,setting in ipairs(spec.settings) do 
        setting:validateTexts()
    end
    for i,setting in ipairs(spec.vineSettings.settings) do 
        setting:validateTexts()
    end
    updateTurningRadiusTexts(spec)
end

------------------------------------------------------------------------------------------------------------------------
--- Callbacks for the settings to manipulate the gui elements.
------------------------------------------------------------------------------------------------------------------------
function CpCourseGeneratorSettings:hasMoreThenOneVehicle()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return spec.multiTools:getValue() > 1
end

function CpCourseGeneratorSettings:hasHeadlandsSelected()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    return CpCourseGeneratorSettings.isAutoHeadlandCount(spec) or spec.numberOfHeadlands:getValue() > 0
end

function CpCourseGeneratorSettings:isNarrowFieldEnabled()
    local spec = CpCourseGeneratorSettings.getSpec(self)
    -- Keep the way back to ordinary fields visible even if the stored manual count is 0.
    return spec.multiTools:getValue() == 1 and
            (spec.narrowField:getValue() or CpCourseGeneratorSettings.hasHeadlandsSelected(self))
end

function CpCourseGeneratorSettings:canStartOnRows()
    local spec = CpCourseGeneratorSettings.getSpec(self)  
    -- start on rows does not work for narrow field patterns
    return CpCourseGeneratorSettings.hasHeadlandsSelected(self) and not spec.narrowField:getValue()
end

--- Only show the work width, if the bale finder can't be started.
function CpCourseGeneratorSettings:isWorkWidthSettingVisible()
    return not self:getCanStartCpBaleFinder()
end

--- Generates speed setting values up to the max possible speed.
function CpCourseGeneratorSettings:generateWorkWidthSettingValuesAndTexts(setting) 
    --- Disabled for now!!
    local workWidth = WorkWidthUtil.getAutomaticWorkWidthAndOffset(self)
    local maxWorkWidth = math.max(setting.data.max, workWidth + 5)
    local values, texts = {}, {}
    for i = setting.data.min, maxWorkWidth, setting.data.incremental do 
        table.insert(values, i)
        table.insert(texts, i)
    end
    return values, texts
end

---------------------------------------------
--- Console Commands
---------------------------------------------

function CpCourseGeneratorSettings.registerConsoleCommands()
    g_consoleCommands:registerConsoleCommand("cpSettingsPrintGenerator",
        "Prints the course generator settings or a given setting", 
        "consoleCommandPrintSetting", CpCourseGeneratorSettings)
end

--- Either prints all settings or a desired setting by the name or index in the setting table.
---@param name any
function CpCourseGeneratorSettings:consoleCommandPrintSetting(name)
    local vehicle = CpUtil.getCurrentVehicle()
    if not vehicle then 
        CpUtil.info("Not entered a valid vehicle!")
        return
    end
    local spec = CpCourseGeneratorSettings.getSpec(vehicle) 
    if not spec then 
        CpUtil.infoVehicle(vehicle, "has no course generator settings!")
        return
    end
    if name == nil then 
        CpUtil.infoVehicle(vehicle,"%d Course generator settings printed", #spec.settings)
        return
    end
    local num = tonumber(name)
    if num then 
        CpUtil.infoVehicle(vehicle, tostring(spec.settings[num]))
        return
    end
    CpUtil.infoVehicle(vehicle, tostring(spec[name]))
end
