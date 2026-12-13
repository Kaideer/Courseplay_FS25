--- This is the interface provided to Courseplay
-- Wraps the CourseGenerator which does not depend on the CP or Giants code.
-- all course generator related code dependent on CP/Giants functions go here
---@class CourseGeneratorInterface
CourseGeneratorInterface = CpObject()

function CourseGeneratorInterface:init()
    self.logger = Logger('CourseGeneratorInterface', Logger.level.debug, CpDebug.DBG_COURSES)
    self.generatedCourse = nil
end

--- Start generating a normal (non-vine) fieldwork course, with field boundary and island detection
---@param startPosition table {x, z}
---@param vehicle table
---@param settings CpCourseGeneratorSettings
---@param object table|nil optional object with callback
---@param onFinishedFunc function callback function to call when finished: onFinishedFunc([object,] course) where
--- course may be nil on failure
function CourseGeneratorInterface:startGenerationWithDetection(startPosition, vehicle, settings, object, onFinishedFunc)
    self.startPosition = startPosition
    self.vehicle = vehicle
    self.settings = settings
    self.initialScope = CpCourseGeneratorSettings.getWorkScope(settings)
    self.object = object
    self.onFinishedFunc = onFinishedFunc
    vehicle:cpDetectFieldBoundary(startPosition.x, startPosition.z, self, self.onFieldDetectionFinished)
end

--- Start generating a normal (non-vine) fieldwork course, with field boundary and islands already detected
---@param startPosition table {x, z}
---@param vehicle table
---@param settings CpCourseGeneratorSettings
---@param object table|nil optional object with callback
---@param onFinishedFunc function callback function to call when finished: onFinishedFunc([object,] course) where
--- course may be nil on failure
---@param fieldPolygon table [{x, z}] field boundary polygon
---@param islandPolygons table [[{x, z}]] island polygons
function CourseGeneratorInterface:startGeneration(startPosition, vehicle, settings, object, onFinishedFunc,
                                                  fieldPolygon, islandPolygons)
    self.vehicle = vehicle
    self.object = object
    self.onFinishedFunc = onFinishedFunc
    local ok, request, reason = pcall(CpDemandSession.prepare, self, vehicle, settings, fieldPolygon, islandPolygons)
    if not ok or not request then
        if not ok then self.logger:warning(vehicle, 'State reader unavailable: %s', tostring(request)) end
        self:triggerCallback(nil, 'CP_demand_' .. (reason or 'unknown'))
        return
    end
    local course = request.source
    if not course then
        -- Publish only when the cancellable coverage review is complete.
        ok, course = self:generate(fieldPolygon, startPosition, vehicle, settings, islandPolygons, true)
        if not ok then
            self:triggerCallback(nil, not request.full and 'CP_demand_invalid' or nil)
            return
        end
    end
    if request.full then
        local started, pending = pcall(CpDemandSession.startFull, self, vehicle, settings, course,
                fieldPolygon, islandPolygons)
        if not started or not pending then
            self:setCourse(vehicle,course)
            self:triggerCallback(course,not started and 'CP_coverage_unavailable' or nil)
        end
    else
        local started, err = pcall(CpDemandSession.start, request, course)
        if not started then
            self.logger:warning(vehicle, 'Cannot start demand scan: %s', tostring(err))
            self:triggerCallback(nil, 'CP_demand_unknown')
        end
    end
end

function CourseGeneratorInterface:onFieldDetectionFinished(vehicle, fieldPolygon, islandPolygons)
    if not vehicle or vehicle ~= self.vehicle or vehicle.isDeleted or not self.settings then
        return
    end
    if self.initialScope ~= CpCourseGeneratorSettings.getWorkScope(self.settings) then
        self:triggerCallback(nil, 'CP_demand_changed')
        return
    end
    if fieldPolygon == nil then
        self.logger:error(vehicle, "Field detection at x = %.1f, z = %.1f failed, can't generate",
                self.startPosition.x, self.startPosition.z)
        self:triggerCallback(nil)
        return
    end
    self.logger:info(vehicle, "Field detection finished, now start generating course")
    self:startGeneration(self.startPosition, vehicle, self.settings, self.object, self.onFinishedFunc,
            fieldPolygon, islandPolygons)
end

function CourseGeneratorInterface:triggerCallback(...)
    if self.object and self.onFinishedFunc then
        self.onFinishedFunc(self.object, ...)
    elseif self.onFinishedFunc then
        self.onFinishedFunc(...)
    end
end

-- The selected radius controls the shape. Use the physical minimum as well
-- when estimating the room needed for a maneuver, even in manual radius mode.
local function configureHeadlandCorners(context, settings, rig, routeCheck)
    if context.nHeadlands == 0 then
        return
    end
    local mode = CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode(settings)
    if not rig or mode == CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL then
        context:setSharpenCorners(settings.sharpenCorners:getValue())
        context:setHeadlandsWithRoundCorners(settings.headlandsWithRoundCorners:getValue())
        return
    end
    -- Neither hidden manual control is consulted or overwritten here.
    context.cornerPolicy = {
        preferSharp = mode == CpCourseGeneratorSettings.HEADLAND_CORNER_PREFER_SHARP,
        checkBends = (mode == CpCourseGeneratorSettings.HEADLAND_CORNER_AUTO or
                mode == CpCourseGeneratorSettings.HEADLAND_CORNER_PREFER_SHARP) and
            routeCheck and routeCheck:canCheckBends(),
        width = context:getHeadlandWorkingWidth(),
        towLength = rig.towLength,
        requiredRadius = rig.requiredRadius,
        canReverse = rig.canReverse,
        routeCheck = routeCheck
    }
end

-- Evaluate the final, connected work path after island bypasses but before
-- conversion to waypoints. A group's other vehicles may have different tools.
local function checkWorkPath(generated, vehicle, settings, check)
    local multi = settings.multiTools:getValue() > 1
    if multi then
        local lane = vehicle:getCpLaneOffsetSetting():getValue()
        for _, position, path in generated:pathIterator() do
            if position == lane then return check:review(path, false) end
        end
        return
    end
    return check:review(generated:getPath(), not settings.narrowField:getValue())
end

---@param fieldPolygon table [{x, z}]
---@param startPosition table {x, z}
---@param vehicle table
---@param settings CpCourseGeneratorSettings
---@param islandPolygons|nil table [[{x, z}]] island polygons
function CourseGeneratorInterface:generate(fieldPolygon,
                                           startPosition,
                                           vehicle,
                                           settings,
                                           islandPolygons,
                                           candidateOnly
)
    if not candidateOnly and CpCourseGeneratorSettings.getWorkScope(settings) ~= CpCourseGeneratorSettings.WORK_SCOPE_FULL then
        return false
    end
    CourseGenerator.clearDebugObjects()
    self.generatedCourse = nil
    if not fieldPolygon or #fieldPolygon < 3 then
        CpCourseGeneratorSettings.setHeadlandResult(vehicle, settings, nil, nil)
        return false
    end
    local field = CourseGenerator.Field('', 0, CpMathUtil.pointsFromGame(fieldPolygon))

    local radius = CpCourseGeneratorSettings.getEffectiveTurningRadius(vehicle, settings)
    local measured = CpHeadlandPlanner.measure(vehicle, settings)
    local rig
    if CpCourseGeneratorSettings.isAutoHeadlandCount(settings) then
        -- Re-measure after any last hitch/width change. Keep the user's
        -- manual zero or nonzero value entirely out of the generated data.
        rig = measured
        CpCourseGeneratorSettings.setHeadlandResult(vehicle, settings, rig, nil)
    end
    local context = CourseGenerator.FieldworkContext(field, settings.workWidth:getValue(), radius,
            rig and rig.count or settings.numberOfHeadlands:getValue())
    context.countRig = rig
    context.towLength = measured and measured.towLength or 0
    local routeCheck
    if measured then
        -- Some third-party attachments do not expose usable nodes in the menu.
        -- Keep the original generator usable and let the driver re-check on start.
        local available, check = pcall(CpFieldRouteCheck, vehicle, measured, field:getBoundary(), islandPolygons, fieldPolygon)
        if available and check.geometry and not check.geometry.incomplete and #check.geometry.boxes > 0 then
            routeCheck = check
            context.axleLength = check.geometry.axleLength or 0
            context.hitchLength = math.abs(check.geometry.hitchZ or 0)
        else
            self.logger:warning(vehicle, 'Route preview unavailable: %s',
                    available and 'incomplete equipment geometry' or tostring(check))
        end
    end
    local rowPatternNumber = settings.centerMode:getValue()
    if rowPatternNumber == CourseGenerator.RowPattern.ALTERNATING and settings.rowsToSkip:getValue() == 0 then
        context:setRowPattern(CourseGenerator.RowPatternAlternating())
    elseif rowPatternNumber == CourseGenerator.RowPattern.ALTERNATING and settings.rowsToSkip:getValue() > 0 then
        context:setRowPattern(CourseGenerator.RowPatternSkip(settings.rowsToSkip:getValue(), false))
    elseif rowPatternNumber == CourseGenerator.RowPattern.SPIRAL then
        context:setRowPattern(CourseGenerator.RowPatternSpiral(settings.centerClockwise:getValue(), settings.spiralFromInside:getValue()))
    elseif rowPatternNumber == CourseGenerator.RowPattern.LANDS then
        -- TODO: auto fill clockwise from self:isPipeOnLeftSide(vehicle)?
        context:setRowPattern(CourseGenerator.RowPatternLands(settings.centerClockwise:getValue(), settings.rowsPerLand:getValue()))
    elseif rowPatternNumber == CourseGenerator.RowPattern.RACETRACK then
        context:setRowPattern(CourseGenerator.RowPatternRacetrack(settings.numberOfCircles:getValue()))
    end

    context:setStartLocation(startPosition.x, -startPosition.z)
    context:setBaselineEdge(startPosition.x, -startPosition.z)
    local fieldMargin = settings.fieldMargin:getValue() or 0
    if math.abs(fieldMargin) < 1e-4 then fieldMargin = 0 end
    context:setFieldMargin(fieldMargin)
    context:setUseBaselineEdge(settings.useBaseLineEdge:getValue())
    context:setFieldCornerRadius(7) --using a default, that is used during testing
    context:setHeadlandFirst(settings.startOnHeadland:getValue())
    context:setHeadlandClockwise(settings.headlandClockwise:getValue())
    context:setHeadlandOverlap(settings.headlandOverlapPercent:getValue())
    configureHeadlandCorners(context, settings, measured, routeCheck)
    context:setAutoRowAngle(settings.autoRowAngle:getValue())
    -- the Course Generator UI uses the geographical direction angles (0 - North, 90 - East, etc), convert it to
    -- the mathematical angle (0 - x+, 90 - y+, etc)
    context:setRowAngle(math.rad(-(settings.manualRowAngleDeg:getValue() - 90)))
    context:setEvenRowDistribution(settings.evenRowWidth:getValue())
    context:setBypassIslands(settings.bypassIslands:getValue())
    context:setIslandHeadlands(settings.nIslandHeadlands:getValue())
    context:setIslandHeadlandClockwise(settings.islandHeadlandClockwise:getValue())
    if settings.bypassIslands:getValue() then
        if islandPolygons then
            -- islands were detected already, create them from the polygons and add to the field
            for i, islandPolygon in ipairs(islandPolygons) do
                context.field:addIsland(CourseGenerator.Island.createFromBoundary(i,
                        Polygon(CpMathUtil.pointsFromGame(islandPolygon))))
            end
        end
    end

    local status
    local multiTools = settings.multiTools:getValue()
    local isMultiTool = multiTools > 1
    local isNarrowField = not isMultiTool and settings.narrowField:getValue() and settings.numberOfHeadlands:getValue() > 0
    if isMultiTool then
        context:setNumberOfVehicles(multiTools)
        context:setHeadlands(multiTools * settings.numberOfHeadlands:getValue())
        context:setIslandHeadlands(multiTools * settings.nIslandHeadlands:getValue())
        context:setUseSameTurnWidth(settings.useSameTurnWidth:getValue())
        status, self.generatedCourse = xpcall(
                function()
                    return CourseGenerator.FieldworkCourseMultiVehicle(context)
                end,
                function(err)
                    printCallstack();
                    return err
                end
        )
    elseif isNarrowField then
        -- two sided must have headlands and must start on headland
        context:setHeadlandFirst(true)
        context:setNumberOfVehicles(1)
        status, self.generatedCourse = xpcall(
                function()
                    return CourseGenerator.FieldworkCourseTwoSided(context)
                end,
                function(err)
                    printCallstack();
                    return err
                end
        )
    else
        status, self.generatedCourse = xpcall(
                function()
                    return CourseGenerator.FieldworkCourse(context)
                end,
                function(err)
                    printCallstack();
                    return err
                end
        )
    end

    -- return on exception or if the result is not usable
    if not status or self.generatedCourse == nil or self.generatedCourse.generationFailed then
        self.generatedCourse = nil
        return false
    end

    -- the actual number of headlands generated may be less than the requested
    local numberOfHeadlands = self.generatedCourse:getNumberOfHeadlands()

    self.logger:debug(vehicle, 'Generated course: %s', self.generatedCourse)

    local advisory
    if routeCheck then
        local available, ix, risk, connections, reason = pcall(checkWorkPath, self.generatedCourse, vehicle, settings, routeCheck)
        if not available then
            self.logger:warning(vehicle, 'Final route preview unavailable: %s', tostring(ix))
        elseif ix then
            advisory = {ix=ix, reason=reason or 'boundary'}
            self.logger:debug(vehicle, 'Candidate clearance at waypoint %d, %s, risk %d, pathfinder connections %d',
                    ix, advisory.reason, risk, connections)
        end
        -- Don't retain the spatial index or a vehicle reference in the saved context.
        if context.cornerPolicy then context.cornerPolicy.routeCheck = nil end
    end
    local course = Course.createFromGeneratedCourse(vehicle, self.generatedCourse,
            settings.workWidth:getValue(), numberOfHeadlands, settings.multiTools:getValue(),
            settings.headlandClockwise:getValue(), settings.islandHeadlandClockwise:getValue(), not settings.useBaseLineEdge:getValue())
    if not course or course:getNumberOfWaypoints() < 2 then
        self.generatedCourse = nil
        return false
    end
    -- Local to this candidate. Do not send a HUD event while the menu is
    -- still surveying, and never attach a source index to a clipped course.
    course.cpRouteAdvisory = advisory
    course.cpFieldGenerated = true
    course.cpWorkArea = {polygon=fieldPolygon, islands=islandPolygons, x=startPosition.x, z=startPosition.z,
            margin=math.max(0, fieldMargin)}
    if not candidateOnly then self:setCourse(vehicle, course) end
    if rig then
        CpCourseGeneratorSettings.setHeadlandResult(vehicle, settings, rig, numberOfHeadlands)
    end
    return true, course
end

local advisoryKeys = {
    island = 'CP_route_island', stationary = 'CP_route_obstacle',
    boundary = 'CP_fieldwork_route_clearance_warning', review = 'CP_route_review'
}

-- Only the generation completion handler may consume this one-shot notice.
function CourseGeneratorInterface.takeAdvisory(vehicle,course)
    if not course or vehicle:getFieldWorkCourse() ~= course then return end
    local note = course.cpRouteAdvisory
    course.cpRouteAdvisory = nil
    if not note or not advisoryKeys[note.reason] or note.ix < 1 or note.ix > course:getNumberOfWaypoints() then return end
    return string.format(g_i18n:getText(advisoryKeys[note.reason]),note.ix),
            note.reason == 'stationary' or note.reason == 'island'
end

--- Generates a vine course, where the fieldPolygon are the start/end of the vine node.
---@param fieldPolygon table
---@param startPosition table {x, z}
---@param vehicle table
---@param workWidth number
---@param turningRadius number
---@param manualRowAngleDeg number
---@param rowsToSkip number
---@param multiTools number
function CourseGeneratorInterface:generateVineCourse(
        fieldPolygon,
        startPosition,
        vehicle,
        workWidth,
        turningRadius,
        manualRowAngleDeg,
        rowsToSkip,
        multiTools,
        lines,
        offset
)
    CourseGenerator.clearDebugObjects()
    local field = CourseGenerator.Field('', 0, CpMathUtil.pointsFromGame(fieldPolygon))

    local context = CourseGenerator.FieldworkContext(field, workWidth, turningRadius, 0)
    if rowsToSkip == 0 then
        context:setRowPattern(CourseGenerator.RowPatternAlternating())
    else
        context:setRowPattern(CourseGenerator.RowPatternSkip(rowsToSkip, true))
    end
    context:setStartLocation(startPosition.x, -startPosition.z)
    context:setAutoRowAngle(false)
    -- the Course Generator UI uses the geographical direction angles (0 - North, 90 - East, etc), convert it to
    -- the mathematical angle (0 - x+, 90 - y+, etc)
    context:setRowAngle(CpMathUtil.angleFromGame(manualRowAngleDeg))
    context:setBypassIslands(false)
    local status
    status, self.generatedCourse = xpcall(
            function()
                return CourseGenerator.FieldworkCourseVine(context,
                        CourseGenerator.FieldworkCourseVine.generateRows(workWidth, lines, offset ~= 0))
            end,
            function(err)
                printCallstack();
                return err
            end
    )
    -- return on exception or if the result is not usable
    if not status or self.generatedCourse == nil then
        return false
    end

    self.logger:debug('Generated vine course: %d center waypoints',
            #self.generatedCourse:getCenterPath())

    local course = Course.createFromGeneratedCourse(vehicle, self.generatedCourse,
            workWidth, 0, multiTools, true, true, true)
    self:setCourse(vehicle, course)
    return true, course
end

--- Load the course into the vehicle
function CourseGeneratorInterface:setCourse(vehicle, course)
    if course and course:getMultiTools() > 1 then
        course:setPosition(vehicle:getCpLaneOffsetSetting():getValue())
    end
    vehicle:setFieldWorkCourse(course)
end

--- Generate a course for the vehicle, with start position at the vehicle's position
function CourseGeneratorInterface:generateDefaultCourse(vehicle)
    local settings = vehicle:getCourseGeneratorSettings()
    local x, _, z = getWorldTranslation(vehicle.rootNode)
    self.logger:info(vehicle, 'Generating course at x = %.1f, z = %.1f', x, z)
    self.background = true
    self:startGenerationWithDetection({x = x, z = z}, vehicle, settings, nil, function(course, status)
        local advisory, hazard = CourseGeneratorInterface.takeAdvisory(vehicle,course)
        if not course or status and status ~= 'CP_coverage_folded' and status ~= 'CP_coverage_reference' then
            g_currentMission:showBlinkingWarning(g_i18n:getText(status or 'CP_error_could_not_generate_course'), 6000)
        end
        if hazard and vehicle.isClient then g_currentMission:showBlinkingWarning(advisory,6000) end
        self.logger:info(vehicle, 'Course generation finished: %s', tostring(status or (course and 'ok' or 'failed')))
    end)
end
