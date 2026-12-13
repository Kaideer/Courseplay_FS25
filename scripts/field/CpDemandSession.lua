--- Live terrain decisions belong to a vehicle, a task and a field. A disk
--- course can keep its shape but cannot certify that its old targets are safe.
CpDemandSession = {}

local requests, pending, history, invalid = {}, {}, {}, {}
local function reasonKey(reason)
    if reason == 'stale' then reason = 'changed' end
    return 'CP_demand_' .. (reason or 'unknown')
end

local function multiPlayer()
    return g_currentMission.missionDynamicInfo and g_currentMission.missionDynamicInfo.isMultiplayer
end

local function epoch()
    local env = g_currentMission.environment or {}
    return tostring(env.currentDay) .. '/' .. tostring(env.currentPeriod)
end

-- Match a freshly detected boundary independently of vertex order and
-- starting corner. This is only a history key. Membership in both the live
-- polygon and the old attempted-cell index is still required for each point.
local function fieldKey(polygon)
    if not polygon or #polygon < 3 then return end
    local a, minX, minZ, maxX, maxZ, area = polygon[#polygon], math.huge, math.huge, -math.huge, -math.huge, 0
    for _, b in ipairs(polygon) do
        minX, minZ = math.min(minX, b.x), math.min(minZ, b.z)
        maxX, maxZ = math.max(maxX, b.x), math.max(maxZ, b.z)
        area, a = area + a.x*b.z - b.x*a.z, b
    end
    return string.format('%.0f/%.0f/%.0f/%.0f/%.0f', minX, minZ, maxX, maxZ, math.abs(area)/20)
end

-- Reuse the same closed outer edges and excluded islands in previews,
-- selective work, the live guard and saved task reviews.
local function clippedReader(reader, polygon, islands, previous, record)
    local field = polygon and CpFieldBoundaryGuard(reader.vehicle,nil,'strict',polygon,islands)
    local original = record and record.polygon and
            CpFieldBoundaryGuard(reader.vehicle,nil,'strict',record.polygon,record.islands)
    if field and field.invalid or original and original.invalid then return nil end
    if not field and islands and next(islands) or record and not original and record.islands and next(record.islands) then
        return nil
    end
    local clipped = {kind = reader.kind, signature = reader.signature, sections = reader.sections,
        repeatSafe = reader.repeatSafe, raw = reader, epoch = epoch(), field = fieldKey(polygon)}
    function clipped:isCurrent()
        if self.epoch ~= epoch() then return false, 'changed' end
        return reader:isCurrent()
    end
    function clipped:inOriginal(x, z)
        return not original or original:contains(x,z)
    end
    function clipped:contains(x, z)
        return (not field or field:contains(x,z)) and self:inOriginal(x, z)
    end
    function clipped:sample(x, z, authorized, contactOnly)
        if not self:contains(x, z) then return 'outside', 'boundary' end
        local status, detail, token = reader:sample(x, z, authorized, contactOnly)
        if status ~= 'outside' then self.inside = true end
        if previous and not previous:matches(x, z) and status == 'needed' then
            -- A new weed or a different untreated strip is not an omission
            -- from the earlier job. Never extend the previous target set.
            return 'none', 'notTargeted'
        end
        return status, detail, token
    end
    return clipped
end

local function setupKey(settings)
    local parts = {}
    for _, option in ipairs(settings.settings) do
        parts[#parts+1] = tostring(option.current)
    end
    return table.concat(parts, '/')
end

local function alive(vehicle)
    return vehicle and vehicle.rootNode and entityExists(vehicle.rootNode)
end

local function unbind(request)
    requests[request.owner] = nil
    if pending[request.vehicle] == request then pending[request.vehicle] = nil end
end

function CpDemandSession.cancel(owner)
    local request = requests[owner]
    if not request then return end
    unbind(request)
    if request.planner then request.planner:cancel() end
end

function CpDemandSession.assignmentChanged(vehicle)
    history[vehicle], invalid[vehicle] = nil, nil
end

function CpDemandSession.release(vehicle)
    if pending[vehicle] then CpDemandSession.cancel(pending[vehicle].owner) end
    history[vehicle], invalid[vehicle] = nil, nil
end

function CpDemandSession.reset()
    requests, pending, history, invalid = {}, {}, {}, {}
end

function CpDemandSession.progress(owner)
    local request = requests[owner]
    if not request then return nil end
    if request.coverage or request.independent then
        return math.min(0.99,request.percentage or 0),'CP_coverage_progress'
    end
    local p = request.planner
    if request.reviewing then return 0.4 * request.reader.index / request.record.count end
    if not p or not p.index then return 0 end
    if request.record and request.reader.planSample and p.phase == 'scan' then
        return 0.4 + 0.4 * p.index / request.source:getNumberOfWaypoints()
    end
    if p.phase == 'scan' then return 0.8 * p.index / request.source:getNumberOfWaypoints() end
    if p.phase == 'order' then return 0.85 end
    return math.min(0.99, 0.86 + 0.13 * p.index / math.max(1, #p.patches))
end

local function resumeRequest(owner, vehicle, settings, raw, record, polygon, islands, smart, seed)
    local current = vehicle:getFieldWorkCourse()
    if not record:matches(current) then return nil, 'invalidCourse' end
    local compatible, sameDay = record:compatible(vehicle, raw)
    if not compatible then return nil, 'changed' end
    local x, z = tonumber(record.meta.x), tonumber(record.meta.z)
    if seed then x,z = seed.x, seed.z end
    local boundary = clippedReader(raw, polygon, islands, nil, record)
    if not boundary or not polygon or not boundary:contains(x,z) then return nil, 'invalidCourse' end
    local mode = CpCourseGeneratorSettings.getWorkScope(settings)
    local makeup = mode == CpCourseGeneratorSettings.WORK_SCOPE_MAKEUP or
            tonumber(record.meta.scope) == CpCourseGeneratorSettings.WORK_SCOPE_MAKEUP
    local widerOrNarrower = math.abs(settings.workWidth:getValue() - record.width) > 0.001
    local source = record.source
    if widerOrNarrower then
        -- This is only a candidate. Never install the unfiltered work path.
        -- Every retained strip still has to fit both boundaries and the
        -- original swaths, including on a named or edited partial course.
        local ok, candidate = CourseGeneratorInterface():generate(polygon, {x=x,z=z}, vehicle, settings, islands, true)
        if not ok or not candidate then return nil, 'invalidCourse' end
        source = candidate
    end
    local review = CpResumeReview(record, boundary, sameDay, makeup, widerOrNarrower)
    return {owner = owner, vehicle = vehicle, mode = mode, reader = review, source = source,
        polygon = polygon, islands = islands, original = current, settings = settings, makeup = makeup,
        originalTask = record.source, preserveOrder = true, record = record, reviewing = true, smart = smart}
end

-- A newly loaded or edited local assignment can be much smaller than the
-- previous job on this field. Do not silently restore the old work lines.
local function sameWorkLines(a, b)
    if not a or not b or a:getNumberOfWaypoints() ~= b:getNumberOfWaypoints() then return false end
    for i = 1, a:getNumberOfWaypoints() do
        local p, q = a:getWaypoint(i), b:getWaypoint(i)
        if math.abs(p.x-q.x) > 0.02 or math.abs(p.z-q.z) > 0.02 or
                CpDemandPlanner.isWorkEdge(a, i) ~= CpDemandPlanner.isWorkEdge(b, i) then return false end
    end
    return true
end

function CpDemandSession.prepare(owner, vehicle, settings, polygon, islands)
    local mode = CpCourseGeneratorSettings.getWorkScope(settings)
    CpDemandSession.cancel(owner)
    if pending[vehicle] then
        if pending[vehicle].background and not (owner and owner.background) then
            CpDemandSession.cancel(pending[vehicle].owner)
        else
            return nil, 'checking'
        end
    end
    if mode == CpCourseGeneratorSettings.WORK_SCOPE_FULL then return {full = true} end
    if multiPlayer() then return nil, 'multiplayer' end
    if settings.multiTools:getValue() ~= 1 or settings.narrowField:getValue() or
            AIUtil.getImplementOrVehicleWithSpecialization(vehicle, Combine) then
        return nil, 'special'
    end
    if not polygon or #polygon < 3 then return nil, 'invalid' end
    local reader, reason = CpFieldDemand.create(vehicle)
    if not reader then return nil, reason or 'unsupported' end
    if reader.kind == 'harvest' then return nil, 'special' end
    local previous, source, preserveOrder, originalTask
    local current = vehicle:getFieldWorkCourse()
    local makeup = mode == CpCourseGeneratorSettings.WORK_SCOPE_MAKEUP
    if makeup then
        if current and current.cpResume then
            return resumeRequest(owner, vehicle, settings, reader, current.cpResume, polygon, islands, false)
        end
        local earlier = history[vehicle]
        if not earlier or earlier.epoch ~= epoch() or earlier.signature ~= reader.signature or
                not earlier.field or earlier.field ~= fieldKey(polygon) then return nil, 'noHistory' end
        if earlier.clear then return nil, 'empty' end
        if not earlier.course then return nil, 'noHistory' end
        if current and (current:wasEditedByCourseEditor() or current.cpDemandScope or
                not current.cpFieldGenerated or (current:getName() or '') ~= '') and
                not sameWorkLines(current, earlier.course) then return nil, 'noHistory' end
        previous, source, preserveOrder = earlier.audit, earlier.course, true
        originalTask = earlier.originalTask
    elseif current and current.cpDemand and current.cpDemand.localTask and not current:wasEditedByCourseEditor() then
        source, preserveOrder = current.cpDemand.originalTask, true
        if not source then return nil, 'invalidCourse' end
    elseif current and (current:wasEditedByCourseEditor() or (current:getName() or '') ~= '' or
            (not current.cpFieldGenerated and not current.cpDemand)) then
        -- Preserve the work lines of a named/edited local task. A fresh field
        -- course would silently enlarge a job confined to a few rows.
        source, preserveOrder = current, true
    end
    if source then
        if source:getMultiTools() ~= 1 or math.abs(source:getWorkWidth() - settings.workWidth:getValue()) > 0.1 then
            return nil, 'invalidCourse'
        end
        source = CpDemandPlanner.cloneCourse(vehicle, source)
        if not source then return nil, 'invalidCourse' end
        if not makeup then originalTask = source end
    end
    local clipped = clippedReader(reader, polygon, islands, previous)
    if not clipped then return nil, 'invalid' end
    return {owner = owner, vehicle = vehicle, mode = mode, reader = clipped, source = source,
        polygon = polygon, islands = islands, original = current, settings = settings, makeup = makeup, preserveOrder = preserveOrder,
        originalTask = originalTask}
end

function CpDemandSession.start(request, course)
    local vehicle, settings = request.vehicle, request.settings
    request.source = course
    local controls = vehicle:getCpSettings()
    local rig = CpHeadlandPlanner.measure(vehicle, settings)
    rig.offsetX = controls.toolOffsetX:getValue()
    rig.lowerMs = AIUtil.findLoweringDurationMs(vehicle)
    rig.workSpeed, rig.travelSpeed = controls.fieldWorkSpeed:getValue(), controls.fieldSpeed:getValue()
    request.setup = setupKey(settings)
    if not request.record then
        request.record = CpResumeRecord.create(vehicle, course, request.reader, request.mode, request.polygon, request.islands)
    end
    request.planner = CpDemandPlanner(vehicle, course, request.reader, rig,
            {makeup = request.makeup, preserveOrder = request.preserveOrder, allowBridge = not request.makeup,
             record = request.record, resume = request.smart, forceTransfers = request.reader.planSample and
                not request.reader.replanned and request.record.meta.signature ~= request.reader.signature})
    request.frames = 0
    request.background = request.owner.background == true
    requests[request.owner], pending[vehicle] = request, request
end

-- A map refresh must not register a generation request, change the current
-- assignment, or rebind the original ground targets to another implement.
function CpDemandSession.previewReader(vehicle,polygon,islands)
    if pending[vehicle] or multiPlayer() or not vehicle.isServer then return end
    local raw = CpFieldDemand.create(vehicle)
    if raw and raw.kind ~= 'harvest' then return clippedReader(raw,polygon,islands) end
end

function CpDemandSession.startFull(owner,vehicle,settings,course,polygon,islands)
    if multiPlayer() or not vehicle.isServer or course:getMultiTools()~=1 or settings.narrowField:getValue() or
            AIUtil.getImplementOrVehicleWithSpecialization(vehicle,Combine) then return false end
    local raw,why = CpFieldDemand.create(vehicle)
    local reader = raw and raw.kind~='harvest' and clippedReader(raw,polygon,islands) or nil
    local mode = CpCourseGeneratorSettings.WORK_SCOPE_FULL
    local record = reader and CpResumeRecord.create(vehicle,course,reader,mode,polygon,islands)
    local r = {owner=owner,vehicle=vehicle,settings=settings,source=course,full=true,mode=mode,
        reader=reader,record=record,polygon=polygon,islands=islands,setup=setupKey(settings),
        frames=0,original=vehicle:getFieldWorkCourse(),background=owner.background==true,unavailable=not reader,
        unavailableReason=why or (not reader and 'unsupported' or nil)}
    CpCoverageSurvey.start(r,course)
    requests[owner],pending[vehicle]=r,r
    return true
end

local function advance(r)
    if not alive(r.vehicle) or r.vehicle:getFieldWorkCourse() ~= r.original or
            r.vehicle:cpIsFieldBoundaryDetectionRunning() or (not r.smart and r.vehicle:cpGetFieldPolygon() ~= r.polygon) or
            (not r.smart and r.vehicle:getIsCpActive()) or r.setup ~= setupKey(r.settings) then
        return true, nil, 'changed'
    end
    r.frames = r.frames + 1
    if r.frames > 12000 then
        if r.full and r.coverage then return CpCoverageSurvey.withoutPreview(r,'preview budget') end
        return true,nil,'tooLarge'
    end
    if r.coverage or r.independent then
        local checkCurrent = r.frames == 1 or r.frames % 16 == 0
        if checkCurrent and r.reader then
            local current,why = r.reader:isCurrent()
            if not current then
                if r.full and why == 'unknown' then return CpCoverageSurvey.withoutPreview(r,'reader unavailable') end
                return true,nil,'changed'
            end
        end
        local coverage = r.coverage
        local done,result,reason
        if r.independent then
            done,result,reason = CpCoverageSurvey.resumeOnly(r)
        else
            done,result,reason = CpCoverageSurvey.advance(r)
        end
        if done and not checkCurrent and r.reader then
            local current,why = r.reader:isCurrent()
            if not current then
                if r.full and why == 'unknown' then
                    r.coverage = r.coverage or coverage
                    return CpCoverageSurvey.withoutPreview(r,'reader unavailable')
                end
                if r.result then r.result.cpCoveragePreview = nil end
                return true,nil,'changed'
            end
        end
        return done,result,reason
    end
    if r.reviewing then
        local checkCurrent = r.frames == 1 or r.frames % 16 == 0
        if checkCurrent and not r.reader:isCurrent() then return true, nil, 'changed' end
        local done, reason = r.reader:step(160)
        if (done or reason) and not checkCurrent and not r.reader:isCurrent() then return true, nil, 'changed' end
        if reason == 'coverage' then
            r.reviewing=false
            return CpCoverageSurvey.resumeOnly(r)
        end
        if reason then return true, nil, reason end
        if done then r.reviewing = false end
        return false
    end
    local cached = r.reader.planSample and not r.reader.replanned
    local done, result, reason = r.planner:step((cached or r.planner.phase ~= 'scan') and 768 or 144)
    if done and not result and r.reader.coveragePending and (reason=='empty' or reason=='blocked') then
        -- A blocked primary strip cannot authorize completion. Independently
        -- approved patches can still be attempted and the blocked strip is
        -- retained for the final original-mask check.
        r.reader.unresolved = true
        return CpCoverageSurvey.resumeOnly(r)
    end
    if done and result and not r.smart and r.record then
        CpCoverageSurvey.start(r,result)
        return false
    end
    if done and not result and r.record and not r.makeup and not r.smart and not r.originalTask and
            (reason=='empty' or reason=='blocked') then
        -- A blank centerline scan cannot prove a whole field is finished.
        -- Never assign this unfiltered candidate to a selective task.
        r.noRows=reason
        CpCoverageSurvey.start(r,r.source)
        return false
    end
    return done,result,reason
end

local function install(r, result)
    result.cpDemandScope = r.mode
    result.editedByCourseEditor = false
    result.cpDemand = {reader = r.reader, vehicle = r.vehicle, setup = r.setup, source = r.source,
        localTask = r.originalTask ~= nil, originalTask = r.originalTask,
        parentCourse = (r.makeup and not r.smart and r.original ~= result) and r.original or nil,
        polygon = r.polygon, islands = r.islands, stats = r.planner.stats, skipped = r.planner.skippedSamples,
        count = result:getNumberOfWaypoints(), smart = r.smart, owner = r.smart and r.owner}
    if r.reader.planSample then r.reader:commit() end
    if r.smart then
        result.cpResume = r.record
        CpCourseManager.setResumeCourse(r.vehicle, result)
    else
        if r.record then r.record:bind(result) end
        r.owner:setCourse(r.vehicle, result)
        if not result.cpIndependentOnly then r.vehicle:rememberCpLastWaypointIx(1) end
    end
    invalid[r.vehicle] = nil
end

function CpDemandSession.update(owner)
    local r = requests[owner]
    if not r then return end
    local ok, finished, result, reason = pcall(advance, r)
    if not ok then
        CpUtil.info('Demand scan stopped: %s', tostring(finished))
        finished, result, reason = true, nil, 'unknown'
    end
    if not finished then return end
    unbind(r)
    if r.full then
        if not result then
            owner:triggerCallback(nil,reasonKey(reason))
            return
        end
        if r.record then r.record:bind(result) end
        owner:setCourse(r.vehicle,result)
        owner:triggerCallback(result,r.coverageMessage)
        return
    end
    if r.reader.planSample and not r.record:matches(r.original) then
        owner:triggerCallback(nil, 'CP_resume_incompatible')
        return
    end
    if not result or not result.cpDemandPatches or #result.cpDemandPatches == 0 then
        if reason=='empty' and r.retiredGrid and r.record:setCoverage(r.retiredGrid,{},r.record.coverage.margin) then
            r.reader:commit()
        end
        if reason == 'empty' and not r.reader.inside then reason = r.makeup and 'noHistory' or 'invalidCourse' end
        owner:triggerCallback(nil, reasonKey(reason))
        return
    end
    install(r, result)
    local stats = r.planner.stats
    CpUtil.infoVehicle(r.vehicle, 'Demand %s: %d planned segments, %d needed samples, %d skipped, %d blocked',
            r.reader.kind, #result.cpDemandPatches, stats.needed, stats.skipped, stats.blocked)
    owner:triggerCallback(result, r.coverageMessage or
            (stats.skipped > 0 or stats.blocked > 0 or r.reader.unresolved) and 'CP_demand_partial' or nil)
end

function CpDemandSession.updateBackground()
    for owner, request in pairs(requests) do
        if request.background then CpDemandSession.update(owner) end
    end
end

-- Availability is a cheap UI check only. The job itself owns the detector
-- so cancelling it cannot invalidate another menu's polygon or callback.
function CpDemandSession.canResume(vehicle)
    if multiPlayer() then return false, 'CP_demand_multiplayer' end
    local course = vehicle and vehicle:getFieldWorkCourse()
    if not course or not course.cpResume or course.cpResume.assignment ~= course then
        return false, 'CP_resume_missing'
    end
    local settings = vehicle:getCourseGeneratorSettings()
    if course:getMultiTools() ~= 1 or settings.multiTools:getValue() ~= 1 or settings.narrowField:getValue() or
            AIUtil.getImplementOrVehicleWithSpecialization(vehicle, Combine) then
        return false, 'CP_demand_special'
    end
    if pending[vehicle] then return false, 'CP_demand_checking' end
    return true
end

function CpDemandSession.beginResume(vehicle, owner)
    local ok, key = CpDemandSession.canResume(vehicle)
    if not ok then return false, key end
    local course = vehicle:getFieldWorkCourse()
    local record = course.cpResume
    local raw, reason = CpFieldDemand.create(vehicle)
    if not raw then return false, reasonKey(reason) end
    if not record:matches(course) or not record:compatible(vehicle, raw) then return false, 'CP_resume_incompatible' end
    local settings = vehicle:getCourseGeneratorSettings()
    local r = {owner = owner, vehicle = vehicle, original = course, record = record, raw = raw,
        settings = settings, setup = setupKey(settings), detecting = true, frames = 0}
    requests[owner], pending[vehicle] = r, r
    return true
end

function CpDemandSession.cancelResume(owner)
    CpDemandSession.cancel(owner)
end

function CpDemandSession.endResume(vehicle, owner)
    CpDemandSession.cancelResume(owner)
    local spec = vehicle and CpCourseManager.getSpec(vehicle)
    local course = spec and spec.resumeCourse
    if course and (not course.cpDemand or course.cpDemand.owner == owner) then
        CpCourseManager.setResumeCourse(vehicle, nil)
    end
end

-- Construction or a new island can make the old field marker unusable.
-- Try at most two other centers on original work lines on the same field.
-- Never seed from the tractor's new parking position or an adjacent field.
local function nextSeed(r)
    local record = r.record
    local boundary = clippedReader(r.raw, record.polygon, record.islands)
    if not boundary or (r.attempts or 0) >= 2 then return false end
    for k = (r.seedIx or 0) + 1, 24 do
        local ix = 1 + math.floor(((k*13)%25) * #record.edges / 25)
        local e = record.edges[ix]
        local x,z = e.x + e.dx*e.length/2, e.z + e.dz*e.length/2
        if boundary:contains(x,z) and tostring(CpFieldUtil.getFieldIdAtWorldPosition(x,z)) == record.meta.field and
                CpFieldBoundaryGuard.onField(CpFieldUtil.isOnField(x,z)) and
                (not r.seed or (x-r.seed.x)^2 + (z-r.seed.z)^2 > 1) then
            r.seedIx, r.seed, r.detector = k, {x=x,z=z}, nil
            r.attempts = (r.attempts or 0) + 1
            return true
        end
    end
    return false
end

local function detect(r, dt)
    local vehicle, meta = r.vehicle, r.record.meta
    r.frames = r.frames + 1
    if r.frames > 1800 then return true, false, 'CP_resume_timeout' end
    if not alive(vehicle) or vehicle:getFieldWorkCourse() ~= r.original or r.setup ~= setupKey(r.settings) then
        return true, false, 'CP_resume_incompatible'
    end
    if vehicle:cpIsFieldBoundaryDetectionRunning() then return false end
    r.seed = r.seed or {x=tonumber(meta.x), z=tonumber(meta.z)}
    local x,z = r.seed.x, r.seed.z
    r.detector = r.detector or FieldBoundaryDetector(x,z,vehicle)
    if r.detector:update(dt) then return false end
    local polygon, islands = r.detector:getFieldPolygon(), r.detector:getIslandPolygons()
    if not r.raw:isCurrent() then return true, false, 'CP_resume_incompatible' end
    local live = polygon and clippedReader(r.raw, polygon, islands)
    if not live or not live:contains(x,z) then
        if nextSeed(r) then return false end
        return true, false, 'CP_resume_incompatible'
    end
    if g_vineScanner:findVineNodesInField(polygon, x, z, r.detector.useCustomField == true) or
            g_vineScanner:getScanError() then return true, false, 'CP_demand_special' end
    local request, reason = resumeRequest(r.owner, vehicle, r.settings, r.raw, r.record, polygon, islands, true, r.seed)
    if not request then return true, false, reason == 'changed' and 'CP_resume_incompatible' or reasonKey(reason) end
    CpDemandSession.start(request, request.source)
    return false
end

function CpDemandSession.stepResume(owner, dt)
    local r = requests[owner]
    if not r or pending[r.vehicle] ~= r then return true, false, 'CP_resume_cancelled' end
    if r.detecting then return detect(r, dt) end
    local done, result, reason = advance(r)
    if not done then return false end
    unbind(r)
    if not r.record:matches(r.original) then return true, false, 'CP_resume_incompatible' end
    if not result or not result.cpDemandPatches or #result.cpDemandPatches == 0 then
        if reason == 'empty' and r.reader.remaining == 0 and not r.reader.unresolved then
            if r.retiredGrid and not r.record:setCoverage(r.retiredGrid,{},r.record.coverage.margin) then
                return true,false,'CP_coverage_incomplete'
            end
            r.reader:commit()
            if not r.makeup then
                r.original.cpResume, history[r.vehicle] = nil, nil
                r.vehicle:rememberCpLastWaypointIx()
            end
            return true, false, r.makeup and 'CP_demand_empty' or 'CP_resume_empty'
        end
        if reason == 'changed' or reason == 'stale' then return true, false, 'CP_resume_incompatible' end
        if r.reader.arcUnresolved then return true, false, 'CP_fieldwork_corner_incomplete' end
        if r.independent then return true,false,'CP_coverage_incomplete' end
        if reason == 'incomplete' or reason == 'empty' then return true, false, 'CP_resume_uncertain' end
        return true, false, reasonKey(reason)
    end
    install(r, result)
    local stats = r.planner.stats
    CpUtil.infoVehicle(r.vehicle, 'Smart resume: %d prior targets, %d strips, new geometry %s, changed tool %s',
            r.reader.remaining, #result.cpDemandPatches, tostring(r.reader.replanned),
            tostring(r.record.meta.signature ~= r.reader.signature))
    return true, true, (stats.skipped > 0 or r.reader.unresolved or r.reader.replanned and
            stats.samples < r.reader.remaining) and 'CP_resume_partial' or nil
end

function CpDemandSession.validate(vehicle, course)
    if pending[vehicle] then return false, 'CP_demand_checking' end
    if not course then return false, 'CP_error_no_course' end
    local settings = vehicle:getCourseGeneratorSettings()
    local mode = CpCourseGeneratorSettings.getWorkScope(settings)
    if not course.cpDemandScope and mode == CpCourseGeneratorSettings.WORK_SCOPE_FULL then return true end
    if multiPlayer() then return false, 'CP_demand_multiplayer' end
    local plan = course.cpDemand
    if invalid[vehicle] or not plan or course.cpDemandScope ~= mode or plan.vehicle ~= vehicle or
            not course.cpDemandPatches or course:wasEditedByCourseEditor() or
            plan.setup ~= setupKey(settings) or course:getNumberOfWaypoints() ~= plan.count or
            (not plan.smart and vehicle:cpGetFieldPolygon() ~= plan.polygon) or vehicle:cpIsFieldBoundaryDetectionRunning() then
        return false, 'CP_demand_rescan'
    end
    if plan.smart and (vehicle:getFieldWorkCourse() ~= course or
            CpCourseManager.getSpec(vehicle).resumeCourse ~= course or
            not course.cpResume or CpCourseManager.getSpec(vehicle).courses[1] ~= course.cpResume.assignment or
            course.cpResume.assignment.cpResume ~= course.cpResume) then
        return false, 'CP_resume_missing'
    end
    local ok, current, reason = pcall(plan.reader.isCurrent, plan.reader)
    if not ok or not current then return false, reasonKey(reason or 'changed') end
    return true
end

-- Full-field jobs remain usable when no reliable state reader exists. Audits
-- never run special jobs on the basis of a guessed operation.
function CpDemandSession.readerForWork(vehicle, course)
    if course.cpDemand then return course.cpDemand.reader end
    if multiPlayer() or course:getMultiTools() ~= 1 then return end
    local reader = CpFieldDemand.create(vehicle)
    if reader and reader.kind ~= 'harvest' then
        local field = course.cpWorkArea or course.cpResume
        local polygon, islands = vehicle:cpGetFieldPolygon(), vehicle:cpGetIslandPolygons()
        if field then polygon, islands = field.polygon, field.islands end
        local clipped = clippedReader(reader, polygon, islands)
        if clipped then clipped.polygon, clipped.islands = polygon, islands end
        return clipped
    end
end

function CpDemandSession.prepareFull(vehicle, course, reader)
    if course.cpDemandScope or not reader or multiPlayer() then return end
    local record = course.cpResume
    if record and record:matches(course) and sameWorkLines(record.source, course) and record.meta.signature == reader.signature and
            record.meta.day .. '/' .. record.meta.period == reader.epoch then return record end
    -- A normal start on a newly expanded XML row uses that actual layout.
    -- Never write its waypoint numbers into the high precision source.
    local previous = record
    record = CpResumeRecord.create(vehicle, course, reader, CpCourseGeneratorSettings.WORK_SCOPE_FULL,
            reader.polygon, reader.islands)
    if record and previous and previous:matches(course) and previous.meta.signature == reader.signature and
            previous.meta.day .. '/' .. previous.meta.period == reader.epoch then
        -- The independent lattice is unchanged by ordinary XML straight-row
        -- expansion. Its coordinates do not refer to any waypoint numbers.
        record.coverage = previous.coverage
        record.meta.coverageAttempted = previous.meta.coverageAttempted
        record.source.cpFieldGenerated = previous.source.cpFieldGenerated
    end
    if record then record:bind(course) end
    return record
end

function CpDemandSession.remember(vehicle, course, audit)
    audit:drainBeforeDetach()
    local record = audit.record
    if record then
        record:sync(audit)
        record.audit, audit.record = nil, nil
        -- Do not replace the parent job's history with a short-lived
        -- filtered repair path, including when the worker is cancelled.
        if course.cpDemand and course.cpDemand.smart then
            audit:detach()
            return
        end
    end
    if vehicle:getFieldWorkCourse() ~= course then
        audit:detach()
        return
    end
    local clear, attempted = audit:isConfirmedClear(), audit:attempted()
    local day, field = audit.reader.epoch, audit.reader.field
    local saved = audit:hasTargets() and CpDemandPlanner.cloneCourse(vehicle, course)
    local originalTask
    if saved then
        if course.cpDemand then
            originalTask = course.cpDemand.originalTask
        elseif not course.cpFieldGenerated or course:wasEditedByCourseEditor() or (course:getName() or '') ~= '' then
            originalTask = saved
        end
    end
    audit:detach()
    if saved or clear then
        history[vehicle] = {signature = audit.signature, audit = audit, course = saved, epoch = day,
            field = field, clear = clear, originalTask = originalTask}
    elseif attempted then
        history[vehicle] = nil
    end
end
