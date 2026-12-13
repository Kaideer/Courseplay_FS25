--- Decide once per complete headland bend, on the vehicle that will work
--- it. Stored and selective courses can have different vertex spacing than
--- the preview. Only main-course indices leave this controller.
CpFieldArcController = CpObject()

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function heading(a,b)
    return math.atan2(a.z-b.z,b.x-a.x)
end

local function delta(a,b)
    return math.atan2(math.sin(b-a),math.cos(b-a))
end

local function workEdge(course,ix)
    if not CpDemandPlanner.isWorkEdge(course,ix) or not course:isOnHeadland(ix) then return false end
    local a,b = course:getWaypoint(ix), course:getWaypoint(ix+1)
    local boundary = a:getBoundaryId()
    return (not boundary or boundary == CourseGenerator.Headland.boundaryIdPrefix) and
            b:getBoundaryId() == boundary and not a.attributes:isIslandBypass() and not b.attributes:isIslandBypass() and
            not a:isHeadlandTurn() and not b:isHeadlandTurn() and a.dToNext > 0.01
end

-- Ignore centimeter quantization, not a chain of individually small bends.
-- Stop at a different pass, transfer, explicit corner or change of curvature.
local function findBends(course,rig,start)
    local result, group = {}
    local scale = math.max(rig.towLength,rig.requiredRadius,rig.width)
    local maxVertexRadius = math.max(6 * rig.requiredRadius, 6 * rig.towLength, 80)
    local maxBendRadius = math.max(3.5 * rig.requiredRadius, 5.5 * rig.towLength)
    local tightLimit = 1.5 * rig.requiredRadius
    local function close()
        if not group then return end
        local first,last,angle = group.first,group.last,math.abs(group.turn)
        local length = course:getDistanceBetweenWaypoints(first,last)
        local r = length > 0 and length/angle or rig.requiredRadius
        local offTrack = r - math.sqrt(math.max(0, r * r - rig.towLength ^ 2))
        local response = rig.towLength > 0 and (1 - math.exp(-length / (1.5 * rig.towLength))) or 0
        local sagitta = r * (1 - math.cos(math.min(angle, math.pi) / 2))
        local cut = math.min(offTrack * response, sagitta)
        local corner = r <= tightLimit and math.min(r, rig.requiredRadius)*(1-math.cos(math.min(angle,math.pi)/2)) or 0
        local overlap = course:getHeadlandNumber(first) == 1 and 0 or rig.width*rig.overlap
        local minorKink = angle < math.rad(15) and r >= 1.2 * rig.requiredRadius
        if last > first and last > start and r <= maxBendRadius and not minorKink and
                math.max(cut,corner) >= math.max(CourseGenerator.cMaxCrossTrackError,overlap) then
            group.radius,group.cut = r,cut
            result[#result+1] = group
        end
        group = nil
    end
    for i = math.max(2,start-96),course:getNumberOfWaypoints()-1 do
        if not workEdge(course,i-1) or not workEdge(course,i) then
            close()
        else
            local a,b,c = course:getWaypoint(i-1),course:getWaypoint(i),course:getWaypoint(i+1)
            local turn = delta(heading(a,b),heading(b,c))
            local absTurn = math.abs(turn)
            local localLen = 0.5 * ((a.dToNext or 0) + (b.dToNext or 0))
            local localR = absTurn > 1e-6 and (localLen / absTurn) or math.huge
            if absTurn*scale > 0.02 and localR <= maxVertexRadius then
                if group and (group.turn*turn < 0 or
                        math.abs(group.turn + turn) > math.rad(135) or
                        (i - group.first) >= 64 or
                        (i > group.last+1 and
                        course:getDistanceBetweenWaypoints(group.last,i) > math.min(CourseGenerator.cMaxEdgeLength,scale/2))) then
                    close()
                end
                group = group or {first=i,turn=0}
                group.last,group.turn = i,group.turn+turn
            end
        end
    end
    close()
    return result
end

function CpFieldArcController:init(strategy)
    self.s,self.vehicle,self.course = strategy,strategy.vehicle,strategy.fieldWorkCourse
    self.index,self.bends,self.nextCheck = 1,{},0
    local settings = strategy.courseGeneratorSettings
    self.mode = CpCourseGeneratorSettings.getEffectiveHeadlandCornerMode(settings)
    self.boundaryMode = CpVehicleSettings.getTurnBoundaryMode(strategy.settings)
    local record,area = self.course.cpResume,self.course.cpWorkArea
    self.margin = record and record.coverage and record.coverage.margin or area and area.margin or 0
    if not finite(self.margin) or math.abs(self.margin) < 1e-4 then self.margin = 0 end
    for _,tool in pairs(self.vehicle:getChildVehicles()) do
        if WorkWidthUtil.hasWorkAreas(tool) then self.hasWorkAreas = true end
        if tool.spec_plow or tool.spec_cultivator or tool.spec_stonePicker or tool.spec_roller then self.soilTool = true end
    end
    local rig = CpHeadlandPlanner.measure(self.vehicle,settings)
    self.rig = rig
    self.nextFootprint = 0
    if not area and not (record and record.polygon) and
            not self.course.cpDemand and not self.vehicle:cpGetFieldPolygon() then
        -- A legacy assignment may predate saving the polygon. A fresh
        -- detection only constrains movement; it cannot grant new work.
        local p = self.course:getWaypoint(strategy.startWaypointIx)
        self.detection = {x=p.x,z=p.z,frames=0}
    end
    local demand = strategy.demand
    if settings.multiTools:getValue() ~= 1 or settings.narrowField:getValue() then return end
    if self.mode ~= CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL and rig.towLength > 0 and
            demand and demand.audit.record and not (demand.reader.kind == 'sow' or
            demand.reader.kind == 'fertilizer' or demand.reader.kind == 'lime') then
        self.bends = findBends(self.course,rig,strategy.startWaypointIx)
    end
end

function CpFieldArcController:clear()
    self.course.workCurve = nil
    self.active,self.scan = nil,nil
end

local function detectLegacy(self,dt)
    local d = self.detection
    d.frames=d.frames+1
    if d.frames>1800 or self.vehicle:getFieldWorkCourse()~=self.course then self.detection=nil return end
    if self.vehicle:cpIsFieldBoundaryDetectionRunning() then return end
    d.detector=d.detector or FieldBoundaryDetector(d.x,d.z,self.vehicle)
    if d.detector:update(dt) then return end
    local polygon,holes=d.detector:getFieldPolygon(),d.detector:getIslandPolygons()
    if polygon and CpFieldBoundaryGuard(self.vehicle,nil,'strict',polygon,holes):contains(d.x,d.z) then
        self.course.cpWorkArea={polygon=polygon,islands=holes,x=d.x,z=d.z,margin=self.margin}
        self.contactSweep=nil
        self.s.recovery.guard:reset()
    end
    self.detection=nil
end

function CpFieldArcController:steering(course)
    if self.active and course == self.course and self.s.state == self.s.states.WORKING and
            self.s.ppc:getCourse() == course and not self.s.recovery.plan and
            self.active.offsets and next(self.active.offsets) ~= nil then
        return self.active.offsets
    end
end

function CpFieldArcController:limitSpeed()
    local s = self.s
    if self.runoutLimit and g_time < self.nextFootprint then s:setMaxSpeed(self.runoutLimit) end
    local turnSpeed = s.settings and s.settings.turnSpeed and s.settings.turnSpeed:getValue() or 8
    local workSpeed = s.settings and s.settings.fieldWorkSpeed and s.settings.fieldWorkSpeed:getValue() or turnSpeed
    if self.scan and s.state == s.states.WORKING then
        local bend = self.scan.bend
        local sharp = math.abs(bend.turn) >= math.rad(25) or bend.radius <= 1.5 * self.rig.requiredRadius
        if sharp then
            local ix = s.ppc:getCurrentWaypointIx()
            local d = ix < bend.first and self.course:getDistanceBetweenWaypoints(ix, bend.first) or 0
            local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
            local stopDist = speed * 0.35 + speed * speed / 5
            if ix >= bend.first or d < math.max(2.0, stopDist + 0.5) then
                s:setMaxSpeed(0)
            elseif d < math.max(6.0, stopDist + 3.0) then
                local span = math.max(2.0, stopDist + 3.0)
                local frac = math.min(1, math.max(0, (d - 2.0) / span))
                s:setMaxSpeed(turnSpeed + (workSpeed - turnSpeed) * frac)
            end
        end
    end
    if self.active and s.state == s.states.WORKING and self.active.kind ~= 'direct' then
        local bend = self.active.bend
        local ix = s.ppc:getCurrentWaypointIx()
        if ix <= bend.last then
            local reqR = math.max(1, self.rig.requiredRadius)
            local targetSpeed = turnSpeed
            if self.active.kind ~= 'full turn' and math.abs(bend.turn) < math.rad(45) and bend.radius > 1.4 * reqR then
                local frac = math.min(1, math.max(0, (bend.radius - 1.4 * reqR) / (0.8 * reqR)))
                targetSpeed = turnSpeed + (workSpeed - turnSpeed) * frac
            end
            if ix >= bend.first then
                s:setMaxSpeed(targetSpeed)
            else
                local d = self.course:getDistanceBetweenWaypoints(ix, bend.first)
                local speed = math.abs(self.vehicle.lastSpeedReal or 0) * 1000
                local ramp = math.max(6.0, speed * 0.35 + speed * speed / 5 + 2.0)
                if d < ramp then
                    local frac = math.min(1, math.max(0, d / ramp))
                    s:setMaxSpeed(targetSpeed + (workSpeed - targetSpeed) * frac)
                end
            end
        end
    end
    if self.failure then s:setMaxSpeed(0) end
end

-- A local assignment can only steer within its own work strips. The field
-- and the selected operation are checked separately at the same point.
local function workPermission(self,guard,x,z,reader,live)
    local selection = self.scan or self.active
    if selection and selection.restricted then
        local record = self.s.demand.audit.record
        local inside = false
        for i=selection.fromIx,selection.toIx do
            local e = record.byIx[i]
            if e and (record:indexAt(e,x,z) or record:sectorIndex(e,x,z)) then inside=true break end
        end
        if not inside then return false,'local scope' end
    end
    return guard:allowsContact(x,z,reader,self.margin,live)
end

local function checkFace(self,guard,pose,areas,reader,stage)
    local function allowed(x,z) return workPermission(self,guard,x,z,reader,true) end
    local ok,x,z,reason = CpArcWorkCheck.workAllowed(self.contactSweep.geometry,areas,pose,allowed,stage == 'contact')
    if ok then return true end
    local point = x and z and string.format(' at %.2f/%.2f',x,z) or ''
    return ok,reason or 'work permission',nil,stage..point
end

-- Follow the current forward work line. A tractor turning into a curve
-- does not continue along the tangent through the field edge. Do not
-- project beyond the next control transfer or a planned lift.
local function inspectRunout(self,guard,pose,areas,reader,finish)
    local s,g = self.s,self.contactSweep.geometry
    local speed = math.abs(self.vehicle.lastSpeedReal or 0)*1000
    if speed < 0.01 or s.ppc:isReversing() then return true end
    local lead = speed*0.25 + speed*speed/5
    if finish then
        lead = math.min(lead,finish.workEndHandler:distanceToLift(finish:getRaiseImplementNode(),finish))
    end
    if lead <= 0 then return true end
    if lead > 18 then return nil,'run-out budget',nil,'braking' end
    local course = s.ppc:getCourse()
    local follow = not finish and course == self.course and s.state == s.states.WORKING
    local index = follow and (s.ppc:getRelevantWaypointIx() or s.ppc:getCurrentWaypointIx())
    local travel = 0
    for _=1,64 do
        if lead-travel < 0.001 then return true end
        local step,heading = math.min(0.45,lead-travel),pose.t
        if follow then
            local found = false
            for _=1,16 do
                if not index or index > course:getNumberOfWaypoints() or course:isReverseAt(index) then return true end
                local x,_,z = course:getWaypointPosition(index)
                local dx,dy = x-pose.x,-z-pose.y
                if dx*math.cos(pose.t)+dy*math.sin(pose.t) > 0.05 then
                    step = math.min(step,math.sqrt(dx*dx+dy*dy))
                    local limit = step/g.turnRadius
                    heading = pose.t+math.max(-limit,math.min(limit,delta(pose.t,math.atan2(dy,dx))))
                    found = true
                    break
                end
                if course:isTurnStartAtIx(index) or not CpDemandPlanner.isWorkEdge(course,index) then return true end
                index = index+1
            end
            if not found then return nil,'waypoint budget',nil,'braking' end
        end
        local mid = (pose.t+heading)/2
        pose = CpRigSweep.advance(g,pose,pose.x+math.cos(mid)*step,pose.y+math.sin(mid)*step,heading)
        local ok,reason,_,stage = checkFace(self,guard,pose,areas,reader,'run-out')
        if not ok then
            if travel < 0.45 then return ok,reason,nil,stage end
            -- Slow within the confirmed distance and recheck before the
            -- next position. A future veto is not a missed work start.
            self.runoutLimit = math.max(0,math.sqrt(5*travel+0.625^2)-0.625)*3.6
            self.nextFootprint = g_time+50
            s:setMaxSpeed(self.runoutLimit)
            return true
        end
        travel = travel+step
    end
    return nil,'run-out budget',nil,'braking'
end

local function projectForward(g, pose, distance)
    local p, remaining = pose, distance
    while remaining > 0.001 do
        local step = math.min(0.45, remaining)
        p = CpRigSweep.advance(g, p, p.x + math.cos(p.t) * step, p.y + math.sin(p.t) * step, p.t)
        remaining = remaining - step
    end
    return p
end

local function inspectContact(self,beforeLower,context)
    local s = self.s
    -- The selective guard checks the exact patch mask, original tokens
    -- and consumables. It also owns every independent repair.
    if not self.rig or not s.recovery then return true end
    if s.currentTask and s.currentTask.waitingForRefillingActive then return true end
    local selective = s.recovery.plan or s.demand and s.demand.patches
    if selective and not beforeLower then return true end
    local corner = s.state == s.states.TURNING and s.aiTurn
    local finishing = corner and corner:isFinishingRow()
    local entering = beforeLower or corner and corner.workStartHandler:oneLowered() or
            s.state == s.states.DRIVING_TO_WORK_START_WAYPOINT and s.workStarter and s.workStarter.workStartHandler:oneLowered()
    local working = s.state == s.states.WORKING or s.state == s.states.WAITING_FOR_LOWER or
            s.state == s.states.WAITING_FOR_LOWER_DELAYED
    if not finishing and not entering and not working then self.runoutLimit = nil return true end
    if not beforeLower and g_time < self.nextFootprint then return true end
    self.nextFootprint = g_time + 100
    self.runoutLimit = nil
    local mode = CpVehicleSettings.getTurnBoundaryMode(s.settings)
    local recentDefer = beforeLower and self.deferringLower and self.deferredAt and g_time - self.deferredAt < 500
    if not self.contactSweep or g_time >= self.refreshAt or (beforeLower and not recentDefer) or self.contactMode ~= mode then
        self.contactSweep = CpRigSweep(self.vehicle,s:isTurnOnFieldActive(),self.rig)
        self.contactMode,self.refreshAt = mode,g_time+1500
        local sweep = self.contactSweep
        self.contactGuard = sweep.boundary or CpFieldBoundaryGuard(self.vehicle,sweep.geometry,mode)
    end
    local sweep,guard = self.contactSweep,self.contactGuard
    local pose = sweep:currentPose()
    if not pose then return nil,'unmeasured pose',nil,'rig' end
    -- On the move, MotionGuard owns the physical sweep and its wait /
    -- recovery timers. A second hard stop here would pre-empt that state
    -- machine. Check the stationary pose before hydraulic commands.
    local native = not s.demand and not self.soilTool and not self.hasWorkAreas
    if beforeLower or native or s.state == s.states.WAITING_FOR_LOWER or
            s.state == s.states.WAITING_FOR_LOWER_DELAYED then
        local physical,hit = sweep:checkPose(pose)
        if not physical then
            local reason = hit and (hit.reason or hit.kind) or 'unknown obstruction'
            if not hit or hit.kind == 'unknown' then return nil,reason,hit,'clearance' end
            return false,reason,hit,'clearance'
        end
    end
    if selective then return true end

    local reader = s.demand and s.demand.reader
    if reader then
        local current,why = s.demand:current(beforeLower)
        if not current then
            -- An unreadable treatment layer disables the estimate. On an
            -- ordinary pass only, independently check the actual crop and
            -- all selected WorkArea permissions.
            if why ~= 'unknown' then
                return nil,why or 'changed',nil,'reader'
            end
            reader = nil
        end
    end
    if native and not self.active and guard.offField == false and self.margin <= 0 then
        -- A native pickup/mower has no tillage reader. On its normal line
        -- retain its GIANTS work protocol and the independent rig checks.
        return true
    end

    -- Check every selected face which could touch after lowering. Requiring
    -- active contact at this point would prevent the first hydraulic command.
    local g = sweep.geometry
    local areas,report = CpArcWorkCheck.measure(self.vehicle,g,s.workWidth,false)
    if not areas or not areas.complete then
        local reason = report and report.reason or 'missing working geometry'
        if not (self.active and self.active.kind ~= 'original line, verify ground') and not self.scan and
                not (corner and s.turnContext.arcReference) then
            areas = CpArcWorkCheck.contactEnvelope(self.vehicle,g,s.workWidth)
        end
        if not areas or not areas.contactOnly then return nil,reason,nil,'geometry' end
        if not self.envelopeLogged then
            self.envelopeLogged = true
            s:info('Pre-contact envelope only (%s), no coverage credit',reason)
        end
    end
    local ok,why,_,stage = checkFace(self,guard,pose,areas,reader,'contact')
    if not ok then
        if beforeLower and ok == false and context and not context.reversing and
                finite(context.dz) and context.dz < -0.05 and
                (why == 'outside' or why == 'scope') then
            local lead = finite(context.loweringDistance) and context.loweringDistance > 0 and context.loweringDistance or 1.5
            local ahead = math.min(lead, -context.dz)
            local projected = ahead > 0.01 and projectForward(g, pose, ahead) or pose
            local pok,pwhy,_,pstage = checkFace(self,guard,projected,areas,reader,'projected')
            if pok == true or (pok == false and (pwhy == 'outside' or pwhy == 'scope')) then
                return 'defer',why,nil,stage
            end
            return pok,pwhy,nil,pstage
        end
        return ok,why,nil,stage
    end
    return inspectRunout(self,guard,pose,areas,reader,finishing and corner)
end

--- Build a reusable lowering-contact checker aligned with protectWork(true)
--- for CpHeadlandTurnCheck / CpSmartTurnEntry stop selection. Physical transit
--- may borrow flat neighbouring land, while the chosen lowering stop must keep
--- every real working face strictly inside authorized work ground.
function CpFieldArcController:makeLowerContactCheck(sweep)
    local s = self.s
    if self.failure or not self.rig or not s or not s.recovery or not sweep or not sweep.geometry then
        return nil
    end
    if s.recovery.plan then return nil end
    local g = sweep.geometry
    local mode = CpVehicleSettings.getTurnBoundaryMode(s.settings)
    local guard = sweep.boundary or CpFieldBoundaryGuard(self.vehicle, g, mode)
    local native = not s.demand and not self.soilTool and not self.hasWorkAreas
    if native and not self.active and self.margin <= 0 then
        return nil
    end
    local reader = s.demand and s.demand.reader
    if reader then
        local current, why = s.demand:current(true)
        if not current then
            if why ~= 'unknown' then
                return function()
                    return nil, {kind = 'unknown', reason = why or 'changed', part = 'tool'}
                end
            end
            reader = nil
        end
    end
    local areas, report = CpArcWorkCheck.measure(self.vehicle, g, s.workWidth, false)
    if not areas or not areas.complete then
        local reason = report and report.reason or 'missing working geometry'
        if not (self.active and self.active.kind ~= 'original line, verify ground') and not self.scan and
                not (s.turnContext and s.turnContext.arcReference) then
            areas = CpArcWorkCheck.contactEnvelope(self.vehicle, g, s.workWidth)
        end
        if not areas or not areas.contactOnly then
            return function()
                return nil, {kind = 'unknown', reason = reason, part = 'tool'}
            end
        end
    end
    local function allowed(x, z)
        return workPermission(self, guard, x, z, reader, true)
    end
    return function(pose)
        local ok, x, z, reason = CpArcWorkCheck.workAllowed(g, areas, pose, allowed, false)
        if ok then return true end
        if ok == false then
            return false, {kind = 'boundary', reason = reason or 'work contact', part = 'tool',
                    workContact = true, x = x, z = z}
        end
        return nil, {kind = 'unknown', reason = reason or 'work contact unavailable', part = 'tool'}
    end
end

function CpFieldArcController:protectWork(beforeLower,context)
    if self.failure then return false end
    local ok,safe,reason,hit,stage = pcall(inspectContact,self,beforeLower,context)
    if not ok then reason,safe,stage = tostring(safe),nil,'contact query' end
    if safe == true then
        if beforeLower then
            self.heldAt = nil
            self.deferringLower = nil
            self.deferredAt = nil
        end
        return true
    end
    if safe == 'defer' then
        if not self.deferringLower then
            self.s:info('Deferring lower while approaching start (dz=%.2f): %s (%s)',
                    context and context.dz or 0, tostring(reason), tostring(stage))
        end
        self.heldAt = nil
        self.deferringLower = true
        self.deferredAt = g_time
        self.nextFootprint = 0
        return false, true
    end
    if beforeLower then
        self.deferringLower = nil
        self.deferredAt = nil
    end
    local s = self.s
    s:setMaxSpeed(0)
    self.nextFootprint = 0
    local moving = hit and hit.kind == 'moving'
    local message = string.format('%s %s (%s): %s',beforeLower and 'before lower' or 'working',
            stage or 'unknown stage',safe == nil and 'unverified' or 'denied',tostring(reason))
    if beforeLower and (moving or safe == nil) then
        if not self.heldAt then
            self.heldAt = g_time
            s:info('Work held, %s',message)
        end
        self.contactSweep = nil
        if g_time-self.heldAt < (moving and 15000 or 4000) then return false end
    end
    self.heldAt = nil
    -- Only a real alignment error belongs to the realignment state
    -- machine. A denied operation never consumes an approach attempt.
    if not beforeLower and safe == false and s.state == s.states.TURNING and s.aiTurn and
            s.aiTurn:isFinishingRow() and (hit or stage:find('^run%-out')) then
        s:info('Guarded finish interrupted, %s',message)
        s.recovery:interruptTurn(s.aiTurn,false)
    else
        local key
        if safe == nil then key = 'CP_fieldwork_unverified'
        elseif reason == 'crop' then key = 'CP_coverage_cropProtected'
        elseif reason == 'permission' or reason == 'field access' or reason == 'no off-field access' then
            key = 'CP_fieldwork_noAccess'
        elseif not hit then key = 'CP_demand_blocked' end
        self:stop(message,true,key)
    end
    return false
end

function CpFieldArcController:stop(reason,boundary,key)
    if self.failure then return end
    self.s:info('Work withheld at main waypoint %s: %s',tostring(self.course:getCurrentWaypointIx()),tostring(reason))
    self.failure = boundary and AIMessageCpBoundaryUnsafe or AIMessageCpCornerIncomplete
    self.reasonKey = key
    self.deferringLower = nil
    self.deferredAt = nil
    self:clear()
    self.s:setMaxSpeed(0)
    self.s:raiseImplements()
end

local function workPath(self,bend,ix)
    local course,rig = self.course,self.rig
    local from,to = math.max(bend.first,self.s.startWaypointIx),bend.last
    local lead = math.max(rig.width,rig.requiredRadius,2*rig.towLength)
    local tail = math.max(rig.width,1.5*rig.towLength,-rig.backMarker)+2
    while from > math.max(self.s.startWaypointIx,ix) and workEdge(course,from-1) and
            course:getDistanceBetweenWaypoints(from,bend.first) < lead do from=from-1 end
    while workEdge(course,to) and course:getDistanceBetweenWaypoints(bend.last,to) < tail do to=to+1 end
    if to-from > 256 or to <= from then return end
    local path = {first=math.max(1,bend.first-from+1),last=bend.last-from+1,
            live=true, minimumRadius=rig.requiredRadius, signedTurn=bend.turn, targets={}}
    if course.headlandClockwise ~= nil then
        path.convex = (bend.turn < 0) == course.headlandClockwise
    end
    for i = from,to do
        local p = course:getWaypoint(i)
        path[#path+1] = {x=p.x,z=p.z,ix=i}
    end
    path.samples = CpArcWorkCheck.targets(path,rig.width)
    return path
end

-- Intersection of the original two straight work lines. Do not extrapolate
-- past an unrelated bend or select the opposite side of a concave corner.
local function tangents(course,bend)
    local a,b = course:getWaypoint(bend.first),course:getWaypoint(bend.last)
    local t,u = heading(course:getWaypoint(bend.first-1),a),heading(b,course:getWaypoint(bend.last+1))
    local cross = math.sin(u-t)
    if math.abs(cross)<0.1 or math.abs(bend.turn) >= math.rad(150) then return end
    local dx,dy = b.x-a.x,a.z-b.z
    local incoming = (dx*math.sin(u)-dy*math.cos(u))/cross
    local outgoing = (dy*math.cos(t)-dx*math.sin(t))/cross
    local run = course:getDistanceBetweenWaypoints(bend.first,bend.last)
    if incoming < 0.1 or outgoing < 0.1 or math.max(incoming,outgoing) > math.min(60,run*2) then return end
    return {x=a.x+incoming*math.cos(t),z=a.z-incoming*math.sin(t),t=t,u=u,entry=incoming,exit=outgoing}
end

local function at(corner,t,d,side)
    return corner.x+d*math.cos(t)-side*math.sin(t),corner.z-d*math.sin(t)-side*math.cos(t)
end

local function fullScope(self)
    local c = self.course
    return not c.cpDemandScope and not c:wasEditedByCourseEditor() and
            (c.cpFieldGenerated or c.cpResume and c.cpResume.source.cpFieldGenerated) and
            (c:getName() or '') == ''
end

-- The original outer field edge can lie between a rounded centreline and
-- the tangent intersection. Keep those points for read-only verification;
-- never widen a local course or authorize a repair by extrapolation.
local function addOuterTargets(self,bend,path,corner,guard)
    if not corner or not fullScope(self) or self.course:getHeadlandNumber(bend.first) ~= 1 then return end
    local side = (bend.turn > 0 and -1 or 1)*(self.rig.width/2-0.1)
    local reader = self.s.demand.reader
    local function samplePoint(x, z, edgeIx)
        if guard:insideWorkMargin(x,z,self.margin) and guard:allowsWork(x,z,reader) and
                reader:sample(x,z,true)=='needed' then
            path.targets[#path.targets+1] = {x=x,z=z,edgeIx=edgeIx,unmapped=true}
        end
    end
    local miter = math.min(self.rig.width, math.abs(side) * math.tan(math.min(math.rad(140), math.abs(bend.turn)) / 2))
    local legs = {
        {corner.t, -corner.entry, miter, bend.first},
        {corner.u, -miter, corner.exit, bend.last-1}
    }
    for _,leg in ipairs(legs) do
        local span = leg[3] - leg[2]
        local n = math.max(1, math.ceil(math.abs(span)))
        for j=1,n do
            local d = leg[2] + span*(j-0.5)/n
            local x,z = at(corner,leg[1],d,side)
            samplePoint(x, z, leg[4])
        end
    end
end

local function soilOperation(s)
    local kind = s.demand and s.demand.reader and s.demand.reader.kind
    return kind == 'plow' or kind == 'cultivator' or kind == 'weeder' or kind == 'stonePicker' or kind == 'roller'
end

-- The turn controller obtains fresh markers, steering length and radius at
-- the bend. Use these same values for both the tractor sweep and contact test.
local function checkTurn(self,corner,allowed,base,profile,sweep,guard,front,back)
    local s = self.s
    local _, steering = AIUtil.getSteeringParameters(self.vehicle)
    local rig = setmetatable({toolOffsetX=base,width=s.workWidth,boundaryMode=self.boundaryMode,canReverse=true,
            frontMarker=front,backMarker=back,towLength=steering,requiredRadius=AIUtil.getTurningRadius(self.vehicle)},
            {__index=self.rig})
    local smartRaise = CpVehicleSettings.isSmartRaise(s.settings)
    local smartLower = CpVehicleSettings.isSmartLower(s.settings)
    local raiseLate = CpVehicleSettings.raiseLate(s.settings)
    local lowerEarly = CpVehicleSettings.lowerEarly(s.settings)
    local clear,why,plan = CpFieldRouteCheck.checkCornerClearance(corner,rig,profile,sweep,guard,
            smartRaise,smartLower,raiseLate,lowerEarly,allowed)
    if not clear then return clear,why end
    local ok,reason = CpFieldRouteCheck.checkTangents(corner,rig,profile,allowed,
            smartRaise,smartLower,raiseLate,lowerEarly,plan)
    if not ok then return ok,reason end
    return plan
end

-- A conditional turn stored in a course does not carry the folded preview's
-- permissions. Measure the unfolded rig and bound each tangent by the usable
-- straight work run, including when the course has been saved and reloaded.
local function measureCorner(self,tc)
    local s,c = self.s,self.course
    if self.mode == CpCourseGeneratorSettings.HEADLAND_CORNER_MANUAL or tc.arcReference or not soilOperation(s)
            or not CpVehicleSettings.isSmartRaise(s.settings) or tc.backMarkerDistance >= 0
            or not AIUtil.canBackAtHeadland(self.vehicle) or not self.rig then return end
    local ix,v = tc.turnEndWpIx,tc.turnEndWp
    if ix < 3 or ix >= c:getNumberOfWaypoints() or not v:isHeadlandTurn() then return end
    local t,u = heading(tc.beforeTurnStartWp,tc.turnStartWp),heading(v,tc.afterTurnEndWp)
    local angle = delta(t,u)
    if c.headlandClockwise == nil or (angle < 0) ~= c.headlandClockwise or
            math.abs(angle) < math.rad(30) or math.abs(angle) >= math.rad(150) then return end
    local function reach(step,dir)
        local d = 0
        for n=1,96 do
            local i = ix+n*step
            if not CpDemandPlanner.isWorkEdge(c,step > 0 and i-1 or i) then break end
            local p = c:getWaypoint(i)
            local dx,dy = p.x-v.x,v.z-p.z
            local along = step*(dx*math.cos(dir)+dy*math.sin(dir))
            if along <= d or math.abs(dx*math.sin(dir)-dy*math.cos(dir)) > 0.03 then break end
            d = along
            if p:isHeadlandTurn() then d=d-s.workWidth/2 break end
            if d >= math.max(self.rig.rigLength,2*s.workWidth) then break end
        end
        return d
    end
    local corner = {x=v.x,z=v.z,t=t,u=u,entry=reach(-1,t),exit=reach(1,u)}
    if math.min(corner.entry,corner.exit) <= 0 then return end
    local sweep = CpRigSweep(self.vehicle,s:isTurnOnFieldActive(),self.rig)
    local guard = sweep.boundary or CpFieldBoundaryGuard(self.vehicle,sweep.geometry,self.boundaryMode)
    local base = c:getOffset()
    local areas,report = CpArcWorkCheck.measure(self.vehicle,sweep.geometry,s.workWidth,true)
    if (not areas or not areas.complete) and report and not report.folded and
            not report.consuming and not report.unknownOperation then
        -- After a recovery retreat the unfolded implement is temporarily raised;
        -- measure its unfolded pre-contact faces so corner preflight stays available.
        areas,report = CpArcWorkCheck.measure(self.vehicle,sweep.geometry,s.workWidth,false)
    end
    if not areas or report.folded or report.consuming or report.unknownOperation then return end
    local profile = CpArcWorkCheck.straightProfile(areas,sweep.geometry,s.workWidth,base)
    if not profile then return end
    local function allowed(x,z)
        return guard:allowsContact(x,z,s.demand.reader,self.margin)
    end
    local plan,reason = checkTurn(self,corner,allowed,base,profile,sweep,guard,
            tc.frontMarkerDistance,tc.backMarkerDistance)
    -- An indeterminate sweep cannot justify a longer approach than a
    -- positive obstruction. This limit leaves the turn for a stopped check.
    if not plan then
        local extra = math.min(2*s.workWidth,s.workWidth/2 * math.abs(math.cos(angle)/math.sin(angle)))
        plan = {blocked=true,reason=reason,interrupted=true,shortening=0,
                lift=extra-s.workWidth/2-tc.frontMarkerDistance}
    end
    return plan,reason
end

function CpFieldArcController:cornerPlan(tc)
    local ok,plan,why = pcall(measureCorner,self,tc)
    if not ok or why then
        self.s:debug('Headland turn %d preflight: %s',tc.turnEndWpIx,tostring(ok and why or plan))
    end
    if ok then return plan end
    return {blocked=true,interrupted=true,frontLimit=true,reason=tostring(plan)}
end

-- Reuse the normal turn, straight-back and alignment state machines with
-- a private tangent reference. No waypoint is changed in the assignment.
local function makeCorner(self,bend,corner,allowed,base,profile,sweep,guard)
    local s,c = self.s,self.course
    if not corner or not fullScope(self) or not AIUtil.canBackAtHeadland(self.vehicle) or not s.demand then
        return nil,'no in-scope reversing corner'
    end
    if c.headlandClockwise == nil or (bend.turn < 0) ~= c.headlandClockwise then
        return nil,'concave or unknown winding'
    end
    if not soilOperation(s) then return nil,'operation' end
    s:setFrontAndBackMarkers()
    local plan,reason = checkTurn(self,corner,allowed,base,profile,sweep,guard,s:getFrontAndBackMarkers())
    if not plan then return nil,reason end
    local function point(t,d)
        local x,z = at(corner,t,d,0)
        local attributes = c:getWaypoint(bend.first).attributes:clone()
        attributes:setHeadlandTurn(nil)
        return {x=x,z=z,attributes=attributes}
    end
    local points = {point(corner.t,-corner.entry-1),point(corner.t,-corner.entry),
            point(corner.u,0),point(corner.u,corner.exit),point(corner.u,corner.exit+1)}
    points[3].attributes:setHeadlandTurn(true)
    local reference = Course(self.vehicle,points,false)
    reference.headlandClockwise = c.headlandClockwise
    reference:setWorkWidth(s.workWidth)
    reference:setOffset(base,0)
    return reference,nil,plan
end

local function limitToWorkEdges(self,selection,first,last)
    local s,c = self.s,self.course
    selection.restricted = not s.demand.patches and not fullScope(self)
    if not selection.restricted then return end
    selection.fromIx,selection.toIx = first,last
    for _=1,96 do
        if not workEdge(c,selection.fromIx-1) or
                c:getDistanceBetweenWaypoints(selection.fromIx,first) > self.rig.rigLength then break end
        selection.fromIx = selection.fromIx-1
    end
end

-- A missing prediction cannot certify a bypass. Keep the original work
-- line and all independent point checks, with reduced speed on the bend.
local function deferReview(self,bend,reason)
    local s = self.s
    local audit = s.demand and s.demand.audit
    if audit then audit.uncertain,audit.arcUncertain = true,true end
    s:info('Bend %d..%d, keep original line for field review: %s',bend.first,bend.last,reason)
    local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle)
    self.active = {bend=bend,offsets=nil,through=bend.last,base=self.course:getOffset(),mode=self.boundaryMode,
            signature=sig,signatureReady=sigReady,kind='original line, verify ground'}
    local ix = s.ppc:getRelevantWaypointIx() or bend.first
    limitToWorkEdges(self,self.active,math.min(ix,bend.first),bend.last)
    self.scan = nil
end

local function prepare(self,bend,ix)
    local s,c = self.s,self.course
    local path = workPath(self,bend,ix)
    if not path or not path.samples then return deferReview(self,bend,'bend exceeds review budget') end
    local sweep = CpRigSweep(self.vehicle,s:isTurnOnFieldActive(),self.rig)
    local g = sweep.geometry
    if g and g.axleLength and g.axleLength > 0 then
        local h = g.hitchZ or 0
        path.effTow = math.sqrt(math.max(0, g.axleLength * g.axleLength - h * h))
    end
    local guard = sweep.boundary or CpFieldBoundaryGuard(self.vehicle,g,self.boundaryMode)
    local base = c:getOffset()
    local corner = tangents(c,bend)
    addOuterTargets(self,bend,path,corner,guard)
    local targets = {}
    for _, group in ipairs({path.samples,path.targets}) do
        for _,p in ipairs(group) do targets[#targets+1] = p end
    end
    if s.demand and not s.demand.audit:registerArc(path[path.first].ix,bend.last,targets) then
        return deferReview(self,bend,'cannot retain original bend targets')
    end
    local function allowed(x,z)
        return workPermission(self,guard,x,z,s.demand.reader)
    end
    local function probe(pose)
        return sweep:checkPose(pose)
    end
    local pose = sweep:currentPose()
    local report
    path.areas,report = CpArcWorkCheck.measure(self.vehicle,g,s.workWidth,true)
    -- Previously completed soil can be crossed by a plow but it cannot
    -- justify a new corner pass. Contact authorization is checked separately.
    path.required = function(x,z,status)
        if status == 'needed' then return true end
        if status == 'done' or status == 'none' then return false end
        return nil,'ground demand unavailable'
    end
    local scan = self.scan
    limitToWorkEdges(self,scan,path[1].ix,path[#path].ix)
    scan.path,scan.base,scan.corner,scan.allowed = path,base,corner,allowed
    local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle)
    scan.signature = sigReady and sig or nil
    scan.pose,scan.geometry,scan.probe,scan.sweep,scan.guard = pose,g,probe,sweep,guard
    scan.profile,scan.profileReason = CpArcWorkCheck.straightProfile(path.areas,g,s.workWidth,base)
    if path.first > 1 and path.last < #path and pose and scan.profile and scan.signature then
        scan.check = CpArcWorkCheck.begin(self.vehicle,g,path,s.workWidth,base,false,allowed,probe,pose)
    else
        scan.reason = report.reason or scan.profileReason or 'no verified approach or setup'
    end
end

local compensationScales = {1.0, 0.8, 0.6, 0.4, 0.25}

local function snapshotOffsets(path)
    local offsets
    for _, p in ipairs(path) do
        if p.offset and math.abs(p.offset) > 1e-4 and p.ix then
            offsets = offsets or {}
            offsets[p.ix] = p.offset
        end
    end
    return offsets
end

local function startNextCompensationScale(self, scan)
    local s, bend, path = self.s, scan.bend, scan.path
    local scaleIx = (scan.scaleIx or 0) + 1
    while scaleIx <= #compensationScales do
        local scale = compensationScales[scaleIx]
        scan.scaleIx = scaleIx
        local tryPeak = CpArcWorkCheck.compensate(path, path.first, path.last, bend.turn, bend.radius,
                self.rig.towLength, s.workWidth, scale, self.rig.requiredRadius)
        if tryPeak > 0 then
            scan.tryScale, scan.tryPeak = scale, tryPeak
            scan.peak = scan.peak or tryPeak
            scan.check = CpArcWorkCheck.begin(self.vehicle, scan.geometry, path, s.workWidth, scan.base, true,
                    scan.allowed, scan.probe, scan.pose)
            return true
        end
        scaleIx = scaleIx + 1
    end
    scan.check = nil
    return false
end

local function advance(self,scan)
    local s,c,bend = self.s,self.course,scan.bend
    local path,base,pose = scan.path,scan.base,scan.pose
    local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle)
    if (scan.signature and (not sigReady or scan.signature ~= sig)) or
            self.boundaryMode~=CpVehicleSettings.getTurnBoundaryMode(s.settings) or
            math.abs(c:getOffset()-base)>0.2 then return self:stop('equipment changed during bend review') end
    if scan.check then
        local done,pass,reason,info = CpArcWorkCheck.step(scan.check,6)
        if not done then return end
        if scan.scaleIx then
            scan.offsetReason = reason
            if pass then
                scan.compensated = true
                scan.peak = scan.tryPeak
                scan.bestOffsets = snapshotOffsets(path)
                scan.check = nil
            else
                local directInner = scan.info and scan.info.innerMissing or 0
                local candInner = info and info.innerMissing or 0
                local preservesInner = candInner <= directInner
                local improved = info and info.status == 'missed' and preservesInner and
                        (not scan.info or info.missing < (scan.info.missing or math.huge))
                local worseThanBest = scan.bestPartial and info and info.status == 'missed' and
                        preservesInner and info.missing > scan.bestPartial.missing
                if improved and (not scan.bestPartial or info.missing < scan.bestPartial.missing or
                        (info.missing == scan.bestPartial.missing and candInner < (scan.bestPartial.innerMissing or math.huge))) then
                    local offsets = snapshotOffsets(path)
                    if offsets then
                        scan.bestPartial = {
                            scale = scan.tryScale, peak = scan.tryPeak,
                            missing = info.missing, innerMissing = candInner, checked = info.checked,
                            offsets = offsets, reason = reason, info = info
                        }
                    end
                end
                if not worseThanBest and startNextCompensationScale(self, scan) then
                    return
                end
                scan.check = nil
            end
        else
            scan.direct,scan.reason,scan.info = pass,reason,info
            if not pass and reason ~= 'no authorized targets' then
                if startNextCompensationScale(self, scan) then
                    return
                end
            end
            scan.check = nil
        end
    end
    local direct,reason,info = scan.direct,scan.reason,scan.info
    local compensated,offsetReason,peak = scan.compensated,scan.offsetReason,scan.peak
    local decision = {bend=bend,offsets=nil,through=path[#path].ix,base=base,mode=self.boundaryMode,
            signature=scan.signature,signatureReady=scan.signature ~= nil,restricted=scan.restricted,fromIx=scan.fromIx,toIx=scan.toIx}
    if direct or compensated then
        if compensated then
            decision.offsets = scan.bestOffsets
        end
        decision.kind = direct and 'direct' or 'compensated'
    else
        if info and info.targetStatus == 'denied' and (info.exclusion == 'permission' or info.exclusion == 'crop') then
            local why = info.exclusion or 'no authorized targets'
            local key = why == 'crop' and 'CP_coverage_cropProtected' or 'CP_fieldwork_noAccess'
            return self:stop('Bend targets denied: '..why,true,key)
        end
        if path.first > 1 and scan.profile and pose and scan.signature and info and info.checked > 0 and
                (info.status == 'missed' or info.status == 'blocked') and math.abs(bend.turn) >= math.rad(30) then
            decision.reference,decision.cornerReason,decision.plan = makeCorner(self,bend,scan.corner,scan.allowed,base,scan.profile,
                    scan.sweep,scan.guard)
        end
        if decision.reference then
            decision.kind = 'full turn'
        elseif scan.bestPartial then
            decision.kind = 'partial compensation, verify ground'
            decision.offsets = scan.bestPartial.offsets
            peak = scan.bestPartial.peak
            offsetReason = string.format('partial %.0f%% (%d/%d pending)',
                    scan.bestPartial.scale * 100, scan.bestPartial.missing, scan.bestPartial.checked)
            if s.demand and s.demand.audit then
                s.demand.audit.uncertain, s.demand.audit.arcUncertain = true, true
            end
        else
            -- An unproven estimate or blocked bend preview must never trigger
            -- a raised local transfer. Follow the assigned route at turn speed
            -- under live guards and preserve the bend for ground verification.
            decision.kind = 'original line, verify ground'
            if s.demand and s.demand.audit then
                s.demand.audit.uncertain, s.demand.audit.arcUncertain = true, true
            end
        end
    end
    local coverage = info and info.checked>0 and (info.status=='clear' or info.status=='missed') and
            string.format('%d/%d pending',info.missing,info.checked) or 'unmeasured'
    if info then
        coverage = string.format('%s, %s/%s, excluded %d, inert %d',coverage,tostring(info.stage),
                tostring(info.targetStatus or info.status),info.excluded or 0,info.inert or 0)
    end
    s:info('Headland bend %d..%d, %.1f deg, R %.1f tow %.1f, direct %s (%s), correction %.2f m %s, corner %s -> %s',
            bend.first,bend.last,math.deg(bend.turn),bend.radius,self.rig.towLength,tostring(reason),
            coverage,peak or 0,tostring(offsetReason or 'not selected'),tostring(decision.cornerReason or
            (decision.reference and 'guarded' or 'not selected')),decision.kind)
    self.active,self.scan = decision,nil
    if decision.offsets then s.tightTurnOffset = 0 end
    s:updateFieldworkOffset(c)
end

local function enter(self,decision)
    local s,bend,reference = self.s,decision.bend,decision.reference
    self.index = self.index+1
    self:clear()
    s:resetApproachOffset()
    if not s.demand then return self:stop('no terrain audit for bypass') end
    if not reference then return end
    s:setFrontAndBackMarkers()
    local fm,bm = s:getFrontAndBackMarkers()
    reference:setOffset(self.course:getOffset(),0)
    local tc = TurnContext(self.vehicle,reference,2,3,s.turnNodes,s.workWidth,fm,bm,
            s:getTurnEndSideOffset(true),s:getTurnEndForwardOffset())
    tc.turnStartWpIx,tc.turnEndWpIx,tc.arcReference = bend.first,bend.last,reference
    tc.cpCornerPlan = decision.plan
    s.turnContext = tc
    s.ppc:setShortLookaheadDistance()
    s.aiTurn = CourseTurn(self.vehicle,s,s.ppc,s.proximityController,tc,self.course,s.workWidth)
    s.state = s.states.TURNING
end

local function decide(self)
    local s,c = self.s,self.course
    if s.state ~= s.states.WORKING or s.course ~= c or s.ppc:getCourse() ~= c or s.recovery.plan then
        if self.active or self.scan then self:clear() end
        return
    end
    local ix = s.ppc:getRelevantWaypointIx() or c:getCurrentWaypointIx()
    local selection = self.active
    if selection then
        if ix >= selection.through then
            self.index = self.index+1
            self:clear()
            return
        end
        if g_time >= self.nextCheck then
            self.nextCheck = g_time+300
            local sig, sigReady = CpActiveWorkAreas.signature(self.vehicle)
            if (selection.signature and (sigReady ~= selection.signatureReady or selection.signature ~= sig)) or
                    selection.mode ~= CpVehicleSettings.getTurnBoundaryMode(s.settings) or
                    math.abs(c:getOffset()-selection.base)>0.2 then
                return self:stop('implement or boundary mode changed during bend')
            end
        end
    else
        local bend = self.bends[self.index]
        if not bend then return end
        if ix >= bend.last then
            self.index = self.index+1
            self:clear()
            return
        end
        local lead = math.max(2*self.rig.towLength,self.rig.requiredRadius,self.rig.width)
        if ix < bend.first and c:getDistanceBetweenWaypoints(ix,bend.first) > lead+CourseGenerator.cMaxEdgeLength then return end
        for i = ix,bend.first-1 do if not workEdge(c,i) then return end end
        if s.demand and s.demand.patches and s.demand.patchByIx[ix] ~= s.demand.patchByIx[bend.first] then return end
        if not self.scan then
            bend.attempts = (bend.attempts or 0)+1
            if bend.attempts > 3 then return deferReview(self,bend,'bend review attempts exhausted') end
            self.scan = {bend=bend, started=g_time, reserve=math.max(self.rig.width,self.rig.towLength)}
            prepare(self,bend,ix)
            if not self.scan then return end
        end
        if g_time-self.scan.started > 60000 then return deferReview(self,bend,'bend review timeout') end
        advance(self,self.scan)
        selection = self.active
    end
    if selection and selection.kind == 'full turn' and selection.reference and
            s.ppc:getCurrentWaypointIx() >= selection.bend.first then
        enter(self,selection)
    end
end

function CpFieldArcController:update(dt)
    if self.failure or not self.rig or self.s.frozen or self.s:isBeingHeld() then return end
    if self.detection and not pcall(detectLegacy,self,dt) then self.detection=nil end
    local ok,reason = pcall(decide,self)
    if not ok then
        -- A failed optional estimate may leave the assigned work line
        -- intact. Never downgrade a failure while executing a maneuver.
        if self.scan and self.s.state == self.s.states.WORKING and self.s.ppc:getCourse() == self.course then
            local recovered = pcall(deferReview,self,self.scan.bend,tostring(reason))
            if recovered then return end
        end
        self:stop(reason)
    end
end
