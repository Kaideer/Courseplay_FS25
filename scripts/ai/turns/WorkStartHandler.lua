--- Handle all implements at the start of the row (or wherever the vehicle must start working and lower implements)
---@class WorkStartHandler
WorkStartHandler = CpObject()

local maxHeadingError = math.rad(3)
local maxLateralError = 0.2
local settleHeadingMargin = math.rad(1.5)
local settleLateralMargin = 0.1
WorkStartHandler.maxStartOverrun = 0.2
WorkStartHandler.maxHeadingError = maxHeadingError
WorkStartHandler.maxLateralError = maxLateralError
WorkStartHandler.settleHeadingError = maxHeadingError + settleHeadingMargin
WorkStartHandler.settleLateralError = maxLateralError + settleLateralMargin

-- The forward recovery simulator must satisfy exactly the live tolerances.
-- Optional settled=true applies bounded hydraulic-drop hysteresis only after
-- an already-approved stopped entry has passed the strict initial gate.
function WorkStartHandler.withinTolerance(side, yaw, center, settled)
    local lateral = settled and WorkStartHandler.settleLateralError or maxLateralError
    local heading = settled and WorkStartHandler.settleHeadingError or maxHeadingError
    return math.abs(side) <= lateral and math.abs(yaw) <= heading
            and math.abs(center) <= lateral
end

local function headingError(node, workStartNode)
    local x, _, z = localDirectionToLocal(node, workStartNode, 0, 0, 1)
    return math.atan2(x, z)
end

-- Resolve an attached implement's true working heading error relative to workStartNode.
-- Standard forward implements (|rawYaw| <= 45 deg) use their direction/root node directly;
-- orthogonally/reverse mounted modules (90/-90/180 deg, e.g. side-driving carriers or
-- reverse-mounted tools) derive the working forward axis from their real AI markers so
-- fixed cardinal mounting angles are never misread as misalignment while real skew or
-- jackknifed trailers are still strictly caught.
local function markerNormalInFrame(left, right, back, workStartNode, vehicle)
    if not left or not right then return nil end
    local lx, _, lz = localToLocal(left, workStartNode, 0, 0, 0)
    local rx, _, rz = localToLocal(right, workStartNode, 0, 0, 0)
    local bx, bz = lx - rx, lz - rz
    local len = math.sqrt(bx * bx + bz * bz)
    if len <= 0.05 then return nil end
    local nx, nz = -bz / len, bx / len
    local fx, fz
    if back then
        local backX, _, backZ = localToLocal(back, workStartNode, 0, 0, 0)
        local dx, dz = (lx + rx) * 0.5 - backX, (lz + rz) * 0.5 - backZ
        if dx * dx + dz * dz > 0.0025 then fx, fz = dx, dz end
    end
    if not fx and vehicle and vehicle.getAIDirectionNode then
        local vx, _, vz = localDirectionToLocal(vehicle:getAIDirectionNode(), workStartNode, 0, 0, 1)
        if vx * vx + vz * vz > 0.01 then fx, fz = vx, vz end
    end
    if fx and (nx * fx + nz * fz) < 0 then
        nx, nz = -nx, -nz
    end
    return math.atan2(nx, nz)
end

function WorkStartHandler.getWorkingHeadingError(object, workStartNode, vehicle, left, right, back)
    local dirNode = (object.getAIDirectionNode and object:getAIDirectionNode()) or object.rootNode
    local raw = headingError(dirNode, workStartNode)
    if math.abs(raw) <= math.rad(45) then
        return raw
    end
    local markerYaw = markerNormalInFrame(left, right, back, workStartNode, vehicle)
    if markerYaw ~= nil then
        return markerYaw
    end
    return raw
end

--- World-space math heading (atan2(-z, x)) of an implement's true working forward direction.
function WorkStartHandler.getWorkingHeadingWorld(object, vehicle, left, right, back)
    local dirNode = (object.getAIDirectionNode and object:getAIDirectionNode()) or object.rootNode
    local dx, _, dz = localDirectionToWorld(dirNode, 0, 0, 1)
    if not (dx * dx + dz * dz > 0.01) then return nil end
    local raw = math.atan2(-dz, dx)
    local ref = vehicle and vehicle.getAIDirectionNode and vehicle:getAIDirectionNode()
    if ref and left and right then
        local rx, _, rz = localDirectionToWorld(ref, 0, 0, 1)
        if rx * rx + rz * rz > 0.01 then
            local refYaw = math.atan2(-rz, rx)
            local rel = math.atan2(math.sin(raw - refYaw), math.cos(raw - refYaw))
            if math.abs(rel) > math.rad(45) then
                local lx, _, lz = getWorldTranslation(left)
                local rmx, _, rmz = getWorldTranslation(right)
                local bx, bz = lx - rmx, lz - rmz
                local len = math.sqrt(bx * bx + bz * bz)
                if len > 0.05 then
                    local nx, nz = -bz / len, bx / len
                    local fx, fz
                    if back then
                        local bkx, _, bkz = getWorldTranslation(back)
                        local mx, mz = (lx + rmx) * 0.5 - bkx, (lz + rmz) * 0.5 - bkz
                        if mx * mx + mz * mz > 0.0025 then fx, fz = mx, mz end
                    end
                    if not fx then fx, fz = rx, rz end
                    if nx * fx + nz * fz < 0 then nx, nz = -nx, -nz end
                    return math.atan2(-nz, nx)
                end
            end
        end
    end
    return raw
end

--- The node is on the tractor's offset course. The working centre must follow the original
--- row, which is xOffset metres to the left in the node's local frame.
---@param vehicle table
---@param workStartNode number
---@param xOffset number|nil
---@param errors table|nil collect signed errors for the low-frequency entry diagnostic
---@param settled boolean|nil true only after a stopped entry was strictly approved
---@return boolean
function WorkStartHandler.isAlignedForWork(vehicle, workStartNode, xOffset, errors, settled)
    local lateralLimit = settled and WorkStartHandler.settleLateralError or maxLateralError
    local headingLimit = settled and WorkStartHandler.settleHeadingError or maxHeadingError
    local directionNode = vehicle:getAIDirectionNode()
    local dx = localToLocal(directionNode, workStartNode, 0, 0, 0)
    local heading = headingError(directionNode, workStartNode)
    local aligned = WorkStartHandler.withinTolerance(dx, heading, 0, settled)
    if errors then errors.x, errors.yaw, errors.toolYaw = dx, math.deg(heading), 0 end
    if not aligned and not errors then return false end
    -- A front mower and its two side units have different centre lines. Check each
    -- implement's heading, but centre the combined working width on the row.
    local outerLeft, outerRight = -math.huge, math.huge
    for _, object in pairs(vehicle:getChildVehicles()) do
        local left, right, back = WorkWidthUtil.getAIMarkers(object, true)
        if left then
            if object ~= vehicle then
                local toolHeading = WorkStartHandler.getWorkingHeadingError(object, workStartNode, vehicle, left, right, back)
                if errors and math.abs(math.deg(toolHeading)) > math.abs(errors.toolYaw) then
                    errors.toolYaw = math.deg(toolHeading)
                end
                aligned = aligned and math.abs(toolHeading) <= headingLimit
                if not aligned and not errors then return false end
            end
            -- Reversible plows may swap the two markers.
            local leftX = localToLocal(left, workStartNode, 0, 0, 0)
            local rightX = localToLocal(right, workStartNode, 0, 0, 0)
            outerLeft = math.max(outerLeft, leftX, rightX)
            outerRight = math.min(outerRight, leftX, rightX)
        end
    end
    local center = outerLeft ~= -math.huge and (outerLeft + outerRight) / 2 - (xOffset or 0) or 0
    if errors then errors.toolX = center end
    return aligned and math.abs(center) <= lateralLimit
end

---@param vehicle table
---@param driveStrategy AIDriveStrategyFieldWorkCourse
function WorkStartHandler:init(vehicle, driveStrategy, turnContext)
    self.logger = Logger('WorkStartHandler', Logger.level.debug, CpDebug.DBG_TURN)
    self.vehicle = vehicle
    self.driveStrategy = driveStrategy
    self.turnContext = turnContext
    -- Derive the actual target offset once. The course offset can change during a turn,
    -- e.g. when a reversible plow switches sides.
    self.xOffset = worldToLocal(turnContext.turnEndWpNode.node, turnContext.turnEndWp:getPosition())
    -- Vine rows and combine/forage-harvester strategies use their own row-entry protocols.
    self.requireAlignment = not driveStrategy:is_a(AIDriveStrategyVineFieldWorkCourse) and
            not (AIDriveStrategyCombineCourse and driveStrategy:is_a(AIDriveStrategyCombineCourse))
    self.settings = vehicle:getCpSettings()
    self.objectsAlreadyLowered = {}
    self.nObjectsAlreadyLowered = 0
    self.objectsToLower = {}
    self.nObjectsToLower = 0
    for _, object in pairs(vehicle:getChildVehicles()) do
        local aiLeftMarker, aiRightMarker, aiBackMarker = WorkWidthUtil.getAIMarkers(object, true)
        if aiLeftMarker then
            self.objectsToLower[object] = true
            self.nObjectsToLower = self.nObjectsToLower + 1
            self.logger:debug(self.vehicle, '%s has AI markers, will lower', CpUtil.getName(object))
        else
            self.logger:debug(self.vehicle, '%s has no AI markers, no need to lower', CpUtil.getName(object))
        end
    end
end

function WorkStartHandler:isAligned(workStartNode, settled, errors)
    if not self.requireAlignment then return true end
    return WorkStartHandler.isAlignedForWork(self.vehicle, workStartNode, self.xOffset, errors, settled)
end

---@return boolean true if all implements are being lowered (they not necessarily have been completely lowered yet)
function WorkStartHandler:allLowered()
    return self.nObjectsAlreadyLowered == self.nObjectsToLower
end

---@return boolean true if at least one implement has been lowered
function WorkStartHandler:oneLowered()
    return self.nObjectsAlreadyLowered > 0
end

-- A lowering command only starts the hydraulics. Do not switch back to
-- forward drive on the same update or until GIANTS and the controllers agree.
function WorkStartHandler:readyAfterReverse()
    if not self.reverseLoweredAt then return true end
    if not AIUtil.isStopped(self.vehicle) or
            g_time - self.reverseLoweredAt < math.max(200, self.driveStrategy:getLoweringDurationMs()) then
        return false
    end
    for tool in pairs(self.objectsToLower) do
        if tool.spec_aiImplement and tool.spec_aiImplement.needsLowering and tool.getIsLowered and
                tool:getIsLowered() == false then return false end
    end
    return self.driveStrategy:getCanContinueWork()
end

--- Call this in update loop while the vehicle is approaching the start of the row. This will lower the implements
--- individually as they reach the work start node. Call until WorkStartHandler:allLowered() returns true.
---@param workStartNode number same as turn end node as in TurnContext, a node pointing into same direction as the row being started
---@param reversing boolean are we reversing? When reversing towards the work start, we'll have to lower all implements at the
--- same time, once all of them are beyond the work start node.
---@return number distance between the work start and the implement furthest to the work start in meters,
---<0 when driving forward
---@return boolean true if an implement would miss the start and we need another approach
function WorkStartHandler:lowerImplementsAsNeeded(workStartNode, reversing)
    self.waitForStop = false
    self.lastMissReason = nil
    if self.reverseLoweredAt then
        local errors = {}
        if not self:isAligned(workStartNode, true, errors) then
            self.lastMissReason = string.format(
                    'post-lower alignment lost (tractor %.2f deg/%.3f m, tool %.2f deg/%.3f m, limit %.1f deg/%.2f m)',
                    errors.yaw or 0, errors.x or 0, errors.toolYaw or 0, errors.toolX or 0,
                    math.deg(WorkStartHandler.settleHeadingError), WorkStartHandler.settleLateralError)
            if self.logger then
                self.logger:debug(self.vehicle, '%s', self.lastMissReason)
            end
            return 0, true
        end
        return 0, false
    end
    local entry = self.turnContext and self.turnContext.smartEntry
    -- Only apply settle hysteresis pre-lower when a stopped smart entry has
    -- already passed strict alignment at standstill and is holding 150 ms.
    local settled = reversing and entry ~= nil and entry.stopped == true
    local aligned = self:isAligned(workStartNode, settled)
    -- Braking changes the speed-based lowering distance. Recheck a held
    -- command even if the new distance would briefly hide the trigger.
    local arcs = self.driveStrategy.fieldArcs
    if arcs and arcs.heldAt then
        local heldContext
        if not reversing and self.heldObject and not self.objectsAlreadyLowered[self.heldObject] then
            local _, heldDz, heldLoweringDistance = self:shouldLowerThisImplement(self.heldObject, workStartNode, reversing, aligned)
            heldContext = {
                reversing = reversing,
                dz = heldDz,
                loweringDistance = heldLoweringDistance,
            }
        end
        local allowed, deferred = arcs:protectWork(true, heldContext)
        if not allowed and not deferred then
            self.waitForStop = true
            return -1, false
        end
        self.heldObject = nil
    end
    local function lowerThis(object)
        self.objectsAlreadyLowered[object] = true
        self.nObjectsAlreadyLowered = self.nObjectsAlreadyLowered + 1
        self.logger:debug(self.vehicle, 'Lowering implement %s, %d left', CpUtil.getName(object),
                self.nObjectsToLower - self.nObjectsAlreadyLowered)
        object:aiImplementStartLine()
    end

    local allShouldBeLowered, dz = aligned, 0
    local missedStart = not aligned and self:oneLowered()
    if missedStart then
        self.lastMissReason = 'alignment lost while lowering'
    end
    for object in pairs(self.objectsToLower) do
        local shouldLowerThis, thisDz, loweringDistance = self:shouldLowerThisImplement(object, workStartNode, reversing, aligned)
        if shouldLowerThis and not self.objectsAlreadyLowered[object] and arcs then
            local allowed, deferred = arcs:protectWork(true, {
                reversing = reversing,
                dz = thisDz,
                loweringDistance = loweringDistance,
            })
            if not allowed then
                if deferred then
                    shouldLowerThis = false
                else
                    if arcs.heldAt then self.heldObject = object end
                    self.waitForStop = true
                    return -1, false
                end
            else
                self.heldObject = nil
            end
        end
        if shouldLowerThis and self.driveStrategy.demand and not self.objectsAlreadyLowered[object] then
            if not self.driveStrategy.demand:allowLower(self.turnContext.turnEndWpIx, reversing) then
                return -1, false
            end
            self.demandAuthorized = self.driveStrategy.demand.patches or self.driveStrategy.recovery.plan
        end
        -- this must be called before the implement is lowered, for instance to rotate the plow before lowering it.
        -- ideally, this should all be in the PlowController since it is internal to the plow.
        self.driveStrategy:raiseControllerEvent(AIDriveStrategyCourse.onTurnEndProgressEvent,
                workStartNode, reversing, shouldLowerThis, self.turnContext:shouldPlowBeOnTheLeft())
        -- The ending phase can begin while the tractor is still crossing the row.
        -- Retry once the tool reaches the line on the final forward approach. In
        -- reverse there is still room to straighten up behind the line.
        if self.requireAlignment and not reversing and not self.objectsAlreadyLowered[object] and not self.demandAuthorized and
                thisDz > WorkStartHandler.maxStartOverrun and
                self.turnContext:isDirectionCloseToEndDirection(self.vehicle:getAIDirectionNode(), 30) then
            missedStart = true
            self.lastMissReason = self.lastMissReason or string.format('overshot work start dz=%.2f m', thisDz)
        end
        if reversing then
            dz = math.max(dz, thisDz)
            allShouldBeLowered = allShouldBeLowered and shouldLowerThis
        else
            dz = math.min(dz, thisDz)
            if shouldLowerThis and not missedStart and not self.objectsAlreadyLowered[object] then
                lowerThis(object)
                if self:oneLowered() then
                    self.driveStrategy:raiseControllerEvent(AIDriveStrategyCourse.onLoweringEvent)
                end
                if self:allLowered() then
                    self.vehicle:raiseStateChange(VehicleStateChange.AI_START_LINE)
                end
            end
        end
    end
    if reversing and allShouldBeLowered then
        if self.driveStrategy.recovery then
            if not AIUtil.isStopped(self.vehicle) then
                self.stationarySince = nil
                self.waitForStop = true
                return dz, false
            end
            self.stationarySince = self.stationarySince or g_time
            if g_time - self.stationarySince < 150 then
                self.waitForStop = true
                return dz, false
            end
            self.reverseLoweredAt = g_time
        end
        self.logger:debug(self.vehicle, 'Reversing and now all implements should be lowered')
        for object in pairs(self.objectsToLower) do
            lowerThis(object)
        end
        self.driveStrategy:raiseControllerEvent(AIDriveStrategyCourse.onLoweringEvent)
        self.vehicle:raiseStateChange(VehicleStateChange.AI_START_LINE)
    end
    return dz, missedStart
end

---@param object table is a vehicle or implement object with AI markers (marking the working area of the implement)
---@param workStartNode number node at the first waypoint of the row, pointing in the direction of travel. This is where
--- the implement should be in the working position after a turn
---@param reversing boolean are we reversing? When reversing towards the turn end point, we must lower the implements
--- when we are _behind_ the turn end node (dz < 0), otherwise once we reach it (dz > 0)
---@param aligned boolean whether the entire rig is ready to start work on this line
---@return boolean, number whether to lower, signed distance to the work start in metres
function WorkStartHandler:shouldLowerThisImplement(object, workStartNode, reversing, aligned)
    local aiLeftMarker, aiRightMarker, aiBackMarker = WorkWidthUtil.getAIMarkers(object, true)
    local dxLeft, _, dzLeft = localToLocal(aiLeftMarker, workStartNode, 0, 0, 0)
    local dxRight, _, dzRight = localToLocal(aiRightMarker, workStartNode, 0, 0, 0)
    local dxBack, _, dzBack = localToLocal(aiBackMarker, workStartNode, 0, 0, 0)
    local loweringDistance
    if self.driveStrategy.recovery and CpVehicleSettings.isSmartLower(self.settings) then
        -- Start the hydraulics early enough to be down when the leading
        -- marker reaches the line. Material controllers retain the final veto.
        local speed = math.abs(self.vehicle.lastSpeedReal or self.vehicle.lastSpeed or 0)
        loweringDistance = speed * self.driveStrategy:getLoweringDurationMs() + 0.3
    elseif AIUtil.hasAIImplementWithSpecialization(self.vehicle, SowingMachine) then
        -- sowing machines are stopped while lowering, but leave a little reserve to allow for stopping
        -- TODO: rather slow down while approaching the lowering point
        loweringDistance = 0.5
    else
        -- others can be lowered without stopping so need to start lowering before we get to the turn end to be
        -- in the working position by the time we get to the first waypoint of the next row
        loweringDistance = math.min(self.vehicle.lastSpeed, self.settings.turnSpeed:getValue() / 3600) *
                self.driveStrategy:getLoweringDurationMs() + 0.5 -- vehicle.lastSpeed is in meters per millisecond
    end
    if not self.requireAlignment then
        aligned = CpMathUtil.isSameDirection(object.rootNode, workStartNode, 15)
    end
    -- some implements, especially plows may have the left and right markers offset longitudinally
    -- so if the implement is aligned with the row direction already, then just take the front one
    -- if not aligned, work with an average
    local dzFront = aligned and math.max(dzLeft, dzRight) or (dzLeft + dzRight) / 2
    local dxFront = (dxLeft + dxRight) / 2
    self.logger:debugSparse(self.vehicle, '%s: dzLeft = %.1f, dzRight = %.1f, aligned = %s, dzFront = %.1f, dxFront = %.1f, dzBack = %.1f, loweringDistance = %.1f, reversing %s',
            CpUtil.getName(object), dzLeft, dzRight, aligned, dzFront, dxFront, dzBack, loweringDistance, tostring(reversing))
    local dz = self.driveStrategy:getImplementLowerEarly() and dzFront or dzBack
    local entry = self.turnContext.smartEntry
    if reversing and entry then
        -- The very same tractor target was used for the sweep, braking and
        -- positioning. Do not reapply a second marker offset here.
        local distance = CpSmartTurnEntry.distance(self.vehicle, entry)
        local maxDistance = entry.stopped == true and CpSmartTurnEntry.settleDistance or 0.2
        return aligned and entry.stopped == true and math.abs(distance) <= maxDistance, distance, loweringDistance
    end
    if self.requireAlignment and not aligned then
        return false, dz, loweringDistance
    elseif reversing then
        return dz < 0, dz, loweringDistance
    else
        -- Ordinary fieldwork already checks the offset-adjusted working centre in isAligned.
        -- Keep the original lateral check for specialized turns.
        if self.requireAlignment then
            return dz > -loweringDistance, dz, loweringDistance
        end
        -- dz will be negative as we are behind the target node. Also, dx must be close enough, otherwise
        -- we'll lower them way too early if approaching the turn end from the side at about 90° (and we
        -- want a constant value here, certainly not the loweringDistance which changes with the current speed
        -- and thus introduces a feedback loop, causing the return value to oscillate, that is, we say should be
        -- lowered, than the vehicle stops, but now the loweringDistance will be low, so we say should not be
        -- lowering, vehicle starts again, and so on ...
        local normalLoweringDistance = self.driveStrategy:getLoweringDurationMs() * self.settings.turnSpeed:getValue() / 3600
        return dz > -loweringDistance and math.abs(dxFront) < normalLoweringDistance * 1.5, dz, loweringDistance
    end
end
