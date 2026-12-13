--- Ground permission for a maneuver, separate from the rig collision
--- detector. Passing a headland with a wheel never extends the work mask.
CpFieldBoundaryGuard = CpObject()

local slab, spacing = 8, 0.75
local maxStaticCells = 16384
local neighborOffsets = {{1,0}, {-1,0}, {0,1}, {0,-1}}
local ringCache = setmetatable({}, {__mode = 'k'})
local staticFieldCaches = setmetatable({}, {__mode = 'k'})
local staticFallbackCaches = {}
local staticFallbackCount = 0

CpFieldBoundaryGuard.cacheStats = {
    ringHits = 0, ringMisses = 0,
    staticHits = 0, staticMisses = 0,
    vergeStaticHits = 0, vergeStaticMisses = 0
}

function CpFieldBoundaryGuard.clearCaches()
    ringCache = setmetatable({}, {__mode = 'k'})
    staticFieldCaches = setmetatable({}, {__mode = 'k'})
    staticFallbackCaches = {}
    staticFallbackCount = 0
end

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function hasMargin(margin)
    return finite(margin) and margin > 1e-4
end

-- Store edges once per overlapping horizontal band. Keep horizontal edges
-- too: a narrow island can be completely inside a large implement.
local function ring(points)
    if not points or #points < 3 or #points > 32768 then return end
    local n = #points
    local p1, pm, pn = points[1], points[math.floor((n + 1) / 2)], points[n]
    if not p1 or not pm or not pn then return end
    local cached = ringCache[points]
    if cached and cached.n == n and cached.x1 == p1.x and cached.z1 == p1.z and
            cached.xm == pm.x and cached.zm == pm.z and cached.xn == pn.x and cached.zn == pn.z then
        CpFieldBoundaryGuard.cacheStats.ringHits = CpFieldBoundaryGuard.cacheStats.ringHits + 1
        return cached.rows
    end
    local rows, a, budget, area = {}, points[n], 160000, 0
    for _, b in ipairs(points) do
        if not finite(a.x) or not finite(a.z) or not finite(b.x) or not finite(b.z) or
                math.abs(b.x) > 65536 or math.abs(b.z) > 65536 then return end
        local dx, dz = b.x-a.x, b.z-a.z
        local length2 = dx*dx + dz*dz
        if length2 > 1e-10 then
            area = area + a.x*b.z - b.x*a.z
            local first = math.floor(math.min(a.z,b.z)/slab)
            local last = math.floor(math.max(a.z,b.z)/slab)
            budget = budget - (last-first+1)
            if budget < 0 then return end
            local edge = {x=a.x, z=a.z, dx=dx, dz=dz, length2=length2, first=first}
            for i = first, last do
                rows[i] = rows[i] or {}
                rows[i][#rows[i]+1] = edge
            end
        end
        a = b
    end
    if finite(area) and math.abs(area) > 0.0001 then
        CpFieldBoundaryGuard.cacheStats.ringMisses = CpFieldBoundaryGuard.cacheStats.ringMisses + 1
        ringCache[points] = {
            n = n, x1 = p1.x, z1 = p1.z, xm = pm.x, zm = pm.z, xn = pn.x, zn = pn.z,
            rows = rows
        }
        return rows
    end
end

local function inside(rows, x, z)
    local row, hit = rows[math.floor(z/slab)], false
    if row then
        for _, e in ipairs(row) do
            if (e.z > z) ~= (e.z+e.dz > z) and e.x + (z-e.z)*e.dx/e.dz > x then hit = not hit end
        end
    end
    return hit
end

local function near(rows, x, z, reach)
    local first = math.floor((z-reach)/slab)
    for i = first, math.floor((z+reach)/slab) do
        local row = rows[i]
        if row then
            for _, e in ipairs(row) do
                if i == first or i == e.first then
                    local dx, dz = x-e.x, z-e.z
                    local t = math.max(0, math.min(1, (dx*e.dx+dz*e.dz)/e.length2))
                    if (dx-t*e.dx)^2 + (dz-t*e.dz)^2 <= reach^2 then return true end
                end
            end
        end
    end
    return false
end

local function closestEdge(rows, x, z, reach)
    local first = math.floor((z-reach)/slab)
    local best2, bx, bz = reach*reach, nil, nil
    for i = first, math.floor((z+reach)/slab) do
        local row = rows[i]
        if row then
            for _, e in ipairs(row) do
                if i == first or i == e.first then
                    local dx, dz = x-e.x, z-e.z
                    local t = math.max(0, math.min(1, (dx*e.dx+dz*e.dz)/e.length2))
                    local px, pz = e.x+t*e.dx, e.z+t*e.dz
                    local d2 = (x-px)^2 + (z-pz)^2
                    if d2 <= best2 then best2, bx, bz = d2, px, pz end
                end
            end
        end
    end
    if bx then return bx, bz, math.sqrt(best2) end
end

-- Exact rectangle vs. edge test in the axes of the articulated body.
local function intersects(rows, x, z, ux, uz, w, h)
    local radius = math.abs(uz)*w + math.abs(ux)*h
    local first = math.floor((z-radius)/slab)
    for i = first, math.floor((z+radius)/slab) do
        local row = rows[i]
        if row then
            for _, e in ipairs(row) do
                if i == first or i == e.first then
                    local dx, dz = e.x-x, e.z-z
                    local a, b = dx*ux+dz*uz, dz*ux-dx*uz
                    local da, db = e.dx*ux+e.dz*uz, e.dz*ux-e.dx*uz
                    if math.abs(2*a+da) <= 2*w+math.abs(da) and
                            math.abs(2*b+db) <= 2*h+math.abs(db) and
                            math.abs(a*db-b*da) <= w*math.abs(db)+h*math.abs(da) then return true end
                end
            end
        end
    end
    return false
end

local function fieldId(x, z)
    local ok,id = pcall(CpFieldUtil.getFieldIdAtWorldPosition,x,z)
    if ok and finite(id) and id > 0 then return id end
end

local function acquireStaticCache(self)
    local mission = g_currentMission
    local root = mission and mission.terrainRootNode or 0
    local size = mission and mission.terrainSize or 0
    local ai = mission and mission.aiSystem
    local slopeAngle = math.min(math.rad(15), (ai and finite(ai.maxSlopeAngle) and ai.maxSlopeAngle) or math.rad(15))
    local keyParts = {
        tostring(root), tostring(size), string.format('%.5f', slopeAngle),
        tostring(self.fieldId), self.detected and '1' or '0',
        tostring(math.max(18, self.reach or 12)),
        tostring(FSDensityMapUtil and FSDensityMapUtil.getFieldDataAtWorldPosition),
        tostring(CpFieldUtil and CpFieldUtil.getFieldIdAtWorldPosition),
        tostring(getTerrainHeightAtWorldPos),
        tostring(getTerrainNormalAtWorldPos),
        tostring(raycastClosest),
        'F' .. tostring(#self.fields),
    }
    for i = 1, #self.fields do keyParts[#keyParts + 1] = tostring(self.fields[i]) end
    keyParts[#keyParts + 1] = 'H' .. tostring(#self.holes)
    for i = 1, #self.holes do keyParts[#keyParts + 1] = tostring(self.holes[i]) end
    local scopeKey = table.concat(keyParts, '|')
    local bucket
    local anchor = self.fields[1]
    if anchor then
        local byKey = staticFieldCaches[anchor]
        if not byKey then
            byKey = {}
            staticFieldCaches[anchor] = byKey
        end
        bucket = byKey[scopeKey]
        if not bucket then
            bucket = {cells = {}, count = 0}
            byKey[scopeKey] = bucket
        end
    else
        bucket = staticFallbackCaches[scopeKey]
        if not bucket then
            if staticFallbackCount >= 16 then
                staticFallbackCaches, staticFallbackCount = {}, 0
            end
            bucket = {cells = {}, count = 0}
            staticFallbackCaches[scopeKey] = bucket
            staticFallbackCount = staticFallbackCount + 1
        end
    end
    self.staticBucket = bucket
    self.staticTerrainRoot = root
    self.staticTerrainSize = size
    self.staticFieldDataFn = FSDensityMapUtil and FSDensityMapUtil.getFieldDataAtWorldPosition
    self.staticHeightFn = getTerrainHeightAtWorldPos
    self.staticNormalFn = getTerrainNormalAtWorldPos
    self.staticRaycastFn = raycastClosest
    return bucket
end

local function initialize(self, vehicle, geometry, mode, polygon, islands)
    self.vehicle, self.geometry = vehicle, geometry
    self.mode = mode or CpVehicleSettings.getTurnBoundaryMode(vehicle:getCpSettings())
    if self.mode ~= 'outside' and self.mode ~= 'smart' then self.mode = 'strict' end
    self.fields, self.holes, self.cells, self.pointCache = {}, {}, {}, {}
    self.cropCache, self.permCache, self.vergeUnknownCache = {}, {}, {}
    -- A long raised tool may project farther back than the tractor can
    -- travel off-field. Its tail is checked separately at every pose.
    local radius = geometry and geometry.turnRadius
    self.reach = math.max(4, math.min(12, finite(radius) and radius or 4))
    local seen = {}
    local function add(points, list)
        if not points or seen[points] == list then return end
        if seen[points] then self.invalid = true return end
        local rows = ring(points)
        if not rows then self.invalid = true return end
        list[#list+1], seen[points] = rows, list
    end
    local function include(boundary, holes)
        add(boundary, self.fields)
        for _, hole in ipairs(holes or {}) do add(hole, self.holes) end
    end
    local course, x, z
    if polygon then
        -- A generator preview can refer to a different field than the
        -- current vehicle assignment. Only use the preview's own polygons.
        include(polygon, islands)
    else
        course = vehicle.getFieldWorkCourse and vehicle:getFieldWorkCourse()
        local plan = course and course.cpDemand
        local original = course and course.cpResume
        local area = course and course.cpWorkArea
        if original then
            include(original.polygon, original.islands)
            if original.meta then x, z = tonumber(original.meta.x), tonumber(original.meta.z) end
        end
        if area then
            include(area.polygon, area.islands)
            x,z = area.x,area.z
        end
        if plan and plan.polygon then include(plan.polygon, plan.islands)
        elseif #self.fields == 0 and vehicle.cpGetFieldPolygon then
            include(vehicle:cpGetFieldPolygon(), vehicle:cpGetIslandPolygons())
        end
    end
    if not polygon and not x and vehicle.cpGetFieldPosition then x,z = vehicle:cpGetFieldPosition() end
    if #self.fields > 0 and self:contains(x,z) then self.fieldId = fieldId(x,z) end
    if not self.fieldId and polygon and not self.invalid then
        local cx, cz = 0,0
        for _, p in ipairs(polygon) do cx,cz = cx+p.x,cz+p.z end
        cx,cz = cx/#polygon,cz/#polygon
        if self:contains(cx,cz) then self.fieldId = fieldId(cx,cz) end
    end
    if not self.fieldId and course and course:getNumberOfWaypoints() > 0 then
        local p = course:getWaypoint(math.ceil(course:getNumberOfWaypoints()/2))
        if #self.fields == 0 or self:contains(p.x,p.z) then self.fieldId = fieldId(p.x,p.z) end
    end
    local outline = polygon or course and course.cpWorkArea and course.cpWorkArea.polygon
    if self.fieldId and outline and FieldBoundaryDetector and
            FieldBoundaryDetector.isDetectedOutline and FieldBoundaryDetector.isDetectedOutline(outline) and
            CpCourseGeneratorSettings.getWorkScope(vehicle:getCourseGeneratorSettings()) == CpCourseGeneratorSettings.WORK_SCOPE_FULL and
            (polygon or course.cpFieldGenerated and not course.cpDemandScope and not course:wasEditedByCourseEditor() and
            (course:getName() or '') == '') then
        self.detected = true
    end
    if not self.invalid then
        acquireStaticCache(self)
    end
end

function CpFieldBoundaryGuard:init(...)
    if not pcall(initialize, self, ...) then self.invalid = true end
end

function CpFieldBoundaryGuard:contains(x, z)
    if self.invalid or not finite(x) or not finite(z) then return false end
    if #self.fields == 0 and (not self.fieldId or fieldId(x,z) ~= self.fieldId) then return false end
    -- Outer edges are closed. Do not let ray parity pick which direction
    -- can touch the same edge. Retain centimetre waypoint precision.
    for _, field in ipairs(self.fields) do
        if not inside(field,x,z) and not near(field,x,z,0.005) then return false end
    end
    for _, hole in ipairs(self.holes) do
        if inside(hole,x,z) or near(hole,x,z,0.005) then return false end
    end
    return true
end

-- A positive generator margin is part of the authorized work region. It
-- is independent of the limited clearance allowed for the tractor body.
function CpFieldBoundaryGuard:insideWorkMargin(x, z, margin)
    if not self:contains(x,z) then return false end
    if hasMargin(margin) then
        for _,field in ipairs(self.fields) do if near(field,x,z,math.max(0,margin-0.005)) then return false end end
    end
    return true
end

function CpFieldBoundaryGuard:insideOutline(x,z)
    return not self.invalid and self.fields[1] and inside(self.fields[1],x,z)
end

-- An unknown point is neither an obstacle nor permission. GIANTS exposes
-- the field flag as a boolean or a numeric bit, depending on the binding.
function CpFieldBoundaryGuard.onField(value)
    if value == true or value == 1 then return true end
    if value == false or value == 0 then return false end
end

local function query(object, method, ...)
    local f = object and object[method]
    if type(f) ~= 'function' then return nil end
    local ok,value = pcall(f,object,...)
    if ok then return value end
end

function CpFieldBoundaryGuard.activeFarm(vehicle,tool)
    local farm = query(tool or vehicle,'getActiveFarm')
    if farm == nil and tool and tool ~= vehicle then farm = query(vehicle,'getActiveFarm') end
    if finite(farm) and farm > 0 and farm%1 == 0 and
            (not FarmManager or farm ~= FarmManager.SPECTATOR_FARM_ID) then return farm end
end

local function missionVehicle(object)
    return VehiclePropertyState and object and object.propertyState == VehiclePropertyState.MISSION
end

-- Mirror WorkArea's access handler and typed contract test. The field ID
-- describes the outline, never ownership. A contract does not grant the
-- right to use a neighbouring verge for a turn.
local function landAccess(vehicle,tool,farm,x,z,areaType,borrowing)
    if not finite(farm) or farm <= 0 then return nil,'farm' end
    local contractOnly = missionVehicle(tool) or missionVehicle(vehicle)
    local accessible = false
    if not contractOnly then
        local id = query(g_farmlandManager,'getFarmlandIdAtWorldPosition',x,z)
        if not finite(id) then return nil,'farmland' end
        if id <= 0 or FarmlandManager and id == FarmlandManager.NOT_BUYABLE_FARM_ID then
            return false,'unavailable land'
        end
        local owner = query(g_farmlandManager,'getFarmlandOwner',id)
        if not finite(owner) then
            accessible = nil
        elseif owner > 0 then
            accessible = query(g_currentMission.accessHandler,'canFarmAccessOtherId',farm,owner)
            if accessible == nil then
                accessible = query(g_farmlandManager,'getCanAccessLandAtWorldPosition',farm,x,z)
            end
            if accessible == nil and owner == farm then accessible = true end
            if accessible == true then return true end
        end
    end
    if not borrowing then
        local permit = query(g_missionManager,'getIsMissionWorkAllowed',farm,x,z,areaType,tool or vehicle)
        if permit == true then return true end
        if permit ~= false then return nil,'mission access' end
    end
    if accessible ~= false then return nil,'land access' end
    return false,'permission'
end

function CpFieldBoundaryGuard.workAccess(vehicle,tool,farm,x,z,areaType)
    if not finite(x) or not finite(z) or not finite(farm) or farm <= 0 or not tool or not areaType then
        return nil,'work access arguments'
    end
    -- An explicit rejection by the implement (including a mod override)
    -- is final. Use the equivalent GIANTS path only for missing data.
    local answer = query(tool,'getIsAccessibleAtWorldPosition',farm,x,z,areaType)
    if answer == false then return false,'permission' end
    if answer == true and not (missionVehicle(vehicle) and not missionVehicle(tool)) then return true end
    return landAccess(vehicle,tool,farm,x,z,areaType,false)
end

local function permitted(self,x,z,borrowing,farm)
    return landAccess(self.vehicle,nil,farm,x,z,nil,borrowing)
end

local function validEdgeCell(self, x, z)
    return self:contains(x, z) and fieldId(x, z) == self.fieldId and
            CpFieldBoundaryGuard.onField(CpFieldUtil.isOnField(x, z)) == true
end

-- A field-limited tine can touch the same ground pixel on both sides
-- of the detected outline. Resolve that pixel, never grow the polygon
-- or the target grid. A missing raster, island or different parcel is
-- deliberately ineligible for this contact-only check.
local function edgeCell(self, x, z)
    if not self.detected or not self.fieldId or fieldId(x, z) ~= self.fieldId then return end
    if self.cellSize == nil then
        self.cellSize = false
        local system = g_currentMission.fieldGroundSystem
        local map = FieldDensityMap and query(system, 'getDensityMapData', FieldDensityMap.GROUND_TYPE)
        local size = g_currentMission.terrainSize
        if not map or map == 0 or not finite(size) or size <= 0 or not getDensityMapSize then return end
        local ok, pixels = pcall(getDensityMapSize, map)
        if not ok or not finite(pixels) or pixels < size or pixels % 1 ~= 0 then return end
        self.cellSize = size / pixels
    end
    local cell = self.cellSize
    if not cell then return end
    if self.mode == 'strict' then
        for _, hole in ipairs(self.holes) do
            if inside(hole, x, z) or near(hole, x, z, cell) then return end
        end
    end
    local reach = math.max(cell, 2.5)
    local bx, bz, maxD = nil, nil, -1
    for _, field in ipairs(self.fields) do
        if not inside(field, x, z) then
            local px, pz, d = closestEdge(field, x, z, reach)
            if not px then return end
            if d > maxD then bx, bz, maxD = px, pz, d end
        end
    end
    local half = g_currentMission.terrainSize / 2
    local function snap(v) return (math.floor((v + half) / cell) + 0.5) * cell - half end
    local cx, cz = snap(x), snap(z)
    if validEdgeCell(self, cx, cz) then return cx, cz end
    -- A coarse detected polygon chord can cut inside a curved raster edge by 1-2.5 m.
    -- Step inward from the closest polygon edge toward the nearest interior cell.
    if bx then
        local dx, dz = bx - x, bz - z
        local dist = math.sqrt(dx * dx + dz * dz)
        local ux, uz = dist > 1e-6 and dx / dist or 0, dist > 1e-6 and dz / dist or 0
        for step = 0, 2 do
            local nx, nz = snap(bx + ux * step * cell), snap(bz + uz * step * cell)
            if validEdgeCell(self, nx, nz) then return nx, nz end
        end
    end
    for step = 1, 3 do
        for _, d in ipairs(neighborOffsets) do
            local nx, nz = cx + d[1] * step * cell, cz + d[2] * step * cell
            if validEdgeCell(self, nx, nz) then return nx, nz end
        end
    end
    if bx and validEdgeCell(self, bx, bz) then return bx, bz end
end

-- For combination tools without a single demand reader every selected
-- operation must be permitted. Never use an untyped mission check here.
local function selectedAccess(vehicle,x,z,checkCrop,live)
    local found,settings = false,vehicle:getCpSettings()
    for _,tool in pairs(vehicle:getChildVehicles()) do
        local checked = {}
        for _,area in pairs(tool.spec_workArea and tool.spec_workArea.workAreas or {}) do
            local use,why = CpActiveWorkAreas.selection(tool,area,settings)
            if use == nil then return nil,why end
            if use and not checked[area.type] then
                local farm = CpFieldBoundaryGuard.activeFarm(vehicle,tool)
                local ok,reason = CpFieldBoundaryGuard.workAccess(vehicle,tool,farm,x,z,area.type)
                if not ok then return ok,reason end
                -- Native full-course operations without a treatment reader
                -- still need typed access. Never extrapolate a new maneuver
                -- from that compatibility path.
                if checkCrop and (not live or area.type == WorkAreaType.PLOW or
                        area.type == WorkAreaType.CULTIVATOR or area.type == WorkAreaType.STONEPICKER) then
                    ok,reason = CpFieldDemand.cropSafety(x,z,area.type,tool)
                    if not ok then return ok,reason end
                end
                checked[area.type],found = true,true
            end
        end
    end
    if found then return true end
    return nil,'work type'
end

-- The physical envelope can overhang non-field terrain only when every
-- selected effect is independently limited to field soil. Match GIANTS
-- Plow:onStartWorkAreaProcessing for engine-enforced field limits.
local function limitedToField(tool,kind)
    if kind == WorkAreaType.PLOW then
        if query(tool,'getPlowLimitToField') == true or query(tool,'getPlowForceLimitToField') == true then
            return true
        end
        if g_currentMission and g_currentMission.getHasPlayerPermission and tool and tool.getOwnerConnection then
            if query(g_currentMission,'getHasPlayerPermission','createFields',query(tool,'getOwnerConnection'),nil,true) == false then
                return true
            end
        end
        return false
    end
    if kind == WorkAreaType.CULTIVATOR then return query(tool,'getCultivatorLimitToField') == true end
    return false
end

CpFieldBoundaryGuard.isLimitedToField = limitedToField

local function allFieldLimited(vehicle)
    local found,settings = false,vehicle:getCpSettings()
    for _,tool in pairs(vehicle:getChildVehicles()) do
        for _,area in WorkWidthUtil.workAreaIterator(tool) do
            local use,consuming = CpActiveWorkAreas.selection(tool,area,settings)
            if use == nil or use and (consuming or not limitedToField(tool,area.type)) then return false end
            found = found or use
        end
    end
    return found
end

local function workPoint(self,x,z,reader,contact,margin,live)
    if self.invalid or not finite(x) or not finite(z) or #self.fields == 0 and not self.fieldId then
        return nil,'boundary data'
    end
    local raw = reader and (reader.raw or reader)
    local on = CpFieldBoundaryGuard.onField(CpFieldUtil.isOnField(x,z))
    if on == nil then return nil,'field data' end
    if not on then
        -- A field-limited tool cannot work this non-field point. Its body
        -- must still clear the separate sweep (poles, trees, water, slopes).
        if contact and not hasMargin(margin) then
            local inIsland = false
            for _,hole in ipairs(self.holes) do
                if inside(hole,x,z) or near(hole,x,z,0.005) then inIsland = true break end
            end
            if inIsland and self.mode == 'strict' then return false,'island' end
            if raw and limitedToField(raw.tool,raw.areaType) or not raw and live and allFieldLimited(self.vehicle) then
                return true,'inert'
            end
            if inIsland then return false,'island' end
        end
        return false,'outside'
    end
    local cx,cz
    local detectedIslandGap = false
    if not self:insideWorkMargin(x,z,margin) then
        -- Auto-detected island polygons use a 1 m grid (2 m min edges) and can overhang
        -- genuine own-field soil by ~0.5-1.5 m. When real density data proves this pixel
        -- is own-field soil inside our outer boundary and only touches a hole rim, allow
        -- it through to normal ownership/access/crop checks instead of aborting with 'scope'.
        if contact and not hasMargin(margin) and self.mode ~= 'strict' and
                self.fieldId and fieldId(x, z) == self.fieldId and
                not (reader and (reader.makeup or reader.planSample)) then
            local insideOuter = #self.fields > 0
            for _, field in ipairs(self.fields) do
                if not inside(field, x, z) and not near(field, x, z, 0.005) then
                    insideOuter = false
                    break
                end
            end
            if insideOuter then
                for _, hole in ipairs(self.holes) do
                    if near(hole, x, z, 2.0) then
                        detectedIslandGap = true
                        break
                    end
                end
            end
        end
        if not detectedIslandGap and contact and not hasMargin(margin) and
                (raw and (raw.kind == 'plow' or raw.kind == 'cultivator') and limitedToField(raw.tool,raw.areaType) or
                not raw and live and allFieldLimited(self.vehicle)) then
            cx,cz = edgeCell(self,x,z)
        end
        if not cx and not detectedIslandGap then return false,'scope' end
    end
    if not raw then
        local ok,reason = selectedAccess(self.vehicle,x,z,contact,live)
        if ok and cx then
            ok,reason = selectedAccess(self.vehicle,cx,cz,false,live)
        end
        return ok,reason
    end
    local farm = raw.farm
    if live then
        farm = raw:currentFarm()
        if not farm then return nil,'farm' end
        if farm ~= raw.farm then return false,'farm changed' end
    end
    local ok,reason = CpFieldBoundaryGuard.workAccess(self.vehicle,raw.tool,farm,x,z,raw.areaType)
    if not ok or not contact then return ok,reason end
    if cx then
        ok,reason = CpFieldBoundaryGuard.workAccess(self.vehicle,raw.tool,farm,cx,cz,raw.areaType)
        if not ok then return ok,reason end
    end
    -- The native plow has no crop-stage prerequisite. A normal pass
    -- requires field soil and typed access, not a readable coverage token.
    -- The demand reader still decides every target and every repair.
    if live and raw.kind == 'plow' and raw.tool.spec_plow and raw.areaType == WorkAreaType.PLOW then
        return true
    end
    local status,detail
    if (cx or detectedIslandGap) and not reader.makeup and not reader.planSample then
        -- edgeCell / detectedIslandGap already verified this full-field pixel;
        -- sample raw at actual (x, z) so a clippedReader polygon check does not
        -- reject the raster rim and a neighbor cell never masks a crop at (x, z).
        status,detail = raw:sample(x,z,true,true)
    elseif cx then
        status,detail = reader:sample(cx,cz,true,true)
    else
        status,detail = reader:sample(x,z,true,true)
    end
    if status == 'needed' or status == 'done' or status == 'none' and
            detail ~= 'dormant' and detail ~= 'notTargeted' then return true,status end
    if status == 'unknown' then
        -- A missing treatment layer may prevent prediction on a normal
        -- course. It cannot relax a selective job or grant land access.
        if (detail == 'ground' or detail == 'state') and not reader.makeup and not reader.planSample and
                (raw.kind == 'plow' or raw.kind == 'cultivator') then
            return CpFieldDemand.cropSafety(x,z,raw.areaType,raw.tool)
        end
        return nil,detail or 'crop data'
    end
    return false,detail or status
end

local function assess(...)
    local ok,allowed,reason = pcall(workPoint,...)
    if not ok then return nil,'work query: '..tostring(allowed) end
    return allowed,reason
end

function CpFieldBoundaryGuard:allowsWork(x,z,reader)
    return assess(self,x,z,reader,false)
end

function CpFieldBoundaryGuard:allowsContact(x,z,reader,margin,live)
    return assess(self,x,z,reader,true,margin,live)
end

function CpFieldBoundaryGuard:groundHit(id, x, y, z)
    if not id or id == 0 then return end
    if CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.WATER) then self.surface = 'water'
    elseif CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.ROAD) then self.surface = 'road'
    elseif (id == g_currentMission.terrainRootNode or getHasClassId(id, ClassIds.TERRAIN_TRANSFORM_GROUP) or
            CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.TERRAIN)) and finite(y) and
            math.abs(y-self.height) < 0.25 then self.surface = 'ground' end
end

local function hasStandingCrop(x, z, natural, id)
    local fruit, growth = FSDensityMapUtil.getFruitTypeIndexAtWorldPos(x, z)
    if fruit == nil or fruit == FruitType.UNKNOWN then
        if growth and growth > 0 then return 'unknown crop' end
        return nil
    end
    if natural and (fruit == FruitType.MEADOW or (not id and fruit == FruitType.GRASS)) then
        return nil
    end
    local desc = g_fruitTypeManager and query(g_fruitTypeManager, 'getFruitTypeByIndex', fruit)
    if desc and finite(growth) and growth > 0 and
            ((desc.cutStates and desc.cutStates[growth] == true) or
            (desc.getIsCut and query(desc, 'getIsCut', growth) == true) or
            desc.witheredState == growth or
            (desc.getIsWithered and query(desc, 'getIsWithered', growth) == true)) then
        return nil
    end
    return 'crop', fruit, growth
end

local function checkVergeTerrain(self, x, y, z)
    local root = g_currentMission.terrainRootNode
    local _, ny = getTerrainNormalAtWorldPos(root, x, 0, z)
    local ai = g_currentMission.aiSystem
    local angle = math.min(math.rad(15), (ai and finite(ai.maxSlopeAngle) and ai.maxSlopeAngle) or math.rad(15))
    if not finite(ny) then return 'unknown slope', false end
    if ny < math.cos(angle) then return 'slope', true end
    -- Normals are smoothed. Also reject abrupt height steps or ditches.
    for side = -1, 1, 2 do
        local a = getTerrainHeightAtWorldPos(root, x + side * spacing, 0, z)
        local b = getTerrainHeightAtWorldPos(root, x, 0, z + side * spacing)
        if not finite(a) or not finite(b) then return 'unknown height', false end
        if math.max(math.abs(y - a), math.abs(y - b)) > 0.3 then return 'terrain step', true end
    end
    self.height, self.surface = y, nil
    -- A synchronous ray must positively identify terrain or road. A missing
    -- callback, water plane or an unresolved shape is a veto.
    raycastClosest(x, y + 32, z, 0, -1, 0, 33, 'groundHit', self,
            CollisionFlag.TERRAIN + CollisionFlag.WATER + CollisionFlag.ROAD)
    if self.surface == 'ground' or self.surface == 'road' then
        return false, true
    end
    if self.surface == 'water' then
        return 'water', true
    end
    return self.surface or 'unknown surface', false
end

local function checkFieldPermission(self, x, z, key)
    if key ~= nil then
        local cached = self.permCache[key]
        if cached ~= nil then
            if cached == true then return nil end
            return cached
        end
    end
    local access, why = permitted(self, x, z, false, self.farm)
    local res = access == true and true or (access == nil and ('unknown ' .. why) or 'field access')
    if key ~= nil then self.permCache[key] = res end
    if res == true then return nil end
    return res
end

local function checkCropDynamic(self, x, z, natural, id, key)
    if key ~= nil then
        local cached = self.cropCache[key]
        if cached ~= nil then
            if cached == false then return nil end
            return cached.reason, cached.fruit, cached.growth
        end
    end
    local reason, fruit, growth = hasStandingCrop(x, z, natural, id)
    if key ~= nil then
        self.cropCache[key] = reason and {reason = reason, fruit = fruit, growth = growth} or false
    end
    return reason, fruit, growth
end

local function checkVergeCell(self, cell, key)
    if self.mode ~= 'smart' or (#self.fields == 0 and cell.kind ~= 'island') then return 'field limit' end
    if self.geometry.unsupportedVerge then return 'incomplete physical rig' end
    if cell.fieldDist > self.bodyLimit then return 'excursion limit' end
    -- Smart mode physical body passage allows tractor wheels and raised/transporting
    -- implements to borrow flat, obstacle-free neighbouring ground regardless of
    -- standing crops; work-contact permission (allowsWork / allowsContact) remains
    -- strictly confined to the assigned field and real terrain/physics hazards stay blocked.
    -- Static terrain physics (slope, terrain step, water/road/ground raycast).
    local terrainReason = cell.terrainReason
    if terrainReason == nil then
        local frameUnknown = key ~= nil and self.vergeUnknownCache[key] or nil
        if frameUnknown ~= nil then
            terrainReason = frameUnknown
        else
            CpFieldBoundaryGuard.cacheStats.vergeStaticMisses = CpFieldBoundaryGuard.cacheStats.vergeStaticMisses + 1
            local cacheable
            terrainReason, cacheable = checkVergeTerrain(self, cell.x, cell.y, cell.z)
            if cacheable then
                cell.terrainReason = terrainReason
            elseif key ~= nil then
                self.vergeUnknownCache[key] = terrainReason
            end
        end
    else
        CpFieldBoundaryGuard.cacheStats.vergeStaticHits = CpFieldBoundaryGuard.cacheStats.vergeStaticHits + 1
    end
    if terrainReason then
        self.lastVerge = {x = cell.x, z = cell.z, id = cell.id, vergeReason = terrainReason}
        return terrainReason
    end
    self.borrowed, self.offField = true, true
end

local function buildStaticCell(self, gx, gz, knownFieldDistBound)
    local y = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, gx, 0, gz)
    if not finite(y) then return {kind = 'deny', reason = 'unknown height'}, false end
    local on = CpFieldBoundaryGuard.onField(FSDensityMapUtil.getFieldDataAtWorldPosition(gx, y, gz))
    if on ~= true and on ~= false then return {kind = 'deny', reason = 'unknown ground'}, false end
    local inHole = nil
    local nearHole005, nearHoleSpacing = false, false
    for _, hole in ipairs(self.holes) do
        if inside(hole, gx, gz) then
            inHole = hole
            break
        end
        if not nearHole005 and near(hole, gx, gz, spacing) then
            nearHoleSpacing = true
            if near(hole, gx, gz, 0.005) then nearHole005 = true end
        end
    end
    if inHole or (on == false and nearHole005) then
        local holeDist = 0
        if inHole then
            local maxExcursion = math.max(18, self.reach)
            local _, _, d = closestEdge(inHole, gx, gz, maxExcursion)
            holeDist = d or math.huge
        end
        local id = fieldId(gx, gz)
        return {kind = 'island', x = gx, y = y, z = gz, id = id, fieldDist = holeDist, natural = true}, true
    end
    if on == false then
        if #self.fields == 0 then return {kind = 'deny', reason = 'field limit'}, true end
        local fieldDist
        if knownFieldDistBound ~= nil and knownFieldDistBound <= self.bodyLimit then
            fieldDist = knownFieldDistBound
        else
            local maxExcursion = math.max(18, self.reach)
            fieldDist = 0
            for _, field in ipairs(self.fields) do
                if not inside(field, gx, gz) then
                    local _, _, d = closestEdge(field, gx, gz, maxExcursion)
                    if not d then
                        fieldDist = math.huge
                        break
                    end
                    if d > fieldDist then fieldDist = d end
                end
            end
        end
        local id = fieldId(gx, gz)
        return {kind = 'verge', x = gx, y = y, z = gz, id = id, fieldDist = fieldDist, natural = true}, true
    end
    local maxExcursion = math.max(18, self.reach)
    local fieldDist = 0
    for _, field in ipairs(self.fields) do
        if not inside(field, gx, gz) then
            local _, _, d = closestEdge(field, gx, gz, maxExcursion)
            if not d then
                fieldDist = math.huge
                break
            end
            if d > fieldDist then fieldDist = d end
        end
    end
    if #self.fields == 0 then
        local id = fieldId(gx, gz)
        if self.fieldId and id == self.fieldId and not nearHole005 then
            return {kind = 'field', x = gx, y = y, z = gz, id = id}, true
        end
        return {kind = 'deny', reason = 'outside assigned field'}, true
    end
    if fieldDist <= 0.005 then
        if not nearHole005 then
            return {kind = 'field', x = gx, y = y, z = gz}, true
        end
        return {kind = 'nearHole', x = gx, y = y, z = gz}, true
    end
    local id = fieldId(gx, gz)
    if self.detected and self.fieldId and id == self.fieldId and fieldDist <= 3.0 then
        if not nearHoleSpacing then
            return {kind = 'field', x = gx, y = y, z = gz, id = id}, true
        end
        return {kind = 'nearHole', x = gx, y = y, z = gz, id = id}, true
    end
    local tractorDeny = nil
    if not self.fieldId or id ~= self.fieldId or fieldDist > spacing then
        tractorDeny = 'outside assigned field'
    end
    return {kind = 'onEdge', x = gx, y = y, z = gz, id = id, fieldDist = fieldDist,
            natural = false, tractorDeny = tractorDeny}, true
end

local function evalSmartCell(self, cell, key)
    if cell.kind == 'field' or cell.kind == 'nearHole' then
        return checkFieldPermission(self, cell.x, cell.z, key)
    end
    if cell.kind == 'deny' then return cell.reason end
    return checkVergeCell(self, cell, key)
end

local function evalStrictCell(self, cell, key)
    if cell.kind == 'field' then
        return checkFieldPermission(self, cell.x, cell.z, key)
    end
    if cell.kind == 'island' or cell.kind == 'nearHole' then return 'island' end
    if cell.kind == 'deny' then return cell.reason end
    if cell.kind == 'onEdge' then
        return cell.tractorDeny or 'field limit'
    end
    return 'field limit'
end

local function getStaticCell(self, ix, iz, x, z, half)
    local key = ix * 131072 + iz
    local cell = self.pointCache[key]
    if cell then return cell, key end
    local gx, gz = ix * spacing, iz * spacing
    local onGrid = math.abs(gx) < half and math.abs(gz) < half
    local bucket = onGrid and self.staticBucket or nil
    if bucket then
        cell = bucket.cells[key]
        if cell then
            CpFieldBoundaryGuard.cacheStats.staticHits = CpFieldBoundaryGuard.cacheStats.staticHits + 1
            self.pointCache[key] = cell
            return cell, key
        end
    end
    if not onGrid then gx, gz = x, z end
    local cacheable
    cell, cacheable = buildStaticCell(self, gx, gz)
    CpFieldBoundaryGuard.cacheStats.staticMisses = CpFieldBoundaryGuard.cacheStats.staticMisses + 1
    self.pointCache[key] = cell
    if bucket and cacheable then
        if bucket.count >= maxStaticCells then
            bucket.cells, bucket.count = {}, 0
        end
        bucket.cells[key] = cell
        bucket.count = bucket.count + 1
    end
    return cell, key
end

local function checkSmartCell(self, ix, iz, x, z, half)
    local cell, key = getStaticCell(self, ix, iz, x, z, half)
    return evalSmartCell(self, cell, key)
end

local function checkStrictCell(self, ix, iz, x, z, half)
    local cell, key = getStaticCell(self, ix, iz, x, z, half)
    return evalStrictCell(self, cell, key)
end

local function checkPointStrict(self, x, z)
    local y = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, x, 0, z)
    if not finite(y) then return 'unknown height' end
    local on = CpFieldBoundaryGuard.onField(FSDensityMapUtil.getFieldDataAtWorldPosition(x, y, z))
    if on == true then
        if not self:contains(x, z) then
            local nearHole = false
            for _, hole in ipairs(self.holes) do
                if inside(hole, x, z) then return 'island' end
                if near(hole, x, z, spacing) then nearHole = true end
            end
            local id = fieldId(x, z)
            if not self.fieldId or id ~= self.fieldId then return 'outside assigned field' end
            if self.detected and not nearHole then
                for _, field in ipairs(self.fields) do
                    if not inside(field, x, z) and not near(field, x, z, 3.0) then
                        return 'outside assigned field'
                    end
                end
            else
                for _, field in ipairs(self.fields) do
                    if not inside(field, x, z) and not near(field, x, z, spacing) then
                        return 'outside assigned field'
                    end
                end
                return 'field limit'
            end
        end
        return checkFieldPermission(self, x, z, nil)
    end
    if on ~= false then return 'unknown ground' end
    return 'field limit'
end

local function checkPoint(self, x, z)
    local size = g_currentMission.terrainSize
    if not finite(x) or not finite(z) or not finite(size) or size <= 0 then return 'map edge' end
    local half = size / 2
    if math.max(math.abs(x), math.abs(z)) >= half then return 'map edge' end
    if self.mode == 'smart' then
        local ix, iz = math.floor(x / spacing + 0.5), math.floor(z / spacing + 0.5)
        local cell, key = getStaticCell(self, ix, iz, x, z, half)
        local reason = evalSmartCell(self, cell, key)
        -- A lattice point can be on clear grass while the actual rear tip
        -- extends up to half a cell into standing crop. Use the cache for
        -- interior ground, not as permission for an off-grid verge point.
        if (math.abs(x - ix * spacing) > 1e-4 or math.abs(z - iz * spacing) > 1e-4) and
                (reason or cell.kind ~= 'field' or not self:contains(x, z)) then
            local distBound = cell.fieldDist and (cell.fieldDist + 0.55) or nil
            local exactCell = buildStaticCell(self, x, z, distBound)
            return evalSmartCell(self, exactCell, nil)
        end
        return reason
    end
    return checkPointStrict(self, x, z)
end

local function computeSafeReach(g)
    local margin = g.margin or 0
    local hitchDist = math.sqrt((g.hitchX or 0) ^ 2 + (g.hitchZ or 0) ^ 2)
    local maxDist = finite(g.reach) and g.reach or 12
    local area = 0
    for _, box in ipairs(g.boxes) do
        if box.left ~= nil or box.right ~= nil or box.front ~= nil or box.back ~= nil then
            if not finite(box.left) or not finite(box.right) or not finite(box.front) or not finite(box.back) or
                    box.left - box.right <= 2 * margin or box.front - box.back <= 2 * margin then
                return nil
            end
            local bx = math.max(math.abs(box.left), math.abs(box.right))
            local bz = math.max(math.abs(box.front), math.abs(box.back))
            local d = math.sqrt(bx * bx + bz * bz) + (box.trailer and hitchDist or 0)
            if d > maxDist then maxDist = d end
            local w, h = (box.left - box.right) / 2 - margin, (box.front - box.back) / 2 - margin
            local diag = math.sqrt(w * w + h * h)
            area = area + (2 * diag / spacing + 1) ^ 2
        end
    end
    if area > 4096 then return nil end
    return maxDist + 0.5
end

local function checkBox(self, x, z, ux, uz, w, h)
    if w <= 0 or h <= 0 or not finite(w+h) then return 'invalid footprint' end
    local rx, rz = w*math.abs(ux)+h*math.abs(uz), w*math.abs(uz)+h*math.abs(ux)
    self.budget = self.budget - (2*rx/spacing+1)*(2*rz/spacing+1)
    if self.budget < 0 then return 'footprint budget' end
    local grazing = false
    if self.mode == 'strict' then
        for _, hole in ipairs(self.holes) do
            if inside(hole,x,z) or intersects(hole,x,z,ux,uz,w,h) then return 'island' end
        end
        -- Touching a polygon edge is valid. Remove only centimetric
        -- waypoint quantization, after the collision padding was removed.
        w, h = math.max(w-0.01, w/2), math.max(h-0.01, h/2)
        for _, field in ipairs(self.fields) do
            if not inside(field,x,z) or intersects(field,x,z,ux,uz,w,h) then return 'field limit' end
        end
    else
        for _, hole in ipairs(self.holes) do
            if inside(hole,x,z) or intersects(hole,x,z,ux,uz,w,h) then grazing = true break end
        end
        if not grazing then
            for _, field in ipairs(self.fields) do
                if intersects(field,x,z,ux,uz,w,h) then grazing = true break end
            end
        end
    end
    -- Check all four actual tips plus a world-fixed lattice under the whole
    -- body. Reuse only ground samples in the same update, never collision hits.
    -- At a concave boundary the middle of an edge can be outside while
    -- both its corners remain inside. Sample the actual perimeter there.
    local cols = grazing and math.max(1, math.ceil(2*w/spacing)) or 1
    local rows = grazing and math.max(1, math.ceil(2*h/spacing)) or 1
    for side = -1, 1, 2 do
        for i = 0, cols do
            local a = w*(2*i/cols-1)
            local reason = checkPoint(self, x+a*ux-side*h*uz, z+a*uz+side*h*ux)
            if reason then return reason end
        end
        for j = 1, rows-1 do
            local b = h*(2*j/rows-1)
            local reason = checkPoint(self, x+side*w*ux-b*uz, z+side*w*uz+b*ux)
            if reason then return reason end
        end
    end
    local size = g_currentMission.terrainSize
    local half = finite(size) and size > 0 and size / 2
    for i = math.ceil((x-rx)/spacing), math.floor((x+rx)/spacing) do
        local dx = i*spacing-x
        for j = math.ceil((z-rz)/spacing), math.floor((z+rz)/spacing) do
            local dz = j*spacing-z
            if math.abs(dx*ux+dz*uz) <= w and math.abs(dz*ux-dx*uz) <= h then
                if self.mode == 'smart' then
                    if not half then return 'map edge' end
                    local px, pz = i*spacing, j*spacing
                    if math.max(math.abs(px), math.abs(pz)) >= half then return 'map edge' end
                    local reason = checkSmartCell(self, i, j, px, pz, half)
                    if reason then return reason end
                else
                    if not half then return 'map edge' end
                    local px, pz = i*spacing, j*spacing
                    if math.max(math.abs(px), math.abs(pz)) >= half then return 'map edge' end
                    local key = i*131072+j
                    local result = self.cells[key]
                    -- A tool tip may have passed here under its own, larger
                    -- reach. That must never authorize the tractor to follow.
                    if not result or result > self.bodyLimit then
                        self.borrowed = false
                        local reason = checkStrictCell(self, i, j, px, pz, half)
                        if reason then return reason end
                        result = self.borrowed and self.bodyLimit or 1
                        self.cells[key] = result
                    end
                    if result > 1 then self.offField = true end
                end
            end
        end
    end
end

local function syncFrameCache(self)
    local mission = g_currentMission
    local root = mission and mission.terrainRootNode or 0
    local size = mission and mission.terrainSize or 0
    local fdFn = FSDensityMapUtil and FSDensityMapUtil.getFieldDataAtWorldPosition
    if not self.staticBucket or self.staticTerrainRoot ~= root or self.staticTerrainSize ~= size or
            self.staticFieldDataFn ~= fdFn or self.staticHeightFn ~= getTerrainHeightAtWorldPos or
            self.staticNormalFn ~= getTerrainNormalAtWorldPos or self.staticRaycastFn ~= raycastClosest then
        acquireStaticCache(self)
        self.pointCache, self.cells, self.fieldPermitted = {}, {}, nil
    end
    local farm = CpFieldBoundaryGuard.activeFarm(self.vehicle)
    if not g_updateLoopIndex or self.frame ~= g_updateLoopIndex or not self.pointCache or self.farm ~= farm then
        self.cells, self.pointCache, self.cropCache, self.permCache, self.vergeUnknownCache = {}, {}, {}, {}, {}
        self.fieldPermitted, self.frame, self.farm = nil, g_updateLoopIndex, farm
    end
end

local function checkSafeInterior(self, g, pose)
    if pose and finite(pose.x) and finite(pose.y) and finite(pose.t) and
            (pose.tTrailer == nil or finite(pose.tTrailer)) and #self.fields == 1 then
        local px, pz = pose.x, -pose.y
        local size = g_currentMission.terrainSize
        local safeReach = self.safeReach
        if safeReach == nil then
            safeReach = computeSafeReach(g) or false
            self.safeReach = safeReach
        end
        if safeReach and finite(size) and size > 0 and
                math.max(math.abs(px), math.abs(pz)) + safeReach < size / 2 and
                inside(self.fields[1], px, pz) and not near(self.fields[1], px, pz, safeReach) then
            local clearHoles = true
            for _, hole in ipairs(self.holes) do
                if inside(hole, px, pz) or near(hole, px, pz, safeReach) then
                    clearHoles = false
                    break
                end
            end
            if clearHoles then
                if self.fieldPermitted == nil then
                    local r = checkPoint(self, px, pz)
                    if r then
                        if r == 'field access' or r:find('^unknown ') then
                            self.fieldPermitted = r
                        end
                        return true, r
                    elseif not self.borrowed then
                        self.fieldPermitted = true
                    end
                end
                if self.fieldPermitted == true then
                    self.centerOutside, self.offField = false, false
                    return true, nil
                elseif self.fieldPermitted then
                    return true, self.fieldPermitted
                end
            end
        end
    end
    return false, nil
end

local function checkPose(self, pose)
    local g = self.geometry
    if self.invalid or not g or g.incomplete or #g.boxes == 0 then return 'boundary data' end
    syncFrameCache(self)
    self.offField, self.borrowed, self.part, self.budget = false, false, 'tractor', 8192
    self.bodyLimit = self.reach
    local fast, fastReason = checkSafeInterior(self, g, pose)
    if fast then return fastReason end
    local reason = checkPoint(self,pose.x,-pose.y)
    if reason then return reason end
    self.centerOutside = self.borrowed
    self.offField = self.borrowed
    local points, n = {}, 0
    local ok = CpRigSweep.corners(g, pose, function(x,y,box)
        points[n+1], points[n+2] = x, -y
        n = n + 2
        if n == 8 then
            n = 0
            local dx, dz = points[1]-points[3], points[2]-points[4]
            local w = math.sqrt(dx*dx+dz*dz)
            local h = math.sqrt((points[5]-points[3])^2+(points[6]-points[4])^2)
            if w <= 0 or h <= 0 then reason = 'invalid box' return false end
            self.part = box.part
            -- Collision padding remains in the live physics sweep. It is
            -- not part of the physical footprint measured against the soil.
            local margin = g.margin or 0
            self.bodyLimit = self.reach
            if box.part == 'tool' then
                local extent = math.max(box.front,-box.back,box.left,-box.right)-margin
                if box.trailer then extent = extent + math.sqrt(g.hitchX^2 + g.hitchZ^2) end
                self.bodyLimit = math.min(18,math.max(self.reach,extent))
            end
            reason = checkBox(self, (points[1]+points[5])/2, (points[2]+points[6])/2,
                    dx/w, dz/w, w/2-margin, h/2-margin)
            if reason then return false end
        end
    end)
    if not ok then return reason or 'unmeasured rig' end
end

local function checkHolesOnly(self, pose)
    local g = self.geometry
    if self.invalid or not g or g.incomplete or #g.boxes == 0 then return nil end
    if #self.holes == 0 then return nil end
    local reason
    local points, n = {}, 0
    local ok = CpRigSweep.corners(g, pose, function(x, y, box)
        points[n+1], points[n+2] = x, -y
        n = n + 2
        if n == 8 then
            n = 0
            local dx, dz = points[1] - points[3], points[2] - points[4]
            local w = math.sqrt(dx * dx + dz * dz)
            local h = math.sqrt((points[5] - points[3])^2 + (points[6] - points[4])^2)
            if w <= 0 or h <= 0 then return true end
            local margin = g.margin or 0
            local hw, hh = math.max(0.01, w / 2 - margin), math.max(0.01, h / 2 - margin)
            local cx, cz = (points[1] + points[5]) / 2, (points[2] + points[6]) / 2
            local ux, uz = dx / w, dz / w
            self.part = box.part
            for _, hole in ipairs(self.holes) do
                if inside(hole, cx, cz) or intersects(hole, cx, cz, ux, uz, hw, hh) then
                    reason = 'island'
                    return false
                end
            end
        end
    end)
    if not ok and reason then return reason end
end

local function formatPoseResult(self, ok, reason)
    if not ok or reason then
        if not ok or reason:find('^unknown ') or reason == 'boundary data' or reason == 'footprint budget' or
                reason == 'incomplete physical rig' or reason == 'invalid box' or reason == 'invalid footprint' or
                reason == 'unmeasured rig' then
            return nil, {kind='unknown', reason=ok and reason or 'ground query: '..tostring(reason), part=self.part}
        end
        local hit = {kind='boundary', reason=reason, part=self.part}
        local cell = self.lastVerge
        if cell and cell.vergeReason == reason then
            hit.x, hit.z, hit.field = cell.x, cell.z, cell.id
            hit.fruit, hit.growth = cell.fruit, cell.growth
        end
        return false, hit
    end
    return true
end

function CpFieldBoundaryGuard:checkPose(pose)
    self.lastVerge = nil
    if self.mode == 'outside' then
        -- Real physical obstacles inside/around islands remain enforced by CpRigSweep,
        -- while work permission remains strictly excluded inside islands.
        return true
    end
    local ok, reason = pcall(checkPose, self, pose)
    return formatPoseResult(self, ok, reason)
end

local function pointInBox(gx, gz, cx, cz, ux, uz, hw, hh)
    local dx, dz = gx - cx, gz - cz
    return math.abs(dx * ux + dz * uz) <= hw and math.abs(dz * ux - dx * uz) <= hh
end

local function checkCoarseSample(self, px, pz, cx, cz, ux, uz, hw, hh, half)
    if not finite(px) or not finite(pz) or math.max(math.abs(px), math.abs(pz)) >= half then
        return 'map edge'
    end
    local ix, iz = math.floor(px / spacing + 0.5), math.floor(pz / spacing + 0.5)
    local gx, gz = ix * spacing, iz * spacing
    local eval = self.mode == 'smart' and evalSmartCell or evalStrictCell
    -- Prefer a cached grid cell strictly inside the physical box (100% subset of checkPose).
    if pointInBox(gx, gz, cx, cz, ux, uz, hw, hh) and math.max(math.abs(gx), math.abs(gz)) < half then
        local cell, key = getStaticCell(self, ix, iz, gx, gz, half)
        return eval(self, cell, key)
    end
    local stepX = cx > gx and 1 or (cx < gx and -1 or 0)
    local stepZ = cz > gz and 1 or (cz < gz and -1 or 0)
    for k = 1, 3 do
        local ci = (k == 1 or k == 3) and (ix + stepX) or ix
        local cj = (k == 2 or k == 3) and (iz + stepZ) or iz
        local cgx, cgz = ci * spacing, cj * spacing
        if pointInBox(cgx, cgz, cx, cz, ux, uz, hw, hh) and math.max(math.abs(cgx), math.abs(cgz)) < half then
            local cell, key = getStaticCell(self, ci, cj, cgx, cgz, half)
            local r = eval(self, cell, key)
            if r then return r end
            -- By the triangle inequality (dist(P, cell) <= 1.06 m), the corner can only
            -- exceed bodyLimit if cell.fieldDist is already within 1.1 m of bodyLimit.
            if self.mode == 'smart' and cell.fieldDist and cell.fieldDist + 1.1 > self.bodyLimit then
                if cell.kind == 'island' then
                    return checkPoint(self, px, pz)
                elseif #self.fields > 0 then
                    local fieldDist = 0
                    local maxExcursion = math.max(18, self.reach)
                    for _, field in ipairs(self.fields) do
                        if not inside(field, px, pz) then
                            local _, _, d = closestEdge(field, px, pz, maxExcursion)
                            if not d then fieldDist = math.huge break end
                            if d > fieldDist then fieldDist = d end
                        end
                    end
                    if fieldDist > self.bodyLimit then return 'excursion limit' end
                end
            end
            return nil
        end
    end
    -- Thin box (< 0.75 m) containing no interior lattice node: test nearest cached grid cell
    -- only if the actual point itself is outside the field polygon (never falsely rejecting
    -- an interior corner using an exterior grid cell).
    local offGrid = math.abs(px - gx) > 1e-4 or math.abs(pz - gz) > 1e-4
    if self:contains(px, pz) then
        if math.max(math.abs(gx), math.abs(gz)) < half then
            local cell, key = getStaticCell(self, ix, iz, gx, gz, half)
            if cell.kind == 'field' or self:contains(gx, gz) then
                local r = eval(self, cell, key)
                if r and offGrid then return checkPoint(self, px, pz) end
                return r
            end
        end
        return checkFieldPermission(self, px, pz, nil)
    end
    if math.max(math.abs(gx), math.abs(gz)) < half and not self:contains(gx, gz) then
        local cell, key = getStaticCell(self, ix, iz, gx, gz, half)
        local r = eval(self, cell, key)
        if r and offGrid then return checkPoint(self, px, pz) end
        return r
    end
    return checkPoint(self, px, pz)
end

local function checkBoxHolesCoarse(self, env, boxes, fx, fy, cf, sf, margin)
    if #self.holes == 0 then return nil end
    local ux, uz = -sf, -cf
    if env and #boxes > 1 then
        local ew = (env.left - env.right) / 2 - margin
        local eh = (env.front - env.back) / 2 - margin
        if ew > 0 and eh > 0 then
            local ms, ma = (env.left + env.right) / 2, (env.front + env.back) / 2
            local ecx = fx + ma * cf - ms * sf
            local ecz = -(fy + ma * sf + ms * cf)
            local hitEnv = false
            for _, hole in ipairs(self.holes) do
                if inside(hole, ecx, ecz) or intersects(hole, ecx, ecz, ux, uz, ew, eh) then
                    hitEnv = true
                    break
                end
            end
            if not hitEnv then return nil end
        end
    end
    for i = 1, #boxes do
        local box = boxes[i]
        local hw = math.max(0.01, (box.left - box.right) / 2 - margin)
        local hh = math.max(0.01, (box.front - box.back) / 2 - margin)
        local ms, ma = (box.left + box.right) / 2, (box.front + box.back) / 2
        local cx = fx + ma * cf - ms * sf
        local cz = -(fy + ma * sf + ms * cf)
        self.part = box.part
        for _, hole in ipairs(self.holes) do
            if inside(hole, cx, cz) or intersects(hole, cx, cz, ux, uz, hw, hh) then
                return 'island'
            end
        end
    end
end

local function checkAllBoxesHolesCoarse(self, g, pose, cf, sf, hx, hy, ct, st, margin)
    if #self.holes == 0 then return nil end
    if g.fixed and g.trailing then
        local r = checkBoxHolesCoarse(self, g.fixedEnvelope, g.fixed, pose.x, pose.y, cf, sf, margin)
        if r then return r end
        if #g.trailing > 0 then
            return checkBoxHolesCoarse(self, g.trailingEnvelope, g.trailing, hx, hy, ct, st, margin)
        end
        return nil
    end
    for i = 1, #g.boxes do
        local box = g.boxes[i]
        local hw = math.max(0.01, (box.left - box.right) / 2 - margin)
        local hh = math.max(0.01, (box.front - box.back) / 2 - margin)
        local fx, fy, c, s
        if box.trailer then
            fx, fy, c, s = hx, hy, ct, st
        else
            fx, fy, c, s = pose.x, pose.y, cf, sf
        end
        local ux, uz = -s, -c
        local ms, ma = (box.left + box.right) / 2, (box.front + box.back) / 2
        local cx = fx + ma * c - ms * s
        local cz = -(fy + ma * s + ms * c)
        self.part = box.part
        for _, hole in ipairs(self.holes) do
            if inside(hole, cx, cz) or intersects(hole, cx, cz, ux, uz, hw, hh) then
                return 'island'
            end
        end
    end
end

local function checkHolesCoarse(self, pose)
    local g = self.geometry
    if self.invalid or not g or g.incomplete or #g.boxes == 0 or #self.holes == 0 then return nil end
    if not pose or not finite(pose.x) or not finite(pose.y) or not finite(pose.t) or
            (pose.tTrailer ~= nil and not finite(pose.tTrailer)) then
        return nil
    end
    local margin = g.margin or 0
    local cf, sf = math.cos(pose.t), math.sin(pose.t)
    local hx = pose.x + cf * (g.hitchZ or 0) - sf * (g.hitchX or 0)
    local hy = pose.y + sf * (g.hitchZ or 0) + cf * (g.hitchX or 0)
    local tt = pose.tTrailer or pose.t
    return checkAllBoxesHolesCoarse(self, g, pose, cf, sf, hx, hy, math.cos(tt), math.sin(tt), margin)
end

local function checkPoseCoarse(self, pose)
    local g = self.geometry
    if self.invalid or not g or g.incomplete or #g.boxes == 0 then return 'boundary data' end
    if not pose or not finite(pose.x) or not finite(pose.y) or not finite(pose.t) or
            (pose.tTrailer ~= nil and not finite(pose.tTrailer)) then
        return 'unmeasured rig'
    end
    syncFrameCache(self)
    self.offField, self.borrowed, self.part, self.centerOutside = false, false, 'tractor', false
    self.bodyLimit = self.reach
    local fast, fastReason = checkSafeInterior(self, g, pose)
    if fast then return fastReason end

    local size = g_currentMission.terrainSize
    if not finite(size) or size <= 0 then return 'map edge' end
    local half = size / 2
    local px, pz = pose.x, -pose.y
    if math.max(math.abs(px), math.abs(pz)) >= half then return 'map edge' end

    -- Check tractor center first via persistent static cache + dynamic crop/permission.
    local centerReason
    if self.mode == 'strict' then
        for _, hole in ipairs(self.holes) do
            if inside(hole, px, pz) then return 'island' end
        end
    end
    do
        local ix, iz = math.floor(px / spacing + 0.5), math.floor(pz / spacing + 0.5)
        local gx, gz = ix * spacing, iz * spacing
        local offGrid = math.abs(px - gx) > 1e-4 or math.abs(pz - gz) > 1e-4
        local cell, key = getStaticCell(self, ix, iz, px, pz, half)
        local eval = self.mode == 'smart' and evalSmartCell or evalStrictCell
        if self:contains(px, pz) then
            if cell.kind == 'field' or (math.max(math.abs(gx), math.abs(gz)) < half and self:contains(gx, gz)) then
                centerReason = eval(self, cell, key)
            else
                centerReason = checkFieldPermission(self, px, pz, nil)
            end
        elseif cell.kind == 'field' and offGrid then
            centerReason = checkPoint(self, px, pz)
        else
            centerReason = eval(self, cell, key)
        end
        if centerReason and offGrid then
            centerReason = checkPoint(self, px, pz)
        end
    end
    if centerReason then return centerReason end
    self.centerOutside = self.borrowed
    self.offField = self.borrowed

    local margin = g.margin or 0
    local cf, sf = math.cos(pose.t), math.sin(pose.t)
    local hitchDist = math.sqrt((g.hitchX or 0) ^ 2 + (g.hitchZ or 0) ^ 2)
    local hx = pose.x + cf * (g.hitchZ or 0) - sf * (g.hitchX or 0)
    local hy = pose.y + sf * (g.hitchZ or 0) + cf * (g.hitchX or 0)
    local tt = pose.tTrailer or pose.t
    local ct, st = math.cos(tt), math.sin(tt)

    -- Fast envelope-filtered exact hole check on actual boxes (strict mode only;
    -- smart mode evaluates real terrain/water/slope/step/crop hazards per cell).
    if self.mode == 'strict' and #self.holes > 0 then
        local holeReason = checkAllBoxesHolesCoarse(self, g, pose, cf, sf, hx, hy, ct, st, margin)
        if holeReason then return holeReason end
    end

    -- Check actual physical box edges & corners (strict subset of checkPose, ZERO dense interior lattice).
    for i = 1, #g.boxes do
        local box = g.boxes[i]
        local hw = (box.left - box.right) / 2 - margin
        local hh = (box.front - box.back) / 2 - margin
        if hw <= 0 or hh <= 0 or not finite(hw + hh) then return 'invalid footprint' end
        local fx, fy, c, s
        if box.trailer then
            fx, fy, c, s = hx, hy, ct, st
        else
            fx, fy, c, s = pose.x, pose.y, cf, sf
        end
        local ux, uz = -s, -c
        local ms, ma = (box.left + box.right) / 2, (box.front + box.back) / 2
        local cx = fx + ma * c - ms * s
        local cz = -(fy + ma * s + ms * c)
        self.part = box.part
        self.bodyLimit = self.reach
        if box.part == 'tool' then
            local extent = math.max(box.front, -box.back, box.left, -box.right) - margin
            if box.trailer then extent = extent + hitchDist end
            self.bodyLimit = math.min(18, math.max(self.reach, extent))
        end
        local lw, lh = hw, hh
        if self.mode == 'strict' then
            lw, lh = math.max(hw - 0.01, hw / 2), math.max(hh - 0.01, hh / 2)
            for _, field in ipairs(self.fields) do
                if not inside(field, cx, cz) or intersects(field, cx, cz, ux, uz, lw, lh) then
                    return 'field limit'
                end
            end
        end
        -- Test 4 corners of this physical box (+ front/back edge midpoints for wide boxes).
        local rx1, rz1 = lw * ux, lw * uz
        local ax1, az1 = -lh * uz, lh * ux
        local r = checkCoarseSample(self, cx + rx1 + ax1, cz + rz1 + az1, cx, cz, ux, uz, lw, lh, half)
        if r then return r end
        r = checkCoarseSample(self, cx - rx1 + ax1, cz - rz1 + az1, cx, cz, ux, uz, lw, lh, half)
        if r then return r end
        r = checkCoarseSample(self, cx + rx1 - ax1, cz + rz1 - az1, cx, cz, ux, uz, lw, lh, half)
        if r then return r end
        r = checkCoarseSample(self, cx - rx1 - ax1, cz - rz1 - az1, cx, cz, ux, uz, lw, lh, half)
        if r then return r end
        if lw > 2.0 then
            r = checkCoarseSample(self, cx + ax1, cz + az1, cx, cz, ux, uz, lw, lh, half)
            if r then return r end
            r = checkCoarseSample(self, cx - ax1, cz - az1, cx, cz, ux, uz, lw, lh, half)
            if r then return r end
        end
    end
end

--- Fast O(1) coarse boundary screen for HybridA* search nodes and analytic pre-filtering.
--- Tests safeReach interior fast-path, then tractor center + actual physical box corners/edges
--- via cached polygon rings and persistent static terrain cache (ZERO dense interior lattice).
--- Strict subset of checkPose: never falsely rejects T-shaped/staggered rigs via empty air.
function CpFieldBoundaryGuard:checkPoseCoarse(pose)
    self.lastVerge = nil
    if self.mode == 'outside' then
        return true
    end
    local ok, reason = pcall(checkPoseCoarse, self, pose)
    return formatPoseResult(self, ok, reason)
end
