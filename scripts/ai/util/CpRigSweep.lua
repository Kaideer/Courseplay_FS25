--- Predicted tractor and implement footprints, in the same (x, -z) plane as State3D.
--- Local X points left, local Z forward. A trailing body rotates about the hitch.
CpRigSweep = CpObject()

local margin = 0.2
local maxSamples = 768
local defaultBottomY = 0.2
local drawbarHeight = 1.2
local defaultTractorHeight = 3.0
local minRigidTopY = 1.3
local minWingTopY = 1.4
local unfoldedWingFallbackHeight = 1.3
local unfoldedFrameCapHeight = 1.8
local shapeTopAllowance = 0.45
local workAreaTopAllowance = 0.6
local workClusterGap = 0.4
local maxWorkClusters = 4
local maxWorkAreaBudget = 3200
local boundarySpacing = 0.75
local maxSceneNodes = 256
local maxSceneDepth = 4

local measureCache = setmetatable({}, {__mode = 'k'})
CpRigSweep.measureCacheStats = {hits = 0, misses = 0, invalidations = 0}

local function finite(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

local function nodeExists(node)
    return finite(node) and node > 0 and node == math.floor(node) and entityExists and entityExists(node)
end

local function unknown(reason)
    return {kind = 'unknown', reason = reason}
end

local function include(box, x, z)
    if finite(x) and finite(z) then
        box.left, box.right = math.max(box.left, x), math.min(box.right, x)
        box.front, box.back = math.max(box.front, z), math.min(box.back, z)
    end
end

local function newBox(part, trailer)
    return {
        part = part, trailer = trailer,
        left = -math.huge, right = math.huge,
        front = -math.huge, back = math.huge
    }
end

local function ensureMinDimensions(box, minWidth, minLength, extendRear)
    if box.left - box.right < minWidth then
        local mx = (box.left + box.right) / 2
        box.left, box.right = mx + minWidth / 2, mx - minWidth / 2
    end
    if box.front - box.back < minLength then
        if extendRear then
            box.back = box.front - minLength
        else
            local mz = (box.front + box.back) / 2
            box.front, box.back = mz + minLength / 2, mz - minLength / 2
        end
    end
end

local function setBoxHeight(box, topY)
    box.bottomY = defaultBottomY
    box.topY = topY
    box.height = math.max(0, topY - margin)
end

local function resolveBoxVertical(box)
    local bottomY = finite(box.bottomY) and math.max(0.15, box.bottomY) or defaultBottomY
    local topY = finite(box.topY) and box.topY or
            (finite(box.height) and box.height > 0 and math.max(bottomY + 1.0, box.height + margin)) or
            (box.part == 'tractor' and (defaultTractorHeight + margin) or
             box.part == 'drawbar' and (drawbarHeight + margin) or (unfoldedFrameCapHeight + margin))
    if topY < bottomY + 0.4 then topY = bottomY + 0.4 end
    return bottomY, topY
end

local function computeEnvelope(boxes)
    if not boxes or #boxes == 0 then return nil end
    local left, right = -math.huge, math.huge
    local front, back = -math.huge, math.huge
    local bottomY, topY = math.huge, -math.huge
    local trailer = boxes[1].trailer == true
    for i = 1, #boxes do
        local b = boxes[i]
        if not finite(b.left) or not finite(b.right) or not finite(b.front) or not finite(b.back) then
            return nil
        end
        if b.left > left then left = b.left end
        if b.right < right then right = b.right end
        if b.front > front then front = b.front end
        if b.back < back then back = b.back end
        local by, ty = resolveBoxVertical(b)
        if by < bottomY then bottomY = by end
        if ty > topY then topY = ty end
    end
    if left <= right or front <= back or topY <= bottomY then return nil end
    return {
        left = left, right = right, front = front, back = back,
        bottomY = bottomY, topY = topY,
        height = math.max(0, topY - margin),
        trailer = trailer,
        part = boxes[1].part,
        count = #boxes,
    }
end

local function addBox(g, box)
    if box.left <= box.right or box.front <= box.back then
        g.incomplete = true
        return nil
    end
    box.left, box.right = box.left + margin, box.right - margin
    box.front, box.back = box.front + margin, box.back - margin
    table.insert(g.boxes, box)
    table.insert(box.trailer and g.trailing or g.fixed, box)
    g.reach = math.max(g.reach, math.abs(box.front), math.abs(box.back), math.abs(box.left), math.abs(box.right))
    return box
end

local function isIgnoredWorkAreaType(kind)
    if not WorkAreaType or kind == nil then return false end
    return kind == WorkAreaType.AUXILIARY or kind == WorkAreaType.RIDGEMARKER or
            kind == WorkAreaType.COMBINESWATH or kind == WorkAreaType.COMBINECHOPPER
end

local function getFoldInfo(object)
    local fold = object and object.spec_foldable
    local isFoldable = false
    if type(fold) == 'table' then
        if fold.hasFoldingParts == false then
            isFoldable = false
        elseif type(fold.foldingParts) == 'table' and #fold.foldingParts == 0 and fold.hasFoldingParts ~= true then
            isFoldable = false
        else
            isFoldable = true
        end
    elseif object and (object.getIsUnfolded or object.getIsFolded or object.getIsFolding) then
        isFoldable = true
    end
    if not isFoldable then return false, 'open' end
    if CpActiveWorkAreas and CpActiveWorkAreas.foldState then
        local ok, state = pcall(CpActiveWorkAreas.foldState, object)
        return true, ok and state or 'unknown fold state'
    end
    if object.getIsUnfolded then
        local ok, open = pcall(object.getIsUnfolded, object)
        if not ok then return true, 'unknown fold state' end
        if open == true then return true, 'open' end
        if type(fold) == 'table' and fold.foldMoveDirection and fold.foldMoveDirection ~= 0 then
            return true, 'folding'
        end
        if open == false then return true, 'folded' end
        return true, 'unknown fold state'
    end
    if object.getIsFolding then
        local ok, folding = pcall(object.getIsFolding, object)
        if not ok then return true, 'unknown fold state' end
        if folding then return true, 'folding' end
    end
    if object.getIsFolded then
        local ok, folded = pcall(object.getIsFolded, object)
        if not ok or type(folded) ~= 'boolean' then return true, 'unknown fold state' end
        return true, folded and 'folded' or 'open'
    end
    return true, 'unknown fold state'
end

local function hasFillCapacity(object)
    if not object then return false end
    if object.getFillUnits then
        local ok, units = pcall(object.getFillUnits, object)
        if ok and type(units) == 'table' then
            for idx, unit in pairs(units) do
                local cap
                if object.getFillUnitCapacity then
                    local cok, c = pcall(object.getFillUnitCapacity, object, idx)
                    if cok and finite(c) then cap = c end
                end
                if not cap and type(unit) == 'table' and finite(unit.capacity) then
                    cap = unit.capacity
                end
                if cap and cap > 0 then return true end
            end
        end
    end
    local spec = object.spec_fillUnit
    if type(spec) == 'table' and type(spec.fillUnits) == 'table' then
        for _, unit in pairs(spec.fillUnits) do
            if type(unit) == 'table' and finite(unit.capacity) and unit.capacity > 0 then
                return true
            end
        end
    end
    return false
end

local function getTerrainRoot()
    local root = g_currentMission and g_currentMission.terrainRootNode
    if finite(root) and root > 0 then return root end
    return nil
end

local function nodeElevation(node, objectRoot, terrainRoot)
    if getWorldTranslation and getTerrainHeightAtWorldPos and terrainRoot then
        local wok, wx, wy, wz = pcall(getWorldTranslation, node)
        if wok and finite(wx) and finite(wy) and finite(wz) then
            local tok, ty = pcall(getTerrainHeightAtWorldPos, terrainRoot, wx, 0, wz)
            if tok and finite(ty) then
                local agl = wy - ty
                if finite(agl) and agl >= -3 and agl <= 12 then return agl end
            end
        end
    end
    if objectRoot and nodeExists(objectRoot) then
        local lok, _, dy = pcall(localToLocal, node, objectRoot, 0, 0, 0)
        if lok and finite(dy) and dy >= -3 and dy <= 12 then return dy end
    end
    return nil
end

local function sampleNode(node, reference, originX, originZ, objectRoot, terrainRoot)
    if not nodeExists(node) then return nil end
    local ok, dx, dy, dz = pcall(localToLocal, node, reference, 0, 0, 0)
    if not ok or not finite(dx) or not finite(dz) then return nil end
    local agl = nodeElevation(node, objectRoot, terrainRoot)
    if agl == nil and finite(dy) and dy >= -3 and dy <= 12 and reference == objectRoot then
        agl = dy
    end
    return dx - originX, dz - originZ, agl
end

local function isCollisionShape(node)
    if getIsTrigger then
        local tok, trig = pcall(getIsTrigger, node)
        if tok and trig then return false end
    end
    if getCollisionFilterMask then
        local mok, cmask = pcall(getCollisionFilterMask, node)
        if mok and cmask == 0 then return false end
    end
    if getHasClassId and ClassIds and ClassIds.SHAPE then
        local cok, isShape = pcall(getHasClassId, node, ClassIds.SHAPE)
        if not cok or not isShape then return false end
    end
    if getRigidBodyType then
        local rok, rbt = pcall(getRigidBodyType, node)
        if not rok or rbt == nil then return false end
        if RigidBodyType and RigidBodyType.NONE ~= nil then
            if rbt == RigidBodyType.NONE then return false end
        elseif rbt == 0 then
            return false
        end
        if rbt == 'None' or rbt == 'norigidbody' then return false end
    end
    return true
end

local function measureLiveParts(object, reference, originX, originZ, terrainRoot)
    local shapes, wheels = {}, {}
    local canWalkChildren = getNumOfChildren and getChildAt and
            (getRigidBodyType ~= nil or (getHasClassId ~= nil and ClassIds ~= nil and ClassIds.SHAPE ~= nil))
    local visited = 0
    local function walkNode(n, depth, isRootOrigin)
        if visited >= maxSceneNodes or depth > maxSceneDepth or not nodeExists(n) then return end
        visited = visited + 1
        if isCollisionShape(n) then
            local x, z, agl = sampleNode(n, reference, originX, originZ, object.rootNode, terrainRoot)
            -- Ignore a bare rootNode placed at ground origin (y ~ 0); child compound shapes carry true height.
            if x and agl ~= nil and (not isRootOrigin or agl > 0.15) then
                shapes[#shapes + 1] = {x = x, z = z, topH = agl + shapeTopAllowance}
            end
        end
        if canWalkChildren and depth < maxSceneDepth then
            local ok, count = pcall(getNumOfChildren, n)
            if ok and finite(count) and count > 0 then
                for i = 0, count - 1 do
                    if visited >= maxSceneNodes then break end
                    local cok, child = pcall(getChildAt, n, i)
                    if cok and nodeExists(child) then
                        walkNode(child, depth + 1, false)
                    end
                end
            end
        end
    end
    if type(object.components) == 'table' then
        for _, component in ipairs(object.components) do
            if type(component) == 'table' and nodeExists(component.node) then
                walkNode(component.node, 0, component.node == object.rootNode)
            end
        end
    end
    local wheelList = object.spec_wheels and object.spec_wheels.wheels
    if type(wheelList) == 'table' then
        for _, wheel in pairs(wheelList) do
            if type(wheel) == 'table' then
                local wNode = (nodeExists(wheel.repr) and wheel.repr) or
                        (nodeExists(wheel.driveNode) and wheel.driveNode) or
                        (nodeExists(wheel.node) and wheel.node)
                if wNode then
                    local x, z, agl = sampleNode(wNode, reference, originX, originZ, object.rootNode, terrainRoot)
                    if x then
                        local phys = type(wheel.physics) == 'table' and wheel.physics or nil
                        local radius = (phys and finite(phys.radius) and phys.radius > 0 and phys.radius) or
                                (finite(wheel.radius) and wheel.radius > 0 and wheel.radius) or 0.35
                        local width = (phys and finite(phys.width) and phys.width > 0 and phys.width) or
                                (finite(wheel.width) and wheel.width > 0 and wheel.width) or 0.3
                        radius = math.min(radius, 1.5)
                        width = math.min(width, 1.2)
                        wheels[#wheels + 1] = {
                            x = x, z = z, halfW = width / 2, halfL = radius,
                            topH = agl ~= nil and (agl + radius) or nil
                        }
                    end
                end
            end
        end
    end
    return shapes, wheels
end

local function estimateBoxArea(box)
    local w = math.max(0.05, (box.left - box.right) / 2)
    local h = math.max(0.05, (box.front - box.back) / 2)
    local diag = math.sqrt(w * w + h * h)
    return (2 * diag / boundarySpacing + 1) ^ 2
end

local function mergeClusterInto(a, b)
    a.left = math.max(a.left, b.left)
    a.right = math.min(a.right, b.right)
    a.front = math.max(a.front, b.front)
    a.back = math.min(a.back, b.back)
    if b.workH ~= nil then
        a.workH = a.workH and math.max(a.workH, b.workH) or b.workH
    end
end

local function extractAndClusterWorkAreas(object, reference, originX, originZ, terrainRoot)
    local raw = {}
    for _, area in pairs(object.spec_workArea and object.spec_workArea.workAreas or {}) do
        if type(area) == 'table' and not isIgnoredWorkAreaType(area.type) and
                nodeExists(area.start) and nodeExists(area.width) and nodeExists(area.height) then
            local x, z, y1 = sampleNode(area.start, reference, originX, originZ, object.rootNode, terrainRoot)
            local wx, wz, y2 = sampleNode(area.width, reference, originX, originZ, object.rootNode, terrainRoot)
            local hx, hz, y3 = sampleNode(area.height, reference, originX, originZ, object.rootNode, terrainRoot)
            if x and wx and hx then
                local x4, z4 = wx + hx - x, wz + hz - z
                local left = math.max(x, wx, hx, x4)
                local right = math.min(x, wx, hx, x4)
                local front = math.max(z, wz, hz, z4)
                local back = math.min(z, wz, hz, z4)
                if left - right >= 0.01 or front - back >= 0.01 then
                    local maxAgl
                    for _, yv in ipairs({y1, y2, y3}) do
                        if yv ~= nil then
                            maxAgl = maxAgl and math.max(maxAgl, yv) or yv
                        end
                    end
                    raw[#raw + 1] = {
                        left = left, right = right, front = front, back = back,
                        workH = maxAgl ~= nil and (maxAgl + workAreaTopAllowance) or nil
                    }
                end
            end
        end
    end
    if #raw == 0 then return {} end
    table.sort(raw, function(a, b)
        if a.front ~= b.front then return a.front > b.front end
        return a.back > b.back
    end)
    local clusters = {}
    for _, item in ipairs(raw) do
        local copy = {
            left = item.left, right = item.right,
            front = item.front, back = item.back,
            workH = item.workH
        }
        local last = clusters[#clusters]
        if last and (last.back - copy.front) <= workClusterGap then
            mergeClusterInto(last, copy)
        else
            clusters[#clusters + 1] = copy
        end
    end
    local i = 1
    while i < #clusters do
        if clusters[i].back - clusters[i + 1].front <= workClusterGap then
            mergeClusterInto(clusters[i], clusters[i + 1])
            table.remove(clusters, i + 1)
        else
            i = i + 1
        end
    end
    local function totalArea()
        local sum = 0
        for _, c in ipairs(clusters) do sum = sum + estimateBoxArea(c) end
        return sum
    end
    while #clusters > 1 and (#clusters > maxWorkClusters or totalArea() > maxWorkAreaBudget) do
        local bestIdx, bestGap = 1, math.huge
        for k = 1, #clusters - 1 do
            local gap = clusters[k].back - clusters[k + 1].front
            if gap < bestGap then
                bestGap, bestIdx = gap, k
            end
        end
        mergeClusterInto(clusters[bestIdx], clusters[bestIdx + 1])
        table.remove(clusters, bestIdx + 1)
    end
    for _, c in ipairs(clusters) do
        ensureMinDimensions(c, 0.2, 0.2, false)
    end
    return clusters
end

local function boxContainsRect(box, left, right, front, back, tol)
    tol = tol or 0.05
    return box ~= nil and left <= box.left + tol and right >= box.right - tol and
            front <= box.front + tol and back >= box.back - tol
end

local function matchPhysicalHeight(box, samples, excludeCore)
    local maxH
    for _, s in ipairs(samples) do
        if s.topH ~= nil and
                s.x >= box.right - 0.5 and s.x <= box.left + 0.5 and
                s.z >= box.back - 0.5 and s.z <= box.front + 0.5 then
            local insideCore = excludeCore and
                    s.x >= excludeCore.right - 0.15 and s.x <= excludeCore.left + 0.15 and
                    s.z >= excludeCore.back - 0.15 and s.z <= excludeCore.front + 0.15
            if not insideCore then
                maxH = maxH and math.max(maxH, s.topH) or s.topH
            end
        end
    end
    return maxH
end

local function combineMax(a, b)
    if a == nil then return b end
    if b == nil then return a end
    return math.max(a, b)
end

-- Collect compact segmented physical and working footprints per rigid assembly
-- with realistic per-part vertical bounds (never inflating low unfolded wings
-- to folded transport height or merging distant markers into a solid brick).
local function measureObject(object, reference, originX, originZ, trailer, part)
    local terrainRoot = getTerrainRoot()
    local size = object.size
    local sizeH = (size and finite(size.height) and size.height > 0) and size.height or nil
    local hasMeasuredBody = size and finite(size.length) and finite(size.width) and size.length > 0 and size.width > 0
    local isFoldable, foldState = getFoldInfo(object)
    local foldedOrMoving = isFoldable and foldState ~= 'open'
    local hasTallTank = part == 'tractor' or hasFillCapacity(object)

    local chassis
    if hasMeasuredBody then
        chassis = newBox(part, trailer)
        chassis.measuredBody = true
        local cx = finite(size.widthOffset) and size.widthOffset or 0
        local cz = finite(size.lengthOffset) and size.lengthOffset or 0
        local function point(x, z)
            local ok, dx, _, dz = pcall(localToLocal, object.rootNode, reference, x, 0, z)
            if ok then include(chassis, dx - originX, dz - originZ) end
        end
        for side = -1, 1, 2 do
            point(cx + side * size.width / 2, cz + size.length / 2)
            point(cx + side * size.width / 2, cz - size.length / 2)
        end
        if chassis.left <= chassis.right or chassis.front <= chassis.back then
            chassis, hasMeasuredBody = nil, false
        else
            ensureMinDimensions(chassis, 0.2, 0.2, false)
        end
    end
    local coreChassis = chassis and {
        left = chassis.left, right = chassis.right,
        front = chassis.front, back = chassis.back
    } or nil

    local shapes, wheels = measureLiveParts(object, reference, originX, originZ, terrainRoot)
    local workClusters = extractAndClusterWorkAreas(object, reference, originX, originZ, terrainRoot)

    local hasAIMarkers, markerLeft, markerRight, markerBack = false, nil, nil, nil
    if WorkWidthUtil and WorkWidthUtil.getAIMarkers and
            (object.getAIMarkers or (WorkWidthUtil.hasWorkAreas and WorkWidthUtil.hasWorkAreas(object))) then
        local left, right, back = WorkWidthUtil.getAIMarkers(object, true)
        if nodeExists(left) and nodeExists(right) then
            hasAIMarkers = true
            markerLeft, markerRight = left, right
            if nodeExists(back) then markerBack = back end
        end
    end

    -- Only fall back to AI markers when no valid work areas exist; never let a
    -- distant zero-width aiBackMarker stretch a wide wing into a giant solid brick.
    if #workClusters == 0 and hasAIMarkers then
        local lx, lz, ly = sampleNode(markerLeft, reference, originX, originZ, object.rootNode, terrainRoot)
        local rx, rz, ry = sampleNode(markerRight, reference, originX, originZ, object.rootNode, terrainRoot)
        if lx and rx then
            local mBox = {
                left = math.max(lx, rx), right = math.min(lx, rx),
                front = math.max(lz, rz), back = math.min(lz, rz),
            }
            local maxAgl = combineMax(ly, ry)
            if markerBack then
                local bx, bz, by = sampleNode(markerBack, reference, originX, originZ, object.rootNode, terrainRoot)
                if bx then
                    if not chassis then
                        mBox.left, mBox.right = math.max(mBox.left, bx), math.min(mBox.right, bx)
                        mBox.front, mBox.back = math.max(mBox.front, bz), math.min(mBox.back, bz)
                        maxAgl = combineMax(maxAgl, by)
                    elseif bz < mBox.back then
                        local clampedBack = math.max(bz, mBox.back - 2.5, chassis.back)
                        if clampedBack < mBox.back then
                            mBox.back = clampedBack
                            if bz >= clampedBack - 0.1 then maxAgl = combineMax(maxAgl, by) end
                        end
                    end
                end
            end
            ensureMinDimensions(mBox, 0.2, 0.6, true)
            mBox.workH = maxAgl ~= nil and (maxAgl + workAreaTopAllowance) or nil
            workClusters[1] = mBox
        end
    end

    -- Enclose protruding physical wheels (wing gauge wheels, rear carrier axles)
    -- without inflating the narrow central chassis laterally.
    local extraWheelBox
    for _, w in ipairs(wheels) do
        local wl, wr, wf, wb = w.x + w.halfW, w.x - w.halfW, w.z + w.halfL, w.z - w.halfL
        local covered = boxContainsRect(chassis, wl, wr, wf, wb, 0.15)
        if not covered then
            for _, c in ipairs(workClusters) do
                if boxContainsRect(c, wl, wr, wf, wb, 0.15) then
                    covered = true
                    break
                end
            end
        end
        if not covered then
            if chassis and w.x <= chassis.left + 0.5 and w.x >= chassis.right - 0.5 and
                    wb <= chassis.front + 2.5 and wf >= chassis.back - 2.5 then
                chassis.left, chassis.right = math.max(chassis.left, wl), math.min(chassis.right, wr)
                chassis.front, chassis.back = math.max(chassis.front, wf), math.min(chassis.back, wb)
            else
                local bestCluster, bestDist = nil, 1.5
                for _, c in ipairs(workClusters) do
                    local dist = math.max(0, c.back - wf, wb - c.front)
                    if dist <= bestDist then
                        bestDist, bestCluster = dist, c
                    end
                end
                if bestCluster then
                    bestCluster.left, bestCluster.right = math.max(bestCluster.left, wl), math.min(bestCluster.right, wr)
                    bestCluster.front, bestCluster.back = math.max(bestCluster.front, wf), math.min(bestCluster.back, wb)
                else
                    if not extraWheelBox then
                        extraWheelBox = newBox(part, trailer)
                        extraWheelBox.measuredBody = hasMeasuredBody
                    end
                    include(extraWheelBox, wl, wf)
                    include(extraWheelBox, wr, wb)
                end
            end
        end
    end

    -- Track full working span before absorbing work clusters contained inside chassis.
    local totalWorkLeft, totalWorkRight, workZFront, workZBack
    local chassisWorkH, absorbedWork = nil, false
    local emittedWork = {}
    for _, c in ipairs(workClusters) do
        totalWorkLeft = totalWorkLeft and math.max(totalWorkLeft, c.left) or c.left
        totalWorkRight = totalWorkRight and math.min(totalWorkRight, c.right) or c.right
        workZFront = workZFront and math.max(workZFront, c.front) or c.front
        workZBack = workZBack and math.min(workZBack, c.back) or c.back
        if chassis and boxContainsRect(chassis, c.left, c.right, c.front, c.back, 0.05) then
            chassisWorkH = combineMax(chassisWorkH, c.workH)
            absorbedWork = true
        else
            local wb = newBox(part, trailer)
            wb.left, wb.right, wb.front, wb.back = c.left, c.right, c.front, c.back
            wb.measuredBody = hasMeasuredBody
            wb._workH = c.workH
            emittedWork[#emittedWork + 1] = wb
        end
    end

    local function resolveChassisTopY(box)
        local physH = combineMax(matchPhysicalHeight(box, shapes, nil), matchPhysicalHeight(box, wheels, nil))
        if part == 'tractor' then
            local h = sizeH or defaultTractorHeight
            return math.max(minWingTopY, h + margin)
        end
        if foldedOrMoving then
            local h = sizeH or (physH and math.max(physH, 2.5)) or defaultTractorHeight
            return math.max(minWingTopY, h + margin)
        end
        if not isFoldable then
            if sizeH then
                local h = sizeH
                if physH and physH > h then h = math.min(physH, h + 1.0) end
                if chassisWorkH and chassisWorkH > h then h = math.min(chassisWorkH, h + 1.0) end
                return math.max(minRigidTopY, h + margin)
            end
            local h = combineMax(physH, chassisWorkH) or (hasTallTank and defaultTractorHeight or unfoldedFrameCapHeight)
            return math.max(minWingTopY, h + margin)
        end
        -- Folding implement in confirmed unfolded state ('open'):
        if hasTallTank then
            local h = sizeH or (physH and math.max(physH, unfoldedFrameCapHeight)) or defaultTractorHeight
            return math.max(minWingTopY, h + margin)
        end
        if physH then
            local h = sizeH and math.min(sizeH, physH) or physH
            h = combineMax(h, chassisWorkH)
            return math.max(minWingTopY, h + margin)
        end
        local baseH = sizeH and math.min(sizeH, unfoldedFrameCapHeight) or unfoldedFrameCapHeight
        return math.max(minWingTopY, combineMax(baseH, chassisWorkH) + margin)
    end

    local function resolveWingTopY(box, isWheelBox)
        if foldedOrMoving then
            local physH = combineMax(matchPhysicalHeight(box, shapes, nil), matchPhysicalHeight(box, wheels, nil))
            local h = sizeH or (physH and math.max(physH, 2.5)) or defaultTractorHeight
            return math.max(minWingTopY, h + margin)
        end
        local extendsOutside = coreChassis ~= nil and
                (box.left > coreChassis.left + 0.5 or box.right < coreChassis.right - 0.5)
        local excludeCore = extendsOutside and coreChassis or nil
        local physH = combineMax(matchPhysicalHeight(box, shapes, excludeCore),
                matchPhysicalHeight(box, wheels, excludeCore))
        if isWheelBox then
            return math.max(minWingTopY, (physH or 1.2) + margin)
        end
        if physH then
            return math.max(minWingTopY, combineMax(physH, box._workH) + margin)
        end
        if not isFoldable and not extendsOutside and sizeH then
            local h = sizeH
            if box._workH and box._workH > h then h = math.min(box._workH, h + 1.0) end
            return math.max(minRigidTopY, h + margin)
        end
        local baseH = sizeH and math.min(sizeH, unfoldedWingFallbackHeight) or unfoldedWingFallbackHeight
        return math.max(minWingTopY, combineMax(baseH, box._workH) + margin)
    end

    local boxes = {}
    if chassis then
        setBoxHeight(chassis, resolveChassisTopY(chassis))
        boxes[#boxes + 1] = chassis
    end
    for _, wb in ipairs(emittedWork) do
        setBoxHeight(wb, resolveWingTopY(wb, false))
        wb._workH = nil
        boxes[#boxes + 1] = wb
    end
    if extraWheelBox then
        ensureMinDimensions(extraWheelBox, 0.2, 0.2, false)
        setBoxHeight(extraWheelBox, resolveWingTopY(extraWheelBox, true))
        boxes[#boxes + 1] = extraWheelBox
    end

    local workInfo
    if hasAIMarkers and #boxes > 0 then
        local workingBox
        if #emittedWork > 0 then
            local bestWidth = -1
            for _, wb in ipairs(emittedWork) do
                -- Mark every working bar so CpArcWorkCheck.contactEnvelope never
                -- silently checks only one bar of a multi-row implement.
                wb.working = true
                local w = wb.left - wb.right
                if w > bestWidth + 1e-4 or (math.abs(w - bestWidth) <= 1e-4 and (not workingBox or wb.front > workingBox.front)) then
                    bestWidth, workingBox = w, wb
                end
            end
            if absorbedWork and chassis then chassis.working = true end
        else
            workingBox = chassis or boxes[1]
            if workingBox then workingBox.working = true end
        end
        if workingBox then
            local fallbackWingTopY
            if foldedOrMoving then
                fallbackWingTopY = math.max(minWingTopY, (sizeH or defaultTractorHeight) + margin)
            else
                local baseH = sizeH and math.min(sizeH, unfoldedWingFallbackHeight) or unfoldedWingFallbackHeight
                fallbackWingTopY = math.max(minWingTopY, baseH + margin)
            end
            workInfo = {
                box = workingBox,
                chassis = chassis,
                emittedWork = emittedWork,
                workLeft = totalWorkLeft,
                workRight = totalWorkRight,
                workZFront = workZFront,
                workZBack = workZBack,
                hasMeasuredBody = hasMeasuredBody,
                wingTopY = fallbackWingTopY,
                part = part,
                trailer = trailer
            }
        end
    end

    return boxes, hasMeasuredBody, workInfo
end

local function emptyGeometry(vehicle)
    return {boxes = {}, fixed = {}, trailing = {}, ownNodes = {}, margin = margin, hitchX = 0, hitchZ = 0,
            axleLength = 0, towLength = 0, reach = 1, vehicle = vehicle}
end

local function measureGeometry(vehicle, rig)
    local g = emptyGeometry(vehicle)
    if not vehicle or not nodeExists(vehicle.rootNode) or not localToLocal then return g end
    local direction = AIUtil.getDirectionNode(vehicle)
    if not nodeExists(direction) or (vehicle.getAttachedImplements and not vehicle:getAttachedImplements()) then
        return g
    end
    g.direction = direction
    local tool = AIUtil.getFirstReversingImplementWithWheels(vehicle, true)
    local pivotX, pivotZ = 0, 0
    if tool then
        local joint = tool.getActiveInputAttacherJoint and tool:getActiveInputAttacherJoint()
        if not joint or not nodeExists(joint.node) or not nodeExists(tool.rootNode) then return g end
        local hx, _, hz = localToLocal(joint.node, direction, 0, 0, 0)
        local px, _, pz = localToLocal(joint.node, tool.rootNode, 0, 0, 0)
        if not finite(hx) or not finite(hz) or not finite(px) or not finite(pz) then return g end
        g.hitchX, g.hitchZ, g.tool = hx, hz, tool
        pivotX, pivotZ = px, pz
        if nodeExists(tool.steeringAxleNode) then
            local axleX, _, axleZ = localToLocal(tool.steeringAxleNode, tool.rootNode, 0, 0, 0)
            if finite(axleX) and finite(axleZ) then
                g.axleLength = math.sqrt((px - axleX) ^ 2 + (pz - axleZ) ^ 2)
            end
        end
        if not finite(g.axleLength) or g.axleLength < 0.5 then
            g.axleLength = rig and finite(rig.towLength) and rig.towLength + hz or pz
            if g.axleLength < 0.5 then return g end
        end
        g.towLength = g.axleLength - hz
    end
    local workingObj, seen = nil, {}
    local function visit(object, trailing)
        if not object or not nodeExists(object.rootNode) then
            g.incomplete = true
            return
        end
        if seen[object] then return end
        seen[object] = true
        g.ownNodes[object.rootNode] = true
        for _, component in ipairs(object.components or {}) do
            if component.node then g.ownNodes[component.node] = true end
        end
        trailing = trailing or object == tool
        local part = object == vehicle and 'tractor' or 'tool'
        local boxes, hasMeasuredBody, workInfo = measureObject(object, trailing and tool.rootNode or direction,
                trailing and pivotX or 0, trailing and pivotZ or 0, trailing, part)
        -- Markers alone cannot certify an off-field swing. The articulated
        -- model predicts only a single independently rotating trailing unit.
        if not hasMeasuredBody or (trailing and object ~= tool and object.spec_wheels) then
            g.unsupportedVerge = true
        end
        if #boxes == 0 then
            g.incomplete = true
        else
            if workInfo then
                if workingObj == nil then workingObj = workInfo else workingObj = false end
            end
            local frontMost = -math.huge
            for _, box in ipairs(boxes) do
                local added = addBox(g, box)
                if added and added.front > frontMost then frontMost = added.front end
            end
            if object == tool and frontMost > -math.huge and frontMost < -0.05 then
                -- Include the uncovered hitch-to-body span as a separate low narrow box.
                local drawbar = {
                    part = 'drawbar', trailer = true,
                    left = 0.5, right = -0.5, front = 0, back = frontMost
                }
                setBoxHeight(drawbar, drawbarHeight + margin)
                addBox(g, drawbar)
            end
        end
        for index, attachment in pairs(object.getAttachedImplements and object:getAttachedImplements() or {}) do
            if type(index) == 'number' then
                visit(type(attachment) == 'table' and attachment.object, trailing)
            end
        end
    end
    visit(vehicle, false)
    -- Folded transport dimensions may understate the working span. Only apply
    -- the whole width to a single working tool, never to each side mower.
    local width = rig and rig.width
    local radius = rig and rig.requiredRadius
    if vehicle.getCourseGeneratorSettings then
        local settings = vehicle:getCourseGeneratorSettings()
        width = width or (settings and settings.workWidth and settings.workWidth:getValue())
        radius = radius or (settings and settings.requiredTurningRadius)
    end
    g.turnRadius = math.max(1, finite(radius) and radius or 0,
            finite(vehicle.maxTurningRadius) and vehicle.maxTurningRadius or 0, g.towLength)
    if workingObj and finite(width) then
        local span = (workingObj.workLeft and workingObj.workRight)
                and (workingObj.workLeft - workingObj.workRight)
                or (workingObj.box.left - workingObj.box.right - 2 * margin)
        if width > span + 1e-3 then
            local mid = (workingObj.workLeft and workingObj.workRight)
                    and ((workingObj.workLeft + workingObj.workRight) / 2)
                    or ((workingObj.box.left + workingObj.box.right) / 2)
            local targetBox = workingObj.box
            -- Emit a compact working bar rather than widening a long narrow chassis into a brick.
            if targetBox == workingObj.chassis and #workingObj.emittedWork == 0 then
                local zFront = workingObj.workZFront or ((targetBox.front + targetBox.back) / 2 + 0.75)
                local zBack = workingObj.workZBack or ((targetBox.front + targetBox.back) / 2 - 0.75)
                if zFront - zBack < 0.6 then
                    local mz = (zFront + zBack) / 2
                    zFront, zBack = mz + 0.3, mz - 0.3
                end
                targetBox.working = nil
                local bar = {
                    part = workingObj.part, trailer = workingObj.trailer,
                    left = mid + width / 2, right = mid - width / 2,
                    front = zFront, back = zBack,
                    measuredBody = workingObj.hasMeasuredBody,
                    working = true
                }
                setBoxHeight(bar, workingObj.wingTopY)
                addBox(g, bar)
            else
                targetBox.left = math.max(targetBox.left, mid + width / 2 + margin)
                targetBox.right = math.min(targetBox.right, mid - width / 2 - margin)
                g.reach = math.max(g.reach, math.abs(targetBox.left), math.abs(targetBox.right))
            end
        end
    end
    g.fixedEnvelope = computeEnvelope(g.fixed)
    g.trailingEnvelope = computeEnvelope(g.trailing)
    return g
end

local function formatOptNum(n)
    if not finite(n) then return 'n' end
    return string.format('%.4f', n)
end

local function hitchMetaMatches(a, b)
    if a == nil and b == nil then return true end
    if a == nil or b == nil then return false end
    if a.toolRoot ~= b.toolRoot or a.jointNode ~= b.jointNode or a.axleNode ~= b.axleNode then
        return false
    end
    if math.abs(a.hx - b.hx) >= 0.01 or math.abs(a.hz - b.hz) >= 0.01 or
            math.abs(a.px - b.px) >= 0.01 or math.abs(a.pz - b.pz) >= 0.01 then
        return false
    end
    if a.axleNode ~= 0 then
        if not finite(a.axleZ) or not finite(b.axleZ) or math.abs(a.axleZ - b.axleZ) >= 0.01 then
            return false
        end
    end
    return true
end

local function ownNodesAlive(g)
    if not g or not nodeExists(g.direction) then return false end
    if g.tool and not nodeExists(g.tool.rootNode) then return false end
    for node in pairs(g.ownNodes) do
        if not nodeExists(node) then return false end
    end
    return true
end

local function buildMeasureSignature(vehicle, rig)
    if not vehicle or not nodeExists(vehicle.rootNode) or not localToLocal then return nil, false end
    local direction = AIUtil and AIUtil.getDirectionNode and AIUtil.getDirectionNode(vehicle)
    if not nodeExists(direction) or (vehicle.getAttachedImplements and not vehicle:getAttachedImplements()) then
        return nil, false
    end
    local tool = AIUtil and AIUtil.getFirstReversingImplementWithWheels and
            AIUtil.getFirstReversingImplementWithWheels(vehicle, true)
    local hitchMeta
    if tool then
        local joint = tool.getActiveInputAttacherJoint and tool:getActiveInputAttacherJoint()
        if not joint or not nodeExists(joint.node) or not nodeExists(tool.rootNode) then
            return nil, false
        end
        local hx, _, hz = localToLocal(joint.node, direction, 0, 0, 0)
        local px, _, pz = localToLocal(joint.node, tool.rootNode, 0, 0, 0)
        if not finite(hx) or not finite(hz) or not finite(px) or not finite(pz) then
            return nil, false
        end
        local axleNode, axleZ = 0, nil
        if nodeExists(tool.steeringAxleNode) then
            axleNode = tool.steeringAxleNode
            _, _, axleZ = localToLocal(axleNode, tool.rootNode, 0, 0, 0)
        end
        hitchMeta = {
            toolRoot = tool.rootNode, jointNode = joint.node,
            hx = hx, hz = hz, px = px, pz = pz,
            axleNode = axleNode, axleZ = axleZ
        }
    end
    local width = rig and rig.width
    local radius = rig and rig.requiredRadius
    local rigTow = rig and rig.towLength
    if vehicle.getCourseGeneratorSettings then
        local settings = vehicle:getCourseGeneratorSettings()
        width = width or (settings and settings.workWidth and settings.workWidth:getValue())
        radius = radius or (settings and settings.requiredTurningRadius)
    end
    local parts = {
        tostring(vehicle.rootNode),
        tostring(direction),
        tostring(tool and tool.rootNode or 0),
        tostring(getTerrainRoot() or 0),
        formatOptNum(width),
        formatOptNum(radius),
        formatOptNum(vehicle.maxTurningRadius),
        formatOptNum(rigTow),
    }
    if CpActiveWorkAreas and CpActiveWorkAreas.signature then
        local activeSig, activeReady = CpActiveWorkAreas.signature(vehicle, false)
        parts[#parts + 1] = tostring(activeSig)
        parts[#parts + 1] = tostring(activeReady)
    end
    local cacheable, seen = true, {}
    local function visitSig(object)
        if not object or not nodeExists(object.rootNode) then
            cacheable = false
            parts[#parts + 1] = 'missing'
            return
        end
        if seen[object] then return end
        seen[object] = true
        parts[#parts + 1] = 'o=' .. tostring(object.rootNode)
        local comps = object.components
        if type(comps) == 'table' then
            parts[#parts + 1] = 'c=' .. tostring(#comps)
            for i = 1, #comps do
                local cn = type(comps[i]) == 'table' and comps[i].node
                if cn then
                    if not nodeExists(cn) then cacheable = false end
                    parts[#parts + 1] = tostring(cn)
                end
            end
        end
        local size = object.size
        if type(size) == 'table' then
            parts[#parts + 1] = 'sz=' .. formatOptNum(size.width) .. ',' .. formatOptNum(size.length) .. ',' ..
                    formatOptNum(size.height) .. ',' .. formatOptNum(size.widthOffset) .. ',' .. formatOptNum(size.lengthOffset)
        end
        local isFoldable, foldState = getFoldInfo(object)
        local fold = type(object.spec_foldable) == 'table' and object.spec_foldable or nil
        local foldMove = fold and finite(fold.foldMoveDirection) and fold.foldMoveDirection or 0
        local foldAnim = fold and finite(fold.foldAnimTime) and math.floor(fold.foldAnimTime * 100 + 0.5) or 'n'
        if isFoldable and (foldState == 'folding' or foldState == 'unknown fold state' or foldMove ~= 0) then
            cacheable = false
        end
        parts[#parts + 1] = 'f=' .. tostring(isFoldable) .. ':' .. tostring(foldState) .. ':' .. tostring(foldMove) .. ':' .. tostring(foldAnim)
        parts[#parts + 1] = 'cap=' .. (hasFillCapacity(object) and '1' or '0')
        if type(object.spec_plow) == 'table' then
            parts[#parts + 1] = 'plow=' .. tostring(object.spec_plow.rotationMax)
        end
        if type(object.spec_workMode) == 'table' then
            parts[#parts + 1] = 'wm=' .. tostring(object.spec_workMode.state)
        end
        local var = type(object.spec_variableWorkWidth) == 'table' and object.spec_variableWorkWidth or nil
        if var then
            parts[#parts + 1] = 'vw=' .. tostring(var.isActive)
            if type(var.sections) == 'table' then
                local skeys = {}
                for k in pairs(var.sections) do skeys[#skeys + 1] = k end
                table.sort(skeys, function(a, b) return tostring(a) < tostring(b) end)
                for i = 1, #skeys do
                    local s = var.sections[skeys[i]]
                    if type(s) == 'table' then s = s.isActive end
                    parts[#parts + 1] = tostring(skeys[i]) .. '=' .. tostring(s)
                end
            end
        end
        local workAreas = object.spec_workArea and object.spec_workArea.workAreas
        if type(workAreas) == 'table' then
            local akeys = {}
            for k in pairs(workAreas) do akeys[#akeys + 1] = k end
            table.sort(akeys, function(a, b) return tostring(a) < tostring(b) end)
            for i = 1, #akeys do
                local area = workAreas[akeys[i]]
                if type(area) == 'table' and not isIgnoredWorkAreaType(area.type) then
                    local sOk = nodeExists(area.start) and tostring(area.start) or 'x'
                    local wOk = nodeExists(area.width) and tostring(area.width) or 'x'
                    local hOk = nodeExists(area.height) and tostring(area.height) or 'x'
                    parts[#parts + 1] = 'wa=' .. tostring(area.type) .. ':' .. sOk .. ':' .. wOk .. ':' .. hOk
                end
            end
        end
        if WorkWidthUtil and WorkWidthUtil.getAIMarkers and
                (object.getAIMarkers or (WorkWidthUtil.hasWorkAreas and WorkWidthUtil.hasWorkAreas(object))) then
            local left, right, back = WorkWidthUtil.getAIMarkers(object, true)
            parts[#parts + 1] = 'mk=' .. (nodeExists(left) and tostring(left) or 'x') .. ':' ..
                    (nodeExists(right) and tostring(right) or 'x') .. ':' ..
                    (nodeExists(back) and tostring(back) or 'x')
        end
        local wheelList = object.spec_wheels and object.spec_wheels.wheels
        if type(wheelList) == 'table' then
            local wkeys = {}
            for k in pairs(wheelList) do wkeys[#wkeys + 1] = k end
            table.sort(wkeys, function(a, b) return tostring(a) < tostring(b) end)
            for i = 1, #wkeys do
                local w = wheelList[wkeys[i]]
                if type(w) == 'table' then
                    local wn = (nodeExists(w.repr) and w.repr) or (nodeExists(w.driveNode) and w.driveNode) or
                            (nodeExists(w.node) and w.node) or 0
                    parts[#parts + 1] = 'wh=' .. tostring(wn)
                end
            end
        end
        local attached = object.getAttachedImplements and object:getAttachedImplements()
        if type(attached) == 'table' then
            local indices = {}
            for index in pairs(attached) do
                if type(index) == 'number' then indices[#indices + 1] = index end
            end
            if #indices > 1 then table.sort(indices) end
            for i = 1, #indices do
                local att = attached[indices[i]]
                visitSig(type(att) == 'table' and att.object or nil)
            end
        end
    end
    visitSig(vehicle)
    return table.concat(parts, ';'), cacheable, hitchMeta
end

--- A geometry snapshot has no scene queries after measurement. An incomplete
--- attachment tree (e.g. during detach) cannot be treated as a clear corridor.
function CpRigSweep.measure(vehicle, rig)
    local stats = CpRigSweep.measureCacheStats
    if vehicle ~= nil then
        local cached = measureCache[vehicle]
        local sigOk, sig, cacheable, hitchMeta = pcall(buildMeasureSignature, vehicle, rig)
        if sigOk and cacheable and cached and cached.sig == sig and
                hitchMetaMatches(cached.hitchMeta, hitchMeta) and ownNodesAlive(cached.geometry) then
            stats.hits = stats.hits + 1
            return cached.geometry
        end
        if cached ~= nil then
            stats.invalidations = stats.invalidations + 1
        end
        stats.misses = stats.misses + 1
        local ok, geometry = xpcall(function() return measureGeometry(vehicle, rig) end, tostring)
        if ok then
            if sigOk and cacheable and geometry and not geometry.incomplete and #geometry.boxes > 0 then
                measureCache[vehicle] = {sig = sig, hitchMeta = hitchMeta, geometry = geometry}
            else
                measureCache[vehicle] = nil
            end
            return geometry
        end
        measureCache[vehicle] = nil
        return emptyGeometry(vehicle)
    end
    stats.misses = stats.misses + 1
    local ok, geometry = xpcall(function() return measureGeometry(vehicle, rig) end, tostring)
    if ok then return geometry end
    return emptyGeometry(vehicle)
end

local function hitch(g, x, y, t)
    local c, s = math.cos(t), math.sin(t)
    return x + c * g.hitchZ - s * g.hitchX, y + s * g.hitchZ + c * g.hitchX
end

--- Stream four corners per box in perimeter order. Pure geometry for course generation.
function CpRigSweep.corners(g, pose, callback)
    if not g or g.incomplete or not pose or not finite(pose.x) or not finite(pose.y) or not finite(pose.t)
            or (pose.tTrailer ~= nil and not finite(pose.tTrailer)) then return false end
    local hx, hy = hitch(g, pose.x, pose.y, pose.t)
    for _, box in ipairs(g.boxes) do
        local x, y = pose.x, pose.y
        local t = pose.t
        if box.trailer then
            x, y, t = hx, hy, pose.tTrailer or pose.t
        end
        local c, s = math.cos(t), math.sin(t)
        local function corner(side, along)
            return callback(x + along * c - side * s, y + along * s + side * c, box)
        end
        if corner(box.left, box.front) == false or corner(box.right, box.front) == false or
                corner(box.right, box.back) == false or corner(box.left, box.back) == false then
            return false
        end
    end
    return #g.boxes > 0
end

--- One small step. Integrate the hitch's displacement normal to the trailer
--- axle at the midpoint heading. Signed motion also models unstable backing.
function CpRigSweep.advance(g, start, x, y, t)
    local a = start.tTrailer or start.t
    if g.axleLength > 0 then
        local hx, hy = hitch(g, x, y, t)
        local ox, oy = hitch(g, start.x, start.y, start.t)
        local dx, dy = (hx - ox) / g.axleLength, (hy - oy) / g.axleLength
        local mid = a + 0.5 * (dy * math.cos(a) - dx * math.sin(a))
        a = a + dy * math.cos(mid) - dx * math.sin(mid)
    else
        a = t
    end
    local dx, dy = x - start.x, y - start.y
    return {x = x, y = y, t = t, tTrailer = a, d = (start.d or 0) + math.sqrt(dx * dx + dy * dy)}
end

-- Keep GIANTS' overlap queries and the pathfinder's own/ignored-object filtering.
-- Do not append debug boxes on each live probe or alter the global detector.
local SweepDetector = CpObject(PathfinderCollisionDetector)

function SweepDetector:_overlapBoxCallback(id)
    if self.hit and (self.broadphase or not self.retreat or self.hit.kind ~= 'stationary') then return end
    if PathfinderCollisionDetector.NODES_TO_IGNORE[id] or self.ownNodes[id] then return end
    if id == g_currentMission.terrainRootNode or getHasClassId(id, ClassIds.TERRAIN_TRANSFORM_GROUP) then return end
    local object = g_currentMission.nodeToObject[id] or (g_currentMission.getNodeObject and g_currentMission:getNodeObject(id))
    -- Some modded implements only register component roots, not the child shapes.
    local parent = id
    for _ = 1, 16 do
        if not parent or parent == 0 then break end
        if self.ownNodes[parent] then return end
        object = object or g_currentMission.nodeToObject[parent]
        parent = getParent and getParent(parent)
    end
    local other = object and object.getRootVehicle and object:getRootVehicle()
    if other and other == self.vehicle:getRootVehicle() then return end
    if not object or object.isa then
        local before = self.collidingShapes
        PathfinderCollisionDetector._overlapBoxCallback(self, id)
        if self.collidingShapes == before then return end
    end
    local kind, reason = 'unknown', nil
    if CollisionFlag.PLAYER and CollisionFlag.getHasGroupFlagSet and
            CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.PLAYER) then
        kind, reason = 'moving', 'player'
    elseif CollisionFlag.TRAFFIC_VEHICLE and CollisionFlag.getHasGroupFlagSet and
            CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.TRAFFIC_VEHICLE) then
        kind = 'moving'
    elseif other and other.getLastSpeed then
        local speed = other:getLastSpeed()
        if finite(speed) then kind = math.abs(speed) > 0.5 and 'moving' or 'stationary' end
    elseif (getRigidBodyType and RigidBodyType and RigidBodyType.STATIC and
            getRigidBodyType(id) == RigidBodyType.STATIC) or
            (CollisionFlag.getHasGroupFlagSet and (
                (CollisionFlag.STATIC_OBJECT and CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.STATIC_OBJECT)) or
                (CollisionFlag.STATIC_WORLD and CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.STATIC_WORLD)) or
                (CollisionFlag.BUILDING and CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.BUILDING)) or
                (CollisionFlag.TREE and CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.TREE)) or
                (CollisionFlag.AI_BLOCKING and CollisionFlag.getHasGroupFlagSet(id, CollisionFlag.AI_BLOCKING)))) then
        kind = 'stationary'
    else
        reason = 'dynamic object'
    end
    self.hit = {kind = kind, reason = reason, node = id, vehicle = other, part = self.part}
end

local function overlapSingleBox(self, node, rx, ry, rz, box, front)
    -- The pathfinder helper is 0.5 m above the terrain along its normal.
    -- Span [bottomY .. topY] exactly so low unfolded wings clear overhead
    -- tree canopies while preserving full cab, hopper, trunk and fence checks.
    local bottomY, topY = resolveBoxVertical(box)
    local halfH = (topY - bottomY) / 2
    local centerY = (bottomY + topY) / 2
    local x, y, z = localToWorld(node, (box.left + box.right) / 2, centerY - 0.5, (front + box.back) / 2)
    if box.trailer then
        -- PathfinderConstraints already applies the signed longitudinal offset.
        x, z = x + self.hitchDX, z + self.hitchDZ
    end
    overlapBox(x, y, z, rx, ry, rz, (box.left - box.right) / 2, halfH, (front - box.back) / 2,
            '_overlapBoxCallback', self, self.collisionMask, true, true, true, true)
end

function SweepDetector:findCollidingShapes(node, object, boxes)
    if self.hit then return 1 end
    local rx, ry, rz = getWorldRotation(node)
    local env = (not self.disableBroadphase) and #boxes > 1 and self.envelopes and self.envelopes[boxes]
    if env then
        local savedColliding = self.collidingShapes
        self.broadphase = true
        self.part = env.part
        overlapSingleBox(self, node, rx, ry, rz, env, env.front)
        local broadHit = self.hit ~= nil
        self.broadphase = false
        if not broadHit then
            return 0
        end
        -- Union envelope hit a foreign shape (e.g. overhead canopy, empty corner,
        -- or real obstacle). Discard broadphase hit and run exact per-part boxes.
        self.hit = nil
        self.collidingShapes = savedColliding
    end
    for _, box in ipairs(boxes) do
        self.part = box.part
        local front = box.front
        overlapSingleBox(self, node, rx, ry, rz, box, front)
        if self.retreat and box.part == 'tractor' and self.hit and self.hit.kind == 'stationary' and
                front - margin > box.back + 0.01 then
            -- Allow a straight retreat out of the nose buffer only. The physical
            -- tractor, both sides, the hitch and the entire tool must remain clear.
            front = front - margin
            self.hit = nil
            overlapSingleBox(self, node, rx, ry, rz, box, front)
        end
        if self.hit then return 1 end
    end
    return 0
end

-- A lightweight VehicleData adapter lets isValidNode use the same measured
-- boxes as the field preview. Re-running VehicleSizeScanner per probe would
-- require thousands of extra physics queries.
local SweepConstraints = CpObject(PathfinderConstraints)
function SweepConstraints:init(g)
    self.vehicleData = setmetatable({
        vehicle = g.vehicle, towedImplement = g.tool, hitchOffset = g.hitchZ,
        vehicleOverlapBoxParams = g.fixed, towedImplementOverlapBoxParams = g.trailing
    }, PathfinderUtil.VehicleData)
    local mask = CpUtil.getDefaultCollisionFlags()
    for _, name in ipairs({'TRAFFIC_VEHICLE', 'AI_BLOCKING', 'PLAYER'}) do
        local flag = CollisionFlag[name]
        if flag and flag > 0 then
            if bit32 and bit32.bor then mask = bit32.bor(mask, flag)
            elseif bitOR then mask = bitOR(mask, flag)
            elseif math.floor(mask/flag)%2 == 0 then mask = mask + flag end
        end
    end
    self.collisionDetector = SweepDetector(g.vehicle, nil, nil, true, mask)
    self.collisionDetector.ownNodes = g.ownNodes
    self.collisionDetector.envelopes = {
        [g.fixed] = g.fixedEnvelope or computeEnvelope(g.fixed),
        [g.trailing] = g.trailingEnvelope or computeEnvelope(g.trailing),
    }
    self.ignoreTrailerAtStartRange = 0
    self.trailerHitchLength = g.axleLength
    self:resetCounts()
end

function CpRigSweep:init(vehicle, stayOnField, rig)
    self.vehicle = vehicle
    self.stayOnField = stayOnField == true
    self.geometry = CpRigSweep.measure(vehicle, rig)
    self.available = vehicle and vehicle.isServer ~= false and not self.geometry.incomplete and
            #self.geometry.fixed > 0 and (not self.geometry.tool or #self.geometry.trailing > 0)
    self.constraints = SweepConstraints(self.geometry)
    self.vehicleData = self.constraints.vehicleData
    self.boundary = nil
    if self.stayOnField then
        local mode = CpVehicleSettings.getTurnBoundaryMode(vehicle:getCpSettings())
        self.boundary = CpFieldBoundaryGuard(vehicle, self.geometry, mode)
    end
    self:reset()
end

function CpRigSweep:reset()
    self.samples = 0
    if self.constraints and self.constraints.collisionDetector then
        self.constraints.collisionDetector.hit = nil
    end
end

function CpRigSweep:currentPose()
    local tool = self.geometry.tool
    if not self.available or not nodeExists(self.geometry.direction) or (tool and (not nodeExists(tool.rootNode) or
            (tool.getRootVehicle and tool:getRootVehicle() ~= self.vehicle:getRootVehicle()))) then
        return nil
    end
    local pose = PathfinderUtil.getVehiclePositionAsState3D(self.vehicle)
    PathfinderUtil.initializeTrailerHeading(pose, self.vehicleData)
    pose.vergeRun = self.vergeRun
    return pose
end

-- A coverage cell can itself contain a pole, tree, parked vehicle, etc.
-- Reuse the owned-node and collision filters, never a work-width box.
function CpRigSweep:cellObstacle(x,z,step)
    if not self.available or not overlapBox or not getHasClassId or not g_currentMission or
            not g_currentMission.nodeToObject or not finite(x) or not finite(z) or not finite(step) or step <= 0 then
        return nil
    end
    local detector = self.constraints.collisionDetector
    detector.hit,detector.collidingShapes,detector.retreat,detector.broadphase,detector.part = nil,0,false,false,'coverage cell'
    local measured,y = pcall(getTerrainHeightAtWorldPos,g_currentMission.terrainRootNode,x,0,z)
    if not measured or not finite(y) then return nil end
    local radius = math.min(step/2,0.65)
    local ok = pcall(overlapBox,x,y+1,z,0,0,0,radius,1,radius,
            '_overlapBoxCallback',detector,detector.collisionMask,true,true,true,true)
    if not ok then return nil end
    return detector.hit ~= nil,detector.hit
end

local function validPose(pose)
    return pose and finite(pose.x) and finite(pose.y) and finite(pose.t)
            and (pose.tTrailer == nil or finite(pose.tTrailer))
end

--- A single pose, also usable for generation-time obstacle checks.
function CpRigSweep:checkPose(pose, returning, retreat)
    if not self.available or not validPose(pose) or not overlapBox or not getHasClassId or
            not g_currentMission or not g_currentMission.nodeToObject then
        return false, unknown('unavailable')
    end
    -- Always query the physical rig first. A parked vehicle or tree just
    -- beyond the edge must not be reported as a mere field restriction.
    local detector = self.constraints.collisionDetector
    detector.hit, detector.collidingShapes, detector.retreat, detector.broadphase = nil, 0, retreat, false
    detector.hitchDX = -self.geometry.hitchX * math.sin(pose.t)
    detector.hitchDZ = -self.geometry.hitchX * math.cos(pose.t)
    local sample = {x = pose.x, y = pose.y, t = pose.t, tTrailer = pose.tTrailer or pose.t, d = pose.d or 0}
    local available, clear = pcall(self.constraints.isValidNode, self.constraints, sample)
    if not available then return false, unknown('physics unavailable: ' .. tostring(clear)) end
    if not clear then return false, detector.hit or unknown('physics') end
    -- SmartTurnEntry deliberately probes beyond an already fixed stop
    -- solely for its additional physical braking reserve.
    if self.boundary and not returning then return self.boundary:checkPose(pose) end
    return true
end

local function angleChange(from, to)
    return math.atan2(math.sin(to - from), math.cos(to - from))
end

-- Reversing along a straight tool line is closed-loop. With a fixed tractor
-- heading even a tiny initial hitch error would diverge over a long reverse.
-- Estimate the correction towards the line at the axle, respecting the
-- driver's hitch limit and the tractor's minimum turning radius.
function CpRigSweep.backStep(g, start, previous, heading, step)
    local a = previous.tTrailer or previous.t
    local hx, hy = hitch(g, previous.x, previous.y, previous.t)
    local ax = hx - math.cos(a) * g.axleLength - start.x
    local ay = hy - math.sin(a) * g.axleLength - start.y
    local offset = ay * math.cos(heading) - ax * math.sin(heading) - g.hitchX
    local target = heading + math.atan2(offset, g.axleLength)
    local limit = math.rad(35)
    local correction = math.max(-limit, math.min(limit, 2 * angleChange(target, a)))
    local yawLimit = step / g.turnRadius
    local yaw = math.max(-yawLimit, math.min(yawLimit, angleChange(previous.t, a + correction)))
    local mid = previous.t + yaw / 2
    return CpRigSweep.advance(g, previous, previous.x - step * math.cos(mid),
            previous.y - step * math.sin(mid), previous.t + yaw)
end

--- Goal x,z in game coordinates. Return the final pose (nil on failure),
--- clear travel in metres on this segment, and the first obstruction.
function CpRigSweep:checkSegment(start, x, z, forward, maxDistance, firstRetreat)
    if not self.available or not validPose(start) or not finite(x) or not finite(z) or
            (maxDistance ~= nil and not finite(maxDistance)) then return nil, 0, unknown('geometry') end
    local dx, dy = x - start.x, -z - start.y
    local distance = math.sqrt(dx * dx + dy * dy)
    local limit = math.min(distance, maxDistance or distance)
    if not finite(distance) or limit < 0 then return nil, 0, unknown('geometry') end
    local g = self.geometry
    local turn = 0
    if distance > 0.001 and limit > 0 then
        local heading = forward and math.atan2(dy, dx) or math.atan2(-dy, -dx)
        turn = angleChange(start.t, heading)
        if not forward and math.abs(turn) > math.pi / 2 then return nil, 0, unknown('reverse direction') end
        -- A corrected reverse may end slightly off the first arc waypoint.
        -- Do not rotate in place to hit that point, or at a duplicated cusp.
        if forward or not g.tool then
            local yawLimit = 1.25 * limit / g.turnRadius
            turn = math.max(-yawLimit, math.min(yawLimit, turn))
        end
        dx, dy = dx * limit / distance, dy * limit / distance
    else
        dx, dy = 0, 0
    end
    -- Subdivide by swept corner travel too: short angular steps can move
    -- the outside rear corner much further than the tractor reference.
    local bend = math.abs(turn)
    if g.axleLength > 0 then
        bend = bend + limit * math.abs(math.sin(start.t - (start.tTrailer or start.t))) / g.axleLength
    end
    local n = math.max(1, math.ceil(limit / 0.6), math.ceil(bend * g.reach / 0.55))
    if self.samples + n > maxSamples then return nil, 0, unknown('sample budget') end
    local retreat = firstRetreat and not forward
    if self.samples == 0 then
        local ok, hit = self:checkPose(start, false, retreat)
        if not ok then return nil, 0, hit end
    end
    local previous, clear = start, 0
    for i = 1, n do
        self.samples = self.samples + 1
        local fraction = i / n
        local pose
        if not forward and g.tool then
            pose = CpRigSweep.backStep(g, start, previous, start.t + turn, limit / n)
        else
            pose = CpRigSweep.advance(g, previous, start.x + dx * fraction, start.y + dy * fraction,
                    start.t + turn * fraction)
        end
        if not forward and g.tool and math.abs(angleChange(pose.t, pose.tTrailer)) > math.rad(35) then
            return nil, clear, unknown('hitch angle')
        end
        local ok, hit = self:checkPose(pose, false, retreat and clear < margin)
        if not ok then return nil, clear, hit end
        if self.boundary and self.boundary.centerOutside then
            pose.vergeRun = (previous.vergeRun or 0) + limit/n
            if pose.vergeRun > self.boundary.reach*2 then
                return nil, clear, {kind='boundary', reason='off-field travel limit', part='tractor'}
            end
        end
        previous, clear = pose, limit * fraction
    end
    return previous, clear
end

--- Test a straight tractor displacement, predicting the motion around the
--- hitch even when the implement is not yet straight behind the tractor.
function CpRigSweep:probeStraight(distance, forward, firstRetreat)
    self:reset()
    if not finite(distance) or distance < 0 then return 0, unknown('distance') end
    local pose = self:currentPose()
    if not pose then return 0, unknown('unavailable') end
    local travel = forward and distance or -distance
    local _, clear, obstruction = self:checkSegment(pose, pose.x + travel * math.cos(pose.t),
            -(pose.y + travel * math.sin(pose.t)), forward, distance, firstRetreat)
    return clear, obstruction
end

function CpRigSweep:_advanceLookAhead(course, startIx, maxIx, forward, pose, total, distance)
    local last = math.min(course:getNumberOfWaypoints(), maxIx)
    for ix = startIx, last do
        if forward == (course:isReverseAt(ix) == true) then break end
        local x, _, z = course:getWaypointPosition(ix)
        if not finite(x) or not finite(z) then return total, unknown('waypoint') end
        local along = (x - pose.x) * math.cos(pose.t) + (-z - pose.y) * math.sin(pose.t)
        -- Skip points behind or almost abeam of the tractor. Steering towards
        -- a point a few centimetres to the side would invent an abrupt turn.
        local across = -(x - pose.x) * math.sin(pose.t) + (-z - pose.y) * math.cos(pose.t)
        if total > 0 or (forward and along or -along) > math.max(0.05, math.abs(across)) then
            local segDist = math.sqrt((x - pose.x) ^ 2 + (-z - pose.y) ^ 2)
            local remaining = distance - total
            local nextPose, clear, obstruction = self:checkSegment(pose, x, z, forward, remaining, not forward and total == 0)
            total = total + clear
            if obstruction then return total, obstruction end
            pose = nextPose
            if total >= distance - 0.001 then
                local reachedWp = segDist <= remaining + 0.01
                if reachedWp and (course:switchingDirectionAt(ix) or (not course:isTemporary() and course:isTurnStartAtIx(ix))) then
                    return total, nil
                end
                local resumeIx = reachedWp and (ix + 1) or ix
                if resumeIx <= last then
                    return total, nil, {
                        course = course, ix = resumeIx, maxIx = last,
                        forward = forward, pose = pose, total = total
                    }
                end
                return total, nil
            end
        end
        if course:switchingDirectionAt(ix) or (not course:isTemporary() and course:isTurnStartAtIx(ix)) then
            break
        end
    end
    if total == 0 then
        local _, hit = self:checkPose(pose, false, not forward)
        return 0, hit
    end
    return total, nil
end

--- Follow the current PPC leg. Never extrapolate through a cusp or into
--- the jump between two work rows. For a row finish the caller can request
--- a straight projection beyond the planned turn trigger.
---@return number clearDistance measured from the current tractor position
---@return table|nil obstruction {kind, part, node, vehicle, reason}
function CpRigSweep:lookAhead(ppc, distance, straight)
    if not finite(distance) or distance < 0 then return 0, unknown('distance') end
    if not ppc or not ppc.getCourse or not ppc.isReversing then return 0, unknown('controller') end
    local forward = not ppc:isReversing()
    -- Reverse PPC points refer to the trailer, not the tractor. Long towed
    -- implements are only backed straight by the dedicated reverse driver.
    if straight or (not forward and self.geometry.tool) then
        return self:probeStraight(distance, forward, not forward)
    end
    self:reset()
    local course = ppc:getCourse()
    local index = (ppc.getRelevantWaypointIx and ppc:getRelevantWaypointIx()) or
            (ppc.getCurrentWaypointIx and ppc:getCurrentWaypointIx())
    if not course or not index then return 0, unknown('course') end
    local pose = self:currentPose()
    if not pose then return 0, unknown('unavailable') end
    return self:_advanceLookAhead(course, index, index + 96, forward, pose, 0, distance)
end

--- Continue a clean lookAhead from a previously returned resume state.
function CpRigSweep:continueLookAhead(state, distance)
    if not state or not state.course or not state.pose or not finite(distance) or distance <= (state.total or 0) then
        return state and state.total or 0, nil
    end
    return self:_advanceLookAhead(state.course, state.ix, state.maxIx or (state.ix + 96),
            state.forward, state.pose, state.total, distance)
end
