-- Lua 5.1, run from the repository root.
-- Persistent regression & quantitative benchmark suite for Direction 1:
--   1. CpRigSweep.measure persistent weak-keyed cache & full invalidation matrix
--   2. SweepDetector union-envelope broadphase exact equivalence & overlapBox reduction
--   3. CpFieldBoundaryGuard ring cache + persistent static terrain cache + dynamic freshness
--   4. CpFieldBoundaryGuard:checkPoseCoarse accuracy (strict/smart/outside + T-shaped rigs) & speedup
--   5. CpFieldMotionGuard zero-rebuild geometry reuse + 2-frame far-horizon smoothing
--   6. sharedSweep reuse in CpCornerApproach.inspect & AIDriveStrategyCourse:limitWorkStartApproach
--   7. CpFieldWorkCoverage:observe() makeBands / allocation reduction
local function noop() end
local function yes() return true end
local function no() return false end
local function near(a, b, eps) return math.abs(a - b) <= (eps or 1e-4) end

local passed = 0
local function test(name, fn)
    local ok, err = pcall(fn)
    assert(ok, name .. ': ' .. tostring(err))
    passed = passed + 1
end

--------------------------------------------------------------------------------
-- Minimal 3D FS25 scene graph, terrain, farmland, fruit & 3D OBB physics world
--------------------------------------------------------------------------------
local nodes = {}
local nextNodeId = 100
local worldObstacles = {}
local counters = {}

local function resetCounters()
    counters = {
        getChildAt = 0,
        getNumOfChildren = 0,
        getTerrainHeight = 0,
        getTerrainNormal = 0,
        raycastClosest = 0,
        getFruit = 0,
        getFieldData = 0,
        getFarmlandOwner = 0,
        overlapBox = 0,
    }
end
resetCounters()

local terrainHeightFn = function() return 0 end
local terrainNormalFn = function() return 0, 1, 0 end
local raycastSurfaceFn = function() return 'ground' end
local fieldDataFn = function() return true end
local fieldIdFn = function() return 41 end
local fruitFn = function() return 0, 0 end
local farmlandOwnerFn = function() return 1 end
local missionWorkFn = function() return false end

local function resetWorld()
    nodes = {}
    nextNodeId = 100
    worldObstacles = {}
    terrainHeightFn = function() return 0 end
    terrainNormalFn = function() return 0, 1, 0 end
    raycastSurfaceFn = function() return 'ground' end
    fieldDataFn = function() return true end
    fieldIdFn = function() return 41 end
    fruitFn = function() return 0, 0 end
    farmlandOwnerFn = function() return 1 end
    missionWorkFn = function() return false end
    resetCounters()
    if PathfinderUtil then PathfinderUtil.helperNode = nil end
    if CpFieldBoundaryGuard and CpFieldBoundaryGuard.clearCaches then
        CpFieldBoundaryGuard.clearCaches()
    end
end

local function makeNode(x, y, z, yaw, opts)
    opts = opts or {}
    nextNodeId = nextNodeId + 1
    local id = nextNodeId
    nodes[id] = {
        id = id, x = x or 0, y = y or 0, z = z or 0, yaw = yaw or 0,
        parent = opts.parent, children = {},
        classId = opts.classId, rigidBodyType = opts.rigidBodyType,
        isTrigger = opts.isTrigger == true,
        name = opts.name or ('node_' .. id),
    }
    if opts.parent and nodes[opts.parent] then
        table.insert(nodes[opts.parent].children, id)
    end
    return id
end

local function worldTransform(id)
    local n = nodes[id]
    assert(n, 'unknown node ' .. tostring(id))
    if not n.parent then return n.x, n.y, n.z, n.yaw or 0 end
    local px, py, pz, pyaw = worldTransform(n.parent)
    local s, c = math.sin(pyaw), math.cos(pyaw)
    return px + n.x * c + n.z * s, py + n.y, pz - n.x * s + n.z * c, pyaw + (n.yaw or 0)
end

function entityExists(id) return type(id) == 'number' and nodes[id] ~= nil end
function getWorldTranslation(id) local wx, wy, wz = worldTransform(id); return wx, wy, wz end
function getWorldRotation(id) local _, _, _, yaw = worldTransform(id); return 0, yaw, 0 end
function setTranslation(id, x, y, z) local n = nodes[id]; n.x, n.y, n.z = x, y, z end
function setRotation(id, _, yaw, _) nodes[id].yaw = yaw or 0 end
function localRotationToWorld(id, _, yaw, _) local _, _, _, pyaw = worldTransform(id); return 0, pyaw + (yaw or 0), 0 end
function localToWorld(id, lx, ly, lz)
    local wx, wy, wz, yaw = worldTransform(id)
    lx, ly, lz = lx or 0, ly or 0, lz or 0
    local s, c = math.sin(yaw), math.cos(yaw)
    return wx + lx * c + lz * s, wy + ly, wz - lx * s + lz * c
end
function worldToLocal(id, x, y, z)
    local wx, wy, wz, yaw = worldTransform(id)
    local dx, dy, dz = (x or 0) - wx, (y or 0) - wy, (z or 0) - wz
    local s, c = math.sin(yaw), math.cos(yaw)
    return dx * c - dz * s, dy, dx * s + dz * c
end
function localToLocal(fromId, toId, lx, ly, lz)
    local wx, wy, wz = localToWorld(fromId, lx or 0, ly or 0, lz or 0)
    return worldToLocal(toId, wx, wy, wz)
end
function localDirectionToWorld(id, dx, dy, dz)
    local _, _, _, yaw = worldTransform(id)
    dx, dy, dz = dx or 0, dy or 0, dz or 0
    local s, c = math.sin(yaw), math.cos(yaw)
    return dx * c + dz * s, dy, -dx * s + dz * c
end
function localDirectionToLocal(a, b, dx, dy, dz)
    local wx, wy, wz = localDirectionToWorld(a, dx or 0, dy or 0, dz or 1)
    local _, _, _, yaw = worldTransform(b)
    local s, c = math.sin(yaw), math.cos(yaw)
    return wx * c - wz * s, wy, wx * s + wz * c
end
function getParent(id) local n = nodes[id]; return n and n.parent or 0 end
function getNumOfChildren(id)
    counters.getNumOfChildren = counters.getNumOfChildren + 1
    local n = nodes[id]
    return n and #n.children or 0
end
function getChildAt(id, index)
    counters.getChildAt = counters.getChildAt + 1
    local n = nodes[id]
    return n and n.children[index + 1] or 0
end

ClassIds = {SHAPE = 1, TRANSFORM_GROUP = 2, TERRAIN_TRANSFORM_GROUP = 3}
RigidBodyType = {NONE = 0, STATIC = 1, DYNAMIC = 2, KINEMATIC = 3, COMPOUND_CHILD = 4}
CollisionFlag = {
    DEFAULT = 1, STATIC_OBJECT = 2, STATIC_WORLD = 4, TREE = 8,
    DYNAMIC_OBJECT = 16, VEHICLE = 32, TRAFFIC_VEHICLE = 64, AI_BLOCKING = 128,
    PLAYER = 256, TERRAIN = 512, WATER = 1024, ROAD = 2048,
}
function CollisionFlag.getHasGroupFlagSet(id, flag)
    local n = nodes[id]
    return n ~= nil and n.flags ~= nil and n.flags[flag] == true
end
function getHasClassId(id, classId) local n = nodes[id]; return n ~= nil and n.classId == classId end
function getRigidBodyType(id) local n = nodes[id]; return n and n.rigidBodyType or nil end
function getIsTrigger(id) local n = nodes[id]; return n ~= nil and n.isTrigger == true end

function getTerrainHeightAtWorldPos(_, x, _, z)
    counters.getTerrainHeight = counters.getTerrainHeight + 1
    return terrainHeightFn(x, z)
end
function getTerrainNormalAtWorldPos(_, x, _, z)
    counters.getTerrainNormal = counters.getTerrainNormal + 1
    return terrainNormalFn(x, z)
end
function raycastClosest(x, _, z, _, _, _, _, _, owner)
    counters.raycastClosest = counters.raycastClosest + 1
    if owner then owner.surface = raycastSurfaceFn(x, z) end
end

local function obbIntersectsAabb(cx, cy, cz, yaw, hx, hy, hz, obs)
    if cy + hy < obs.minY or cy - hy > obs.maxY then return false end
    local ocx, ocz = (obs.minX + obs.maxX) / 2, (obs.minZ + obs.maxZ) / 2
    local ohx, ohz = (obs.maxX - obs.minX) / 2, (obs.maxZ - obs.minZ) / 2
    local dx, dz = ocx - cx, ocz - cz
    local s, c = math.sin(yaw), math.cos(yaw)
    local absC, absS = math.abs(c), math.abs(s)
    if math.abs(dx) > hx * absC + hz * absS + ohx then return false end
    if math.abs(dz) > hx * absS + hz * absC + ohz then return false end
    local projX = dx * c - dz * s
    local projZ = dx * s + dz * c
    if math.abs(projX) > hx + ohx * absC + ohz * absS then return false end
    if math.abs(projZ) > hz + ohx * absS + ohz * absC then return false end
    return true
end

function overlapBox(x, y, z, _, ry, _, hx, hy, hz, callbackName, owner)
    counters.overlapBox = counters.overlapBox + 1
    for _, obs in ipairs(worldObstacles) do
        if obbIntersectsAabb(x, y, z, ry, hx, hy, hz, obs) then
            owner[callbackName](owner, obs.nodeId)
        end
    end
end

local function addWorldObstacle(minX, maxX, minY, maxY, minZ, maxZ, opts)
    opts = opts or {}
    local nodeId = makeNode((minX + maxX) / 2, (minY + maxY) / 2, (minZ + maxZ) / 2, 0, {
        classId = ClassIds.SHAPE,
        rigidBodyType = opts.rigidBodyType or RigidBodyType.STATIC,
        name = opts.name or 'obstacle',
    })
    table.insert(worldObstacles, {
        nodeId = nodeId, minX = minX, maxX = maxX, minY = minY, maxY = maxY, minZ = minZ, maxZ = maxZ
    })
    return nodeId
end

--------------------------------------------------------------------------------
-- Minimal Courseplay stubs & production module loading
--------------------------------------------------------------------------------
dofile('scripts/CpObject.lua')
dofile('scripts/util/CpMathUtil.lua')

g_time, g_updateLoopIndex = 1000, 1
WorkAreaType = {
    PLOW = 1, CULTIVATOR = 2, SOWINGMACHINE = 3, SPRAYER = 4,
    AUXILIARY = 90, RIDGEMARKER = 91, COMBINESWATH = 92, COMBINECHOPPER = 93,
}
FruitType = {UNKNOWN = 0, GRASS = 1, MEADOW = 2}
FarmManager = {SPECTATOR_FARM_ID = 0}
FarmlandManager = {NOT_BUYABLE_FARM_ID = 0}
VehiclePropertyState = {MISSION = 3}
g_currentMission = {
    terrainRootNode = 1, terrainSize = 2048, nodeToObject = {},
    accessHandler = {canFarmAccessOtherId = function(_, a, b) return a == b end},
    time = 1000,
}
g_farmlandManager = {
    getFarmlandIdAtWorldPosition = function() return 1 end,
    getFarmlandOwner = function()
        counters.getFarmlandOwner = counters.getFarmlandOwner + 1
        return farmlandOwnerFn()
    end,
}
g_missionManager = {
    getIsMissionWorkAllowed = function() return missionWorkFn() end,
}
g_fruitTypeManager = {
    getFruitTypeByIndex = function(_, idx)
        return {cutStates = {[4] = true}, witheredState = 5}
    end,
}
FSDensityMapUtil = {
    getFieldDataAtWorldPosition = function(x, y, z)
        counters.getFieldData = counters.getFieldData + 1
        return fieldDataFn(x, z)
    end,
    getFruitTypeIndexAtWorldPos = function(x, z)
        counters.getFruit = counters.getFruit + 1
        return fruitFn(x, z)
    end,
}
CpFieldUtil = {
    getFieldIdAtWorldPosition = function(x, z) return fieldIdFn(x, z) end,
    isOnField = function(x, z) return fieldDataFn(x, z) end,
}
CpUtil = {
    getDefaultCollisionFlags = function() return 1 + 2 + 4 + 8 + 16 + 32 end,
    createNode = function(name, x, z, yRot) return makeNode(x or 0, 0, z or 0, yRot or 0, {name = name}) end,
    debugVehicle = noop, infoVehicle = noop,
}
CpDebug = {DBG_PATHFINDER = 1}
CpVehicleSettings = {
    getTurnBoundaryMode = function(settings)
        return (settings and settings.turnBoundaryMode) or 'smart'
    end,
}
CpCourseGeneratorSettings = {
    WORK_SCOPE_FULL = 1,
    getWorkScope = function() return 1 end,
}
ImplementUtil = {
    isWheeledImplement = function(obj) return obj and obj.spec_wheels ~= nil end,
    isFertilizingEnabled = no,
    isSowingMachineEnabled = yes,
    isSowingMachineEmpty = no,
    isSprayerEmpty = no,
}
AIUtil = {
    getDirectionNode = function(v) return v.directionNode or v.rootNode end,
    getFirstReversingImplementWithWheels = function(v)
        for _, att in ipairs(v:getAttachedImplements()) do
            if att.object and att.object.spec_wheels then return att.object end
        end
    end,
    getSteeringParameters = function(v)
        local tool = AIUtil.getFirstReversingImplementWithWheels(v)
        return tool ~= nil, tool and 10.2 or 0
    end,
    isStopped = function(v) return v.stopped == true end,
    isReversing = function(v) return v.reversing == true end,
}
WorkWidthUtil = {}
function WorkWidthUtil.getAIMarkers(object)
    if object.aiMarkers then return object.aiMarkers.left, object.aiMarkers.right, object.aiMarkers.back end
end
function WorkWidthUtil.hasWorkAreas(object)
    return object.spec_workArea ~= nil and next(object.spec_workArea.workAreas or {}) ~= nil
end
function WorkWidthUtil.mainWorkArea(area)
    if not area or area.type == WorkAreaType.AUXILIARY then return false, 'auxiliary' end
    return true
end
function WorkWidthUtil.sectionEnabled(variable, area)
    if not variable or variable.isActive == false then return true end
    if variable.sections and area.sectionIndex then
        local s = variable.sections[area.sectionIndex]
        if type(s) == 'table' then return s.isActive ~= false end
        return s ~= false
    end
    return true
end
function WorkWidthUtil.footprint(area, ref)
    if not area or not entityExists(area.start) or not entityExists(area.width) or not entityExists(area.height) then
        return nil, 'missing nodes'
    end
    local sx, sz, wx, wz, hx, hz
    if ref then
        sx, _, sz = localToLocal(area.start, ref, 0, 0, 0)
        wx, _, wz = localToLocal(area.width, ref, 0, 0, 0)
        hx, _, hz = localToLocal(area.height, ref, 0, 0, 0)
    else
        sx, _, sz = getWorldTranslation(area.start)
        wx, _, wz = getWorldTranslation(area.width)
        hx, _, hz = getWorldTranslation(area.height)
    end
    local ax, az, bx, bz = wx - sx, wz - sz, hx - sx, hz - sz
    local det = ax * bz - az * bx
    if math.abs(det) < 1e-6 then return nil, 'degenerate' end
    return {x = sx, z = sz, ax = ax, az = az, bx = bx, bz = bz, det = det}
end

PathfinderCollisionDetector = CpObject()
PathfinderCollisionDetector.NODES_TO_IGNORE = {}
function PathfinderCollisionDetector:init(vehicle, _, _, _, mask)
    self.vehicle = vehicle
    self.collisionMask = mask or CpUtil.getDefaultCollisionFlags()
    self.collidingShapes = 0
end
function PathfinderCollisionDetector:_overlapBoxCallback()
    self.collidingShapes = self.collidingShapes + 1
end

PathfinderConstraintInterface = CpObject()
PathfinderConstraints = CpObject(PathfinderConstraintInterface)
function PathfinderConstraints:resetCounts()
    self.collisionNodeCount, self.trailerCollisionNodeCount = 0, 0
end
function PathfinderConstraints:isValidNode(node)
    if not PathfinderUtil.helperNode then
        PathfinderUtil.helperNode = CpUtil.createNode('pathfinderHelper', 0, 0, 0)
    end
    PathfinderUtil.setWorldPositionAndRotationOnTerrain(PathfinderUtil.helperNode,
            node.x, -node.y, CpMathUtil.angleToGame(node.t), 0.5)
    node.collidingShapes = self.collisionDetector:findCollidingShapes(
            PathfinderUtil.helperNode, self.vehicleData.vehicle, self.vehicleData.vehicleOverlapBoxParams)
    if self.vehicleData.towedImplement then
        local x, _, z = localToWorld(PathfinderUtil.helperNode, 0, 0, self.vehicleData.hitchOffset)
        PathfinderUtil.setWorldPositionAndRotationOnTerrain(PathfinderUtil.helperNode,
                x, z, CpMathUtil.angleToGame(node.tTrailer), 0.5)
        node.collidingShapes = node.collidingShapes + self.collisionDetector:findCollidingShapes(
                PathfinderUtil.helperNode, self.vehicleData.towedImplement, self.vehicleData.towedImplementOverlapBoxParams)
    end
    return node.collidingShapes == 0
end

State3D = CpObject()
function State3D:init(x, y, t)
    self.x, self.y, self.t, self.tTrailer, self.d = x, y, t, t, 0
end
function State3D:setTrailerHeading(t) self.tTrailer = t end

PathfinderUtil = {VehicleData = {}}
function PathfinderUtil.setWorldPositionAndRotationOnTerrain(node, x, z, yRot, yOffset)
    local ty = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, x, 0, z)
    setTranslation(node, x, ty + (yOffset or 0), z)
    setRotation(node, 0, yRot, 0)
end
function PathfinderUtil.getVehiclePositionAsState3D(vehicle)
    local dir = AIUtil.getDirectionNode(vehicle)
    local x, _, z = getWorldTranslation(dir)
    local dx, _, dz = localDirectionToWorld(dir, 0, 0, 1)
    return {x = x, y = -z, t = math.atan2(-dz, dx), d = 0}
end
function PathfinderUtil.initializeTrailerHeading(pose, vehicleData)
    local imp = vehicleData and vehicleData.towedImplement
    if imp and imp.rootNode and entityExists(imp.rootNode) then
        local dx, _, dz = localDirectionToWorld(imp.rootNode, 0, 0, 1)
        pose.tTrailer = math.atan2(-dz, dx)
    else
        pose.tTrailer = pose.t
    end
end
function PathfinderUtil.getNodePositionAndDirection(node, xOff, zOff)
    local wx, _, wz = localToWorld(node, xOff or 0, 0, zOff or 0)
    local dx, _, dz = localDirectionToWorld(node, 0, 0, 1)
    return wx, wz, math.atan2(dx, dz)
end

-- Load real production modules under test
dofile('scripts/ai/util/CpActiveWorkAreas.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/util/CpFieldBoundaryGuard.lua')
dofile('scripts/ai/util/CpFieldMotionGuard.lua')
dofile('scripts/ai/turns/WorkStartHandler.lua')
dofile('scripts/ai/turns/CpCornerApproach.lua')
dofile('scripts/ai/strategies/CpFieldWorkCoverage.lua')

-- Extract real AIDriveStrategyCourse:limitWorkStartApproach cleanly without full FS25 GUI deps
AIDriveStrategyCourse = {}
do
    local f = assert(io.open('scripts/ai/strategies/AIDriveStrategyCourse.lua', 'r'))
    local src = f:read('*a')
    f:close()
    local fnSrc = assert(src:match('(function AIDriveStrategyCourse:limitWorkStartApproach%(.-end\r?\n)\r?\n%-%-%- Create an alignment course'))
    assert(loadstring(fnSrc))()
end

--------------------------------------------------------------------------------
-- Rig builder (3D multi-part staggered ripper / seeder with deep scene tree)
--------------------------------------------------------------------------------
local function addWorkArea(tool, parent, sx, sy, sz, wx, wy, wz, hx, hy, hz, kind, idx)
    local s = makeNode(sx, sy, sz, 0, {parent = parent, classId = ClassIds.TRANSFORM_GROUP})
    local w = makeNode(wx, wy, wz, 0, {parent = parent, classId = ClassIds.TRANSFORM_GROUP})
    local h = makeNode(hx, hy, hz, 0, {parent = parent, classId = ClassIds.TRANSFORM_GROUP})
    local areas = tool.spec_workArea.workAreas
    areas[#areas + 1] = {
        start = s, width = w, height = h,
        type = kind or WorkAreaType.PLOW, index = idx or (#areas + 1),
        sectionIndex = idx or (#areas + 1),
        lastProcessingTime = g_time,
    }
    return areas[#areas]
end

local function makeStaggeredRipperRig(opts)
    opts = opts or {}
    local tRoot = makeNode(opts.x or 0, 0, opts.z or 0, opts.yaw or 0, {
        classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC, name = 'tractorRoot'
    })
    -- Add realistic child hierarchy (40 scene nodes) to prove measure cache avoids scene scans!
    for i = 1, 20 do
        local sub = makeNode(0, 1.0, (i % 5) - 2, 0, {
            parent = tRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'tGroup_' .. i
        })
        makeNode(0, 0.5, 0, 0, {
            parent = sub, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.COMPOUND_CHILD, name = 'tShape_' .. i
        })
    end
    local workWidthVal = opts.workWidth or 9.0
    local tractor = {
        rootNode = tRoot, directionNode = tRoot, components = {{node = tRoot}},
        size = {width = 3.0, length = 6.6, height = opts.tractorHeight or 3.8, widthOffset = 0, lengthOffset = 0},
        maxTurningRadius = 10.0, isServer = true, attachments = {},
        workWidthVal = workWidthVal,
        getRootVehicle = function(self) return self end,
        getAIDirectionNode = function(self) return self.directionNode end,
        getActiveFarm = function() return 1 end,
        getCpSettings = function(self) return self.cpSettings or {turnBoundaryMode = 'smart'} end,
        getCourseGeneratorSettings = function(self)
            return {
                workWidth = {getValue = function() return self.workWidthVal end},
                requiredTurningRadius = 10.0,
            }
        end,
        getAttachedImplements = function(self) return self.attachments end,
        getChildVehicles = function(self)
            local list = {self}
            for _, att in ipairs(self.attachments) do
                if att.object then list[#list + 1] = att.object end
            end
            return list
        end,
    }
    local hitchOffsetZ = -2.6
    local toolRootZ = -10.2
    local toolRoot = makeNode(0, 0, toolRootZ, 0, {
        parent = tRoot, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC, name = 'toolRoot'
    })
    local jointNode = makeNode(0, 0.6, hitchOffsetZ - toolRootZ, 0, {
        parent = toolRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'hitchJoint'
    })
    local axleNode = makeNode(0, 0.4, 0, 0, {
        parent = toolRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'steeringAxle'
    })
    for i = 1, 20 do
        makeNode((i % 3) - 1, 1.35, -1 - (i % 4), 0, {
            parent = toolRoot, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.COMPOUND_CHILD, name = 'impShape_' .. i
        })
    end
    local isUnfolded = opts.unfolded ~= false
    local tool = {
        rootNode = toolRoot, components = {{node = toolRoot}},
        steeringAxleNode = axleNode,
        size = {width = 3.0, length = 7.4, height = opts.toolHeight or 4.0, widthOffset = 0, lengthOffset = 0},
        spec_foldable = {hasFoldingParts = true, foldingParts = {{}}, foldMoveDirection = 0, foldAnimTime = isUnfolded and 1.0 or 0.0},
        spec_wheels = {wheels = {}},
        spec_workArea = {workAreas = {}},
        spec_plow = {rotationMax = false},
        spec_workMode = {state = 1, stateMax = 2, workModes = {{workAreas = {}}, {workAreas = {}}}},
        spec_variableWorkWidth = {isActive = true, sections = {[1] = {isActive = true}, [2] = {isActive = true}, [3] = {isActive = true}}},
        spec_fillUnit = opts.hasTank and {fillUnits = {{capacity = 4000}}} or nil,
        getIsUnfolded = function(self) return self._unfolded end,
        _unfolded = isUnfolded,
        getActiveInputAttacherJoint = function() return {node = jointNode} end,
        getRootVehicle = function() return tractor end,
        getAttacherVehicle = function() return tractor end,
        getAttachedImplements = function() return {} end,
        getIsWorkAreaActive = yes,
        getIsWorkAreaProcessing = yes,
    }
    -- 3 staggered wide working bars behind the narrow drawbar (T-shaped footprint!)
    addWorkArea(tool, toolRoot, 4.5, 0.2, 1.55, -4.5, 0.2, 1.55, 4.5, 0.2, 0.40, WorkAreaType.PLOW, 1)
    addWorkArea(tool, toolRoot, 4.5, 0.2, -2.09, -4.5, 0.2, -2.09, 4.5, 0.2, -3.93, WorkAreaType.PLOW, 2)
    addWorkArea(tool, toolRoot, 4.5, 0.2, -4.80, -4.5, 0.2, -4.80, 4.5, 0.2, -5.60, WorkAreaType.PLOW, 3)
    local mL = makeNode(4.5, 0.3, 1.55, 0, {parent = toolRoot})
    local mR = makeNode(-4.5, 0.3, 1.55, 0, {parent = toolRoot})
    local mB = makeNode(0, 0.3, -5.60, 0, {parent = toolRoot})
    tool.aiMarkers = {left = mL, right = mR, back = mB}
    table.insert(tractor.attachments, {object = tool})
    return tractor, tool, jointNode
end

local function makePolygon(cx, cz, rx, rz, nVerts)
    local pts = {}
    for i = 0, nVerts - 1 do
        local a = 2 * math.pi * i / nVerts
        pts[#pts + 1] = {x = cx + rx * math.cos(a), z = cz + rz * math.sin(a)}
    end
    return pts
end

--------------------------------------------------------------------------------
-- 1. CpRigSweep.measure persistent weak-keyed cache & full invalidation matrix
--------------------------------------------------------------------------------
test('CpRigSweep.measure caches geometry with 0 scene walks on hit and invalidates on every rig change', function()
    resetWorld()
    CpRigSweep.measureCacheStats.hits = 0
    CpRigSweep.measureCacheStats.misses = 0
    CpRigSweep.measureCacheStats.invalidations = 0

    local tractor, tool, jointNode = makeStaggeredRipperRig({unfolded = true})
    resetCounters()
    local g1 = CpRigSweep.measure(tractor)
    assert(not g1.incomplete and #g1.fixed == 1 and #g1.trailing == 5, 'expected 1 fixed + 5 trailing boxes')
    assert(g1.fixedEnvelope and g1.trailingEnvelope, 'precomputed envelopes must exist on geometry')
    assert(near(g1.trailingEnvelope.left, 4.7, 1e-3) and near(g1.trailingEnvelope.right, -4.7, 1e-3))
    assert(near(g1.trailingEnvelope.topY, 2.0, 1e-3) and near(g1.trailingEnvelope.bottomY, 0.2, 1e-3))
    assert(counters.getChildAt > 20 and counters.getTerrainHeight > 10, 'cold miss must walk scene tree')
    assert(CpRigSweep.measureCacheStats.misses == 1 and CpRigSweep.measureCacheStats.hits == 0)

    -- 100 repeated calls (including < 0.005 m suspension micro-jitter on hitch joint) -> 100 hits, 0 scene scans!
    resetCounters()
    for i = 1, 100 do
        nodes[jointNode].z = (10.2 - 2.6) + (i % 2 == 0 and 0.003 or -0.003)
        local gi = CpRigSweep.measure(tractor)
        assert(gi == g1, 'cache hit must return identical cached geometry snapshot')
    end
    assert(CpRigSweep.measureCacheStats.hits == 100 and CpRigSweep.measureCacheStats.misses == 1)
    assert(counters.getChildAt == 0 and counters.getNumOfChildren == 0 and counters.getTerrainHeight == 0,
            'cache hits must perform ZERO scene-tree or terrain calls')
    nodes[jointNode].z = 10.2 - 2.6

    -- 1a. Active folding transition ('folding' / foldMoveDirection ~= 0) -> never serves stale cache!
    tool._unfolded = false
    tool.spec_foldable.foldMoveDirection = 1
    tool.spec_foldable.foldAnimTime = 0.5
    local gFolding = CpRigSweep.measure(tractor)
    assert(gFolding ~= g1 and near(gFolding.trailingEnvelope.topY, 4.2, 1e-3), 'folding must invalidate to folded height')
    local missesBefore = CpRigSweep.measureCacheStats.misses
    local gFolding2 = CpRigSweep.measure(tractor)
    assert(CpRigSweep.measureCacheStats.misses == missesBefore + 1, 'active folding must never serve cached geometry')

    -- 1b. Settled folded -> caches folded snapshot cleanly
    tool.spec_foldable.foldMoveDirection = 0
    tool.spec_foldable.foldAnimTime = 0.0
    local gFolded1 = CpRigSweep.measure(tractor)
    local gFolded2 = CpRigSweep.measure(tractor)
    assert(gFolded1 == gFolded2 and near(gFolded1.trailingEnvelope.topY, 4.2, 1e-3), 'settled folded must cache')

    -- 1c. Unfold back to open -> invalidates back to 2.0 m envelope
    tool._unfolded = true
    tool.spec_foldable.foldAnimTime = 1.0
    local gOpen = CpRigSweep.measure(tractor)
    assert(gOpen ~= gFolded1 and near(gOpen.trailingEnvelope.topY, 2.0, 1e-3), 'unfold must invalidate back to open height')

    -- 1d. Section toggle (spec_variableWorkWidth) -> immediate invalidation
    tool.spec_variableWorkWidth.sections[1].isActive = false
    local gSec = CpRigSweep.measure(tractor)
    assert(gSec ~= gOpen, 'section toggle must invalidate cache')

    -- 1e. Plow rotation (spec_plow.rotationMax) -> immediate invalidation
    tool.spec_plow.rotationMax = true
    local gPlow = CpRigSweep.measure(tractor)
    assert(gPlow ~= gSec, 'plow rotation must invalidate cache')

    -- 1f. Work mode change (spec_workMode.state) -> immediate invalidation
    tool.spec_workMode.state = 2
    local gMode = CpRigSweep.measure(tractor)
    assert(gMode ~= gPlow, 'workMode change must invalidate cache')

    -- 1g. WorkWidth / size / turning radius change -> immediate invalidation
    tractor.workWidthVal = 12.0
    local gWidth = CpRigSweep.measure(tractor)
    assert(gWidth ~= gMode and gWidth.trailingEnvelope.left > 5.8, 'workWidth change must invalidate cache')
    tractor.workWidthVal = 9.0
    local gWidthBack = CpRigSweep.measure(tractor)
    assert(gWidthBack ~= gWidth)

    -- 1h. Hitch joint shift >= 0.01 m -> immediate invalidation
    nodes[jointNode].z = (10.2 - 2.6) + 0.05
    local gHitch = CpRigSweep.measure(tractor)
    assert(gHitch ~= gWidthBack, 'hitch joint shift >= 0.01 m must invalidate cache')
    nodes[jointNode].z = 10.2 - 2.6
    local gRestored = CpRigSweep.measure(tractor)

    -- 1i. Detach & re-attach implement -> immediate invalidation
    local savedAtt = tractor.attachments[1]
    tractor.attachments[1] = nil
    local gSolo = CpRigSweep.measure(tractor)
    assert(gSolo ~= gRestored and #gSolo.trailing == 0 and #gSolo.fixed == 1, 'detach must invalidate cache')
    tractor.attachments[1] = savedAtt
    local gReatt = CpRigSweep.measure(tractor)
    assert(gReatt ~= gSolo and #gReatt.trailing == 5, 're-attach must invalidate cache')

    -- 1j. Deleted own node -> immediate invalidation
    local waStart = tool.spec_workArea.workAreas[1].start
    nodes[waStart] = nil
    local gDeletedWa = CpRigSweep.measure(tractor)
    assert(gDeletedWa ~= gReatt, 'deleted workArea node must invalidate cache')
    local savedToolRoot = nodes[tool.rootNode]
    nodes[tool.rootNode] = nil
    local gDeletedRoot = CpRigSweep.measure(tractor)
    assert(gDeletedRoot.incomplete or #gDeletedRoot.trailing == 0, 'deleted rootNode must fail safe')
    nodes[tool.rootNode] = savedToolRoot
end)

--------------------------------------------------------------------------------
-- 2. Union-envelope broadphase exact equivalence & 3-5x overlapBox reduction
--------------------------------------------------------------------------------
test('SweepDetector union-envelope broadphase achieves 3x-5x fewer overlapBox calls with zero false positives/negatives', function()
    resetWorld()
    -- Tall-hopper seeder: 4.0 m center hopper chassis + 1.5 m low unfolded wings + 1.4 m drawbar (5 trailing boxes)
    local tractor = makeStaggeredRipperRig({unfolded = true, hasTank = true, toolHeight = 3.8})
    local sweep = CpRigSweep(tractor, false)
    assert(#sweep.geometry.fixed == 1 and #sweep.geometry.trailing == 5)
    local pose = sweep:currentPose()

    -- 2a. Open field clear: 2 overlapBox calls (1 tractor + 1 trailing envelope) vs 6 without broadphase!
    resetCounters()
    assert(sweep:checkPose(pose) == true)
    local broadCalls = counters.overlapBox
    assert(broadCalls == 2, 'open-field clear must take 2 overlapBox calls, got ' .. tostring(broadCalls))

    sweep.constraints.collisionDetector.disableBroadphase = true
    resetCounters()
    assert(sweep:checkPose(pose) == true)
    local exactCalls = counters.overlapBox
    sweep.constraints.collisionDetector.disableBroadphase = false
    assert(exactCalls == 6, 'disabled broadphase baseline must take 6 overlapBox calls, got ' .. tostring(exactCalls))

    -- 2b. Tree canopy at 2.4..3.9 m overhanging ONLY outer wing corridor (x = 2.6..5.0):
    --     union envelope (4.0 m high, 9.4 m wide) hits canopy -> falls back to exact 5 boxes -> STILL CLEARS!
    addWorldObstacle(2.6, 5.0, 2.4, 3.9, -17.0, -7.0, {name = 'wingCanopy'})
    resetCounters()
    assert(sweep:checkPose(pose) == true, 'low wings must still clear canopy after broadphase trigger')
    assert(counters.overlapBox == 7, 'broadphase trigger must fall back to all 5 trailing boxes (1+1+5=7), got ' .. counters.overlapBox)

    -- 2c. Phantom corner trunk in empty air beside narrow drawbar (x = 3.5..4.2, z = -7.0..-4.0, y = 0.2..3.0):
    --     inside trailing union envelope (z = -2.6..-16.0, x = -4.7..4.7), OUTSIDE every real box -> STILL CLEARS!
    worldObstacles = {}
    addWorldObstacle(3.5, 4.2, 0.2, 3.0, -7.0, -4.0, {name = 'phantomCornerTrunk'})
    assert(sweep:checkPose(pose) == true, 'trunk in empty drawbar corner must still clear after broadphase trigger')

    -- 2d. Real tree trunk hitting outer rear wing (x = 3.8..4.2, z = -15.5..-14.8, y = 0.3..1.3) -> MUST HIT!
    worldObstacles = {}
    addWorldObstacle(3.8, 4.2, 0.3, 1.3, -15.5, -14.8, {name = 'realWingTrunk'})
    local ok, hit = sweep:checkPose(pose)
    assert(ok == false and hit and hit.kind == 'stationary' and hit.part == 'tool',
            'real wing trunk must be caught accurately: ' .. tostring(hit and hit.part))

    -- 2e. Real obstacle hitting tall hopper chassis (x = -0.5..0.5, z = -11.0..-10.0, y = 2.8..3.5) -> MUST HIT!
    worldObstacles = {}
    addWorldObstacle(-0.5, 0.5, 2.8, 3.5, -11.0, -10.0, {name = 'hopperBranch'})
    ok, hit = sweep:checkPose(pose)
    assert(ok == false and hit and hit.kind == 'stationary' and hit.part == 'tool',
            'tall hopper overhang must still be caught')

    -- 2f. Real obstacle hitting drawbar (x = -0.2..0.2, z = -5.5..-4.5, y = 0.4..1.1) -> MUST HIT!
    worldObstacles = {}
    addWorldObstacle(-0.2, 0.2, 0.4, 1.1, -5.5, -4.5, {name = 'drawbarPost'})
    ok, hit = sweep:checkPose(pose)
    assert(ok == false and hit and hit.kind == 'stationary' and hit.part == 'drawbar',
            'drawbar obstacle must still be caught')

    -- 2g. Multi-box fixed group (tractor + front mower): broadphase clear (1 call) + retreat nose margin!
    local frontMowerRoot = makeNode(0, 0, 4.4, 0, {
        parent = tractor.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC, name = 'frontMower'
    })
    local frontMower = {
        rootNode = frontMowerRoot, components = {{node = frontMowerRoot}},
        size = {width = 3.0, length = 1.2, height = 1.1, widthOffset = 0, lengthOffset = 0},
        getRootVehicle = function() return tractor end,
        getAttachedImplements = function() return {} end,
    }
    table.insert(tractor.attachments, {object = frontMower})
    local comboSweep = CpRigSweep(tractor, false)
    assert(#comboSweep.geometry.fixed == 2 and #comboSweep.geometry.trailing == 5)
    worldObstacles = {}
    resetCounters()
    assert(comboSweep:checkPose(comboSweep:currentPose()) == true)
    assert(counters.overlapBox == 2, 'tractor+frontMower+5-box trailer clear must take 2 broadphase calls, got ' .. counters.overlapBox)
    -- Obstacle in tractor nose margin [3.35..3.45] outside mower? Place obstacle in tractor nose margin without mower:
    table.remove(tractor.attachments)
    local soloTractor = CpRigSweep(tractor, false)
    worldObstacles = {}
    addWorldObstacle(-0.5, 0.5, 0.5, 2.0, 3.35, 3.45, {name = 'noseMarginPost'})
    assert(soloTractor:checkPose(soloTractor:currentPose(), false, false) == false)
    assert(soloTractor:checkPose(soloTractor:currentPose(), false, true) == true, 'retreat must allow backing out of nose margin')
end)

--------------------------------------------------------------------------------
-- 3. CpFieldBoundaryGuard ring cache + persistent static terrain cache + dynamic freshness
--------------------------------------------------------------------------------
test('CpFieldBoundaryGuard caches rings and static terrain across guards while refreshing crops & ownership dynamically', function()
    resetWorld()
    local tractor = makeStaggeredRipperRig({unfolded = true})
    local g = CpRigSweep.measure(tractor)

    -- 400-vertex field polygon x in [0..200], z in [-100..100] + 80-vertex island
    local fieldPoly = makePolygon(100, 0, 100, 100, 400)
    local islandPoly = makePolygon(100, 0, 8, 8, 80)
    -- Override to rectangular edge at x >= 0 for crisp verge testing
    local rectField = {{x = 0, z = -100}, {x = 200, z = -100}, {x = 200, z = 100}, {x = 0, z = 100}}
    -- Build 400-vertex rectangle (100 vertices per side) so ring() index work is realistic
    local denseField = {}
    for i = 0, 99 do denseField[#denseField + 1] = {x = i * 2, z = -100} end
    for i = 0, 99 do denseField[#denseField + 1] = {x = 200, z = -100 + i * 2} end
    for i = 0, 99 do denseField[#denseField + 1] = {x = 200 - i * 2, z = 100} end
    for i = 0, 99 do denseField[#denseField + 1] = {x = 0, z = 100 - i * 2} end

    fieldDataFn = function(x, z) return x >= 0 and x <= 200 and z >= -100 and z <= 100 end
    local waterVerge = false
    local cropActive = false
    local ownerId = 1
    raycastSurfaceFn = function(x, z) return (waterVerge and x < -3) and 'water' or 'ground' end
    fruitFn = function(x, z)
        if cropActive and x < -0.5 then return 7, 2 end
        return 0, 0
    end
    farmlandOwnerFn = function() return ownerId end

    CpFieldBoundaryGuard.cacheStats.ringHits = 0
    CpFieldBoundaryGuard.cacheStats.ringMisses = 0
    CpFieldBoundaryGuard.cacheStats.staticHits = 0
    CpFieldBoundaryGuard.cacheStats.staticMisses = 0
    CpFieldBoundaryGuard.cacheStats.vergeStaticHits = 0
    CpFieldBoundaryGuard.cacheStats.vergeStaticMisses = 0

    -- Create 10 guards on the same polygons -> 2 ring misses, 18 ring hits!
    local guards = {}
    for i = 1, 10 do
        guards[i] = CpFieldBoundaryGuard(tractor, g, 'smart', denseField, {islandPoly})
    end
    assert(CpFieldBoundaryGuard.cacheStats.ringMisses == 2 and CpFieldBoundaryGuard.cacheStats.ringHits == 18,
            string.format('expected 2 ring misses + 18 hits, got %d / %d',
                    CpFieldBoundaryGuard.cacheStats.ringMisses, CpFieldBoundaryGuard.cacheStats.ringHits))

    -- Pose with rear wings overhanging x < 0 verge (tractor at x = 12, facing +X -> rear wing reaches x = -3.8)
    local edgePose = {x = 12.0, y = 0, t = 0, tTrailer = 0}
    g_updateLoopIndex = 10
    resetCounters()
    local ok1 = guards[1]:checkPose(edgePose)
    assert(ok1 == true, 'clean grass verge must pass on Guard 1')
    local rays1, normals1 = counters.raycastClosest, counters.getTerrainNormal
    assert(rays1 > 0 and normals1 > 0, 'cold verge must query terrain normal & raycast')

    -- Guard 2 on frame 11 over EXACT same verge: static terrain cache MUST eliminate 100% of grid raycasts/normals!
    -- (Note: off-grid exact corners still evaluate dynamically; align pose to grid multiple of 0.75 m!)
    local gridPose = {x = 12.0, y = 0, t = 0, tTrailer = 0}
    g_updateLoopIndex = 11
    resetCounters()
    local ok2 = guards[2]:checkPose(gridPose)
    assert(ok2 == true)
    assert(CpFieldBoundaryGuard.cacheStats.staticHits > 20, 'Guard 2 must hit persistent static cell cache')
    assert(CpFieldBoundaryGuard.cacheStats.vergeStaticHits > 10, 'Guard 2 must hit persistent verge terrain cache')
    assert(counters.raycastClosest < rays1 / 2,
            string.format('cached verge raycasts must drop sharply: cold=%d cached=%d', rays1, counters.raycastClosest))

    -- Standing crop on flat neighbouring ground PASSES in smart mode (both tractor & raised tool),
    -- while farm ownership changes are NEVER cached across frames!
    cropActive = true
    g_updateLoopIndex = 12
    assert(guards[1]:checkPose(gridPose) == true, 'smart mode allows raised rig to borrow flat crop-covered verge')
    assert(guards[3]:checkPose(gridPose) == true, 'new guard sharing static cache allows flat crop-covered verge')
    cropActive = false
    g_updateLoopIndex = 13
    assert(guards[1]:checkPose(gridPose) == true)

    -- Farm ownership lost on frame 14 -> IMMEDIATELY rejected (never cached across frames!)
    ownerId = 2
    g_updateLoopIndex = 14
    local okPerm, hitPerm = guards[1]:checkPose(gridPose)
    assert(okPerm == false and hitPerm and hitPerm.reason == 'field access',
            'lost farmland ownership must immediately reject: ' .. tostring(hitPerm and hitPerm.reason))
    -- Interior pose too:
    local okIntPerm, hitIntPerm = guards[1]:checkPose({x = 60, y = 0, t = 0, tTrailer = 0})
    assert(okIntPerm == false and hitIntPerm and hitIntPerm.reason == 'field access',
            'lost ownership must invalidate interior fieldPermitted on next frame')

    -- Restore ownership on frame 15 -> IMMEDIATELY passes again!
    ownerId = 1
    g_updateLoopIndex = 15
    assert(guards[1]:checkPose(gridPose) == true)
    assert(guards[1]:checkPose({x = 60, y = 0, t = 0, tTrailer = 0}) == true)

    -- Static water hazard cached across guards (0 extra raycasts on Guard 2!),
    -- and standing crop on top of water still reports the real water hazard.
    CpFieldBoundaryGuard.clearCaches()
    waterVerge = true
    local waterG1 = CpFieldBoundaryGuard(tractor, g, 'smart', denseField, {islandPoly})
    local waterG2 = CpFieldBoundaryGuard(tractor, g, 'smart', denseField, {islandPoly})
    g_updateLoopIndex = 16
    local okW1, hitW1 = waterG1:checkPose(gridPose)
    assert(okW1 == false and hitW1 and hitW1.reason == 'water', 'water verge must reject')
    g_updateLoopIndex = 17
    resetCounters()
    local okW2, hitW2 = waterG2:checkPose(gridPose)
    assert(okW2 == false and hitW2 and hitW2.reason == 'water', 'Guard 2 must reject cached water verge')
    cropActive = true
    g_updateLoopIndex = 18
    local okCW, hitCW = waterG2:checkPose(gridPose)
    assert(okCW == false and hitCW and hitCW.reason == 'water', 'cached water hazard must still reject')
    cropActive, waterVerge = false, false

    -- Bounded static cache reset check (never grows unbounded past 16384)
    assert(guards[1].staticBucket.count > 0 and guards[1].staticBucket.count <= 16384)
end)

--------------------------------------------------------------------------------
-- 4. CpFieldBoundaryGuard:checkPoseCoarse accuracy, T-shaped safety & speedup
--------------------------------------------------------------------------------
test('CpFieldBoundaryGuard:checkPoseCoarse matches safety across strict/smart/outside with zero T-shaped false rejections', function()
    resetWorld()
    local tractor = makeStaggeredRipperRig({unfolded = true})
    local g = CpRigSweep.measure(tractor)

    local fieldPoly = {{x = 0, z = -100}, {x = 200, z = -100}, {x = 200, z = 100}, {x = 0, z = 100}}
    local islandPoly = {{x = 80, z = -6}, {x = 88, z = -6}, {x = 88, z = 6}, {x = 80, z = 6}}
    local hazardKind = nil
    fieldDataFn = function(x, z) return x >= 0 and x <= 200 and z >= -100 and z <= 100 end
    terrainHeightFn = function(x, z)
        if hazardKind == 'step' and x < -2.0 then return 1.5 end
        if hazardKind == 'phantomStep' and x >= 4.0 and x <= 8.0 and z <= -2.5 and z >= -5.5 then return 1.5 end
        return 0
    end
    terrainNormalFn = function(x, z)
        if hazardKind == 'slope' and x < -2.0 then return 0.5, 0.85, 0 end
        return 0, 1, 0
    end
    raycastSurfaceFn = function(x, z)
        if hazardKind == 'water' and x < -2.0 then return 'water' end
        return 'ground'
    end

    local strictGuard = CpFieldBoundaryGuard(tractor, g, 'strict', fieldPoly, {islandPoly})
    local smartGuard = CpFieldBoundaryGuard(tractor, g, 'smart', fieldPoly, {islandPoly})
    local outsideGuard = CpFieldBoundaryGuard(tractor, g, 'outside', fieldPoly, {islandPoly})

    -- 4a. Interior O(1) safeReach fast-path
    g_updateLoopIndex = 20
    local interiorPose = {x = 50, y = 0, t = 0, tTrailer = 0}
    assert(strictGuard:checkPoseCoarse(interiorPose) == true)
    assert(smartGuard:checkPoseCoarse(interiorPose) == true)
    assert(outsideGuard:checkPoseCoarse(interiorPose) == true)

    -- 4b. Off-field pose: strict MUST reject, smart passes on clean verge within excursion limit, outside passes
    local vergePose = {x = 12.0, y = 0, t = 0, tTrailer = 0} -- rear wing reaches x = -3.8
    local okS, hitS = strictGuard:checkPoseCoarse(vergePose)
    assert(okS == false and hitS.reason == 'field limit', 'strict coarse must reject off-field')
    assert(smartGuard:checkPoseCoarse(vergePose) == true, 'smart coarse must allow clean verge within limit')
    assert(outsideGuard:checkPoseCoarse(vergePose) == true, 'outside coarse must allow off-field outside islands')

    -- 4c. Island pose: strict MUST reject ('island'); smart & outside pass flat obstacle-free
    --     island grass (restoring vanilla CP island bypass), while real water/slope/step hazards
    --     inside the island MUST STILL reject in smart mode, and allowsWork/allowsContact MUST
    --     STILL strictly reject ('island')!
    local islandPose = {x = 84, y = 0, t = 0, tTrailer = 0}
    local okStrictI, hitStrictI = strictGuard:checkPoseCoarse(islandPose)
    assert(okStrictI == false and hitStrictI and hitStrictI.reason == 'island', 'strict coarse must reject island')
    assert(smartGuard:checkPoseCoarse(islandPose) == true, 'smart coarse must allow flat obstacle-free island rim')
    assert(outsideGuard:checkPoseCoarse(islandPose) == true, 'outside coarse must allow flat obstacle-free island rim')
    assert(smartGuard:contains(84, 0) == false, 'contains must still exclude island interior')
    local savedFieldFnI = fieldDataFn
    fieldDataFn = function(x, z)
        return x >= 0 and x <= 200 and z >= -100 and z <= 100 and not (x >= 80 and x <= 88 and z >= -6 and z <= 6)
    end
    local awOk, awWhy = smartGuard:allowsWork(84, 0)
    assert(awOk == false and awWhy == 'outside', 'allowsWork must still reject non-field island')
    local acOk, acWhy = smartGuard:allowsContact(84, 0)
    assert(acOk == false and acWhy == 'island', 'allowsContact must still strictly reject island')
    fieldDataFn = savedFieldFnI
    -- Real water/slope/step inside island MUST STILL reject in smart mode!
    for _, case in ipairs({{'water', 'water'}, {'slope', 'slope'}, {'step', 'terrain step'}}) do
        CpFieldBoundaryGuard.clearCaches()
        local savedH, savedN, savedR = terrainHeightFn, terrainNormalFn, raycastSurfaceFn
        if case[1] == 'water' then
            raycastSurfaceFn = function(x, z) return (x >= 80 and x <= 88 and z >= -6 and z <= 6) and 'water' or 'ground' end
        elseif case[1] == 'slope' then
            terrainNormalFn = function(x, z) if x >= 80 and x <= 88 and z >= -6 and z <= 6 then return 0.5, 0.85, 0 end return 0, 1, 0 end
        else
            terrainHeightFn = function(x, z) return (x >= 80 and x <= 84.5 and z >= -6 and z <= 6) and 1.5 or 0 end
        end
        local grdI = CpFieldBoundaryGuard(tractor, g, 'smart', fieldPoly, {islandPoly})
        local okIH, hitIH = grdI:checkPoseCoarse(islandPose)
        assert(okIH == false and hitIH and hitIH.reason == case[2],
                'smart coarse must still reject ' .. case[2] .. ' inside island, got ' .. tostring(hitIH and hitIH.reason))
        terrainHeightFn, terrainNormalFn, raycastSurfaceFn = savedH, savedN, savedR
    end
    CpFieldBoundaryGuard.clearCaches()

    -- 4d. Smart excursion limit: rear wing 20 m off field -> MUST reject!
    local farOffPose = {x = -5.0, y = 0, t = 0, tTrailer = 0}
    local okFar, hitFar = smartGuard:checkPoseCoarse(farOffPose)
    assert(okFar == false and hitFar and hitFar.reason == 'excursion limit',
            'smart coarse must reject excursion limit: ' .. tostring(hitFar and hitFar.reason))

    -- 4e. Static terrain hazards (water, slope, terrain step) in smart mode -> MUST reject!
    for _, case in ipairs({{'water', 'water'}, {'slope', 'slope'}, {'step', 'terrain step'}}) do
        CpFieldBoundaryGuard.clearCaches()
        hazardKind = case[1]
        local grd = CpFieldBoundaryGuard(tractor, g, 'smart', fieldPoly, {islandPoly})
        local okH, hitH = grd:checkPoseCoarse(vergePose)
        assert(okH == false and hitH and hitH.reason == case[2],
                'smart coarse must reject ' .. case[2] .. ', got ' .. tostring(hitH and hitH.reason))
    end
    hazardKind = nil
    CpFieldBoundaryGuard.clearCaches()

    -- 4f. T-shaped staggered rig ZERO phantom-corner false rejections!
    -- Place an island in the EMPTY air beside the narrow drawbar (tractor at x = 25, z = 0 facing +X:
    -- drawbar spans x = 18.7..22.4, z = -0.7..0.7; rear wing spans x = 9.0..16.5, z = -4.7..4.7.
    -- Empty front-left air corner of union envelope is x = 19.0..21.5, z = -4.2..-2.0!)
    local phantomIsland = {{x = 19.2, z = -4.0}, {x = 21.2, z = -4.0}, {x = 21.2, z = -2.2}, {x = 19.2, z = -2.2}}
    local tGuardStrict = CpFieldBoundaryGuard(tractor, g, 'strict', fieldPoly, {phantomIsland})
    local tPose = {x = 25.0, y = 0, t = 0, tTrailer = 0}
    assert(tGuardStrict:checkPose(tPose) == true, 'full checkPose must pass T-shaped rig beside phantom-corner island')
    assert(tGuardStrict:checkPoseCoarse(tPose) == true, 'checkPoseCoarse must NOT falsely reject T-shaped rig via empty envelope air!')

    -- Move island onto actual rear wing corner -> BOTH checkPose and checkPoseCoarse MUST reject
    -- in strict mode AND in smart mode when the island contains a real water hazard!
    local realWingIsland = {{x = 9.0, z = -4.8}, {x = 11.5, z = -4.8}, {x = 11.5, z = -2.2}, {x = 9.0, z = -2.2}}
    local tGuardHit = CpFieldBoundaryGuard(tractor, g, 'strict', fieldPoly, {realWingIsland})
    assert(tGuardHit:checkPose(tPose) == false)
    assert(tGuardHit:checkPoseCoarse(tPose) == false, 'strict checkPoseCoarse must reject island on actual rear wing')
    local savedRay = raycastSurfaceFn
    raycastSurfaceFn = function(x, z) return (x >= 9.0 and x <= 11.5 and z >= -4.8 and z <= -2.2) and 'water' or 'ground' end
    CpFieldBoundaryGuard.clearCaches()
    local tGuardSmartWater = CpFieldBoundaryGuard(tractor, g, 'smart', fieldPoly, {realWingIsland})
    assert(tGuardSmartWater:checkPose(tPose) == false)
    assert(tGuardSmartWater:checkPoseCoarse(tPose) == false, 'smart checkPoseCoarse must reject water island on actual rear wing')
    raycastSurfaceFn = savedRay
    CpFieldBoundaryGuard.clearCaches()

    -- 4g. Off-grid strict-subset edge cases (audit regressions #72 cases 1a, 1b, 2, 3):
    -- Case 1a: off-grid tractor center at x = -0.45 on clear verge with water at x <= -0.65
    -- (nearest grid cell gx = -0.75 is in water, while box spans [-0.60..+0.50] clear of water).
    local savedFruitFn, savedFieldFn, savedRayFn = fruitFn, fieldDataFn, raycastSurfaceFn
    local compactGeom = {
        margin = 0, reach = 4, turnRadius = 6, hitchX = 0, hitchZ = 0,
        boxes = {{part = 'tractor', front = 0.95, back = -0.15, left = 0.6, right = -0.6}},
        fixed = {{part = 'tractor', front = 0.95, back = -0.15, left = 0.6, right = -0.6}},
        trailing = {},
    }
    raycastSurfaceFn = function(x) return (x <= -0.65) and 'water' or 'ground' end
    CpFieldBoundaryGuard.clearCaches()
    g_updateLoopIndex = 21
    local offGridGuard = CpFieldBoundaryGuard(tractor, compactGeom, 'smart', fieldPoly, {})
    local p1a = {x = -0.45, y = 0, t = 0, tTrailer = 0} -- box x in [-0.60..+0.50], clear of water <= -0.65!
    assert(offGridGuard:checkPose(p1a) == true, 'case 1a full checkPose must pass')
    assert(offGridGuard:checkPoseCoarse(p1a) == true, 'case 1a checkPoseCoarse must NOT falsely reject off-grid clear center')

    -- Case 1b: off-grid tractor center at x = -0.10: standing crop PASSES for tractor wheels in smart mode,
    -- while real water at x < 0 MUST STILL reject even when snapped gx = 0 is field!
    raycastSurfaceFn = savedRayFn
    fruitFn = function(x) return (x < 0) and 7 or 0, (x < 0) and 2 or 0 end
    CpFieldBoundaryGuard.clearCaches()
    g_updateLoopIndex = 22
    local p1b = {x = -0.10, y = 0, t = 0, tTrailer = 0}
    assert(offGridGuard:checkPose(p1b) == true, 'smart tractor wheels may borrow flat crop-covered ground')
    assert(offGridGuard:checkPoseCoarse(p1b) == true, 'smart coarse tractor wheels may borrow flat crop-covered ground')
    raycastSurfaceFn = function(x) return (x < 0) and 'water' or 'ground' end
    CpFieldBoundaryGuard.clearCaches()
    g_updateLoopIndex = 220
    assert(offGridGuard:checkPose(p1b) == false, 'case 1b full checkPose must reject tractor center in water')
    assert(offGridGuard:checkPoseCoarse(p1b) == false, 'case 1b checkPoseCoarse must reject tractor center in water even when gx=0 is field')
    raycastSurfaceFn = savedRayFn

    -- Case 2: thin work bar [-0.60..-0.10] on clear verge (no 0.75 m grid line inside) with water at x <= -0.65.
    local thinBarGeom = {
        margin = 0, reach = 6, turnRadius = 6, hitchX = 0, hitchZ = 0,
        boxes = {
            {part = 'tractor', front = 3.0, back = 1.0, left = 1.0, right = -1.0},
            {part = 'tool', front = -0.10, back = -0.60, left = 2.0, right = -2.0},
        },
        fixed = {
            {part = 'tractor', front = 3.0, back = 1.0, left = 1.0, right = -1.0},
            {part = 'tool', front = -0.10, back = -0.60, left = 2.0, right = -2.0},
        },
        trailing = {},
    }
    raycastSurfaceFn = function(x) return (x <= -0.65) and 'water' or 'ground' end
    CpFieldBoundaryGuard.clearCaches()
    g_updateLoopIndex = 23
    local thinGuard = CpFieldBoundaryGuard(tractor, thinBarGeom, 'smart', fieldPoly, {})
    local p2 = {x = 0.0, y = 0, t = 0, tTrailer = 0}
    assert(thinGuard:checkPose(p2) == true, 'case 2 full checkPose must pass clear thin bar')
    assert(thinGuard:checkPoseCoarse(p2) == true, 'case 2 checkPoseCoarse must NOT falsely reject clear thin bar via exterior gx=-0.75')
    raycastSurfaceFn = savedRayFn

    -- Case 3: strict mode 0.01 m shrink consistency (field edge x=-0.745, box back=-0.751 -> shrunk -0.741 inside!).
    local strictField = {{x = -0.745, z = -50}, {x = 50, z = -50}, {x = 50, z = 50}, {x = -0.745, z = 50}}
    fieldDataFn = function(x, z) return x >= -0.745 and x <= 50 and z >= -50 and z <= 50 end
    fruitFn = function() return 0, 0 end
    local strictBoxGeom = {
        margin = 0, reach = 4, turnRadius = 6, hitchX = 0, hitchZ = 0,
        boxes = {{part = 'tractor', front = 1.249, back = -0.751, left = 1.0, right = -1.0}},
        fixed = {{part = 'tractor', front = 1.249, back = -0.751, left = 1.0, right = -1.0}},
        trailing = {},
    }
    CpFieldBoundaryGuard.clearCaches()
    g_updateLoopIndex = 24
    local strictShrinkGuard = CpFieldBoundaryGuard(tractor, strictBoxGeom, 'strict', strictField, {})
    local p3 = {x = 0, y = 0, t = 0, tTrailer = 0}
    assert(strictShrinkGuard:checkPose(p3) == true, 'case 3 full checkPose must pass with 0.01 m strict shrink')
    assert(strictShrinkGuard:checkPoseCoarse(p3) == true, 'case 3 checkPoseCoarse must match strict 0.01 m shrink')

    fruitFn, fieldDataFn = savedFruitFn, savedFieldFn
end)

--------------------------------------------------------------------------------
-- 5. CpFieldMotionGuard zero periodic rebuilds + 2-frame far-horizon smoothing
--------------------------------------------------------------------------------
test('CpFieldMotionGuard reuses sweep across >2s unchanged driving, rebuilds on real change, and smooths far horizon', function()
    resetWorld()
    local tractor, tool = makeStaggeredRipperRig({unfolded = true})
    local origInit = CpRigSweep.init
    local initCount = 0
    CpRigSweep.init = function(self, ...)
        initCount = initCount + 1
        return origInit(self, ...)
    end
    local wps = {}
    for i = 1, 20 do wps[i] = {x = 0, z = (i - 1) * 5} end
    local course = {
        getNumberOfWaypoints = function() return #wps end,
        getWaypointPosition = function(_, i) return wps[i].x, 0, wps[i].z end,
        isReverseAt = no, switchingDirectionAt = no, isTemporary = no, isTurnStartAtIx = no,
    }
    local s = {
        vehicle = tractor, frozen = false, isBeingHeld = no,
        ppc = {getCourse = function() return course end, isReversing = no, getRelevantWaypointIx = function() return 2 end},
        proximityController = {lastContact = nil},
        setMaxSpeed = noop, debug = noop,
    }
    local guard = CpFieldMotionGuard(s)
    tractor.lastSpeedReal = 0.0045 -- 4.5 m/s -> horizon = 11.5 m, nearHorizon = 8.35 m

    -- 5a. Over 10 seconds of steady driving (40 probes), CpRigSweep is built ONCE, not 5+ times!
    g_time = 1000
    assert(guard:update(true, false, nil, false) == false)
    local firstSweep = guard.sweep
    assert(initCount == 1 and firstSweep ~= nil)
    assert(guard.pendingFarProbe ~= nil, 'clean forward driving with horizon > nearHorizon + 1 must split far probe')

    -- Next frame (+16 ms): finishes far horizon smoothly!
    g_time = g_time + 16
    assert(guard:update(true, false, nil, false) == false)
    assert(guard.pendingFarProbe == nil, 'next frame must consume pending far probe')

    for step = 1, 40 do
        g_time = g_time + 260
        assert(guard:update(true, false, nil, false) == false)
    end
    assert(initCount == 1 and guard.sweep == firstSweep,
            'unchanged rig over 10 s must NOT rebuild CpRigSweep, initCount=' .. tostring(initCount))

    -- 5b. Real rig change (fold) -> next refresh detects geometry change and rebuilds ONCE!
    tool._unfolded = false
    tool.spec_foldable.foldAnimTime = 0.0
    g_time = g_time + 1200
    assert(guard:update(true, false, nil, false) == false)
    assert(initCount == 2 and guard.sweep ~= firstSweep, 'real fold change must rebuild sweep once')

    -- Restore unfolded & verify far-horizon obstacle at 10.5 m is caught on Frame 2, while near obstacle at 5 m is caught on Frame 1!
    tool._unfolded = true
    tool.spec_foldable.foldAnimTime = 1.0
    g_time = g_time + 1200
    guard:reset()
    -- Tractor nose is at z = +3.5; obstacle at z = 14.0 -> hit at ~10.5 m (between nearHorizon 8.35 m and horizon 11.5 m)
    addWorldObstacle(-1.0, 1.0, 0.3, 2.5, 13.8, 14.2, {name = 'farTrunk'})
    assert(guard:update(true, false, nil, false) == false)
    assert(guard.hit == nil and guard.pendingFarProbe ~= nil, 'Frame 1 clears nearHorizon and schedules far continuation')
    g_time = g_time + 16
    assert(guard:update(true, false, nil, false) == false)
    assert(guard.hit ~= nil and guard.hit.kind == 'stationary', 'Frame 2 continuation must detect far obstacle at ~10.5 m')

    -- Near obstacle at z = 8.0 (~4.5 m ahead, inside nearHorizon) -> caught IMMEDIATELY on Frame 1!
    guard:reset()
    addWorldObstacle(-1.0, 1.0, 0.3, 2.5, 7.8, 8.2, {name = 'nearTrunk'})
    g_time = g_time + 300
    assert(guard:update(true, false, nil, false) == false)
    assert(guard.hit ~= nil and guard.pendingFarProbe == nil, 'near obstacle must be caught immediately on Frame 1')

    CpRigSweep.init = origInit
end)

--------------------------------------------------------------------------------
-- 6. sharedSweep reuse in CpCornerApproach.inspect & limitWorkStartApproach
--------------------------------------------------------------------------------
test('CpCornerApproach.inspect and limitWorkStartApproach reuse sharedSweep across 20 candidates (1 creation vs 40)', function()
    resetWorld()
    local tractor = makeStaggeredRipperRig({unfolded = true})
    local fieldPoly = {{x = -50, z = -50}, {x = 250, z = -50}, {x = 250, z = 250}, {x = -50, z = 250}}
    local islandPoly = {{x = 12, z = 95}, {x = 20, z = 95}, {x = 20, z = 105}, {x = 12, z = 105}}
    tractor.cpGetFieldPolygon = function() return fieldPoly end
    tractor.cpGetIslandPolygons = function() return {islandPoly} end
    tractor.cpGetFieldPosition = function() return 10, 10 end

    local origInit = CpRigSweep.init
    local initCount, resetCount = 0, 0
    CpRigSweep.init = function(self, ...)
        initCount = initCount + 1
        return origInit(self, ...)
    end
    local origReset = CpRigSweep.reset
    CpRigSweep.reset = function(self, ...)
        resetCount = resetCount + 1
        return origReset(self, ...)
    end

    local turnOnFieldVal = true
    local wps = {}
    for i = 1, 25 do
        local z = i * 6
        wps[i] = {x = 0, z = z, getPosition = function(self) return self.x, 0, self.z end}
    end
    local course = {getWaypoint = function(_, i) return wps[i] end, getNumberOfWaypoints = function() return #wps end}
    local s = {
        vehicle = tractor,
        settings = {turnOnField = {getValue = function() return turnOnFieldVal end}},
        frontMarkerDistance = -5.2, backMarkerDistance = -15.8,
        workWidth = 9.0, turningRadius = 10.0,
        fieldWorkCourse = course,
        turnContext = {turnEndWpIx = 1, turnEndWp = wps[1]},
        recovery = {rejoin = {corner = {}}},
        getImplementLowerEarly = yes,
        isTurnOnFieldActive = function() return turnOnFieldVal end,
    }
    setmetatable(s, {__index = AIDriveStrategyCourse})

    -- Create ONE sharedSweep and evaluate 20 candidates via BOTH inspect & limitWorkStartApproach!
    local sharedSweep = CpRigSweep(tractor, true)
    assert(initCount == 1)
    for i = 3, 22 do
        local candNode = makeNode(0, 0, i * 6, 0)
        local m = CpCornerApproach.inspect(s, candNode, i, nil, sharedSweep)
        assert(m and m.sweep == sharedSweep and m.pull == true, 'candidate ' .. i .. ' must reuse sharedSweep')
        local clear = s:limitWorkStartApproach(candNode, -12, sharedSweep)
        assert(clear == -12, 'limitWorkStartApproach must reuse sharedSweep cleanly')
    end
    assert(initCount == 1, '20 candidates x 2 calls must create ONLY 1 CpRigSweep, got ' .. tostring(initCount))
    assert(resetCount >= 40, 'sharedSweep:reset() must be called on every reused inspect/limit call, got ' .. tostring(resetCount))

    -- Permissive 'outside' mode: sharedSweep with stayOnField=false must lazily attach 'outside' boundary guard and still block islands!
    turnOnFieldVal = false
    local outsideSweep = CpRigSweep(tractor, false)
    assert(outsideSweep.boundary == nil)
    local islandTarget = makeNode(16, 0, 105, 0) -- island spans x=12..20, z=95..105
    local mOut = CpCornerApproach.inspect(s, islandTarget, 10, nil, outsideSweep)
    assert(outsideSweep.boundary ~= nil and outsideSweep.boundary.mode == 'outside',
            'inspect must attach outside boundary guard onto sharedSweep when missing')
    assert(mOut.sweep == outsideSweep)

    -- Mismatched stayOnField must NOT reuse wrong sweep!
    turnOnFieldVal = true
    local beforeMismatch = initCount
    local mMismatch = CpCornerApproach.inspect(s, makeNode(0, 0, 30, 0), 5, nil, outsideSweep)
    assert(initCount == beforeMismatch + 1 and mMismatch.sweep ~= outsideSweep,
            'mismatched stayOnField must safely fall back to fresh CpRigSweep')

    CpRigSweep.init = origInit
    CpRigSweep.reset = origReset
end)

--------------------------------------------------------------------------------
-- 7. CpFieldWorkCoverage:observe() hot-path makeBands / allocation reduction
--------------------------------------------------------------------------------
test('CpFieldWorkCoverage:observe skips redundant makeBands on steady straight driving while invalidating on real shifts', function()
    resetWorld()
    local tractor, tool = makeStaggeredRipperRig({unfolded = true})
    local ledger = CpFieldWorkCoverage(tractor, {}, 9.0)
    local origMakeBands = CpFieldWorkCoverage.makeBands
    local makeBandsCalls = 0
    CpFieldWorkCoverage.makeBands = function(...)
        makeBandsCalls = makeBandsCalls + 1
        return origMakeBands(...)
    end

    g_time = 1000
    g_currentMission.time = 1000
    -- 200 straight 0.25 m steps (50 m of steady straight WORKING)
    for step = 1, 200 do
        g_time = g_time + 60
        g_currentMission.time = g_time
        nodes[tractor.rootNode].z = step * 0.25
        for _, area in ipairs(tool.spec_workArea.workAreas) do
            area.lastProcessingTime = g_time
        end
        ledger:observe()
    end
    assert(makeBandsCalls == 1, '200 steady straight observe() steps must call makeBands ONLY ONCE, got ' .. tostring(makeBandsCalls))
    local f1, b1 = ledger:getWorkingExtents()
    assert(f1 and b1 and f1 > b1)

    -- Partial-contact frame while fullContact profile already exists -> must keep fullContact and NOT call makeBands!
    local partialArea = tool.spec_workArea.workAreas[3]
    tool.getIsWorkAreaProcessing = function(_, a) return a ~= partialArea end
    g_time = g_time + 60
    g_currentMission.time = g_time
    nodes[tractor.rootNode].z = 201 * 0.25
    ledger:observe()
    assert(makeBandsCalls == 1 and ledger.profile and ledger.profile.fullContact == true,
            'partial-contact frame with existing fullContact profile must skip makeBands')
    tool.getIsWorkAreaProcessing = yes

    -- Real geometry shift (tool yaw 2 deg inside straight 3 deg window) -> MUST detect shift and recompute makeBands!
    nodes[tool.rootNode].yaw = math.rad(2.0)
    g_time = g_time + 60
    g_currentMission.time = g_time
    nodes[tractor.rootNode].z = 202 * 0.25
    for _, area in ipairs(tool.spec_workArea.workAreas) do area.lastProcessingTime = g_time end
    ledger:observe()
    assert(makeBandsCalls == 2, 'real tool yaw shift must trigger makeBands update, got ' .. tostring(makeBandsCalls))

    CpFieldWorkCoverage.makeBands = origMakeBands
end)

--------------------------------------------------------------------------------
-- 8. Quantitative Performance Benchmarks
--------------------------------------------------------------------------------
local function bench(label, fn)
    local t0 = os.clock()
    local info = fn()
    local ms = (os.clock() - t0) * 1000
    print(string.format('[BENCH] %-48s %7.2f ms  %s', label, ms, info or ''))
    return ms
end

resetWorld()
local bTractor = makeStaggeredRipperRig({unfolded = true})
local denseField = {}
for i = 0, 199 do denseField[#denseField + 1] = {x = i, z = -100} end
for i = 0, 199 do denseField[#denseField + 1] = {x = 200, z = -100 + i} end
for i = 0, 199 do denseField[#denseField + 1] = {x = 200 - i, z = 100} end
for i = 0, 199 do denseField[#denseField + 1] = {x = 0, z = 100 - i} end
local bIsland = makePolygon(100, 0, 8, 8, 80)
fieldDataFn = function(x, z) return x >= 0 and x <= 200 and z >= -100 and z <= 100 end

-- Bench 1: CpRigSweep.measure cold vs cached (200 calls)
local bMeasureCold = bench('CpRigSweep.measure x200 COLD (forced invalidate)', function()
    for i = 1, 200 do
        bTractor.workWidthVal = 9.0 + (i % 2) * 0.1
        CpRigSweep.measure(bTractor)
    end
    bTractor.workWidthVal = 9.0
    return '(200 scene walks)'
end)
CpRigSweep.measure(bTractor) -- warm
local bMeasureHot = bench('CpRigSweep.measure x200 CACHED (hit)', function()
    resetCounters()
    for _ = 1, 200 do CpRigSweep.measure(bTractor) end
    return string.format('(getChildAt=%d, terrainH=%d)', counters.getChildAt, counters.getTerrainHeight)
end)

-- Bench 2: 20 m forward lookAhead overlapBox calls (broadphase vs exact)
local bSweep = CpRigSweep(bTractor, false)
local bWps = {}
for i = 1, 10 do bWps[i] = {x = 0, z = (i - 1) * 5} end
local bPpc = {
    getCourse = function()
        return {
            getNumberOfWaypoints = function() return #bWps end,
            getWaypointPosition = function(_, i) return bWps[i].x, 0, bWps[i].z end,
            isReverseAt = no, switchingDirectionAt = no, isTemporary = no, isTurnStartAtIx = no,
        }
    end,
    isReversing = no, getRelevantWaypointIx = function() return 2 end,
}
bSweep.constraints.collisionDetector.disableBroadphase = true
resetCounters()
bSweep:lookAhead(bPpc, 20)
local exactLookCalls = counters.overlapBox
bSweep.constraints.collisionDetector.disableBroadphase = false
resetCounters()
bSweep:lookAhead(bPpc, 20)
local broadLookCalls = counters.overlapBox
assert(broadLookCalls * 2.5 <= exactLookCalls, 'broadphase must cut 20 m lookAhead overlapBox calls by >= 2.5x')
print(string.format('[BENCH] %-48s %d -> %d overlapBox calls (%.2fx fewer)',
        '20m lookAhead open-field overlapBox calls', exactLookCalls, broadLookCalls, exactLookCalls / broadLookCalls))

-- Bench 3: CpFieldBoundaryGuard 1,000 edge poses: full checkPose vs checkPoseCoarse
local bGeom = CpRigSweep.measure(bTractor)
local bGuard = CpFieldBoundaryGuard(bTractor, bGeom, 'smart', denseField, {bIsland})
local edgePoses = {}
for i = 1, 1000 do
    edgePoses[i] = {x = 10 + (i % 8) * 0.5, y = -20 + (i % 40), t = ((i % 7) - 3) * 0.1, tTrailer = ((i % 5) - 2) * 0.08}
end
g_updateLoopIndex = 100
local fullMs = bench('CpFieldBoundaryGuard:checkPose x1000 (edge)', function()
    for i = 1, 1000 do assert(bGuard:checkPose(edgePoses[i]) == true) end
end)
g_updateLoopIndex = 101
local coarseMs = bench('CpFieldBoundaryGuard:checkPoseCoarse x1000 (edge)', function()
    for i = 1, 1000 do assert(bGuard:checkPoseCoarse(edgePoses[i]) == true) end
end)
assert(coarseMs * 5 <= fullMs, 'checkPoseCoarse must be >= 5x faster than full checkPose on edge poses')
print(string.format('[BENCH] %-48s %.1fx speedup (full %.2f ms -> coarse %.2f ms)',
        'checkPoseCoarse vs checkPose (1000 edge poses)', fullMs / math.max(coarseMs, 0.01), fullMs, coarseMs))

-- Bench 4: 1000 interior poses checkPoseCoarse (O(1) safeReach fast-path)
local intPoses = {}
for i = 1, 1000 do intPoses[i] = {x = 40 + (i % 20), y = -30 + (i % 30), t = 0, tTrailer = 0} end
g_updateLoopIndex = 102
bench('CpFieldBoundaryGuard:checkPoseCoarse x1000 (int)', function()
    for i = 1, 1000 do assert(bGuard:checkPoseCoarse(intPoses[i]) == true) end
end)

-- Bench 5: 20-candidate CpCornerApproach.inspect + limitWorkStartApproach (unshared vs sharedSweep)
local bTractor5 = makeStaggeredRipperRig({unfolded = true, x = 50, z = -60})
bTractor5.cpGetFieldPolygon = function() return denseField end
bTractor5.cpGetIslandPolygons = function() return {bIsland} end
bTractor5.cpGetFieldPosition = function() return 50, 0 end
local bCourseWps = {}
for i = 1, 25 do bCourseWps[i] = {x = 50, z = -60 + i * 6, getPosition = function(self) return self.x, 0, self.z end} end
local bStrat = setmetatable({
    vehicle = bTractor5,
    settings = {turnOnField = {getValue = yes}},
    frontMarkerDistance = -5.2, backMarkerDistance = -15.8,
    workWidth = 9.0, turningRadius = 10.0,
    fieldWorkCourse = {getWaypoint = function(_, i) return bCourseWps[i] end, getNumberOfWaypoints = function() return #bCourseWps end},
    turnContext = {turnEndWpIx = 1, turnEndWp = bCourseWps[1]},
    recovery = {rejoin = {corner = {}}},
    getImplementLowerEarly = yes, isTurnOnFieldActive = yes,
}, {__index = AIDriveStrategyCourse})
local candNodes = {}
for i = 3, 22 do candNodes[i] = makeNode(50, 0, -60 + i * 6, 0) end
bench('20-cand inspect+limit UNSHARED (40 CpRigSweep)', function()
    for i = 3, 22 do
        CpCornerApproach.inspect(bStrat, candNodes[i], i, nil)
        bStrat:limitWorkStartApproach(candNodes[i], -12)
    end
end)
local bShared = CpRigSweep(bTractor5, true)
bench('20-cand inspect+limit SHARED (1 CpRigSweep)', function()
    for i = 3, 22 do
        CpCornerApproach.inspect(bStrat, candNodes[i], i, nil, bShared)
        bStrat:limitWorkStartApproach(candNodes[i], -12, bShared)
    end
end)

print(string.format('Fieldwork perf & cache: %d tests passed', passed))
