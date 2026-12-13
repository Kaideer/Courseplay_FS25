-- Lua 5.1, run from the repository root.
-- Regression suite for CpRigSweep generic 3D height bounds & compact multi-part
-- segmentation across FS25 tractors, drawbars, folding/non-folding implements,
-- tall hoppers/sprayers, protruding wheels, AI markers, CpFieldBoundaryGuard,
-- CpArcWorkCheck.contactEnvelope, and CpSmartTurnEntry.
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
-- Minimal 3D FS25 scene graph & exact oriented-box 3D physics world
--------------------------------------------------------------------------------
local nodes = {}
local nextNodeId = 100
local terrainHeightFn = function() return 0 end
local worldObstacles = {}
local recordedBoxes = {}

local function resetScene(terrainFn)
    nodes = {}
    nextNodeId = 100
    worldObstacles = {}
    recordedBoxes = {}
    terrainHeightFn = terrainFn or function() return 0 end
    if PathfinderUtil then PathfinderUtil.helperNode = nil end
end

local function makeNode(x, y, z, yaw, opts)
    opts = opts or {}
    nextNodeId = nextNodeId + 1
    local id = nextNodeId
    nodes[id] = {
        id = id, x = x or 0, y = y or 0, z = z or 0, yaw = yaw or 0,
        parent = opts.parent,
        children = {},
        classId = opts.classId,
        rigidBodyType = opts.rigidBodyType,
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
    if not n.parent then
        return n.x, n.y, n.z, n.yaw or 0
    end
    local px, py, pz, pyaw = worldTransform(n.parent)
    local s, c = math.sin(pyaw), math.cos(pyaw)
    local wx = px + n.x * c + n.z * s
    local wy = py + n.y
    local wz = pz - n.x * s + n.z * c
    return wx, wy, wz, pyaw + (n.yaw or 0)
end

function entityExists(id)
    return type(id) == 'number' and nodes[id] ~= nil
end

function getWorldTranslation(id)
    local wx, wy, wz = worldTransform(id)
    return wx, wy, wz
end

function getWorldRotation(id)
    local _, _, _, yaw = worldTransform(id)
    return 0, yaw, 0
end

function setTranslation(id, x, y, z)
    local n = nodes[id]
    n.x, n.y, n.z = x, y, z
end

function setRotation(id, _, yaw, _)
    nodes[id].yaw = yaw or 0
end

function localRotationToWorld(id, _, yaw, _)
    local _, _, _, pyaw = worldTransform(id)
    return 0, pyaw + (yaw or 0), 0
end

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

function getParent(id)
    local n = nodes[id]
    return n and n.parent or 0
end

function getNumOfChildren(id)
    local n = nodes[id]
    return n and #n.children or 0
end

function getChildAt(id, index)
    local n = nodes[id]
    return n and n.children[index + 1] or 0
end

ClassIds = {
    SHAPE = 1,
    TRANSFORM_GROUP = 2,
    TERRAIN_TRANSFORM_GROUP = 3,
}

RigidBodyType = {
    NONE = 0,
    STATIC = 1,
    DYNAMIC = 2,
    KINEMATIC = 3,
    COMPOUND_CHILD = 4,
}

function getHasClassId(id, classId)
    local n = nodes[id]
    return n ~= nil and n.classId == classId
end

function getRigidBodyType(id)
    local n = nodes[id]
    return n and n.rigidBodyType or nil
end

function getIsTrigger(id)
    local n = nodes[id]
    return n ~= nil and n.isTrigger == true
end

function getTerrainHeightAtWorldPos(_, x, _, z)
    return terrainHeightFn(x, z)
end

function getTerrainNormalAtWorldPos()
    return 0, 1, 0
end

function raycastClosest(_, _, _, _, _, _, _, _, owner)
    if owner then owner.surface = 'ground' end
end

-- Exact 3D OBB (yaw-rotated box) vs world AABB obstacle intersection.
local function obbIntersectsAabb(cx, cy, cz, yaw, hx, hy, hz, obs)
    -- Vertical axis separation
    if cy + hy < obs.minY or cy - hy > obs.maxY then return false end
    -- Horizontal 2D SAT between yaw-rotated OBB and world AABB
    local ocx, ocz = (obs.minX + obs.maxX) / 2, (obs.minZ + obs.maxZ) / 2
    local ohx, ohz = (obs.maxX - obs.minX) / 2, (obs.maxZ - obs.minZ) / 2
    local dx, dz = ocx - cx, ocz - cz
    local s, c = math.sin(yaw), math.cos(yaw)
    -- Local +X axis = (c, -s), local +Z axis = (s, c)
    local absC, absS = math.abs(c), math.abs(s)
    -- Test world X and Z axes
    if math.abs(dx) > hx * absC + hz * absS + ohx then return false end
    if math.abs(dz) > hx * absS + hz * absC + ohz then return false end
    -- Test OBB local X and Z axes
    local projX = dx * c - dz * s
    local projZ = dx * s + dz * c
    if math.abs(projX) > hx + ohx * absC + ohz * absS then return false end
    if math.abs(projZ) > hz + ohx * absS + ohz * absC then return false end
    return true
end

function overlapBox(cx, cy, cz, rx, ry, rz, hx, hy, hz, cbName, cbObj)
    table.insert(recordedBoxes, {
        cx = cx, cy = cy, cz = cz, yaw = ry or 0,
        hx = hx, hy = hy, hz = hz,
        minY = cy - hy, maxY = cy + hy,
        part = cbObj and cbObj.part,
    })
    for _, obs in ipairs(worldObstacles) do
        if obbIntersectsAabb(cx, cy, cz, ry or 0, hx, hy, hz, obs) then
            cbObj[cbName](cbObj, obs.id)
        end
    end
end

local function addWorldObstacle(minX, maxX, minY, maxY, minZ, maxZ, opts)
    opts = opts or {}
    local id = makeNode((minX + maxX) / 2, (minY + maxY) / 2, (minZ + maxZ) / 2, 0, {
        classId = ClassIds.SHAPE,
        rigidBodyType = opts.rigidBodyType or RigidBodyType.STATIC,
        name = opts.name or 'obstacle',
    })
    table.insert(worldObstacles, {
        id = id, minX = minX, maxX = maxX, minY = minY, maxY = maxY, minZ = minZ, maxZ = maxZ,
    })
    return id
end

--------------------------------------------------------------------------------
-- Load production modules
--------------------------------------------------------------------------------
dofile('scripts/CpObject.lua')
dofile('scripts/util/CpMathUtil.lua')

CpDebug = {isChannelActive = no}
CpUtil = {
    debugVehicle = noop,
    infoVehicle = noop,
    debugImplement = noop,
    getName = function(o) return o and o.name or 'vehicle' end,
    getDefaultCollisionFlags = function() return 1 end,
    createNode = function(name, x, z, yaw)
        return makeNode(x or 0, 0, z or 0, yaw or 0, {classId = ClassIds.TRANSFORM_GROUP, name = name})
    end,
}
Logger = CpObject()
Logger.level = {debug = 1}
function Logger:init() end
function Logger:debug() end

MathUtil = {
    getPointPointDistance = function(x1, z1, x2, z2)
        return math.sqrt((x2 - x1) ^ 2 + (z2 - z1) ^ 2)
    end,
    getYRotationFromDirection = function(dx, dz) return math.atan2(dx, dz) end,
    getDirectionFromYRotation = function(yRot) return math.sin(yRot), math.cos(yRot) end,
}

CollisionFlag = {TERRAIN = 1, WATER = 2, ROAD = 4, TRAFFIC_VEHICLE = 8, AI_BLOCKING = 16, PLAYER = 32}
FruitType = {UNKNOWN = 0, GRASS = 1, MEADOW = 2}
WorkAreaType = {
    DEFAULT = 1, PLOW = 2, CULTIVATOR = 3, SOWINGMACHINE = 4, SPRAYER = 5,
    MOWER = 6, ROLLER = 7, WEEDER = 8, STONEPICKER = 9,
    AUXILIARY = 10, RIDGEMARKER = 11, COMBINESWATH = 12, COMBINECHOPPER = 13,
}

g_time, g_updateLoopIndex = 1000, 1
local cropFn = function() return 0, 0 end
local fieldDataFn = function() return true end
g_currentMission = {
    terrainRootNode = 1,
    terrainSize = 2048,
    nodeToObject = {},
    accessHandler = {canFarmAccessOtherId = yes},
}
g_farmlandManager = {
    getFarmlandIdAtWorldPosition = function() return 1 end,
    getFarmlandOwner = function() return 1 end,
}
g_fruitTypeManager = {
    getFruitTypeByIndex = function() return {cutStates = {[4] = true}} end,
}
CpFieldUtil = {
    getFieldIdAtWorldPosition = function() return 41 end,
    isOnField = function(x, z) return fieldDataFn(x, z) end,
}
FSDensityMapUtil = {
    getFieldDataAtWorldPosition = function(x, z) return fieldDataFn(x, z) end,
    getFruitTypeIndexAtWorldPos = function(x, z) return cropFn(x, z) end,
}
CpVehicleSettings = {
    getTurnBoundaryMode = function() return 'smart' end,
    isSmartLower = yes,
    isSmartRaise = no,
    lowerEarly = yes,
    raiseLate = no,
}
ImplementUtil = {
    isFertilizingEnabled = no,
    isSowingMachineEnabled = yes,
    isSowingMachineEmpty = no,
    isSprayerEmpty = no,
    isWheeledImplement = function(o) return o and o.spec_wheels ~= nil end,
}
AIUtil = {
    getDirectionNode = function(v) return v.directionNode or v.rootNode end,
    getFirstReversingImplementWithWheels = function(v) return v.towedImplement end,
}

PathfinderConstraintInterface = CpObject()
dofile('scripts/pathfinder/PathfinderCollisionDetector.lua')
PathfinderUtil = {
    VehicleData = CpObject(),
    elementOf = function(list, key)
        for _, v in ipairs(list or {}) do if v == key then return true end end
        return false
    end,
    addOverlapBox = noop,
    getNodePositionAndDirection = function(node, lx, lz)
        local wx, _, wz = localToWorld(node, lx or 0, 0, lz or 0)
        local _, yaw = getWorldRotation(node)
        return wx, wz, yaw
    end,
    getVehiclePositionAsState3D = function(vehicle)
        local dir = AIUtil.getDirectionNode(vehicle)
        local x, _, z = getWorldTranslation(dir)
        local _, yaw = getWorldRotation(dir)
        return {x = x, y = -z, t = CpMathUtil.angleFromGame(yaw), d = 0}
    end,
    initializeTrailerHeading = function(pose, vehicleData)
        local towed = vehicleData and vehicleData:getTowedImplement()
        if towed and towed.rootNode then
            local _, yaw = getWorldRotation(towed.rootNode)
            pose.tTrailer = CpMathUtil.angleFromGame(yaw)
        end
    end,
    setWorldPositionAndRotationOnTerrain = function(node, x, z, heading, yOffset)
        local ty = getTerrainHeightAtWorldPos(g_currentMission.terrainRootNode, x, 0, z)
        setTranslation(node, x, ty + yOffset, z)
        setRotation(node, 0, heading, 0)
    end,
}
function PathfinderUtil.VehicleData:getVehicle() return self.vehicle end
function PathfinderUtil.VehicleData:getTowedImplement() return self.towedImplement end
function PathfinderUtil.VehicleData:getHitchOffset() return self.hitchOffset or 0 end
function PathfinderUtil.VehicleData:getVehicleOverlapBoxParams() return self.vehicleOverlapBoxParams end
function PathfinderUtil.VehicleData:getTowedImplementOverlapBoxParams() return self.towedImplementOverlapBoxParams end

dofile('scripts/pathfinder/PathfinderConstraints.lua')
dofile('scripts/ai/util/WorkWidthUtil.lua')
dofile('scripts/ai/util/CpActiveWorkAreas.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/util/CpFieldBoundaryGuard.lua')
dofile('scripts/ai/util/CpArcWorkCheck.lua')
dofile('scripts/ai/turns/CpSmartTurnEntry.lua')

--------------------------------------------------------------------------------
-- Rig builder helpers
--------------------------------------------------------------------------------
local function makeTractor(cfg)
    cfg = cfg or {}
    local ty = terrainHeightFn(cfg.x or 0, cfg.z or 0)
    local root = makeNode(cfg.x or 0, ty + (cfg.rootY or 0), cfg.z or 0, cfg.yaw or 0, {
        classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC, name = 'tractorRoot'
    })
    local dir = makeNode(0, cfg.dirY or 0, 0, 0, {
        parent = root, classId = ClassIds.TRANSFORM_GROUP, rigidBodyType = RigidBodyType.NONE, name = 'dirNode'
    })
    local attachments = {}
    local vehicle = {
        name = cfg.name or 'Tractor',
        isServer = true,
        rootNode = root,
        directionNode = dir,
        components = {{node = root}},
        size = cfg.size or {width = 3.6, length = 6.6, height = cfg.height or 3.8, widthOffset = 0, lengthOffset = 0},
        maxTurningRadius = cfg.maxTurningRadius or 6.0,
        attachments = attachments,
        getRootVehicle = function(self) return self end,
        getAttachedImplements = function(self) return self.attachments end,
        getChildVehicles = function(self)
            local list = {self}
            for _, a in ipairs(self.attachments) do list[#list + 1] = a.object end
            return list
        end,
        getCpSettings = function() return {} end,
        getAIDirectionNode = function(self) return self.directionNode end,
        getActiveFarm = function() return 1 end,
    }
    if cfg.workWidth then
        vehicle.getCourseGeneratorSettings = function()
            return {workWidth = {getValue = function() return cfg.workWidth end}}
        end
    end
    g_currentMission.nodeToObject[root] = vehicle
    return vehicle
end

local function addWorkArea(tool, parentNode, sx, sy, sz, wx, wy, wz, hx, hy, hz, kind)
    tool.spec_workArea = tool.spec_workArea or {workAreas = {}}
    local idx = #tool.spec_workArea.workAreas + 1
    local sNode = makeNode(sx, sy, sz, 0, {parent = parentNode, classId = ClassIds.TRANSFORM_GROUP})
    local wNode = makeNode(wx, wy, wz, 0, {parent = parentNode, classId = ClassIds.TRANSFORM_GROUP})
    local hNode = makeNode(hx, hy, hz, 0, {parent = parentNode, classId = ClassIds.TRANSFORM_GROUP})
    tool.spec_workArea.workAreas[idx] = {
        index = idx, start = sNode, width = wNode, height = hNode, type = kind or WorkAreaType.CULTIVATOR
    }
    return tool.spec_workArea.workAreas[idx]
end

local function addMarkers(tool, parentNode, lx, ly, lz, rx, ry, rz, bx, by, bz)
    local lNode = makeNode(lx, ly, lz, 0, {parent = parentNode, classId = ClassIds.TRANSFORM_GROUP})
    local rNode = makeNode(rx, ry, rz, 0, {parent = parentNode, classId = ClassIds.TRANSFORM_GROUP})
    local bNode = bx and makeNode(bx, by, bz, 0, {parent = parentNode, classId = ClassIds.TRANSFORM_GROUP}) or nil
    tool.getAIMarkers = function() return lNode, rNode, bNode end
    return lNode, rNode, bNode
end

-- Build a realistic 9 m staggered multi-row folding ripper (front V-gangs,
-- mid disk gangs, rear finishing bar, narrow central chassis, distant -18.4 m
-- aiBackMarker, folded transport height 4.0 m) towed behind a tractor.
local function makeStaggeredRipperRig(opts)
    opts = opts or {}
    local tractor = makeTractor({
        x = opts.x or 0, z = opts.z or 0, yaw = opts.yaw or 0,
        height = opts.tractorHeight or 3.8,
        workWidth = opts.workWidth or 9.0,
    })
    local hitchZ = -2.6
    local toolRootOffsetFromHitch = -7.6 -- tool.rootNode is at z = -10.2 from tractor
    local toolRootY = opts.toolRootY or 0
    local toolRoot = makeNode(0, toolRootY, hitchZ + toolRootOffsetFromHitch, 0, {
        parent = tractor.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC, name = 'ripperRoot'
    })
    local jointNode = makeNode(0, -toolRootY, -toolRootOffsetFromHitch, 0, {
        parent = toolRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'inputAttacher'
    })
    local axleNode = makeNode(0, -toolRootY, -0.1, 0, {
        parent = toolRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'steeringAxle'
    })

    local unfolded = opts.unfolded ~= false
    local folding = opts.folding == true
    local tool = {
        name = 'StaggeredRipper',
        rootNode = toolRoot,
        steeringAxleNode = axleNode,
        components = {{node = toolRoot}},
        -- Central chassis covers z_toolRoot = [-3.9 .. +5.1] -> z_hitch = [-11.5 .. -2.5]
        size = {
            width = 3.6, length = 9.0, height = opts.toolHeight or 4.0,
            widthOffset = 0, lengthOffset = 0.6,
        },
        spec_plow = {},
        spec_wheels = {wheels = {}},
        spec_foldable = {
            hasFoldingParts = true,
            foldingParts = {{animName = 'folding'}},
            foldMoveDirection = folding and 1 or 0,
        },
        getIsUnfolded = opts.unknownFold and function() return nil end or function() return unfolded end,
        getActiveInputAttacherJoint = function() return {node = jointNode} end,
        getRootVehicle = function() return tractor end,
        getAttachedImplements = function() return {} end,
    }
    if opts.noSize then tool.size = nil end
    if opts.fillCapacity and opts.fillCapacity > 0 then
        tool.spec_fillUnit = {fillUnits = {{capacity = opts.fillCapacity}}}
        tool.getFillUnits = function(self) return self.spec_fillUnit.fillUnits end
        tool.getFillUnitCapacity = function(self, i) return self.spec_fillUnit.fillUnits[i].capacity end
    end

    -- Exact staggered work areas relative to toolRoot (z_hitch = z_root - 7.6):
    -- Front V-gangs: z_hitch [-5.52 .. -3.13] -> z_root [+2.08 .. +4.47]
    -- Mid disk gangs: z_hitch [-8.35 .. -6.02] -> z_root [-0.75 .. +1.58]
    -- Rear finishing bar: z_hitch [-11.53 .. -9.69] -> z_root [-3.93 .. -2.09]
    if not opts.noWorkAreas then
        local wy = (opts.wingWorkY or 0.1) - toolRootY
        local span = unfolded and 4.5 or 1.4
        addWorkArea(tool, toolRoot,  span, wy, 4.47,  0, wy, 2.65,  span, wy, 3.90, WorkAreaType.PLOW)
        addWorkArea(tool, toolRoot, -span, wy, 4.47,  0, wy, 2.65, -span, wy, 3.90, WorkAreaType.PLOW)
        addWorkArea(tool, toolRoot,  span, wy, 0.02,  0, wy, 1.58,  span, wy, -0.75, WorkAreaType.PLOW)
        addWorkArea(tool, toolRoot, -span, wy, 0.02,  0, wy, 1.58, -span, wy, 0.02, WorkAreaType.PLOW) -- degenerate mirror!
        addWorkArea(tool, toolRoot,  span, wy, -2.09, -span, wy, -2.09, span, wy, -3.93, WorkAreaType.PLOW)
    end
    -- AI markers: front markers at z_hitch = -2.6 (z_root = +5.0),
    -- distant zero-width aiBackMarker at z_hitch = -15.8 (z_root = -8.2, tractor -18.4)!
    local my = 0.1 - toolRootY
    addMarkers(tool, toolRoot, 4.5, my, 5.0, -4.5, my, 5.0, 0, my, -8.2)

    if opts.withLiveParts then
        -- Child COMPOUND_CHILD collision shape on central frame (agl = 1.15 -> topH = 1.60 -> topY = 1.80)
        makeNode(0, 1.15 - toolRootY, 0.5, 0, {
            parent = toolRoot, classId = ClassIds.SHAPE,
            rigidBodyType = RigidBodyType.COMPOUND_CHILD, name = 'centralFrameCol'
        })
        -- Tall visual antenna (RigidBodyType.NONE) and trigger (isTrigger = true) -> MUST be ignored!
        makeNode(0, 3.5 - toolRootY, 0.5, 0, {
            parent = toolRoot, classId = ClassIds.SHAPE,
            rigidBodyType = RigidBodyType.NONE, name = 'visualBeacon'
        })
        makeNode(0, 3.8 - toolRootY, 0.5, 0, {
            parent = toolRoot, classId = ClassIds.SHAPE,
            rigidBodyType = RigidBodyType.KINEMATIC, isTrigger = true, name = 'aiTrigger'
        })
        -- Outer wing gauge wheels (FS25 wheel.physics) slightly behind the rear bar
        local wLeft = makeNode(3.8, 0.40 - toolRootY, -4.6, 0, {
            parent = toolRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'wingWheelL'
        })
        local wRight = makeNode(-3.8, 0.40 - toolRootY, -4.6, 0, {
            parent = toolRoot, classId = ClassIds.TRANSFORM_GROUP, name = 'wingWheelR'
        })
        tool.spec_wheels.wheels = {
            {repr = wLeft, physics = {radius = 0.40, width = 0.35}},
            {repr = wRight, physics = {radius = 0.40, width = 0.35}},
        }
    end

    tractor.towedImplement = tool
    table.insert(tractor.attachments, {object = tool})
    g_currentMission.nodeToObject[toolRoot] = tool
    return tractor, tool
end

--------------------------------------------------------------------------------
-- 1. Exact vertical bounds & removal of accidental +0.2 double-offset
--------------------------------------------------------------------------------
test('exact [bottomY..topY] overlapBox math on flat and elevated terrain', function()
    for _, baseTerrainY in ipairs({0, 42.5}) do
        resetScene(function() return baseTerrainY end)
        local tractor = makeStaggeredRipperRig({unfolded = true, tractorHeight = 3.8, toolHeight = 4.0})
        local sweep = CpRigSweep(tractor, false)
        assert(sweep.available and not sweep.geometry.incomplete and not sweep.geometry.unsupportedVerge)
        recordedBoxes = {}
        local ok = sweep:checkPose(sweep:currentPose())
        assert(ok == true)
        -- Open-field broadphase: 1 tractor box + 1 trailing union envelope instead of 6 calls.
        assert(#recordedBoxes == 2, 'expected 2 broadphase boxes when clear, got ' .. tostring(#recordedBoxes))
        assert(near(recordedBoxes[1].minY, baseTerrainY + 0.2, 1e-4))
        assert(near(recordedBoxes[1].maxY, baseTerrainY + 4.0, 1e-4))
        assert(near(recordedBoxes[2].minY, baseTerrainY + 0.2, 1e-4))
        assert(near(recordedBoxes[2].maxY, baseTerrainY + 2.0, 1e-4))

        -- Trigger union-envelope fallback with a harmless overhead canopy above the outer wing
        -- (1.75..2.2 m AGL, outside the narrow chassis): exact per-part boxes must still clear!
        addWorldObstacle(3.0, 4.5, baseTerrainY + 1.75, baseTerrainY + 2.2, -16.0, -10.0, {name = 'triggerCanopy'})
        recordedBoxes = {}
        ok = sweep:checkPose(sweep:currentPose())
        assert(ok == true, 'harmless wing canopy triggering broadphase must still clear exact sub-boxes')
        -- 1 tractor + 1 trailing union broadphase + #trailing exact per-part boxes
        assert(#recordedBoxes == #sweep.geometry.boxes + 1,
                'expected broadphase + exact boxes, got ' .. tostring(#recordedBoxes))
        local seenTractor, seenDrawbar, seenToolWing, seenToolChassis = false, false, false, false
        for idx, rb in ipairs(recordedBoxes) do
            -- Skip the trailing broadphase envelope (index 2) when verifying individual sub-box heights.
            if idx ~= 2 then
                -- Exact bottomY = terrainY + 0.2 (no accidental +0.2 double-offset!)
                assert(near(rb.minY, baseTerrainY + 0.2, 1e-4),
                        'bottomY must be terrainY + 0.2, got ' .. tostring(rb.minY - baseTerrainY))
                if rb.part == 'tractor' then
                    seenTractor = true
                    assert(near(rb.maxY, baseTerrainY + 4.0, 1e-4),
                            'tractor topY must be 3.8 + 0.2 = 4.0, got ' .. tostring(rb.maxY - baseTerrainY))
                elseif rb.part == 'drawbar' then
                    seenDrawbar = true
                    assert(near(rb.maxY, baseTerrainY + 1.4, 1e-4),
                            'drawbar topY must be 1.2 + 0.2 = 1.4, got ' .. tostring(rb.maxY - baseTerrainY))
                elseif rb.part == 'tool' then
                    if rb.hx > 3.0 then
                        seenToolWing = true
                        assert(near(rb.maxY, baseTerrainY + 1.5, 1e-4),
                                'unfolded wing topY must be 1.5, got ' .. tostring(rb.maxY - baseTerrainY))
                    else
                        seenToolChassis = true
                        assert(near(rb.maxY, baseTerrainY + 2.0, 1e-4),
                                'unfolded low chassis topY must be 2.0, got ' .. tostring(rb.maxY - baseTerrainY))
                    end
                end
            end
        end
        assert(seenTractor and seenDrawbar and seenToolWing and seenToolChassis)
    end
end)

--------------------------------------------------------------------------------
-- 2. Unfolded low folding tillage tool: clears 2.5-4.0 m canopy, hits trunks/fences
--------------------------------------------------------------------------------
test('unfolded low folding tillage implement clears 2.5-4.0 m canopy while hitting real trunk and fence', function()
    resetScene()
    local tractor = makeStaggeredRipperRig({unfolded = true, toolHeight = 4.0})
    local sweep = CpRigSweep(tractor, false)
    local pose = sweep:currentPose()

    -- Roadside tree canopy at y = [2.5 .. 4.0 m] overhanging drawbar, wings, and central chassis (behind tractor rear -3.5)
    addWorldObstacle(-6, 6, 2.5, 4.0, -14.5, -3.8, {name = 'treeCanopy'})
    local clear, hit = sweep:checkPose(pose)
    assert(clear == true, 'unfolded low tillage tool must clear 2.5-4.0 m canopy, hit=' .. tostring(hit and hit.part))

    -- Low fence (0.5..1.1 m) under outer wing -> STILL HIT
    worldObstacles = {}
    addWorldObstacle(3.5, 4.5, 0.5, 1.1, -13.0, -12.5, {name = 'lowFence'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.kind == 'stationary' and hit.part == 'tool', 'wing must hit low fence')

    -- Low fence (0.5..1.1 m) across drawbar -> STILL HIT
    worldObstacles = {}
    addWorldObstacle(-0.3, 0.3, 0.5, 1.1, -4.2, -3.8, {name = 'drawbarFence'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.kind == 'stationary' and hit.part == 'drawbar', 'drawbar must hit low fence')

    -- Real tree trunk (0.3..1.5 m) inside wing -> STILL HIT
    worldObstacles = {}
    addWorldObstacle(-4.3, -3.9, 0.3, 1.5, -7.2, -6.8, {name = 'treeTrunk'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.kind == 'stationary' and hit.part == 'tool', 'wing must hit real tree trunk')
end)

--------------------------------------------------------------------------------
-- 3. Folded, mid-folding, and unknown fold states keep full 4.2 m height
--------------------------------------------------------------------------------
test('folded, mid-folding, and unknown-fold states keep full transport height and hit 3.2 m overhang', function()
    for _, cfg in ipairs({
        {name = 'folded', opts = {unfolded = false}},
        {name = 'folding', opts = {unfolded = false, folding = true}},
        {name = 'unknownFold', opts = {unknownFold = true}},
    }) do
        resetScene()
        local tractor = makeStaggeredRipperRig(cfg.opts)
        local sweep = CpRigSweep(tractor, false)
        local pose = sweep:currentPose()
        addWorldObstacle(-1.2, 1.2, 3.2, 3.8, -11.0, -7.0, {name = 'overhang'})
        local clear, hit = sweep:checkPose(pose)
        assert(not clear and hit and hit.kind == 'stationary' and hit.part == 'tool',
                cfg.name .. ' state must hit 3.2 m overhang')
    end
end)

--------------------------------------------------------------------------------
-- 4. Live 3D shapes, wheels (including protruding wing wheels), triggers/visuals,
--    elevated rootNode, and buggy-mod upright wing fail-safe
--------------------------------------------------------------------------------
test('live 3D collision shapes & wheels measure real AGL height, guard protruding wheels, ignore visuals/triggers', function()
    resetScene(function() return 25.0 end)
    -- Tool root sits 0.8 m above terrain; central collision shape at agl 1.15 -> topY = 1.80 m.
    local tractor = makeStaggeredRipperRig({
        unfolded = true, toolRootY = 0.8, withLiveParts = true, toolHeight = 4.0
    })
    local sweep = CpRigSweep(tractor, false)
    local pose = sweep:currentPose()

    -- Canopy at 2.15..3.5 m AGL (y = 27.15..28.5): visual beacon at 3.5 m & trigger at 3.8 m must NOT inflate height!
    addWorldObstacle(-5.5, 5.5, 27.15, 28.5, -15.5, -4.5, {name = 'lowBranch'})
    local clear, hit = sweep:checkPose(pose)
    assert(clear == true, 'live central collision shape (1.80 m) must clear 2.15 m branch; hit=' .. tostring(hit and hit.part))

    -- Overhead bar at 1.65 m AGL (y = 26.65..27.0) over central frame -> HIT (1.80 m >= 1.65 m)!
    worldObstacles = {}
    addWorldObstacle(-1.0, 1.0, 26.65, 27.0, -10.5, -9.5, {name = 'centralBar'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.part == 'tool', 'live central frame must hit 1.65 m bar')

    -- Stump at protruding rear wing gauge wheel (x = 3.8, z_root = -4.6 -> z_world = -14.8, r = 0.4 -> [-15.2..-14.4])
    worldObstacles = {}
    addWorldObstacle(3.6, 4.0, 25.3, 25.9, -15.0, -14.6, {name = 'wheelStump'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.part == 'tool', 'protruding rear wing wheel must be guarded')

    -- Buggy mod reports getIsUnfolded() == true while wing workArea is physically upright at agl = 3.1 m -> HIT 3.2 m!
    resetScene()
    local buggy = makeStaggeredRipperRig({unfolded = true, wingWorkY = 3.1})
    local buggySweep = CpRigSweep(buggy, false)
    addWorldObstacle(3.5, 4.5, 3.2, 3.6, -13.5, -12.5, {name = 'highOverhang'})
    clear, hit = buggySweep:checkPose(buggySweep:currentPose())
    assert(not clear and hit and hit.part == 'tool', 'physically upright wing must still hit 3.2 m overhang')
end)

--------------------------------------------------------------------------------
-- 5. Tall tractor cab, tall unfolded seeder/sprayer hopper vs low booms/wings,
--    and self-propelled sprayer
--------------------------------------------------------------------------------
test('tractor cab & tall unfolded seeder hopper hit 3.2 m overhang while unfolded wings/booms clear 2.8 m canopy', function()
    resetScene()
    local tractor, seeder = makeStaggeredRipperRig({
        unfolded = true, tractorHeight = 3.8, toolHeight = 3.8, fillCapacity = 4500
    })
    -- Place tall central hopper collision shape right on the side wall of central chassis (x = 1.75, z_root = 0, agl = 3.1)
    makeNode(1.75, 3.1, 0, 0, {
        parent = seeder.rootNode, classId = ClassIds.SHAPE,
        rigidBodyType = RigidBodyType.COMPOUND_CHILD, name = 'hopperWallCol'
    })
    local sweep = CpRigSweep(tractor, false)
    local pose = sweep:currentPose()

    -- 3.2 m overhang over tractor cab -> HIT tractor
    addWorldObstacle(-1.0, 1.0, 3.2, 3.8, -1.0, 2.0, {name = 'cabOverhang'})
    local clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.part == 'tractor', 'tractor cab must hit 3.2 m overhang')

    -- 3.2 m overhang over tall central seeder hopper -> HIT tool
    worldObstacles = {}
    addWorldObstacle(-1.0, 1.0, 3.2, 3.8, -11.0, -8.0, {name = 'hopperOverhang'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.part == 'tool', 'tall central hopper must hit 3.2 m overhang')

    -- 2.8 m canopy over outer unfolded wing (x = 3.2..5.0) -> CLEAR (hopper shape must NOT contaminate outer wing!)
    worldObstacles = {}
    addWorldObstacle(2.8, 5.0, 2.8, 3.6, -14.5, -5.0, {name = 'wingCanopy'})
    clear, hit = sweep:checkPose(pose)
    assert(clear == true, 'unfolded seeder wing must clear 2.8 m canopy, hit=' .. tostring(hit and hit.part))

    -- 1.0 m trunk at outer unfolded wing -> HIT tool
    worldObstacles = {}
    addWorldObstacle(3.8, 4.2, 0.3, 1.2, -13.5, -12.5, {name = 'wingTrunk'})
    clear, hit = sweep:checkPose(pose)
    assert(not clear and hit and hit.part == 'tool', 'unfolded seeder wing must hit trunk')

    -- Self-propelled sprayer: central cab/tank (3.9 m) + unfolded 24 m folding booms (part == 'tractor')
    resetScene()
    local sp = makeTractor({
        name = 'SelfPropelledSprayer', height = 3.9, workWidth = 24.0,
        size = {width = 3.4, length = 8.0, height = 3.9, widthOffset = 0, lengthOffset = 0},
    })
    sp.spec_foldable = {hasFoldingParts = true, foldingParts = {{animName = 'booms'}}}
    sp.getIsUnfolded = yes
    sp.spec_fillUnit = {fillUnits = {{capacity = 6000}}}
    addWorkArea(sp, sp.rootNode, 12.0, 1.0, -4.5, -12.0, 1.0, -4.5, 12.0, 1.0, -5.5, WorkAreaType.SPRAYER)
    addMarkers(sp, sp.rootNode, 12.0, 1.0, -4.5, -12.0, 1.0, -4.5, 0, 1.0, -5.5)
    local spSweep = CpRigSweep(sp, false)
    local spPose = spSweep:currentPose()

    addWorldObstacle(-1.0, 1.0, 3.2, 3.8, -2.0, 2.0, {name = 'spCabOverhang'})
    clear, hit = spSweep:checkPose(spPose)
    assert(not clear and hit and hit.part == 'tractor', 'self-propelled sprayer cab must hit 3.2 m overhang')

    worldObstacles = {}
    addWorldObstacle(6.0, 12.0, 2.8, 3.6, -6.0, -4.0, {name = 'spBoomCanopy'})
    clear, hit = spSweep:checkPose(spPose)
    assert(clear == true, 'unfolded self-propelled sprayer boom must clear 2.8 m canopy')

    worldObstacles = {}
    addWorldObstacle(9.5, 10.5, 0.3, 1.4, -5.2, -4.8, {name = 'spBoomPole'})
    clear, hit = spSweep:checkPose(spPose)
    assert(not clear and hit and hit.part == 'tractor', 'unfolded self-propelled sprayer boom must hit pole')
end)

--------------------------------------------------------------------------------
-- 6. Non-folding rigid implements: low 3-point plow vs tall rigid trailer
--------------------------------------------------------------------------------
test('non-folding low 3-point plow clears 2.4 m canopy and hits 1.2 m fence; rigid tall trailer hits 3.2 m overhang', function()
    for _, emptyFoldSpec in ipairs({false, true}) do
        resetScene()
        local tractor = makeTractor({height = 3.6, workWidth = 3.0})
        local plowRoot = makeNode(0, 0, -5.0, 0, {
            parent = tractor.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC
        })
        local plow = {
            name = 'Rigid3PtPlow',
            rootNode = plowRoot,
            components = {{node = plowRoot}},
            size = {width = 2.6, length = 3.2, height = 1.3, widthOffset = 0, lengthOffset = 0},
            spec_plow = {},
            -- Test both no spec_foldable AND FS25's empty Foldable spec on rigid tools
            spec_foldable = emptyFoldSpec and {hasFoldingParts = false, foldingParts = {}} or nil,
            getIsUnfolded = emptyFoldSpec and yes or nil,
            getRootVehicle = function() return tractor end,
            getAttachedImplements = function() return {} end,
        }
        addWorkArea(plow, plowRoot, 1.5, 0.1, 1.0, -1.5, 0.1, 1.0, 1.5, 0.1, -1.0, WorkAreaType.PLOW)
        addMarkers(plow, plowRoot, 1.5, 0.1, 1.0, -1.5, 0.1, 1.0, 0, 0.1, -1.0)
        table.insert(tractor.attachments, {object = plow})
        g_currentMission.nodeToObject[plowRoot] = plow

        local sweep = CpRigSweep(tractor, false)
        local pose = sweep:currentPose()

        -- Canopy at 2.4 m over the rear plow (z = -6.5 .. -3.8, behind tractor rear -3.5) -> CLEAR (NOT inflated to 3.2 m!)
        addWorldObstacle(-2.0, 2.0, 2.4, 3.2, -6.5, -3.8, {name = 'plowCanopy'})
        local clear, hit = sweep:checkPose(pose)
        assert(clear == true, 'non-folding 1.3 m plow must clear 2.4 m canopy, hit=' .. tostring(hit and hit.part))

        -- Low fence at 0.5..1.2 m behind plow -> HIT
        worldObstacles = {}
        addWorldObstacle(-1.0, 1.0, 0.5, 1.2, -6.0, -5.5, {name = 'plowFence'})
        clear, hit = sweep:checkPose(pose)
        assert(not clear and hit and hit.part == 'tool', 'non-folding 1.3 m plow must hit 1.2 m fence')
    end

    -- Rigid tall trailer (size.height = 3.8 m, no spec_foldable) -> hits 3.2 m overhang
    resetScene()
    local tractor = makeTractor({height = 3.6})
    local trailerRoot = makeNode(0, 0, -7.6, 0, {
        parent = tractor.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC
    })
    local joint = makeNode(0, 0, 5.0, 0, {parent = trailerRoot, classId = ClassIds.TRANSFORM_GROUP})
    local axle = makeNode(0, 0, -2.0, 0, {parent = trailerRoot, classId = ClassIds.TRANSFORM_GROUP})
    local trailer = {
        name = 'TallGrainTrailer',
        rootNode = trailerRoot,
        steeringAxleNode = axle,
        components = {{node = trailerRoot}},
        size = {width = 3.0, length = 9.0, height = 3.8, widthOffset = 0, lengthOffset = 0},
        spec_wheels = {wheels = {}},
        getActiveInputAttacherJoint = function() return {node = joint} end,
        getRootVehicle = function() return tractor end,
        getAttachedImplements = function() return {} end,
    }
    tractor.towedImplement = trailer
    table.insert(tractor.attachments, {object = trailer})
    g_currentMission.nodeToObject[trailerRoot] = trailer
    local sweep = CpRigSweep(tractor, false)
    addWorldObstacle(-1.0, 1.0, 3.2, 3.8, -10.0, -6.0, {name = 'barnBeam'})
    local clear, hit = sweep:checkPose(sweep:currentPose())
    assert(not clear and hit and hit.part == 'tool', 'rigid 3.8 m tall trailer must hit 3.2 m beam')
end)

--------------------------------------------------------------------------------
-- 7. Segmented multi-part footprint: 98-deg left headland bend past roadside tree
--------------------------------------------------------------------------------
test('staggered multi-part implement rounds 98-deg left bend past tree 2.5 m from steel while catching real hits', function()
    resetScene()
    local tractor = makeStaggeredRipperRig({unfolded = true, toolHeight = 4.0})
    local sweep = CpRigSweep(tractor, false)
    local g = sweep.geometry

    -- Compact box count: 1 tractor + 1 drawbar + 1 chassis + 3 work bars = 6 total (5 trailing <= 6)
    assert(#g.trailing == 5, 'expected 5 trailing boxes (chassis + 3 bars + drawbar), got ' .. #g.trailing)
    assert(#g.fixed == 1)
    assert(not g.unsupportedVerge)
    for _, b in ipairs(g.trailing) do
        assert(b.part == 'tool' or b.part == 'drawbar', 'unexpected part ' .. tostring(b.part))
    end
    -- Rear extent reflects real steel (~ -14.33 m from tractor), NOT phantom -18.4 m aiBackMarker!
    local rearBack = 0
    for _, b in ipairs(g.boxes) do
        local z = b.back + (b.trailer and g.hitchZ or 0)
        if z < rearBack then rearBack = z end
    end
    assert(rearBack > -14.8 and rearBack < -14.0, 'rear extent should be ~-14.33 m, got ' .. tostring(rearBack))

    -- Simulate a 98-deg left headland bend (R = 12.1 m, starting heading +Z -> yaw=0, turning left -> -X).
    -- In State3D (x, -z): heading t starts at pi/2 (+Z -> y = -z decreases, wait: angleFromGame(0) = -pi/2).
    -- Let's start at heading east (+X, yaw = pi/2, State3D t = 0) and turn left (+98 deg toward -Z / +y)!
    local R = 12.1
    local pose = {x = 0, y = 0, t = 0, tTrailer = 0, d = 0}
    local bendPoses = {pose}
    local steps = 40
    local totalAngle = math.rad(98)
    for i = 1, steps do
        local a = totalAngle * i / steps
        local nx = R * math.sin(a)
        local ny = R * (1 - math.cos(a))
        pose = CpRigSweep.advance(g, pose, nx, ny, a)
        bendPoses[#bendPoses + 1] = pose
    end
    -- Continue 18 m onto the outgoing straight so the full towed implement rounds the entire 98-deg bend
    for i = 1, 30 do
        local nx = pose.x + 0.6 * math.cos(totalAngle)
        local ny = pose.y + 0.6 * math.sin(totalAngle)
        pose = CpRigSweep.advance(g, pose, nx, ny, totalAngle)
        bendPoses[#bendPoses + 1] = pose
    end

    -- Measure exact outer swept radius of every real box vs the OLD phantom
    -- -15.8 m aiBackMarker brick around the left-bend center (0, R) in State3D (x, y).
    local midPose = bendPoses[26]
    local hx = midPose.x + g.hitchZ * math.cos(midPose.t)
    local hy = midPose.y + g.hitchZ * math.sin(midPose.t)
    local cT, sT = math.cos(midPose.tTrailer), math.sin(midPose.tTrailer)
    local function minClearanceAcrossBend(tx, ty)
        local minD = math.huge
        for _, p in ipairs(bendPoses) do
            -- Check tractor fixed boxes
            local pc, ps = math.cos(p.t), math.sin(p.t)
            local dx, dy = tx - p.x, ty - p.y
            local along = dx * pc + dy * ps
            local side = -dx * ps + dy * pc
            for _, b in ipairs(g.fixed) do
                local ex = math.max(0, side - b.left, b.right - side)
                local ez = math.max(0, along - b.front, b.back - along)
                minD = math.min(minD, math.sqrt(ex * ex + ez * ez))
            end
            -- Check trailing implement boxes
            local phx = p.x + g.hitchZ * pc
            local phy = p.y + g.hitchZ * ps
            local tc, ts = math.cos(p.tTrailer), math.sin(p.tTrailer)
            local tdx, tdy = tx - phx, ty - phy
            local talong = tdx * tc + tdy * ts
            local tside = -tdx * ts + tdy * tc
            for _, b in ipairs(g.trailing) do
                local ex = math.max(0, tside - b.left, b.right - tside)
                local ez = math.max(0, talong - b.front, b.back - talong)
                minD = math.min(minD, math.sqrt(ex * ex + ez * ez))
            end
        end
        return minD
    end
    local function insideOldPhantomBrick(tx, ty)
        for _, p in ipairs(bendPoses) do
            local pc, ps = math.cos(p.t), math.sin(p.t)
            local phx = p.x + g.hitchZ * pc
            local phy = p.y + g.hitchZ * ps
            local tc, ts = math.cos(p.tTrailer), math.sin(p.tTrailer)
            local tdx, tdy = tx - phx, ty - phy
            local talong = tdx * tc + tdy * ts
            local tside = -tdx * ts + tdy * tc
            if tside >= -4.7 and tside <= 4.7 and talong >= -16.0 and talong <= -2.4 then
                return true
            end
        end
        return false
    end

    -- Case A: Tree trunk standing ~2.5 m outside real steel on the outside of the 98-deg bend,
    -- with overhead canopy (2.5..4.2 m) reaching inward right over the outer wing's swept path.
    local midAngle = math.rad(49)
    local farR = R + 6.2 -- center (0, R), outside of left bend is (R*sin, R - R*cos) extended radially
    local farX = farR * math.sin(midAngle)
    local farY = R - farR * math.cos(midAngle)
    local farClear = minClearanceAcrossBend(farX, farY)
    assert(farClear > 2.5, 'far tree trunk should have >2.5 m real clearance, got ' .. tostring(farClear))

    -- Case B: Tree trunk standing INSIDE the old phantom -15.8 m brick's outer tail swing,
    -- yet cleanly outside every real segmented box (>0.8 m clearance)!
    local phantomR = R + 4.45
    local phantomX = phantomR * math.sin(midAngle)
    local phantomY = R - phantomR * math.cos(midAngle)
    local phantomClear = minClearanceAcrossBend(phantomX, phantomY)
    assert(insideOldPhantomBrick(phantomX, phantomY), 'phantom tree must lie inside old -15.8 m brick sweep')
    assert(phantomClear > 0.8, 'phantom tree must be >0.8 m outside all real boxes, got ' .. tostring(phantomClear))

    -- Also verify empty front-right air corner next to the drawbar at start pose (x = -3.2, z = -3.8)
    addWorldObstacle(-3.4, -3.0, 0.2, 2.2, -4.0, -3.6, {name = 'frontCornerTrunk'})
    local startClear, startHit = sweep:checkPose(sweep:currentPose())
    assert(startClear == true, 'empty corner next to drawbar must be clear, hit=' .. tostring(startHit and startHit.part))

    -- Drive the ENTIRE 98-deg bend past BOTH the far tree (2.5 m + overhanging 2.5..4.2 m canopy
    -- reaching directly over the outer unfolded wing while clearing the narrower tractor cab)
    -- AND the phantom-brick tree -> 100% CLEAR!
    worldObstacles = {}
    addWorldObstacle(farX - 0.3, farX + 0.3, 0.2, 2.5, -farY - 0.3, -farY + 0.3, {name = 'roadsideTrunkFar'})
    addWorldObstacle(farX - 2.3, farX + 2.3, 2.5, 4.2, -farY - 2.3, -farY + 2.3, {name = 'roadsideCanopy'})
    addWorldObstacle(phantomX - 0.25, phantomX + 0.25, 0.2, 2.5, -phantomY - 0.25, -phantomY + 0.25, {name = 'phantomTailTrunk'})
    -- Verify the canopy really overhangs the outer wing horizontally (so clearance is genuinely vertical!)
    local wingUnderCanopy = false
    for idx, p in ipairs(bendPoses) do
        local ok, hit = sweep:checkPose(p)
        assert(ok == true, string.format('bend pose %d must clear roadside/phantom trunks & canopy, hit=%s',
                idx, tostring(hit and hit.part)))
        if not wingUnderCanopy then
            CpRigSweep.corners(g, p, function(cx, cy, box)
                if box.part == 'tool' and cx >= farX - 2.3 and cx <= farX + 2.3 and
                        -cy >= -farY - 2.3 and -cy <= -farY + 2.3 then
                    wingUnderCanopy = true
                end
            end)
        end
    end
    assert(wingUnderCanopy, 'unfolded wing must genuinely pass horizontally beneath the 2.5..4.2 m canopy')

    -- Now move the tree trunk INSIDE each real component at midPose -> EVERY ONE MUST HIT!
    local realHits = {
        {name = 'rear bar', side = -4.2, along = -10.5, expectPart = 'tool'},
        {name = 'front V-gang', side = -4.0, along = -4.2, expectPart = 'tool'},
        {name = 'central chassis', side = -1.5, along = -7.0, expectPart = 'tool'},
        {name = 'drawbar', side = -0.2, along = -1.8, expectPart = 'drawbar'},
    }
    for _, case in ipairs(realHits) do
        worldObstacles = {}
        local ox = hx + case.along * cT - case.side * sT
        local oy = hy + case.along * sT + case.side * cT
        addWorldObstacle(ox - 0.25, ox + 0.25, 0.3, 1.5, -oy - 0.25, -oy + 0.25, {name = case.name})
        local ok, hit = sweep:checkPose(midPose)
        assert(not ok and hit and hit.kind == 'stationary' and hit.part == case.expectPart,
                'trunk inside ' .. case.name .. ' must hit ' .. case.expectPart ..
                ', got ok=' .. tostring(ok) .. ' part=' .. tostring(hit and hit.part))
    end
end)

--------------------------------------------------------------------------------
-- 8. AI markers, CpArcWorkCheck.contactEnvelope, folded preview widening,
--    staggered half-wings, and 10-row / 36 m clustering caps
--------------------------------------------------------------------------------
test('contactEnvelope, folded preview widening, staggered half-wings, and clustering caps', function()
    -- 8a. Marker-only tool with valid size & NO workAreas (distant aiBackMarker at -18.4 m):
    --     compact working bar, contactEnvelope succeeds!
    resetScene()
    local tractor, tool = makeStaggeredRipperRig({unfolded = true, noWorkAreas = true})
    -- Give tool one degenerate workArea so CpActiveWorkAreas.markerTool identifies PLOW type
    local badNode = makeNode(0, 0, -2, 0, {parent = tool.rootNode})
    tool.spec_workArea = {workAreas = {{index = 1, start = badNode, width = badNode, height = badNode, type = WorkAreaType.PLOW}}}
    local g = CpRigSweep.measure(tractor)
    assert(not g.incomplete and not g.unsupportedVerge)
    local workingCount, workingBox = 0, nil
    for _, b in ipairs(g.boxes) do
        if b.working then workingCount, workingBox = workingCount + 1, b end
    end
    assert(workingCount == 1 and workingBox.measuredBody == true)
    assert(workingBox.back > -6.0, 'marker-only bar must NOT stretch to -15.8 m aiBackMarker, got ' .. tostring(workingBox.back))
    local env, why = CpArcWorkCheck.contactEnvelope(tractor, g, 9.0)
    assert(env and env.contactOnly and #env == 1, 'contactEnvelope must succeed: ' .. tostring(why))

    -- 8a-ii. Multi-row staggered implement (#emittedWork > 1) MUST mark every bar working=true
    --        so contactEnvelope fails safe with 'ambiguous working body' instead of dropping rear bars!
    resetScene()
    local tMulti = makeStaggeredRipperRig({unfolded = true})
    local gMulti = CpRigSweep.measure(tMulti)
    local multiWorking = 0
    for _, b in ipairs(gMulti.boxes) do
        if b.working then multiWorking = multiWorking + 1 end
    end
    assert(multiWorking == 3, 'all 3 staggered work bars must carry working=true, got ' .. tostring(multiWorking))
    local mEnv, mWhy = CpArcWorkCheck.contactEnvelope(tMulti, gMulti, 9.0)
    assert(mEnv == nil and mWhy == 'ambiguous working body',
            'multi-row contactEnvelope must fail safe as ambiguous working body, got ' .. tostring(mWhy))

    -- 8a-iii. Single-bar unfolded implement (#emittedWork == 1) STILL succeeds in contactEnvelope!
    resetScene()
    local tSingle, singleTool = makeStaggeredRipperRig({unfolded = true, noWorkAreas = true})
    addWorkArea(singleTool, singleTool.rootNode, 4.5, 0.1, 4.4, -4.5, 0.1, 4.4, 4.5, 0.1, 3.0, WorkAreaType.PLOW)
    local gSingle = CpRigSweep.measure(tSingle)
    local sEnv, sWhy = CpArcWorkCheck.contactEnvelope(tSingle, gSingle, 9.0)
    assert(sEnv and sEnv.contactOnly and #sEnv == 1, 'single-bar contactEnvelope must succeed: ' .. tostring(sWhy))

    -- 8b. Marker-only tool WITHOUT object.size -> unsupportedVerge == true, still covers full marker span
    resetScene()
    local tNoSize = makeStaggeredRipperRig({unfolded = true, noWorkAreas = true, noSize = true})
    local gNoSize = CpRigSweep.measure(tNoSize)
    assert(gNoSize.unsupportedVerge == true and not gNoSize.incomplete)
    assert(#gNoSize.trailing >= 1 and gNoSize.trailing[1].back <= -15.8)

    -- 8c. Folded 9 m tool (narrow 3.6 m chassis, folded workAreas inside chassis) + rig.width = 9 m:
    --     keeps chassis narrow, emits compact 9 m preview working bar at full 4.2 m folded height!
    resetScene()
    local tFolded = makeStaggeredRipperRig({unfolded = false, toolHeight = 4.0})
    local gFolded = CpRigSweep.measure(tFolded, {width = 9.0, requiredRadius = 10.0, towLength = 10.2})
    assert(not gFolded.incomplete and not gFolded.unsupportedVerge)
    assert(gFolded.reach >= 4.7, 'folded preview must retain 9 m working span in reach')
    local chassisBox, barBox = nil, nil
    for _, b in ipairs(gFolded.trailing) do
        if b.part == 'tool' and b.working then barBox = b
        elseif b.part == 'tool' then chassisBox = b end
    end
    assert(chassisBox and barBox, 'folded preview must keep chassis separate from widened preview bar')
    assert((chassisBox.left - chassisBox.right) < 4.5, 'chassis must stay narrow, not inflate into 9 m brick')
    assert((barBox.left - barBox.right) >= 9.0, 'preview bar must span full 9 m workWidth')
    assert(near(barBox.topY, 4.2, 1e-4) and near(chassisBox.topY, 4.2, 1e-4), 'folded preview keeps 4.2 m height')

    -- 8d. Unfolded staggered half-width wings ([-4.5..0] at z=-3..-5, [0..4.5] at z=-6..-8, width=9 m):
    --     combined working span is ALREADY 9 m -> neither half-wing gets widened across empty opposite side!
    resetScene()
    local tHalf = makeTractor({workWidth = 9.0})
    local hRoot = makeNode(0, 0, -5.0, 0, {parent = tHalf.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC})
    local hTool = {
        name = 'StaggeredHalfWings', rootNode = hRoot, components = {{node = hRoot}},
        size = {width = 2.0, length = 6.0, height = 1.6, widthOffset = 0, lengthOffset = 0},
        spec_cultivator = {},
        getRootVehicle = function() return tHalf end, getAttachedImplements = function() return {} end,
    }
    addWorkArea(hTool, hRoot, 4.5, 0.1, 2.0, 0, 0.1, 2.0, 4.5, 0.1, 0.5, WorkAreaType.CULTIVATOR)
    addWorkArea(hTool, hRoot, 0, 0.1, -1.0, -4.5, 0.1, -1.0, 0, 0.1, -2.5, WorkAreaType.CULTIVATOR)
    addMarkers(hTool, hRoot, 4.5, 0.1, 2.0, -4.5, 0.1, -1.0, 0, 0.1, -2.5)
    table.insert(tHalf.attachments, {object = hTool})
    local gHalf = CpRigSweep.measure(tHalf)
    local leftWing, rightWing = nil, nil
    for _, b in ipairs(gHalf.fixed) do
        if b.part == 'tool' and b.left > 3.0 then leftWing = b end
        if b.part == 'tool' and b.right < -3.0 then rightWing = b end
    end
    assert(leftWing and rightWing and leftWing ~= rightWing, 'staggered half-wings must stay two distinct boxes')
    assert(leftWing.right >= -0.3, 'left half-wing must NOT be widened to right side, got ' .. tostring(leftWing.right))
    assert(rightWing.left <= 0.3, 'right half-wing must NOT be widened to left side, got ' .. tostring(rightWing.left))

    -- 8e. Many scattered rows (10 rows) & wide 36 m multi-bar stay capped & within computeSafeReach budget!
    resetScene()
    local tMany = makeTractor({workWidth = 36.0})
    local mRoot = makeNode(0, 0, -8.0, 0, {parent = tMany.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC})
    local mTool = {
        name = 'ManyRowBoom', rootNode = mRoot, components = {{node = mRoot}},
        size = {width = 3.2, length = 8.0, height = 3.5, widthOffset = 0, lengthOffset = 0},
        spec_foldable = {hasFoldingParts = true, foldingParts = {{animName = 'fold'}}},
        getIsUnfolded = yes,
        getRootVehicle = function() return tMany end, getAttachedImplements = function() return {} end,
    }
    for row = 1, 10 do
        local z = 4.0 - row * 1.2
        addWorkArea(mTool, mRoot, 18.0, 0.8, z, -18.0, 0.8, z, 18.0, 0.8, z - 0.5, WorkAreaType.SPRAYER)
    end
    table.insert(tMany.attachments, {object = mTool})
    local gMany = CpRigSweep.measure(tMany)
    assert(#gMany.fixed <= 6, 'clustered boxes must stay compact, got ' .. #gMany.fixed)
    local fieldPoly = {{x = -200, z = -200}, {x = 200, z = -200}, {x = 200, z = 200}, {x = -200, z = 200}}
    local guard = CpFieldBoundaryGuard(tMany, gMany, 'smart', fieldPoly, {})
    local okBoundary = guard:checkPose({x = 0, y = 0, t = 0})
    assert(okBoundary == true and guard.safeReach ~= false, '36 m multi-bar must fit within computeSafeReach budget')
end)

--------------------------------------------------------------------------------
-- 9. CpFieldBoundaryGuard (angled crop + island hole + budget) & CpSmartTurnEntry
--------------------------------------------------------------------------------
test('CpFieldBoundaryGuard & CpSmartTurnEntry work cleanly with multi-part boxes and reject phantom empty air', function()
    resetScene()
    local tractor = makeStaggeredRipperRig({unfolded = true, toolHeight = 4.0})
    local sweep = CpRigSweep(tractor, false)
    local g = sweep.geometry

    -- Field [12..160] x [-80..80]; angled water boundary outside field west of
    -- x + 0.18*z < 11.5 (with a small clear grass verge between 11.5 and 12); island hole at (70..76, 4..10).
    local fieldPoly = {{x = 12, z = -80}, {x = 160, z = -80}, {x = 160, z = 80}, {x = 12, z = 80}}
    local islandPoly = {{x = 70, z = 4}, {x = 76, z = 4}, {x = 76, z = 10}, {x = 70, z = 10}}
    fieldDataFn = function(x, z) return x >= 12 and x <= 160 and z >= -80 and z <= 80 end
    local origRaycast = raycastClosest
    raycastClosest = function(x, _, z, _, _, _, _, cb, obj)
        obj.surface = (x + 0.18 * z < 11.5) and 'water' or 'ground'
    end
    CpFieldBoundaryGuard.clearCaches()

    local guard = CpFieldBoundaryGuard(tractor, g, 'smart', fieldPoly, {islandPoly})

    -- Interior pose far from boundary/island -> fast path + safeReach computed (not false/nil!)
    local ok, hit = guard:checkPose({x = 110, y = 0, t = 0, tTrailer = 0})
    assert(ok == true and guard.safeReach and guard.safeReach > 10, 'safeReach must succeed for multi-part rig')

    -- Pose near angled water edge: tractor at x = 27.0 heading +X (t = 0).
    -- Rear bar unpadded back is at x = 27.0 - 2.6 - 11.53 = 12.87; tip at z = -4.5 has
    -- x + 0.18*z = 12.87 - 0.81 = 12.06 > 11.5 (CLEAR!), whereas old phantom -18.4 m tail
    -- would be at x = 8.6 < 11.5 (FALSE WATER HIT!). Full multi-box loop executes since near edge!
    ok, hit = guard:checkPose({x = 27.0, y = 0, t = 0, tTrailer = 0})
    assert(ok == true, 'empty air behind rear bar must NOT trigger water hit: ' .. tostring(hit and hit.reason))
    assert(guard.budget > 6000, 'checkPose must stay far inside 8192 budget, remaining=' .. tostring(guard.budget))

    -- Move 1.2 m closer (x = 25.8) -> real rear wing tip (11.67, -4.5) enters water (10.86 < 11.5) -> BLOCKED!
    ok, hit = guard:checkPose({x = 25.8, y = 0, t = 0, tTrailer = 0})
    assert(ok == false and hit and hit.kind == 'boundary' and hit.reason == 'water' and hit.part == 'tool',
            'real wing tip entering water must be blocked, got ok=' .. tostring(ok) .. ' reason=' .. tostring(hit and hit.reason))

    -- Flat obstacle-free island rim passes in smart mode (restoring vanilla CP island bypass),
    -- while strict mode still blocks the island hole.
    ok, hit = guard:checkPose({x = 82, y = -6, t = 0, tTrailer = 0})
    assert(ok == true, 'flat obstacle-free island rim must pass in smart mode: ' .. tostring(hit and hit.reason))
    local strictIslandGuard = CpFieldBoundaryGuard(tractor, g, 'strict', fieldPoly, {islandPoly})
    ok, hit = strictIslandGuard:checkPose({x = 82, y = -6, t = 0, tTrailer = 0})
    assert(ok == false and hit and hit.kind == 'boundary' and hit.reason == 'island' and hit.part == 'tool',
            'strict mode must still block central chassis overlapping island hole')

    -- CpSmartTurnEntry.select with multi-part geometry reversing towards the angled water edge
    sweep.boundary = guard
    local startPose = {x = 38, y = 0, t = 0, tTrailer = 0}
    local shift, selHit = CpSmartTurnEntry.select(sweep, startPose, {x = 25.5, z = 0}, math.pi / 2, 3.0)
    assert(shift ~= nil and shift > 0.5 and shift < 3.0,
            'CpSmartTurnEntry.select must find valid shortening with multi-part rig: ' .. tostring(selHit and selHit.reason))
    raycastClosest = origRaycast
    CpFieldBoundaryGuard.clearCaches()
    cropFn = function() return 0, 0 end
    fieldDataFn = function() return true end
end)

--------------------------------------------------------------------------------
-- 10. Multi-implement rig (front mower + tractor + towed rear tool),
--     retreat nose-buffer, and incomplete attachment fail-safe
--------------------------------------------------------------------------------
test('multi-implement rig (front mower + tractor + towed rear tool), retreat nose buffer, and incomplete fail-safe', function()
    resetScene()
    local tractor, rearTool = makeStaggeredRipperRig({unfolded = true, tractorHeight = 3.8, toolHeight = 4.0, workWidth = 9.0})
    local frontRoot = makeNode(0, 0, 4.3, 0, {
        parent = tractor.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC, name = 'frontMowerRoot'
    })
    local frontMower = {
        name = 'FrontMower',
        rootNode = frontRoot,
        components = {{node = frontRoot}},
        size = {width = 3.2, length = 1.6, height = 1.2, widthOffset = 0, lengthOffset = 0},
        spec_mower = {},
        getRootVehicle = function() return tractor end,
        getAttachedImplements = function() return {} end,
    }
    addWorkArea(frontMower, frontRoot, 1.6, 0.1, 0.6, -1.6, 0.1, 0.6, 1.6, 0.1, -0.6, WorkAreaType.MOWER)
    addMarkers(frontMower, frontRoot, 1.6, 0.1, 0.6, -1.6, 0.1, 0.6, 0, 0.1, -0.6)
    table.insert(tractor.attachments, 1, {object = frontMower})
    g_currentMission.nodeToObject[frontRoot] = frontMower

    local sweep = CpRigSweep(tractor, false)
    assert(sweep.available and not sweep.geometry.incomplete)
    -- Fixed boxes: tractor (3.6 m wide, 4.0 m tall) + front mower (3.2 m wide, 1.4 m tall — NOT widened to 9 m!)
    assert(#sweep.geometry.fixed == 2)
    local fmBox
    for _, b in ipairs(sweep.geometry.fixed) do
        if b.part == 'tool' then fmBox = b end
    end
    assert(fmBox and (fmBox.left - fmBox.right) < 4.0, 'front mower must NOT be widened by combined 9 m workWidth')
    assert(near(fmBox.topY, 1.4, 1e-4), 'front mower topY must be 1.4 m')

    local pose = sweep:currentPose()
    -- 2.2 m overhang over front mower -> CLEAR; 3.2 m overhang over tractor cab -> HIT; 0.8 m stump in front mower -> HIT
    addWorldObstacle(-1.8, 1.8, 2.2, 3.0, 3.6, 5.2, {name = 'frontCanopy'})
    assert(sweep:checkPose(pose) == true, 'low front mower must clear 2.2 m canopy')

    worldObstacles = {}
    addWorldObstacle(-1.0, 1.0, 0.3, 1.0, 4.2, 4.8, {name = 'frontStump'})
    local ok, hit = sweep:checkPose(pose)
    assert(not ok and hit and hit.part == 'tool', 'front mower must hit 0.8 m stump')

    -- Retreat nose buffer: obstacle inside tractor nose 0.2 m margin clears on retreat=true, fails on retreat=false
    resetScene()
    local solo = makeTractor({height = 3.8})
    local soloSweep = CpRigSweep(solo, false)
    -- Tractor front = 3.3 + 0.2 = 3.5; obstacle at z = [3.40 .. 3.60] is only in the 0.2 m nose buffer!
    addWorldObstacle(-0.5, 0.5, 0.5, 1.5, 3.40, 3.60, {name = 'nosePost'})
    assert(soloSweep:checkPose(soloSweep:currentPose(), false, false) == false)
    assert(soloSweep:checkPose(soloSweep:currentPose(), false, true) == true, 'retreat must allow backing out of nose margin')
    -- Obstacle inside physical tractor (z = [3.10 .. 3.25]) must STILL block even on retreat=true!
    worldObstacles = {}
    addWorldObstacle(-0.5, 0.5, 0.5, 1.5, 3.10, 3.25, {name = 'bodyPost'})
    assert(soloSweep:checkPose(soloSweep:currentPose(), false, true) == false)

    -- Incomplete attachment fail-safe: attached object with zero geometry marks geometry.incomplete == true
    resetScene()
    local brokenTractor = makeTractor({height = 3.6})
    local emptyRoot = makeNode(0, 0, -4, 0, {parent = brokenTractor.rootNode})
    table.insert(brokenTractor.attachments, {
        object = {rootNode = emptyRoot, getRootVehicle = function() return brokenTractor end}
    })
    local brokenSweep = CpRigSweep(brokenTractor, false)
    assert(brokenSweep.geometry.incomplete == true and not brokenSweep.available,
            'attachment with zero measurable geometry must fail safe as incomplete')
end)

--------------------------------------------------------------------------------
-- 11. Sloped terrain AGL accuracy, zero-capacity fillUnit, nil CpActiveWorkAreas
--     fallback, and full lookAhead / probeStraight sweep integration
--------------------------------------------------------------------------------
test('sloped terrain AGL, zero-capacity fillUnit, nil CpActiveWorkAreas fallback, and lookAhead/probeStraight', function()
    -- 11a. Steep 25% side-slope: uphill wing at x = +4.5 sits 1.125 m higher in world Y,
    --      downhill wing at x = -4.5 sits 1.125 m lower, but AGL relative to local terrain
    --      at each node's (wx, wz) is still 0.10..0.40 m (no slope height inflation!).
    resetScene(function(x, _) return 10.0 + 0.25 * x end)
    local tractor, tool = makeStaggeredRipperRig({unfolded = true, toolHeight = 4.0, noWorkAreas = true})
    -- Dummy zero-capacity fillUnit must NOT inflate a low folding tillage tool to 4.0 m!
    tool.spec_fillUnit = {fillUnits = {{capacity = 0}}}
    -- Sloped wing work area resting on the 25% side-slope: local y = 0.25 * x + 0.1
    addWorkArea(tool, tool.rootNode,
            4.5, 0.25 * 4.5 + 0.1, -2.1,
            -4.5, -0.25 * 4.5 + 0.1, -2.1,
            4.5, 0.25 * 4.5 + 0.1, -3.9, WorkAreaType.PLOW)
    -- Add wing gauge wheel at uphill x = +4.2 (world y = terrain(4.2) + 0.40 -> local y = 1.45)
    local uphillWheel = makeNode(4.2, 0.25 * 4.2 + 0.40, -3.0, 0, {
        parent = tool.rootNode, classId = ClassIds.TRANSFORM_GROUP, name = 'uphillWheel'
    })
    tool.spec_wheels.wheels = {{repr = uphillWheel, radius = 0.40, width = 0.35}}
    local gSlope = CpRigSweep.measure(tractor)
    for _, b in ipairs(gSlope.trailing) do
        if b.part == 'tool' and b.left > 3.0 then
            assert(b.topY <= 1.55, 'sloped uphill wing must use per-node AGL, got topY=' .. tostring(b.topY))
        elseif b.part == 'tool' then
            assert(b.topY <= 2.05, 'zero-capacity fillUnit must not inflate chassis, got topY=' .. tostring(b.topY))
        end
    end

    -- 11b. Fallback fold detection when CpActiveWorkAreas is nil (getIsFolded / getIsFolding mods)
    local savedActive = CpActiveWorkAreas
    CpActiveWorkAreas = nil
    resetScene()
    local tMod = makeTractor({height = 3.6})
    local mRoot = makeNode(0, 0, -6.0, 0, {parent = tMod.rootNode, classId = ClassIds.SHAPE, rigidBodyType = RigidBodyType.DYNAMIC})
    local isFolded, isFolding = true, false
    local modTool = {
        name = 'ThirdPartyFoldMod', rootNode = mRoot, components = {{node = mRoot}},
        size = {width = 3.0, length = 4.0, height = 4.1, widthOffset = 0, lengthOffset = 0},
        getIsFolded = function() return isFolded end,
        getIsFolding = function() return isFolding end,
        getRootVehicle = function() return tMod end, getAttachedImplements = function() return {} end,
    }
    table.insert(tMod.attachments, {object = modTool})
    local g1 = CpRigSweep.measure(tMod)
    assert(near(g1.fixed[2].topY, 4.3, 1e-4), 'folded mod without CpActiveWorkAreas must keep 4.3 m')
    isFolded, isFolding = false, true
    local g2 = CpRigSweep.measure(tMod)
    assert(near(g2.fixed[2].topY, 4.3, 1e-4), 'folding mod without CpActiveWorkAreas must keep 4.3 m')
    isFolded, isFolding = false, false
    local g3 = CpRigSweep.measure(tMod)
    assert(near(g3.fixed[2].topY, 2.0, 1e-4), 'unfolded mod without CpActiveWorkAreas must drop to 2.0 m')
    CpActiveWorkAreas = savedActive

    -- 11c. Full lookAhead + probeStraight over a forward leg with overhead canopy vs real trunk
    resetScene()
    local tDrive = makeStaggeredRipperRig({unfolded = true, toolHeight = 4.0})
    local sweepDrive = CpRigSweep(tDrive, false)
    -- Canopy at 2.6..4.0 m overhanging ONLY outer wing corridor (x = 2.6..5.5) along the full 10 m drive -> CLEAR
    addWorldObstacle(2.6, 5.5, 2.6, 4.0, -15.0, 15.0, {name = 'driveCanopy'})
    local clearD, hit = sweepDrive:probeStraight(8.0, true)
    assert(hit == nil and near(clearD, 8.0, 1e-3), 'probeStraight must clear overhead wing canopy: ' .. tostring(hit and hit.part))

    -- Real trunk in front of outer rear wing at z = +1.5 (wing front is at z_tractor = -5.73 -> hits after ~7.0 m travel)
    addWorldObstacle(3.8, 4.2, 0.3, 1.5, 1.3, 1.7, {name = 'forwardWingTrunk'})
    local course = {
        wps = {{x = 0, z = 4}, {x = 0, z = 8}, {x = 0, z = 12}},
        getNumberOfWaypoints = function(self) return #self.wps end,
        isReverseAt = no,
        getWaypointPosition = function(self, i) return self.wps[i].x, 0, self.wps[i].z end,
        switchingDirectionAt = no,
        isTemporary = yes,
        isTurnStartAtIx = no,
    }
    local ppc = {
        getCourse = function() return course end,
        isReversing = no,
        getRelevantWaypointIx = function() return 1 end,
    }
    local laClear, laHit = sweepDrive:lookAhead(ppc, 10.0)
    assert(laHit and laHit.kind == 'stationary' and laHit.part == 'tool' and laClear > 5.5 and laClear < 8.0,
            string.format('lookAhead must detect real wing trunk at ~6.8 m, got clear=%.2f part=%s',
                    laClear or -1, tostring(laHit and laHit.part)))
end)

print(string.format('Fieldwork rig sweep: %d tests passed', passed))
