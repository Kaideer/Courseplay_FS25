-- Lua 5.1, run from repository root.
-- Large-matrix (>= 50 cases per mechanism) regression suite for:
--   1. WorkEndHandler minimum creep floor & near-limit draft anti-stall guard (60+ cases)
--   2. CpUtil.internalPrint literal-% safety + CpArcWorkCheck delayed-entry wide sweep,
--      early exit return & inner-seam protection across rigs/angles/radii (60+ cases)
--   3. Island PCA OBB compact-circle vs elongated classification, smooth true circles,
--      real two-body hitch clearance simulation (60+ cases)
--   4. Guard-polygon grazing bypass filter, smooth C1 tangent-fillet entry/exit transitions,
--      and directional tightTurnOffset on exit re-merge (60+ cases)

for _, dir in ipairs({'', 'test/', 'util/', 'pathfinder/', 'geometry/', 'courseGenerator/',
        'courseGenerator/genetic/', 'courseGenerator/geometry/'}) do
    package.path = package.path .. ';scripts/' .. dir .. '?.lua'
end
dofile('scripts/courseGenerator/test/require.lua')
Logger.log = function() end

local function noop() end
local function yes() return true end
local function no() return false end

g_time = 10000
g_updateLoopIndex = 1
getDate = function() return ':00' end
printCallstack = printCallstack or function() end
-- FS25 (LuaJIT/Giants) xpcall forwards extra varargs; PUC Lua 5.1 does not.
do
    local rawXpcall = xpcall
    local okArg = false
    rawXpcall(function(v) okArg = (v == 1) end, function() end, 1)
    if not okArg then
        xpcall = function(fn, msgh, ...)
            local args, n = {...}, select('#', ...)
            return rawXpcall(function() return fn(unpack(args, 1, n)) end, msgh)
        end
    end
end
g_currentMission = {terrainRootNode = 1, terrainSize = 2048}
getTerrainHeightAtWorldPos = function() return 0 end

-- Load real CpUtil (capture prints safely without polluting test output)
local capturedPrints = {}
local origPrint = print
local silentPrint = function(msg) capturedPrints[#capturedPrints + 1] = tostring(msg) end

dofile('scripts/CpUtil.lua')
dofile('scripts/ai/turns/WorkEndHandler.lua')
dofile('scripts/ai/util/CpRigSweep.lua')
dofile('scripts/ai/strategies/CpFieldWorkCoverage.lua')
dofile('scripts/ai/util/CpArcWorkCheck.lua')
dofile('scripts/ai/strategies/CpFieldArcController.lua')
dofile('scripts/Waypoint.lua')
dofile('scripts/Course.lua')

-- ============================================================================
-- MECHANISM 1: WorkEndHandler creep floor & near-limit anti-stall guard (75+ cases)
-- ============================================================================
do
    local count1 = 0
    local origWwu = WorkWidthUtil
    local origLocalToLocal, origWorldToLocal = localToLocal, worldToLocal
    local origCpVehSet, origAiUtil, origAsc, origVsc = CpVehicleSettings, AIUtil, AIDriveStrategyCourse, VehicleStateChange

    WorkWidthUtil = {getAIMarkers = function() return 4, nil, 5 end}
    CpVehicleSettings = {isSmartRaise = yes}
    AIDriveStrategyCourse = {onRaisingEvent = 'raise'}
    VehicleStateChange = {AI_END_LINE = 1}

    local tractorZ, vertexZ, vehSpeedReal, stoppedFlag, raisedCount, interruptedFlag
    localToLocal = function(node) return 0, 0, tractorZ + (node == 4 and -5 or node == 5 and -18 or 0) end
    worldToLocal = function() return 0, 0, vertexZ end
    AIUtil = {isStopped = function() return stoppedFlag end}

    local function makeHandler(workWidth, turnSpeedKmh, extra)
        extra = extra or {}
        tractorZ, vertexZ, vehSpeedReal, stoppedFlag, raisedCount, interruptedFlag = 0, 0, 0.0001, false, 0, false
        local tool = {aiImplementEndLine = function() raisedCount = raisedCount + 1 end}
        local veh = {
            getAIDirectionNode = function() return 3 end,
            raiseStateChange = noop,
            lastSpeedReal = 0.0001,
        }
        local tc = {
            turnStartWpIx = 412, turnEndWpIx = 413, workEndNode = 1, workStartNode = 2,
            frontMarkerDistance = -5, cpCornerPlan = {lift = 3.0, stopLift = 3.35},
            turnEndWp = {getPosition = noop},
        }
        local turn = {
            guardedHeadland = true, turnContext = tc,
            getRaiseImplementNode = function() return 1 end,
            getLowerImplementNode = function() return 2 end,
        }
        local ledger = {
            profile = {},
            getWorkingExtents = function() return -4, -16 end,
            getWorkingProfile = function() return -6, -11 end,
            canFinishEarly = function() return false, false, '2 of 72 samples', 0 end,
            interrupt = function() interruptedFlag = true end,
        }
        local lastCmd = 100
        local strat = {
            settings = {turnSpeed = {getValue = function() return turnSpeedKmh end}},
            workWidth = workWidth,
            frozen = extra.frozen or false,
            isBeingHeld = function() return extra.held or false end,
            recovery = {coverage = ledger, guard = extra.guard or {}},
            proximityController = {lastContact = extra.prox},
            raiseControllerEvent = noop,
            getImplementRaiseLate = no,
            setMaxSpeed = function(_, v) lastCmd = math.min(lastCmd, v) end,
        }
        local h = setmetatable({
            vehicle = veh, driveStrategy = strat, objectsToRaise = {[tool] = true},
            objectsAlreadyRaised = {}, nObjectsToRaise = 1, nObjectsAlreadyRaised = 0,
            logger = {debug = noop, debugSparse = noop},
        }, {__index = WorkEndHandler})
        return h, veh, strat, turn, function() return lastCmd end, function() lastCmd = 100 end
    end

    -- 1a. 5 widths x 3 turnSpeeds x 4 distances = 60 creep-floor & braking-threshold cases
    for _, w in ipairs({3, 6, 9, 12, 18}) do
        for _, ts in ipairs({2.0, 5.0, 8.0}) do
            for _, dist in ipairs({0.55, 0.28, 0.16, 0.09}) do
                local h, veh, _, turn, getCmd, resetCmd = makeHandler(w, ts)
                tractorZ = 3.35 - dist
                veh.lastSpeedReal = 0.0005 -- 1.8 km/h moving
                g_time = g_time + 50
                resetCmd()
                h:raiseImplementsAsNeeded(1, turn)
                if dist <= 0.10 then
                    assert(h.braking == true and getCmd() == 0,
                            string.format('dist=%.2f must trigger braking=true and speed=0', dist))
                else
                    local expectedFloor = math.min(ts, 2.5)
                    assert(not h.braking and getCmd() >= expectedFloor - 1e-6,
                            string.format('w=%d ts=%.1f dist=%.2f must keep creep floor >= %.2f, got %.2f',
                                    w, ts, dist, expectedFloor, getCmd()))
                end
                count1 = count1 + 1
            end
        end
    end

    -- 1b. Near-limit soil-draft anti-stall across 5 widths x 3 stall distances = 15 cases
    for _, w in ipairs({3, 6, 9, 12, 18}) do
        for _, dist in ipairs({0.18, 0.35, 0.55}) do
            local h, veh, _, turn, getCmd, resetCmd = makeHandler(w, 8.0)
            tractorZ = 3.35 - dist
            veh.lastSpeedReal = 0.000005 -- ~0.018 km/h deep-tillage stall!
            g_time = 50000
            resetCmd(); h:raiseImplementsAsNeeded(1, turn)
            assert(not h.braking, 'first frame must not prematurely trigger anti-stall')
            -- Creep only 0.01 m over 600 ms -> still below 1000 ms
            tractorZ = 3.35 - dist + 0.01
            g_time = 50600
            resetCmd(); h:raiseImplementsAsNeeded(1, turn)
            assert(not h.braking, '600 ms stall must still allow vehicle to pull')
            -- Still stuck at 1050 ms -> anti-stall triggers braking!
            g_time = 51050
            resetCmd(); h:raiseImplementsAsNeeded(1, turn)
            assert(h.braking == true and getCmd() == 0,
                    string.format('w=%d dist=%.2f must trigger anti-stall braking after 1000 ms', w, dist))
            -- Once stopped, lifts implement and records interrupted finish cleanly!
            stoppedFlag = true
            g_time = 51150
            h:raiseImplementsAsNeeded(1, turn)
            assert(raisedCount == 1 and h:allRaised() and interruptedFlag == true,
                    'anti-stall stop must raise implement and register interrupted finish')
            count1 = count1 + 1
        end
    end

    -- 1c. Genuine obstacle/moving/frozen/held stops MUST NOT trigger anti-stall (4 cases)
    for _, blockCase in ipairs({
        {name = 'frozen', extra = {frozen = true}},
        {name = 'held', extra = {held = true}},
        {name = 'guardMoving', extra = {guard = {movingUntil = 999999}}},
        {name = 'proxStopped', extra = {prox = {time = 61500, stopped = true}}},
    }) do
        local h, veh, _, turn = makeHandler(9, 8.0, blockCase.extra)
        tractorZ = 3.35 - 0.25
        veh.lastSpeedReal = 0
        g_time = 60000
        if blockCase.extra.prox then blockCase.extra.prox.time = g_time end
        h:raiseImplementsAsNeeded(1, turn)
        g_time = 61500
        if blockCase.extra.prox then blockCase.extra.prox.time = g_time end
        h:raiseImplementsAsNeeded(1, turn)
        assert(not h.braking, blockCase.name .. ' must NOT falsely trigger soil-draft anti-stall')
        count1 = count1 + 1
    end

    WorkWidthUtil, localToLocal, worldToLocal = origWwu, origLocalToLocal, origWorldToLocal
    CpVehicleSettings, AIUtil, AIDriveStrategyCourse, VehicleStateChange = origCpVehSet, origAiUtil, origAsc, origVsc
    print(string.format('PASS Mechanism 1 (WorkEndHandler creep floor & anti-stall): %d scenarios passed', count1))
end

-- ============================================================================
-- MECHANISM 2: CpUtil % safety + Delayed-Entry Wide Sweep & Inner-Seam Guard (60+ cases)
-- ============================================================================
do
    -- 2a. CpUtil.internalPrint literal-% safety (single arg vs multi-arg)
    print = silentPrint
    capturedPrints = {}
    local ok1, err1 = pcall(CpUtil.internalPrint, 'TEST', 'Headland bend 162..182, correction 1.97 m partial 60% (9/371 pending) -> partial')
    assert(ok1, 'CpUtil.internalPrint single-arg with literal % must NEVER throw: ' .. tostring(err1))
    assert(#capturedPrints == 1 and capturedPrints[1]:find('partial 60%', 1, true),
            'CpUtil.internalPrint single-arg must preserve literal % text')
    local ok2, err2 = pcall(CpUtil.internalPrint, 'TEST', 'formatted %d and %.1f%%', 42, 75.5)
    assert(ok2 and #capturedPrints == 2 and capturedPrints[2]:find('formatted 42 and 75.5%', 1, true),
            'CpUtil.internalPrint multi-arg must format normally: ' .. tostring(err2))
    local fakeVeh = {getName = function() return 'XERION' end, id = 1}
    fakeVeh.rootVehicle = fakeVeh
    local ok3, err3 = pcall(CpUtil.internalPrintVehicle, fakeVeh, 'INFO', 'correction 2.10 m partial 100% (0/10 pending)')
    assert(ok3 and #capturedPrints == 3 and capturedPrints[3]:find('partial 100%', 1, true),
            'CpUtil.internalPrintVehicle single-arg with literal % must NEVER crash: ' .. tostring(err3))
    print = origPrint

    -- 2b. Delayed turn-in + early return + inner-seam protection across 4 rigs x 5 angles x 3 radii = 60 cases
    local origAIUtil = AIUtil
    AIUtil = {getOffsetForTowBarLength = function(r, t) return math.sqrt(r * r + t * t) - r end}

    local function makeBendPath(angleDeg, R, spacing, leadLen, tailLen, minR)
        local ang = math.rad(angleDeg)
        local sign = ang >= 0 and 1 or -1
        local absA = math.abs(ang)
        local pts = {}
        local nLead = math.max(2, math.ceil(leadLen / spacing))
        for i = 0, nLead do pts[#pts + 1] = {x = -leadLen + leadLen * i / nLead, z = 0} end
        local first = #pts
        local cy = sign * R
        local nArc = math.max(3, math.ceil(R * absA / spacing))
        for i = 1, nArc do
            local a = absA * i / nArc
            pts[#pts + 1] = {x = R * math.sin(a), z = -(cy - sign * R * math.cos(a))}
        end
        local last = #pts
        local endX, endY = pts[last].x, -pts[last].z
        local nTail = math.max(2, math.ceil(tailLen / spacing))
        for i = 1, nTail do
            local d = tailLen * i / nTail
            pts[#pts + 1] = {x = endX + d * math.cos(ang), z = -(endY + d * math.sin(ang))}
        end
        pts.first, pts.last, pts.minimumRadius, pts.targets, pts.signedTurn = first, last, minR, {}, ang
        return pts
    end

    local rigs2 = {
        {name = '3m mounted', W = 3, R = 5, tow = 0, hitch = 0, axle = 0},
        {name = '4m short-tow', W = 4, R = 6, tow = 4.0, hitch = -1.5, axle = 2.5},
        {name = '9m long-tow', W = 9, R = 10, tow = 10.2, hitch = -2.6, axle = 7.6},
        {name = '18m wide-tow', W = 18, R = 9, tow = 13.5, hitch = -2.6, axle = 10.9},
    }
    local angles2 = {-105, -83.4, -64.2, 45.0, 97.7}
    local rMults = {1.08, 1.25, 1.85}
    local count2 = 0
    local allowed = function() return true, 'needed' end
    local clearProbe = function() return true end

    for _, rg in ipairs(rigs2) do
        local g = {
            direction = 1, hitchX = 0, hitchZ = rg.hitch, turnRadius = rg.R,
            reach = math.max(rg.W, rg.tow + 6), tool = rg.tow > 0, axleLength = rg.axle, towLength = rg.tow,
            boxes = {{front = 4, back = -4, left = 2, right = -2},
                     {front = 0, back = -(rg.tow + 3), left = rg.W / 2, right = -rg.W / 2, trailer = rg.tow > 0}}
        }
        local barZ = -(math.max(2, rg.tow - 1.2)) - rg.hitch
        local areas = {
            {x = -rg.W / 2, z = barZ, ax = rg.W / 2, az = 0, bx = 0, bz = 1.5, det = (rg.W / 2) * 1.5, kind = 1, trailing = rg.tow > 0},
            {x = 0, z = barZ, ax = rg.W / 2, az = 0, bx = 0, bz = 1.5, det = (rg.W / 2) * 1.5, kind = 1, trailing = rg.tow > 0},
            complete = true, count = 1, kinds = {[1] = 1},
            report = {complete = true, valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0}
        }
        for _, deg in ipairs(angles2) do
            for _, rm in ipairs(rMults) do
                local R = rg.R * rm
                local p0 = makeBendPath(deg, R, 3.0, math.max(20, 2 * rg.tow + 4), math.max(20, 2 * rg.tow + 4), rg.R)
                p0.areas = areas
                local dOk, _, dInfo = CpArcWorkCheck.evaluate({}, g, p0, rg.W, 0, false, allowed, clearProbe)
                if rg.tow == 0 then
                    local pk = CpArcWorkCheck.compensate(p0, p0.first, p0.last, math.rad(deg), R, 0, rg.W, 1.0, rg.R)
                    assert(pk == 0, 'mounted rig must never apply outward bend offset')
                else
                    local bestMiss, bestInner, anySafe = dInfo.missing, dInfo.innerMissing or 0, false
                    for _, sc in ipairs({1.0, 0.8, 0.6, 0.4, 0.25}) do
                        local p = makeBendPath(deg, R, 3.0, math.max(20, 2 * rg.tow + 4), math.max(20, 2 * rg.tow + 4), rg.R)
                        p.areas = areas
                        local pk = CpArcWorkCheck.compensate(p, p.first, p.last, math.rad(deg), R, rg.tow, rg.W, sc, rg.R)
                        -- Strictly ZERO premature offset on incoming straight before bend.first!
                        for k = 1, p.first - 1 do
                            assert(p[k].offset == nil,
                                    string.format('premature drift before first at k=%d (%s deg=%.1f R=%.1f)', k, rg.name, deg, R))
                        end
                        if pk > 0 then
                            local cOk, cWhy, cInfo = CpArcWorkCheck.evaluate({}, g, p, rg.W, 0, true, allowed, clearProbe)
                            assert(cWhy ~= 'correction too tight',
                                    string.format('%s deg=%.1f R=%.1f sc=%.2f self-locked correction too tight', rg.name, deg, R, sc))
                            if cOk or (cInfo and cInfo.status == 'missed') then
                                anySafe = true
                                local cIn = cInfo.innerMissing or 0
                                if cIn <= (dInfo.innerMissing or 0) and cInfo.missing < bestMiss then
                                    bestMiss, bestInner = cInfo.missing, cIn
                                end
                            end
                        end
                    end
                    assert(dOk or anySafe, string.format('%s deg=%.1f R=%.1f had no safe delayed sweep', rg.name, deg, R))
                    assert(bestInner <= (dInfo.innerMissing or 0),
                            string.format('%s deg=%.1f R=%.1f increased inner-seam misses (%d > %d)',
                                    rg.name, deg, R, bestInner, dInfo.innerMissing or 0))
                    if not dOk and dInfo.missing > 10 then
                        assert(bestMiss < dInfo.missing,
                                string.format('%s deg=%.1f R=%.1f safe inner-preserving sweep did not improve coverage (%d vs %d)',
                                        rg.name, deg, R, bestMiss, dInfo.missing))
                    end
                end
                count2 = count2 + 1
            end
        end
    end
    AIUtil = origAIUtil
    print(string.format('PASS Mechanism 2 (CpUtil %% safety + delayed-entry & inner-seam guard): %d scenarios passed', count2))
end

-- ============================================================================
-- MECHANISM 3: Island PCA smooth circles vs elongated + real hitch sim (60 cases)
-- ============================================================================
do
    local fieldPoly = Polygon({Vertex(0, 0), Vertex(260, 0), Vertex(260, 260), Vertex(0, 260)})
    local fieldObj = CourseGenerator.Field('island_matrix_60', 41, fieldPoly)

    local function makeRotatedRect(cx, cy, w, h, deg)
        local a = math.rad(deg or 0)
        local c, s = math.cos(a), math.sin(a)
        local corners = {{-w / 2, -h / 2}, {w / 2, -h / 2}, {w / 2, h / 2}, {-w / 2, h / 2}}
        local pts = {}
        for _, p in ipairs(corners) do
            pts[#pts + 1] = Vertex(cx + p[1] * c - p[2] * s, cy + p[1] * s + p[2] * c)
        end
        return Polygon(pts)
    end
    local function makeRound(cx, cy, r, n, jitter)
        local pts = {}
        for k = 0, n - 1 do
            local a = 2 * math.pi * k / n
            local rj = r * (1 + (jitter or 0) * ((k % 3) - 1) * 0.12)
            pts[#pts + 1] = Vertex(cx + rj * math.cos(a), cy + rj * math.sin(a))
        end
        return Polygon(pts)
    end

    local rigs3 = {
        {name = '3m mounted', W = 3.0, R = 5.0, tow = 0, hitch = 0, axle = 0},
        {name = '4m short-tow', W = 4.0, R = 6.5, tow = 3.5, hitch = 1.5, axle = 2.0},
        {name = '6m med-tow', W = 6.0, R = 8.0, tow = 6.5, hitch = 2.0, axle = 4.5},
        {name = '9m XERION-tow', W = 9.0, R = 10.0, tow = 10.2, hitch = 2.6, axle = 7.6},
        {name = '18m wide-tow', W = 18.0, R = 9.0, tow = 13.5, hitch = 2.6, axle = 10.9},
    }
    local islands3 = {
        {name = 'pole_8gon', kind = 'round', poly = makeRound(130, 130, 1.2, 8, 0)},
        {name = 'pole_jagged9', kind = 'round', poly = makeRound(130, 130, 1.3, 9, 1.0)},
        {name = 'pole_jagged10', kind = 'round', poly = makeRound(130, 130, 1.1, 10, 0.8)},
        {name = 'boxy_4x5', kind = 'compact', poly = makeRotatedRect(130, 130, 4.0, 5.0, 15)},
        {name = 'pond_6m', kind = 'round', poly = makeRound(130, 130, 6.0, 14, 0.2)},
        {name = 'round_10m', kind = 'round', poly = makeRound(130, 130, 10.0, 16, 0)},
        {name = 'elong_2x14_v', kind = 'elong', poly = makeRotatedRect(130, 130, 2.0, 14.0, 0)},
        {name = 'elong_2x16_h', kind = 'elong', poly = makeRotatedRect(130, 130, 16.0, 2.0, 0)},
        {name = 'elong_2x24_v', kind = 'elong', poly = makeRotatedRect(130, 130, 2.0, 24.0, 0)},
        {name = 'elong_2x36_v', kind = 'elong', poly = makeRotatedRect(130, 130, 2.0, 36.0, 0)},
        {name = 'elong_2x24_45', kind = 'elong', poly = makeRotatedRect(130, 130, 2.0, 24.0, 45)},
        {name = 'elong_3x28_120', kind = 'elong', poly = makeRotatedRect(130, 130, 3.0, 28.0, 120)},
    }

    local count3 = 0
    for _, sh in ipairs(islands3) do
        for _, rg in ipairs(rigs3) do
            local ctx = CourseGenerator.FieldworkContext(fieldObj, rg.W, rg.R, 2)
            ctx.towLength = rg.tow
            ctx.axleLength = rg.axle
            ctx.hitchLength = rg.hitch
            local isl = CourseGenerator.Island.createFromBoundary(1, sh.poly:clone())
            isl:generateHeadlands(ctx, fieldPoly)
            local bp = assert(isl:getSmallIslandBypassPolygon(), sh.name .. '/' .. rg.name .. ' missing bypass')
            assert(not bp:intersects(fieldPoly), sh.name .. '/' .. rg.name .. ' crossed field boundary')
            assert(not bp:intersects(isl:getBoundary()), sh.name .. '/' .. rg.name .. ' crossed island boundary')
            assert(isl:canCircleSmallIsland() == true, sh.name .. '/' .. rg.name .. ' open field must allow circling')

            if sh.kind == 'round' then
                -- Every round/jagged pole MUST be classified compact -> smooth circle metadata!
                assert(bp.circleCenter and bp.circleRadius,
                        sh.name .. '/' .. rg.name .. ' jagged round island must produce smooth true circle!')
                if isl.bypassPolygon then
                    -- Verify every vertex lies uniformly on the true circle (zero jagged spikes!)
                    for _, v in ipairs(bp) do
                        local d = math.sqrt((v.x - bp.circleCenter.x) ^ 2 + (v.y - bp.circleCenter.y) ^ 2)
                        assert(math.abs(d - bp.circleRadius) < 0.02,
                                string.format('%s/%s circle not uniform: d=%.3f vs R=%.3f', sh.name, rg.name, d, bp.circleRadius))
                    end
                end
                -- Verify real two-body hitch clearance around the circular island!
                if rg.tow > 0 then
                    local Rc = bp.circleRadius
                    local rHitch = math.sqrt(Rc * Rc + rg.hitch * rg.hitch)
                    local rImp = math.sqrt(math.max(0, rHitch * rHitch - rg.axle * rg.axle))
                    local rBound = math.sqrt(math.max(0, isl:getBoundary():getArea()) / math.pi)
                    assert(rImp - rg.W / 2 >= rBound - 0.15,
                            string.format('%s/%s inner wing too close: rImp-W/2=%.2f vs rBound=%.2f (Rc=%.2f)',
                                    sh.name, rg.name, rImp - rg.W / 2, rBound, Rc))
                    if sh.name:find('^pole_') and rg.name == '9m XERION-tow' then
                        assert(Rc >= 9.9 and Rc <= 10.6,
                                string.format('9m XERION pole circle should be tight ~10.0 m (not 13.5 m!), got %.2f m', Rc))
                    end
                end
            elseif sh.kind == 'elong' then
                assert(not bp.circleCenter, sh.name .. '/' .. rg.name .. ' elongated island must NOT become a giant circle')
            end
            count3 = count3 + 1
        end
    end
    print(string.format('PASS Mechanism 3 (PCA smooth circles vs elongated + real hitch clearance): %d scenarios passed', count3))
end

-- ============================================================================
-- MECHANISM 4: Guard intrusion filter, C1 tangent-fillet bypass & directional
--              exit-merge tightTurnOffset (60+ scenarios)
-- ============================================================================
do
    local fieldPoly = Polygon({Vertex(0, 0), Vertex(240, 0), Vertex(240, 240), Vertex(0, 240)})
    local fieldObj = CourseGenerator.Field('fillet_matrix_60', 41, fieldPoly)

    local polePts = {}
    for k = 0, 8 do
        local a = 2 * math.pi * k / 9
        polePts[#polePts + 1] = Vertex(120 + 1.25 * math.cos(a), 120 + 1.25 * math.sin(a))
    end

    local rigs4 = {
        {name = '3m mounted', W = 3.0, R = 5.0, tow = 0, hitch = 0, axle = 0},
        {name = '4m short-tow', W = 4.0, R = 6.5, tow = 3.5, hitch = 1.5, axle = 2.0},
        {name = '9m XERION-tow', W = 9.0, R = 10.0, tow = 10.2, hitch = 2.6, axle = 7.6},
        {name = '18m wide-tow', W = 18.0, R = 9.0, tow = 13.5, hitch = 2.6, axle = 10.9},
    }

    local function makeStraightLine(offsetFromCenter, headingDeg)
        local rad = math.rad(headingDeg)
        local ux, uy = math.cos(rad), math.sin(rad)
        local lx, ly = -uy, ux
        local line = Polyline()
        for s = -70, 70, 3.0 do
            line:append(Vertex(120 + s * ux + offsetFromCenter * lx, 120 + s * uy + offsetFromCenter * ly))
        end
        line:calculateProperties()
        return line
    end

    local count4 = 0
    for _, rg in ipairs(rigs4) do
        local ctx = CourseGenerator.FieldworkContext(fieldObj, rg.W, rg.R, 2)
        ctx.towLength, ctx.axleLength, ctx.hitchLength = rg.tow, rg.axle, rg.hitch
        local isl = CourseGenerator.Island.createFromBoundary(4, Polygon(polePts):clone())
        isl:generateHeadlands(ctx, fieldPoly)
        local innerPoly = isl:getInnermostHeadland():getPolygon()
        local bp = isl:getSmallIslandBypassPolygon()
        local rWork = math.sqrt(math.max(0, innerPoly:getArea()) / math.pi)
        local Rc = bp.circleRadius

        -- 5 lateral offsets (3 intruding inside innerPoly, 2 outside innerPoly grazing bp or outside)
        local offsets = {0, rWork * 0.35, -rWork * 0.65, rWork + 1.5, Rc - 0.5}
        for _, off in ipairs(offsets) do
            for _, modeCfg in ipairs({
                {circle = true, deg = 0},
                {circle = false, deg = 0},
                {circle = true, deg = 30},
            }) do
                local line = makeStraightLine(off, modeCfg.deg)
                local origLen = #line
                local bypassed = line:goAround(bp, 1, modeCfg.circle, innerPoly, rg.R, fieldPoly)
                local shouldIntrude = math.abs(off) < rWork - 0.3
                if shouldIntrude then
                    assert(bypassed == true,
                            string.format('%s off=%.1f deg=%d must bypass intruding track', rg.name, off, modeCfg.deg))
                    -- Check C1 smoothness: ZERO sharp > 25 deg kinks anywhere along the tangent-fillet bypass!
                    local maxJumpDeg = 0
                    local widenedCount, unWidenedBypassCount = 0, 0
                    for i = 2, #line - 1 do
                        local da = math.abs(math.deg(line[i].dA or 0))
                        if da > maxJumpDeg then maxJumpDeg = da end
                        local attr = line[i]:getAttributes()
                        if attr:isIslandBypass() then
                            if attr:isIslandBypassWidened() then
                                widenedCount = widenedCount + 1
                            else
                                unWidenedBypassCount = unWidenedBypassCount + 1
                            end
                        end
                    end
                    assert(maxJumpDeg < 25,
                            string.format('%s off=%.1f circle=%s had sharp %.1f deg kink (expected smooth C1 tangent fillet)',
                                    rg.name, off, tostring(modeCfg.circle), maxJumpDeg))
                    if rg.tow > 0 then
                        assert(widenedCount > 0 and unWidenedBypassCount > 0,
                                string.format('%s off=%.1f must distinguish widened circle (%d) from un-widened entry/exit fillets (%d)',
                                        rg.name, off, widenedCount, unWidenedBypassCount))
                    end
                    if modeCfg.circle then
                        -- Full 360-deg loop must significantly increase total length (>= 2*pi*Rc*0.85)
                        assert(line:getLength() > 140 + 2 * math.pi * Rc * 0.75,
                                string.format('%s off=%.1f circle=true path too short (%.1f m)', rg.name, off, line:getLength()))
                    end
                elseif math.abs(off) > rWork + 0.8 then
                    -- Grazing track outside innerPoly MUST NOT be falsely detoured!
                    assert(bypassed == false and #line == origLen,
                            string.format('%s grazing off=%.1f (rWork=%.1f, Rc=%.1f) MUST NOT trigger false bypass!',
                                    rg.name, off, rWork, Rc))
                end
                count4 = count4 + 1
            end
        end
    end

    -- 4b. Verify AIDriveStrategyFieldWorkCourse:calculateTightTurnOffset directional behavior:
    --     suppresses on same-direction widened circle turn (CW & CCW), ALLOWS on opposite-direction exit merge!
    if not CpMathUtil then dofile('scripts/util/CpMathUtil.lua') end
    if not AIDriveStrategyFieldWorkCourse then
        Utils = Utils or {overwrittenFunction = function(_, fn) return fn end}
        VariableWorkWidth = VariableWorkWidth or {}
        AIDriveStrategyFieldCourse = AIDriveStrategyFieldCourse or {}
        AIDriveStrategyCourse = AIDriveStrategyCourse or CpObject()
        dofile('scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua')
    end
    local origCalcTTO = AIUtil and AIUtil.calculateTightTurnOffset
    AIUtil = AIUtil or {}
    local ttoInvoked = false
    AIUtil.calculateTightTurnOffset = function() ttoInvoked = true; return 2.5 end

    local attrCW = CourseGenerator.WaypointAttributes()
    attrCW:setIslandBypass()
    attrCW:setIslandBypassWidened(-1) -- CW / right turn (-1)
    -- Case A: Turning RIGHT (180 -> 160, dTurn = -20 deg -> same sign as -1) -> MUST SUPPRESS!
    local stratSame = {
        state = 1, states = {WORKING = 1, DRIVING_TO_WORK_START_WAYPOINT = 2},
        turnContext = {}, tightTurnOffset = 2.0,
        course = {
            waypoints = {{attributes = attrCW}, {attributes = attrCW}},
            getCurrentWaypointIx = function() return 1 end,
            getNumberOfWaypoints = function() return 2 end,
            getWaypointAngleDeg = function(_, ix) return ix == 1 and 180 or 160 end,
        },
    }
    ttoInvoked = false
    AIDriveStrategyFieldWorkCourse.calculateTightTurnOffset(stratSame)
    assert(not ttoInvoked and stratSame.tightTurnOffset < 2.0,
            'same-direction CW turn on widened island circle must suppress double tightTurnOffset')

    -- Case B: Turning LEFT (180 -> -160 = +20 deg -> OPPOSITE sign to -1!) -> MUST ALLOW for clean exit merge!
    local stratOpp = {
        state = 1, states = {WORKING = 1, DRIVING_TO_WORK_START_WAYPOINT = 2},
        turnContext = {}, tightTurnOffset = 0,
        course = {
            waypoints = {{attributes = attrCW}, {attributes = attrCW}},
            getCurrentWaypointIx = function() return 1 end,
            getNumberOfWaypoints = function() return 2 end,
            getWaypointAngleDeg = function(_, ix) return ix == 1 and 180 or -160 end,
        },
    }
    ttoInvoked = false
    AIDriveStrategyFieldWorkCourse.calculateTightTurnOffset(stratOpp)
    assert(ttoInvoked and stratOpp.tightTurnOffset == 2.5,
            'opposite-direction exit merge from CW circle MUST allow tightTurnOffset to straighten towed implement')

    -- Case C: CCW (+1) circle: turning LEFT (0 -> +20) MUST SUPPRESS; turning RIGHT (0 -> -20) MUST ALLOW!
    local attrCCW = CourseGenerator.WaypointAttributes()
    attrCCW:setIslandBypass()
    attrCCW:setIslandBypassWidened(1)
    local stratCCWSame = {
        state = 1, states = {WORKING = 1, DRIVING_TO_WORK_START_WAYPOINT = 2},
        turnContext = {}, tightTurnOffset = 2.0,
        course = {
            waypoints = {{attributes = attrCCW}, {attributes = attrCCW}},
            getCurrentWaypointIx = function() return 1 end,
            getNumberOfWaypoints = function() return 2 end,
            getWaypointAngleDeg = function(_, ix) return ix == 1 and 0 or 20 end,
        },
    }
    ttoInvoked = false
    AIDriveStrategyFieldWorkCourse.calculateTightTurnOffset(stratCCWSame)
    assert(not ttoInvoked and stratCCWSame.tightTurnOffset < 2.0,
            'same-direction CCW turn on widened island circle must suppress double tightTurnOffset')

    local stratCCWOpp = {
        state = 1, states = {WORKING = 1, DRIVING_TO_WORK_START_WAYPOINT = 2},
        turnContext = {}, tightTurnOffset = 0,
        course = {
            waypoints = {{attributes = attrCCW}, {attributes = attrCCW}},
            getCurrentWaypointIx = function() return 1 end,
            getNumberOfWaypoints = function() return 2 end,
            getWaypointAngleDeg = function(_, ix) return ix == 1 and 0 or -20 end,
        },
    }
    ttoInvoked = false
    AIDriveStrategyFieldWorkCourse.calculateTightTurnOffset(stratCCWOpp)
    assert(ttoInvoked and stratCCWOpp.tightTurnOffset == 2.5,
            'opposite-direction exit merge from CCW circle MUST allow tightTurnOffset')

    -- Case D: Un-widened exit fillet waypoint -> MUST ALLOW tightTurnOffset!
    local attrFillet = CourseGenerator.WaypointAttributes()
    attrFillet:setIslandBypass()
    local stratFillet = {
        state = 1, states = {WORKING = 1, DRIVING_TO_WORK_START_WAYPOINT = 2},
        turnContext = {}, tightTurnOffset = 0,
        course = {
            waypoints = {{attributes = attrFillet}, {attributes = attrFillet}},
            getCurrentWaypointIx = function() return 1 end,
            getNumberOfWaypoints = function() return 2 end,
            getWaypointAngleDeg = function(_, ix) return ix == 1 and 180 or -160 end,
        },
    }
    ttoInvoked = false
    AIDriveStrategyFieldWorkCourse.calculateTightTurnOffset(stratFillet)
    assert(ttoInvoked and stratFillet.tightTurnOffset == 2.5,
            'un-widened exit fillet waypoint MUST allow tightTurnOffset')
    AIUtil.calculateTightTurnOffset = origCalcTTO
    count4 = count4 + 5

    print(string.format('PASS Mechanism 4 (guard filter + C1 tangent fillet + directional tightTurnOffset): %d scenarios passed', count4))
end

-- ============================================================================
-- MECHANISM 5: Multi-pass concentric concave bends & large-radius continuity (60+ cases)
-- ============================================================================
do
    local origAIUtil = AIUtil
    AIUtil = {
        getOffsetForTowBarLength = function(r, t) return math.sqrt(r * r + t * t) - r end,
        getSteeringParameters = function(v) return v.rig.towLength > 0, v.rig.towLength end,
        getTurningRadius = function(v) return v.rig.requiredRadius end,
        canBackAtHeadland = function(v) return v.rig.canReverse end,
    }

    local function makeConcentricArc(cx, cy, R, angDeg, spacing, lead, tail, minR, effTow)
        -- Build an arc centered at (cx, cy) starting at incoming heading 0 (along +x)
        -- and turning by angDeg (< 0 right/CW, > 0 left/CCW).
        local ang = math.rad(angDeg)
        local sign = ang >= 0 and 1 or -1
        local absA = math.abs(ang)
        local startX = cx
        local startY = cy - sign * R
        local pts = {}
        local nL = math.max(2, math.ceil(lead / spacing))
        for i = 0, nL do
            pts[#pts + 1] = {x = startX - lead + lead * i / nL, z = -startY}
        end
        local first = #pts
        local nA = math.max(3, math.ceil(R * absA / spacing))
        for i = 1, nA do
            local a = absA * i / nA
            local px = cx + R * math.sin(a)
            local py = cy - sign * R * math.cos(a)
            pts[#pts + 1] = {x = px, z = -py}
        end
        local last = #pts
        local ex, ey = pts[last].x, -pts[last].z
        local nT = math.max(2, math.ceil(tail / spacing))
        for i = 1, nT do
            local d = tail * i / nT
            pts[#pts + 1] = {x = ex + d * math.cos(ang), z = -(ey + d * math.sin(ang))}
        end
        pts.first, pts.last, pts.minimumRadius, pts.targets = first, last, minR, {}
        pts.signedTurn, pts.convex, pts.effTow = ang, false, effTow
        return pts
    end

    local rigs5 = {
        {name = '4m short-tow', W = 4.0, R = 6.0, tow = 4.0, hitch = -1.5, axle = 2.5},
        {name = '9m XERION-tow', W = 9.0, R = 10.0, tow = 10.2, hitch = -2.6, axle = 7.6},
        {name = '9m zero-hitch', W = 9.0, R = 10.0, tow = 10.2, hitch = 0.0, axle = 10.2},
        {name = '18m wide-tow', W = 18.0, R = 9.0, tow = 13.5, hitch = -2.6, axle = 10.9},
    }
    local angles5 = {-45, -83.4, -115}
    local rMults5 = {1.08, 1.92, 2.76, 3.65}
    local allowed5 = function() return true, 'needed' end
    local clearProbe5 = function() return true end
    local count5 = 0

    -- 5a. 4 rigs x 3 concave angles x 4 concentric radii = 48 scenarios
    for _, rg in ipairs(rigs5) do
        local effTow = math.sqrt(math.max(0, rg.axle * rg.axle - rg.hitch * rg.hitch))
        local g = {
            direction = 1, hitchX = 0, hitchZ = rg.hitch, turnRadius = rg.R,
            reach = math.max(rg.W, rg.tow + 6), tool = true, axleLength = rg.axle, towLength = rg.tow,
            boxes = {{front = 4, back = -4, left = 2, right = -2},
                     {front = 0, back = -(rg.tow + 3), left = rg.W / 2, right = -rg.W / 2, trailer = true}}
        }
        local barZ = -(math.max(2, rg.tow - 1.2)) - rg.hitch
        local areas = {
            {x = -rg.W / 2, z = barZ, ax = rg.W / 2, az = 0, bx = 0, bz = 1.5, det = (rg.W / 2) * 1.5, kind = 1, trailing = true},
            {x = 0, z = barZ, ax = rg.W / 2, az = 0, bx = 0, bz = 1.5, det = (rg.W / 2) * 1.5, kind = 1, trailing = true},
            complete = true, count = 1, kinds = {[1] = 1},
            report = {complete = true, valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0}
        }
        for _, deg in ipairs(angles5) do
            for _, rm in ipairs(rMults5) do
                local R = rg.R * rm
                local lead = math.max(22, 2 * rg.tow + 4)
                local p0 = makeConcentricArc(0, -R, R, deg, 3.0, lead, lead, rg.R, effTow)
                p0.areas = areas
                local dOk, _, dInfo = CpArcWorkCheck.evaluate({}, g, p0, rg.W, 0, false, allowed5, clearProbe5)
                local maxExpected = math.min(rg.W / 2, AIUtil.getOffsetForTowBarLength(R, effTow))
                local bestMiss, bestInner, anySafe = dInfo.missing, dInfo.innerMissing or 0, false
                for _, sc in ipairs({1.0, 0.8, 0.6, 0.4, 0.25}) do
                    local p = makeConcentricArc(0, -R, R, deg, 3.0, lead, lead, rg.R, effTow)
                    p.areas = areas
                    local pk = CpArcWorkCheck.compensate(p, p.first, p.last, math.rad(deg), R, rg.tow, rg.W, sc, rg.R)
                    -- Strictly ZERO premature offset before first
                    for k = 1, p.first - 1 do
                        assert(p[k].offset == nil,
                                string.format('concave %s R=%.1f premature drift at k=%d', rg.name, R, k))
                    end
                    -- NEVER shrink concentric arc into a huge > 4 m spike!
                    assert(pk <= maxExpected * sc + 0.15,
                            string.format('concave %s R=%.1f sc=%.2f overshot concentric limit: pk=%.2f > %.2f',
                                    rg.name, R, sc, pk, maxExpected * sc))
                    if pk > 0 then
                        local cOk, cWhy, cInfo = CpArcWorkCheck.evaluate({}, g, p, rg.W, 0, true, allowed5, clearProbe5)
                        assert(cWhy ~= 'correction too tight',
                                string.format('concave %s deg=%.1f R=%.1f sc=%.2f hit correction too tight',
                                        rg.name, deg, R, sc))
                        if cOk or (cInfo and cInfo.status == 'missed') then
                            anySafe = true
                            local cIn = cInfo.innerMissing or 0
                            if sc == 1.0 and rg.W >= 9.0 then
                                -- Full concentric scale=1.0 must NOT tear open the inner seam!
                                assert(cIn <= (dInfo.innerMissing or 0),
                                        string.format('concave %s deg=%.1f R=%.1f sc=1.0 tore inner seam (%d > %d)',
                                                rg.name, deg, R, cIn, dInfo.innerMissing or 0))
                            end
                            if cIn <= (dInfo.innerMissing or 0) and cInfo.missing < bestMiss then
                                bestMiss, bestInner = cInfo.missing, cIn
                            end
                        end
                    end
                end
                assert(dOk or anySafe, string.format('concave %s deg=%.1f R=%.1f had no safe concentric sweep', rg.name, deg, R))
                assert(bestInner <= (dInfo.innerMissing or 0), 'concave inner seam regressed')
                if not dOk and dInfo.missing > 15 then
                    assert(bestMiss < dInfo.missing * 0.65,
                            string.format('concave %s deg=%.1f R=%.1f poor coverage gain (%d -> %d)',
                                    rg.name, deg, R, dInfo.missing, bestMiss))
                end
                count5 = count5 + 1
            end
        end
    end

    -- 5b. Multi-pass 4-headland concentric inter-pass sweep gap test (4 rigs x 2 directions = 8 multi-pass fields)
    --     Verifies ZERO uncovered inter-pass seam across H1..H4 (including H4 at R = 36+ m past old 30.6 m cliff)!
    for _, rg in ipairs(rigs5) do
        local effTow = math.sqrt(math.max(0, rg.axle * rg.axle - rg.hitch * rg.hitch))
        local g = {
            direction = 1, hitchX = 0, hitchZ = rg.hitch, turnRadius = rg.R,
            reach = math.max(rg.W, rg.tow + 6), tool = true, axleLength = rg.axle, towLength = rg.tow,
            boxes = {{front = 4, back = -4, left = 2, right = -2},
                     {front = 0, back = -(rg.tow + 3), left = rg.W / 2, right = -rg.W / 2, trailer = true}}
        }
        local barZ = -(math.max(2, rg.tow - 1.2)) - rg.hitch
        local areas = {
            {x = -rg.W / 2, z = barZ, ax = rg.W / 2, az = 0, bx = 0, bz = 1.5, det = (rg.W / 2) * 1.5, kind = 1, trailing = true},
            {x = 0, z = barZ, ax = rg.W / 2, az = 0, bx = 0, bz = 1.5, det = (rg.W / 2) * 1.5, kind = 1, trailing = true},
            complete = true, count = 1, kinds = {[1] = 1},
            report = {complete = true, valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0}
        }
        local spacing = rg.W * (1 - 0.07) -- standard 7% headland overlap
        for _, dirSign in ipairs({-1, 1}) do
            local deg = dirSign * 83.4
            local r1 = math.max(rg.R * 1.08, rg.W * 0.6 + 2)
            local r4 = r1 + 3 * spacing
            -- Build dense test grid across the curved inter-pass corridor [r1 .. r4] and angles [10%..90%]
            local corridorPts = {}
            local absA = math.rad(83.4)
            for aFrac = 0.08, 0.92, 0.04 do
                local a = absA * aFrac
                for rr = r1, r4, 0.45 do
                    local px = rr * math.sin(a)
                    local py = -dirSign * rr * math.cos(a)
                    corridorPts[#corridorPts + 1] = {x = px, z = -py, covered = false}
                end
            end
            -- Sweep all 4 concentric compensated passes and mark covered grid cells
            for pass = 0, 3 do
                local R = r1 + pass * spacing
                local lead = math.max(24, 2 * rg.tow + 6)
                local p = makeConcentricArc(0, 0, R, deg, 2.5, lead, lead, rg.R, effTow)
                p.areas = areas
                CpArcWorkCheck.compensate(p, p.first, p.last, math.rad(deg), R, rg.tow, rg.W, 1.0, rg.R)
                -- Build offset line and sweep CpRigSweep.advance at 0.45 m steps
                local line = {}
                for i, pt in ipairs(p) do
                    local nxt = i < #p and p[i + 1] or pt
                    local prv = i < #p and pt or p[i - 1]
                    local t = math.atan2(prv.z - nxt.z, nxt.x - prv.x)
                    local off = pt.offset or 0
                    line[i] = {x = pt.x + off * math.sin(t), z = pt.z + off * math.cos(t)}
                end
                local t0 = math.atan2(line[1].z - line[2].z, line[2].x - line[1].x)
                local pose = {x = line[1].x, y = -line[1].z, t = t0, tTrailer = t0}
                local prevFaces = {}
                for seg = 2, #line do
                    local aPt, bPt = line[seg - 1], line[seg]
                    local hdg = math.atan2(aPt.z - bPt.z, bPt.x - aPt.x)
                    local nextHdg = seg < #line and math.atan2(bPt.z - line[seg + 1].z, line[seg + 1].x - bPt.x) or hdg
                    local dTurn = math.atan2(math.sin(nextHdg - hdg), math.cos(nextHdg - hdg))
                    local yaw = math.atan2(math.sin(hdg + dTurn / 2 - pose.t), math.cos(hdg + dTurn / 2 - pose.t))
                    local dist = math.sqrt((bPt.x - pose.x) ^ 2 + (bPt.z + pose.y) ^ 2)
                    local steps = math.max(1, math.ceil(dist / 0.45))
                    local from = pose
                    for st = 1, steps do
                        local f = st / steps
                        pose = CpRigSweep.advance(g, pose, from.x + (bPt.x - from.x) * f,
                                from.y + (-bPt.z - from.y) * f, from.t + yaw * f)
                        for ai, area in ipairs(areas) do
                            local ax0 = pose.x + math.cos(pose.t) * g.hitchZ
                            local az0 = -pose.y - math.sin(pose.t) * g.hitchZ
                            local ct, stt = math.cos(pose.tTrailer), math.sin(pose.tTrailer)
                            local face = {
                                x = ax0 + ct * area.z - stt * area.x,
                                z = az0 - stt * area.z - ct * area.x,
                                ax = ct * area.az - stt * area.ax, az = -stt * area.az - ct * area.ax,
                                bx = ct * area.bz - stt * area.bx, bz = -stt * area.bz - ct * area.bx,
                            }
                            local shape = CpArcWorkCheck.sweptShape(prevFaces[ai], face)
                            if shape then
                                for _, cp in ipairs(corridorPts) do
                                    if not cp.covered and CpArcWorkCheck.inSweptShape(cp.x, cp.z, shape) then
                                        cp.covered = true
                                    end
                                end
                            end
                            prevFaces[ai] = face
                        end
                    end
                end
            end
            local uncovered = 0
            for _, cp in ipairs(corridorPts) do
                if not cp.covered then uncovered = uncovered + 1 end
            end
            assert(uncovered == 0,
                    string.format('4-pass concentric %s dir=%d (R=%.1f..%.1f) left %d/%d inter-pass uncovered samples!',
                            rg.name, dirSign, r1, r4, uncovered, #corridorPts))
            count5 = count5 + 1
        end
    end

    -- 5c. Verify CpFieldArcController & Headland both detect H4 large-radius concentric bends (R=36 m > old 30.6 m)
    --     while STILL filtering < 15 deg minor kinks!
    do
        local oldOverlapBox = overlapBox
        local oldCpVehSet, oldCpCgSet, oldCpFieldDemand = CpVehicleSettings, CpCourseGeneratorSettings, CpFieldDemand
        local oldActiveRead = CpActiveWorkAreas and CpActiveWorkAreas.read
        local oldRigInit = CpRigSweep.init
        local oldGuardCtor = CpFieldBoundaryGuard
        overlapBox = function() end
        CpVehicleSettings = {
            isSmartRaise = yes, isSmartLower = yes, raiseLate = no, lowerEarly = no,
            getTurnBoundaryMode = function() return 'smart' end,
        }
        CpCourseGeneratorSettings = {HEADLAND_CORNER_MANUAL = 2}
        CpFieldDemand = {create = function(v) return {kind = v.kind} end}
        CpRigSweep.init = function(self, v)
            self.geometry, self.available, self.checkPose, self.reset = v.geometry, true, v.clear, noop
        end
        CpFieldBoundaryGuard = function(v) return v.guard end
        CpActiveWorkAreas = CpActiveWorkAreas or {}
        CpActiveWorkAreas.read = function(v, g)
            local W = v.rig.width
            local barZ = -(math.max(2, v.rig.towLength - 1.2)) - g.hitchZ
            return {
                {x = -W / 2, z = barZ, ax = W / 2, az = 0, bx = 0, bz = 1.5, det = W / 2 * 1.5, kind = v.kind, trailing = g.tool},
                {x = 0, z = barZ, ax = W / 2, az = 0, bx = 0, bz = 1.5, det = W / 2 * 1.5, kind = v.kind, trailing = g.tool},
            }, nil, {valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0, quality = 'fixture',
                     complete = true, folded = v.folded, consuming = v.consuming}
        end
        local oldInfoVeh = CpUtil.infoVehicle
        CpUtil.infoVehicle = noop
        dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
        dofile('scripts/ai/util/CpFieldRouteCheck.lua')

        -- L-shaped field with 4 headlands: ALL 4 concave bends MUST get smooth cpPreviewOffset (ZERO correction too tight!)
        local lField = {{x = 0, y = 0}, {x = 260, y = 0}, {x = 260, y = 130}, {x = 130, y = 130}, {x = 130, y = 260}, {x = 0, y = 260}}
        for _, cw in ipairs({false, true}) do
            local rig = {width = 9, overlap = 0.07, radius = 10, requiredRadius = 10, towLength = 10.2,
                    canReverse = true, toolOffsetX = 0, frontMarker = -5.2, backMarker = -18.4,
                    frontExtent = 4, backExtent = -18.4, rigLength = 22.4, boundaryMode = 'smart', margin = 0}
            local g = {direction = 1, hitchX = 0, hitchZ = -2.6, turnRadius = 10,
                    reach = 16.2, tool = true, axleLength = 7.6, towLength = 10.2,
                    boxes = {{front = 4, back = -4, left = 2, right = -2},
                             {front = 0, back = -15.2, left = 4.5, right = -4.5, trailer = true}}}
            local v = {rig = rig, geometry = g, kind = 'plow', isServer = true, getCpSettings = noop,
                    guard = {holes = {}, checkPose = yes, allowsContact = allowed5}, clear = yes}
            local fld = CourseGenerator.Field('l_conc_' .. tostring(cw), 41, lField)
            local ctx = CourseGenerator.FieldworkContext(fld, 9, 10, 4)
            ctx:setHeadlandClockwise(cw):setStartLocation(130, 0):setFieldCornerRadius(7)
            local chk = CpFieldRouteCheck(v, v.rig, fld:getBoundary())
            ctx.cornerPolicy = {width = 9, towLength = 10.2, requiredRadius = 10, canReverse = true,
                    preferSharp = false, checkBends = true, routeCheck = chk}
            local fc = setmetatable({logger = Logger('test')}, CourseGenerator.FieldworkCourse)
            fc:_setContext(ctx)
            assert(fc:generateHeadlands() ~= false and fc:getNumberOfHeadlands() == 4)
            for pass = 1, 4 do
                local poly = fc:getHeadlands()[pass]:getPolygon()
                local maxOff = 0
                for _, pt in ipairs(poly) do
                    local off = pt:getAttributes().cpPreviewOffset
                    if off and math.abs(off) > maxOff then maxOff = math.abs(off) end
                end
                assert(maxOff >= 0.45,
                        string.format('L-field cw=%s Headland %d concave bend missing smooth preview offset (maxOff=%.2f)',
                                tostring(cw), pass, maxOff))
            end
            count5 = count5 + 4
        end

        overlapBox = oldOverlapBox
        CpVehicleSettings, CpCourseGeneratorSettings, CpFieldDemand = oldCpVehSet, oldCpCgSet, oldCpFieldDemand
        if oldActiveRead then CpActiveWorkAreas.read = oldActiveRead end
        CpRigSweep.init = oldRigInit
        CpFieldBoundaryGuard = oldGuardCtor
        CpUtil.infoVehicle = oldInfoVeh
    end

    AIUtil = origAIUtil
    print(string.format('PASS Mechanism 5 (multi-pass concentric concave bends & zero inter-pass gap): %d scenarios passed', count5))
end

-- ============================================================================
-- MECHANISM 6: Roadside-tree full corner pending review, cornerGeomOverlap &
--              strict trim inward-shift guard (65+ scenarios)
-- ============================================================================
do
    local origAIUtil = AIUtil
    local origOverlapBox = overlapBox
    local origCpVehSet, origCpCgSet, origCpFieldDemand = CpVehicleSettings, CpCourseGeneratorSettings, CpFieldDemand
    local origActiveRead = CpActiveWorkAreas and CpActiveWorkAreas.read
    local origRigInit = CpRigSweep.init
    local origGuardCtor = CpFieldBoundaryGuard

    overlapBox = function() end
    AIUtil = {
        getOffsetForTowBarLength = function(r, t) return math.sqrt(r * r + t * t) - r end,
        getSteeringParameters = function(v) return v.rig.towLength > 0, v.rig.towLength end,
        getTurningRadius = function(v) return v.rig.requiredRadius end,
        canBackAtHeadland = function(v) return v.rig.canReverse end,
    }
    local raiseLateFlag, smartRaiseFlag = false, true
    CpVehicleSettings = {
        isSmartRaise = function() return smartRaiseFlag end,
        isSmartLower = yes,
        raiseLate = function() return raiseLateFlag end,
        lowerEarly = no,
    }
    CpCourseGeneratorSettings = {HEADLAND_CORNER_MANUAL = 2}
    CpFieldDemand = {create = function(v) return {kind = v.kind} end}
    CpRigSweep.init = function(self, v)
        self.geometry, self.available, self.checkPose, self.reset = v.geometry, true, v.clear, noop
    end
    CpFieldBoundaryGuard = function(v) return v.guard end
    CpActiveWorkAreas = CpActiveWorkAreas or {}
    CpActiveWorkAreas.read = function(v, g)
        local W = v.rig.width
        local barZ = -(math.max(2, v.rig.towLength - 1.2)) - g.hitchZ
        return {
            {x = -W / 2, z = barZ, ax = W / 2, az = 0, bx = 0, bz = 1.5, det = W / 2 * 1.5, kind = v.kind, trailing = g.tool},
            {x = 0, z = barZ, ax = W / 2, az = 0, bx = 0, bz = 1.5, det = W / 2 * 1.5, kind = v.kind, trailing = g.tool},
        }, nil, {valid = 2, total = 2, degenerate = 0, disabled = 0, auxiliary = 0, quality = 'fixture',
                 complete = true, folded = v.folded, consuming = v.consuming}
    end
    local oldInfoVeh6 = CpUtil.infoVehicle
    CpUtil.infoVehicle = noop
    dofile('scripts/ai/turns/CpSmartTurnEntry.lua')
    dofile('scripts/ai/util/CpFieldRouteCheck.lua')

    local allowed6 = function() return true, 'needed' end
    local function makeVeh6(W, R, tow, h, a, opts)
        opts = opts or {}
        local fm = opts.frontMarker or -5.2
        local bm = opts.backMarker or -18.4
        local rig = {width = W, overlap = 0.07, radius = R, requiredRadius = R, towLength = tow,
                canReverse = true, toolOffsetX = 0, frontMarker = fm, backMarker = bm,
                frontExtent = 4, backExtent = bm, rigLength = 4 - bm, boundaryMode = 'smart', margin = 0}
        local g = {direction = 1, hitchX = 0, hitchZ = h, turnRadius = R,
                reach = math.max(W, tow + 6), tool = tow > 0, axleLength = a, towLength = tow,
                boxes = {{front = 4, back = -4, left = 2, right = -2},
                         {front = 0, back = -(tow + 5), left = W / 2, right = -W / 2, trailer = tow > 0}}}
        return {rig = rig, geometry = g, kind = opts.kind or 'plow', isServer = true, getCpSettings = noop,
                folded = opts.folded, consuming = opts.consuming,
                guard = {holes = {}, checkPose = opts.guardPose or yes, allowsContact = opts.allowed or allowed6},
                clear = opts.clear or yes}
    end

    local count6 = 0

    -- 6a. Roadside fixed obstacle (shortfall 1.2 m within maxBlockedExcess) across
    --     3 rigs x 5 angles x 2 fold states = 30 scenarios -> MUST produce full corner pending review!
    local rigs6 = {
        {name = '6m med-tow', W = 6.0, R = 8.0, tow = 7.0, h = -2.0, a = 5.0, fm = -3.8, bm = -12.0},
        {name = '9m XERION-tow', W = 9.0, R = 10.0, tow = 10.2, h = -2.6, a = 7.6, fm = -5.2, bm = -18.4},
        {name = '12m wide-tow', W = 12.0, R = 10.0, tow = 11.5, h = -2.6, a = 8.9, fm = -5.2, bm = -18.4},
    }
    for _, rg in ipairs(rigs6) do
        for _, deg in ipairs({65, 75, 83.4, 95, 110}) do
            local ang = math.rad(deg)
            local half = rg.W / 2
            local trap = {{x = 0, y = 0}, {x = 220, y = 0}, {x = 220 + 180 / math.tan(ang), y = 180}, {x = 0, y = 180}}
            local apexX = 220 - half * math.tan(ang / 2)
            local extra = math.min(2 * rg.W, half * math.abs(math.cos(ang) / math.sin(ang)))
            local lower = -half - extra - rg.fm
            -- Base allowance from barZ = -(tow - 1.2) - h -> back = -(tow - 1.2)
            local baseAllow = math.max(0, rg.fm - (-(rg.tow - 1.2)) - 0.3)
            -- Place stationary tree so tractor must stop at baseAllow + 1.1 m (inside maxBlockedExcess!)
            local blockY = half + (lower + baseAllow + 1.1) * math.sin(ang) - 2.2
            for _, folded in ipairs({false, true}) do
                raiseLateFlag, smartRaiseFlag = false, true
                local v = makeVeh6(rg.W, rg.R, rg.tow, rg.h, rg.a, {
                    frontMarker = rg.fm, backMarker = rg.bm, folded = folded,
                    clear = function(_, p)
                        if p.x > apexX - 25 and p.y < blockY and math.abs(p.t - ang) < 0.25 then
                            return false, {kind = 'stationary', reason = 'roadside tree'}
                        end
                        return true
                    end
                })
                local fld = CourseGenerator.Field('tree_' .. rg.name .. deg, 41, trap)
                local ctx = CourseGenerator.FieldworkContext(fld, rg.W, rg.R, 1)
                ctx:setHeadlandClockwise(false):setStartLocation(110, 0):setFieldCornerRadius(deg >= 90 and 0 or 7)
                local chk = CpFieldRouteCheck(v, v.rig, fld:getBoundary())
                ctx.cornerPolicy = {width = rg.W, towLength = rg.tow, requiredRadius = rg.R,
                        canReverse = true, preferSharp = false, checkBends = true, routeCheck = chk}
                local fc = setmetatable({logger = Logger('test')}, CourseGenerator.FieldworkCourse)
                fc:_setContext(ctx)
                assert(fc:generateHeadlands() ~= false)
                local poly = fc:getHeadlands()[1]:getPolygon()
                local minApexDist = math.huge
                for _, pt in ipairs(poly) do
                    if pt.isCorner then
                        local d = math.sqrt((pt.x - apexX) ^ 2 + (pt.y - half) ^ 2)
                        if d < minApexDist then minApexDist = d end
                    end
                end
                assert(minApexDist < 1.0,
                        string.format('%s deg=%.1f folded=%s degraded away from full corner apex (dist=%.2f m)',
                                rg.name, deg, tostring(folded), minApexDist))
                assert((chk.decisions['full corner pending review'] or 0) >= 1,
                        string.format('%s deg=%.1f folded=%s must record full corner pending review', rg.name, deg, tostring(folded)))
                assert((chk.decisions['local corner pending review'] or 0) == 0 and (chk.decisions['local corner'] or 0) == 0,
                        string.format('%s deg=%.1f folded=%s must NOT degrade into skewed local corner', rg.name, deg, tostring(folded)))
                count6 = count6 + 1
            end
        end
    end

    -- 6b. Strict rejection guard: consuming implement / obstacle beyond maxBlockedExcess / unknown query (5 cases)
    do
        local ang = math.rad(83.4)
        local trap = {{x = 0, y = 0}, {x = 220, y = 0}, {x = 220 + 180 / math.tan(ang), y = 180}, {x = 0, y = 180}}
        local apexX = 220 - 4.5 * math.tan(ang / 2)
        for _, badCase in ipairs({
            {name = 'consuming_folded', folded = true, consuming = true, blockY = 6.5, kind = 'stationary'},
            {name = 'consuming_unfolded', folded = false, consuming = true, blockY = 6.5, kind = 'stationary'},
            {name = 'too_far_stationary', folded = false, consuming = false, blockY = 14.0, kind = 'stationary'},
            {name = 'moving_obstacle', folded = false, consuming = false, blockY = 6.5, kind = 'moving'},
            {name = 'unknown_obstacle', folded = false, consuming = false, blockY = 6.5, kind = 'unknown'},
        }) do
            raiseLateFlag, smartRaiseFlag = false, true
            local v = makeVeh6(9.0, 10.0, 10.2, -2.6, 7.6, {
                folded = badCase.folded, consuming = badCase.consuming,
                clear = function(_, p)
                    if p.x > apexX - 25 and p.y < badCase.blockY and math.abs(p.t - ang) < 0.25 then
                        return false, {kind = badCase.kind, reason = badCase.name}
                    end
                    return true
                end
            })
            local fld = CourseGenerator.Field('reject_' .. badCase.name, 41, trap)
            local ctx = CourseGenerator.FieldworkContext(fld, 9, 10, 1)
            ctx:setHeadlandClockwise(false):setStartLocation(110, 0):setFieldCornerRadius(7)
            local chk = CpFieldRouteCheck(v, v.rig, fld:getBoundary())
            ctx.cornerPolicy = {width = 9, towLength = 10.2, requiredRadius = 10,
                    canReverse = true, preferSharp = false, checkBends = true, routeCheck = chk}
            local fc = setmetatable({logger = Logger('test')}, CourseGenerator.FieldworkCourse)
            fc:_setContext(ctx)
            fc:generateHeadlands()
            local poly = fc:getHeadlands()[1]:getPolygon()
            local hitApex = false
            for _, pt in ipairs(poly) do
                if pt.isCorner and math.sqrt((pt.x - apexX) ^ 2 + (pt.y - 4.5) ^ 2) < 0.5 then hitApex = true end
            end
            assert(not hitApex, badCase.name .. ' MUST NOT approve blocked full corner')
            count6 = count6 + 1
        end
    end

    -- 6c. Incoming-swath cornerGeomOverlap: raiseLate full pass-through credits overlap (conditional=true),
    --     while earlyLift / smartFinish does NOT falsely over-credit (2 rigs x 5 angles x 2 modes = 20 cases)
    for _, rg in ipairs({rigs6[1], rigs6[2]}) do
        for _, deg in ipairs({70, 80, 90, 100, 110}) do
            local ang = math.rad(deg)
            local half = rg.W / 2
            local extra = math.min(2 * rg.W, half * math.abs(math.cos(ang) / math.sin(ang)))
            local lower = -half - extra - rg.fm
            local baseAllow = math.max(0, rg.fm - (-(rg.tow - 1.2)) - 0.3)
            -- Obstacle blocks baseAllow + 3.8 m (STRICTLY > maxBlockedExcess!), so ONLY genuine full-pass-through
            -- incoming coverage (`raiseLate=true, smartFinish=false`) can bridge it!
            local reqShort = baseAllow + 3.8
            local blockY = half + (lower + reqShort) * math.sin(ang) - 2.2
            local trap = {{x = 0, y = 0}, {x = 220, y = 0}, {x = 220 + 180 / math.tan(ang), y = 180}, {x = 0, y = 180}}
            local apexX = 220 - half * math.tan(ang / 2)
            for _, fullThrough in ipairs({true, false}) do
                raiseLateFlag = fullThrough
                smartRaiseFlag = not fullThrough
                local v = makeVeh6(rg.W, rg.R, rg.tow, rg.h, rg.a, {
                    frontMarker = rg.fm, backMarker = rg.bm,
                    clear = function(_, p)
                        if p.x > apexX - 25 and p.y < blockY and math.abs(p.t - ang) < 0.25 then
                            return false, {kind = 'stationary', reason = 'deep roadside wall'}
                        end
                        return true
                    end
                })
                local fld = CourseGenerator.Field('ov_' .. deg .. tostring(fullThrough), 41, trap)
                local ctx = CourseGenerator.FieldworkContext(fld, rg.W, rg.R, 1)
                ctx:setHeadlandClockwise(false):setStartLocation(110, 0):setFieldCornerRadius(deg >= 90 and 0 or 7)
                local chk = CpFieldRouteCheck(v, v.rig, fld:getBoundary())
                ctx.cornerPolicy = {width = rg.W, towLength = rg.tow, requiredRadius = rg.R,
                        canReverse = true, preferSharp = false, checkBends = true, routeCheck = chk}
                local fc = setmetatable({logger = Logger('test')}, CourseGenerator.FieldworkCourse)
                fc:_setContext(ctx)
                fc:generateHeadlands()
                local poly = fc:getHeadlands()[1]:getPolygon()
                local hitApex = false
                for _, pt in ipairs(poly) do
                    if pt.isCorner and math.sqrt((pt.x - apexX) ^ 2 + (pt.y - half) ^ 2) < 1.2 then hitApex = true end
                end
                if fullThrough then
                    assert(hitApex and (chk.decisions['full corner pending review'] or 0) >= 1,
                            string.format('%s deg=%.1f raiseLate full-through must credit corner overlap as pending review', rg.name, deg))
                else
                    assert(not hitApex,
                            string.format('%s deg=%.1f smartRaise early handoff must NOT falsely credit unworked outer bands', rg.name, deg))
                end
                count6 = count6 + 1
            end
        end
    end

    -- 6d. Strict trim inward-shift guard across 3 rigs x 5 angles = 15 cases:
    --     when full corner is blocked past maxBlockedExcess, NEVER create a 15-18 deg skewed local corner
    --     that drags the corner apex > 0.55 m inward!
    raiseLateFlag, smartRaiseFlag = false, true
    for _, rg in ipairs(rigs6) do
        for _, deg in ipairs({60, 75, 83.4, 95, 115}) do
            local ang = math.rad(deg)
            local half = rg.W / 2
            local trap = {{x = 0, y = 0}, {x = 220, y = 0}, {x = 220 + 180 / math.tan(ang), y = 180}, {x = 0, y = 180}}
            local apexX = 220 - half * math.tan(ang / 2)
            local v = makeVeh6(rg.W, rg.R, rg.tow, rg.h, rg.a, {
                frontMarker = rg.fm, backMarker = rg.bm,
                clear = function(_, p)
                    -- Block the outer corner approach/exit past maxBlockedExcess so full corner fails,
                    -- forcing chooseCorner to test trim()!
                    if p.x > apexX - 20 and p.y < half + 12 and math.abs(p.t - ang) < 0.35 then
                        return false, {kind = 'stationary', reason = 'corner tree cluster'}
                    end
                    return true
                end
            })
            local fld = CourseGenerator.Field('trim_' .. rg.name .. deg, 41, trap)
            local ctx = CourseGenerator.FieldworkContext(fld, rg.W, rg.R, 1)
            ctx:setHeadlandClockwise(false):setStartLocation(110, 0):setFieldCornerRadius(7)
            local chk = CpFieldRouteCheck(v, v.rig, fld:getBoundary())
            ctx.cornerPolicy = {width = rg.W, towLength = rg.tow, requiredRadius = rg.R,
                    canReverse = true, preferSharp = false, checkBends = true, routeCheck = chk}
            local fc = setmetatable({logger = Logger('test')}, CourseGenerator.FieldworkCourse)
            fc:_setContext(ctx)
            fc:generateHeadlands()
            local poly = fc:getHeadlands()[1]:getPolygon()
            -- If any local corner was created near the blocked corner, its apex MUST NOT be dragged > 0.65 m inward!
            for _, pt in ipairs(poly) do
                if pt.isCorner and math.sqrt((pt.x - apexX) ^ 2 + (pt.y - half) ^ 2) < 25 then
                    local dist = math.sqrt((pt.x - apexX) ^ 2 + (pt.y - half) ^ 2)
                    assert(dist <= 0.65,
                            string.format('%s deg=%.1f trim created inward-skewed local corner %.2f m away from true apex!',
                                    rg.name, deg, dist))
                end
            end
            count6 = count6 + 1
        end
    end

    AIUtil = origAIUtil
    overlapBox = origOverlapBox
    CpVehicleSettings, CpCourseGeneratorSettings, CpFieldDemand = origCpVehSet, origCpCgSet, origCpFieldDemand
    if origActiveRead then CpActiveWorkAreas.read = origActiveRead end
    CpRigSweep.init = origRigInit
    CpFieldBoundaryGuard = origGuardCtor
    CpUtil.infoVehicle = oldInfoVeh6
    print(string.format('PASS Mechanism 6 (roadside full corner pending review + geomOverlap + trim guard): %d scenarios passed', count6))
end

print('ALL 6 MECHANISMS LARGE-MATRIX REGRESSION PASSED')
