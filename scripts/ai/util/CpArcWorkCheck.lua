--- Work-space prediction shared by the generator and the field worker.
--- Path points use game x,z. Headings and the hitch integrator use x,-z.
CpArcWorkCheck = {}

local function finite(x)
    return type(x) == 'number' and x > -math.huge and x < math.huge
end

local function distance(a,b)
    return math.sqrt((b.x-a.x)^2 + (b.z-a.z)^2)
end

local function heading(a,b)
    return math.atan2(a.z-b.z, b.x-a.x)
end

local function delta(a,b)
    return math.atan2(math.sin(b-a), math.cos(b-a))
end

local function ease(v)
    v = math.min(1, math.max(0, v))
    return v*v*(3-2*v)
end

-- True delayed turn-in + constant-radius wide sweep + early exit return:
-- Keep the incoming straight strictly un-offset (zero early verge drift),
-- delay turning past `first` along the incoming tangent, arc around the corner
-- at a drivable constant radius Rw >= 1.06 * minRadius, and return promptly
-- onto the outgoing straight so the towed implement never tears open the inner seam.
function CpArcWorkCheck.compensate(path, first, last, signedTurn, radius, tow, width, scale, minRadius)
    if path then
        for _, p in ipairs(path) do p.offset = nil end
    end
    scale = scale == nil and 1 or scale
    if not finite(tow) or tow <= 0.1 or not finite(radius) or radius <= 0 or
            not finite(signedTurn) or not finite(width) or width <= 0 or
            not finite(scale) or scale <= 0 or not first or not last or first >= last then return 0 end
    local length, stations = 0, {0}
    for i = 2, #path do
        length = length + distance(path[i-1], path[i])
        stations[i] = length
    end
    local a, b = stations[first], stations[last]
    if not a or not b or b <= a then return 0 end
    local availExit = length - b
    if availExit < 2.0 then return 0 end

    local absTurn = math.abs(signedTurn)
    local limit = math.min(width / 2, AIUtil.getOffsetForTowBarLength(radius, tow))
    local response = 1 - math.exp(-math.min(b - a, radius * absTurn) / tow)
    local targetPeak = limit * response * scale
    if targetPeak < 0.05 then return 0 end

    local effectiveMinR = (finite(minRadius) and minRadius > 0) and minRadius or
            (finite(path.minimumRadius) and path.minimumRadius > 0 and path.minimumRadius) or radius
    local safeR = 1.15 * math.max(effectiveMinR, 1)

    local pA, pB = path[first], path[last]
    local t1 = first > 1 and heading(path[first - 1], pA) or heading(pA, path[first + 1])
    local t2 = last < #path and heading(pB, path[last + 1]) or heading(path[last - 1], pB)
    local turn = delta(t1, t2)
    local sinT = math.sin(turn)
    local sign = signedTurn > 0 and 1 or -1

    local isTightConvex = (path.convex ~= false) and (radius <= 1.35 * math.max(effectiveMinR, 1))
    local useGeomArc = isTightConvex and math.abs(sinT) >= 0.30 and math.abs(turn) < math.rad(150) and (turn * signedTurn > 0)
    local vx, vy, inLen, outLen
    if useGeomArc then
        local dx, dy = pB.x - pA.x, (-pB.z) - (-pA.z)
        inLen = (dx * math.sin(t2) - dy * math.cos(t2)) / sinT
        outLen = (dy * math.cos(t1) - dx * math.sin(t1)) / sinT
        if inLen > 0.5 and outLen > 0.5 and math.max(inLen, outLen) < 80 then
            vx, vy = pA.x + inLen * math.cos(t1), -pA.z + inLen * math.sin(t1)
        else
            useGeomArc = false
        end
    end

    if useGeomArc then
        local halfA = math.abs(turn) / 2
        local tanH = math.tan(halfA)
        local secH = 1 / math.cos(halfA)
        local rMinArc = 1.06 * math.max(effectiveMinR, 1)
        local Rw = math.max(rMinArc, radius - (radius - rMinArc) * scale)
        local gainFromRw = math.max(0, (radius - Rw) * (secH - 1))
        local needApex = math.max(0, targetPeak - gainFromRw)
        local eOut = math.min(targetPeak * 0.85, needApex * 1.15)
        local exitRamp = math.max(tow * 0.8, math.sqrt(5.2 * safeR * math.max(eOut, 0.1)), 2.5)
        if exitRamp > availExit then
            exitRamp = availExit
            eOut = math.min(eOut, (exitRamp * exitRamp) / (5.2 * safeR))
        end

        local shiftIn = eOut / math.abs(sinT)
        local vpx, vpy = vx + shiftIn * math.cos(t1), vy + shiftIn * math.sin(t1)
        local T = Rw * tanH
        local delay = inLen + shiftIn - T
        if delay < 0 then
            Rw = math.max(rMinArc, (inLen + shiftIn) / tanH)
            T = Rw * tanH
            delay = math.max(0, inLen + shiftIn - T)
        end
        local p1x, p1y = pA.x + delay * math.cos(t1), -pA.z + delay * math.sin(t1)
        local cx, cy = p1x - sign * Rw * math.sin(t1), p1y + sign * Rw * math.cos(t1)
        local p2x, p2y = vpx + T * math.cos(t2), vpy + T * math.sin(t2)
        local p2OutFromB = (p2x - pB.x) * math.cos(t2) + (p2y - (-pB.z)) * math.sin(t2)
        local rampStartD = b + math.max(0, p2OutFromB)
        local actualExit = math.min(math.max(0, length - rampStartD), exitRamp)
        if actualExit < 1.5 then eOut = 0 end
        local finishD = math.min(length, rampStartD + actualExit)

        local maxOff = 0
        local maxCap = width * 0.6
        for i = first, #path do
            local d = stations[i]
            local p = path[i]
            local px, py = p.x, -p.z
            local t = i < #path and heading(p, path[i + 1]) or heading(path[i - 1], p)
            local ox, oy = math.sin(t), -math.cos(t)
            local off = 0
            if i <= last then
                local along1 = (px - pA.x) * math.cos(t1) + (py - (-pA.z)) * math.sin(t1)
                local along2 = (px - p2x) * math.cos(t2) + (py - p2y) * math.sin(t2)
                if along1 <= delay and math.abs(delta(t1, t)) < math.rad(35) then
                    local denom = -ox * math.sin(t1) + oy * math.cos(t1)
                    if math.abs(denom) > 0.25 then
                        off = ((px - pA.x) * math.sin(t1) - (py + pA.z) * math.cos(t1)) / denom
                    end
                elseif along2 >= 0 and math.abs(delta(t2, t)) < math.rad(35) then
                    local frac = finishD > rampStartD and ease((finishD - d) / (finishD - rampStartD)) or 0
                    local targetOff = sign * eOut * frac
                    local denom = -ox * math.sin(t2) + oy * math.cos(t2)
                    if math.abs(denom) > 0.25 then
                        local baseOff = ((px - pB.x) * math.sin(t2) - (py + pB.z) * math.cos(t2)) / denom
                        off = baseOff + targetOff / math.max(0.5, math.abs(denom))
                    else
                        off = targetOff
                    end
                else
                    local rx, ry = px - cx, py - cy
                    local bq = rx * ox + ry * oy
                    local cq = rx * rx + ry * ry - Rw * Rw
                    local disc = bq * bq - cq
                    if disc >= 0 then
                        local root = math.sqrt(disc)
                        local s1, s2 = -bq + root, -bq - root
                        if sign > 0 then
                            off = (s1 >= -0.2 and (s2 < -0.2 or math.abs(s1) < math.abs(s2))) and s1 or s2
                        else
                            off = (s1 <= 0.2 and (s2 > 0.2 or math.abs(s1) < math.abs(s2))) and s1 or s2
                        end
                    end
                end
                if off * sign < 0 then off = 0 end
                if math.abs(off) > maxCap then off = sign * maxCap end
            elseif d < finishD and eOut > 1e-4 then
                if d <= rampStartD then
                    off = sign * eOut
                else
                    off = sign * eOut * ease((finishD - d) / math.max(0.1, finishD - rampStartD))
                end
            end
            if math.abs(off) > 1e-4 then
                p.offset = off
                if math.abs(off) > maxOff then maxOff = math.abs(off) end
            end
        end
        return maxOff
    end

    -- Smooth C1 concentric outer-arc compensation for concave bends, large-radius
    -- concentric headland curves (radius > 1.35 * minRadius), and shallow bends:
    -- NEVER shrink the arc radius back toward rMinArc. Keep incoming straight d <= a
    -- strictly at 0, smoothly build outward offset along [a, b] matching two-body
    -- off-tracking so the implement tracks the target concentric arc without tearing
    -- open the inner seam, and rejoin the outgoing straight with a C1 cubic Hermite.
    local tKin = (finite(path.effTow) and path.effTow >= 0) and path.effTow or tow
    if tKin <= 0.1 then return 0 end
    local cLimit = math.min(width / 2, AIUtil.getOffsetForTowBarLength(radius, tKin))
    local peak = cLimit * scale
    if peak < 0.05 then return 0 end

    -- Critically-damped C1 rise g(s) = 1 - (1 + s/tau)*exp(-s/tau):
    -- g(0) = 0, g'(0) = 0 (zero entry kink), max negative curvature -e^-2 / tau^2
    -- at s = 2*tau where g(2*tau) = 0.594. Size tau so the offset arc NEVER dips
    -- below safeR or the base arc's local curvature, at ANY scale (0.25..1.0).
    local isTightBase = radius <= 1.30 * effectiveMinR
    local rBase = isTightBase and math.max(1, math.min(radius, effectiveMinR)) or math.max(1, radius)
    local allowedK = isTightBase and (1 / (0.97 * rBase)) or math.max(1 / safeR, 1 / rBase)
    local headroom = math.max(1e-4, allowedK - 1 / (rBase + 0.594 * peak))
    local tauCurv = math.sqrt(0.138 * peak / headroom)
    -- Also keep outward entry curvature g''(0)*peak = peak/tau^2 <= 1/safeR + 1/R
    local tauEntry = math.sqrt(peak / (1 / safeR + 1 / math.max(radius, 1)))
    local tau = math.max(0.38 * tKin, 1.5, tauCurv, tauEntry)
    local function evalF(s)
        local u = s / tau
        local e = math.exp(-u)
        return 1 - (1 + u) * e, (u / tau) * e
    end

    local arcLen = b - a
    local fB, dfB = evalF(arcLen)
    local endOff = peak * fB
    local endSlope = peak * dfB
    -- On [b, b + crestLen] (already on the outgoing straight), decelerate the
    -- remaining outward slope smoothly to 0 with bounded curvature <= 1/(1.15*safeR),
    -- so there is ZERO slope kink at `b` even on short 45 deg arcs, and then ease
    -- back to 0 on [b + crestLen, finishD].
    local maxCrestFrac = 0.35
    local minCrest = radius <= 1.35 * math.max(effectiveMinR, 1) and 1.8 or 0
    local crestLen = endSlope > 1e-4 and math.max(minCrest, endSlope * safeR * 1.2) or
            (minCrest > 0 and availExit >= 6.0 and math.min(2.0, availExit * 0.15) or 0)
    if crestLen > availExit * maxCrestFrac then
        local capLen = availExit * maxCrestFrac
        if endSlope > 1e-4 and capLen > 0.5 then
            local factor = math.min(1, capLen / (endSlope * safeR * 1.2))
            peak = peak * factor
            endOff = peak * fB
            endSlope = peak * dfB
        end
        crestLen = capLen
    end
    local crestOff = endOff + 0.5 * endSlope * crestLen
    local exitAvail = math.max(2.0, availExit - crestLen)
    local exitSpan = math.max(3.5, 0.55 * tow, math.sqrt(6.0 * safeR * math.max(crestOff, 0.05)))
    if exitSpan > exitAvail then
        local maxCrest = (exitAvail * exitAvail) / (6.0 * safeR)
        if crestOff > maxCrest and crestOff > 1e-6 then
            local factor = maxCrest / crestOff
            peak = peak * factor
            endOff = peak * fB
            endSlope = peak * dfB
            crestOff = endOff + 0.5 * endSlope * crestLen
        end
        exitSpan = exitAvail
    end
    if peak < 0.05 then return 0 end

    local rampStart = b + crestLen
    local finishD = rampStart + exitSpan
    local maxOff = 0
    local maxCap = width * 0.6
    for i = first, #path do
        local d = stations[i]
        local off = 0
        if d > a and d <= b then
            off = peak * evalF(d - a)
        elseif d > b and d <= rampStart and crestLen > 1e-4 then
            local t = d - b
            off = endOff + endSlope * t - 0.5 * (endSlope / crestLen) * t * t
        elseif d > rampStart and d < finishD then
            off = crestOff * ease((finishD - d) / exitSpan)
        end
        if off > maxCap then off = maxCap end
        if off > 1e-4 then
            path[i].offset = sign * off
            if off > maxOff then maxOff = off end
        end
    end
    return maxOff
end

-- Log on a configuration or quality change, never for every candidate
-- or every frame of the same contact check.
local lastReport = setmetatable({}, {__mode='k'})

local function describe(vehicle, mode, report)
    local label = mode == true and 'active' or mode == 'preview' and 'preview' or 'pre-contact'
    local previous = lastReport[vehicle] or {}
    local summary = string.format('%d/%d valid, %d degenerate, %d disabled, %d auxiliary, %s',
            report.valid, report.total, report.degenerate, report.disabled, report.auxiliary, report.quality)
    if report.reason then
        local failures = {}
        for reason, count in pairs(report.rejected) do failures[#failures + 1] = reason .. '=' .. count end
        table.sort(failures)
        summary = summary .. ' (' .. table.concat(failures, ', ') .. ')'
    end
    local record = previous[label]
    if not record or record.summary ~= summary and g_time >= record.nextLog then
        CpUtil.infoVehicle(vehicle, 'Work areas [%s]: %s', label, summary)
        previous[label] = {summary=summary, nextLog=g_time+5000}
        lastReport[vehicle] = previous
    end
end

-- Only an unfolded measurement of this configuration may stand in for a
-- parked implement. Store numbers in the tool frame, never scene nodes or
-- evidence of soil contact. A restored face is for the preview only.
local expanded = setmetatable({}, {__mode='k'})
local function previewFaces(vehicle,g,width,areas,report,mode)
    if not report.complete or report.unknownOperation or not report.straight then return areas end
    if report.folded and mode ~= 'preview' then return areas end
    local sig,ready = CpActiveWorkAreas.signature(vehicle,true)
    if not sig or not ready then return areas end
    local key = table.concat({sig, tostring(width), tostring(g.direction),
            tostring(g.tool and g.tool.rootNode)}, '/')
    local snapshot = expanded[vehicle]
    if report.folded then
        -- Joint translations fluctuate a few millimetres on slopes.
        if not snapshot or snapshot.key ~= key or math.abs(snapshot.x-(g.hitchX or 0))>0.01 or
                math.abs(snapshot.z-(g.hitchZ or 0))>0.01 then return areas end
        report.expandedReference = true
        report.quality = 'folded, measured unfolded reference'
        areas = {}
        for i,a in ipairs(snapshot) do
            areas[i] = {x=a.x,z=a.z,ax=a.ax,az=a.az,bx=a.bx,bz=a.bz,
                    det=a.det,kind=a.kind,trailing=a.trailing}
        end
    else
        snapshot = {key=key,x=g.hitchX or 0,z=g.hitchZ or 0}
        for i,a in ipairs(areas) do
            snapshot[i] = {x=a.x,z=a.z,ax=a.ax,az=a.az,bx=a.bx,bz=a.bz,
                    det=a.det,kind=a.kind,trailing=a.trailing}
        end
        expanded[vehicle] = snapshot
    end
    return areas
end

-- Partial results preserve intact faces for diagnosis. They must never
-- authorize an unchecked section, nor certify a full working width.
function CpArcWorkCheck.measure(vehicle, g, width, mode)
    if not g or g.incomplete or not g.direction or not finite(width) or width <= 0 then
        return nil, {complete=false, quality='unavailable', valid=0, total=0, reason='incomplete rig geometry'}
    end
    local areas, _, report = CpActiveWorkAreas.read(vehicle, g, mode)
    areas = previewFaces(vehicle,g,width,areas,report,mode)
    areas.kinds, areas.count = {}, 0
    for _, face in ipairs(areas) do
        if not areas.kinds[face.kind] then
            areas.count = areas.count + 1
            areas.kinds[face.kind] = areas.count
        end
        face.kind = areas.kinds[face.kind]
    end
    areas.complete, areas.report = report.complete, report
    describe(vehicle, mode, report)
    if #areas == 0 then return nil, report end
    return areas, report
end

-- A last resort for the ordinary lowering guard only. The measured body
-- box already encloses the AI markers, intact work faces and safety margin.
-- It is intentionally larger than the likely contact area. The caller must
-- still establish land access and crop safety throughout this envelope.
function CpArcWorkCheck.contactEnvelope(vehicle, g, width)
    if not g or g.incomplete or not g.direction or g.unsupportedVerge or not finite(width) or width <= 0 then
        return nil, 'incomplete rig geometry'
    end
    local ok, tool, reason = pcall(CpActiveWorkAreas.markerTool, vehicle, width)
    if not ok then return nil, 'marker read failed' end
    if not tool then return nil, reason end
    local body
    for _, box in ipairs(g.boxes) do
        if box.working then
            if body then return nil, 'ambiguous working body' end
            body = box
        end
    end
    if not body or not body.measuredBody or body.trailer ~= (g.tool == tool) or
            (body.part == 'tractor') ~= (vehicle == tool) or body.left-body.right < width then
        return nil, 'unverified working body'
    end
    return {{x=body.right, z=body.back, ax=body.left-body.right, az=0,
            bx=0, bz=body.front-body.back, trailing=body.trailer},
            complete=false, contactOnly=true, report={quality='markers', reason='contact envelope only'}}
end

-- Project to the straight tractor frame. Only after each requested
-- operation spans the chosen swath may a folded preview inform timing.
-- The temporary verified flag is local to makeBands, never the ledger.
function CpArcWorkCheck.straightProfile(areas, g, width, offset)
    if not areas or not areas.complete then
        return nil, areas and areas.report and areas.report.reason or 'working geometry unavailable'
    end
    if #areas > 32 then return nil, 'work area budget' end
    if not finite(width) or width <= 0 or not finite(offset) then return nil, 'invalid work width or offset' end
    local profile = {axis={x=0, z=0, dx=0, dz=1}, areas={}, kinds={}}
    local lo, hi = math.huge, -math.huge
    for i, a in ipairs(areas) do
        local x = a.x + (a.trailing and g.hitchX or 0)
        local z = a.z + (a.trailing and g.hitchZ or 0)
        profile.kinds[a.kind] = true
        profile.areas[i] = {x=x, z=z, ax=a.ax, az=a.az, bx=a.bx, bz=a.bz,
                det=a.det, kind=a.kind, verified=true}
        lo = math.min(lo, x+math.min(0,a.ax)+math.min(0,a.bx))
        hi = math.max(hi, x+math.max(0,a.ax)+math.max(0,a.bx))
    end
    if math.abs(hi-lo-width) > 0.2 or math.abs((hi+lo)/2-offset) > 0.2 then
        return nil, 'working span or offset mismatch'
    end
    local bands, front, back, low, high = CpFieldWorkCoverage.makeBands(profile, width, offset)
    if not bands then return nil, 'discontinuous working span' end
    for _, face in ipairs(profile.areas) do face.verified = nil end
    areas.contiguousWidth, areas.contiguousOffset = width, offset
    return {areas=areas, faces=profile.areas, bands=bands, front=front, back=back, lo=low, hi=high}
end

local function bodyFrame(g, pose, area)
    local x,z,t = pose.x,-pose.y,pose.t
    if area.trailing then
        x = x + math.cos(t)*g.hitchZ - math.sin(t)*g.hitchX
        z = z - math.sin(t)*g.hitchZ - math.cos(t)*g.hitchX
        t = pose.tTrailer
    end
    return x,z,math.cos(t),math.sin(t)
end

-- Project an area (local x left, z forward) onto the ground plane.
local function worldArea(g, pose, area)
    local x,z,c,s = bodyFrame(g,pose,area)
    return {x=x+c*area.z-s*area.x, z=z-s*area.z-c*area.x,
            ax=c*area.az-s*area.ax, az=-s*area.az-c*area.ax,
            bx=c*area.bz-s*area.bx, bz=-s*area.bz-c*area.bx, kind=area.kind}
end

-- Seed the short braking prediction with the observed ground projection.
-- Keep the measured slope and hydraulic displacement for this update only.
local function localFace(g,pose,area,face)
    local x,z,c,s = bodyFrame(g,pose,area)
    local dx,dz = face.x-x,face.z-z
    return {x=-s*dx-c*dz, z=c*dx-s*dz, trailing=area.trailing,
            ax=-s*face.ax-c*face.az, az=c*face.ax-s*face.az,
            bx=-s*face.bx-c*face.bz, bz=c*face.bx-s*face.bz}
end

CpArcWorkCheck.worldArea = worldArea

local function inParallelogram(px, pz, f, det)
    local dx, dz = px - f.x, pz - f.z
    local u = (dx * f.bz - dz * f.bx) / det
    local v = (dz * f.ax - dx * f.az) / det
    return u >= -1e-6 and u <= 1 + 1e-6 and v >= -1e-6 and v <= 1 + 1e-6
end

local function inTriangle(px, pz, ax, az, bx, bz, cx, cz)
    local area = (bx - ax) * (cz - az) - (bz - az) * (cx - ax)
    local absArea = math.abs(area)
    if absArea < 1e-6 then return false end
    local eps = 1e-6 * absArea
    local c1 = (bx - ax) * (pz - az) - (bz - az) * (px - ax)
    local c2 = (cx - bx) * (pz - bz) - (cz - bz) * (px - bx)
    local c3 = (ax - cx) * (pz - cz) - (az - cz) * (px - cx)
    if area > 0 then
        return c1 >= -eps and c2 >= -eps and c3 >= -eps
    end
    return c1 <= eps and c2 <= eps and c3 <= eps
end

local function inQuad(px, pz, x1, z1, x2, z2, x3, z3, x4, z4)
    return inTriangle(px, pz, x1, z1, x2, z2, x3, z3) or inTriangle(px, pz, x1, z1, x3, z3, x4, z4)
end

-- Build a swept footprint connecting consecutive work-area poses f0 -> f1 so
-- shallow implements (< 0.85 m deep) never leave false zebra-striped gaps.
function CpArcWorkCheck.sweptShape(f0, f1)
    if not f1 then return nil end
    local det1 = f1.ax * f1.bz - f1.az * f1.bx
    if not finite(det1) or math.abs(det1) < 0.0001 then return nil end
    local q00x, q00z = f1.x, f1.z
    local q10x, q10z = q00x + f1.ax, q00z + f1.az
    local q01x, q01z = q00x + f1.bx, q00z + f1.bz
    local q11x, q11z = q10x + f1.bx, q10z + f1.bz
    local minX = math.min(q00x, q10x, q01x, q11x)
    local maxX = math.max(q00x, q10x, q01x, q11x)
    local minZ = math.min(q00z, q10z, q01z, q11z)
    local maxZ = math.max(q00z, q10z, q01z, q11z)
    local shape = {
        f1 = f1, det1 = det1,
        q00x = q00x, q00z = q00z, q10x = q10x, q10z = q10z,
        q01x = q01x, q01z = q01z, q11x = q11x, q11z = q11z,
        minX = minX, maxX = maxX, minZ = minZ, maxZ = maxZ
    }
    if f0 then
        local det0 = f0.ax * f0.bz - f0.az * f0.bx
        local moved = (f1.x - f0.x)^2 + (f1.z - f0.z)^2 > 1e-6 or
                (f1.ax - f0.ax)^2 + (f1.az - f0.az)^2 > 1e-6 or
                (f1.bx - f0.bx)^2 + (f1.bz - f0.bz)^2 > 1e-6
        if moved and finite(det0) and math.abs(det0) >= 0.0001 then
            local p00x, p00z = f0.x, f0.z
            local p10x, p10z = p00x + f0.ax, p00z + f0.az
            local p01x, p01z = p00x + f0.bx, p00z + f0.bz
            local p11x, p11z = p10x + f0.bx, p10z + f0.bz
            shape.f0, shape.det0 = f0, det0
            shape.p00x, shape.p00z, shape.p10x, shape.p10z = p00x, p00z, p10x, p10z
            shape.p01x, shape.p01z, shape.p11x, shape.p11z = p01x, p01z, p11x, p11z
            shape.minX = math.min(minX, p00x, p10x, p01x, p11x)
            shape.maxX = math.max(maxX, p00x, p10x, p01x, p11x)
            shape.minZ = math.min(minZ, p00z, p10z, p01z, p11z)
            shape.maxZ = math.max(maxZ, p00z, p10z, p01z, p11z)
        end
    end
    return shape
end

function CpArcWorkCheck.inSweptShape(px, pz, s)
    if inParallelogram(px, pz, s.f1, s.det1) then return true end
    if not s.f0 then return false end
    if inParallelogram(px, pz, s.f0, s.det0) then return true end
    return inQuad(px, pz, s.p00x, s.p00z, s.p10x, s.p10z, s.q10x, s.q10z, s.q00x, s.q00z) or
            inQuad(px, pz, s.p01x, s.p01z, s.p11x, s.p11z, s.q11x, s.q11z, s.q01x, s.q01z) or
            inQuad(px, pz, s.p00x, s.p00z, s.p01x, s.p01z, s.q01x, s.q01z, s.q00x, s.q00z) or
            inQuad(px, pz, s.p10x, s.p10z, s.p11x, s.p11z, s.q11x, s.q11z, s.q10x, s.q10z)
end

-- A wide section may take several updates. The optional cursor is the
-- number of points already checked in this exact projected footprint.
local function inside(a, allowed, cursor, budget)
    local w = math.sqrt(a.ax*a.ax+a.az*a.az)
    local h = math.sqrt(a.bx*a.bx+a.bz*a.bz)
    if not finite(w+h) or not finite(a.x) or not finite(a.z) or
            math.abs(a.x)>65536 or math.abs(a.z)>65536 or
            math.abs(a.ax*a.bz-a.az*a.bx) < 0.0001 then return nil,nil,nil,nil,'invalid work area' end
    local n,m = math.max(1,math.ceil(w)),math.max(1,math.ceil(h))
    if n*m > 512 then return nil,nil,nil,nil,'work area budget' end
    local count = (n+1)*(m+1)
    cursor = cursor or 0
    local stop = math.min(count, cursor + (budget or count))
    for i = cursor, stop-1 do
        local u, v = math.floor(i/(m+1))/n, (i%(m+1))/m
        local x,z = a.x+u*a.ax+v*a.bx, a.z+u*a.az+v*a.bz
        local permission, reason = allowed(x,z)
        if permission == false then return false,x,z,nil,reason or 'work face outside authorized area' end
        if permission ~= true then return nil,x,z,nil,reason or 'work permission unavailable' end
    end
    if stop < count then return nil,nil,nil,stop end
    return true,nil,nil,stop
end

function CpArcWorkCheck.workAllowed(geometry, areas, pose, allowed, useCurrent, allowFolded)
    if not areas or #areas == 0 or not (areas.complete or areas.contactOnly) then
        return nil,nil,nil,areas and areas.report and areas.report.reason or 'working geometry unavailable'
    end
    if not allowFolded and areas.report and areas.report.folded then return nil,nil,nil,'folded preview only' end
    if not geometry or not pose or not finite(pose.t) or not finite(pose.x) or not finite(pose.y) or
            geometry.tool and not finite(pose.tTrailer) then return nil,nil,nil,'unmeasured working pose' end
    -- A sectional tool can have many small faces. Budget actual probes,
    -- independently of the prediction engine's section and band limits.
    local budget = 4096
    for _, area in ipairs(areas) do
        local face, problem
        if useCurrent and not areas.contactOnly then
            -- Reconstructing a current contact from yaw and a cached hitch
            -- would lose roll, pitch and the current hydraulic displacement.
            face, problem = CpActiveWorkAreas.footprint(area.nodes)
            if not face then return nil,nil,nil,problem or 'current contact unavailable' end
            area.runout = localFace(geometry,pose,area,face)
        else
            face = worldArea(geometry,pose,area.runout or area)
        end
        local ok,x,z,cost,reason = inside(face, allowed, 0, budget)
        if not ok then return ok,x,z,reason or 'contact probe budget' end
        budget = budget-cost
    end
    return true
end

-- A chain of short segments has triangular gaps between the outside
-- ends of consecutive rectangles. Include that sector in the ground audit.
function CpArcWorkCheck.targets(path, width)
    local points, first, last = {}, path.first, path.last
    if not first or not last or first < 1 or last > #path or first >= last then return end
    local half = width/2 - math.min(0.1,width/8)
    local columns = 2*math.ceil(half)
    local function point(p, t, d, side, edge)
        points[#points+1] = {x=p.x+d*math.cos(t)-side*math.sin(t),
            z=p.z-d*math.sin(t)-side*math.cos(t),edgeIx=edge,side=side}
    end
    for i = first, last do
        local p,q = path[i],path[i+1]
        if not q then break end
        local t = heading(p,q)
        if i < last then
            local length = distance(p,q)
            local n = math.max(1,math.ceil(length))
            if n*(columns+1) + #points > 4096 then return end
            for row = 1,n do
                for col = 0,columns do
                    point(p,t,(row-0.5)*length/n,half*(2*col/columns-1),p.ix or i)
                end
            end
        end
        if i > 1 then
            local previous = heading(path[i-1],p)
            local angle = delta(previous,t)
            local outer = angle > 0 and -half or half
            local samples = math.ceil(math.abs(angle)*half/0.35)
            if samples*math.ceil(half) + #points > 4096 then return end
            for k = 1,samples do
                for j = 1,math.ceil(half) do
                    point(p, previous + angle*(k-0.5)/samples, 0, outer*j/math.ceil(half),path[i-1].ix or i-1)
                end
            end
        end
    end
    return points
end

-- Bin the requested ground samples so each simulated section checks only
-- its neighbors. All required operations must reach a sample.
local function credit(a, prev, bins, info)
    local shape = CpArcWorkCheck.sweptShape(prev, a)
    if not shape then return end
    local x1 = math.floor(shape.minX / 4)
    local x2 = math.floor(shape.maxX / 4)
    local z1 = math.floor(shape.minZ / 4)
    local z2 = math.floor(shape.maxZ / 4)
    for i = x1, x2 do
        for j = z1, z2 do
            local list = bins[i*65536+j]
            if list then
                for _, p in ipairs(list) do
                    if not p[a.kind] and CpArcWorkCheck.inSweptShape(p.x, p.z, shape) then
                        p[a.kind] = true
                        p.remaining = p.remaining - 1
                        if p.remaining == 0 then
                            info.missing = info.missing - 1
                            if p.inner then info.innerMissing = (info.innerMissing or 1) - 1 end
                        end
                    end
                end
            end
        end
    end
end

local maxTargets, maxPoses, maxWorkReads = 6144, 640, 32000

local function finish(job, clear, reason, status)
    job.done, job.clear, job.reason = true, clear, reason
    job.info.status = status or (clear and 'clear' or 'unknown')
    job.info.stage = job.phase or 'initialize'
    job.phase = nil
end

local function validPoint(p)
    return p and finite(p.x) and finite(p.z) and math.abs(p.x) <= 65536 and math.abs(p.z) <= 65536
end

local function initialize(job, vehicle, g, path, width, baseOffset, correction, allowed, probePose, startPose)
    if not g or g.incomplete or not finite(g.reach) or g.reach <= 0 or not finite(width) or width <= 0 or
            not finite(baseOffset) or type(allowed) ~= 'function' or type(probePose) ~= 'function' then
        return finish(job,false,'insufficient clearance data')
    end
    -- Even the shortest segment needs a pose. Reject oversized inputs
    -- before constructing line geometry or expanding the target lattice.
    if not path or #path < 2 or #path > maxPoses+1 then return finish(job,false,'invalid path') end
    local areas, report = path.areas
    if not areas then areas, report = CpArcWorkCheck.measure(vehicle,g,width,path.live) end
    if not areas or not areas.complete then
        report = report or areas and areas.report
        return finish(job,false,report and report.reason or 'working geometry unavailable')
    end
    if #areas > 32 then return finish(job,false,'work area budget') end
    if #areas == 0 or not finite(areas.count) or areas.count < 1 or
            areas.count > #areas or areas.count % 1 ~= 0 then
        return finish(job,false,'working geometry unavailable')
    end
    if (areas.report.folded or areas.report.disabled > 0 or areas.report.degenerate > 0) and
            (areas.contiguousWidth ~= width or areas.contiguousOffset ~= baseOffset) then
        local profile, why = CpArcWorkCheck.straightProfile(areas,g,width,baseOffset)
        if not profile then return finish(job,false,why) end
    end
    if path.live == true and areas.report.consuming then
        return finish(job,false,'material application')
    end
    for i = 1,#areas do
        local kind = areas[i].kind
        if not finite(kind) or kind < 1 or kind > areas.count or kind % 1 ~= 0 then
            return finish(job,false,'invalid work area')
        end
    end
    local line = {}
    for i = 1,#path do
        local p = path[i]
        if not validPoint(p) then return finish(job,false,'invalid path') end
        local t = i < #path and heading(p,path[i+1]) or heading(path[i-1],p)
        local offset = baseOffset + (correction and p.offset or 0)
        line[i] = {x=p.x+offset*math.sin(t), z=p.z+offset*math.cos(t)}
        if not validPoint(line[i]) then return finish(job,false,'invalid offset') end
    end
    local targets = path.samples or CpArcWorkCheck.targets(path,width)
    local extra = path.targets or {}
    if not targets or #targets+#extra > maxTargets then return finish(job,false,'target budget') end
    local pose = startPose
    if not pose then
        local t = heading(line[1],line[2])
        pose = {x=line[1].x,y=-line[1].z,t=t,tTrailer=t}
    end
    job.g, job.areas, job.allowed, job.probe = g, areas, allowed, probePose
    job.required = path.required
    job.groups, job.group, job.index, job.bins = {targets,extra}, 1, 1, {}
    job.limits, job.areaCount = {#targets,#extra}, #areas
    job.correction, job.radius = correction, path.minimumRadius or g.turnRadius
    job.line, job.path, job.pose, job.segment, job.workReads = line, path, pose, 2, 0
    job.signedTurn = path.signedTurn
    if not finite(job.signedTurn) and path.first and path.last and path.first > 1 and path.last < #path then
        job.signedTurn = delta(heading(path[path.first - 1], path[path.first]),
                heading(path[path.last], path[path.last + 1]))
    end
    job.live = path.live == true
    job.phase = 'targets'
end

--- Geometry is held fixed throughout a candidate. Each candidate owns
--- fresh cursors and its own credit map, including a corrected second try.
function CpArcWorkCheck.begin(vehicle,g,path,width,baseOffset,correction,allowed,probePose,startPose)
    local job = {info={checked=0, missing=0, innerMissing=0, poses=0, excluded=0, inert=0, satisfied=0}}
    local ok, why = pcall(initialize,job,vehicle,g,path,width,baseOffset,correction,allowed,probePose,startPose)
    if not ok then finish(job,false,'unavailable: '..tostring(why)) end
    return job
end

local function addTarget(job)
    local points = job.groups[job.group]
    if #points ~= job.limits[job.group] then return finish(job,false,'targets changed') end
    if job.index > job.limits[job.group] then
        if job.group == 1 then
            job.group, job.index = 2, 1
        elseif job.info.checked == 0 then
            local blocked = job.info.excluded > 0 and job.info.satisfied == 0
            -- No sweep was performed. Keep the authorization result
            -- distinct from a successful sweep with zero missed samples.
            job.info.targetStatus = blocked and 'denied' or job.info.satisfied > 0 and 'not needed' or
                    job.info.inert > 0 and 'inert' or 'empty'
            finish(job,false,'no authorized targets',blocked and 'blocked' or 'unknown')
        else
            job.phase = 'initial'
        end
        return
    end
    local p = points[job.index]
    job.index = job.index+1
    if not validPoint(p) then return finish(job,false,'invalid target') end
    local permitted, reason = job.allowed(p.x,p.z)
    if permitted == false then
        job.info.excluded = job.info.excluded + 1
        job.info.exclusion = job.info.exclusion or reason
        return
    end
    if permitted ~= true then
        job.info.x, job.info.z = p.x, p.z
        return finish(job,false,reason or 'target permission unavailable')
    end
    if reason == 'inert' then job.info.inert = job.info.inert + 1 return end
    if job.required then
        local required, why = job.required(p.x,p.z,reason)
        if required == false then job.info.satisfied = job.info.satisfied + 1 return end
        if required ~= true then
            job.info.x, job.info.z = p.x, p.z
            return finish(job,false,why or 'target demand unavailable')
        end
    end
    local id = math.floor(p.x/4)*65536 + math.floor(p.z/4)
    local list = job.bins[id] or {}
    job.bins[id] = list
    local isInner = job.group == 1 and finite(p.side) and finite(job.signedTurn) and (p.side * job.signedTurn) > 0
    list[#list+1] = {x=p.x,z=p.z,remaining=job.areas.count,inner=isInner}
    job.info.checked = job.info.checked+1
    job.info.missing = job.info.checked
    if isInner then job.info.innerMissing = (job.info.innerMissing or 0) + 1 end
end

local function beginSegment(job)
    local i, line, pose = job.segment, job.line, job.pose
    local a,b = line[i-1],line[i]
    local length = distance(a,b)
    if not finite(length) or length < 0.01 or length > 150 then return finish(job,false,'invalid segment') end
    local entry = heading(a,b)
    local exit = i < #line and heading(b,line[i+1]) or entry
    local turn = delta(entry,exit)
    if job.correction and math.abs(turn) > 0.01 and i < #line then
        local prevIx, nextIx = i - 1, i + 1
        -- Measure curvature across a real >= 2 m chord span so short vertex
        -- discretization artefacts do not falsely trigger 'correction too tight'.
        while prevIx > 1 and distance(line[prevIx], b) < 1.5 do prevIx = prevIx - 1 end
        while nextIx < #line and distance(b, line[nextIx]) < 1.5 do nextIx = nextIx + 1 end
        local chordTurn = delta(heading(line[prevIx], b), heading(b, line[nextIx]))
        if math.abs(chordTurn) > 0.01 then
            local r = distance(line[prevIx], line[nextIx]) / (2 * math.abs(math.sin(chordTurn)))
            if not finite(r) or not finite(job.radius) or job.radius <= 0 then
                return finish(job,false,'correction too tight')
            end
            if r < 0.95 * job.radius then
                -- Do not reject a correction that leaves the path at least as gentle
                -- as the original un-offset headland curve at this same span.
                local origR
                local orig = job.path
                if orig and orig[prevIx] and orig[i] and orig[nextIx] then
                    local oTurn = delta(heading(orig[prevIx], orig[i]), heading(orig[i], orig[nextIx]))
                    if math.abs(oTurn) > 0.01 then
                        origR = distance(orig[prevIx], orig[nextIx]) / (2 * math.abs(math.sin(oTurn)))
                    end
                end
                if not origR or not finite(origR) or r < 0.95 * origR then
                    return finish(job,false,'correction too tight')
                end
            end
        end
    end
    local yaw = delta(pose.t, entry + turn/2)
    local d = math.sqrt((b.x-pose.x)^2 + (b.z+pose.y)^2)
    local stepSize = job.live and 0.45 or 0.85
    local steps = math.max(1,math.ceil(d/stepSize),math.ceil(math.abs(yaw)*job.g.reach/stepSize))
    if not finite(steps) or steps + job.info.poses > maxPoses then return finish(job,false,'sweep budget') end
    job.from, job.yaw, job.steps, job.step = pose, yaw, steps, 0
end

local function checkPose(job, initial)
    if not initial then
        if not job.from then beginSegment(job) end
        if job.done then return end
        job.step = job.step+1
        local from,b,f = job.from,job.line[job.segment],job.step/job.steps
        job.pose = CpRigSweep.advance(job.g, job.pose, from.x+(b.x-from.x)*f,
                from.y+(-b.z-from.y)*f, from.t+job.yaw*f)
        job.info.poses = job.info.poses+1
    end
    local p = job.pose
    if not p or not finite(p.x) or not finite(p.y) or not finite(p.t) or
            ((job.g.tool or p.tTrailer ~= nil) and not finite(p.tTrailer)) then return finish(job,false,'invalid pose') end
    local ok, hit = job.probe(p)
    if ok ~= true then
        job.info.hit = hit
        local detail = type(hit)=='table' and (hit.reason or hit.kind) or type(hit)=='string' and hit
        local blocked = ok == false and type(hit)=='table' and hit.kind and hit.kind ~= 'unknown'
        return finish(job,false,detail or (initial and 'initial clearance' or 'rig clearance'),
                blocked and 'blocked' or 'unknown')
    end
    -- The initial face can still overlap a restricted cell which will be
    -- behind the implement by the first prediction step.
    job.phase, job.area, job.cursor = 'face', 1, 0
end

-- A pose is not advanced again until all its work faces have been read
-- and credited. A paused section can never confer partial coverage.
local function checkFace(job, budget)
    if job.workReads >= maxWorkReads then
        finish(job,false,'work probe budget')
        return 0
    end
    local projected = job.projected or worldArea(job.g,job.pose,job.areas[job.area])
    local safe,x,z,stop,reason = inside(projected,job.allowed,job.cursor,math.min(budget,maxWorkReads-job.workReads))
    if not stop then
        job.info.x,job.info.z = x,z
        finish(job,false,reason,safe == false and 'blocked' or 'unknown')
        return 0
    end
    local used = stop-job.cursor
    job.workReads = job.workReads+used
    if not safe then
        job.projected, job.cursor = projected, stop
        return used
    end
    local prevFace = job.prevPose and worldArea(job.g, job.prevPose, job.areas[job.area]) or nil
    credit(projected, prevFace, job.bins, job.info)
    job.projected, job.cursor, job.area = nil, 0, job.area+1
    if job.area > job.areaCount then
        job.prevPose = job.pose
        if job.from and job.step >= job.steps then
            job.segment, job.from = job.segment+1, nil
        end
        if job.segment > #job.line then
            local clear = job.info.missing == 0
            finish(job,clear,clear and 'covered' or 'uncovered work samples',clear and 'clear' or 'missed')
        else
            job.phase = 'move'
        end
    end
    return used
end

local function advance(job, n)
    if #job.areas ~= job.areaCount then return finish(job,false,'work areas changed') end
    local poses, reads = n, 32*n
    -- Every iteration consumes a read or pose slot, or terminates.
    while not job.done and reads > 0 do
        if job.phase == 'targets' then
            reads = reads-1
            addTarget(job)
        elseif job.phase == 'face' then
            local used = checkFace(job,reads)
            if job.done then return end
            if used <= 0 then return finish(job,false,'invalid work cursor') end
            reads = reads-used
        elseif job.phase == 'initial' or job.phase == 'move' then
            if poses == 0 then return end
            poses = poses-1
            checkPose(job,job.phase == 'initial')
        else
            finish(job,false,'invalid sweep phase')
        end
    end
end

--- At most n pose probes (including initial clearance) and 32*n checks
--- of targets or footprint positions. Repeated final calls are idempotent.
function CpArcWorkCheck.step(job,n)
    if type(job) ~= 'table' or not job.info then
        return true,false,'invalid sweep job',{checked=0,missing=0,poses=0,status='unknown'}
    end
    if not job.done then
        n = n or 6
        if not finite(n) or n < 1 then
            finish(job,false,'invalid sweep budget')
        else
            local ok, why = pcall(advance,job,math.min(maxPoses,math.floor(n)))
            if not ok then finish(job,false,'unavailable: '..tostring(why)) end
        end
    end
    return job.done == true,job.clear,job.reason,job.info
end

--- The synchronous generator uses the same state transitions and limits.
function CpArcWorkCheck.evaluate(vehicle,g,path,width,baseOffset,correction,allowed,probePose,startPose)
    local job = CpArcWorkCheck.begin(vehicle,g,path,width,baseOffset,correction,allowed,probePose,startPose)
    -- At full batch size the target and work budgets span at most two
    -- read batches and the initial pose can require one additional batch.
    for _ = 1,4 do
        local done,clear,reason,info = CpArcWorkCheck.step(job,maxPoses)
        if done then return clear,reason,info end
    end
    finish(job,false,'sweep budget')
    return job.clear,job.reason,job.info
end
