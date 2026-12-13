--- A disposable map view of the completed, read-only coverage survey.
--- Build smaller grids in the menu update, never in the draw callback.
CpCoverageMap = CpObject()

local colors = {
    {0.05, 0.80, 0.27, 0.54}, -- expected
    {1.00, 0.73, 0.04, 0.73}, -- multiple passes
    {1.00, 0.12, 0.06, 0.86}, -- missed
    {0.04, 0.05, 0.07, 0.89}, -- excluded
    {0.65, 0.36, 0.94, 0.77}, -- unknown
    {0.43, 0.01, 0.05, 0.95}, -- no safe repair
    {0.07, 0.53, 1.00, 1.00}  -- course and supplementary work lines
}
local labels = {'covered', 'overlap', 'missed', 'blocked', 'unknown', 'unreachable', 'course'}
local reasons = {
    folded='CP_coverage_reason_folded', reference='CP_coverage_reason_reference',
    crop='CP_coverage_reason_crop', permission='CP_coverage_reason_permission',
    obstacle='CP_coverage_reason_obstacle',
    tooLarge='CP_coverage_reason_budget', blocked='CP_coverage_reason_blocked',
    unsupported='CP_coverage_reason_unsupported', restricted='CP_coverage_reason_restricted',
    unknown='CP_coverage_reason_unknown', invalid='CP_coverage_reason_unknown'
}
local priority = {1, 2, 5, 3, 4, 6}
local maxCells, maxRects = 90000, 2400

local function valid(n)
    return type(n) == 'number' and n > -math.huge and n < math.huge
end

function CpCoverageMap:init(vehicle, preview)
    self.vehicle, self.preview = vehicle, preview
    self.overlay = createImageOverlay('dataS/menu/base/graph_pixel.dds')
    self.levels = {{cells=preview.cells, columns=preview.columns, rows=preview.rows, scale=1}}
    self.labels, self.counts = {}, {}
    local stats = preview.stats or {}
    for i, name in ipairs(labels) do
        self.labels[i] = g_i18n:getText('CP_coverage_' .. name)
        if i < 7 then self.counts[i] = tostring(stats[name] or 0) end
    end
    local gaps = (stats.unreachable or 0) > 0 or (stats.missed or 0) > 0
    self.partial = gaps or (stats.unknown or 0) > 0 or preview.state == 'blocked' or
            preview.state == 'unavailable' or preview.state == 'partial'
    if self.partial then
        local key = reasons[preview.reason]
        local counts = preview.reasons or {}
        if preview.reason == 'blocked' then
            if counts.denied and not counts.occupied and not counts.protected then key = reasons.permission end
            if counts.occupied and not counts.denied and not counts.protected then key = reasons.obstacle end
        end
        if not key and (stats.unreachable or 0) > 0 then key = reasons.blocked end
        self.reason = g_i18n:getText(key or reasons.unknown)
    end
end

function CpCoverageMap:delete()
    if self.overlay and self.overlay ~= 0 then delete(self.overlay) end
    self.overlay, self.vehicle, self.preview, self.levels, self.build, self.view = nil, nil, nil, nil, nil, nil
    self.plot, self.blue, self.clip = nil, nil, nil
end

-- A small unsafe patch must remain visible at overview zoom. A negative
-- value identifies a partially transparent tile that must be subdivided.
local function stronger(a, b)
    if b and (not a or priority[math.abs(b)] > priority[math.abs(a)]) then return math.abs(b) end
    if a then return math.abs(a) end
end

function CpCoverageMap:update()
    if self.ready then return end
    local budget = 8192
    while budget > 0 do
        local src = self.levels[#self.levels]
        if src.columns * src.rows <= maxRects then
            self.ready = true
            return
        end
        local dst = self.build or {columns=math.ceil(src.columns/2), rows=math.ceil(src.rows/2),
            scale=src.scale*2, cells={}, index=1, finer=src}
        self.build = dst
        local count = dst.rows * dst.columns
        local last = math.min(count, dst.index+budget-1)
        local cells, n = src.cells, src.columns
        for i = dst.index, last do
            local col, row = 2*((i-1)%dst.columns)+1, 2*math.floor((i-1)/dst.columns)+1
            local ix = (row-1)*n+col
            local a, b = cells[ix], col < n and cells[ix+1]
            local c, d = row < src.rows and cells[ix+n], row < src.rows and col < n and cells[ix+n+1]
            local value = stronger(stronger(a,b), stronger(c,d))
            if value and not (a and a>0 and (col==n or b and b>0) and
                    (row==src.rows or c and c>0 and (col==n or d and d>0))) then
                value = -value
            end
            dst.cells[i] = value
        end
        budget = budget - (last-dst.index+1)
        dst.index = last+1
        if last == count then
            self.levels[#self.levels+1], self.build = dst, nil
        end
    end
end

-- Retain holes and the exact field edge at every zoom. Only when even
-- the coarsest grid exceeds the draw limit, keep one occupied sub-tile
-- with the highest-priority status per mixed tile. Never paint empty land.
local function appendMixed(result, level, col, row, compact)
    local color = level.cells[(row-1)*level.columns+col]
    if not color then return true end
    if color > 0 then
        if #result >= maxRects then return false end
        local s = level.scale
        result[#result+1] = {left=(col-1)*s, right=col*s, top=(row-1)*s, bottom=row*s, color=color}
        return true
    end
    local nextLevel = level.finer
    for r = 2*row-1, math.min(2*row,nextLevel.rows) do
        for c = 2*col-1, math.min(2*col,nextLevel.columns) do
            if not compact then
                if not appendMixed(result,nextLevel,c,r,false) then return false end
            elseif math.abs(nextLevel.cells[(r-1)*nextLevel.columns+c] or 0) == -color then
                return appendMixed(result,nextLevel,c,r,true)
            end
        end
    end
    return true
end

-- Map only the visible cells. Equal runs on consecutive rows become one
-- overlay. The next coarser grid is used if a noisy field exceeds the budget.
local function rectangles(level, first, last, top, bottom, compact)
    local result, previous = {}, {}
    local n, cells, scale = level.columns, level.cells, level.scale
    for row = top, bottom do
        local current, base, col = {}, (row-1)*n, first
        while col <= last do
            local start, color = col, cells[base+col]
            repeat col = col + 1 until col > last or cells[base+col] ~= color
            if color and color < 0 then
                for c = start,col-1 do
                    if not appendMixed(result,level,c,row,compact) then return end
                end
            elseif color then
                local rect = previous[start]
                if rect and rect.color == color and rect.right == (col-1)*scale then
                    rect.bottom = row*scale
                else
                    if #result >= maxRects then return end
                    rect = {left=(start-1)*scale, right=(col-1)*scale, top=(row-1)*scale,
                            bottom=row*scale, color=color}
                    result[#result+1] = rect
                end
                current[start] = rect
            end
        end
        previous = current
    end
    return result
end

function CpCoverageMap:visibleRuns(x, y, dx, dy, clip)
    local view = self.view
    local resolution = math.min(dx*g_screenWidth, dy*g_screenHeight)
    for i, level in ipairs(self.levels) do
        local w, h = dx*level.scale, dy*level.scale
        local first = math.max(1, math.floor((clip.left-x)/w)+1)
        local last = math.min(level.columns, math.ceil((clip.right-x)/w))
        local top = math.max(1, math.floor((y-clip.top)/h)+1)
        local bottom = math.min(level.rows, math.ceil((y-clip.bottom)/h))
        if last < first or bottom < top then return end
        if i == #self.levels or (level.scale*resolution >= 1 and
                (last-first+1)*(bottom-top+1) <= maxCells) then
            if view and view.base == i and (view.level == i or resolution <= view.resolution*1.25) and
                    first >= view.left and last <= view.right and
                    top >= view.top and bottom <= view.bottom then return view end
            -- Small overdraw avoids rebuilding on every pixel of a pan.
            local padX, padY = math.min(4,last-first), math.min(4,bottom-top)
            local candidate = {base=i, left=math.max(1,first-padX), right=math.min(level.columns,last+padX),
                    top=math.max(1,top-padY), bottom=math.min(level.rows,bottom+padY)}
            for j = i, #self.levels do
                local ratio = self.levels[j].scale/level.scale
                local a,b = math.ceil(candidate.left/ratio), math.ceil(candidate.right/ratio)
                local c,d = math.ceil(candidate.top/ratio), math.ceil(candidate.bottom/ratio)
                local runs = rectangles(self.levels[j], a,b,c,d)
                if not runs and j == #self.levels then runs = rectangles(self.levels[j], a,b,c,d,true) end
                if runs then
                    candidate.runs, candidate.level, candidate.resolution = runs, j, resolution
                    self.view = candidate
                    return candidate
                end
            end
        end
    end
end

local function clipAxis(a, d, min, max, first, last)
    if math.abs(d) < 1e-10 then
        if a < min or a > max then return end
        return first, last
    end
    local left, right = (min-a)/d, (max-a)/d
    first, last = math.max(first,math.min(left,right)), math.min(last,math.max(left,right))
    if first < last then return first,last end
end

local function drawLine(id, clip, x, y, dx, dy)
    local first, last = clipAxis(x,dx,clip.left,clip.right,0,1)
    if not first then return end
    first, last = clipAxis(y,dy,clip.bottom,clip.top,first,last)
    if not first then return end
    local scaled = dy/g_screenAspectRatio
    local length = (last-first)*math.sqrt(dx*dx + scaled*scaled)
    if length <= 0 then return end
    local thickness = 2.5/g_screenHeight
    setOverlayRotation(id, math.atan2(scaled,dx), 0, thickness/2)
    renderOverlay(id, x+first*dx, y+first*dy-thickness/2, length, thickness)
end

-- Invert the full-screen map's own cursor transform. Its pan/zoom and
-- extension padding also apply when both ends of a line are off screen.
function CpCoverageMap:draw(frame, element)
    self.clip = nil
    if not self.overlay or self.overlay == 0 then return end
    local clip = {
        left=math.max(0, frame.leftBox.absPosition[1]+frame.leftBox.absSize[1]),
        right=math.min(1, frame.rightBackground.absPosition[1]),
        top=math.min(1, frame.topBackground.absPosition[2]),
        bottom=math.max(0, frame.bottomBackground.absPosition[2]+frame.bottomBackground.size[2])
    }
    if clip.left >= clip.right or clip.bottom >= clip.top then return end
    self.clip = clip
    if not self.ready then return end
    local x0,z0 = element:localToWorldPos(element:getLocalPosition(0,0))
    local x1,z1 = element:localToWorldPos(element:getLocalPosition(1,1))
    local sx, sy = 1/(x1-x0), 1/(z0-z1)
    if not valid(sx) or not valid(sy) or sx <= 0 or sy <= 0 then return end
    local p, id = self.preview, self.overlay
    local x,y = (p.minX-x0)*sx, (z0-p.minZ)*sy
    local dx,dy = p.step*sx, p.step*sy
    local view = self:visibleRuns(x,y,dx,dy,clip)
    self.coarse = view and view.level > 1
    if view then
        for _, r in ipairs(view.runs) do
            local left, right = math.max(clip.left,x+r.left*dx), math.min(clip.right,x+math.min(r.right,p.columns)*dx)
            local bottom, top = math.max(clip.bottom,y-math.min(r.bottom,p.rows)*dy), math.min(clip.top,y-r.top*dy)
            if right > left and top > bottom then
                setOverlayColor(id, unpack(colors[r.color]))
                renderOverlay(id,left,bottom,right-left,top-bottom)
            end
        end
    end
    setOverlayColor(id, unpack(colors[7]))
    for _, line in ipairs(p.lines or {}) do
        drawLine(id,clip,(line.x-x0)*sx,(z0-line.z)*sy,line.dx*line.length*sx,-line.dz*line.length*sy)
    end
    setOverlayRotation(id,0,0,0)
end

-- Borrow only the renderer and its existing waypoints and icons. A local
-- palette avoids changing the user's normal plot, including the HUD map.
function CpCoverageMap:drawCourse(map)
    local spec = CpCourseManager.getSpec(self.vehicle)
    local plot = spec and spec.coursePlot
    if not plot or not self.ready then
        if self.vehicle.drawCpCoursePlot then self.vehicle:drawCpCoursePlot(map) end
        return
    end
    if self.plot ~= plot then
        self.plot = plot
        self.blue = setmetatable({lightColor={0.10,0.66,1}, darkColor={0.03,0.37,1}}, {__index=plot})
    end
    self.blue:draw(map)
end

-- Draw after map hotspots, before the menu's own interactive context boxes.
function CpCoverageMap:drawLegend()
    local clip, id = self.clip, self.overlay
    if not clip then return end
    local unit = math.min(g_pixelSizeScaledY or 1/g_screenHeight,
            (clip.top-clip.bottom)/282, (clip.right-clip.left)*g_screenAspectRatio/360)
    local px, py = unit/g_screenAspectRatio, unit
    local extra = (self.coarse and 19 or 0) + (self.reason and 19 or 0)
    local width, height = 263*px, (self.ready and 208+extra or 42)*py
    local x, y = clip.right-width-13*px, clip.bottom+13*py
    setOverlayColor(id,0.015,0.025,0.036,0.91)
    renderOverlay(id,x,y,width,height)
    local function text(label, left, baseline, size, space)
        local h = size*py
        local w = getTextWidth(h,label)
        if w > space*px then h = h*space*px/w end
        renderText(x+left*px,y+baseline*py,h,label)
    end
    setTextAlignment(RenderText.ALIGN_LEFT)
    setTextColor(1,1,1,1)
    setTextBold(true)
    text(g_i18n:getText(self.ready and 'CP_coverage_legend' or 'CP_coverage_drawing'), 13,
            self.ready and 180+extra or 13, 17, 237)
    setTextBold(false)
    if self.ready then
        for i, label in ipairs(self.labels) do
            local c, base = colors[i], 178+extra-20*i
            setOverlayColor(id,c[1],c[2],c[3],1)
            renderOverlay(id,x+13*px,y+(base+(i == 7 and 6 or 2))*py,15*px,(i == 7 and 3 or 12)*py)
            text(label,36,base,15,i == 7 and 214 or 145)
            if self.counts[i] then
                setTextAlignment(RenderText.ALIGN_RIGHT)
                text(self.counts[i],250,base,15,65)
                setTextAlignment(RenderText.ALIGN_LEFT)
            end
        end
        setTextColor(0.79,0.88,0.91,1)
        if self.coarse then text(g_i18n:getText('CP_coverage_overview'),13,11+extra,14,237) end
        if self.reason then
            setTextColor(1,0.78,0.33,1)
            text(self.reason,13,30,14,237)
            setTextColor(0.79,0.88,0.91,1)
        end
        local note = self.preview.state == 'empty' and 'CP_coverage_noDemand' or
                self.partial and 'CP_coverage_review' or 'CP_coverage_estimate'
        text(g_i18n:getText(note),13,11,14,237)
    end
    setTextColor(1,1,1,1)
end
