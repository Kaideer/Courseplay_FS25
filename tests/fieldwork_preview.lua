-- Run from the repository root with Lua 5.1. Exercise the actual map
-- survey and generation callback with deterministic field and rig queries.
dofile('scripts/CpObject.lua')
dofile('scripts/ai/strategies/CpFieldWorkCoverage.lua')
dofile('scripts/ai/util/CpArcWorkCheck.lua')
dofile('scripts/field/CpCoverageSurvey.lua')
dofile('scripts/courseGenerator/CourseGeneratorInterface.lua')
InputAction,Class={},function() return {} end
dofile('scripts/gui/pages/CpCourseGeneratorFrame.lua')
local function yes() return true end
local function no() return false end
local function noop() end
local width, folded, valid, section, outside = 6, true, true, 'a', false
local polygon = {{x=0,z=-3},{x=20,z=-3},{x=20,z=3},{x=0,z=3}}
local points,assigned = {},nil
local rig = {direction=1,reach=8,hitchX=0,hitchZ=0}
local settings = {settings={},fieldMargin={getValue=function() return 0 end}}
local vehicle = {getCourseGeneratorSettings=function() return settings end, getCpSettings=function() return {} end,
    getIsCpActive=no,cpIsFieldBoundaryDetectionRunning=no,cpGetFieldPolygon=function() return polygon end,
    cpGetIslandPolygons=function()return {} end,getFieldWorkCourse=function() return assigned end}
local reader = {sample=function() return 'needed','soil','soil' end,kind='plow',isCurrent=yes}
local course = {cpFieldGenerated=true,getMultiTools=function() return 1 end,wasEditedByCourseEditor=no,
    getWaypoint=function(_,i) return points[i] end, getNumberOfWaypoints=function() return #points end}
assigned=course
for i=1,2 do points[i]={x=(i-1)*20,z=0,dx=1,dz=0,dToNext=20,attributes={},
    isHeadlandTransition=no,isHeadlandTurn=no} end
CpUtil={infoVehicle=noop}
CpActiveWorkAreas={
    signature=function(_,ignoreFold) return section..width..(ignoreFold and '' or tostring(folded)),true end,
    read=function()
        local area={x=-width/2,z=0,ax=width,az=0,bx=0,bz=-1,det=-width,kind='plow'}
        return valid and {area} or {},{}, {folded=folded,complete=valid,straight=true,valid=valid and 1 or 0,
                quality='static',total=1,disabled=0,degenerate=0,auxiliary=0}
    end}
CpHeadlandPlanner={measure=function() return {width=width,toolOffsetX=0,frontMarker=0,backMarker=-1} end}
CpVehicleSettings={getTurnBoundaryMode=function()return 'smart' end,lowerEarly=yes,isSmartLower=yes,isSmartRaise=yes}
CpFieldBoundaryGuard=function()
    return {allowsWork=yes,insideOutline=yes,insideWorkMargin=yes,
        contains=yes,allowsContact=yes,invalid=outside}
end
CpRigSweep=setmetatable({advance=function(_,pose,x,y,t) return {x=x,y=y,t=t,tTrailer=t} end},
    {__call=function()return {geometry=rig,available=true,checkPose=yes,cellObstacle=no}end})
CpDemandPlanner={isWorkEdge=function(_,i)return i==1 end}
CpDemandSession={previewReader=function()return reader end}
g_time,g_updateLoopIndex=0,1
local stored=0
local function survey()
    local r={vehicle=vehicle,settings=settings,source=course,reader=reader,polygon=polygon,full=true,setup='',
        record={setCoverage=function(_,grid,targets) stored=stored+1; assert(#targets>0); return true end}}
    CpCoverageSurvey.start(r,course)
    for _=1,500 do
        local done,c=CpCoverageSurvey.advance(r)
        if done then assert(c==course); return c.cpCoveragePreview,r.coverageMessage end
    end
    error('unbounded survey')
end
local function refresh()
    local grid,request
    for _=1,500 do
        g_updateLoopIndex=g_updateLoopIndex+15
        grid,request=CpCoverageSurvey.getPreview(vehicle,request)
        if not request then return grid end
    end
    error('unbounded refresh')
end
local hints={{x=21,z=-1}}
local resume={coverageHints=hints,coverage={count=7}}
course.cpResume=resume
local grid,message=survey()
assert(message=='CP_coverage_folded' and grid.reason=='folded')
assert(grid.stats.unknown==120 and grid.stats.covered==0 and #grid.lines==0)
folded=false
vehicle.cpIsFieldBoundaryDetectionRunning=yes
assert(not refresh() and course.cpCoveragePreview==grid)
vehicle.cpIsFieldBoundaryDetectionRunning=no
local readerFactory=CpDemandSession.previewReader
CpDemandSession.previewReader=noop
assert(not refresh() and course.cpCoveragePreview==grid)
CpDemandSession.previewReader=readerFactory
grid=refresh()
assert(grid and grid.stats.covered==120 and not grid.deferred and stored==1)
folded=true
rig.hitchX,rig.hitchZ=0.000002,-0.000001
grid,message=survey()
assert(message=='CP_coverage_reference' and grid.stats.covered==120 and grid.deferred)
assert(#grid.lines==0 and stored==2)
rig.hitchZ=0.1
grid,message=survey()
assert(message=='CP_coverage_folded' and grid.stats.covered==0)
rig.hitchZ=0
-- A different section or width cannot borrow the unfolded measurement.
section='b'
grid=refresh()
assert(grid and grid.stats.covered==0 and grid.reason=='folded' and stored==3)
width=12
grid=refresh()
assert(grid and grid.reason=='folded' and grid.stats.covered==0)
assert(course.cpResume==resume and resume.coverageHints==hints and #hints==1 and
    hints[1].x==21 and resume.coverage.count==7 and #grid.lines==0 and stored==3)
valid=false
grid,message=survey()
assert(message=='CP_coverage_unavailable' and not grid.deferred)
valid=true
outside=true
grid,message=survey()
assert(not grid and message=='CP_coverage_unavailable')
outside=false
-- Neither local assignments nor an edited course may be expanded to a
-- whole-field scan merely because the configuration changes.
grid=survey()
course.cpDemand={}
folded=false
assert(not refresh())
course.cpDemand=nil
grid=survey()
course.wasEditedByCourseEditor=yes
assert(not refresh())
course.wasEditedByCourseEditor=no

-- A cancelled request, a replaced course and a previous vehicle must never
-- publish an advisory. A real hazard keeps its reason and local index.
local dialogs,notices,cb={},{}
g_i18n={getText=function(_,k)
    if k:find('CP_route_') or k:find('clearance_warning') then return k..' %d' end
    return k
end}
InfoDialog={show=function(msg) dialogs[#dialogs+1]=msg end}
DialogElement={TYPE_WARNING=1}
local menuVehicle=vehicle
local frame=setmetatable({cpMenu={getCurrentVehicle=function()return menuVehicle end},
    currentJobVehicle=vehicle, currentJob={},getCanGenerateFieldWorkCourse=yes,
    clearCoverageMap=noop,showActionMessage=noop,refreshGeneratorCaptions=noop,
    validateParameters=noop,updateParameterValueTexts=noop,
    addStatusMessage=function(_,msg) notices[#notices+1]=msg end}, {__index=CpCourseGeneratorFrame})
local function finish(reason,key)
    course.cpRouteAdvisory={ix=2, reason=reason}
    frame.currentJob.onClickGenerateFieldWorkCourse=function(_,callback)
        cb=callback
        cb(course,key)
        return true
    end
    frame:generateFieldworkCourse()
end
finish('review','CP_coverage_folded')
cb(course,'CP_coverage_folded')
assert(#notices==1 and notices[1]:find('CP_route_review 2') and #dialogs==0 and not course.cpRouteAdvisory)
finish('review','CP_coverage_partial')
assert(#notices==2 and notices[2]:find('CP_coverage_partial') and notices[2]:find('CP_route_review 2') and #dialogs==0)
finish('boundary')
assert(#notices==3 and notices[3]:find('clearance_warning 2') and #dialogs==0)
finish('island')
finish('stationary')
assert(#notices==5 and notices[4]=='CP_route_island 2' and notices[5]=='CP_route_obstacle 2' and #dialogs==0)
finish('review','CP_coverage_cropProtected')
assert(#dialogs==1 and dialogs[1]:find('CP_coverage_cropProtected'))
assigned={}
finish('stationary','CP_demand_blocked')
assigned=course
menuVehicle={}
finish('stationary','CP_demand_blocked')
menuVehicle=vehicle
frame.currentJob.onClickGenerateFieldWorkCourse=function(_,callback)
    frame.generateCoursePending=false
    callback(course,'CP_demand_blocked')
end
frame:generateFieldworkCourse()
assert(#dialogs==1 and #notices==5)
print('Fieldwork preview and advisory checks passed')
