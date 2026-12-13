require('include')
lu.EPS = 0.01

FSDensityMapUtil = {}
function FSDensityMapUtil.getFieldDataAtWorldPosition(x, y, z)
    -- an island is a 100x100 square in the middle of the field
    if math.abs(x) <= 50 and math.abs(z) <= 50 then
        return false, 0
    end
    return true, 0
end

function testIsland()
    local boundary = Polygon({Vertex(-100, -100), Vertex(100, -100), Vertex(100, 100), Vertex(-100, 100)})
    local field = CourseGenerator.Field('test', 1, boundary)
    local islandVertices = CourseGenerator.Island.findIslands(field)
    -- The closed square includes both endpoints of each metre grid line.
    -- Check the complete lattice so duplicates cannot hide a missing row.
    lu.assertEquals(#islandVertices, 101 * 101)
    local seen = {}
    for _, v in ipairs(islandVertices) do
        local x, y = math.floor(v.x + 0.5), math.floor(v.y + 0.5)
        lu.assertAlmostEquals(v.x, x, lu.EPS)
        lu.assertAlmostEquals(v.y, y, lu.EPS)
        lu.assertTrue(math.abs(x) <= 50 and math.abs(y) <= 50)
        local index = (x + 50) * 101 + (y + 50)
        lu.assertNil(seen[index])
        seen[index] = true
    end
end
os.exit(lu.LuaUnit.run())
