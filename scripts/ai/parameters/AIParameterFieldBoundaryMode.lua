--- Keep the boolean turnOnField API for drivers that cannot verify a
--- limited off-field swing. Those drivers must treat Smart as on-field.
---@class AIParameterFieldBoundaryMode : AIParameterSettingList
AIParameterFieldBoundaryMode = CpObject(AIParameterSettingList)

-- Stable codes, independent of the order in the settings menu. The old
-- boolean selector sent its one-based index (false = 1, true = 2).
local OUTSIDE, STRICT, SMART = 1, 2, 3
local modes = {[OUTSIDE] = 'outside', [STRICT] = 'strict', [SMART] = 'smart'}

function AIParameterFieldBoundaryMode:clone(...)
    return AIParameterFieldBoundaryMode(self.data, ...)
end

function AIParameterFieldBoundaryMode:getBoundaryMode()
    return modes[self.values[self.current]] or 'strict'
end

function AIParameterFieldBoundaryMode:getValue()
    return self.values[self.current] ~= OUTSIDE
end

function AIParameterFieldBoundaryMode:setValue(value, noEventSend)
    if type(value) == 'boolean' then value = value and STRICT or OUTSIDE end
    return AIParameterSettingList.setValue(self, value, noEventSend)
end

function AIParameterFieldBoundaryMode:isAlmostEqualTo(other)
    if other.getBoundaryMode then return self:getBoundaryMode() == other:getBoundaryMode() end
    return self:getBoundaryMode() == (other:getValue() == false and 'outside' or 'strict')
end

function AIParameterFieldBoundaryMode:saveToXMLFile(xmlFile, key)
    -- An older boolean reader treats every string except "true" as false.
    -- Keep rollback safe by storing the distinct mode in its own attribute.
    xmlFile:setString(key .. '#currentValue', tostring(self:getValue()))
    xmlFile:setString(key .. '#boundaryMode', self:getBoundaryMode())
end

function AIParameterFieldBoundaryMode:loadFromXMLFile(xmlFile, key)
    local value = xmlFile:getString(key .. '#currentValue')
    local code = STRICT
    if value == nil then
        if xmlFile:getInt(key .. '#value') == OUTSIDE then code = OUTSIDE end
    elseif value == 'false' or value == '0' then
        code = OUTSIDE
    elseif (value == 'true' or value == '1') and xmlFile:getString(key .. '#boundaryMode') == 'smart' then
        code = SMART
    end
    self.loadedValue = code
    self:setValue(code, true)
end

function AIParameterFieldBoundaryMode:resetToLoadedValue(noEventSend)
    if self.loadedValue then self:setValue(self.loadedValue, noEventSend) end
end

function AIParameterFieldBoundaryMode:writeStreamInternal(streamId, connection)
    local code = self.values[self.current]
    streamWriteInt32(streamId, modes[code] and code or STRICT)
end

function AIParameterFieldBoundaryMode:readStreamInternal(streamId, connection)
    local code = streamReadInt32(streamId)
    self.loadedValue = modes[code] and code or STRICT
    self:setValue(self.loadedValue, true)
end
