--- Three choices with the original boolean API for implement controllers.
---@class AIParameterImplementTiming : AIParameterSettingList
AIParameterImplementTiming = CpObject(AIParameterSettingList)
local SMART, EARLY, LATE = 0, 1, 2

function AIParameterImplementTiming:clone(...)
    return AIParameterImplementTiming(self.data, ...)
end

function AIParameterImplementTiming:getMode()
    return self.values[self.current]
end

function AIParameterImplementTiming:isSmart()
    return self:getMode() == SMART
end

-- A true value meant late for raising but early for lowering. Smart uses
-- the tool preference only as a fallback, without changing the user's mode.
function AIParameterImplementTiming:getValue()
    if self:isSmart() then return self.configuredValue ~= false end
    if self.name == 'raiseImplementLate' then return self:getMode() == LATE end
    return self:getMode() == EARLY
end

function AIParameterImplementTiming:setValue(value, noEventSend)
    if type(value) == 'boolean' then
        if self.name == 'raiseImplementLate' then
            value = value and LATE or EARLY
        else
            value = value and EARLY or LATE
        end
    end
    return AIParameterSettingList.setValue(self, value, noEventSend)
end

function AIParameterImplementTiming:setDefault(noEventSend)
    self:setValue(SMART, noEventSend)
end

function AIParameterImplementTiming:isAlmostEqualTo(other)
    if other and other.getMode then
        return self:getMode() == other:getMode()
    end
    return self:getValue() == (other and other:getValue())
end

function AIParameterImplementTiming:resetToLoadedValue(noEventSend)
    if self.loadedValue ~= nil then
        self:setValue(self.loadedValue, noEventSend)
    end
end

-- Preserve legacy manual values verbatim. Only Smart needs a new representation.
function AIParameterImplementTiming:saveToXMLFile(xmlFile, key)
    xmlFile:setString(key .. '#currentValue', self:isSmart() and 'smart' or tostring(self:getValue()))
end

function AIParameterImplementTiming:loadFromXMLFile(xmlFile, key)
    local value = xmlFile:getString(key .. '#currentValue')
    if value == 'true' or value == '1' then
        self:setValue(true, true)
    elseif value == 'false' or value == '0' then
        self:setValue(false, true)
    elseif value == nil then
        -- The earliest XML files stored a one-based boolean index.
        local ix = xmlFile:getInt(key .. '#value', 0)
        if ix == 1 or ix == 2 then self:setValue(ix == 2, true) end
    else
        self:setValue(SMART, true)
    end
    self.loadedValue = self:getMode()
end

-- Keep a single Int32 at the original stream position. 1/2 retain the legacy
-- false/true mapping, 3 selects Smart. The server also supplies a false tool
-- preference (+3), so switching to Smart on a client uses the server's config.
function AIParameterImplementTiming:writeStreamInternal(streamId, connection)
    local code = self:isSmart() and 3 or (self:getValue() and 2 or 1)
    if not connection:getIsServer() and self.configuredValue == false then code = code + 3 end
    streamWriteInt32(streamId, code)
end

function AIParameterImplementTiming:readStreamInternal(streamId, connection)
    local code = streamReadInt32(streamId)
    if code < 1 or code > 6 then return end
    if connection:getIsServer() then
        self.configuredValue = code <= 3
    end
    if code > 3 then code = code - 3 end
    if code == 3 then
        self:setValue(SMART, true)
    else
        self:setValue(code == 2, true)
    end
    self.loadedValue = self:getMode()
end
