---@class AIMessageErrorIsFull 
AIMessageErrorIsFull = CpObject(AIMessage, AIMessage.new)
AIMessageErrorIsFull.name = "CP_ERROR_FULL"
function AIMessageErrorIsFull:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorIsFull")
end

---@class AIMessageCpError 
AIMessageCpError = CpObject(AIMessage, AIMessage.new)
AIMessageCpError.name = "CP_ERROR"
function AIMessageCpError:getI18NText()
	return g_i18n:getText("CP_ai_messageError")
end

---@class AIMessageCpErrorNoPathFound 
AIMessageCpErrorNoPathFound = CpObject(AIMessage, AIMessage.new)
AIMessageCpErrorNoPathFound.name = "CP_ERROR_NO_PATH_FOUND"
function AIMessageCpErrorNoPathFound:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorNoPathFound")
end

AIMessageCpWorkIncomplete = CpObject(AIMessage, AIMessage.new)
AIMessageCpWorkIncomplete.name = "CP_WORK_INCOMPLETE"
function AIMessageCpWorkIncomplete:getI18NText()
	return g_i18n:getText("CP_ai_messageWorkIncomplete")
end

AIMessageCpDemandChanged = CpObject(AIMessage, AIMessage.new)
AIMessageCpDemandChanged.name = "CP_DEMAND_CHANGED"
function AIMessageCpDemandChanged:getI18NText()
	return g_i18n:getText("CP_demand_conditionsChanged")
end

AIMessageCpDemandRemaining = CpObject(AIMessage, AIMessage.new)
AIMessageCpDemandRemaining.name = "CP_DEMAND_REMAINING"
function AIMessageCpDemandRemaining:getI18NText()
	return g_i18n:getText("CP_demand_remaining")
end

-- Smart resume is single-player only. Keep the actual refusal reason so the
-- player can distinguish a completed field from an unverifiable operation.
AIMessageCpResume = CpObject(AIMessage, AIMessage.new)
AIMessageCpResume.name = "CP_SMART_RESUME"
function AIMessageCpResume:getI18NText()
	return g_i18n:getText(self.reasonKey or "CP_resume_uncertain")
end
function AIMessageCpResume:writeStream(streamId, connection)
	AIMessage.writeStream(self, streamId, connection)
	streamWriteString(streamId, self.reasonKey or "")
end
function AIMessageCpResume:readStream(streamId, connection)
	AIMessage.readStream(self, streamId, connection)
	local key = streamReadString(streamId)
	self.reasonKey = key ~= "" and key or nil
end

AIMessageCpBoundaryUnsafe = CpObject(AIMessage, AIMessage.new)
AIMessageCpBoundaryUnsafe.name = "CP_BOUNDARY_UNSAFE"
function AIMessageCpBoundaryUnsafe:getI18NText()
    return g_i18n:getText(self.reasonKey or "CP_fieldwork_boundary_unsafe")
end
function AIMessageCpBoundaryUnsafe:writeStream(streamId, connection)
    AIMessage.writeStream(self, streamId, connection)
    streamWriteString(streamId, self.reasonKey or "")
end
function AIMessageCpBoundaryUnsafe:readStream(streamId, connection)
    AIMessage.readStream(self, streamId, connection)
    local key = streamReadString(streamId)
    self.reasonKey = key ~= "" and key or nil
end

AIMessageCpCornerIncomplete = CpObject(AIMessage, AIMessage.new)
AIMessageCpCornerIncomplete.name = "CP_CORNER_INCOMPLETE"
function AIMessageCpCornerIncomplete:getI18NText()
    return g_i18n:getText("CP_fieldwork_corner_incomplete")
end

AIMessageCpCoverageIncomplete = CpObject(AIMessage, AIMessage.new)
AIMessageCpCoverageIncomplete.name = "CP_COVERAGE_INCOMPLETE"
function AIMessageCpCoverageIncomplete:getI18NText()
    return g_i18n:getText("CP_coverage_incomplete")
end

---@class AIMessageErrorWrongBaleWrapType 
AIMessageErrorWrongBaleWrapType = CpObject(AIMessage, AIMessage.new)
AIMessageErrorWrongBaleWrapType.name = "CP_ERROR_WRONG_WRAP_TYPE"
function AIMessageErrorWrongBaleWrapType:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorWrongBaleWrapType")
end

---@class AIMessageErrorGroundUnloadNotSupported 
AIMessageErrorGroundUnloadNotSupported = CpObject(AIMessage, AIMessage.new)
AIMessageErrorGroundUnloadNotSupported.name = "CP_ERROR_GROUND_UNLOAD_NOT_SUPPORTED"
function AIMessageErrorGroundUnloadNotSupported:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorGroundUnloadNotSupported")
end

---@class AIMessageErrorCutterNotSupported 
AIMessageErrorCutterNotSupported = CpObject(AIMessage, AIMessage.new)
AIMessageErrorCutterNotSupported.name = "CP_ERROR_CUTTER_NOT_SUPPORTED"
function AIMessageErrorCutterNotSupported:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorCutterNotSupported")
end

---@class AIMessageErrorAutomaticCutterAttachNotActive 
AIMessageErrorAutomaticCutterAttachNotActive = CpObject(AIMessage, AIMessage.new)
AIMessageErrorAutomaticCutterAttachNotActive.name = "CP_ERROR_AUTOMATIC_CUTTER_ATTACH_NOT_ACTIVE"
function AIMessageErrorAutomaticCutterAttachNotActive:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorAutomaticCutterAttachNotActive")
end

---@class AIMessageErrorWrongMissionFruitType
AIMessageErrorWrongMissionFruitType = CpObject(AIMessage, AIMessage.new)
AIMessageErrorWrongMissionFruitType.name = "CP_ERROR_WRONG_MISSION_FRUIT_TYPE"
function AIMessageErrorWrongMissionFruitType:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorWrongMissionFruitType")
end

---@class AIMessageErrorTooFarFromField
AIMessageErrorTooFarFromField = CpObject(AIMessage, AIMessage.new)
AIMessageErrorTooFarFromField.name = "CP_ERROR_TOO_FAR_FROM_FIELD"
function AIMessageErrorTooFarFromField:getI18NText()
	return g_i18n:getText("CP_ai_messageErrorTooFarFromField")
end

CpAIMessages = {}
function CpAIMessages.register()
	local function register(messageClass)
		g_currentMission.aiMessageManager:registerMessage(messageClass.name, messageClass)
	end
	register(AIMessageErrorIsFull)
	register(AIMessageCpError)
	register(AIMessageCpErrorNoPathFound)
	register(AIMessageErrorWrongBaleWrapType)
	register(AIMessageErrorGroundUnloadNotSupported)
	register(AIMessageErrorCutterNotSupported)
	register(AIMessageErrorAutomaticCutterAttachNotActive)
	register(AIMessageErrorWrongMissionFruitType)
	register(AIMessageErrorTooFarFromField)
	register(AIMessageCpWorkIncomplete)
	register(AIMessageCpDemandChanged)
	register(AIMessageCpDemandRemaining)
	register(AIMessageCpResume)
    register(AIMessageCpBoundaryUnsafe)
    register(AIMessageCpCornerIncomplete)
    register(AIMessageCpCoverageIncomplete)
end

--- Another ugly hack, as the giants code to get the message index in mp isn't working ..
local function getMessageIndex(aiMessageManager, superFunc, messageObject, ...)
	local ix = superFunc(aiMessageManager, messageObject, ...)
	if ix == nil then 
		return aiMessageManager.nameToIndex[messageObject.name]
	end
	return ix
end
AIMessageManager.getMessageIndex = Utils.overwrittenFunction(AIMessageManager.getMessageIndex, getMessageIndex)
