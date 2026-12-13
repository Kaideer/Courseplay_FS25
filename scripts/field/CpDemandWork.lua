--- Ground-state control for one fieldwork job. The main course and its
--- indices remain unchanged throughout transfer, recovery and touch-up.
CpDemandWork = CpObject()

function CpDemandWork:init(strategy, reader)
    self.s, self.reader, self.course = strategy, reader, strategy.fieldWorkCourse
    self.patches = self.course.cpDemandPatches
    local record = self.course.cpResume
    if self.course.cpIndependentOnly then
        self.patches = {}
    elseif not self.patches then
        local ok, result = pcall(CpDemandSession.prepareFull, strategy.vehicle, self.course, reader)
        record = ok and result or nil
        if not ok then CpUtil.infoVehicle(strategy.vehicle, 'Checkpoint unavailable: %s', tostring(result)) end
    end
    self.audit = CpDemandAudit(strategy, reader, record)
    self.guard = CpDemandGuard(strategy, reader)
    self.recovery = strategy.recovery
    self.ledger = self.recovery.coverage
    self.ledger.audit = self.audit
    self.nextCheck, self.nextValidation = 0, 0
    self.patchByIx, self.restarts, self.corrected = {}, {}, {}
    for i, patch in ipairs(self.patches or {}) do
        patch.sequence = i
        for ix = patch.firstIx, patch.lastIx do self.patchByIx[ix] = patch end
    end
end

function CpDemandWork:delete()
    self.ledger.audit = nil
    if self.audit then
        CpDemandSession.remember(self.s.vehicle, self.course, self.audit)
        self.audit = nil
    end
end

function CpDemandWork:passed(ix)
    if self.audit then self.audit:markPassed(ix) end
end

function CpDemandWork:releaseTurn()
    local s = self.s
    if s.aiTurn and s.ppc.waypointListener == s.aiTurn then s.aiTurn:releaseTurnListeners() end
    s.aiTurn, s.workStarter = nil, nil
end

function CpDemandWork:abort(reason)
    if self.abortReason then return end
    self.s:info('Demand job cannot continue: %s', tostring(reason))
    self.abortReason = reason or 'unknown'
    self.advanceIx, self.nextPatch, self.phase = nil, nil, nil
    self:releaseTurn()
    self.recovery:hold('demand', false)
end

function CpDemandWork:isWaitingForRefill()
    local task = self.s and self.s.currentTask
    return task ~= nil and task.waitingForRefillingActive == true
end

function CpDemandWork:current(force)
    if self.abortReason then return false end
    if not force and g_time < self.nextValidation then return true end
    if self.s.vehicle:getFieldWorkCourse() ~= self.course then return false,'assignment changed' end
    local ok,why
    if self.patches then ok,why = CpDemandSession.validate(self.s.vehicle, self.course)
    else ok,why = self.reader:isCurrent() end
    if not ok and self:isWaitingForRefill() and (why == 'material' or why == 'CP_demand_material') then
        self.nextValidation = g_time + 400
        return true
    end
    self.nextValidation = ok and g_time + 400 or 0
    return ok,why
end

-- Discard the previous turn's saved approach before changing the target. A
-- failed path to the new strip must never retry an earlier corner instead.
function CpDemandWork:transfer(nextPatch)
    local s = self.s
    self:releaseTurn()
    self.recovery.rejoin, self.recovery.turn, self.recovery.nextIx = nil, nil, nil
    self.nextPatch = nextPatch
    self.entering, self.active, self.advanceIx = nil, nil, nil
    s.aiOffsetZ, s.tightTurnOffset = 0, 0
    self.recovery:hold('demand', false)
end

--- Never use a jump between two requested work strips as a working edge.
function CpDemandWork:leavePatch(patch, uncertain)
    if not patch then return self:abort('invalid patch') end
    self:passed(patch.lastIx)
    if uncertain then self.s:debug('Patch %d interrupted, verify its original targets', patch.sequence) end
    self:transfer(self.patches[patch.sequence + 1])
end

-- A denied entry has not consumed the strip. Preserve its original start
-- and its retry budget instead of treating it as a long mid-pass blockage.
function CpDemandWork:retryEntry()
    local s = self.s
    if self.recovery.plan then return false end
    if s.state == s.states.PREPARING or s.state == s.states.ROTATING_PLOW or
            s.state == s.states.UNFOLDING_PLOW or s.state == s.states.INITIAL then
        self.active, self.advanceIx, self.entering = nil, nil, nil
        s:requestWorkStartRealignment(self.course, s.startWaypointIx)
        return true
    end
    if not s.turnContext then return false end
    local corner = s.state == s.states.TURNING and s.aiTurn and s.aiTurn.guardedHeadland and
            s.aiTurn.state == s.aiTurn.states.ENDING_TURN
    if not corner and s.state ~= s.states.DRIVING_TO_WORK_START_WAYPOINT and
            s.state ~= s.states.DEMAND_ADVANCE then return false end
    self.active, self.advanceIx, self.entering = nil, nil, nil
    if not self.recovery:onFailedApproach('work footprint rejected') then
        self:abort('no safe local entry to selected strip')
    end
    return true
end

-- A long headland can contain many corners. A single local obstruction
-- should not discard all of them. Rejoin strictly downstream on this strip,
-- with a fresh checked approach. Only original targets are sent for review.
function CpDemandWork:interrupt(patch, ix)
    if not patch then return self:abort('missing interrupted patch') end
    if self:retryEntry() then return end
    local s = self.s
    if not ix and s.ppc:getCourse() == self.course then ix = s.ppc:getRelevantWaypointIx() end
    local tc = s.turnContext
    local corner = s.state == s.states.TURNING and s.aiTurn and s.aiTurn:isFinishingRow()
    if not ix and corner and tc then ix = tc.turnStartWpIx end
    ix = math.max(ix or (tc and tc.turnEndWpIx) or patch.firstIx, patch.firstIx, self.audit.passed)
    local tries = self.restarts[patch.sequence] or 0
    if tries < 3 and ix < patch.lastIx - 1 then
        local target = corner and tc and tc.turnEndWpIx
        if not target or target <= ix then target = self.recovery:downstream(ix) end
        if target and target > ix and target < patch.lastIx then
            self.restarts[patch.sequence] = tries + 1
            self:passed(target)
            self:transfer({firstIx = target})
            return
        end
    end
    self:leavePatch(patch, true)
end

-- The outer tines can leave the nominal strip even when both headings are
-- within tolerance. Keep the footprint veto and try one more alignment at
-- this location before pursuing strictly downstream alternatives.
function CpDemandWork:correctPose(patch, ix)
    if self:retryEntry() then return end
    local s = self.s
    if not ix and s.ppc:getCourse() == self.course then ix = s.ppc:getRelevantWaypointIx() end
    ix = ix or (s.turnContext and s.turnContext.turnEndWpIx)
    if ix and self.patchByIx[ix] == patch and ix < patch.lastIx and ix >= self.audit.passed
            and not self.corrected[ix] and (self.restarts[patch.sequence] or 0) < 3 then
        self.corrected[ix] = true
        self.restarts[patch.sequence] = (self.restarts[patch.sequence] or 0) + 1
        self:transfer({firstIx = ix})
    else
        self:interrupt(patch, ix)
    end
end

function CpDemandWork:failedEntry(ix)
    if self.abortReason or self.phase or not ix or not self.patchByIx[ix] then return false end
    self:interrupt(self.patchByIx[ix], ix)
    return true
end

-- Revalidate a bounded window of the next strip before lowering. The full
-- implement footprint is checked separately right at the point of operation.
function CpDemandWork:scanEntry(patch, ix)
    local entry = self.entering
    if not entry or entry.patch ~= patch or entry.ix ~= ix then
        entry = {patch = patch, ix = ix, cursor = 1}
        self.entering = entry
        -- A continuation in the middle of the row must not revisit its head.
        if ix > patch.firstIx then
            local lo, hi = 1, #patch.audit + 1
            while lo < hi do
                local mid = math.floor((lo + hi) / 2)
                if patch.firstIx + patch.audit[mid].sourceIx - patch.sourceFirstIx < ix then lo = mid + 1 else hi = mid end
            end
            entry.cursor = lo
        end
    end
    if entry.ready then return true end
    for _ = 1, 48 do
        local p = patch.audit[entry.cursor]
        if not p then
            self:leavePatch(patch, false)
            return false
        end
        local state = self.reader:sample(p.x, p.z)
        if state == 'unknown' then
            self:abort('no terrain reading at entry')
            return false
        elseif state == 'needed' then
            -- A player may have completed several rows while the AI was
            -- travelling. Skip that prefix with the implements raised.
            local edge = patch.firstIx + p.sourceIx - patch.sourceFirstIx
            if edge > ix and edge < patch.lastIx then
                self:passed(edge)
                self:transfer({firstIx = edge})
                return false
            end
            entry.ready = true
            return true
        end
        entry.cursor = entry.cursor + 1
    end
    self.s:setMaxSpeed(0)
    return false
end

--- Returns true only when a live footprint can work here. A short raised
--- approach is needed when AI front markers extend ahead of actual tines.
function CpDemandWork:allowLower(ix, reversing)
    local s, plan = self.s, self.recovery.plan
    if not self.patches and not plan then return true end
    if not self:current(false) then self:abort('setup changed') return false end
    local patch = not plan and self.patchByIx[ix] or nil
    if not plan then
        if not patch then self:abort('entry outside planned work') return false end
        if not self:scanEntry(patch, ix) then return false end
    end
    local allow, reason = self.guard:check(patch, true, plan)
    if allow then
        self.active, self.entering = patch, nil
        return true
    end
    if reason == 'approach' then
        if not reversing and s.state == s.states.DEMAND_ADVANCE then
            s:setMaxSpeed(3)
        else
            self.advanceIx = ix
            self:releaseTurn()
            self.recovery:hold('demand', false)
        end
    elseif plan then
        self.recovery:queueMakeup()
    elseif reason == 'unknown' or reason == 'changed' then
        self:abort(reason)
    elseif reason == 'alignment' then
        self:correctPose(patch, ix)
    else
        self:interrupt(patch, ix)
    end
    return false
end

function CpDemandWork:continueAfterStop()
    local s = self.s
    if self.abortReason then
        local reason = tostring(self.abortReason)
        local message
        if reason:find('local entry', 1, true) or reason == 'unsafe' then
            message = AIMessageCpBoundaryUnsafe.new()
        elseif reason:find('budget', 1, true) or reason == 'incomplete' then
            message = AIMessageCpDemandRemaining.new()
        elseif reason == 'unknown' or reason:find('no terrain reading', 1, true) then
            message = AIMessageCpBoundaryUnsafe.new()
            message.reasonKey = 'CP_fieldwork_unverified'
        else
            message = AIMessageCpDemandChanged.new()
        end
        s.vehicle:stopCurrentAIJob(message)
    elseif self.advanceIx then
        local ix = self.advanceIx
        local course = self.recovery.plan and self.recovery.plan.course or self.course
        local fm, bm = s:getFrontAndBackMarkers()
        s.turnContext = RowStartOrFinishContext(s.vehicle, course, ix, ix, s.turnNodes, s.workWidth, fm, bm, 0, 0)
        local node = s.turnContext.workStartNode
        local _, _, dz = localToLocal(s.vehicle:getAIDirectionNode(), node, 0, 0, 0)
        local limit = math.min(dz + math.max(4, fm - bm + 3), -bm + 3)
        if limit <= dz + 0.2 then
            if self.recovery.plan then
                self.recovery:queueMakeup()
            else
                self.advanceIx = nil
                s:requestWorkStartRealignment(self.course, ix)
                s.turnContext.forwardOnlyRecovery = true
            end
            return
        end
        s.state = s.states.DEMAND_ADVANCE
        s:startCourse(Course.createFromNode(s.vehicle, node, 0, dz, limit, 0.75, false), 1)
    elseif self.nextPatch then
        local ix = self.nextPatch.firstIx
        self.nextPatch = nil
        s.course = self.course
        s:resetApproachOffset()
        s.alignmentAttempts = 0
        s:requestWorkStartRealignment(self.course, ix)
        s.turnContext.forwardOnlyRecovery = true
    else
        s:finishFieldWork()
    end
end

function CpDemandWork:advanceRaised()
    local s = self.s
    s:setMaxSpeed(3)
    local ix = self.advanceIx
    if not WorkStartHandler.isAlignedForWork(s.vehicle, s.turnContext.workStartNode, s.turnContext.cornerOffsetX) then
        if self.recovery.plan then self.recovery:queueMakeup() else self:correctPose(self.patchByIx[ix], ix) end
    elseif self:allowLower(ix, false) then
        self.advanceIx = nil
        s:setMaxSpeed(0)
        s.pendingWorkEntry = {node = s.turnContext.workStartNode, offset = s.turnContext.cornerOffsetX, ix = ix,
                context = s.turnContext}
        s:resumeFieldworkAfterTurn(ix)
    end
end

function CpDemandWork:checkLive()
    local s, plan = self.s, self.recovery.plan
    if not self:current(false) then
        self:abort('tool, target or material changed')
        return
    end
    if not self.active and not plan then return end
    local working = s.state == s.states.WORKING or s.state == s.states.MAKEUP or
            s.state == s.states.WAITING_FOR_LOWER or s.state == s.states.WAITING_FOR_LOWER_DELAYED or
            (s.state == s.states.DRIVING_TO_WORK_START_WAYPOINT and s.workStarter and
                s.workStarter.workStartHandler:oneLowered()) or
            (s.state == s.states.TURNING and s.aiTurn and (s.aiTurn:isFinishingRow() or
                s.aiTurn.workStartHandler:oneLowered()))
    if not working or g_time < self.nextCheck then return end
    self.nextCheck = g_time + 100
    local ok, reason = self.guard:check(self.active, false, plan)
    if ok then return end
    if reason == 'unknown' or reason == 'changed' then
        self:abort(reason)
    elseif plan then
        self.recovery:queueMakeup()
    elseif reason == 'alignment' then
        self:correctPose(self.active)
    else
        if reason == 'end' then self:leavePatch(self.active, false) else self:interrupt(self.active) end
    end
end

function CpDemandWork:update()
    if not self.audit or self.abortReason or self.verified then return end
    if self:isWaitingForRefill() then return end
    local s = self.s
    if s.state ~= s.states.DEMAND_CHECK and not self.reviewed then self.audit:update(32) end
    local record = self.audit.record
    if record and not self.patches and not self.audit.invalid and not self.reviewed and
            (record.surveyIx or 1) <= record.count then
        record:survey(self.reader, 64)
    end
    if self.patches or self.recovery.plan then self:checkLive() end
end

function CpDemandWork:complete()
    local record = self.audit.record
    if record and record:hasCoverageTargets(self.reader.makeup) then
        self.phase = nil
        self.s.vehicle:stopCurrentAIJob(AIMessageCpCoverageIncomplete.new())
        return
    end
    if record and self.audit.startIx == 1 and not self.reader.makeup then
        if record.assignment.cpResume == record then
            record.assignment.cpResume = nil
            CpDemandSession.assignmentChanged(self.s.vehicle)
        end
    end
    self.phase, self.verified = nil, true
    self.s:finishFieldWork()
end

--- Reconcile ground state after the last application has settled. Rebuild the
--- queue from verified deficits; the geometric ledger can no longer certify a
--- completed operation by itself. The final pass is verification only.
function CpDemandWork:review(final)
    if self.phase then return end
    self:releaseTurn()
    self.active, self.advanceIx, self.checkFrames = nil, nil, 0
    self.final = final
    self.phase = 'review'
    self.audit:beginReview()
    self.recovery:hold('ground', false)
    self.recovery.readyAt = math.max(self.recovery.readyAt, g_time + 1500)
end

-- Bin initially required points by their original working edge. A skipped
-- pathfinder jump or an adjacent field cannot become part of a repair strip.
function CpDemandWork:collectPoint(p)
    local ix = p.edgeIx
    if not ix or not CpDemandPlanner.isWorkEdge(self.course, ix) then self.uncertain = true return end
    local a, b = self.course:getWaypoint(ix), self.course:getWaypoint(ix + 1)
    local edge = self.edges[ix]
    if not edge then
        local length = MathUtil.vector2Length(b.x - a.x, b.z - a.z)
        if length < 0.01 then self.uncertain = true return end
        local n = CpDemandPlanner.stripCount(length)
        edge = {dx = (b.x-a.x)/length, dz = (b.z-a.z)/length, step = length/n, n = n}
        self.edges[ix] = edge
    end
    local d = (p.x-a.x)*edge.dx + (p.z-a.z)*edge.dz
    -- The probe remains at its actual coordinates. Only the grouping
    -- station belongs to the final cell of the incoming work line.
    if p.sector then d = edge.n*edge.step end
    if d < -0.01 or d > edge.n * edge.step + 0.01 then self.uncertain = true return end
    local slot = math.min(edge.n, math.max(1, 1 + math.floor(d / edge.step)))
    edge[slot] = edge[slot] or {}
    table.insert(edge[slot], p)
end

function CpDemandWork:assembleStrip()
    local ix = self.edgeIx
    if ix >= self.course:getNumberOfWaypoints() then return false end
    local edge = self.edges[ix]
    local k = self.slot
    if not edge or k > edge.n then
        self.edgeIx, self.slot = ix + 1, 1
        if not edge then self.lastGap = nil end
        return true
    end
    self.slot = k + 1
    local targets = edge[k]
    if not targets then self.lastGap = nil return true end
    local a = self.course:getWaypoint(ix)
    local x, z = a.x + edge.dx*(k-1)*edge.step, a.z + edge.dz*(k-1)*edge.step
    local gap = self.lastGap
    if not gap or (gap.ex-x)^2+(gap.ez-z)^2 > 0.001 or gap.dx*edge.dx+gap.dz*edge.dz < 0.99999 or
            gap.length + edge.step > 60 then
        if #self.ledger.gaps >= 16 then self.uncertain = true return false end
        gap = {startIx = ix, endIx = ix+1, retryIx = ix, x = x, z = z, dx = edge.dx, dz = edge.dz,
               rows = {}, remaining = 0, attempts = 0, length = 0, ground = true}
        table.insert(self.ledger.gaps, gap)
        self.lastGap = gap
    end
    gap.rows[#gap.rows+1] = {remaining = #targets, targets = targets, from = gap.length, to = gap.length + edge.step}
    gap.remaining = gap.remaining + #targets
    gap.length, gap.endIx = gap.length + edge.step, ix + 1
    gap.step = gap.length / #gap.rows
    gap.ex, gap.ez = x + edge.dx*edge.step, z + edge.dz*edge.step
    return true
end

--- Recheck a reserved or just-completed repair before spending any material
--- or retiring any cells. Do not promote new targets from nearby rows.
function CpDemandWork:spotCheck(plan, before)
    self:releaseTurn()
    self.advanceIx, self.checkFrames, self.spotUnsafe, self.spotTrim = nil, 0, false, false
    self.spot, self.before = plan, before
    self.rowIx, self.sampleIx, self.phase = 1, 1, 'spot'
    self.recovery:hold('ground', false)
    if not before then self.recovery.readyAt = math.max(self.recovery.readyAt, g_time + 1500) end
end

function CpDemandWork:stepSpot()
    local plan, ledger = self.spot, self.ledger
    local gap = plan.gap
    local row = gap.rows[self.rowIx]
    if row then
        if self.sampleIx == 1 then
            gap.remaining = gap.remaining - row.remaining
            row.remaining = 0
        end
        local p = row.targets[self.sampleIx]
        if p then
            local status
            if gap.independent then
                local ok, value = pcall(CpDemandGuard.sampleIndependent,self.reader,self.audit.record,gap,p.x,p.z,p.token)
                status = ok and value or 'unknown'
            else
                status = self.reader:sample(p.x,p.z)
            end
            if status == 'needed' then
                row.remaining, gap.remaining = row.remaining + 1, gap.remaining + 1
            elseif status ~= 'done' and status ~= 'none' then self.spotUnsafe = true end
            self.sampleIx = self.sampleIx + 1
        else
            if self.before and self.rowIx >= plan.first and self.rowIx <= plan.last and row.remaining == 0 then
                self.spotTrim = true
            end
            self.rowIx, self.sampleIx = self.rowIx + 1, 1
        end
        return true
    end
    self.spot, self.phase = nil, nil
    if gap.remaining == 0 then
        for i, g in ipairs(ledger.gaps) do if g == gap then table.remove(ledger.gaps, i) break end end
    end
    local unsafe = self.spotUnsafe
    self.spotUnsafe = nil
    if self.before and not unsafe and self.spotTrim and gap.remaining > 0 then
        -- Another worker completed a prefix, suffix or interior run. Rebuild
        -- the reservation, keeping the global attempt budget strictly finite.
        gap.attempts, gap.lastAttemptRemaining = math.max(0, gap.attempts - 1), nil
        self.recovery:queueMakeup()
    elseif self.before and not unsafe and not ledger:isCovered(plan) then
        self.recovery:planMakeup(plan)
    else
        self.recovery:queueMakeup()
    end
    return false
end

-- Main-route gaps are assembled first so a separately detected missed
-- strip can share a reservation with them. A failed ordinary reservation
-- may be replaced once, within the original global repair budget.
function CpDemandWork:stepCoverage()
    local record, clear = self.audit.record, true
    if self.checkingCoverage or (record and record:hasCoverageTargets(self.reader.makeup)) then
        self.checkingCoverage = true
        local ok, done, verified = pcall(CpCoverageSurvey.review, self, self.final)
        if not ok then
            self.s:info('Independent coverage review stopped: %s', tostring(done))
        elseif not done then
            return
        end
        self.checkingCoverage = nil
        clear = ok and verified == true and not record:hasCoverageTargets(self.reader.makeup)
        if not ok or #self.ledger.gaps > 16 then
            self.phase = nil
            self.s.vehicle:stopCurrentAIJob(AIMessageCpCoverageIncomplete.new())
            return
        end
    elseif self.audit.independentOnly and (not record or not record.coverage or
            self.reader.makeup and record.meta.coverageAttempted ~= '1') then
        clear = false
    end
    if (not self.final or self.retryZones) and #self.ledger.gaps > 0 then
        self.retryZones = nil
        self.phase = nil
        self.recovery:queueMakeup()
    elseif not clear then
        self.phase = nil
        self.s.vehicle:stopCurrentAIJob(AIMessageCpCoverageIncomplete.new())
    elseif self.reviewUncertain or self.missingEvidence or self.reviewRemaining > 0 then
        self.phase = nil
        self.s:info('Cannot verify completion: %d target points remaining', self.reviewRemaining)
        local corner = self.audit.reviewArc or self.audit.arcUncertain
        self.s.vehicle:stopCurrentAIJob(corner and AIMessageCpCornerIncomplete.new() or AIMessageCpDemandRemaining.new())
    else
        self.phase, self.index, self.checkFrames = 'excluded', 1, 0
    end
end

function CpDemandWork:stepCheck()
    self.checkFrames = (self.checkFrames or 0) + 1
    if self.checkFrames > 12000 then
        if self.phase == 'coverage' then
            self.phase = nil
            self.s.vehicle:stopCurrentAIJob(AIMessageCpCoverageIncomplete.new())
        else
            self:abort('review budget exceeded')
        end
        return
    end
    if not self:current(false) then self:abort('changed during verification') return end
    if self.phase == 'review' then
        local done, remaining, uncertain = self.audit:stepReview(128)
        if not done then return end
        self.reviewed = true
        if self.final and not self.retriedCoverage and self.ledger.attemptsLeft>0 and
                self.audit.record and self.audit.record:hasCoverageTargets(self.reader.makeup) then
            self.retriedCoverage = true
            for _,gap in ipairs(self.ledger.gaps) do
                if gap.ground and not gap.independent and gap.remaining>0 and gap.attempts>0 then
                    self.retryZones = self.retryZones or {}
                    table.insert(self.retryZones,gap)
                end
            end
        end
        self.missingEvidence = self.missingEvidence or (self.ledger.unresolved > 0 and not self.audit:hasTargets())
        self.ledger.gaps, self.ledger.unresolved = {}, 0
        self.reviewUncertain, self.reviewRemaining = uncertain, #remaining
        if self.final or #remaining == 0 then
            self.phase, self.checkFrames = 'coverage', 0
            return
        end
        self.phase, self.edges, self.index = 'collect', {}, 1
        self.remaining = remaining
    end
    if self.phase == 'coverage' then
        self:stepCoverage()
        return
    elseif self.phase == 'excluded' then
        -- Mixed or unsafe swaths may have contained genuine targets. These
        -- were never assigned, so report them but never authorize a repair
        -- or add them to this vehicle's attempted-cell history.
        local excluded = self.course.cpDemand and self.course.cpDemand.skipped
        for _ = 1, 128 do
            local p = excluded and excluded[self.index]
            if not p then
                if self.reader.planSample then
                    self.phase = 'original'
                    self.reader.finalIndex, self.reader.finalEdge = nil, nil
                elseif self.audit.record then
                    self.phase, self.index = 'probes', 1
                else
                    self:complete()
                end
                return
            end
            local status = self.reader:sample(p.x, p.z)
            if status ~= 'done' and status ~= 'none' then
                self.phase = nil
                self.s:info('Work still pending on excluded swaths. Scan again after conditions change.')
                self.s.vehicle:stopCurrentAIJob(AIMessageCpDemandRemaining.new())
                return
            end
            self.index = self.index + 1
        end
        return
    elseif self.phase == 'probes' then
        local record = self.audit.record
        for _ = 1, 128 do
            local p = record.probes[self.index]
            if not p and not record.meta.probeLimit then return self:complete() end
            local status = p and (p.code < 4 and 'done' or self.reader:sample(p.x,p.z))
            if status ~= 'done' and status ~= 'none' then
                self.phase = nil
                self.s.vehicle:stopCurrentAIJob(p and p.arc and AIMessageCpCornerIncomplete.new() or AIMessageCpDemandRemaining.new())
                return
            end
            p.code = 3
            self.index = self.index + 1
        end
    elseif self.phase == 'original' then
        local done, clear = self.reader:finish(160)
        if not done then return end
        if clear then
            self:complete()
        else
            self.phase = nil
            self.s.vehicle:stopCurrentAIJob(self.reader.arcUnresolved and AIMessageCpCornerIncomplete.new() or AIMessageCpDemandRemaining.new())
        end
    elseif self.phase == 'collect' then
        for _ = 1, 256 do
            local p = self.remaining[self.index]
            if not p then
                self.phase, self.edgeIx, self.slot = 'assemble', self.s.startWaypointIx, 1
                break
            end
            self:collectPoint(p)
            self.index = self.index + 1
        end
        return
    end
    if self.phase == 'assemble' then
        for _ = 1, 256 do
            if not self:assembleStrip() then
                self.edges, self.remaining, self.lastGap = nil, nil, nil
                self.phase, self.checkFrames = 'coverage', 0
                break
            end
        end
    elseif self.phase == 'spot' then
        for _ = 1, 64 do if not self:stepSpot() then break end end
    end
end
