# Courseplay Beta for Farming Simulator 25

<!-- cp-handoff:start -->

**Courseplay FS25 · 田间作业分支开发交接**

> **接手先读**　这是基于 [Courseplay FS25 8.2.0.0](https://github.com/Courseplay/Courseplay_FS25/releases/tag/8.2.0.0) 的本地开发分支。一个目标贯穿所有改动，让不同机组在真实田块里尽可能完成指定作业，能说明哪里做过、哪里还没做、为什么不能继续。版本号一直沿用 `8.2.0.0`。核对故障必须看包的 SHA-256、实际游戏日志和对应源码。
>
> **当前进度**　在 `26E5F692` 四项修复（收尾阻力蠕行保底与防卡死、日志 `%` 崩溃修复与圆角内缝保护、PCA 光滑圆岛、解析 $C^1$ 相切进出与定向回正）基础上，针对 `08DC1BBB` 跑完 4 圈地头后的实景截图与日志（`00:33–00:55`）补充暴露的两处漏耕隐患，已在 `ACB3B43E` 合入两项全机型/全弯角通用升级：（1）在 [Headland.lua](scripts/courseGenerator/Headland.lua) 与 [CpFieldArcController.lua](scripts/ai/strategies/CpFieldArcController.lua) 标记凹凸性 `path.convex` 与真实两体有效牵引臂 `path.effTow`，并将整弯半径上限从 `3.0×tow` 放宽至 `max(3.5×R, 5.5×tow)` 消除同心第 4/5 圈一刀切断崖；[CpArcWorkCheck.lua](scripts/ai/util/CpArcWorkCheck.lua) `compensate` 严格分流“外凸紧圆角（`R <= 1.35×Rmin`）”与“内凹同心弯 / 大半径圆弧”，后者绝不缩半径急拐，改用临界阻尼 $C^1$ 同心外扩圆弧 + 平滑抛物线顶段 + 平顺回正，使多层同心内凹弯在 `scale = 1.0` 下零内缝破损、相邻圈间连续扫掠零夹缝；（2）[CpFieldRouteCheck.lua](scripts/ai/util/CpFieldRouteCheck.lua) 在拐角预检 `previewEntry` 中补齐来向已耕带几何交叠 `cornerGeomOverlap` 并以单次扫掠（配合 [CpSmartTurnEntry.lua](scripts/ai/turns/CpSmartTurnEntry.lua) 可选 `softMaximum` 零缺口缓冲封顶）对齐运行期有界固定障碍小缺口上限 `maxBlockedExcess`，使路边有树的外圈直角直接保留标准贴边 `full corner pending review` 而不再退化成斜肩 `local corner`；同时在 [Headland.lua](scripts/courseGenerator/Headland.lua) `trim` 中计入牵引切线倾斜放大项（`0.5×(tow+W/2)×sin|turn|`），严控斜肩总内移 `<= 0.5 m`。新包 `ACB3B43E` 已通过全仓 328 个 Lua 5.1 静态编译、388 文件逐字节校验及 46/46 项 Windows 原生离线测试（含 6 大机制共 398 组跨机型/跨弯角/跨岛形专项矩阵回归）。新包尚未进游戏验证。[首角实测](#field41) · [路线与转角](#plan) · [田况与预览](#demand) · [构建与测试](#delivery)

[快速定位](#quick) · [复现与现场证据](#field41) · [路线与转角](#plan) · [工作区和边界](#rig) · [升降与驾驶](#drive) · [避障与补作](#recovery) · [田况与预览](#demand) · [断点续作](#resume) · [设置和兼容](#settings) · [版本与交付](#delivery) · [维护规则](#maintain) · [上游说明](#upstream)

<a id="quick"></a>
## 1. 两分钟了解这个分支

**快照日期 2026-12-14，时区 UTC+8。** 分支 `feature/fieldwork-alignment-and-turns`，比较基点固定为 `45d7ad6ce3bcfdf099afb0367c4816100e544af0`。要还原当前行为，必须把基点之后的两次提交和工作区一起读。只看 `HEAD` 会漏掉智能升降、动态避障、田况、断点、覆盖预览和最近重构的大部分代码。

- `c03ceb8f` 首次把机组半径、严格对齐、短程纠偏和长牵引机具转角接进原有驾驶流程。`f6e8c9f6` 增加逐弯策略、地头圈数估算与校验、转向空间检查。这两次提交有意保留原版任务和路径跟踪框架。
- 相对官方基点共 **110 个代码、配置、翻译、工作流和测试文件，新增 42 个、修改 68 个，累计 +40,344 / −690 行**。其中 105 个文件与 `f6e8c9f6` 不同。按最终路径去重，含未跟踪源码和测试，排除本文、`AGENTS.md` 和 `target.md`。打包只收运行文件。
- 当前交付包为 `FS25_Courseplay.zip`，指纹前缀 `ACB3B43E`，完整值见[交付记录](#delivery)。`out/` 中的历史包仅用于本地对照。ZIP 和备份通常被 Git 忽略，新克隆未必带有它们。上游下载链接也不会带来本地未提交功能。

**三条不能混淆的判断**

| 需要回答的问题 | 主要依据 | 常见误判 |
|---|---|---|
| 车和工具能否通过？ | 车体、挂点、车轮或转向轴、尾部和侧翼的扫掠，地面、障碍和车辆状态 | 车头没有撞到就认定整个机组安全 |
| 这个位置允许什么作业？ | 原任务范围、田界、排除区、农场与合同权限、机具作业类型 | 允许拖拉机借用田外空间就允许农具改写田外地面 |
| 这块地真的做完了吗？ | 实际激活的工作面及作业前后的田况读数，结合任务身份 | 路线走完、标记过线、地图染绿就算完成 |

**从症状跳到源码。** 行号会变化，以文件里的类名、函数名和日志关键字为准。以下各节把原行为、为什么改、目前如何工作和剩余风险放在一起。

| 症状 | 第一处入口 | 接下来检查 |
|---|---|---|
| 生成半径过小，换挂后不刷新 | [CpCourseGeneratorSettings.lua](scripts/specializations/CpCourseGeneratorSettings.lua) | `getEffectiveTurningRadius` → [AIUtil.lua](scripts/ai/util/AIUtil.lua) → 生成器实参 |
| 折叠后整田未知、预览报错 | [CpCoverageSurvey.lua](scripts/field/CpCoverageSurvey.lua) | `Coverage stages` 中的 `geometry`、`needed` 与 `uncertainProjection`，展开后查看刷新结果 |
| 外圈被切掉，车辆带具沿弧线行驶 | [Headland.lua](scripts/courseGenerator/Headland.lua) | `Bend candidates` 与 `Headland bend` 分别说明规划和运行选择 |
| 第一个点已对齐却不落具 | [CpFieldArcController.lua](scripts/ai/strategies/CpFieldArcController.lua) | `protectWork` → `inspectContact` → `checkFace` → `allowsContact` |
| 收尾一直前行，接近田外障碍才抬具 | [WorkEndHandler.lua](scripts/ai/turns/WorkEndHandler.lua) | `Smart lift deferred` 的横带和长度、`cpCornerPlan`、`Stop at guarded lift limit` 与 `Headland turn … rejected` |
| 倒车最后几十厘米停顿，随后跳点 | [AITurn.lua](scripts/ai/turns/AITurn.lua) | `CourseTurn:endTurn`、`tryRecoverSmartEntry`、`onFailedApproach` |
| 换点后反复绕圈，拖挂始终未对齐 | [CpCornerApproach.lua](scripts/ai/turns/CpCornerApproach.lua) | 查看 `reject path`、`straight pull`、`reverse needs`，核对末退与前进行程、预计姿态和原角累计预算 |
| 有补耕提示却处理了错误区域 | [CpFieldWorkCoverage.lua](scripts/ai/strategies/CpFieldWorkCoverage.lua) | 主航点与临时航点、`CpDemandAudit`、原始目标、采样状态和作业前标识 |
| 读档提示没有记录或任务不匹配 | [CpDemandSession.lua](scripts/field/CpDemandSession.lua) | `canResume` → `CpResumeRecord:compatible` → `CpResumeReview` → 交接检查 |

### 从游戏入口跟到田里

`modDesc.xml` 负责加载脚本、专精和资源，[Courseplay.lua](Courseplay.lua) 负责全局初始化、地图周期、请求清理与后台更新。`CpObject` 创建派生类时会复制已有基类方法，改基类和新增脚本时必须同时检查 [modDesc.xml](modDesc.xml) 的载入顺序及子类覆盖。下面表示职责与数据流，异步扫描、回调和下一帧的动作未逐一展开。

```text
玩家选择田块、农具与范围
  CpCourseGeneratorFrame → CourseGeneratorInterface → FieldworkContext
    → FieldworkCourse / Headland → Course 和带语义的路径点
    → 按需筛选 CpDemandSession / CpDemandPlanner → 覆盖复查与地图
玩家启动作业
  CpAIJobFieldWork → [智能续作复核] → 驶向起点 → 田间作业
    → 主路线 + 临时进场/掉头/补作路径 → 真实工作区域、接地和田况
    → 未确认片段 → 复核 / 补作 / 安全退出 → 保存与恢复
```

三个坐标约定要先确认。游戏地面坐标用 `x,z`，生成器和寻路器常用 `x,-z`；航向有角度和弧度两种表示。游戏节点局部横轴、路线偏移和生成器法线符号并不相同。`Course:getWaypoint` 取原航点，`getWaypointPosition` 取已应用偏移的位置。不要重复叠加工具偏移、转弯补偿或犁换侧偏移，也不要把动态偏移后的牵引车路线当成原始工作范围。

<a id="field41"></a>
## 2. 41 号田是怎样暴露问题的

### 固定对照条件

地图 `FS25_CarpathianCountryside_crossplay.CarpathianCountryside`，田号 41，原版 CLAAS XERION 12.650，后挂 `FS25_JohnDeere_2730Ripper_13Shank.zip`。地块和车辆只是可复现的例子，不能用名称、田号或航点编号写例外。用户实际关心的是外侧边缘覆盖、自然的落具动作、遇阻不死等、续作不重做，也不能为了达成覆盖率越权改地。

| 量 | 这套机组在日志中的值 | 影响 |
|---|---|---|
| 有效作业宽度 | 约 9 m | 外圈通常从边界向内偏半幅 4.5 m，衔接余量为 0.9 m |
| 机组需求半径 | 10 m | 旧生成器曾使用 5 m，行驶控制器使用 10 m |
| 牵引长度 | 约 9.7–10.3 m | 从车的方向节点量至工具转向轴，夹角会影响测量 |
| AI 前、后标记 | 方向节点后约 5.2 和 18.3–18.4 m | 同一路线换一个升降标记，触发时刻可相差约 13 m |
| 倒车跟踪参考 | `aiMarkerBack` | 转向轴和倒车跟踪节点相距约 8 m，弧线半径与倒车终点不能共用一把尺 |
| 真实作业区 | 5 个 `plow` 区，当前日志 4 个有效、1 个退化 | 要按每个工作面判断，不能把整台机器外框涂成已耕 |

### 现场时间线与修复结果

以下是玩家实际运行留下的记录。时间均为香港本地时间。`log.txt` 会轮转，优先按日期、关键字和机组搜索，行号仅针对当时文件。`WORKING: speed` 一类日志常是当步限速或目标速度；精确车速看 `actual`。使用临时路径时，控制器编号与主航点编号不能直接相减。

| 日期和包前缀 | 现场观察 | 改动与证据边界 |
|---|---|---|
| 12-12 22:15–22:16 · 官方 `9F523493` | 生成 1 圈、1 圈全圆角，半径 5 m。22:16:18.601 两侧标记距起始线 2.0/4.3 m，横偏 0.7 m，`aligned=false`；43 ms 后下达落具，20.468 才进入作业 | 旧 15° 只参与选择纵向距离。日志按间隔采样，不能断言发指令那一帧仍为 false。由此引入整体姿态和接地前后检查 |
| 12-12 22:20:43 · 官方 | 从主点 43 重启，距离不足 20 m，明确记录 `no alignment course needed`；过外角只有 `Tight turn` | 移交距离与允许落具分离。地头普通圆弧和专用转角动作也分开处理 |
| 12-12 23:40–23:41 · `8F98DEB3` | 主点 20，`FINISHING_ROW`，前方约 1.4 m 受阻，抬具标记 `dz=-4.6` 一直不变，约一分钟后 `ERROR_NO_PATH_FOUND` | 原本要求先完成行尾才检查转弯。后来将预判前移并允许中断收尾。4.6 m 是标记差值，不能直接登记成 4.6 m 漏耕 |
| 12-13 01:53–01:55 · `54650374` | 首角受阻后退 7 m，转弯后临时倒车点 63 附近约 20 s 无进展。转到主点 29，构造 41.4 m 引导段，从点 31 工作 | 直接寻找远处重入点造成大段空驶。新顺序是停姿复核、短程纠姿、原转角再规划、最近可行替代点。失败原因不应全部映射为找不到路线 |
| 12-13 03:00–03:02 · `5FD0C49F` | 首角约 80°，接管范围 `[-4.49,3.60]`，重叠 0.90 m；仍触发边界限制。03:01:46 停车时允许缩短 0.811 m，实际缩短 0.490 m，03:01:48 从点 22 恢复 | 这是一次成功的近目标落具证据。第二角点约 66–82，航向从 −87° 到 +6°，仍在工作，拖拉机横偏多在 0–0.1 m，玩家看到外缘漏耕。跟得准也可能是规划带本身不够宽 |
| 12-13 04:05–04:07 · `045F47FE` | 两次生成均 `blocked 74543`、其余为 0。第一圈多处 `working geometry unavailable`、`working tangent outside scope`，外圈大量退回圆弧；第三圈仍出现两个完整角。04:06:34 寻路成功，04:07:09 已对齐，随后 `unverified working face`，重试后才报 `No clear run-in` | 一项退化几何能否决全机；权限、田况、未知和障碍混到一起；预判失败又被当成姿态错误。旧日志无法证实 74,543 个点全由单一条件拦截。静态检查通过也曾发生此回退 |
| 12-13 04:59–05:04 · `F1D69170` | `Work areas [preview]` 和 `[pre-contact]` 都是 4/5 有效、1 个退化；覆盖预览有分项读数。但第一个点落具前仍拒绝，未进入该趟正常工作 | **部分改善，仍有阻塞。** 不能将工作区识别恢复等同于整机可以开工，也不能用本包宣称已经复现并通过第二角 |
| 12-13 05:54–05:56 · `C935C031` | 顺/逆时针各生成一次（`1535` 点/`27` 弯与 `1568` 点/`27` 弯），整套耗时约 `36.7 s`（地头单帧 `10.8 s` + 覆盖预览 `25.9 s` / `2113` 帧，产生 `3` 条补线）。`05:56:21` 主点 1 正常落具并进入 `15 km/h` 犁耕；第 2–4 圈恢复全部尖角，但第 1 圈 5 个主外角仍有 4 个因 `no off-field access`、`navigation blocked`、`traffic lane`、`outside assigned field` 退回圆弧。`05:56:31` 接近首弯 `19..34`（80°）时运行期判 `raised local transfer`，点 19 提前抬犁跳至点 34，点 34 因紧贴弯口报 `No clear run-in`（`ERROR_NO_PATH_FOUND`）停机 | **首点落具与内圈尖角已实机打通，暴露三项阻塞。** 不可购路缘产权、AI 导航层、4 m 交通样条与 23 顶点粗轮廓弦高共同封死首圈；运行期提前弃弯跳至弯口且 `rejoinAt` 锁死 `shifted=true` 导致无法顺延重入；全田逐格 `cellObstacle` 与未缓存边缘探测造成严重耗时 |
| 12-13 13:45–13:47 · `28CA920A` | 9 m 后挂工具、半径 10 m、牵引约 10.2 m，自动模式生成 4 圈。4/5 个工作面有效，折叠预览将全部 20,979 个有需求采样格标为未知。外圈六个主要弯仅一处采用完整尖角。约 80° 首弯因回入作物检查保留圆弧，运行时主点 19–34 改选完整转角 | 13:47:39.876 前方传感器读数 8.5 m。40.166 一个点超出接管带 0.072 m，41.673 无法证明来向连续接触，42.817 才抬具。73 点临时动作整段预检被拒，尚未倒车。34 无净进场线，35–38 共 8 次仅前进寻路失败，49.594 以 `ERROR_NO_PATH_FOUND` 停工，`hasFinished=false` |
| 12-13 14:48–14:50 · `AAF80E04` | 第 20 点距收尾保护限位 0.09 m 停稳抬具。0–0.015643 m 的横带有一段记录，但未能从 −1 m 起证明连续覆盖。21 点两次末退均报 `boundary (crop, part tool)`，中间实际沿入弯方向直退 12.1 m | 改为仅前进进场后，21 无净进场线，随后改选 22–25。三次找到约 60.9、73.6、76.0 m 的左转—直行—左转路径，备车目标分别在身后约 1.7、8.2、13.2 m。前两次仍未对齐，第三条已生成，日志未证明跑完全程 |
| 12-13 15:33–15:34 · `527E2F74` | 15:33:37.943 首角 21 末退需缩短 `8.419 m`（预检 `8.413 m`），现场许可仅 `0.954 m`，改选相邻点 22；倒车时两次在 `remaining 0.485 m / 0.492 m` 停死（`0.01 km/h`），前拉 3.4 m 重试；15:34:36.387 批准停机（`toolX 0.192 m`），36.561 开始降具，36.926 出现倒车微晃日志，37.357 落地瞬间被无原因判 `Missed work start alignment`，38.135 以 `past work line` 跳至 15.6 m 外的点 24 | **定位三项连环根因并已在 `C6AD6A66` 修复**：（1）前排已耕地令后排工作面 `processed=false` 时被 `observe()` 丢弃致 `workBack` 缩水至前排；（2）`FieldWorkerProximityController:getMaxSpeed` 无车队限速时误将 `<= 1.0 km/h` 爬行速度归零，叠加 `TurnManeuver` 仅 0.6 m 延伸段；（3）批准落具后 4 处对齐/静止复核零滞回且无拒绝日志 |
| 12-13 16:20–16:21 · `C6AD6A66` | 0.9×W 一次批准智能抬具、无大绕圈；16:20:51.501 选点允许缩短 `8.32 m`（上限 `8.58 m`）。倒车至距目标仅剩 `0.538 m` 时（16:21:15.764），实时护卫报 `Holding for boundary obstacle, 0.6 m (crop)` 将车刹停；此时整机已完全对齐（车 `0.74°/0.189 m`、具 `0.34°/0.152 m`），总缩短 `8.858 m` 仅超上限 `0.279 m`，却在 19.772 判 `cannot lower: blocked` 并于 20.590 向前跳 `10.1 m`（空跑 `6.6 m`）至点 23，在田角多留出 3–4 m 未耕带 | **定位两项根因并在 `E6588868` / `B956CF8E` 中修复**：（1）倒车选点对边界只留 `0.6 m` 而 `CpFieldMotionGuard` 倒车一律按 `1.9 m` 刹停，叠加 `checkSegment` 0.6 m 步长量化与无微偏预留；（2）受真实边界/固定障碍刹停且已对齐的停机位因超限 28 cm 被一刀切作废大跳点 |
| 12-13 16:34–16:42 · `C6AD6A66` | 16:34:17.970 进入外圈左上角圆弧弯 `Headland bend 66..86`（98.2°），拖拉机已向左转且农具铁架向田内收、距路边树干仍有约 2–3 m 净空；16:34:32.802 在主点 83 报 `Holding for stationary obstacle, 1.2 m, forward true, part tool` 刹停，35.367 因 `downstream(83)` 遇弯角 `> 18°` 截断直接报 `Fieldwork recovery stopped: No safe continuation available` 退工 | **定位三项根因并已在 `B956CF8E` 重构修复**：（1）`CpRigSweep` 强制将所有碰撞盒顶高拉至 ≥ 3.2 m 且展开农具直接沿用 4+ m 折叠运输高度，扫中 2.5–4 m 悬空树冠；（2）把窄架、宽翼与远端 `-18.4 m` 后标包进单块实心大砖块，拐弯时虚空边角扫树；（3）`downstream()` 遇 `> 18°` 弯道即中止搜索导致弯内遇障必退工 |
| 12-13 18:01–18:10 · `B956CF8E` | 9800X3D + RTX 5080 实测：空跑/倒车 95–100 FPS；`WORKING` 贴边拉地掉至 58–74 FPS 且周期性 36–81 ms 尖峰（1% Low 约 20 FPS）；`lp32290`/`lp43648`/`lp43673` 田角评估单帧冻结 349–386 ms（`lp43673` 同帧新建 17 次扫掠与边界守卫）；18:10:28.866 第 252 号角因田边 `terrain step` 需缩短 `6.218 m` vs 零漏耕上限 `4.827 m`（仅差 `1.391 m`）被预检否决，往前跳 `20.1 m` 至点 258 启动 `HybridAStar`（距目标仅 10.7 m 却按 `40,000` 全图迭代上限运行，每 1,000 次耗时 4.3 s、20 ms/帧将主线程锁死 28–30 FPS 近 3 分钟） | **已在 `4189AF11` 完成三大系统级重构**：（1）几何/多边形/静态地形持久化缓存 + 精确包围盒粗筛（降 5× 尾部物理调用）+ 候选共享扫掠器 + 2 帧远距探测削峰与稳态 `observe` 去冗余；（2）局部转角寻路动态预算（`2,500–8,000` 迭代、`5 ms/帧`、`2.5 s` 总限时）+ `checkPoseCoarse` 轻量节点边界粗筛与超时快切；（3）转角预检与换向统一支持有界小缺口就地落具并精准登记未耕条带 |
| 12-13 20:18–20:30 · `4189AF11` | 帧率与局部寻路耗时大幅改善（`2.28–2.30 s` 封顶），但实测暴露六项现场问题：（1）20:19:52 首角 21 倒车需 `8.355 m`（预检 `8.350 m`），现场许可却缩水至 `4.830 m` 且抬起机具被 42 号田活作物拦截跳至点 22 并触发多余“倒车→前进→再倒车”耗时 58 s；（2）20:22:52 弯道 173..186 出现 `corner re-entry physics unavailable`（命中非静态场景对象时原因缺省误报）；（3）20:25:22 第 252 号角车轮探边触发 `neighbouring land` 中断收尾，抬具重规划 `Work areas [active]: 0/5` 致预检 `-1.000 m`，`6.218 m vs 4.828 m`（`+1.390 m`）陡坎在微弯处被 `planBlockedStart` 0.1 m 共线阈值否决，弃弯前跳 258/259/260 时第 1 次避果超时、第 2 次误将备车位前移 `lead/2` 砍掉 5.1 m 拉直段，三次均以 `3.5°–5.3°` 被拒并耗尽 `7/6` 预算停工；（4）20:18:38 预检即对 1234 点报岛屿预警，20:29:55 重启行至 1193 命中 `island` 空气墙留下 17 段缺口，跨段转场寻路 `1234→1235` 两次耗时 `7.79 s + 6.75 s` 均无解且因 `rejoin` 被清零在 `No clear run-in to waypoint 1235` 直接退工 | **已在 `4D6ADA1B` 完成六项通用修复**：（1）`smart` 模式机身/抬起农具允许借道邻田平地，严守落具作业权限与水域/陡坡/陡坎/实体障碍；（2）扩展多排遮蔽判定支持斜角前排、<= 12 cm 后排收边外探与 3 排级联保留完整深度；（3）长牵引尖角出弯前拉直段按角度动态加长至 `2.5×tow + buffer`（紧窄处自动回退紧凑拉直）；（4）修复抬具静态预检回退、微弯 `planBlockedStart`（<= 6° / 0.5 m）及前向恢复第 2 次避果切换保留满拉直段并缓存 `corner.ignoreFruit`；（5）移除 `smart`/`outside` 与路线预检的岛屿平地草皮空气墙并放行限田农具绕岛非耕地 `inert` 接触，给 `startPathfindingToNextWaypoint`/`startConnectingPath` 加 `5 ms / 3 s` 预算封顶并经 `rejoinAt` 顺延重入；（6）完善 `CpRigSweep` 行人/静态/动态物体分类。后续 21:24–21:25 实机复测见下一行 |
| 12-13 21:24–21:25 · `4D6ADA1B` | 41 号田实测发现首角 `19..34`（80°）在路线生成（`denied outgoing scope=2`）与实时行驶（`corner outgoing scope`）均退回圆弧。根因：`smart` 放开物理借道邻田后，`CpSmartTurnEntry.select` 未校验最终落具停机位的工作面接触许可，误选 `shortening = 0 m` 将真实工作面直接停在 42 号邻田上，随后被 `checkContacts`/`checkTangents`/`protectWork(true)` 按 `scope` 否决整角 | **已在 `27FB632E` 完成通用修复并拓展全机型兼容**：（1）生成预检（含折叠预览）、运行净空预检（补齐 `checkCornerClearance` 透传 `allowed`）与实时 `CpHeadlandTurnCheck`/`CpSmartTurnEntry`/`AITurn` 全链路接入 `checkLowerPose` 落具工作面校验，使物理借道与落具范围解耦，同步收紧短牵引倒车步长至 `min(0.35, axleLength/6)` 并对齐前拉回退逻辑；（2）为 `AIDriveStrategyCombineCourse` 豁免耕作类严格对齐卡死，并新增 90°/-90° 侧向作业模块化载具与 180° 反向挂载机具的 2D 投影与标记法线对齐。后续 21:59–22:19 实机复测见下一行 |
| 12-13 21:59–22:19 · `27FB632E` | 41 号田实测确认首角尖角恢复并可连续作业 20 分钟，同时暴露五项问题：（1）22:02:34 首圈左上角 `66..86`（98.2°, R 12.1）全额 3.21 m 外甩碰路边树直接归零且空表 `{}` 屏蔽 `tightTurnOffset`，第 2/3 圈内凹弯 `207..221`（-83.4°, R 10.8）与 `482..487`（-64.2°, R 19.1）自锁 `correction too tight`；（2）4 号电线杆小岛（半径 ~1.2 m）仅外推半幅得 5.7 m 死小圈并绕 360° 死圈拉翼撞杆，22:19:13 主点 602（`351.03/-138.49`）自家 41 号田真耕地落入 1 m 粗岛屿多边形夹缝被误报 `scope` 停机退出；（3）`245..247`（10.3°, R 18.1）与 `347..349`（-10.5°, R 47.3）微折线被 `findBends` 平方量纲（260 m）误收并在 `scan`/`active` 全程急刹至 0/5/8 km/h；（4）22:01–22:04 拐角倒车锁死 4.0 km/h，22:10 玩家走开后仍受 `movingUntil` 3 s 空等；（5）默认顺时针绕圈不合多数田块习惯 | **已在 `71D2B5DB` 完成五项通用升级**：（1）`CpArcWorkCheck.compensate` 改为“晚入弯 + 往外甩拐大弯”，`CpFieldArcController`/`Headland` 支持 `1.0/0.75/0.5/0.25` 逐级最大安全外甩、修复短弦自锁与空表屏蔽；（2）`Island` 按转弯半径与牵引内轮差撑开微岛大弧并取消微岛 360° 死圈，`CpFieldBoundaryGuard` 放行非 `strict` 模式下自家真耕地落入 1 m 粗岛缘夹缝（实体防撞不变）；（3）修正 `findBends` 线性阈值与微折线过滤，重构 `limitSpeed` 消除扫描急刹与弯后慢爬；（4）解开 `AITurn`/`AIDriveStrategyFieldWorkCourse` 4 km/h 硬限速与 `turnSpeed` 封顶并按制动曲线平滑刹停，`CpRigSweep`/`CpFieldMotionGuard` 识别玩家行人并在离开安全区后即刻解除礼让；（5）`headlandClockwise` 默认改为 `false`（逆时针）。23:03 生成路线复查见下一行 |
| 12-13 23:03 · `71D2B5DB` | 41 号田重新生成路线（未发车）复查发现四项路线生成与提示问题：（1）电线杆小岛绕行被重复外推至 `13.2–14.0 m`（直径近 28 m 留大空圈）且取消首趟绕圈导致岛南北两头三角区漏耕；（2）第 4 圈左下角 `206..220`（83.4°）因前几圈多档圆角扫描耗尽共享 `arcBudget`/`turnBudget` 报 `turn preview budget` 退回圆角（全田 `direct preview budget=11`）；（3）圆角“晚入弯 + 往外甩大弯”在地图与 3D 蓝线上不可见；（4）展开态常规生成成功仍弹出 `InfoDialog` 大警告框，与折叠态状态栏提示体验不一致 | **已在 `08DC1BBB` 完成四项全机型/全岛形通用修正**：（1）`Island` 改按 `innerPoly` 局部曲率、最小转弯半径与牵引内轮差实时计算绕岛轨迹（紧凑圆岛精确匹配外圈 `~11.7 m`、长条岛直边贴 `W/2` 仅弯头外甩），安全圈放得下时恢复首趟绕岛一整圈，并经 `isIslandBypassWidened` 阻止运行期 `calculateTightTurnOffset` 双重叠加；（2）`Headland` 外凸急弯优先试尖角 + `CpFieldRouteCheck:beginHeadlandPass()` 逐圈保底预算，保住第 4 圈及多圈全部尖角；（3）为保留圆角的安全部分外甩写入 `cpPreviewOffset` 并在 `CoursePlot` 与 `CourseDisplay` 直接所见即所得绘制（底层航点零双重偏移）；（4）`CpCourseGeneratorFrame` 将生成成功后的常规预演/转向复核提示统一改走底部 `addStatusMessage` 状态栏。23:47–00:10 实机复测见下一行 |
| 12-13 23:47–12-14 00:10 · `08DC1BBB` | 41 号田连续实机测试（23 分钟）确认四圈尖角、2D/3D 路线与状态栏提示正常，同时暴露四项运行与绕岛问题：（1）`00:09:10–00:09:41` 主点 412 收尾限位前因深松土壤阻力拖垮低速巡航，车速跌至 `0.1–0.2 km/h` 卡停 31 秒才越过限位抬犁；（2）`CpUtil.internalPrint` 对含 `'partial 100%'` 的单参日志再次 `string.format` 抛出 `invalid option '% '` 异常，导致 `CpFieldArcController:904` 在写入 `self.active` 前崩溃回退 `deferReview`，叠加旧外甩函数滞后过长造成圆角内侧接缝出现缺口；（3）1 m 网格锯齿电线杆（9 边形）被误判为长条岛，生成 11.1–13.5 m 歪多边形绕岛圈；（4）距离电线杆约 11 m 的相邻直行趟擦过外扩绕岛圈被误判需绕行，进出岛生硬折角，且出岛并线仍被一刀切禁 `tightTurnOffset` 拖出三角漏耕 | **已在 `26E5F692` 完成四项全机型/全岛形通用升级**：（1）`WorkEndHandler` 增加 `min(turnSpeed, 2.5) km/h` 蠕行保底（`<= 0.10 m` 精确刹停）与近限位土壤阻力防卡死保护（`< 0.6 km/h` 滞留 `>= 1 s` 平稳刹停抬具并按中断登记，绝不误判障碍/冻结停机）；（2）修复 `CpUtil.internalPrint` 含 `%` 单参崩溃，重构 `CpArcWorkCheck.compensate` 为真几何晚入弯恒定大弧与早回直道，新增 `innerMissing` 并在 `CpFieldArcController`/`Headland` 5 档中硬保 `candInner <= directInner`；（3）`Island` 改用 PCA 最小外接矩形与圆度判形 + 真实两体挂点-车轴公式（`effTow = sqrt(max(0, a^2 - h^2))`），为紧凑圆岛输出光滑正圆（9 m 长牵引电线杆收紧至 `~10.0 m`），为长条岛做 `SplineHelper.smooth` 顺滑；（4）`Polyline:goAround` 与地头/中心布线传入 `guardPolygon = innerPoly` 彻底消除擦边误绕行，引入解析 $C^1$ 相切圆角平滑进出圆岛，并让 `calculateTightTurnOffset` 仅抑止同向绕圈而在反向并线与进出圆角自动恢复纠偏。后续 00:33–00:55 四圈地头收尾复查见下一行 |
| 12-14 00:33–00:55 · `08DC1BBB` | 41 号田跑完 4 圈地头后实景截图与日志复查再暴露两处漏耕（且仿真确认 `26E5F692` 尚未完全覆盖）：（1）中部绕院墙右转内凹 4 圈同心弯（`R = 10.8 / 19.2 / 24.2–27.6 / 27.6–36.0 m`）在第 2–3 圈弯面漏出宽约 `1.1 m` 麦子——因 `compensate` 将“缩半径急拐”套到了大半径内凹同心弧上致内缝过冲，且 `maxBendRadius = 3.0×tow`（`30.6 m`）一刀切归零第 4 圈；（2）最外圈左下角 `Bend 269..282`（`83.4°`）因路边固定障碍触发 `denied re-entry stationary` 误杀 `full corner` 后，`trim` 放行了 `15°–18°` 大斜肩 `local corner`，把直拉切线整体向田内拉偏 `1.5–2.5 m` 留出外缘三角未耕麦子（`23:51:24` `Work gap near wp 174: 125/216`） | **已在 `ACB3B43E` 合入两项通用升级（完整保留 `26E5F692` 四项修复）**：（1）`Headland`/`CpFieldArcController` 传入 `path.convex` 与真实两体 `path.effTow` 并将 `maxBendRadius` 放宽至 `max(3.5×R, 5.5×tow)`（继续过滤 `< 15°` 微折线），`CpArcWorkCheck.compensate` 仅对 `convex ~= false` 且 `R <= 1.35×Rmin` 的外凸紧圆角启用缩弧延迟入弯，对所有内凹弯与大半径同心弧采用临界阻尼 $C^1$ 同心外扩圆弧 + 平滑抛物线顶段 + `ease` 回正，使 4 圈同心内凹弯在 `scale = 1.0` 下零内缝撕裂、圈间连续扫掠 `0.00 m` 缝隙；（2）`CpFieldRouteCheck:previewEntry` 新增 `cornerGeomOverlap` 保守核算来向已耕带几何交叠并在单次扫掠中对接 `maxBlockedExcess`（配 `CpSmartTurnEntry.select` 可选 `softMaximum` 防止零缺口停机被缓冲推超限），让路边有树的外圈直角直接保持贴边 `full corner pending review`；同步在 `Headland:chooseCorner` `trim` 中计入 `0.5×(tow+W/2)×sin|turn|` 切线放大项将斜肩总内移硬控在 `<= 0.5 m`。新包尚待实机复测 |

**历史对照（`F1D69170` · 04:59–05:04）。** 当时 04:59:29 `Bend candidates` 汇总为 10 个完整转角待复核、1 个局部转角待复核、11 个圆弧待复核、7 个受阻圆弧待复核；04:59:45 覆盖预览（0.80 m，74,543 格）预计覆盖 60,095、重复 6,173、预计漏作 908、受阻 834、未知 6,533、`extra lines 0 (partial, tooLarge)`；05:04:17 在主点 1 `426.21/-85.58` 因 `fieldMargin` 浮点残差 `2.16e-15` 短路关闭 `limitedToField`，落具前报 `(denied): outside` 停机。

**历史实测记录（`C935C031` · 05:54–05:56）。** 该包先消除 `fieldMargin`/`toolOffsetX` 浮点残差、放开原生限田 `inert`/`edgeCell` 与前进提前落具延后、按弯隔离转角预算并修复外角补线 `inert`。实机顺时针（`05:54:07`）与逆时针（`05:54:54`）两次生成均让第 2–4 圈恢复为完整尖角（逆时针汇总 `full corner=8`、`full corner pending review=5`、`local corner pending review=1`、`compensated=1`、`arc pending review=8`、`arc blocked, review required=5`），`05:55:31` 覆盖预览（0.80 m）为预计覆盖 60,633、重复 7,952、预计漏作 854、受阻 834、未知 4,270、`extra lines 3 (partial, tooLarge)`。`05:56:21` 主点 1 `Work areas [pre-contact]` 返回 `4/5 valid, 1 degenerate, static` 后顺利落具并以 `15 km/h` 作业至主点 12。但在 `05:56:31.897` 扫描首弯 `Headland bend 19..34`（80.0°）时，因外侧探及不可购公共路缘报 `direct/correction no off-field access`，临时转角报 `corner outgoing scope`，退回 `raised local transfer`；`05:56:39` 于点 19 抬犁跳至点 34 后，在 0.5 s 内报 `No clear run-in to waypoint 34`（`ERROR_NO_PATH_FOUND`）停机。同时完整生成与覆盖扫描耗时 `36.7 s`（地头同步评估 `10.8 s` 单帧卡顿 + 覆盖预览 `25.9 s` / `2,113` 帧）。

**`C8A3C3CC` 针对性整改（历史包）。** 针对 `C935C031` 暴露的首圈 4/5 圆角、首弯前中途停机与 36.7 s 耗时三项阻塞，在 `C8A3C3CC` 完成 9 个脚本重构：放宽同田粗轮廓弦高与重构 `smart` 路缘语义、彻底移除 `raised local transfer` 并补齐运行时缩短切线与无副作用转角净空预检、放开 `rejoinAt` 沿弯后直道顺延搜索，以及重构田内快速路径/统一地面缓存与覆盖预览/补线分批提速。

**`28CA920A` 的验证边界。** 上一轮修补了单翼失去处理时间、无可用工作面时等候 AI 后标记以及寻路缺少边界约束等问题，构建时的 600 个离线场景通过。随后上述实测仍出现晚抬具和无退避停工。当次工作面仍可用，单侧范围约为 `[-4.49, 3.60] m`，实际兜底等到工作面后缘越过距原抬点 3.71 m 的角顶。寻路器收到了边界约束，但恢复流程禁用了倒车。

**证据范围。** 0.072 m 是某个采样点的横向超量，不能作为还应直行的距离。离线对照复现了多排工作面顺序和微小横移影响接管的缺陷。旧日志没有逐带记录，无法据此确定具体失效工作面，也没有说明临时转弯的哪一段被拒。截图中的第 1257 点是路线预检提示，首弯停工发生在另一位置。不能由旧日志推断第 1257 点对应某个岛屿，或认定当时后方一定可以倒车。

**`AAF80E04` 与上一轮的差别。** 这次成功退避过，失败集中在出弯末退和重新对齐。前述 0.09 m 只表示离停车限位的距离，无法据此认定单侧 90% 接管成功。作物检查命中的是工具，旧日志没有给出精确地面坐标，不能推断是邻田或误报。三条路径追加跟踪段后长约 79.9、97.6、105.0 m，备车终点到落具参考位置的纵向余量只有约 3、8、12.9 m。把整段延长线算作落具前拉直距离，会高估长牵引工具的对齐机会。

<a id="plan"></a>
## 3. 路线如何从田块变成可驾驶转角

### 3.1 从“手填圆角半径”到“按机组决定路线”

原版能算运行中的转弯半径，生成器却使用独立的半径选择值。加载时估算一次，换挂或恢复配置后两个值可能脱节。41 号田出现 5 m 对 10 m 的不一致，就是最初的改造动机。

- [CpVehicleSettings.lua](scripts/specializations/CpVehicleSettings.lua) 接收挂接、卸载和工作宽度相关变化。卸载事件可能早于挂具列表更新，`requestTurningRadiusUpdate` 将测量推迟到后续更新；自动宽幅/偏移更新（`updateAutomaticWorkWidthAndOffset`、`updateAutomaticBunkerSiloWorkWidth`）与默认重置回调拆分，卸载回裸车时同步复位宽幅并消除重复 `resetToLoadedValue`。[CpCourseGeneratorSettings.lua](scripts/specializations/CpCourseGeneratorSettings.lua) 在加载完成、首次更新、挂具变化、打开界面和生成前维护测量值，并在联机 `onReadStream`/`onReadUpdateStream` 同步刷新地头圈数估算，透传 `noEventSend` 并修正控制台打印索引。手动值放在原来的 `turningRadius` 中，自动值单独存放。服务器负责 GIANTS 工具半径测量，客户端通过初始和增量数据流接收。
- [AIUtil.lua](scripts/ai/util/AIUtil.lua) 的 `getTurningRadius` 合并车辆配置、引擎最小半径、子车辆的配置或引擎测量以及缺失数据的回退。不是简单由车辆轴距推算。`canBackStraight` 增加 `steeringAxleNode` 句柄存在性校验、多部件倒车参考节点归属判断（`isPartOfImplement`）与他机阻塞检查（`otherImplementBlocksTurnBackward`），`canBackAtHeadland` 补齐 `attachment.object` 空值防护。手动半径低于需求时提示，仍按手动值规划；物理检查仍须考虑真实机组限制。
- [CpHeadlandPlanner.lua](scripts/ai/util/CpHeadlandPlanner.lua) 从 `frontMarker/backMarker`、物理前后伸出量、挂具轴距、转弯半径、转角与边界设置生成 `rig`，并对 `margin`/`toolOffsetX` 做 `< 1e-4` 浮点噪声归零；对反向驾驶室及 90°/-90° 侧向作业模块化载具通过 `projectedBoundsZ` 将本体与刚性挂载模块的四角包围盒和标记直接 2D 投影到 `direction`（`vehicle:getAIDirectionNode()`）轴系（保证侧向宽幅载具按田间作业进深而非公路车长计算前后伸出量，同时对带转向轴的牵引挂具保持沿铰链未缩水总长），并在 `estimateDepth` 中计入 `|rig.toolOffsetX|` 扫掠宽幅。签名只应依赖生效设置，隐藏的手动值不应导致自动模式失效。
- [HeadlandCount.lua](scripts/courseGenerator/HeadlandCount.lua) 结合田界、排除区、行进方向、可用横截面、地头净深和中间区域剩余宽度估算。宽度为 W、重叠比例为 p 时，n 圈占用深度为 `W × [1 + (n − 1) × (1 − p)]`。第一圈中心通常内缩半幅，其后间距为 `W × (1 − p)`。9 m、7% 时第一圈内缩 4.5 m，圈间距 8.37 m。日志里机组预估 3 圈、田地校验 4 圈可以同时成立。自动圈数与圆角圈数互相独立。
- [CourseGeneratorInterface.lua](scripts/courseGenerator/CourseGeneratorInterface.lua) 读取有效策略（归一化 `< 1e-4` 的 `fieldMargin` 防止 `2.16e-15` 触发多余的 `Headland 0` 偏移；向 `context.towLength`/`context.axleLength`/`context.hitchLength` 传递真实挂点与牵引车轴几何供绕岛运动学计算；拦截过期 `onFieldDetectionFinished` 回调；`nHeadlands == 0` 时忽略隐藏的转角设置；为 `HEADLAND_CORNER_PREFER_SHARP` 启用 `checkBends` 且不再就地改写 `settings.narrowField`/`settings.multiTools`）、处理田界与岛屿，交给 [FieldworkContext.lua](scripts/courseGenerator/FieldworkContext.lua)（`headlandClockwise` 默认逆时针 `false` 并记录 `towLength`）、[Island.lua](scripts/courseGenerator/Island.lua)（`generateHeadlands` 保留原始 `headlands[1]` 作为侵入保护轮廓 `innerPoly`，改用 0.5 m 均匀边界采样的 PCA 最小外接矩形长宽比（`<= 1.75`）与圆度（`>= 0.60`）区分紧凑圆岛与长条/不规则岛，免疫 1 m 网格锯齿误判；按真实两体挂点-车轴内轮差 `effTow = sqrt(max(0, axleLength^2 - hitchLength^2))`（缺省回退 `0.80 × towLength`）与 `rImpl = max(rWork, rBoundary + W/2)` 计算安全绕岛半径，对真正圆岛（`aspectRatio <= 1.45` 且 `circularity >= 0.72`）直接生成光滑正圆并附带 `circleCenter`/`circleRadius`（悬挂零牵引保持 `> 0.25 m` 阈值不误扩，牵引机具 `> 0.05 m` 即按需护翼），对长条/不规则岛采用 `>= max(W/2, 5 m)` 曲率窗 + 两次平滑 + `SplineHelper.smooth` 保持直边紧贴 `W/2` 仅在弯头平顺外甩；安全外圈放得下时保持 `canCircleSmallIsland() == true` 让首趟完整绕岛覆盖南北两头三角区，并对预外扩牵引圆弧航点打上带转向符号的 [WaypointAttributes.lua](scripts/courseGenerator/WaypointAttributes.lua) `setIslandBypassWidened(turnSign)` 标记（同步支持 XML/联机流持久化），使 [AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua) 的 `calculateTightTurnOffset` 仅在同向绕圈时抑制双重外偏，在反向出岛并线与未外扩进出圆角上恢复正常纠偏拉直农具）、[Polyline.lua](scripts/geometry/Polyline.lua) 与 [FieldworkCourseHelper.lua](scripts/courseGenerator/FieldworkCourseHelper.lua) / [FieldworkCourse.lua](scripts/courseGenerator/FieldworkCourse.lua) / [Block.lua](scripts/courseGenerator/Block.lua) / [Center.lua](scripts/courseGenerator/Center.lua) / [Row.lua](scripts/courseGenerator/Row.lua) / [FieldworkCourseMultiVehicle.lua](scripts/courseGenerator/FieldworkCourseMultiVehicle.lua)（全链路透传 `guardPolygon = innerPoly`、`turningRadius` 与 `fieldBoundary`，仅当原直行段真实侵入 `innerPoly` 时才执行绕岛并消耗首趟绕圈配额，彻底消除相邻直行趟擦过外扩圆的误绕行；对带 `circleCenter`/`circleRadius` 的圆岛通过 `tryCircleTangentFillet` 构造解析 $C^1$ 相切入出圆角，入出圆角保持未外扩属性仅绕岛主弧带 `widenedTurn` 标记；仅在 `|fieldMargin| > 1e-4` 时执行田界内缩/外扩，保护空岛屿地头与空行尾）。田界预处理中的 `fieldCornerRadius` 与用户的转弯半径有不同用途。前者整理输入轮廓，后者参与地头圆角及尖角优化。保存过的路线保留已有航点，改参数后要重新生成才能看到新的规划几何。

### 3.2 为什么同一圈可以出现两种转向

早期按整圈分配圆角，最外圈设为圆角时，接近直角的弯道仍可能连续作业通过。现在自动策略对普通单车地头逐圈评估。保留未平滑的参考轮廓，避免先把外圈尖端圆掉，再用这个被削减的范围证明内圈没有遗漏。

| 决策环节 | 代码和关键判断 |
|---|---|
| 找到完整弯道 | [Headland.lua](scripts/courseGenerator/Headland.lua) 的 `bends`、`workPath`、`originalTargets` 合并相邻短弦，考虑累计夹角、弧长、牵引长度、工作宽度、尖端与原始边缘。`bends()` 限制单片不超过 24 顶点 / 60 m 且缓弯 `setback` 改按转弯半径 `r` 缩放，`workPath` 允许在无 `> 15°` 折角时平滑延伸至 45°，`originalTargets` 补入外角斜接楔形目标并防首尾绕圈。只看单个 6° 航向变化，可能漏掉总计 93° 的转弯 |
| 比较候选 | `evaluateBend`、`chooseCorner` 对符合尖角条件的外凸急弯（`>= 55°` 或 `r <= 1.25×R`）优先评估尖角，配合 [CpFieldRouteCheck.lua](scripts/ai/util/CpFieldRouteCheck.lua) 的 `beginHeadlandPass()` 逐圈保底预算（基础 `12,000` 姿态 / `48,000` 采样，每圈保底 `>= 3,000`），避免前几圈消耗预算导致第 4 圈及多圈地头退回圆角；仅在尖角不可行或不适用时再透传 `path.signedTurn`/`path.convex`/`path.effTow` 运行 `{1.0, 0.8, 0.6, 0.4, 0.25}` 补偿择优（外凸紧圆角采用延迟入弯恒定大弧，内凹弯与大半径同心圆弧采用临界阻尼 $C^1$ 同心外扩圆弧），并强制内侧接缝保护（`candInner <= directInner`，杜绝为了外缘覆盖反向拉出内侧漏耕缝），将经碰撞与工作面核验的安全部分外甩（`bestPartial`）连同完整外甩写入 `cpPreviewOffset`（`previewOffsets` 仅在结构断裂或邻弯冲突时清空，不再因 `cpPreviewUncertain` 误删）供地图与 3D 蓝线所见即所得绘制；`bends` 保持完整直角起止肩点归拢并在 `evaluateBend` 整弯层面放宽大半径上限至 `max(3.5×R, 5.5×tow)`（消除同心第 4/5 圈断崖归零，继续按圈间重叠与 `< 15°` 微折线过滤无害缓弯）。`chooseCorner` 受单弯预算上限（`bendCap = 600`、单次尝试 `320`）保护，最多补试一次 `(a, b)` 缩肩且 `trim` 同时计入局部弦高与牵引切线倾斜放大项（`0.5×(tow+W/2)×sin|turn| <= 0.5 m`）杜绝 `15°–18°` 大斜肩内移；仅在保留的圆弧自身受阻时才标记 `arc blocked, review required`。`HEADLAND_CORNER_PREFER_SHARP` 优先执行扫掠 `backingBend` 并在不安全时退回安全候选 |
| 判断是否真的能完成 | [CpFieldRouteCheck.lua](scripts/ai/util/CpFieldRouteCheck.lua) 的 `headlandRisk` 沿来向、转弧、前拉（同步 `HeadlandCornerTurnManeuver.getPullAheadDistance` 并在紧窄处回退紧凑拉直）与回入段检查机组和边界，并将倒车拖挂仿真步长收紧至 `min(0.35, axleLength / 6)` 消除短牵引倒车离散摆角放大；`previewEntry` 新增 `cornerGeomOverlap` 保守核算来向已耕带对出弯全横带的几何覆盖前缀（`earlyLift`/中断缩短自动扣减、耗材与未核实折叠严格不计）并在单次 `CpSmartTurnEntry.select(..., maxTotal, allowance)` 扫掠中（配 `softMaximum` 保护零缺口停机不被额外 `contactMargin` 推超限）对接有界固定障碍小缺口上限 `maxBlockedExcess`，同时经 `checkFacesAtPose`/`adapter.checkLowerPose` 校验候选落具停机位的工作面接触权限（折叠预览经 `CpArcWorkCheck.workAllowed(..., true)` 在同类全幅无耗材条件下同步核验），使路边有树的外圈直角保持标准 `full corner pending review` 交由运行期实测复核，不再被误杀退化成斜肩 `local corner`；`checkCornerClearance` 透传 `allowed` 缩短上限并在 `blockedEntry` 时保持保守 `stopLift = lift`。`checkTangents` 用同一次扫掠选中的抬具位置与回入缩短量检查接触范围。现场以实际机组重新测量，保留岛屿、作物与实体碰撞限制 |
| 生成、连接与保存 | [Polyline.lua](scripts/geometry/Polyline.lua)（相邻 `isCorner` 触发 `overlapsTurn` 时降级标记 `cpPreviewUncertain` 而不中止整圈生成；`goAround`/`goAroundBetweenIntersections` 接入 `guardPolygon` 侵入过滤与 `tryCircleTangentFillet` 解析 $C^1$ 圆岛入出相切圆角）、[Polygon.lua](scripts/geometry/Polygon.lua) 负责沿轮廓滑动、限半径、保留尖角、跨首尾索引与小多边形保护。[Headland.lua](scripts/courseGenerator/Headland.lua) 修正 `connectTo` 过渡点索引偏移并在 `_continueUntilStraightSection` 清除残余 `isCorner`/`headlandTurn`。[Course.lua](scripts/Course.lua) 反转路线时同步翻转 `headlandClockwise`/`islandHeadlandClockwise`，[CpCourseManager.lua](scripts/specializations/CpCourseManager.lua) 持久化 `#fieldGenerated` 属性。[FieldworkCourseMultiVehicle.lua](scripts/courseGenerator/FieldworkCourseMultiVehicle.lua) 保护空 `centerBoundary`/`referenceHeadland`，在空间不够时只保留完整编队组 |
| 执行与回退 | [Course.lua](scripts/Course.lua) 的 `isTurnStartAtIx` 会看行末、下一个点的 `headlandTurn` 及连接段。普通圆弧可能保持 `WORKING`；标记为地头转角时才转入专门动作。运行中还要看 `CpFieldArcController` 的再次审查，不能只看生成器输出 |

发现直接走弧或补偿后仍漏作时，自动模式会继续评估可直退的凸角。优先尖角也检查由多个短弦构成的紧弯。可行时生成器保留两条作业切线和 `headlandTurn` 标记，地图能看到角顶。手动模式保留原有圈数选择。缓弯、凹角、空间不足或禁止倒车时允许保留圆弧。旧路线或现场条件发生变化时仍可用五点临时参考线，主航点编号和存档路线保持原样。切换版本后要看到新生成的角顶，需重新生成路线。

**为什么要双重检查。** 规划时农具可能折叠、场景查询有预算、转弯时出现其他车辆，也可能换了拖拉机。单靠几何圆弧只能描述理想目标。一个候选预测失败不代表所有动作不可行；同样，保留原线待复核也不代表该路线能覆盖尖角。运行时可选择直行圆弧、外摆补偿或经 `checkTangents` + `checkCornerClearance` 双重预检的完整转角；**不再使用 `raised local transfer` 提前弃弯抬具跳至弯尾**——当所有替代方案失败且目标未被 `crop`/`permission` 硬拒绝时，固定退回 `original line, verify ground` 以转弯速度沿原线行驶，由实时运动与接触守卫兜底并在审计中标记 `uncertain`/`arcUncertain` 留待事后核查。追踪 `Bend candidates`、`Rejections`、`Headland bend` 与实际 `WORKING/TURNING` 的组合。

### 3.3 路径跟踪与犁具偏移

[PurePursuitController](scripts/ai/PurePursuitController.lua) 在当前路径上追踪前视目标。路线本身包含几何和事件标记，实时控制器再决定转向、限速、换向和升降。**不要把拖拉机横偏接近零当作农具覆盖合格。**

此前普通策略算出 `tightTurnOffset`，犁具策略覆写 `updateFieldworkOffset` 时只使用自动侧偏。41 号田曾出现日志估计需要约 3 m 补偿、车头贴线而田角漏作。当前检查 [AIDriveStrategyCourse.lua](scripts/ai/strategies/AIDriveStrategyCourse.lua)、[AIDriveStrategyPlowCourse.lua](scripts/ai/strategies/AIDriveStrategyPlowCourse.lua)、[AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua) 与 `CpFieldArcController:steering` 的实际选用路径。保留翻转犁自身的侧向校正，弯道外摆要单独经过覆盖与碰撞检查。将上一段弧线的平滑偏移带入换向点、直线倒车或下一行的对齐坐标，会让机组即使摆直也过不了 0.2 m 检查。不要在所有情形直接加固定偏移。

<a id="rig"></a>
## 4. 农具几何、有效作业与安全边界

### 4.1 五个声明区域不一定都有面积

2730 的 `2730_13.xml` 声明了五个 `processPlowArea`。`2730.i3d` 中 `workAreaStart4` 和 `workAreaHeight4` 分别映射到 `0>2|0|0|0|2|9`、`0>2|0|0|0|2|11`。二者同父节点 223，局部坐标均为 `(-4.5, -0.9, -2.899)`。三点无法张成有效平行四边形。旧版在循环里直接返回，导致其它四个工作面一并丢失。不同碾压机、犁具、播种机的接地点、工作面数量与开关条件也不同，不能针对型号或节点编号打补丁。

| 数据层 | 使用时机与职责 | 不该做的事 |
|---|---|---|
| [WorkWidthUtil.lua](scripts/ai/util/WorkWidthUtil.lua) | `workAreaIterator`、`mainWorkArea`、`footprint`、`sectionEnabled` 处理结构、节点、几何、分区与宽度；递归遍历全部 `dynamicMountedObjects` 挂载割台，并在 `getAIMarkersFromWorkAreas` 同时评估 `start`/`width`/`height` 三节点以兼容反转轴 Mod | 不能把轮廓宽度、商店标称宽度或缺失节点直接当有效作业 |
| [CpActiveWorkAreas.lua](scripts/ai/util/CpActiveWorkAreas.lua) | `selection`、`read`、`capture` 逐工具逐区分类，记录 `activeAreas`（含无节点句柄的 `source` 与 `consumes` 标识）、`fullProcessed`、`partialContact` 与 `fieldLimited`；非消耗型前后双机具同类作业在整机汇总后再判定 `no active contact`；`report.straight` 同时支持 180° 反向挂载（`|lz/norm| >= cos(3°)`）与 90°/-90° 侧向作业模块（按真实左右 AI 标记连线与 `vehicle:getAIDirectionNode()` 垂向误差 `<= 3°` 核验），`signature()` 返回 `(sigString, ready)` 并纳入 `varActive`/`spray`/`plowRot` 状态变化 | 单个退化区不应抹掉同种作业的其它有效区；单翼短暂越界或后排跟耕掉处理时间不能直接抹掉全幅宽几何 |
| [CpArcWorkCheck.lua](scripts/ai/util/CpArcWorkCheck.lua) | `measure`、`straightProfile`、`compensate`（按 `path.convex` 与 `radius <= 1.35 × minRadius` 双通道分流：外凸紧圆角采用真几何“晚入弯 + 恒定安全大弧（`Rw >= 1.06 × minRadius`）+ 早回直道”；内凹同心弯、大半径圆弧与缓弯绝不缩弧半径，改用按两体有效牵引臂 `path.effTow` 定标并经曲率余量约束的临界阻尼 $C^1$ 同心外扩圆弧 + 平滑抛物线顶段 + `ease` 回正，入弯直道 `d <= a` 严格零偏移、各档均零 `correction too tight` 且多层同心圈间连续扫掠零夹缝；悬挂零牵引农具不外甩；`evaluate` 同步统计内侧接缝缺口 `info.innerMissing` 供调用方硬保内缝不增）、`workAllowed`（新增可选第 6 参 `allowFolded`，默认 `false` 不变，仅 `CpFieldRouteCheck:previewEntry` 在已验证折叠预览几何时传 `true` 以核验候选落具停机位工作面权限）与共享连续扫掠面几何 `sweptShape`/`inSweptShape`（消除浅工作条步进栅格斑马纹漏采）；分步预测实时步长 `0.45 m`、同步预览步长 `0.85 m`。规划可用折叠预览，落具前用静态工作面，运行采信真实生效的工作区 | 不能要求“先落地激活才准落具”，也不能用接触包络直接注销补耕点 |
| [CpRigSweep.lua](scripts/ai/util/CpRigSweep.lua) | 固定部件和牵引体分别按多部件分段测量（底盘、纵向聚类的宽翼作业排、突出轮组与窄牵引杆独立成盒，总盒数受边界守卫预算约束，不把窄架/宽翼/远端 `aiBackMarker` 合成实心大砖块）；按真实离地高度 `[bottomY..topY]`（移除 3.2 m 硬下限与多余 `+0.2` 偏移）区分折叠运输高、拖拉机驾驶室/高料箱高与展开低矮翼架高；采用旋转无关的欧氏 `axleLength` 兼容 90°/180° 载具并在 `reset()` 补齐 `self.constraints` 空值防护；**按整机状态签名（挂接、折叠/动画、分区、翻犁、幅宽/半径与挂点坐标）弱键持久化缓存测量结果**（命中零场景树与地形重扫，任何状态变更或节点失效即刻失效），并预计算精确并集外包络 `fixedEnvelope`/`trailingEnvelope` 在 `SweepDetector` 中执行零漏检宽相粗筛（开阔地 1 次 `overlapBox` 替代 5–6 次，命中外物再精确逐盒复核）；完善碰撞回调分类（`PLAYER` 归 `moving` 且显式标 `reason='player'` 供运动守卫快速解除礼让，`TRAFFIC_VEHICLE` 归 `moving`，`STATIC_OBJECT`/`STATIC_WORLD`/`BUILDING`/`TREE`/`AI_BLOCKING` 归 `stationary`，其余活动物体显式标 `dynamic object` 不再误报 `physics unavailable`）；多排作业区全标 `working` 令 `contactEnvelope` 安全失败 | 碰撞箱用于判断能否通过，不能拿它涂满整个已耕区域，也不能用 4 m 折叠高墙、虚空大矩形、每 2 秒无条件重扫全车节点或错误物体分类误导规划与运行 |

工作面由 `start / width / height` 三点定义。若三点共线、节点无效或投影不可靠，要按原因记录。零面积与未知类型并不等价。有效区域的并集能否覆盖横向各带，需另行计算。运输姿态、静态落具许可、降具完成和确实改写地面，是连续但独立的四个阶段。

### 4.2 把可通行、可作业和可证明覆盖分开

- [FieldBoundaryDetector.lua](scripts/field/FieldBoundaryDetector.lua) 区分自动识别轮廓和自定义边界。[CpFieldBoundaryGuard.lua](scripts/ai/util/CpFieldBoundaryGuard.lua) 统一 `onField`、`activeFarm`、`workAccess`、`allowsWork`、`allowsContact` 与 `checkPose`，并对边距统一采用 `hasMargin`（`> 1e-4`）容差，防止浮点残差误关限田逻辑。地块号不等于所有权；合同必须验证作业类型，能在委托田作业也不自动获得越界作业权。
- **明确允许**才批准对应动作。**明确拒绝**记录 `permission / scope / outside / crop / obstacle / island` 等原因。**未知**可能来自接口缺失、读数异常、未展开或预算不足。保留原因和失败阶段，不能把 `pcall` 失败静默转换成“全田有障碍”，也不能把未知视为授权。
- `strict` 严格限制整机在指定田内并拦截田内岛屿。`smart` 优先田内，允许短距离物理借道时遵循：**拖拉机车轮与抬起/运输态农具机身（含运输轮）均可在有界外探上限（`bodyLimit` 与 `2 × reach` 连续离田行程）内借道平坦无障的邻田（无论邻田是否有活作物）与自然路缘/田内岛屿外缘平地草皮**（支持 `ground` 与 `road` 表面），同时严格拦截一切真实物理障碍（电线杆/树木/围栏/建筑/车辆由 `CpRigSweep` 独立先检）、水面（`water`）、未解析表面、>15° 陡坡（`slope`）及 >0.3 m 陡坎/沟渠（`terrain step`）；同田靠近岛屿边缘的耕地像素（`nearHole`）在 `smart` 下仍按本田通行、在 `strict` 下保持 `island` 拦截；不再以不可购公共路缘所有权、AI 导航层、交通样条或岛屿外缘平地草皮阻断物理通行。[CpFieldRouteCheck.lua](scripts/ai/util/CpFieldRouteCheck.lua) 仅在 `strict` 模式下触发几何 `ISLAND` 预警，`smart`/`outside` 下对岛内真实电线杆/树木/水域/陡坎仍由物理与地形检查准确拦截。对自动检测轮廓（`self.detected`），同田（`fieldId` 一致且远离岛屿）粗多边形弦高容差在 `checkPoint` 放宽至 `3.0 m`（走常规 `permitted` 支持合同田），在 `edgeCell` 放宽至 `2.5 m`（向内搜寻栅格并用 `raw:sample` 核查实际坐标防裁剪误拒与作物漏检）。**持久化缓存与轻量粗筛**：[CpFieldBoundaryGuard.lua](scripts/ai/util/CpFieldBoundaryGuard.lua) 对多边形分带索引（`ringCache`）和真正静态的 0.75 m 地形格属性（`staticBucket` 上限 16,384 格：高程、在田标志、田号、岛距、坡度/陡坎、地表射线结果）跨守卫实例持久化复用，而土地/合同权限（`permCache`）严格按帧刷新绝不陈旧；`checkPose` 具备田内 O(1) 快速路径（`computeSafeReach` + `fieldPermitted`，临近岛屿时仍退出快径执行真实地形检查）并让重叠多盒共享同帧缓存；另提供严格子集契约的轻量 `checkPoseCoarse(pose)`（测试车心与真实分段盒角点/宽边中点、跳过内部密集栅格，较基线提速 11–22× 且对 T 型农具零误拒）供 `HybridAStar` 搜索节点调用。`outside` 放开几何外边界与岛屿草皮限制，实体碰撞（`CpRigSweep`）与实际落具作业范围（`allowsWork`/`allowsContact`）独立严格检查。
- **原生限田豁免、`inert` 与 1 m 粗岛缘耕地夹缝修正**：`limitedToField` 对齐 GIANTS FS25 `Plow:onStartWorkAreaProcessing`（兼容 `getPlowLimitToField`、`getPlowForceLimitToField` 及无 `createFields` 权限强制限田）及 `getCultivatorLimitToField`。`contains` 与 `allowsWork` 始终严格排除田外与田内岛屿；对于 `allowsContact`，只要引擎限田生效、无显式正 `fieldMargin` 且非 `strict` 模式，非田像素（含绕岛贴边时的岛屿非耕地草皮外缘）可判为无害 `inert`，而允许造田的犁具、播种/施肥/喷药等非限田消耗农具及 `strict` 模式仍一律对非田岛屿返回 `island` 硬拒绝；此外，针对自动检测岛屿 1 m 粗多边形（2 m 最小边长）在岛边外扩 0.5–1.5 m 覆盖自家真耕地的夹缝，非 `strict`、无正边距且非局部补耕模式下，当底层密度图证实 `on == true` 且 `fieldId == self.fieldId`、点位于外田界内且仅落在粗岛屿多边形 2 m 边缘带时，放行进入常规土地所有权/合同/作物权限核验（`strict`、邻田与真非田岛屿及物理防撞一律严拦不变），彻底消除绕电线杆时自家耕地误报 `scope` 退工。田外/岛缘可通行或 `inert` 绝不等于允许改写田外或邻田地面。
- **用户最终选择**是犁在指定且有权限的范围内遵循游戏原生规则。待收割作物本身不再是额外的犁耕禁令，未新增一次性翻耕许可。`plowDemand` 读取地表是否已犁过；作物数据仍用于辨别续作目标。对其他工序、邻地与合同不能套用这条规则。若不想翻掉现有作物，不要把它纳入犁地任务的授权范围。
- [CpFieldArcController.lua](scripts/ai/strategies/CpFieldArcController.lua) 将 `findBends` 整弯半径上限放宽至 `max(3.5 × requiredRadius, 5.5 × towLength)` 消除同心第 4/5 圈一刀切断崖，同时继续按瞬态内轮差与 `< 15°` 微折线过滤无害缓弯；在圆角评估中透传 `path.signedTurn`、`path.convex`（由 `course.headlandClockwise` 判定）与真实两体有效牵引臂 `path.effTow`，按 `{1.0, 0.8, 0.6, 0.4, 0.25}` 逐级试算分流补偿（外凸紧圆角走晚入弯大弧、内凹与大半径弯走 $C^1$ 同心外扩圆弧）且强制内侧接缝保护（`candInner <= directInner`），全额被路边树/边界/内缝拦截时自动择优采用安全部分外甩 `partial compensation, verify ground` 并保留审计待核查标记，不再一刀切归零；同时修复 [CpUtil.lua](scripts/CpUtil.lua) `internalPrint` 对单参预格式化日志（如 `'partial 100%'`）重复执行 `string.format` 抛出异常致 `self.active` 未写入而回退 `deferReview` 的问题；`steering()` 仅在存在非空补偿表时返回，彻底消除空表 `{}` 屏蔽 `tightTurnOffset`；`limitSpeed()` 取消后台扫描 25 m 提前急刹至 0/5 km/h（仅在逼近未决急弯刹停线时才平顺减速），`direct` 弯保持正常作业速度，已决策弯道仅在临近入弯至 `bend.last` 区间按曲率平顺调速、出弯即刻释放回 `fieldWorkSpeed`。在 `protectWork(beforeLower, context)` 里区分预览、落具前接触许可、实际工作及制动余程；新增无副作用的 `makeLowerContactCheck(sweep)`，镜像 `inspectContact(true)` / `protectWork(true)` 的工作面接触口径，供 `CpHeadlandTurnCheck`/`CpSmartTurnEntry` 在选点与停机阶段检验候选最终落具姿态是否允许作业接触（实现物理借道邻田与落具作业范围解耦）；`measureCorner` 在恢复后退等已展开但暂时抬具的状态下（`active` 读数为 `0/N` 且未折叠/非消耗/无未知操作）自动回退至静态未折叠工作面测量（`mode = false`），避免恢复重建尖角时丢失预检方案（`-1.000 m`）；`addOuterTargets` 与 `findBends` 同步补入外角斜接目标、缓弯按半径 `r` 估算拐角与曲率上限，将 `roller` 纳入 `soilTool`/`makeCorner`，按加减速距离动态配置 `scan.reserve`，并在 `inspectContact` 中豁免补给等待状态（`waitingForRefillingActive`）。前向接近起点且尚未过线（`dz < -0.05`）时，若物理净空清晰而仅当前提前位置出现纯几何 `'outside'`/`'scope'`，向前投影 `min(loweringDistance, -dz)` 后允许延后落具（不刹停也不中止任务），待过线后再自然落具；对移动阻挡和未核实数据允许有限等待，在起点线后、倒车中或硬拒绝（`permission`/`crop`/`island`/碰撞）时立即拒停。原始普通作业、按需局部任务、正在补耕的任务走不同守卫，后两者不能因兼容性回退而被扩大到整田。

<a id="drive"></a>
## 5. 从进场、落具到抬具转弯

### 5.1 起步与对齐

1. [CpAIJobFieldWork.lua](scripts/ai/jobs/CpAIJobFieldWork.lua) 选择普通作业或智能续作。[CpAITaskDriveTo.lua](scripts/ai/tasks/CpAITaskDriveTo.lua) 与 [CpAITaskFieldWork.lua](scripts/ai/tasks/CpAITaskFieldWork.lua) 在交接时复核当前计划，服务端启动相应驾驶策略。AI 准备、展开、旋转、落具和可继续工作是分步动作；同一帧收到请求不代表动画已结束。
2. [AIDriveStrategyDriveToFieldWorkStart.lua](scripts/ai/strategies/AIDriveStrategyDriveToFieldWorkStart.lua) 距起点小于 20 m 时可省略远距离移交。近距离仍在农具展开、犁旋转后由 `beginWorkAtWaypoint` 校验。远距离进场预留拉直路段，`getWorkStartApproachOffset` 考虑牵引长度与前标记，`limitWorkStartApproach` 检查寻路终点之后追加的直线。寻路成功只说明到达准备点的路径可用。
3. [WorkStartHandler.lua](scripts/ai/turns/WorkStartHandler.lua) 在普通大田作业中校验拖拉机方向节点和各作业机具的朝向，首次批准与前向进场严格要求误差不超过 **3°**、拖拉机及组合幅宽中心横偏在 **0.2 m** 内。通过新增 `getWorkingHeadingError`/`getWorkingHeadingWorld`（先检 `dirNode` 原始偏航，`|rawYaw| <= 45°` 维持原始判定以严拦斜拉翻犁与弯折拖挂；仅 `|rawYaw| > 45°` 时按真实 `leftMarker..rightMarker` 工作条法线并参考 `backMarker`/`getAIDirectionNode()` 解析作业航向，并同步接入 [CpCornerApproach.lua](scripts/ai/turns/CpCornerApproach.lua)），完整兼容 90°/-90° 侧向作业模块化载具与 180° 反向挂载机具。倒车智能落具已批准停稳并进入液压下降后（`reverseLoweredAt` 及已确认停机等待期），经显式 `settled` 通道启用有界落地滞回（横偏 `0.30 m`、航向 `4.5°`），并通过 `pendingWorkEntry.settled` 仅对已落具的倒车交接传至 [AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua) 的 `WAITING_FOR_LOWER`（普通前向进场保持 `0.2 m / 3°` 不放宽），拒绝时记录具体原因与误差值。双侧作业单元各有中心线，不能要求每个单元的中心都与车头重合。还有独立的起始线纵向超越判断。前向接近触发提前落具时，向 `CpFieldArcController:protectWork(true, context)` 传递 `{reversing, dz, loweringDistance}`，以便未过线边缘延后落具而不误停。
4. 起点不合格进入 `STOPPING_TO_REALIGN`。停车、抬具并等待，再选择受控短倒车、沿直线拉直或精确寻路。达标后走 `WAITING_FOR_LOWER_DELAYED`、`WAITING_FOR_LOWER`，确认液压和作业条件后才进入 `WORKING` 或 `MAKEUP`。停止、重新寻路或更换路径时要恢复监听器、清理旧转向和目标，避免上一条线路的回调修改新任务。
5. 葡萄园（`AIDriveStrategyVineFieldWorkCourse`）、收割机/青贮机与拖挂车斗收获组合（`AIDriveStrategyCombineCourse`）等有不同工作协议，已在 `WorkStartHandler:init`（`requireAlignment`）及 `AIDriveStrategyFieldWorkCourse`（`WAITING_FOR_LOWER`、`beginWorkAtWaypoint`）统一豁免耕作类严格对齐卡死，保持原版流畅入行与口袋转弯。多车与专用驾驶策略是否开启 `recovery`、`demand`、`fieldArcs`，以 `AIDriveStrategyFieldWorkCourse:start` 的分支为准。

### 5.2 智能抬具的 90% 到底怎样算

[WorkEndHandler.lua](scripts/ai/turns/WorkEndHandler.lua) 通过 `checkWorkingEdge` 查询 `CpFieldWorkCoverage:canFinishEarly`。正常提前抬具需要实际覆盖，或确认剩余各带两端能由下一段接管。预测区域保留待复核探针。普通手动升降、前挂工具及耗材作业保留各自的触发规则。

生成的尖角和从旧弧线重建的临时角都用 `CpFieldArcController` 与 `CpFieldRouteCheck` 的现场预检结果。`cpCornerPlan.lift` 表示沿来向相对角顶的拖拉机站位。只有多走 0.35 m 后的整段扫掠、接触和回入缩短量仍通过检查，才增加这段制动和采样余量。强制早停时没有该余量。`approachRemaining` 统一接近限速与障碍前瞻的停车目标。无预检计划时以各带共同前缘估算，无测量时受前标记限制。到达停车上限仍无法证明接管时，先停稳复查，再抬具并记录待复核范围。临时转角按原任务弧段核算。

**单侧规则以一块理想直角田地为例。** 单位是米，横坐标表示距下一段外侧田边的距离。机具从下方向田边驶来，转弯后沿田边作业。

```text
外侧田边 0             下一趟中心 4.5             8.1        9.0
         |--------------------|-------------------|----------|
         |<--- 下一趟可接管宽度 8.1 m ----------->| 重叠 0.9 |
         |<----------- 下一趟真实作业带 9 m ---------------->|
                                                  ↑
                                     当前趟作业要推进到这里
```

总预留量为 `W × 0.10`，全部扣在接壤侧，另一侧保留完整半幅。对于 9 m 工具，保守范围是距田边 **0–8.1 m**，中心线保持 4.5 m。早期的双侧算法会给出 0.45–8.55 m，已被替换。左右转时接壤侧互换。不能把工作宽度、驾驶线间距或碰撞箱乘 0.9。

非直角按出边法线、真实直线长度和 [TurnContext.lua](scripts/ai/turns/TurnContext.lua) 的斜角余量投影。角顶在抬具节点后方时保留带符号距离。`handoffGeometry` 选择扣减侧，`predictPiece` 检查剩余片段，`preparePrediction` 留下待验证点。每次预测上限随幅宽在 1,536–6,144 个探针之间变化。

`CpActiveWorkAreas` 标识同一工具的不同工作面。[CpFieldWorkCoverage.lua](scripts/ai/strategies/CpFieldWorkCoverage.lua) 对建带和登记使用相同精度。对多排前后错位农具及前后挂同类非消耗机具，`observe()` 区分两层语义：土壤接触历史 `frame.areas` 仍严格只录 `processed == true`（且 `frame.seamEligible` 保持 `report.fullProcessed`，绝不凭未加工面伪造覆盖或放宽抬具）；用于工作深度与缩短许可的几何轮廓 `self.profile` 则通过 `shadowedByProcessed`（校验同类前排已加工/已入围工作面合并横向并集对后排的连续遮蔽，支持斜角/人字形前排与后排纵向略叠、每侧 `<= 12 cm` 的后排微宽收边外探以及最多 3 轮多排级联遮蔽，兼容轻微挂具偏航）与同签名 `processedSources` 保留被前排已耕地遮蔽或短暂掉帧的活跃后排工作面（避免现场倒车缩短上限相对预检无故缩水；同时按全部活跃面入围条件独立计算 `profileSeamEligible` 以兼容折翼多排农具 2–5 cm 结构缝），且局部接触帧不会将已有完整轮廓的前后深度缩水；任何未加工的单排缺翼、破损前排、单侧/双侧明显超宽（如 `>= 20 cm`）未遮蔽后排、消耗型农具后排或签名变化（折叠/分区/模式/翻犁/空料）均严格拦截或清空缓存。`coveredUntil` 在横向子区内合并同类工作面沿行进方向的真实区间，再取整带共同覆盖。仅相邻、连续且能匹配的工作面可以桥接，停机、抬具、倒车或超时会打断连接。真实缺口、异种作业、无法确认的田外区域及耗尽预算的判断保留为未验证。0.3 m 用于锚定采样历史，不重复扣减接管宽度。

**横向接缝和斜向工作面。** `makeBands`、`mergePartial` 和 `creditSeam` 按实际投影检查接缝两端。容差受幅宽和预留量限制，上限 0.06 m。仅同一农具、同类作业的相邻有效区可用窄缝辅助判断时机，位置仍需复核，不能据此扩大倒车缩短许可。独立的中间窄带必须提供自己的连续记录。出现偏航时，先核实实际侧边，再对离散裁切留下的缺口用相邻帧四角扫掠验证。`no continuous incoming contact` 记录横带、起算点、区间数和第一段起止值。横向缝隙与纵向缺口不能互相抵扣。

停车时仅在同一工作面有当前任务时刻的新处理记录、刚刚前移且位移不足 0.2 m 采样间隔时，允许补采末次接触。逼近受保护收尾限位时，`WorkEndHandler:raiseImplementsAsNeeded` 在未进入刹停前保持 `min(turnSpeed, 2.5) km/h` 最低蠕行速度下限防止深松/重型入土机具把巡航 PID 拖死，并在距限位 `<= 0.10 m`（匹配 `2.5 km/h` 于 `2.5 m/s²` 的真实制动距离，同时完整保留 `0.13 m` 处的实时交接滑行抬升窗口）切入制动停稳复核；若在距限位 `<= max(0.60, 0.08 × workWidth)` 区间内且排除冻结、礼让、运动守卫阻挡与近距传感器停机后仍因土壤阻力停滞（车速 `< 0.6 km/h` 且推进 `< 0.03 m` 持续 `>= 1,000 ms`），立即平稳刹停抬具并经 `registerInterruptedFinish` 按中断收尾精准登记。未获批准时保留待补范围，不为取得批准继续前冲。预算不足时不给未核实的历史覆盖加分，已核实的全幅工作后沿仍可用于基础进场计算。

### 5.3 智能落具与专用直线倒车

默认目标是让农具前端从作业起始线自然进场。空间不足时，才利用实际工作区和已覆盖范围缩短倒车。犁的中部耕齿、位于后部的碾压辊和前置机具不应共享一个固定纵向距离。

- [CpSmartTurnEntry.lua](scripts/ai/turns/CpSmartTurnEntry.lua) 的 `select`（支持可选 `softMaximum` 零缺口软上限，确保原本满足零缺口许可的停机位不被额外 `contactMargin` 推超限）沿候选倒车路线寻找最小必要缩短量，不能跨过障碍去挑一个终点，并在选点通过 `verifyLoweringContact`（快检 + 越界点二分定位 + 7 步细化 + `contactMargin = 0.30 m` 缓冲）及停机复核 `stopped` 中调用 `checkLowerPose` 单独核验最终落具停机位的工作面接触权限——允许抬起机架/运输轮在 `smart` 下合法借道邻田，而真实工作面必须停在合规田内（彻底消除 `smart` 借道误选 `0 m` 缩短将工作齿停到邻田而被 `scope` 否决的退化）。后方安全余量与实时护卫统一口径：边界类阻挡实时硬刹底线 `boundaryGuardMargin = 0.6 m`、选点预留 `brakeMargin = 0.75 m`（吸收 `1 km/h` 爬行制动余量）并按尾部微偏包络（`swayLateral = 0.20 m`、`swayYaw = 1.0°`，以前方 2 m 参考姿过滤第 1 圈平行侧边避免误拒）复核后方边界；物理静止障碍仍严格保留 `obstacleMargin = 2.2 m`。`getSafeStartShortening` 给允许量（并对经核实的起手田外尖角楔区执行 `skipLeadingOffField` 跳过，避免无谓拒缩），`stopped` 在停车后重新核对姿态、覆盖、落具接触权限与净空；另定义降具落地滞回边界（`settleLongitudinalMargin = 0.1 m`、`settleDistance = 0.3 m`、`settleMaxDrift = 0.2 m`、`settleMaxSpeed = 0.00018 m/ms` 约 `0.65 km/h`、`settleRockGraceMs = 400 ms`），供 [AITurn.lua](scripts/ai/turns/AITurn.lua) 的 `maintainEntryStop` 在已批准降具期间吸收重型农具触地微晃，同时保持 `checkPose`（含晃动帧即时重检）、动态接触、近距传感器、倒车档、选中机具折叠关闭/配置变化（按 `CpActiveWorkAreas.selection` 过滤无关折叠辅具）与 `readyAfterReverse`/`finalCheck` 真静止等硬安全闸门毫不放松，并在任何拒绝路径输出明确原因诊断。
- **受外部边界/固定障碍限制时的有界小缺口就地安全落具（预检、换向与运行期统一口径）**：[CpSmartTurnEntry.lua](scripts/ai/turns/CpSmartTurnEntry.lua) 新增动态小缺口容忍上限 `maxBlockedExcess(width, workDepth)`（按幅宽与工作深度动态缩放并封顶 `3.5 m`，如 3 m 约 `1.08 m`、9 m 约 `2.75 m`，严格不高于 `planBlockedStart` 上限）。当尖角最后倒车段在转角预检（`CourseTurn:tryAlternateExit`）、换向复核（`canContinueCorner`）或倒车途中实时受真实持续的 `boundary`/`stationary` 固定阻挡（如陡坎、水域、围栏/树木；绝非移动障碍或未知数据）限制，在先尝试零缺口 `extendExit` 仍无法达零缺口且超量 `<= maxBlockedExcess` 时：[HeadlandTurnCheck.lua](scripts/ai/turns/HeadlandTurnCheck.lua) 通过 `selectEntryWithin` 复核全程含微偏与 2.2 m 物理传感器余量的安全倒车段，[AITurn.lua](scripts/ai/turns/AITurn.lua) 的 `tryPlanBlockedEntry`（含完整调试拒绝原因输出）联合 [CpFieldWorkCoverage.lua](scripts/ai/strategies/CpFieldWorkCoverage.lua) 的 `planBlockedStart`（兼容 `<= 5°` 出边航向差与 `<= 6° / <= 0.5 m` 的微弯地头出边，仍严拒真实弯角/连接段/分区边界）核验落位仍在同段出弯工作边内，批准按安全极限继续执行尖角转弯（不再因 0.3–1.5 m 小缺口作废整次尖角而向前硬跳 10–20 m 大绕路）；倒车到实际停稳后，`acceptBlockedEntry` 再次严格核对真静止、初始对齐（`0.20 m / 3.0°`）、当前姿态 `checkPose` 净空、`checkLowerPose` 落具工作面许可与后方阻挡仍存在（若障碍已消失则自动切回零缺口），待 [AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua) 的 `WAITING_FOR_LOWER` 最终确认液压与对齐后再经 `commitBlockedStart` 精准登记未耕条带（失败则计入 `unresolved` 与 `audit.uncertain`，绝不把未耕部分算作已完成）。空间充足时仍严格优先完整进场（`shortening = 0`）或零缺口覆盖缩短；若缺口超过合理小缺口上限或无法安全对齐，则交由受限局部重入快切至前方安全直道点。
- [TurnManeuver.lua](scripts/ai/turns/TurnManeuver.lua) 中 `HeadlandCornerTurnManeuver` 计算入角、后退、前进圆弧、拉直与倒回目标。出弯前拉直段经 `getPullAheadDistance(steeringLength, cornerAngleDeg, compact)` 按转角动态扩展长牵引农具拉直裕度（`> 60°` 尖角平滑增至最高 `2.5 × steeringLength + forwardBuffer`，令 10 m 级长牵引农具在第一把倒车前即可拉直进 `<= 3°` 以内、尽量一把倒车落具，避免多余“倒车→前进→再倒车”）；若前方空间紧窄被 `canFollow` 在 `'pull ahead'` 阶段拒绝，[AITurn.lua](scripts/ai/turns/AITurn.lua) 的 `CourseTurn:startTurn` 自动回退紧凑拉直（`2 × steeringLength + forwardBuffer`）不损失窄地转角能力。圆弧使用转向轴关系，倒车路径对牵引及带后置倒车节点的悬挂/铰接机组均测量真实 `reverseOffset`；`setEntryShortening` 按 `getSmartEntryTrackingTail()` 将纯跟踪倒车延伸段加长至 `max(reverseBuffer, 2 × shortLookahead + wpDistance + brakeMargin)`（典型 6.1–8.1 m），仅供 PPC 平稳推进至 `legs.finish`，实际刹停、扫掠预检与运动前瞻仍严格以 `legs.finish` / `remaining + brakeMargin` 为界绝不越界。同时解开 [AITurn.lua](scripts/ai/turns/AITurn.lua)（`turn`/`getDriveData`/`CourseTurn:endTurn`）与 [AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua)（`RECOVERY_BACKING`/`REVERSING_TO_REALIGN`）倒车段写死的 `4 km/h` 上限及被 `turnSpeed` 误封顶的问题：长距离倒车完整遵循用户设置的 `reverseSpeed`，接近停机位最后几米按舒适制动曲线（`sqrt(0.33^2 + 2.2 × remaining) − 0.33`，安全低于运动守卫边界制动线）平滑减速至 `1 km/h` 精准刹停。并修复 [FieldWorkerProximityController.lua](scripts/ai/FieldWorkerProximityController.lua) 的 `getMaxSpeed`：仅在车队限速真正生效（`slowDownFactor < 1 - 1e-6`）时才把 `< 1 km/h` 归零，无车队阻挡时原样保留调用方的精准低速爬行（如 `1.0 km/h`），消除倒车至 `remaining <= 0.50 m` 时必被归零停死的问题。
- [HeadlandTurnCheck.lua](scripts/ai/turns/HeadlandTurnCheck.lua) 在 `init(vehicle, stayOnField, driveStrategy)` 中绑定驾驶策略（由 `CourseTurn:startTurn` 传入）并经 `refreshLowerCheck`/`refreshSweep`/`checkLowerPose(pose)` 对接 `CpFieldArcController:makeLowerContactCheck`；`canFollow` 分段检查首退、前进弧、拉直、末退及环形前转。失败日志包含阶段和可取得的障碍类别、部件、节点和原因。`reverseClear` 在换向时按真实姿态重查。`readyAfterReverse` 仍要等待至少 `max(200 ms, 降具时长)` 并核对降具状态。预计缩短量不能扩大实际许可。
- 普通三点转向由 `AITurn.canMakeKTurn` 决定，地头尖角另有独立动作。`AIUtil.canReverse`、`canBackStraight` 和 `canBackAtHeadland` 分别处理通用、专用直线、地头能力。直挂、可控、具有效参考点的单个带轮农具才可能走特殊分支；`noReverse`、用户倒车设置、环形掉头和挂具链都会影响资格。不要为 2730 开放任意曲线倒车。
- 距目标很近时先复核当前停车姿态。仍不满足才尝试受控短距离前拉后倒回。`CpSmartTurnEntry.correction` 选择约 2.5–5 m 的拉直段，先验证两段空间。原转角失败才允许找附近替代点。只有正式接管后才能记入真实进度。

**末退受阻时的顺序。** `HeadlandCornerTurnManeuver` 保留拉直终点。`CourseTurn:tryAlternateExit` 对照末退所需缩短量、现场许可与预检值。仅在静态阻挡且具备有效测量时，考虑在出边再前拉 2.5–5 m 并重验刹停余量和整段末退。仍然不通时，符合条件的单车、完整、未编辑、非消耗型后挂作业可在同一出边复核相邻主点。换向时依据真实停车姿态重新检查。任何预测都不能越过作物、实体、田界和挂具姿态限制。转向侧空间不足时才使用其他重入方案。

<a id="recovery"></a>
## 6. 动态避障、收尾脱困和补耕

### 三层检查各自解决什么问题

| 层次 | 主要入口 | 确认与限制 |
|---|---|---|
| 生成前后 | `CpFieldRouteCheck`、`CpCoverageSurvey`、`CpCoverageFixes` | 预估轨迹、检测原始范围里可能遗漏的土地，优先保留有安全依据的候选。查询预算、折叠姿态和场景快照会限制结论 |
| 转角前 | `CpFieldArcController:update`、`CpHeadlandTurnCheck`、`CpFieldWorkRecovery:reviewFinish` | 依据当前机组和已生成路径，检查连续弯、抬具前剩余行程、拉直、倒车、出弯空间。车辆驶向行尾时就要检查 |
| 实际行驶 | [ProximityController.lua](scripts/ai/ProximityController.lua)、[CpFieldMotionGuard.lua](scripts/ai/util/CpFieldMotionGuard.lua)、`CpRigSweep` | 结合当前行驶方向、车速、前后传感器、机身和挂具几何、动态物体、制动距离判断减速停车。高速变化及未建模结构仍有误差 |

原版近距传感器按前进或后退方向切换，宽度主要由车身决定。长工具两翼和尾部会经过车头未经过的区域。新增的运动检查在既有传感器之上工作，不应通过放宽传感器或把作业宽度当成物理宽度解决。当前 `CpFieldMotionGuard:update` 前进/倒车基础余量分别 1.6/1.9 m：
- **地头智能倒车边界**：仅在 `smartEntry` 直退的纯 `boundary` 命中且未移动、未被更近传感器接管时，按 [CpFieldWorkRecovery.lua](scripts/ai/strategies/CpFieldWorkRecovery.lua) 传入的 `boundaryGuardMargin = 0.6 m` 独立核算 `sweepRoom` 并对直退边界做 6 步 `< 1 cm` 二分细化（消除 `0.6 m` 步长量化误差），同时以 `0.12 m` 释放滞回防止停稳归零瞬间与 `1 km/h` 爬行反复拉锯；
- **前向弯道侧翼耦合、单帧削峰与玩家行人快速恢复**：[CpFieldMotionGuard.lua](scripts/ai/util/CpFieldMotionGuard.lua) 取消每 2 秒无条件重建扫掠与边界守卫（仅在 `CpRigSweep.measure` 几何缓存引用或边界模式真实变化时更新）；在开阔前向无阻且前瞻距离超出近程刹停段 `nearHorizon + 1 m` 时，将远端前瞻分 2 帧续扫（`continueLookAhead`，近程刹停段仍在首帧同步严检）消除 36–81 ms 周期尖峰；对前向 `lookAhead` 临近（`< 3.5 m`）的静止/边界命中做 6 步 `< 1 cm` 二分细化避免粗步长虚扣净空；仅在已确认处于实际转弯状态（挂具偏角 `>= 5°` 或前瞻曲率 `>= 8°`）且车速 `<= 1.5 m/s`、仅农具侧翼静止命中（`part == 'tool'`、`not moving`、`not straight`）时，允许以 `<= 3.6 km/h` 谨慎爬行至 `0.9 m` 弯道工具余量（若向内转弯脱开障碍则平滑通行，若仍真阻挡则稳停在扫掠盒外 `>= 0.9 m` / 铁架外 `>= 1.1 m`）；直线高速作业、车头碰撞、移动障碍（`2.6/2.9 m`）与近距传感器通道始终维持完整严格余量毫不放宽。针对 `CpRigSweep` 识别的 `PLAYER` 玩家行人礼让，礼让期间维持 15 s 耐心等待但将 `movingUntil` 设为 `400 ms` 探针周期窗，玩家步出安全区后的首个清空探针立即解除 `movingUntil`/`lastHit`/`blockedSince` 迅速起步（交通车辆仍保留完整 `3,000 ms` 移动安全缓冲）。
普通预测距离限制在 6–20 m，临近工作点还会按实际终点缩短。可移动目标、静止实体和其他阻挡的等待窗口分别约 15 s、1.8 s、4 s。等待期间会复核目标是否消失。

### 防止行尾状态互相等待

`FINISHING_ROW` 过去一直要等所有工具过线升起，前方保护又可能要求立即停车。现在 [CpFieldWorkRecovery.lua](scripts/ai/strategies/CpFieldWorkRecovery.lua) 允许在完成行尾之前介入。

```text
发现接近限制 → 减速/等待 → 再次核对是否确实受阻
  可正常衔接 → 抬具并执行原转角
  持续受阻   → 保留原任务与作业端点 → 记录疑似遗漏 → 抬具并等待
             → 复核后方与两侧 → 仅在允许时直线退让
             → 从真实停止姿态重新构造当前转角或安全进场
             → 重新对齐、落具 → 恢复主作业 → 复核缺口
```

`AITurn` 按整段预检失败的阶段分流。入弯受阻可以停稳复核直退。末退遇固定作物、田界或固定实体时，优先核对出边动作，不能靠沿入弯方向多退一次消除同一处固定阻挡。`onCornerApproachBlocked` 还会在寻路起点附近失败时复核前方扫掠，不能只看 `maxDistance`。已在切点之后或停车时障碍刚好消失，都不消耗实际直退次数。缺失监控数据或交通未清空时不能批准换向。

- `interruptTurn`、`interruptMain` 区分行尾受阻和普通路径中断。`RECOVERY_HOLD` 与 `RECOVERY_BACKING` 负责状态过渡；遇到原角受阻，`backAway` 等停稳后核实倒车能力、后方和侧翼、挂具夹角与田界。退距依据转弯半径、切点、过冲和制动余量计算，不能越过切点。每个原转角只尝试一次独立直退，改选附近入口也不重置。动态接触按 3 s 间隔最多等待 5 轮。退后重新测量停车姿态并检查完整转弯或前进重入。无可行路径时保留进度并报告未完成或不安全。[AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua) 发起局部重入寻路时向 [PathfinderContext.lua](scripts/pathfinder/PathfinderContext.lua) 注入 `boundaryGuard`、按局部距离动态收紧的 `maxIterations`（`2,500–8,000`，不再使用 40,000 全图上限）、`yieldMs(5)`（5 ms/帧让帧）与 `maxTimeMs(2500)`（2.5 s 总限时；`planMakeup` 使用 `4,000–15,000` / `6 ms` / `4 s`；跨段转场 `startPathfindingToNextWaypoint` 与 `startConnectingPath` 同样经 `boundTransferContext` 施加 `3,500–18,000` / `5 ms` / `3 s` 上限并在失败后经 `rejoinTransferTarget` -> `recovery:rejoinAt` 建立 `rejoin` 状态，使目标点无净进场线时可沿直道自动 `shiftEntry` 顺延而不退工）；前向转角重入若第 1 次因 `avoidFruit` 寻路失败，缓存 `corner.ignoreFruit = true` 且第 2 次切换 `ignoreFruit = true` 时保持满额拉直备车距离 `firstOffset`（不再误砍 `lead / 2` 拉直段，仅在第 1 次已忽略作物仍失败时再微调备车位），超时或无解后在数秒内立即切至下一安全顺延直道或明示停机，绝不卡死发呆。[PathfinderConstraints.lua](scripts/pathfinder/PathfinderConstraints.lua) 在 `HybridAStar` 节点代价评估中使用轻量 `checkPoseCoarse`（叠加 `>= 500` 惩罚，免除每节点密集多盒栅格采样）并在 `ignoreFruit(true)` 时跳过 `hasFruit`，`ensureHelperNode` 同步检查 `entityExists` 防辅助节点失效重建，而在解析解与最终路径验证中采用“粗筛快拒 + 精确 `checkPose`”严格拦截越界/穿岛 Dubins 捷径（含 `'outside'` 模式下高 `offFieldPenalty >= 50` 场景）；[State3D.lua](scripts/pathfinder/State3D.lua) 与 `PathfinderConstraints` 保护 `hitchLength <= 0.01` 不除零生 `NaN`；[PathfinderUtil.lua](scripts/pathfinder/PathfinderUtil.lua)、[HybridAStarWithAStarInTheMiddle.lua](scripts/pathfinder/HybridAStarWithAStarInTheMiddle.lua) 与 [HybridAStar.lua](scripts/pathfinder/HybridAStar.lua) 透传并跨阶段共享 `yieldMs`/`budget.maxTimeMs`、对齐目标挂车朝向并将 `PenaltyCache` 拆分为 2D 静态代价与朝向边界代价。`nearestEntry`、`scoreCornerEntry`、[CpCornerApproach.lua](scripts/ai/turns/CpCornerApproach.lua)（长牵引大角度转弯在 `requiredRun` 中预留 `<= 3 m` 离散化拉直余量，避免候选停在 `3.1°` 刀锋上反复拒收）与 [AIDriveStrategyCourse.lua](scripts/ai/strategies/AIDriveStrategyCourse.lua)（`limitWorkStartApproach`）同帧评估多个候选点时共享同一份 `CpRigSweep` 与 `CpFieldBoundaryGuard`，根治单帧 386 ms 定格。`PathfinderController:cancel` 取消旧协程和监听，见 [PathfinderController.lua](scripts/ai/PathfinderController.lua)。不能在回调返回后继续用旧目标驱动车辆。
- `downstream(ix)` 优先在原直段（偏角 `<= 18°`）寻找重入点；若障碍位于连续圆弧地头弯内（偏角 `> 18°`），允许在受限范围（`<= 96` 点、累计转角 `<= 150°` 杜绝发卡/S 弯跳多角、总长 `<= 90 m`）内沿连续工作边跨越受阻弯段，落到出弯后具备足够前后直行段的平稳直道重入继续作业，仍严禁跨越换行转弯（`isTurnStartAtIx`/`isHeadlandTurnAtIx`）、连接段、地头换圈、岛屿边界切换或按需作业片段边界。配套修复 [CpFieldWorkCoverage.lua](scripts/ai/strategies/CpFieldWorkCoverage.lua) 的 `tailStart()`（改按工作面质心与综合质心测距并全程择优，消除 135°–145° 急弯误匹配出弯边）与 `interrupt()`（`unresolved()` 同步标 `audit.uncertain = true`，遇多弦弯段超出 `maxGaps = 16` 时继续向审计登记剩余弦段，绝不静默丢弃未耕弯段）。
- `nearestEntry` 在同一工作段内选择可到达的候选。受保护的原角最多检查后续 36 个主点，依据机组尺寸和半径确定距离，上限 55 m，距原落具线的纵向距离不超过 60 m。最多改选 4 次，不跨换行、地头换圈、岛屿绕行、转角、连接或任务遮罩。普通非转角恢复沿用原来的 12–28 m 邻域和既有策略。
- [CpCornerApproach.lua](scripts/ai/turns/CpCornerApproach.lua) 只用于受阻地头的前向重入。按实时挂点、牵引轴距、偏移和各机具标记还原机组。沿候选路径推进 `CpRigSweep`，只计算到实际落具线的直道，并复核最先过线的翼端。与 `WorkStartHandler` 共用 3° 和 0.2 m 的姿态要求，同时遵守 0.2 m 纵向过线限制。贴线时优先直拉，略有偏差时尝试受转弯半径约束的前向曲线。前方位置不足以对齐时再选合适主点，避免反复追逐身后的备车点。第一次普通进场、葡萄园、补作和其他专用策略不采用此分支。
- 成功寻得路线后还要复核实际前进方向、累计转角、路长、净位移、目标相对方向与失败历史。没有实际收益的近整圈会被拒绝。确有岛屿或建筑物阻挡短路线时，保留通过全程扫掠、落具检查和距离限制的绕行。日志会列出原角、候选点、转角累计值、实际拉直距离及预计工具误差。执行时继续使用动态监控与整机落具复核。
- `reserveApproach` 按原转角共享上限。寻路 6 次，采用寻路路线 2 次，前拉对齐 2 次，出边延长、局部纠偏及独立直退各 1 次。恢复指令的累计距离限制为 `max(40 m, 2πR + 2 × 最大标记纵向距离 + W)`。换点和重建转角均不重置，预算耗尽时停止并保留未完成状态。常规转弯不消耗恢复预算。
- `workStartTimedOut` 以实际路径及已通过点判断是否有进展。倒车无进度窗口 20 s，其他受控阶段一般 60 s，冻结和主动等待另行处理。局部调整计时与补耕预算相互独立。提前停止应保留可复核范围及准确的阻断原因。
- `Work withheld ... (unverified)` 表示证据不足，`(denied)` 表示明确拒绝。不能把二者都转为重新对齐。用户提示和中止原因可从 [AIMessages.lua](scripts/ai/AIMessages.lua) 的注册及翻译反查。

### 轨迹如何变成待补区域

`stageCornerEntry` 保存原入口，`commitEntry` 等到 `WAITING_FOR_LOWER` 确认实际对齐、液压就绪后，才按主路线登记略过的区段交回复核。等待期间先收到的路点或末点回调暂存，姿态漂移时丢弃。重试仍沿用原角预算和仅前进限制。中途取消时，续作点取已确认位置、原入口及更早缺口的保守值。显示用覆盖重测不重写补线提示、原始遮罩或存档记录。

[CpFieldWorkCoverage.lua](scripts/ai/strategies/CpFieldWorkCoverage.lua) 维护单次任务的局部覆盖记录。沿原工作线投影有效工作面，区分已经观测到的连续覆盖、下一段预计接管的部分、仍然未知的目标。它不承担全田扫描。默认历史容量 256 帧、位置采样间距约 0.2 m；区段纵向网格约 0.4 m，横向约 0.5 m，实际列数受限。采样是离散的，不等于逐像素证明每一寸土都处理过。

`interrupt` 把已中断的工作段映射回原任务。`recordStrip` 避免为相同土地不断追加预算。再次经过时更新已覆盖样点；进入补作前先查邻接作业是否已接管。`nextPass` 产生候选，`planMakeup`、`resumeMakeup` 与 `checkMakeup` 处理进入、退出和复核。典型上限是 16 个待补区段、每段 60 m、每段 2 次尝试。反方向重入还要核对机具对称性、偏移和犁具换侧。未能重建或无法安全进入的片段要保留明确的未解决状态。

**例子。** 主路点 20 的收尾阶段被打断，地头的实际结束线可能投影到点 21。用于退让的 8 个临时点、用于掉头的第 63 个点，都不能用于计算“第 63 个主点之前已经完成”。确认原路线恢复点、保存范围和补作任务时使用主路线索引，并保留真实工作面和接管区域的空间信息。

<a id="demand"></a>
## 7. 按需作业、真实田况和覆盖预览

### 7.1 作业范围与起始方式是两件事

用户提出的典型场景是只有三片杂草时，工人是否还要开着除草机走完整块田。原版先画全田工作线。现在生成时可以保留原线、根据田况筛选，或只复核上次已尝试但未达标的部分。**在哪儿工作**由作业范围决定，**从哪里恢复**由启动方式决定。

| 作业范围 | 目标来源 | 不能做的事 |
|---|---|---|
| 全田作业 | 默认沿完整的已分配路线作业。自动生成整田和玩家编辑过的局部路线仍有不同边界 | 不能因为名称叫“全田”，就把几行自定义路线扩大成整块地 |
| 智能按需作业 | 以授权范围内的有效工作线为基础，分批读取田况，选择当前农具能处理的片段 | 未知、未授权、无材料、不可处理都不能直接当成需要作业 |
| 仅补作业 | 优先使用与原任务绑定的记录，或同周期、同田块和机具签名的历史，复核已经尝试过的区域 | 新长出来的草、其他作业周期、从未开始的半块田不能直接算成上次漏耕 |

**真正改变地面的判据。** [CpFieldDemand.lua](scripts/field/CpFieldDemand.lua) 解析农具、作业类型、物料与分区。`sample` 读取当前点的地面、作物及作业通道，输出状态、原因，条件足够时还有作业前标识 `token`。`needed` 代表有需求，`done` 已处理，`none` 当前不需要，`outside` 超出边界，`blocked` 明确限制，`unknown` 缺少可靠依据。有需求也要通过授权和运动安全检查；有些读数足以判断普通犁地，却不足以给跨日自动补作业授权。

| 作业 | 主要判断 | 有意保留的差异 |
|---|---|---|
| 机械除草 / 除草剂 | 杂草层、阶段、机具可作用的替换规则；另支持喷雾除草剂（`herbicide`）及 `justWorked` 确认 | 机具无法处理的草不能靠多走几遍解决。机械除草与喷洒除草剂分别按各自规则与消耗约束处理 |
| 犁地 / 深松 | 已犁地表 `PLOWED`、原生作业权限及任务范围；支持深松机（`subsoiler`），需要周期犁地可作为原因 | 用户允许在合规目标范围按原生规则翻耕。后续续作仍需匹配作业前状态 |
| 普通耕耘 / 动力耙 | 可作业地面、浅/深模式、当前作物条件；支持动力耙（`powerHarrow`）及非消耗重复补作 | 不照搬犁地对现有作物的规则 |
| 施肥、撒石灰 | 喷洒物料、当前地面通道、可用阶段、游戏设置；`mode=` 已移入 `machineParts` 以支持同类异机续作 | 不因同一位置仍有下一阶段需求就自动重复消耗。精准农业下不可靠的喷洒组合受限 |
| 播种、补种 | 作物品种、种子、季节、可播地表（直播机 `useDirectPlanting` 识别茬地）、是否已有作物、合同目标 | 已有目标种植物要跳过，其他作物需保护。精准农业下的播种条件有限制 |
| 碾压、捡石 | 播种及碾压状态（补齐 `rollerLevel == 0` 校验顺序）、石块层和机具允许范围、容量及非消耗重复补作 | 工作区是否在倒车时生效由工具和可验证的现场状态决定 |
| 可变幅宽 / 折叠分区 | 支持折叠状态和分离式活跃分区区间（`0.06 m` 翼缝合并）及 36–48.5 m 宽喷杆动态探测预算 | 折叠预览不得冒充展开作业覆盖，不能伪造未激活分区的完成记录 |

有目标读取代码不等于任意机具都开放自动按需。`CpDemandSession.prepare` 对联机、多车、窄地双边路线、联合收割机、收割类读取等有限制。特殊组合、缺接口或不兼容的作业应明确告知，不能静默切换成全田模式。常规路线的兼容性回退不能当成启用这些模式的依据。

### 7.2 生成、执行与复核如何衔接

1. [CpDemandSession.lua](scripts/field/CpDemandSession.lua) 管理每次请求的所属对象、车辆与设备身份、田界、旧路线、原始任务、取消和结果交接。`prepare` 不再提前将已有会话标为无效（取消安全），前台菜单可抢占陈旧后台 HUD 会话，`sameWorkLines` 放宽至 `0.02 m` 以兼容 XML 重载精度，`WORK_SCOPE_MAKEUP` 记录 `parentCourse`。多帧扫描期间按每 16 帧节流一次 `reader:isCurrent()` 并在完成帧强制复核（保留 `withoutPreview` 与 `changed` 回退）。[CpAIFieldWorker.lua](scripts/specializations/CpAIFieldWorker.lua) 清理车辆对应的会话。请求失效后不得把异步结果装到另一辆车或另一块地上。
2. [CpDemandPlanner.lua](scripts/courseGenerator/CpDemandPlanner.lua) 在原工作段上按幅宽和启用分区采样，剔除转场边，按连续目标组合片段，计算重新进场和转场代价。保留命名/编辑路线的授权和顺序。局部任务不会因范围扩大更省路就获得其他土地的作业许可。阶段内的 `step(budget)` 要可中断，不能在一次渲染回调里全扫。
3. [CpDemandWork.lua](scripts/field/CpDemandWork.lua) 负责任务运行、检查进入条件、抬具转场、处理中断、检查当前工具或田况是否变化，以及最终复核；物料补给等待（`waitingForRefillingActive`）期间对 `'material'` 状态豁免，不误中止也不污染 `audit.invalid`，并按具体 `abortReason` 映射准确的 `AIMessage`。`DEMAND_ADVANCE` 是抬具前进，`DEMAND_CHECK` 是等待复核，经过二者都不能自动产生产量或覆盖凭证。
4. [CpDemandGuard.lua](scripts/field/CpDemandGuard.lua) 以实际工作面检查片段、原任务标识和可处理范围，限制误播、误施与重复消耗；修复 `stonePicker`/`weeder`/`herbicide` 的后探针 `justWorked` 判定，支持 5 类非消耗型作业独立重复补作，并为 36–48.5 m 超宽喷杆/撒肥机动态缩放 `footprintLimit`（`160..640`）、`probeLimit`（`320..2048`）与 `lead`（`<= 24`）。执行独立补作段时，`sampleIndependent` 区分严格目标点（`allowsWork`）与接触扫掠（`gap:allowsContact`，支持限田农具非田 `inert` 外摆及 `edgeCell` 邻接预约令牌校验），普通接触采样同样按限田条件升级 `inert`；在授权范围内通过一条普通路线不意味着能在任意补作段开启工具。
5. [CpDemandAudit.lua](scripts/field/CpDemandAudit.lua) 对已尝试范围和待复核目标读回田况，`observeProgress` 按 `math.min(0, s.frontMarkerDistance or 0)` 校准前沿位置，`nextFull`、`nextFiltered`、`registerGap`、`stepReview` 对应进度、常规线路、筛选片段、显式缺口、复查。完成依据要能区分“本机经过但未生效”和“玩家或其他车辆已经处理”。

### 7.3 独立的全范围复核为何不可少

只沿规划路线向两边各量半幅，会天然忽略圆角外侧那块从未进入规划带的土地。[CpCoverageSurvey.lua](scripts/field/CpCoverageSurvey.lua) 在符合条件时先从原始任务建立网格，再把预测作业面投影到这些目标上。独立扫描用于自动生成、未编辑的完整田块任务。命名或编辑过的局部工作线、补作、续作要按对应原始记录与遮罩收窄，避免把未委托的地块也算作缺口。

- `lattice` 按田界包围盒和机具宽度选步长，预览以 32,000 格为目标（典型 0.8–1.6 m），超大田按上限 160,000 格加粗。边缘薄条和比格距更小的区域可能被漏采。`survey` 以双计数器（单帧最多 1,200 有效读数或 12,000 轮廓外快跳）记录权限、需求与不可读数据，并区分真实硬阻断（`hardBlocked`：岛屿/障碍/禁耕作物/无权）与非田 `excluded:outside`；`project` 采用共享连续扫掠面涂布（含 `k=0` 初始姿态及 `isProjectedWorkEdge` 地头过渡投影），以 1,800 成本步进估计覆盖并单独标记 `bendUncertain`，收紧直道障碍复核步距（`1.5 m`/`0.85 m`）且仅对投影后剩余的漏作格执行 `cellObstacle` 障碍复核。`review` 和 `resumeOnly` 处理后续复核与只剩独立缺口的情况。
- [CpCoverageFixes.lua](scripts/field/CpCoverageFixes.lua) 对候选缺口分组，尝试新的短作业线；`phases.inspect` 同步改用连续扫掠面栅格化，拒绝折叠态预览启动，隔离各簇 `groupBlocked`/`groupUnknown` 状态并以真实米制步长量测 `verge`。对 5 类非消耗型作业（`plow`/`cultivator`/`roller`/`stonePicker`/`weeder`）开启 `repeatable`，并在 `ground()` 中借助 `nearSelected()` 放行已耕邻格接缝处的亚格边界残条。严格区分目标格校验（`allowed` / `allowsWork`）与宽农具扫掠非目标接触校验（`contactAllowed` / `allowsContact`，尊重限田 `inert` 并继续拦截 `hardBlocked` 与正边距）。单帧 `step` 内按多步批处理推进（每次 `<64` 姿态且 `<1,500` 读数，每 16 帧节流一次 `isCurrent()`），现有上限包括 16 条候选补线、60 m 长度参数、48 次总尝试（单簇上限 8 次）、48,000 次读取和 2,400 个姿态预算。
- 折叠期间未取得可信展开几何时，全田任务保留原始需求并提示展开复核。`CpArcWorkCheck` 在同车同机组、相同分区和幅宽下可以使用此前展开时测得的几何作参考，图例明确注明来源。折叠姿态不能直接产生已覆盖证据或补线。真实几何缺失、田界无效和读取失败仍然提示不可用。
- 展开、换具、变幅或分区变化后，打开覆盖图可分帧重测适用的单车全田路线。刷新通过 `CpDemandSession.previewReader` 获取新数据，无权重写原任务或续作记录。临时无法读取时隐藏旧颜色，重新打开可再试。已编辑、按需和补作路线不会扩大到整田，需重新生成相应预览。开工后现场复核独立于地图开关。
- `estimated`、`partial`、`empty`、`blocked`、`unavailable` 区分预计覆盖、部分可判断、无需求、受阻和不可用。只在确实读到无需求时报告空任务。预算不足时保留原始目标和不确定性。
- [CpCourseGeneratorFrame.lua](scripts/gui/pages/CpCourseGeneratorFrame.lua) 的 `updateCoverageMap`、`clearCoverageMap` 管理显示开关、车辆切换和离开界面，并在同步生成失败时保持留在设置页；路线成功生成后的常规预演/复核提示（`CP_coverage_partial`/`CP_coverage_folded`/`CP_coverage_reference`/`CP_route_review` 等）统一改走底部 `addStatusMessage` 状态栏静默展示，仅在生成失败或全田硬阻断（`CP_coverage_cropProtected`/`CP_fieldwork_noAccess`/`CP_demand_blocked`）时弹出模态框。[CoursePlot.lua](scripts/gui/plots/CoursePlot.lua)（2D 地图、HUD 小地图与覆盖图）与 [CourseDisplay.lua](scripts/gui/CourseDisplay.lua)（3D 地面路线，课程编辑器仍显示原未偏移中心）直接按 `cpPreviewOffset`（运行期切至 `course.workCurve`）绘制圆角晚入弯大弯轨迹，底层 `Waypoint.x/z` 始终保持未偏移工作中心绝不双重叠加。[CpCoverageMap.lua](scripts/gui/CpCoverageMap.lua) 分批构建显示数据（并在绘制 `self.reason` 脚注后恢复默认文字颜色），绘制时按地图视口裁剪。绿色预计覆盖，黄色预计重复，红色预计漏作，深灰受阻或排除，紫色未知，深红没有安全补作路线，蓝色为路径及补线。图例表示采样格数，不能直接当成面积或作业验收结果。
- `CpFieldRouteCheck:review` 选择风险最高的代表点。`CourseGeneratorInterface.takeAdvisory` 只对当前车辆最终采用的同一条路线消费一次提示。受限与待核实信息进入生成界面，预测扫掠涉及固定实体或岛屿时保留警告。取消、过期或裁剪后的其他路线不沿用原编号。运行时仍按实际地形和车辆复查。

<a id="resume"></a>
## 8. 智能断点续作与旧存档

原版可在 `vehicles.xml` 记住 `rememberedWpIx`、`assignedCoursesID`，由存档内的 `CpAssignedCourses.xml` 保存车辆分配路线。它只能帮助找回路线和位置，无法可靠区分“曾经驶过但没耕上”和“有意没有开始”。本分支保留这些能力，新增原任务记录和重新验证。**读档本身不启动无人车辆。** 玩家在起始方式中选择智能续作，启动后才复核。

### 持久化边界

| 层次 | 保存与责任 |
|---|---|
| 车辆与路线 | [AssignedCoursesManager.lua](scripts/courseManager/AssignedCoursesManager.lua) 将 `.Resume` 与对应车辆分配路线一起保存。[CpCourseManager.lua](scripts/specializations/CpCourseManager.lua) 保存 `resumeKey` 并校验所属关系。`setResumeCourse` 可显示临时剩余任务，不能覆盖原始记录的身份 |
| 原始目标 | [CpResumeRecord.lua](scripts/field/CpResumeRecord.lua) 保存原工作线、地图、车辆与农场身份、田块、坐标、日/期/年、目标、机组签名、范围、进度、岛、缺口及覆盖信息；读写与比较 `coverage.margin` 时通过 `cleanMargin`（`< 1e-4 → 0`）自动自愈旧存档浮点残差。`save` 对尚在作业的记录先 `observeProgress` 和 `sync`，不必等停机回调 |
| 存储格式 | [CpResumeStore.lua](scripts/field/CpResumeStore.lua) 另存精确几何，避免普通路线 XML 四舍五入或还原长直线时改变索引。当前格式 v1，分段 2,048，含版本、长度、Adler-32 和数据片段。校验用于发现损坏，不能代替身份和权限检查 |
| 复核与接管 | [CpResumeReview.lua](scripts/field/CpResumeReview.lua) 把当前地面重新映射回原范围、目标点、断点和未解决片段。[CpAITaskSmartResume.lua](scripts/ai/tasks/CpAITaskSmartResume.lua) 在服务端启动复核、停车、取消并检查任务交接。`CpDemandSession.stepResume` 负责跨帧推进 |

### 一个具体例子

假设退出前主路线完成约 60%，前半段有两处因避障中断。重进后继续时，不能只从 60% 的索引往下走，也不能对整田重新释放农具。

| 原记录和现在的状态 | 续作动作 |
|---|---|
| 原范围内，已达标或不再需要 | 退出候选，哪怕实际完成者是另一台车 |
| 已尝试、原目标一致，复核仍有需求 | 纳入漏作候选，核验安全后补作 |
| 未尝试，属于原任务且仍有需求 | 正常续作；“仅补作业”不能自动接管未开始的后半块 |
| 原范围之外、排除区、权限改变或目标已变 | 不擅自执行。拒绝、保留待确认或提示不兼容 |
| 机具宽度改变但任务兼容 | 生成新候选线，再用原始范围及当前田界双重限制。未经筛选的完整新路线不能直接装车 |
| 临时路径中存档 | 使用原任务进度与未完成点。转弯、倒车、转场、补作的临时路径点不推进主路线完成度 |

`CpResumeRecord:compatible` 先匹配地图、车辆、农场、目标和田块（统一机具宽幅容差 `0.1 m`）。支持同日同周期或跨日相邻一日（含年末 Period 12 跨至次年 Period 1 的年界滚动）；`interrupt()` 传入 `sector ~= nil` 标识弯段并由 `confirm()` 通过 `edgeForIndex` 精确定位；[CpResumeReview.lua](scripts/field/CpResumeReview.lua) 对同日未尝试的 `'outside'`/`'blocked'` 格标为排除（`code = 1`）而不污染 `unresolved`；[CpAITaskFieldWork.lua](scripts/ai/tasks/CpAITaskFieldWork.lua) 在 `WAITING_FOR_WEATHER`/`WAITING_FOR_UNLOAD` 状态豁免 `resumeIdleMs` 空闲超时。`CpFieldDemand:canResumeTarget` 还要求标识相等；跨日仅接受可比较的 `F.` 类型，并排除除草、施肥、收割。合同、状态不可靠或新一轮作业不能仅靠相同位置续作。取消或无法确认时应保留原任务。旧存档没有该记录时保留原来三种启动方式，无法推导历史漏作清单。

**边界值便查。** 存储上限为 16 MiB 编码包、8 MiB 数据、24,000 路点、32,768 顶点和 1,024 岛。记录侧另有 500,000 个作业采样单元、4,096 类状态标识、32,768 个探测点等限制。检测、准备、行驶和最终复核分别有自己的预算或超时。改变编码、采样顺序或压缩方式时要考虑老存档索引、校验和回退策略。

<a id="settings"></a>
## 9. 设置、兼容性与修改入口

以下默认值指新配置。读旧存档、换挂、读取车辆专用设置后，在用户界面看到的值可能不同。首要原则是读取生效值，不能把某个隐藏选项的旧值当成当前决策。

| 用户看到的设置 | 标识与默认 | 已实现的语义 |
|---|---|---|
| 转弯半径计算方式 | `autoTurningRadius=true` | 自动取机组需求，手动 `turningRadius` 为 5–30 m 的整数列表。自动值有小数时保留计算精度，提示用保守的显示值 |
| 地头圈数计算方式 | `autoHeadlandCount=true` | 自动先估机组、后校验田地。手动 `numberOfHeadlands` 为 0–40。无地头时不显示地头转角设置 |
| 地头转角模式 | `headlandCornerMode=1` | 1 自动优化、2 手动设置、3 优先尖角。1 和 3 不受旧圆角圈数限制；2 从外向内保留 `headlandsWithRoundCorners` 圈，剩余圈按 `sharpenCorners` 处理 |
| 转角方向 | `headlandClockwise=false` | 新配置默认逆时针（`false`），与 [FieldworkContext.lua](scripts/courseGenerator/FieldworkContext.lua) 及 [CpHeadlandPlanner.lua](scripts/ai/util/CpHeadlandPlanner.lua) 回退一致；旧存档已显式保存顺时针（`true`）时自动沿用 |
| 转弯边界 | `turnOnField` 新配置为智能 | `3 smart`、`2 strict`、`1 outside`。保留旧布尔接口。智能在不理解新策略的控制器中按田内处理 |
| 升起农具、降低农具 | `raiseImplementLate`、`lowerImplementEarly` 新配置均为 0 | 各自独立，0 智能、1 提前、2 晚些。保留旧存档和手动控制的不同极性 |
| 允许反向路线 | `allowReversePathfinding=true` | 表示可考虑倒车。实际取决于挂具、转向轴、机具能力和驾驶策略 |
| 允许路线查找避行 | `allowPathfinderTurns=false` | 影响适用的换行转弯。并不统一接管地头以及所有转场 |
| 田埂环形掉头 | `loopTurnsOnHeadland=false` | 可用前进环形方案替代专用倒车角，仍需空间检查 |
| 作业范围 | `workScope=1` | 1 全田作业、2 智能按需作业、3 仅补作业 |
| 选择起始点 | `startAt=2` | 1 最近的位置、2 起始位置、3 上次作业位置、4 智能续作。保留原快捷入口的用途 |

**设置文件及迁移约束**

- [CourseGeneratorSettingsSetup.xml](config/CourseGeneratorSettingsSetup.xml) 定义生成器选项（补全 `fieldMargin unit="2"` 并将 `headlandsWithRoundCorners` 上限与地头圈数对齐为 `40`）；[AIParameterSettingList.lua](scripts/ai/parameters/AIParameterSettingList.lua) 的 `generateValues` 对写入 `values` 的浮点序列按 `precision` 取整并消除 `-0`，`setFloatValue` 中点判别加 `1e-9` 上容差消除如 `0.35` 的 IEEE-754 边界裂缝，同时修正 `vehicleConfiguration`/`defaultBool` 的 `~= nil` 判断并透传 `resetToLoadedValue` 的 `noEventSend`。`migrateHeadlandSettings` 检查旧 XML 是否真的有新字段。有旧圈数但无自动字段时保留手动圈数；有旧圆角或尖角设置但没有模式时保留手动策略。多车路线不以单一牵引车能力替整组决定倒车，使用原有手动地头控制。窄地双边布局使用专用连接逻辑，隐藏不适用的选项。
- [VehicleSettingsSetup.xml](config/VehicleSettingsSetup.xml)（修正 `areCourseSettingsVisible` 拼写）和 [CpVehicleSettings.lua](scripts/specializations/CpVehicleSettings.lua) 管理车辆驾驶、边界与升降。[AIParameterFieldBoundaryMode.lua](scripts/ai/parameters/AIParameterFieldBoundaryMode.lua) 继续写旧 `currentValue`，另写 `boundaryMode`，使旧布尔读取器对智能模式按限制田内理解。代码需三态时使用 `getTurnBoundaryMode`。
- [AIParameterImplementTiming.lua](scripts/ai/parameters/AIParameterImplementTiming.lua) 的 `getMode` 与兼容用的 `getValue` 有意不同，新增 `isAlmostEqualTo` 按三态模式比较并提供静默 `resetToLoadedValue`。旧 `raiseImplementLate=true` 代表晚抬，旧 `lowerImplementEarly=true` 代表早放。新智能值在 XML 记为 `smart`，旧手动值沿用布尔表示。网络流用原位置的整数编码区分布尔和智能，不能把 UI 顺序直接当协议。[VehicleConfigurations.lua](scripts/config/VehicleConfigurations.lua) 保留任意显式 `false`（`configValue ~= nil`）、合并用户覆盖项并在 Mod 专属表缺失时回退通用配置表。[AIMessages.lua](scripts/ai/AIMessages.lua) 为 `AIMessageCpResume` 与 `AIMessageCpBoundaryUnsafe` 补齐联机 `reasonKey` 读写流。
- [FieldWorkJobParameterSetup.xml](config/jobParameters/FieldWorkJobParameterSetup.xml) 定义启动参数。新增选项放在原有整数后。`CpAIJobFieldWork` 同步任务索引、起始点和续作可用性（`onPreStart` 先清空 `smartResumeActive`、`isResumeFieldFixed` 校验 `course.cpResume`、`onStartingPointChanged` 防护 `record.meta`、`applyCurrentState` 触发同步、葡萄园路线复用 `getEffectiveTurningRadius`）。新字段涉及克隆、加载、保存、设置控件、事件和读写流时应逐项核对。单机功能有流字段不等于混版联机兼容。
- 文字使用 [MasterTranslations.xml](config/MasterTranslations.xml) 和 [translation_cs.xml](translations/translation_cs.xml)、[translation_ct.xml](translations/translation_ct.xml)、[translation_en.xml](translations/translation_en.xml)、[translation_de.xml](translations/translation_de.xml)。本仓库 `cs` 是简体中文，`ct` 是繁体中文。已补齐简繁中文 `CP_editor_course_title` 的 `%s` 占位符并清零 `translation_cs.xml` 残留英文、`TODO` 及按键/范围误译（688/688 键位与占位符全量对齐）。地图预览控件及选项动态刷新从 [CpCourseGeneratorFrame.lua](scripts/gui/pages/CpCourseGeneratorFrame.lua) 进入。

### 常见需求应该改哪层

| 需求 | 优先阅读 | 需要同时保护的行为 |
|---|---|---|
| 支持一种新的机具 | `WorkWidthUtil` → `CpActiveWorkAreas` → `CpFieldDemand` → `CpDemandGuard` | 挂具几何、分区、物料和原生权限分别有证据，无法确认时不伪造全幅和完成记录 |
| 改进进场或倒车 | `WorkStartHandler` → `AITurn` → `CpSmartTurnEntry` → `HeadlandTurnCheck` | 计划停车点、实时距离、制动、倒车参考点和真正工作起始线使用同一基准 |
| 改进外角漏作 | `Headland` → `CpFieldRouteCheck` → `CpArcWorkCheck` → `CpFieldArcController` | 独立外缘目标、实时侧偏、真实扫掠、授权范围及事后复核需要一致 |
| 改变边界判定 | `FieldBoundaryDetector` → `CpFieldBoundaryGuard` → `CpRigSweep` → `CpFieldMotionGuard` | 区分机身通行和农具作业；核对生成、落具、移动、急停与恢复路径 |
| 细化按需与补作 | `CpDemandPlanner` → `CpDemandWork` → `CpDemandAudit` → `CpCoverageSurvey` | 不能凭未测量的路线注销目标；补作前后核验，避免重复施用或把后来种下的作物当旧任务 |
| 改变断点格式或复查规则 | `CpResumeStore` → `CpResumeRecord` → `CpResumeReview` → `CpDemandSession` | 旧数据校验、任务签名、可撤销的临时路线、重载后重新读田况、取消时不丢断点 |

<a id="delivery"></a>
## 10. 如何对照包、代码和验证记录

用下表从一份本地 ZIP 找到功能阶段。同一功能在后续阶段可能重写，以本篇对应功能章节的现行行为为准。文件数量描述的是本机留存的压缩包，与 Git 修改文件数无关。指纹仅用于辨认构建，不能由相同版本号推断内容相同。

| 识别前缀 | 包内文件数 | 本地定位 | 在迭代中的位置 |
|---|---:|---|---|
| `9F523493` | — | 官方 8.2.0.0，Git `45d7ad6c` | 用作基线，官方 ZIP 的打包范围与本分支不同 |
| `9BBE491E` | 359 | `out/c03ceb8f/` | 自动半径、严格对齐、近距离纠偏和牵引转角 |
| `8F98DEB3` | 362 | `out/f6e8c9f6/` | 逐弯选择、地头圈数和倒车路径预判 |
| `BD2F5FFA` | 370 | `out/bd2f5ffa/` | 运动预测、主动升降、受阻恢复与工作带记录 |
| `54650374` | 376 | `out/54650374/` | 按需工作段、田况与复查 |
| `AD01212C` | 380 | `out/AD01212C/` | 断点数据、智能续作和近目标恢复 |
| `5FD0C49F` | 380 | `out/5FD0C49F/` | 单侧接管规则。首角成功进场、第二外角仍漏作的对照包 |
| `045F47FE` | 387 | `out/045F47FE/` | 引入更完整的边界、弯道和全范围预览。存在工作面识别、全田受阻与起步回退 |
| `F1D69170` | 387 | `out/F1D69170/` | 系统重构后的历史基准包，41 号田日志见第 2 节（首点落具前 `outside` 拒绝、外角补线 0 条） |
| `C935C031` | 387 | `out/C935C031/` | 41 号田实测恢复首点落具与第 2–4 圈尖角；暴露首圈路缘阻断、点 19 抬犁跳弯致点 34 重入失败及 36.7 s 生成耗时 |
| `C8A3C3CC` | 387 | `out/C8A3C3CC/` | 重构 `smart` 路缘与同田弦高、移除 `raised local transfer` + 转角净空预检/缩短切线、放开重入前移与 20× 覆盖预览/补线提速 |
| `28CA920A` | 387 | `out/28CA920A/` | 上一轮全仓重构与 600 场景离线回归，13:45–13:47 首角失败的实机对照包 |
| `AAF80E04` | 387 | `out/AAF80E04/` | 折叠预览、提示归属、凸角规划、接管与直退修复，14:48–14:50 实测末退受阻后重复绕行 |
| `527E2F74` | 388 | `out/527E2F74/` | 分段处理末退阻挡，按机组姿态复核重入；15:33–15:34 实测暴露后排深度缩水（8.413→0.954 m）、0.49 m 爬行停死与落地微晃作废跳点 15.6 m |
| `C6AD6A66` | 388 | `out/C6AD6A66/` | 修复多排后排工作面深度保留、独行低速爬行归零与倒车纯跟踪延伸段、降具落地滞回保护；16:20–16:21 实测确认 0.9×W 一次抬具，暴露护卫 1.9 m 提前拦停与超限 0.279 m 大跳点 |
| `E6588868` | 388 | `out/E6588868/` | 统一倒车选点与实时护卫后方边界余量（含 `< 1 cm` 二分、微偏包络与 `0.12 m` 释放滞回）；新增受阻对齐就地安全落具与精确未耕缺口登记 |
| `B956CF8E` | 388 | `out/B956CF8E/` | 重构 `CpRigSweep` 多部件分段与真实离地高度消除树冠/虚空边角误撞；18:01–18:10 实测暴露作业掉帧/386 ms 候选定格、252 号角陡坎差 1.39 m 弃弯跳 20 m 及 40,000 次寻路卡死 |
| `4189AF11` | 388 | `out/4189AF11/` | 系统级缓存（扫掠几何/田界分带/静态地形）+ 5× 宽相物理降载 + 候选复用 + 2 帧远距探测削峰；局部寻路 `2,500–8,000` 迭代 / `5 ms` 让帧 / `2.5 s` 限时 + `checkPoseCoarse`；预检/换向/运行期统一有界小缺口就地落具；20:18–20:30 实测暴露邻田借道/岛屿空气墙、现场缩短缩水、首角二次倒车、252 号角前向拉直被砍与跨段寻路退工 |
| `4D6ADA1B` | 388 | `out/4D6ADA1B/` | 放开 `smart` 模式车轮与抬起农具邻田平地借道（严守落具作业与水域/陡坡/陡坎/实体障碍）、移除岛屿平地草皮空气墙并放行限田绕岛 `inert` 外摆、增强多排遮蔽保深度、长牵引尖角出弯前拉直加长（紧窄处自动回退）、修复抬具预检/微弯 `planBlockedStart`/前向恢复满拉直段、为跨段转场寻路加预算封顶与 `rejoinAt` 顺延并完善场景障碍分类；21:24–21:25 实测暴露首角 `19..34` 误选 `0 m` 缩短被 `outgoing scope` 否决退回圆弧 |
| `27FB632E` | 388 | `out/27FB632E/` | 解耦物理借道与最终落具工作面接触权限（生成预检/折叠预览、运行净空预检与实时转角选点/停机/受阻落具全链路接入 `checkLowerPose`）、收紧短牵引倒车步长并同步前拉回退；新增收割机/青贮机拖挂车斗对齐豁免及 90°/-90° 侧向作业模块化载具/180° 反向挂载机具 2D 投影与标记法线对齐；21:59–22:19 实测确认首角恢复尖角，暴露圆角外甩一刀切/自锁、电线杆 5.7 m 死圈与岛边 1 m 夹缝误报 `scope`、微折线急刹及 4 km/h 倒车硬限速 |
| `71D2B5DB` | 388 | `out/71D2B5DB/` | 圆角升级“晚入弯 + 往外甩拐大弯”与 `100/75/50/25%` 逐级最大安全外甩并修复空表屏蔽与短弦自锁；绕电线杆/微岛按转弯半径与牵引内轮差撑开大弧、取消微岛 360° 死圈并打通 1 m 粗岛缘真耕地夹缝误报 `scope`；修正微折线半径阈值与缓弯平滑调速；解开倒车 4 km/h 硬限速与 `turnSpeed` 封顶并优化玩家礼让快速恢复；“转角方向”默认改为逆时针；23:03 生成复查暴露微岛过度外扩/免绕圈留三角区、第 4 圈左下角预算耗尽退圆角、地图未画大弯及展开生成弹警告框 |
| `08DC1BBB` | 388 | `out/08DC1BBB/` | 全机型/全岛形通用局部曲率绕岛大弧（紧凑圆岛精确匹配内圈工作半径、长条岛直边贴 `W/2` 仅弯头外甩、安全圈放得下时恢复首趟绕岛一整圈并防运行期 `tightTurnOffset` 双重叠加）；外凸急弯优先评估尖角 + 地头逐圈保底预算消除第 4 圈退圆角；2D 地图与 3D 地面路线所见即所得绘制圆角大弯轨迹且零双重偏移；常规生成预演提示统一改走底部状态栏不再弹窗；23:47–00:10 实测暴露限位前阻力蠕行卡住 31 s、`CpUtil.internalPrint` `%` 崩溃及圆角内缝缺口、锯齿电线杆误判歪多边形与第 2 趟擦边误绕行/出岛三角漏耕 |
| `26E5F692` | 388 | `out/26E5F692/` | 受保护收尾增加 `min(turnSpeed, 2.5) km/h` 蠕行保底（`0.10 m` 精确刹停）与近限位土壤阻力防卡死保护；修复 `CpUtil.internalPrint` 单参含 `%` 崩溃，升级圆角补偿为真几何晚入弯恒定大弧与早回直道并硬保内侧接缝不增；绕岛改用 PCA 长宽比/圆度判形 + 两体挂点-车轴运动学生成光滑正圆（及长条平滑）；全链路传入 `innerPoly` 过滤擦边误绕行，构造解析 $C^1$ 圆岛入出相切圆角并按转向方向仅抑制同向绕圈 `tightTurnOffset`、放行反向并线纠偏；上线前独立几何审计发现内凹同心大弧缩半径与路边障碍外角退化斜肩两项待补齐 |
| `ACB3B43E` | 388 | `FS25_Courseplay.zip` / `out/ACB3B43E/` | 完整保留 `26E5F692` 四项修复，合入两项通用升级：（1）分流“外凸紧圆角”与“内凹同心弯 / 大半径圆弧”，内凹与大半径弯改用临界阻尼 $C^1$ 同心外扩圆弧 + 平滑抛物线顶段 + `ease` 回正（按真实两体 `effTow` 定标），放宽整弯上限至 `max(3.5×R, 5.5×tow)` 消除同心第 4/5 圈断崖，4 圈同心弯连续扫掠零夹缝；（2）拐角预检补齐来向覆盖交叠 `cornerGeomOverlap` 并以单次扫掠对接 `maxBlockedExcess`（配 `softMaximum` 零缺口软上限），使路边有树外圈直角保持标准 `full corner pending review`，同时 `trim` 计入切线倾斜放大项严控斜肩总内移 `<= 0.5 m`；待实机复测 |

**已核对的本地基准包 SHA-256**

```text
ACB3B43E75B563C80EFCBCFF00C4E260B3078141F1708D513E85879FC95D6CD7
```

### 验证口径

- `ACB3B43E` 包含 274 个 Lua、62 个 XML、6 个 I3D、40 个 DDS 和 6 个 shapes，合计 388 个文件、4,223,839 字节。全仓库 328 个 Lua 文件均通过 Lua 5.1 静态编译，包内 62 XML / 6 I3D 全部解析，595 处直接资源引用大小写核对通过，简中、繁中、德文、英文各 688 个键及格式参数全量对齐。已核对根层、清单、重复路径、逐文件字节与 `out/ACB3B43E/` 备份 SHA-256 一致。
- `lupa` 离线执行全仓库 47 个测试文件中的 46 个 Windows 原生测试（46/46 通过，0 失败；仅 `scripts/test/CourseManagerTest.lua` 因依赖 POSIX shell 工具在 Windows 跳过）：
  - 13/13 根目录 Lua 5.1 专项回归：[大矩阵收尾防卡死、真几何圆角、多层同心内凹弯、平滑绕岛与路边障碍外角回归](tests/fieldwork_smooth_turns_and_islands.lua)（**398 组跨机型/跨弯角/跨岛形场景**：收尾蠕行保底与近限位阻力防卡死及阻塞豁免 79 组、`CpUtil.internalPrint` 含 `%` 防崩溃 + 外凸紧圆角延迟入弯大弧零预漂/零自锁/内缝硬守 60 组、PCA 光滑正圆 vs 长条岛分类与真实两体挂点内翼净空 60 组、擦边误绕行过滤 + 解析 $C^1$ 相切圆角 `< 25°` 顺滑 + 顺/逆时针同向抑制与反向出岛纠偏放行 65 组、**多层同心内凹弯单圈 + 4 圈连续扫掠 0.00 m 圈间缝隙 + 顺/逆时针 L 形四圈全外扩验证 64 组**、**路边固定障碍外圈直角 `full corner pending review`［展开/折叠］+ 耗材/超限/移动/未知严格拒收 + 来向全通交叠 `cornerGeomOverlap` + `trim` 斜肩内移硬约束 70 组**）、[邻田借道、通用绕岛、圆角大弯可视化、倒车解限与全机型兼容回归](tests/fieldwork_island_and_transfer.lua)（**15 大组**，覆盖 Task 1–5、Task 6A–6E 与 Task 7B–7D）、[性能与持久化缓存基准](tests/fieldwork_perf_cache.lua)（7 项，含新边界契约下的 T 型农具粗筛零误拒与 15× 提速）、[局部寻路预算与粗筛基准](tests/fieldwork_pathfinder_budget.lua)（9 项）、[末退与预检小缺口就地落具](tests/fieldwork_entry.lua)（含 `P1–P9` 与 252 号角陡坎闭环回放）、[多部件与高度扫掠](tests/fieldwork_rig_sweep.lua)（11 项）、[退避与跨弯恢复](tests/fieldwork_recovery.lua)（66 项）、[倒车延伸与统一边界余量](tests/fieldwork_reverse_entry.lua)（16 项）、[覆盖与接管](tests/fieldwork_coverage.lua)（447 项）、[前向重入](tests/fieldwork_approach.lua)（246 项）、[收尾与续作](tests/fieldwork_finish.lua)（210+ 项）、[弯角生成与运行](tests/fieldwork_corners.lua)、[覆盖预览与提示](tests/fieldwork_preview.lua)。
  - 13/13 Windows 原生 `scripts/test/*Test.lua`（含 36 项 [AIWorkStartTest.lua](scripts/test/AIWorkStartTest.lua)）、19/19 `scripts/courseGenerator/test/*Test.lua`（含 `BlockSequencerTest` 与 `FieldworkCourseTest`）、1/1 `scripts/pathfinder/test/GraphPathfinderTest.lua`。
- 静态编译与离线 Lua 5.1 仿真只能验证脚本逻辑、几何投影与接口约束，不能替代真实游戏引擎中的 GIANTS 物理碰撞、地图密度图、联机同步与长时间帧率表现。第 2 节另列玩家产生的实机日志。不要用旧包或离线仿真替代新包实机验收。
- 近期协作一直采用“只读游戏资料、静态检查、玩家自行实测”。除非用户另有要求，不启动或操控游戏，不执行 Lua 或测试，不改存档、在用 Mod、第三方农具和地图，不代为暂存、提交或推送。变更此文档不需要重打游戏包。
- 打包应以最终工作目录为准，包含新增且尚未暂存的运行文件，核实 `modDesc.xml` 的实际引用。根层直接放 `modDesc.xml`、`Courseplay.lua`、`icon_courseplay.dds` 和 `config/`、`scripts/`、`img/`、`translations/`。排除测试、文档、开发辅助脚本、历史 ZIP、备份和 Git 数据。核对压缩包根层、文件名大小写、重复路径、文件内容及哈希。旧包如需留存，按校验值区分，不覆盖其它历史包。 [自动发布工作流](.github/workflows/build-release.yml) 排除根目录 `tests/`、各层脚本测试、历史包和开发文件。本地按 Git 路径模拟排除后，清单与交付包一致。未触发远程发布。
- 开发用 ZIP 与官方发行包可能同名同版本。游戏内 ModHub 的版本和 GitHub 发布节奏可以不同。遇到“更新”先核对实际加载的文件和 `Available mod`，不要把弹窗等同于当前分支有新包。`Courseplay:showUserInformation` 的读档提示还会比较上次加载的版本。

### 只读交接命令

在仓库根目录的 PowerShell 使用。第一条比较的是本地已有的官方提交，无需联网。`git diff HEAD` 包含已跟踪文件的暂存和未暂存结果，新增未跟踪文件要另列。`git diff --cached` 和普通 `git diff` 是两个方向，不能只查其中一个。

```powershell
git --no-optional-locks log --oneline 45d7ad6c..HEAD
git --no-optional-locks status --short --branch
git --no-optional-locks diff --cached --stat
git --no-optional-locks -c core.safecrlf=false diff --stat HEAD
git --no-optional-locks -c core.safecrlf=false diff --stat 45d7ad6c -- . ':(exclude)README.md' ':(exclude)AGENTS.md'
git --no-optional-locks ls-files --others --exclude-standard
Get-FileHash -LiteralPath .\FS25_Courseplay.zip -Algorithm SHA256
```

游戏日志通常在 `Documents\My Games\FarmingSimulator2025\log.txt`，退出后旧文件会出现在 `logs\`。可能因文档目录重定向而不同。提取记录时只保留与问题有关的片段，移除本机账户、无关路径和私人信息。游戏日志里的 mod hash 和 ZIP 的 SHA-256 是两种不同标识。

<a id="maintain"></a>
## 11. 让后续 agent 延续同一份说明

**维护约定。** 在这份 README 中按功能合并历史和当前行为。修改某条链路后更新对应小节，在末尾的简短演进记录里标注日期、动机、行为变化、涉及的模块、验证边界和未完事项。已解决的旧现象保留为带版本的历史证据，首页只放最新可证明的状态。若后续包尚未重建，注明“源码已变，现有 ZIP 未包含”，不要用旧包验证新代码。

- 检查提交历史、暂存区、工作目录和非忽略的新文件。只描述已落地的行为。无法从源码、日志或任务说明确定动机时直接标注“原因待确认”。不根据会话提议宣称功能已实现，也不推断作者身份。
- 维护范围在 `cp-handoff:start` 与 `cp-handoff:end` 两条 HTML 注释之间。保留用户正在写的文字、原有上游说明和历史证据。不要另建交接文件，勿把日志全文、个人路径、凭据或内部对话写进仓库。
- 区分源码变化、重打包和实机验证三个事件。没有有意义的变化时不写入。只有暂存状态变化、README 自身改动或重复记录时不追加。后续新文件或删除文件要一并更新原版差异索引，并清除指向已删除文件的链接。
- 下表是一份和官方基线比较的**合并索引**。每个路径只出现一次，行数为 Git 的累计增删，指纹取工作目录原始字节的 SHA-256 前 12 位，供查找上次已记录的版本。跨电脑检出时注意 LF/CRLF 可能使字节指纹改变。只改变换行不构成功能变更。文件内容以实际代码为准。

<details>
<summary>展开查看相对官方基线的 110 个变更文件及内容指纹</summary>

<!-- cp-files:start -->

| 代码、配置或资源 | 累计新增 / 删除行 | 工作目录指纹 |
|---|---:|---|
| [.github/workflows/build-release.yml](.github/workflows/build-release.yml) | +1 / −1 | `B891B4E11252` |
| [config/CourseGeneratorSettingsSetup.xml](config/CourseGeneratorSettingsSetup.xml) | +44 / −6 | `46C22A5A8F0E` |
| [config/jobParameters/FieldWorkJobParameterSetup.xml](config/jobParameters/FieldWorkJobParameterSetup.xml) | +4 / −2 | `BF97E1CEE411` |
| [config/MasterTranslations.xml](config/MasterTranslations.xml) | +461 / −25 | `14E262D4ABFC` |
| [config/VehicleSettingsSetup.xml](config/VehicleSettingsSetup.xml) | +31 / −8 | `435B20F59889` |
| [Courseplay.lua](Courseplay.lua) | +3 / −1 | `985B4B22EF80` |
| [modDesc.xml](modDesc.xml) | +29 / −0 | `D2E4B4A718E1` |
| [scripts/ai/AIMessages.lua](scripts/ai/AIMessages.lua) | +69 / −0 | `4FF7A5E1D603` |
| [scripts/ai/FieldWorkerProximityController.lua](scripts/ai/FieldWorkerProximityController.lua) | +8 / −4 | `9D1529950A86` |
| [scripts/ai/jobs/CpAIJobFieldWork.lua](scripts/ai/jobs/CpAIJobFieldWork.lua) | +139 / −9 | `81A4D77CCF83` |
| [scripts/ai/parameters/AIParameterFieldBoundaryMode.lua](scripts/ai/parameters/AIParameterFieldBoundaryMode.lua) | +67 / −0 | `B6122780AE2B` |
| [scripts/ai/parameters/AIParameterImplementTiming.lua](scripts/ai/parameters/AIParameterImplementTiming.lua) | +97 / −0 | `0D07279E5D0C` |
| [scripts/ai/parameters/AIParameterSettingList.lua](scripts/ai/parameters/AIParameterSettingList.lua) | +10 / −8 | `2EDFDC33A92E` |
| [scripts/ai/PathfinderController.lua](scripts/ai/PathfinderController.lua) | +9 / −1 | `497F8FAE91A4` |
| [scripts/ai/ProximityController.lua](scripts/ai/ProximityController.lua) | +8 / −1 | `B2F3BA4591FE` |
| [scripts/ai/strategies/AIDriveStrategyCourse.lua](scripts/ai/strategies/AIDriveStrategyCourse.lua) | +52 / −1 | `B8FC9773F1DD` |
| [scripts/ai/strategies/AIDriveStrategyDriveToFieldWorkStart.lua](scripts/ai/strategies/AIDriveStrategyDriveToFieldWorkStart.lua) | +109 / −11 | `080FCD82FA5B` |
| [scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua](scripts/ai/strategies/AIDriveStrategyFieldWorkCourse.lua) | +830 / −42 | `8324DDACDAE1` |
| [scripts/ai/strategies/AIDriveStrategyPlowCourse.lua](scripts/ai/strategies/AIDriveStrategyPlowCourse.lua) | +8 / −7 | `9271B6A441E4` |
| [scripts/ai/strategies/CpFieldArcController.lua](scripts/ai/strategies/CpFieldArcController.lua) | +1009 / −0 | `58686319FBE8` |
| [scripts/ai/strategies/CpFieldWorkCoverage.lua](scripts/ai/strategies/CpFieldWorkCoverage.lua) | +1951 / −0 | `F0141792FC2D` |
| [scripts/ai/strategies/CpFieldWorkRecovery.lua](scripts/ai/strategies/CpFieldWorkRecovery.lua) | +1050 / −0 | `AE9572272189` |
| [scripts/ai/tasks/CpAITaskDriveTo.lua](scripts/ai/tasks/CpAITaskDriveTo.lua) | +26 / −21 | `9F13FCCF1945` |
| [scripts/ai/tasks/CpAITaskFieldWork.lua](scripts/ai/tasks/CpAITaskFieldWork.lua) | +32 / −1 | `CA94D060ABD8` |
| [scripts/ai/tasks/CpAITaskSmartResume.lua](scripts/ai/tasks/CpAITaskSmartResume.lua) | +118 / −0 | `0834A989473C` |
| [scripts/ai/turns/AITurn.lua](scripts/ai/turns/AITurn.lua) | +967 / −20 | `2A4177DA127F` |
| [scripts/ai/turns/CpCornerApproach.lua](scripts/ai/turns/CpCornerApproach.lua) | +280 / −0 | `E8992C34B501` |
| [scripts/ai/turns/CpSmartTurnEntry.lua](scripts/ai/turns/CpSmartTurnEntry.lua) | +477 / −0 | `6122504C80ED` |
| [scripts/ai/turns/HeadlandTurnCheck.lua](scripts/ai/turns/HeadlandTurnCheck.lua) | +165 / −0 | `C022A1B61BC5` |
| [scripts/ai/turns/TurnContext.lua](scripts/ai/turns/TurnContext.lua) | +4 / −3 | `80CC2C878037` |
| [scripts/ai/turns/TurnManeuver.lua](scripts/ai/turns/TurnManeuver.lua) | +148 / −14 | `A8E4F810D87F` |
| [scripts/ai/turns/WorkEndHandler.lua](scripts/ai/turns/WorkEndHandler.lua) | +199 / −5 | `913D5AFA0461` |
| [scripts/ai/turns/WorkStartHandler.lua](scripts/ai/turns/WorkStartHandler.lua) | +299 / −13 | `B22ADD581D45` |
| [scripts/ai/util/AIUtil.lua](scripts/ai/util/AIUtil.lua) | +103 / −7 | `A595CD78CCF3` |
| [scripts/ai/util/CpActiveWorkAreas.lua](scripts/ai/util/CpActiveWorkAreas.lua) | +418 / −0 | `973D03E92CDD` |
| [scripts/ai/util/CpArcWorkCheck.lua](scripts/ai/util/CpArcWorkCheck.lua) | +926 / −0 | `F6E54218364C` |
| [scripts/ai/util/CpFieldBoundaryGuard.lua](scripts/ai/util/CpFieldBoundaryGuard.lua) | +1503 / −0 | `75480CB75847` |
| [scripts/ai/util/CpFieldMotionGuard.lua](scripts/ai/util/CpFieldMotionGuard.lua) | +483 / −0 | `D206257241D1` |
| [scripts/ai/util/CpFieldRouteCheck.lua](scripts/ai/util/CpFieldRouteCheck.lua) | +1158 / −0 | `6E37ACCFA0B6` |
| [scripts/ai/util/CpHeadlandPlanner.lua](scripts/ai/util/CpHeadlandPlanner.lua) | +269 / −0 | `49CF7117596D` |
| [scripts/ai/util/CpRigSweep.lua](scripts/ai/util/CpRigSweep.lua) | +1515 / −0 | `F76291FE20DE` |
| [scripts/ai/util/WorkWidthUtil.lua](scripts/ai/util/WorkWidthUtil.lua) | +209 / −121 | `E1317404C283` |
| [scripts/config/VehicleConfigurations.lua](scripts/config/VehicleConfigurations.lua) | +17 / −16 | `CE1B0A1D4034` |
| [scripts/Course.lua](scripts/Course.lua) | +29 / −4 | `7FD0ACA00A24` |
| [scripts/courseGenerator/AnalyticHelper.lua](scripts/courseGenerator/AnalyticHelper.lua) | +4 / −1 | `CC10FD1166C5` |
| [scripts/courseGenerator/Block.lua](scripts/courseGenerator/Block.lua) | +2 / −2 | `2D9B76189573` |
| [scripts/courseGenerator/Center.lua](scripts/courseGenerator/Center.lua) | +3 / −3 | `C934FDE1E055` |
| [scripts/courseGenerator/CourseGeneratorInterface.lua](scripts/courseGenerator/CourseGeneratorInterface.lua) | +178 / −23 | `D5ADF353C56C` |
| [scripts/courseGenerator/CpDemandPlanner.lua](scripts/courseGenerator/CpDemandPlanner.lua) | +407 / −0 | `40295B2081A0` |
| [scripts/courseGenerator/FieldworkContext.lua](scripts/courseGenerator/FieldworkContext.lua) | +12 / −4 | `57F2A635D3C8` |
| [scripts/courseGenerator/FieldworkCourse.lua](scripts/courseGenerator/FieldworkCourse.lua) | +185 / −34 | `7ADD2174FA09` |
| [scripts/courseGenerator/FieldworkCourseHelper.lua](scripts/courseGenerator/FieldworkCourseHelper.lua) | +54 / −2 | `ED27D49030B3` |
| [scripts/courseGenerator/FieldworkCourseMultiVehicle.lua](scripts/courseGenerator/FieldworkCourseMultiVehicle.lua) | +30 / −5 | `4FF2C546F0A6` |
| [scripts/courseGenerator/Headland.lua](scripts/courseGenerator/Headland.lua) | +633 / −7 | `8B43BE813E0B` |
| [scripts/courseGenerator/HeadlandConnector.lua](scripts/courseGenerator/HeadlandConnector.lua) | +23 / −7 | `D98A5B1F50BE` |
| [scripts/courseGenerator/HeadlandCount.lua](scripts/courseGenerator/HeadlandCount.lua) | +219 / −0 | `5C72D02F1EB5` |
| [scripts/courseGenerator/Island.lua](scripts/courseGenerator/Island.lua) | +293 / −0 | `7B177E2D5D3C` |
| [scripts/courseGenerator/Row.lua](scripts/courseGenerator/Row.lua) | +2 / −2 | `F2AD6522A0FB` |
| [scripts/courseGenerator/test/IslandTest.lua](scripts/courseGenerator/test/IslandTest.lua) | +13 / −2 | `54592F38D3A5` |
| [scripts/courseGenerator/WaypointAttributes.lua](scripts/courseGenerator/WaypointAttributes.lua) | +43 / −0 | `0F1636D77844` |
| [scripts/courseManager/AssignedCoursesManager.lua](scripts/courseManager/AssignedCoursesManager.lua) | +8 / −2 | `48808AD1703B` |
| [scripts/CpUtil.lua](scripts/CpUtil.lua) | +2 / −1 | `35F36E23E184` |
| [scripts/field/CpCoverageFixes.lua](scripts/field/CpCoverageFixes.lua) | +763 / −0 | `5A017ECAE8EF` |
| [scripts/field/CpCoverageSurvey.lua](scripts/field/CpCoverageSurvey.lua) | +888 / −0 | `C0AFB2EFAF8B` |
| [scripts/field/CpDemandAudit.lua](scripts/field/CpDemandAudit.lua) | +702 / −0 | `849E5833AD4D` |
| [scripts/field/CpDemandGuard.lua](scripts/field/CpDemandGuard.lua) | +571 / −0 | `BA388AD0F368` |
| [scripts/field/CpDemandSession.lua](scripts/field/CpDemandSession.lua) | +640 / −0 | `A3C7927922F2` |
| [scripts/field/CpDemandWork.lua](scripts/field/CpDemandWork.lua) | +657 / −0 | `25EAB3B207E7` |
| [scripts/field/CpFieldDemand.lua](scripts/field/CpFieldDemand.lua) | +870 / −0 | `4145ECDA89FD` |
| [scripts/field/CpResumeRecord.lua](scripts/field/CpResumeRecord.lua) | +645 / −0 | `82C1D5DE25D2` |
| [scripts/field/CpResumeReview.lua](scripts/field/CpResumeReview.lua) | +278 / −0 | `9681F868F68D` |
| [scripts/field/CpResumeStore.lua](scripts/field/CpResumeStore.lua) | +274 / −0 | `8187C539C3BC` |
| [scripts/field/FieldBoundaryDetector.lua](scripts/field/FieldBoundaryDetector.lua) | +9 / −1 | `9416776E4266` |
| [scripts/geometry/Polygon.lua](scripts/geometry/Polygon.lua) | +10 / −5 | `513D7484E5F0` |
| [scripts/geometry/Polyline.lua](scripts/geometry/Polyline.lua) | +254 / −17 | `6FA8694DBCC5` |
| [scripts/gui/CourseDisplay.lua](scripts/gui/CourseDisplay.lua) | +10 / −1 | `36F34D5B6E6E` |
| [scripts/gui/CpCoverageMap.lua](scripts/gui/CpCoverageMap.lua) | +322 / −0 | `6B06C63557B0` |
| [scripts/gui/pages/CpCourseGeneratorFrame.lua](scripts/gui/pages/CpCourseGeneratorFrame.lua) | +263 / −27 | `5B006047C74A` |
| [scripts/gui/plots/CoursePlot.lua](scripts/gui/plots/CoursePlot.lua) | +20 / −5 | `F1B54F0C386E` |
| [scripts/pathfinder/HybridAStar.lua](scripts/pathfinder/HybridAStar.lua) | +139 / −15 | `BD9EAE829DCB` |
| [scripts/pathfinder/HybridAStarWithAStarInTheMiddle.lua](scripts/pathfinder/HybridAStarWithAStarInTheMiddle.lua) | +45 / −5 | `E4DF4EFF91BF` |
| [scripts/pathfinder/PathfinderConstraints.lua](scripts/pathfinder/PathfinderConstraints.lua) | +55 / −14 | `625B583F4ACB` |
| [scripts/pathfinder/PathfinderContext.lua](scripts/pathfinder/PathfinderContext.lua) | +10 / −0 | `0C8D78FBA2B3` |
| [scripts/pathfinder/PathfinderUtil.lua](scripts/pathfinder/PathfinderUtil.lua) | +14 / −4 | `7BA26392D76D` |
| [scripts/pathfinder/State3D.lua](scripts/pathfinder/State3D.lua) | +3 / −1 | `96AC0B6E908C` |
| [scripts/specializations/CpAIFieldWorker.lua](scripts/specializations/CpAIFieldWorker.lua) | +1 / −0 | `AB7DC776A661` |
| [scripts/specializations/CpCourseGeneratorSettings.lua](scripts/specializations/CpCourseGeneratorSettings.lua) | +239 / −19 | `9C49949FF3D9` |
| [scripts/specializations/CpCourseManager.lua](scripts/specializations/CpCourseManager.lua) | +27 / −0 | `CF85FFEAD916` |
| [scripts/specializations/CpVehicleSettings.lua](scripts/specializations/CpVehicleSettings.lua) | +98 / −25 | `57656985AE3A` |
| [scripts/test/AIWorkStartTest.lua](scripts/test/AIWorkStartTest.lua) | +51 / −0 | `70B270203701` |
| [scripts/test/ManualUnloaderIntegrationTest.lua](scripts/test/ManualUnloaderIntegrationTest.lua) | +1 / −0 | `9A949E41B46E` |
| [scripts/test/OrchardJobTest.lua](scripts/test/OrchardJobTest.lua) | +4 / −1 | `504A50711AB6` |
| [scripts/test/RequiredMaterialTest.lua](scripts/test/RequiredMaterialTest.lua) | +3 / −1 | `E03C2A52A053` |
| [tests/fieldwork_approach.lua](tests/fieldwork_approach.lua) | +259 / −0 | `D54C7F8D6C6B` |
| [tests/fieldwork_corners.lua](tests/fieldwork_corners.lua) | +319 / −0 | `CFC61A08DA39` |
| [tests/fieldwork_coverage.lua](tests/fieldwork_coverage.lua) | +978 / −0 | `E2D370D01E2B` |
| [tests/fieldwork_entry.lua](tests/fieldwork_entry.lua) | +1974 / −0 | `C9CADA73CC76` |
| [tests/fieldwork_finish.lua](tests/fieldwork_finish.lua) | +140 / −0 | `D70D62053461` |
| [tests/fieldwork_island_and_transfer.lua](tests/fieldwork_island_and_transfer.lua) | +2531 / −0 | `27821A11102E` |
| [tests/fieldwork_pathfinder_budget.lua](tests/fieldwork_pathfinder_budget.lua) | +1236 / −0 | `74562C60E6B5` |
| [tests/fieldwork_perf_cache.lua](tests/fieldwork_perf_cache.lua) | +1375 / −0 | `4D392EFFA835` |
| [tests/fieldwork_preview.lua](tests/fieldwork_preview.lua) | +168 / −0 | `2ABA3514CB5D` |
| [tests/fieldwork_recovery.lua](tests/fieldwork_recovery.lua) | +1455 / −0 | `332760309060` |
| [tests/fieldwork_reverse_entry.lua](tests/fieldwork_reverse_entry.lua) | +1532 / −0 | `EDA3D0656CFB` |
| [tests/fieldwork_rig_sweep.lua](tests/fieldwork_rig_sweep.lua) | +1320 / −0 | `14B5F8CDEC27` |
| [tests/fieldwork_smooth_turns_and_islands.lua](tests/fieldwork_smooth_turns_and_islands.lua) | +1209 / −0 | `71C6756B013A` |
| [translations/translation_cs.xml](translations/translation_cs.xml) | +168 / −60 | `BD6B8C7968D6` |
| [translations/translation_ct.xml](translations/translation_ct.xml) | +126 / −17 | `4293EA55B2BE` |
| [translations/translation_de.xml](translations/translation_de.xml) | +122 / −13 | `4795288F5854` |
| [translations/translation_en.xml](translations/translation_en.xml) | +121 / −12 | `CDBF5B156CF6` |

<!-- cp-files:end -->

</details>

<details>
<summary>在 PowerShell 中只读复核索引</summary>

按仓库根目录运行。基线比较覆盖已跟踪的最终内容，另列 Git 尚未跟踪且未忽略的文件，避免漏掉新 Lua。只记录本项目可公开的源文件、资源和配置，排除本地私有文件与生成物。索引有变化时对照实际差异，不能只刷新数字。

```powershell
$base = '45d7ad6ce3bcfdf099afb0367c4816100e544af0'
$gitArgs = @('--no-optional-locks','-c','core.quotepath=false','-c','core.safecrlf=false')
$paths = @((git @gitArgs diff --no-renames --name-only $base -- .);(git @gitArgs ls-files --others --exclude-standard -- .)) |
    Where-Object { $_ -and $_ -notin @('README.md','AGENTS.md','target.md') } | Sort-Object -Unique
$paths | ForEach-Object {
    $hash = if (Test-Path -LiteralPath $_ -PathType Leaf) { (Get-FileHash -LiteralPath $_ -Algorithm SHA256).Hash.Substring(0,12) } else { 'DELETED' }
    "$hash $_"
}
git @gitArgs diff --no-renames --numstat $base -- . ':(exclude)README.md' ':(exclude)AGENTS.md' ':(exclude)target.md'
```

</details>

### 持续维护记录

<!-- cp-history:start -->

- **2026-12-13 · 合并基线。** 以 `45d7ad6c` 为比较起点，纳入 `c03ceb8f`、`f6e8c9f6` 以及后续工作目录全部实现，关联 `F1D69170` 包。已覆盖路线生成、实际驾驶、动态避障、升降、按需、补作、断点、覆盖预览和稳定性重构。最新实测边界见第 2 节。本文档整理没有修改游戏实现。
- **2026-12-13 · `C935C031` 边界/落具/转角预算/外角补线修复与 41 号田实测。** 针对 `F1D69170` 在 41 号田暴露的首点落具 `outside` 拒停、2.16e-15 边距浮点残差、转角预览预算耗尽及外角补线 0 条问题，修改 13 个脚本（`AIParameterSettingList`、`CpHeadlandPlanner`、`CpFieldBoundaryGuard`、`CpFieldArcController`、`WorkStartHandler`、`FieldworkCourse`、`CourseGeneratorInterface`、`CpFieldRouteCheck`、`Headland`、`CpCoverageSurvey`、`CpCoverageFixes`、`CpDemandGuard`、`CpResumeRecord`）：全链路归一化 `< 1e-4` 边距残差；按原生限田规则放开 `inert`（先排岛屿）与 `edgeCell`/同田栅格边缘及自然非田地草缘；前进接近起点前对纯几何边界延后落具；扩充并按弯隔离 `CpFieldRouteCheck`/`Headland` 预算、消除倒车重入双重检查并修复 `reduced` 未缩短误拒；让外角补线规划与运行时 `CpDemandGuard` 统一尊重非目标 `inert` 接触。静态验证全部通过（273 Lua 5.1 编译 + 62 XML + 6 I3D + 340 引用精确核对 + 387 文件包逐字节校验），包 SHA-256 `C935C0314B59FEA4CC3A1966DA8B8610AF0C69977A1744C2BE28E63C55F38E07`（备份于 `out/C935C031/`）。后续 41 号田实测（`05:54–05:56`）证实首点落具开工与第 2–4 圈尖角恢复，同时暴露首圈 4/5 外角路缘阻断、点 19 `raised local transfer` 跳至点 34 报 `No clear run-in` 停机及 `36.7 s` 生成/预览耗时，已在 `C8A3C3CC` 跟进处理。
- **2026-12-13 · `C8A3C3CC` `smart` 边界重构、转角预检/重入加固与 20× 覆盖预览提速。** 修改 9 个脚本（`CpFieldBoundaryGuard`、`CpFieldArcController`、`CpFieldWorkRecovery`、`CpFieldRouteCheck`、`Headland`、`CpCoverageSurvey`、`CpCoverageFixes`、`CpDemandSession`、`CpArcWorkCheck`）：放宽同田粗多边形弦高容差（`edgeCell` 2.5 m / `checkPoint` 3.0 m），重构 `smart` 路缘规则（取消不可购路缘权限、AI 导航与交通样条拦截，接受 `road` 路面并区分拖拉机禁入邻田与农具外摆允许光地/茬地/枯萎邻田而严禁活作物），新增田内 O(1) 快速路径与 0.75 m 统一单元缓存（含网格量化拒停精确复核）；移除 `CpFieldArcController` 的 `raised local transfer` 并补齐无场景节点副作用的 `checkCornerClearance` 预检与 `checkTangents` 渐进缩短，收紧 `CpFieldRouteCheck`/`Headland` 预算与修剪重试；`CpFieldWorkRecovery:rejoinAt` 启用沿弯尾前移重入（最多 4 替代点、半径 12–28 m、35° 总偏角 / 12° 局部直行）；`CpCoverageSurvey`/`CpCoverageFixes`/`CpDemandSession`/`CpArcWorkCheck` 粗化至 32,000 格目标、推迟 `cellObstacle` 至剩余漏作格、节流 `isCurrent()` 并收紧单簇（8 次）与总尝试（48 次）预算。静态验证（273 Lua 5.1 + 62 XML + 6 I3D + 340 引用）与 5 组集成 Lua 5.1 行为单测全部通过，新包 SHA-256 `C8A3C3CCD1E5B6DF80180308D61A32C9D982E961A9129D4125ACC55285FE5C4A`（387 文件逐字节校验，已备份至 `out/C8A3C3CC/`，保留 `out/F1D69170/` 与 `out/C935C031/` 未动）。41 号田实机验证待进行。

- **2026-12-13 · `28CA920A` 智能抬具/退避寻路根因修复与全功能域重构验证。** 针对 41 号田实测“地头智能抬具未在 `0.9 × W` 触发导致避让倒车并退出”及 `target.md` 全目标逐项审计，共修复 48 个文件（新增涉及 `HybridAStar`、`HybridAStarWithAStarInTheMiddle`、`PathfinderConstraints`、`PathfinderContext`、`State3D` 5 个寻路核心文件）：（1）智能抬具与覆土追踪（`CpActiveWorkAreas`/`CpFieldWorkCoverage`/`WorkEndHandler`）：保留瞬态单翼掉帧时的全幅 `profile`、校验 `areaStrictlyOffField`、跳过 `<= 6 cm` 微缝、升级 `coveredUntil` 为 `1.5 m` 浅条裁剪窗 + 帧桥接 + 多翼横向并集覆盖、按幅宽动态放宽 `predictPiece` 探针上限（`1536..6144`）、起手田外尖角 `skipLeadingOffField` 以及无 `profile` 回退封顶 `through = 0`；（2）避让退避与寻路边界守卫（`CpFieldWorkRecovery`/`AIDriveStrategyFieldWorkCourse`/`PathfinderContext`/`PathfinderConstraints`/`HybridAStar`/`HybridAStarWithAStarInTheMiddle`/`PathfinderUtil`/`State3D`）：过冲角顶追加退距、寻路接入 `boundaryGuard` 拦截越界/穿岛解析 Dubins 捷径、第 2 次重试差异化备车偏移、修复零牵引臂除零 `NaN`、对齐目标挂车朝向并将 `PenaltyCache` 拆分为 2D 静态与朝向相关边界代价；（3）地头/覆盖预览/补线（`Headland`/`Polyline`/`CpArcWorkCheck`/`CpFieldBoundaryGuard`/`CpFieldRouteCheck`/`CpCoverageSurvey`/`CpCoverageFixes`/`CpFieldArcController`/`CpCoverageMap`/`CpCourseGeneratorFrame`/`Course`/`CpCourseManager`/`FieldworkCourse`/`FieldworkCourseMultiVehicle`）：引入共享连续扫掠面栅格消除斑马纹、`outside` 仍拦截岛屿、折叠预览安全封锁、外角斜接与缓弯 `r` 比例缩放、5 类非消耗可重复补作与 `nearSelected` 亚格残条放行；（4）按需/续作/设置/翻译（`CpFieldDemand`/`CpDemandGuard`/`CpDemandWork`/`CpDemandAudit`/`CpDemandSession`/`CpResumeRecord`/`CpResumeReview`/`CpAITaskFieldWork`/`CpAIJobFieldWork`/`CpHeadlandPlanner`/`AIUtil`/`WorkWidthUtil`/`AIParameterImplementTiming`/`AIParameterSettingList`/`AIMessages`/`VehicleConfigurations`/`CpCourseGeneratorSettings`/`CpVehicleSettings`/`VehicleSettingsSetup.xml`/`CourseGeneratorSettingsSetup.xml`/`translation_cs.xml`）：补齐直播茬地/除草剂/深松/动力耙/滚筒/宽喷杆预算、补给等待与天气/卸料空闲超时豁免、年末周期跨年续作、反向驾驶室与联机同步、浮点中点容差及 680 项简体中文翻译清零。已完成 273 Lua 5.1 编译 + 62 XML + 6 I3D + 593 引用精确大小写核对 + 680/680 翻译检查 + 10 组 600 场景 Lua 5.1 仿真回归（600/600 通过），交付包 SHA-256 `28CA920AC45C664FA6F81323A780DF5959916EE2A528086BC29D660572DD38A4`（387 文件逐字节校验，已备份至 `out/28CA920A/`，原有历史备份均未改动）。该包的后续 41 号田实测及未解决问题见第 2 节。
- **2026-12-13 · `AAF80E04` 现场问题修复。** 依据 `28CA920A` 首角失败记录调整 22 个运行文件。覆盖预览区分折叠参考与真实不可用，风险提示随最终路线发布。地头规划和执行共用转角检查，连续覆盖按横向子区合并，无法证实接管时以预检位置约束收尾。整段转弯被拒后独立复查直退，按原角限制尝试并保留未完成进度。同步四种语言，修正繁体编辑器标题参数。补齐 5 个既有测试文件，新增 5 个回归文件。当时 39 个测试文件通过，原包保存在 `out/AAF80E04/`。未改游戏目录、存档或存档格式。该包后续在 41 号田的实测见第 2 节。
- **2026-12-13 · `527E2F74` 末退、重入与连续覆盖。** 根据 `AAF80E04` 实测，修改 12 个运行文件（含新增 `CpCornerApproach` 及其加载项），按真实机组推演至落具线，修复固定末退阻挡后无效直退、短距离换点后重复绕行和提前提交进度。修复微缝、偏航内缩、动态扫掠及停车最后接触的判定。新增两组持久测试，扩充四组旧测试并调整发布排除规则。41 个测试文件通过，包和备份哈希见第 10 节。不更改既有存档格式或用户的游戏目录。尚待实机复测首角的连续覆盖证据、末退作物命中坐标及真实入土、长牵引和宽工具在坡地/窄地的纠偏、动态交通、性能与联机。
- **2026-12-13 · `C6AD6A66` 多排深度缩水、0.49 m 爬行停死与落地微晃作废三连环修复。** 针对 `527E2F74` 在 15:33–15:34 41 号田日志暴露的三项连环问题，修改 8 个运行文件与 4 个持久测试文件（新增 `tests/fieldwork_reverse_entry.lua`）：（1）`CpActiveWorkAreas`/`CpFieldWorkCoverage` 为 `activeAreas` 补齐 `source`/`consumes`、将前后双机具同类非消耗作业的 `no active contact` 推迟到整机汇总后判定，并在 `observe()` 中通过前排已加工并集遮蔽（`shadowedByProcessed`）、同签名 `processedSources` 与分离式 `profileSeamEligible` 保留多排/前后挂后排深度（避免允许缩短从 `8.413 m` 骤降至 `0.954 m`），同时保持土壤接触历史 `frame.areas` 与 `frame.seamEligible` 严格只录已加工面、不放宽单排缺翼或耗材校验；（2）`FieldWorkerProximityController:getMaxSpeed` 仅在车队限速生效（`slowDownFactor < 1 - 1e-6`）时归零 `< 1 km/h`，消除独行倒车至 `remaining <= 0.50 m` 时 `1.0 km/h` 被归零停死的根因；`TurnManeuver` 补齐悬挂/铰接后置倒车节点测量并按 `getSmartEntryTrackingTail()` 加长纯跟踪倒车延伸段至 `6.1–8.1 m`（`legs.finish` 与实时扫掠/运动守卫边界不变）；（3）`CpSmartTurnEntry`/`WorkStartHandler`/`AITurn`/`AIDriveStrategyFieldWorkCourse` 在首次严格批准（`0.20 m / 3°`）后为已进入降具流程的停机状态增加有界落地滞回（`0.30 m / 4.5°`、`<= 0.20 m` 漂移、`<= 0.65 km/h` 且 `<= 400 ms` 触地微晃容错、按 `selection` 过滤无关折叠辅具、`pendingWorkEntry.settled` 仅限已落具倒车交接），保持 `checkPose`（含晃动帧即时重检）、动态障碍、传感器与真静止闸门严格不变并补齐全部拒绝原因日志。已通过全仓 323 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验、41/41 Windows 原生离线测试（1 项 POSIX-only 跳过）及三缺陷端到端串联验证；新包 `FS25_Courseplay.zip`（388 文件、4,174,117 字节）SHA-256 `C6AD6A66CA6D99673EB7F8A711940A550521CF91311EE1C2AB215EFB14AAC8D0`（已备份至 `out/C6AD6A66/`，历史备份与游戏目录均未动）。尚待真实 FS25 41 号田及多类型前后挂/长短牵引机具实机复测。
- **2026-12-13 · `E6588868` 统一倒车边界余量口径与受阻对齐就地落具修复。** 针对 `C6AD6A66` 在 16:20–16:21 41 号田实测暴露的“倒车距目标 0.538 m 被 1.9 m 实时护卫提前刹停”与“整机已对齐仅超上限 0.279 m 却大跳 10.1 m”两项问题，修改 6 个运行文件与 2 个持久测试文件（`CpSmartTurnEntry`、`CpFieldMotionGuard`、`CpFieldWorkRecovery`、`AITurn`、`CpFieldWorkCoverage`、`AIDriveStrategyFieldWorkCourse`、`tests/fieldwork_reverse_entry.lua`、`tests/fieldwork_entry.lua`）：（1）统一后方边界余量：`CpSmartTurnEntry` 拆分 `boundaryGuardMargin = 0.6 m`（实时护卫底线）与 `brakeMargin = 0.75 m`（选点爬行制动预留）并加入以前方 2 m 参考姿过滤平行侧边的尾部微偏包络（`±0.20 m / ±1.0°`）；`CpFieldMotionGuard` 拆分独立 `sweepRoom`/`sensorRoom`（仅对直退 `smartEntry` 的非移动 `boundary` 命中应用 `0.6 m` 与 `< 1 cm` 6 步二分细化，并加 `0.12 m` 释放滞回消除停稳瞬间与 `1 km/h` 爬行拉锯；物理碰撞、移动障碍与近距传感器始终维持 `1.9/2.9 m` 与严格优先权）；（2）受阻就地安全落具与精确缺口登记：`CourseTurn:acceptBlockedEntry` 仅在真实持续的 `boundary`/`stationary` 阻挡停稳且满足严格对齐（`0.20 m / 3.0°`）、当前姿态 `checkPose` 净空、后方复测无继续倒车空间且仍在同段直行范围内时就地落具，经 `CpFieldWorkCoverage:planBlockedStart` 沿未偏移主中心线计算精确未耕条带，待 `WAITING_FOR_LOWER` 最终确认后再经 `commitBlockedStart` 登记（失败则计入 `unresolved` 与 `audit.uncertain`，绝不伪报完成或放宽安全闸门）。已通过全仓 323 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验、41/41 Windows 原生离线测试（1 项 POSIX-only 跳过）及 16:20–16:21 场景 A/B1/B2/C 闭环联调验证；新包 `FS25_Courseplay.zip`（388 文件、4,180,187 字节）SHA-256 `E65888687D3C58AF3F930746598C3D3347ECF80CA23E7D449C122AE38170A488`（已备份至 `out/E6588868/`，历史备份与游戏目录均未动）。尚待真实 FS25 41 号田及多类型农具实机复测。
- **2026-12-13 · `B956CF8E` 多部件真实高度碰撞扫掠盒、弯道工具余量与跨弯重入重构。** 针对 `C6AD6A66` 在 16:34–16:42 41 号田左上角弯道暴露的“离路边树干仍有 2–3 m 净空却被判农具静止碰撞并因 18° 截断退工”问题，修改 4 个运行文件并新增/扩充 2 个持久测试文件（`CpRigSweep`、`CpFieldMotionGuard`、`CpFieldWorkRecovery`、`CpFieldWorkCoverage`、`tests/fieldwork_rig_sweep.lua`、`tests/fieldwork_recovery.lua`），完整保留 `E6588868` 两项倒车修复：（1）`CpRigSweep` 移除 `3.2 m` 最低盒高硬下限与多余 `+0.2` 垂向偏移，按真实 `[bottomY..topY]` 离地高度区分折叠运输高、驾驶室/高料箱高与展开低矮翼架高（结合实时组件/轮组/工作区离地高度，过滤视觉网格与触发器）；将单块实心大砖块拆分为底盘 + 纵向聚类工作翼排 + 突出轮组 + 窄低牵引杆等紧凑多部件盒（总盒数满足边界守卫预算，不再把 `aiBackMarker` 扩成全宽砖尾），多排工具全标 `working` 使 `contactEnvelope` 安全失败；（2）`CpFieldMotionGuard` 增加前向 `lookAhead` `< 1 cm` 6 步二分细化与仅限真实转弯低速（`<= 1.5 m/s`）农具侧翼静止命中的 `0.9 m` 余量（`<= 3.6 km/h` 爬行），直线/车头/移动/传感器维持完整保护；（3）`CpFieldWorkRecovery:downstream` 允许在严守换行/连接/换圈/岛屿/按需片段边界且累计转角 `<= 150°` 前提下跨越受阻圆弧弯道接入出弯直道，配套 `CpFieldWorkCoverage:tailStart`/`interrupt` 改用质心择优（1,440 组急弯矩阵 0 错判）并在 `maxGaps` 溢出时继续向审计登记且标 `audit.uncertain`。已通过全仓 324 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验、42/42 Windows 原生离线测试（1 项 POSIX-only 跳过）及 5 组端到端联调场景；新包 `FS25_Courseplay.zip`（388 文件、4,189,821 字节）SHA-256 `B956CF8EA79EF78CE80F706B72244B4EE8DAFFBF099DC832AB0A07C617BB993D`（已备份至 `out/B956CF8E/`，所有历史备份与游戏目录均未动）。尚待真实 FS25 41 号田及多类型农具实机复测。
- **2026-12-13 · `4189AF11` 系统级性能优化、局部寻路预算封顶与预检小缺口就地落具重构。** 针对 `B956CF8E` 在 18:01–18:10（9800X3D + RTX 5080）实测暴露的作业帧率跌至 58–74 FPS（1% Low 约 20 FPS）、田角评估单帧冻结 349–386 ms、252 号角陡坎仅差 `1.391 m` 却弃弯跳 20.1 m 并触发 40,000 次全图寻路锁死 28–30 FPS 近 3 分钟三大问题，修改 16 个运行文件并新增/扩充 4 个持久测试文件（新增 `tests/fieldwork_perf_cache.lua` 与 `tests/fieldwork_pathfinder_budget.lua`）：（1）性能优化（`CpRigSweep`、`CpFieldBoundaryGuard`、`CpFieldMotionGuard`、`CpCornerApproach`、`AIDriveStrategyCourse`、`CpFieldWorkCoverage`）：按机具状态签名持久化缓存 `CpRigSweep.measure`（命中零场景树重扫、任何变化即刻失效）并引入精确并集外包络宽相 `overlapBox`（开阔地降 5× 尾部物理调用、命中即回退精确逐盒）；`CpFieldBoundaryGuard` 跨实例持久化缓存多边形分带索引与有界 16,384 格静态地形属性（活作物与产权权限严格按帧刷新），新增严格子集契约的轻量 `checkPoseCoarse`（11.6–22× 提速、1,500 姿随机 T 型农具 0 误拒）；`CpFieldMotionGuard` 取消每 2 s 无条件重建并将开阔远距前瞻拆为 2 帧续扫；`nearestEntry`/`scoreCornerEntry`/`CpCornerApproach`/`limitWorkStartApproach` 单帧共享 1 份扫掠器；`CpFieldWorkCoverage:observe` 消除稳态重复 `makeBands` 与每帧表分配；（2）局部寻路防卡死（`PathfinderContext`、`HybridAStar`、`HybridAStarWithAStarInTheMiddle`、`PathfinderUtil`、`PathfinderConstraints`、`AIDriveStrategyFieldWorkCourse`、`CpFieldWorkRecovery`）：局部恢复按距离动态收紧 `maxIterations`（`2,500–8,000`）、单帧时间片 `yieldMs(5)` 与跨阶段总限时 `maxTimeMs(2500)`（补耕 `4,000–15,000` / `6 ms` / `4 s`）；搜索节点边界代价改用 `checkPoseCoarse` 且 `ignoreFruit` 跳过 `hasFruit`，超时/无解即刻顺延切点或明示停机；（3）预检/换向/运行期统一有界小缺口落具（`CpSmartTurnEntry`、`HeadlandTurnCheck`、`AITurn`）：新增动态幅宽/深度上限 `maxBlockedExcess`，先试零缺口 `extendExit`，仅在固定阻挡且超量合理时通过 `selectEntryWithin` + `planBlockedStart` 批准尖角转弯并在实际停稳严格复核后就地落具、于 `WAITING_FOR_LOWER` 精准登记未耕条带。已通过全仓 326 Lua 5.1 编译、62 XML + 6 I3D 解析、595 引用核对、4×688 翻译校验、44/44 Windows 原生离线测试（1 项 POSIX-only 跳过）、量化基准与 252 号角 / `+5 m` 超限端到端联调；新包 `FS25_Courseplay.zip`（388 文件、4,201,923 字节）SHA-256 `4189AF110BACFFFAF412A2D698AC72303DBC94DDA27948BEF23A9A212304532F`（已备份至 `out/4189AF11/`，所有历史备份与游戏目录均未动）。后续 20:18–20:30 实机日志及问题定位见第 2 节。
- **2026-12-13 · `4D6ADA1B` 智能邻田借道、去除岛屿平地空气墙、多排保深度、长牵引尖角拉直与跨段重入加固。** 针对 `4189AF11` 在 20:18–20:30 41 号田实测暴露的六项现场问题，修改 10 个运行文件并新增/更新 5 个持久测试文件（`CpFieldBoundaryGuard`、`CpFieldRouteCheck`、`CpFieldWorkCoverage`、`TurnManeuver`、`AITurn`、`CpCornerApproach`、`CpFieldArcController`、`AIDriveStrategyFieldWorkCourse`、`CpRigSweep`、`PathfinderConstraints` 及新增 `tests/fieldwork_island_and_transfer.lua`）：（1）`smart` 模式物理通行放开拖拉机车轮与抬起/运输态农具借道平坦无障邻田（无论邻田是否有活作物），严守落具作业权限（`allowsWork`/`allowsContact`）、`strict` 模式、物理碰撞、水域/陡坡/陡坎与外探上限不变；（2）移除 `smart`/`outside` 与 `CpFieldRouteCheck` 的岛屿外缘平地草皮几何空气墙，修复本田贴岛 `nearHole` 与非耕地岛缘野草误判，并允许限田农具绕岛时在非耕地草皮上返回 `inert`（造田犁/耗材农具/`strict`/`allowsWork` 与岛内电线杆/水塘/陡坡/陡坎拦截不变）；（3）增强 `CpFieldWorkCoverage:observe()` 多排遮蔽判定（支持斜角前排、每侧 `<= 12 cm` 微宽后排与 3 排级联遮蔽），消除现场倒车缩短上限相对预检的 3.5 m 缩水；（4）按转角动态加长长牵引尖角出弯拉直段至最高 `2.5 × steeringLength + forwardBuffer`（紧窄处自动回退紧凑拉直），减少多余“倒车→前进→再倒车”；（5）修复抬具态 `measureCorner` 静态回退、`planBlockedStart` 微弯兼容（`<= 5°` 出边、`<= 6° / <= 0.5 m` 缓弯）、`tryPlanBlockedEntry` 诊断日志与前向恢复第 2 次避果重试保留满额拉直段并缓存 `corner.ignoreFruit`（配套 `CpCornerApproach` 长牵引 `<= 3 m` 离散化余量）；（6）为 `startPathfindingToNextWaypoint` 与 `startConnectingPath` 增加 `3,500–18,000` / `5 ms` / `3 s` 寻路预算与失败后 `rejoinAt` 顺延入线，并完善 `CpRigSweep` 行人/静态/动态物体分类及 `ensureHelperNode` 存活校验。已通过全仓 327 Lua 5.1 编译、62 XML + 6 I3D 解析、595 引用核对、4×688 翻译校验、45/45 Windows 原生离线测试（1 项 POSIX-only 跳过）；新包 `FS25_Courseplay.zip`（388 文件、4,204,158 字节）SHA-256 `4D6ADA1BCBF6684E611D7AC8F6CDB78E3CCDB5ACB02604D97A2918C516B65B03`（已备份至 `out/4D6ADA1B/`，所有历史备份与游戏目录均未动）。后续 21:24–21:25 41 号田实测暴露的首角退回圆弧问题见第 2 节。
- **2026-12-13 · `27FB632E` 物理借道与落具工作面权限解耦、短牵引倒车步长修正及全机型兼容扩展。** 针对 `4D6ADA1B` 在 21:24–21:25 41 号田实测暴露的首角 `19..34` 退回圆弧回归（`denied outgoing scope=2` / `corner outgoing scope`），同步补全收割机/青贮机、反向挂载机具与 90° 侧向作业模块化载具的通用支持，共修改 12 个运行文件并扩充 1 个持久回归测试（`CpSmartTurnEntry`、`HeadlandTurnCheck`、`CpFieldArcController`、`CpFieldRouteCheck`、`CpArcWorkCheck`、`AITurn`、`WorkStartHandler`、`AIDriveStrategyFieldWorkCourse`、`CpCornerApproach`、`CpActiveWorkAreas`、`CpHeadlandPlanner`、`CpRigSweep` 及 `tests/fieldwork_island_and_transfer.lua`）：（1）在路线生成预检（`CpFieldRouteCheck:previewEntry` + `CpArcWorkCheck.workAllowed(..., allowFolded)` 覆盖折叠与展开）、运行时净空预检（补齐 `checkCornerClearance` 透传 `allowed`）与实时转角选点/停机/受阻落具（`CpFieldArcController:makeLowerContactCheck` + `CpHeadlandTurnCheck:checkLowerPose` + `CpSmartTurnEntry.select`/`stopped` + `AITurn:acceptBlockedEntry`）全链路强制校验候选最终落具停机位的工作面接触权限（`verifyLoweringContact` + `contactMargin = 0.30 m`），实现“抬起机架/运输轮借道邻田平地”与“真实工作面合规落具”的通用解耦；（2）收紧 `CpFieldRouteCheck:move` 倒车仿真步长至 `min(0.35, axleLength / 6)` 并同步 `headlandRisk` 前拉距离及紧窄紧凑回退，消除短牵引倒车离散偏航误拒；（3）在 `WorkStartHandler:init` 与 `AIDriveStrategyFieldWorkCourse`（`WAITING_FOR_LOWER`/`beginWorkAtWaypoint`）豁免 `AIDriveStrategyCombineCourse` 耕作类严格对齐卡死；新增 `WorkStartHandler.getWorkingHeadingError`/`getWorkingHeadingWorld`（`|rawYaw| > 45°` 时按真实 `leftMarker..rightMarker` 工作条法线定航向，保持斜拉犁与弯折拖挂 3° 硬拦）、`CpActiveWorkAreas` 90° 垂直标记直线校验、`CpHeadlandPlanner` `projectedBoundsZ` 2D 投影及 `CpRigSweep` 欧氏 `axleLength` 与 `reset()` 空值防护。已通过全仓 327 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验及 45/45 Windows 原生离线测试（1 项 POSIX-only 跳过；新增 6 类农具形态邻田尖角矩阵与全机型兼容矩阵）；新包 `FS25_Courseplay.zip`（388 文件、4,208,101 字节）SHA-256 `27FB632E2D1EC9459B513FE03DC282DEDD06F40DF8B3A5C1B985DBC3FB180958`（已备份至 `out/27FB632E/`，所有历史备份与游戏目录均未动）。后续 21:59–22:19 41 号田实测及发现见第 2 节。
- **2026-12-13 · `71D2B5DB` 圆角晚入弯外甩与逐级回退、绕电线杆大弧与岛边夹缝修复、缓弯平顺调速、倒车解限与玩家快速恢复及默认逆时针。** 针对 `27FB632E` 在 21:59–22:19 41 号田 20 分钟实测暴露的五项问题，修改 15 个运行/配置文件并扩充 1 个持久回归测试（`CpArcWorkCheck`、`CpFieldArcController`、`Headland`、`Island`、`FieldworkContext`、`CourseGeneratorInterface`、`FieldworkCourse`、`FieldworkCourseMultiVehicle`、`CpFieldBoundaryGuard`、`AITurn`、`AIDriveStrategyFieldWorkCourse`、`CpRigSweep`、`CpFieldMotionGuard`、`CpHeadlandPlanner`、`config/CourseGeneratorSettingsSetup.xml` 及 `tests/fieldwork_island_and_transfer.lua`）：（1）圆角升级为“晚入弯 + 往外甩拐大弯”并接入 `100/75/50/25%` 逐级最大安全外甩（路边树挡住全额时保留最大安全部分外甩且不屏蔽基础 `tightTurnOffset`），修复短弦/内凹弯自锁 `correction too tight`；（2）`Island` 结合最小转弯半径与牵引内轮差撑开绕岛大弧、取消电线杆微岛 360° 死圈并补齐草火扩圈倒角差额，`CpFieldBoundaryGuard` 打通非 `strict` 模式下自家真耕地落入 1 m 粗岛缘 2 m 夹缝的误报 `scope`（严守 `strict`/邻田/非田岛屿与实体防撞）；（3）修正 `findBends` 线性半径阈值与 `< 15°` 微折线过滤，重构 `limitSpeed()` 消除后台扫描急刹与 `direct`/弯后慢爬；（4）解开倒车 4 km/h 硬限速与 `turnSpeed` 误封顶，按舒适制动曲线平滑减速至 1 km/h，同时区分 `PLAYER` 行人礼让并在玩家离开安全区后即刻解除礼让起步（交通车保持 3 s 缓冲）；（5）`headlandClockwise` 默认改为逆时针 `false`（兼容旧存档已保存配置）。已通过全仓 327 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验及 45/45 Windows 原生离线测试（1 项 POSIX-only 跳过；`fieldwork_island_and_transfer.lua` 扩展至 12 大组）；新包 `FS25_Courseplay.zip`（388 文件、4,212,179 字节）SHA-256 `71D2B5DB977136BD2EE04E7622A615C53138589B0F298A970A285737E629E8EA`（已备份至 `out/71D2B5DB/`，所有历史备份与游戏目录均未动）。后续 23:03 41 号田生成路线复查发现见第 2 节。
- **2026-12-13 · `08DC1BBB` 全机型/全岛形通用曲率绕岛大弧与首圈绕岛、四圈尖角预算保底、2D/3D 圆角大弯所见即所得与状态栏提示。** 针对 `71D2B5DB` 在 23:03 41 号田生成路线复查中暴露的四项问题及跨车型/跨岛形通用性要求，修改 8 个运行文件并扩充 1 个持久回归测试（`Island`、`WaypointAttributes`、`AIDriveStrategyFieldWorkCourse`、`CpFieldRouteCheck`、`Headland`、`CoursePlot`、`CourseDisplay`、`CpCourseGeneratorFrame` 及 `tests/fieldwork_island_and_transfer.lua`）：（1）`Island:generateHeadlands` 改按 `innerPoly` 半权局部曲率窗口、实时幅宽、最小转弯半径与牵引臂长通用生成绕岛轨迹（紧凑圆岛精确按 `rImpl = max(rWork, rBoundary + W/2)` 与牵引内轮差推算外圈，长条/不规则岛直边紧贴 `W/2` 仅弯头平滑外甩），安全外圈放得下时恢复 `canCircleSmallIsland() == true` 让首趟绕岛一整圈完整覆盖南北分叉三角区，并通过 `WaypointAttributes.islandBypassWidened` 让运行期 `calculateTightTurnOffset` 绝不双重叠加外偏；（2）`Headland:evaluateBend` 对外凸急弯优先评估 `chooseCorner` 避免先跑 4 档圆角耗光预算，`CpFieldRouteCheck` 扩容基础预算并新增 `beginHeadlandPass()` 逐圈保底，确保第 4 圈及多圈地头全部尖角不退化；（3）`Headland` 为保留圆角的安全部分外甩写入 `cpPreviewOffset`（`previewOffsets` 仅在结构断裂/冲突时清除，不因 `cpPreviewUncertain` 误删），`CoursePlot`（2D 地图/HUD/覆盖图）与 `CourseDisplay`（3D 地面路线，课程编辑器除外）直接按 `cpPreviewOffset` / 实时 `course.workCurve` 所见即所得绘制大弯，底层 `Waypoint.x/z` 保持原工作中心零双重偏移；（4）`CpCourseGeneratorFrame` 将生成成功后的常规预演/转向复核提示统一改走底部 `addStatusMessage` 状态栏，仅生成失败或全田硬阻断才弹窗。已通过全仓 327 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验及 45/45 Windows 原生离线测试（1 项 POSIX-only 跳过；`fieldwork_island_and_transfer.lua` 扩展至 15 大组含 4 车型 × 3 岛形通用矩阵）；新包 `FS25_Courseplay.zip`（388 文件、4,214,812 字节）SHA-256 `08DC1BBBE85DE54DDD148BBB178EFB077B64533C78DE9706803225DD4459146E`（已备份至 `out/08DC1BBB/`，所有历史备份与游戏目录均未动）。后续 23:47–00:10 41 号田实测发现见第 2 节。
- **2026-12-14 · `26E5F692` 收尾阻力防卡死、日志 `%` 崩溃修复与真几何大弧内缝保护、PCA 光滑圆岛与解析 $C^1$ 相切进出及定向回正。** 针对 `08DC1BBB` 在 12-13 23:47–12-14 00:10 41 号田实测暴露的四项问题，修改 15 个运行文件并新增/更新 2 个持久回归测试（`WorkEndHandler`、`CpUtil`、`CpArcWorkCheck`、`CpFieldArcController`、`Headland`、`Island`、`CourseGeneratorInterface`、`WaypointAttributes`、`AIDriveStrategyFieldWorkCourse`、`Polyline`、`FieldworkCourseHelper`、`FieldworkCourse`、`Block`、`Center`、`Row` 及新增 `tests/fieldwork_smooth_turns_and_islands.lua`、更新 `tests/fieldwork_island_and_transfer.lua`）：（1）`WorkEndHandler:raiseImplementsAsNeeded` 为受保护收尾新增 `min(turnSpeed, 2.5) km/h` 最低蠕行速度与 `0.10 m` 精确刹停（完整保留 `0.13 m` 滑行实时交接窗口），并在距限位 `<= max(0.60, 0.08 × workWidth)` 且排除冻结/礼让/运动守卫阻挡/近距传感器停机时监测 `< 0.6 km/h` 停滞 `>= 1,000 ms` 即平稳刹停抬具并按中断登记；（2）修复 `CpUtil.internalPrint` 单参预格式化日志含 `%` 时二次 `string.format` 崩溃，重构 `CpArcWorkCheck.compensate` 为真几何晚入弯恒定安全大弧（`Rw >= 1.06 × R`）与早回直道（入弯前严格零偏移，回退分支曲率封顶），新增 `info.innerMissing` 并在 `CpFieldArcController`/`Headland` `{1.0, 0.8, 0.6, 0.4, 0.25}` 档位上强制 `candInner <= directInner`；（3）`Island:generateHeadlands` 改用 0.5 m 均匀边界采样的 PCA 最小外接矩形与圆度判形，经 `CourseGeneratorInterface` 透传真实 `axleLength`/`hitchLength` 按两体挂点-车轴运动学（`effTow = sqrt(max(0, a^2 - h^2))`）为紧凑圆岛输出光滑正圆（9 m 长牵引电线杆收紧至光滑 `~10.0 m`），为长条岛做曲率窗 + `SplineHelper.smooth` 顺滑；（4）`Polyline:goAround` 及地头/中心绕岛全链路透传 `guardPolygon = innerPoly` 跳过未侵入内圈的擦边误绕行，对圆岛构造解析 $C^1$ 相切入出圆角（不打外扩标记），并对圆岛主弧持久化带转向符号的 `islandBypassWidenedTurn`，使 `AIDriveStrategyFieldWorkCourse:calculateTightTurnOffset` 仅抑止同向绕圈而在反向并线与进出圆角恢复正常纠偏。已通过全仓 328 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验及 46/46 Windows 原生离线测试（1 项 POSIX-only 跳过；含新增 264 组跨机型/跨弯角/跨岛形大矩阵回归）；原包已归档至 `out/26E5F692/`（SHA-256 `26E5F692FF69D8755F2DA5685E2099DBF30C2035CF78E620606782E24DA462B5`）。上线前针对 `08DC1BBB` 00:33–00:55 四圈地头复查结果在 `ACB3B43E` 合入两项补充修复。
- **2026-12-14 · `ACB3B43E` 内凹同心大弧临界阻尼 $C^1$ 外扩、大半径断崖消除与路边障碍外圈直角预检加固。** 在完整保留 `26E5F692` 四项修复基础上，针对 `08DC1BBB` 00:33–00:55 跑完 4 圈地头后的截图与日志审计暴露的两处漏耕隐患，修改 5 个运行文件并扩充 1 个持久大矩阵测试（`CpArcWorkCheck`、`CpFieldArcController`、`Headland`、`CpFieldRouteCheck`、`CpSmartTurnEntry` 及 `tests/fieldwork_smooth_turns_and_islands.lua`）：（1）在 `Headland` 与 `CpFieldArcController` 标记弯道凹凸性 `path.convex` 与真实两体有效牵引臂 `path.effTow`，将整弯半径上限从 `max(2.5×R, 3.0×tow)` 放宽至 `max(3.5×R, 5.5×tow)` 消除同心第 4/5 圈断崖归零（保持 `< 15°` 微折线与圈间重叠自然过滤）；`CpArcWorkCheck.compensate` 仅对 `convex ~= false` 且 `R <= 1.35×minRadius` 的外凸紧圆角启用延迟入弯缩弧，对所有内凹弯与大半径同心弧采用按局部曲率余量定标的临界阻尼 $C^1$ 同心外扩圆弧 + 平滑抛物线顶段 + `ease` 回正，使 4 圈同心内凹弯在 `scale = 1.0` 下零内缝破损、相邻圈间连续扫掠 `0.00 m` 夹缝；（2）`CpFieldRouteCheck:previewEntry` 新增 `cornerGeomOverlap` 保守核算来向已耕带对出弯全横带的覆盖前缀（`earlyLift`/中断缩短自动扣减、耗材与未核实折叠严禁计入），并在单次 `CpSmartTurnEntry.select(..., maxTotal, allowance)` 扫掠中（`CpSmartTurnEntry.select` 新增可选 `softMaximum` 防止原本满足零缺口的停机被额外 `contactMargin` 推超限）对接运行期有界固定障碍小缺口上限 `maxBlockedExcess`，让路边有树的外圈直角直接保持贴边 `full corner pending review`；同步在 `Headland:chooseCorner` 的 `trim` 中计入 `0.5×(tow + W/2)×sin|turn|` 切线放大项将斜肩总内移严控在 `<= 0.5 m`。已通过全仓 328 Lua 5.1 静态编译、62 XML + 6 I3D 解析、595 引用大小写核对、4×688 翻译校验及 46/46 Windows 原生离线测试（1 项 POSIX-only 跳过；`fieldwork_smooth_turns_and_islands.lua` 扩展至 6 大机制共 398 组跨机型/跨弯角/跨岛形场景，含 4 圈同心弯连续扫掠 0 缺口与 70 组路边障碍外角回归）；新包 `FS25_Courseplay.zip`（388 文件、4,223,839 字节）SHA-256 `ACB3B43E75B563C80EFCBCFF00C4E260B3078141F1708D513E85879FC95D6CD7`（已备份至 `out/ACB3B43E/`，所有历史备份与游戏目录均未动）。尚待独立验收与真实 FS25 41 号田实机复测。
<!-- cp-history:end -->

<!-- cp-handoff:end -->

<a id="upstream"></a>
## 上游说明与官方资源

以下保留上游的发行链接、帮助、教程、问题反馈和支持渠道。徽章显示上游发布状态。本分支本地交付包请按上文的文件名和 SHA-256 识别。

[![ModHub Release](https://img.shields.io/badge/dynamic/xml?color=blue&style=flat-square&label=Modhub+Release&prefix=v&query=%2F%2Fdiv%5B%40class%3D'table-row'%5D%5Bdiv%5B%40class%3D'table-cell'%5D%2Fb%5Btext()%3D'Version'%5D%5D%2Fdiv%5B%40class%3D'table-cell'%5D%5B2%5D&url=https%3A%2F%2Fwww.farming-simulator.com%2Fmod.php%3Flang%3Dde%26country%3Dde%26mod_id%3D331515%26title%3Dfs2025)](https://www.farming-simulator.com/mod.php?mod_id=331515&title=fs2025)
[![GitHub Release (latest by date including pre-releases)](https://img.shields.io/github/v/release/Courseplay/Courseplay_FS25?include_prereleases&style=flat-square&label=GitHub+Release)](https://github.com/Courseplay/Courseplay_FS25/releases/latest)
[![GitHub Release Downloads (by Asset)](https://img.shields.io/github/downloads-pre/Courseplay/Courseplay_FS25/latest/FS25_Courseplay.zip?style=flat-square)](https://github.com/Courseplay/Courseplay_FS25/releases/latest/download/FS25_Courseplay.zip)
[![GitHub Issues](https://img.shields.io/github/issues/Courseplay/Courseplay_FS25?style=flat-square)](https://github.com/Courseplay/Courseplay_FS25/issues)

**[Download the latest developer version](https://github.com/Courseplay/Courseplay_FS25/releases/latest)** (the file FS25_Courseplay.zip).

**[Courseplay Website](https://courseplay.github.io/CourseplayHelpFS25/)**


This and the Giants ModHub is the **only official source for Courseplay**, if you see it anywhere else, it's a scam.

## Tutorials

German Tutorial by Mario Hirschfeld: https://www.youtube.com/playlist?list=PL-UvOFIL55_jXAy6UkVJuLOD5DWKLuzIm

English Tutorial by Argsy Gaming: https://www.youtube.com/playlist?list=PLFh-GZbaG02w9uLl_qroCi6uVI0LDXrD1

Courseplay functions are also documented on our [website](https://courseplay.github.io/CourseplayHelpFS25/) and in the in-game Courseplay menu.

<img width="1920" height="1200" alt="Courseplay Website" src="https://github.com/user-attachments/assets/52a82a7e-ca9d-40ae-9443-f60c7cbeebe4" />

## Developer version

Please be aware you're using a developer version, which may and will contain errors, bugs, mistakes and unfinished code. Chances are you computer will explode when using it. Twice. If you have no idea what "beta", "alpha", or "developer" means and entails, steer clear. The Courseplay team will not take any responsibility for crop destroyed, savegames deleted or baby pandas killed.

You have been warned.

If you're still ok with this, please remember to post possible issues that you find in the developer version. That's the only way we can find sources of error and fix them.
Be as specific as possible:

* tell us the version number
* only use the vehicles necessary, not 10 other ones at a time
* which vehicles are involved, what is the intended action?
* Post! The! Log! to [Gist](https://gist.github.com/) or [PasteBin](http://pastebin.com/)
* For more details on how to post a proper bug report, visit our [Wiki](https://github.com/Courseplay/Courseplay_FS25/wiki)


## Help Us Out

We work long, hard, in our own free time at developing and improving Courseplay. If you like the project, show us your undying love:

[![paypal](https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif)](https://www.paypal.com/cgi-bin/webscr?cmd=_donations&business=7PDM2P6HQ5D56&item_name=Promote+the+development+of+Courseplay&currency_code=EUR&source=url)

<a href="https://www.buymeacoffee.com/courseplay" target="_blank"><img src="https://cdn.buymeacoffee.com/buttons/v2/default-yellow.png" alt="Buy Me A Coffee" style="height: 60px !important;width: 217px !important;" ></a>
