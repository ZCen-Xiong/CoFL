# CoF-M 手册历史版本（2026-12-04 精简前原文）

> 本文件是 2026-12-04 精简手册前 `docs/cof-m-guide.md` 的完整原文，只作历史记录，不再更新。其中的命令可能引用已退役的模块或已删除的目录（例如 `cofm_execution_reproduce`、`mp3d-gap-065-test`），不是当前运行入口。当前用法见 [CoF-M 手册](cof-m-guide.md)，清理记录见 `artifacts/cof-m/maintenance/`。


## 弦线流场与连通走廊选线（2026-12-04 11:30 → 14:00 JST）

研究目录 `artifacts/cof-m/chord-flow-20261204/`（README 含规则、决策日志、结果与归因）。冻结权重与冻结 100 条队列，未训练；
沿用 0 接触授权（真值否决、规划器测量检查与审计用 0，网络 2 cm 训练净空不变），AGENTS.md 未改。

规则（用户 11:30 确认）：双终端目标 g ± 0.40 n，左端只用 L 场、右端只用 R 场；开放回看（当前帧＋本次运行全部历史帧，
被看见即有流场，从未看见不外推）；1 cm 连续截面，两端各有流场且弦线每 1 cm 都有流场；从最后截面两端各积分到自己的终端目标
或流场中断；配对弦线同样不能断；位置跟踪、看见变窄即收缩、60 cm 钳位。

开发组证据决定的命名实现选择（最终配置 `cflow_dp_m10`）：
- 连通走廊搜索：1 cm 栅格流场支持上，(位置, 偏移) 截面合格即两端与弦线全有流场；中点每 1 cm 最多横移 2 cm 的可达性传播，
  链终点为最远可达位置（取离目标线最近的中点再回溯）。替换"离上一中点最近"的贪心链——贪心链贴着直线目标方向，
  一端碰到柱子、墙端或家具块就停，而旁边有绕过去的 W 宽走廊。
- 跟踪参考 = 端点到积分起点的走廊链＋等弧长配对的 L/R 曲线；中线按弧长索引，进度沿追踪方向计；前视 0.10 m。
- 规划器测量扫掠留 1 cm 余量（真值否决与审计仍为 0）。

结果（完整 100 条，本研究第 1 次 test 评估，success = COG 在声明开口内穿过并到达）：

| 组 | 全部 | train | val | test | 平面口径 全部/test | 真值否决 |
|---|---|---|---|---|---|---|
| cflow_dp_m10（最终） | 25 | 13/65 | 7/8 | 5/27 | 23 / 5 | 31 |
| cflow_dp_m10_single | 28 | 16 | 7 | 5 | 25 / 5 | 30 |
| cflow_dp_m10_h8 | 15 | 9 | 3 | 3 | 13 / 3 | 19 |
| cflow_dp（无余量） | 9 | 4 | 5 | 0 | 8 / 0 | 73 |
| cflow（用户路线初版，贪心链） | 5 | 2 | 3 | 0 | 4 / 0 | 50 |
| cflow_dp_m10_teacher_oracle | 28 | 15 | 7 | 6 | 26 / 6 | 0 |

门槛（≥60/100，test ≥14/27）未达到；12 组审计均 0 错误、无穿透。test 成功 5 条覆盖 3 个去重门洞。
归因：走廊搜索 +20/−0（对 cflow），1 cm 余量 +16/−0（对 cflow_dp），全部帧回看 +14/−4（对 8 帧），
双终端目标在走廊搜索下无增益（单目标 +4/−1）；teacher 仅高 3 条，网络不是主要瓶颈。
余下失败主要是端点旋翼（相机 ±90° 外）碰到测量地图里没有的障碍；规划侧余量、十字前后检查、全帧测量图和"已见端点"检查在开发组均无增益。

复现（已激活 cofl-navigation，仓库根目录）：

```bash
bash artifacts/cof-m/chord-flow-20261204/reproduce.sh tests     # 合成测试 32 项
bash artifacts/cof-m/chord-flow-20261204/reproduce.sh dev       # 18 条开发组各变体
bash artifacts/cof-m/chord-flow-20261204/reproduce.sh trval     # 73 条选型
bash artifacts/cof-m/chord-flow-20261204/reproduce.sh final     # 锁定后 100 条（校验 preregistration.sha256）
bash artifacts/cof-m/chord-flow-20261204/reproduce.sh report    # report.json、routes.csv
```

## 连续截面选线、0 接触与端点起点（2026-12-03 23:00 → 12-04 10:00 JST）

本轮冻结网络和权重，没有训练，没有重生成数据。复用冻结的 100 条路线，划分 65/8/27，旧结果保留。研究目录为 [contiguous-section-20261204](../artifacts/cof-m/contiguous-section-20261204/)，决策日志在其 [README](../artifacts/cof-m/contiguous-section-20261204/README.md)，汇总见 [report.json](../artifacts/cof-m/contiguous-section-20261204/report.json)，逐路线结果见 [routes.csv](../artifacts/cof-m/contiguous-section-20261204/routes.csv)。

**本轮用户授权（只写在研究目录，AGENTS.md 未改）。** 机身允许以 0 距离接触墙面（柔性机身），不允许穿透。真值否决、规划器深度图检查和审计都用 0 替代 2 cm；网络训练用的 2 cm 质点净空不变。报告同时给出逐路线最小整机净空和低于 2 cm 的已执行子步数。

**规则与组。** 所有组都用双目标场（目标两侧 ±0.4 m）、8 帧历史、在起点后方渲染 8 帧起步历史（每 4 cm 一帧），能安全转身时让 Arm1 朝向目标（100 条中 93 条应用），收缩下限 60 cm（夹到 60 cm 后继续走）。
- `contig`（用户主规则，[contiguous_section.py](../src/cofl/planning/contiguous_section.py)）：从实际端点截面起，沿 COG→目标每 1 cm 找间距等于实际跨度、两端都有当前帧或历史帧支持的点对，链必须连续，在最后一个合格截面积分，看到收窄即按速率收缩。
- 实现选择：中点每 1 cm 最多移动 2 cm；链末端两端积分不足 10 步时沿链回退，最多 0.30 m；链到达目标截面时持宽沿链中线前进；终点 0.45 m 内持宽接近；瓶颈追踪。
- 对照：`contig_single`（单目标）；`contig_2cm`（阈值 0 vs 2 cm）；`hist8_c0` / `hist8_c0_align`（12-03 的端点起点 twin_history_pre_8 在 0 阈值重跑，不对齐 / 对齐）；`first80_c0_align`（首个 80 cm 截面）；`contig_teacher_oracle`（PointTeacher 场＋真值地图，特权诊断）。

**选型。** 只在开发组（18 条）和 train+validation（73 条）上选型，规则在看到 test 之前写定（[selection-rule.md](../artifacts/cof-m/contiguous-section-20261204/selection-rule.md)）。73 条上 success_cog 依次为：`hist8_c0_align` 9，`hist8_c0` 8，`hist8_c0_m10` 8，`contig_m10` 5，`contig_cf_m10` 5，`contig` 4。选定 `hist8_c0_align`，00:00 锁定 [preregistration.json](../artifacts/cof-m/contiguous-section-20261204/preregistration.json)，源码哈希存档在 `source-at-formal-launch/`。本研究 test 只评估了这一次。

**结果（100 条，37 个去重门洞，test 9 个）。** success_cog 指 COG 在声明开口内穿过平面并到达目标；plane 为旧口径，要求 9 部件先全在面前、后全在面后。

| 组 | cog 全部 | train | val | test | plane（全部 / test） | 真值否决 | <2 cm 子步 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `hist8_c0_align`（最终） | 11 | 6/65 | 3/8 | 2/27 | 6 / 0 | 43 | 437/5710 |
| `contig`（用户主组） | 4 | 2 | 2 | 0 | 3 / 0 | 55 | 533/4990 |
| `contig_single` | 4 | 2 | 2 | 0 | 3 / 0 | 54 | 547/4605 |
| `contig_2cm` | 3 | 1 | 2 | 0 | 3 / 0 | 50 | 0/4000 |
| `hist8_c0` | 10 | 5 | 3 | 2/27 | 7 / 1 | 39 | 262/5020 |
| `first80_c0_align` | 6 | 3 | 3 | 0 | 5 / 0 | 30 | 267/5465 |
| `contig_teacher_oracle` | 6 | 3 | 3 | 0 | 5 / 0 | 15 | 579/4000 |

- 门槛（≥60/100、test ≥14/27、审计全过）：没有达到。七组独立审计都是 0 验证错误，所有已执行子步的整机下界都 ≥0，没有穿透。
- test 首次出现穿口并到达：两条都是同一门洞 sKLMLpTHeUy:03 的两个起始变体，最小净空 13–14 mm。其目标只在平面后 0.56 m，到达时机身后部仍压在平面上，所以旧平面口径对最终配置记为 0。
- 归因：
  - 选种：同为对齐＋0 接触时，端点起点比连续截面多 7 条、0 条反向。
  - 阈值：`hist8_c0` 比旧 2 cm 版本多 4 条（含 2 条 test），这 4 条在 2 cm 组都被真值否决，在 0 阈值下各有 11–21 个子步低于 2 cm。
  - 对齐：多 1 条。单目标与双目标的成功集合相同。
  - 增益来自 0 阈值和端点起点，不来自连续截面选种或积分方式。
- 连续截面为什么差（开发组核查）：
  - 两端支持是逐端检查的，train 路线的选中截面常常跨在柱子或墙端两侧（9 条中 8 条）。
  - 链在可见支持的边界结束，从那里积分出的只是短桩。
  - 点质量场（网络和 teacher 都一样）在 0.6 m 内几乎直指目标。
  - 结果是机身停在门前 0.5–1.0 m，仍保持起点时的横向偏差。这类路线的门在侧面，需要先横移。
- 锁定后的事后特权诊断：最终配置换成 PointTeacher 场＋真值地图（`hist8_c0_align_teacher_oracle`），结果 8/100、test 0/27，没有超过冻结网络的 11/100。瓶颈在规划/执行规则，不在网络。
- 只在开发组运行、没有进入正式组的变体：5/10 mm 规划余量、整链回退、流线扫描轴、截面弦线无障碍、侧向让行。它们把否决换成了执行前停车，train 开发路线仍为 0/10。各变体的理由和证据见决策日志。
- 未运行：连续规则的历史帧数选择（contig_n*）、变体的两两叠加、端点起点的 teacher 版本。

视频：[test 成功](../artifacts/cof-m/contiguous-section-20261204/videos/test-success-0533-var-01-hist8_c0_align.mp4)，[0241-var-01（连续截面）](../artifacts/cof-m/contiguous-section-20261204/videos/replay-0241-var-01-contig.mp4)，[0142-var-01（连续截面，第 13 拍 −1.2 mm 否决）](../artifacts/cof-m/contiguous-section-20261204/videos/replay-0142-var-01-contig.mp4)，以及各组目录里审计生成的 success/failure 视频。合成验证（直线、对称收束门、偏置门、门后宽敞）见 [synthetic-validation.json](../artifacts/cof-m/contiguous-section-20261204/synthetic-validation.json)，与 Matterport3D 闭环分开报告。

```bash
bash artifacts/cof-m/contiguous-section-20261204/reproduce.sh tests
bash artifacts/cof-m/contiguous-section-20261204/reproduce.sh dev contig hist8_c0_align
bash artifacts/cof-m/contiguous-section-20261204/reproduce.sh final     # 检查预注册哈希后运行 7 组
bash artifacts/cof-m/contiguous-section-20261204/reproduce.sh report
```

## 首截面双端点选线与持宽跟踪（2026-12-03，14:00 JST 截止）

本轮冻结网络和权重，没有训练。复用冻结的 100 条路线（14 屋，train/validation/历史 test 为 65/8/27），使用同一权重，旧结果保留。研究目录为 [dual-endpoint-20261203](../artifacts/cof-m/dual-endpoint-20261203/)，汇总见 [report.json](../artifacts/cof-m/dual-endpoint-20261203/report.json)，逐路线结果见 [routes.csv](../artifacts/cof-m/dual-endpoint-20261203/routes.csv)。

**规则。** 主方法 `dual`（[dual_endpoint_tracking.py](../src/cofl/planning/dual_endpoint_tracking.py)）的规则按用户要求分为两层：
- 用户规定：每 0.2 秒做一次首合格垂线选点，跨度取实际 Arm2/4 外跨度，同一垂线上取中点最近的一对。两端各自用 CoFL-S 归一化欧拉积分（100 步，基础步长 0.01，时间缩放 bias 0.2、power 10），每端在最后一个有深度支持的点停止，不外推。短段位移搬到实际端点。来得及时持宽，必须收时取收缩最少的参考。
- 实现选择：等弧长配对优先；持宽与收束都用固定距离的实测表面预看（当前跨度收到 60 cm 所需行程加一拍）；执行步长可比"速度 × 0.2 s"多 25%（`stride_growth`）。若按字面取 1.0，运动学代理只会越走越慢。
- 失败归因：按最远到达的阶段，分为选点、积分支持、无前进、逆解、速率、实测碰撞和真值否决。

**正式组。** 10:55 JST 预注册了配置和门槛（[preregistration.json](../artifacts/cof-m/dual-endpoint-20261203/preregistration.json)），门槛为 ≥60/100 穿口、历史 test ≥14/27。各组都在 `dual` 的基础上只改一项，每组都完整跑了 100 条：

| 组 | 单项改动 | 安全穿口 | 安全到达 | 历史 test 穿口 | 真值否决 |
| --- | --- | --- | --- | --- | --- |
| `dual` | 主方案 | 2 | 0 | 0/27 | 35 |
| `dual_literal_stride` | 步长按字面不增长 | 2 | 0 | 0/27 | 33 |
| `dual_margin` | 实测净空 3 cm | 2 | 0 | 0/27 | 16 |
| `dual_next_section` | 首截面无法形成参考时跳更远截面（变体） | 2 | 0 | 0/27 | 71 |
| `dual_old_integral` | 旧同步积分（归因：积分） | 2 | 0 | 0/27 | 57 |
| `dual_old_seeds` | 旧格点选点（归因：选点） | 2 | 0 | 0/27 | 45 |

各组的 2 条穿口都是同一验证门洞 EDJbREhghzL:01 的两个起始变体，没有达到门槛。独立审计复算了全部已执行子步的 9 实体扫掠，主方案 4,890 个子步全部 ≥2 cm，0 个校验错误。`dual_next_section` 的审计问题全部是设计内的"更近处有截面"核对。在所有组里，实际跨度都没有在任何一拍超过该拍的起点跨度。70→96 cm 复盘路线（0225 var-01）在新规则下全程保持 70.0 cm，第 7 拍因侧向盲区被否决。

**归因。** 六组的穿口路线集合完全相同，所以选点和积分方式都不改变结果。与 12-02 主方案（`transverse`，0/100）相比多出的 2 条，与 12-02 持宽变体 A 相同，来自执行接续中的持宽。

**瓶颈。**
- 主方案的终止原因：积分支持 37（32 条有一端距深度表面不到 3 cm，均为一端 0 步），真值否决 35，实测碰撞 13，无合格截面 14。
- 35 次否决中，13 个障碍从未进入相机 90° 视野，17 个从未出现在深度里；卡在 rotor_1 的 14 次、rotor_2/4 的 19 次。实测栅格与真值扫描面在 2 cm 阈值处还有毫米级差异，`dual_margin` 把否决降到 16 次，但穿口不变。
- 离目标不足约 0.4 m 时，按规则已没有合格截面，因此所有组的到达都是 0。

**特权诊断与事后探索（不参与门槛）。**
- `dual_teacher` 只把场换成 PointTeacher，结果 0/100。`dual_teacher_full` 再改为全域查询，仍为 0/100。`dual_teacher_oracle` 再把规划安全检查换成真值扫描面，得到 1/100。网络并不是瓶颈。
- `station` 在 11:13 另行锁定（[preregistration-station.json](../artifacts/cof-m/dual-endpoint-20261203/preregistration-station.json)）。它把两条曲线读成随截面变化的宽度 W(s)，按收缩速率预判跨度，COG 追踪中线，并加了终点持宽接管。冻结网络下为 1/100、到达 0、test 0/27；完美感知上界 `station_teacher_oracle` 为 7/100 穿口、3 到达，覆盖 4 个门洞。
- 只在开发组 18 条上运行的变体 `dual_free_seed`（端点离实测表面 ≥2 cm），积分失败 10→7、否决 5→8，穿口仍为 2/18。
- 未运行的组合：各单项的叠加、`station` 加 3 cm 余量、"未知即障碍"策略。按侧向盲区的几何推算，"未知即障碍"会让机体从起步就无法移动。

**结论边界。** 在单帧前向 RGB-D 下，新规则不能让完整 AMB 安全穿缝。即使给出完美感知，这套规则的上界也只有个位数。合成直线、对称收束（70 cm 开口）和不对称绕障的结果见 [synthetic-validation.json](../artifacts/cof-m/dual-endpoint-20261203/synthetic-validation.json)，只验证执行链路，与 Matterport3D 闭环分开报告。视频：[主方案穿口](../artifacts/cof-m/dual-endpoint-20261203/final-dual/dual-success.mp4)、[主方案失败](../artifacts/cof-m/dual-endpoint-20261203/final-dual/dual-failure.mp4)、[复盘路线](../artifacts/cof-m/dual-endpoint-20261203/replay-0225/replay-0225-dual.mp4)、[完美感知上界穿口并到达](../artifacts/cof-m/dual-endpoint-20261203/explore-station_teacher_oracle/station-oracle-success.mp4)。正式组实际使用的源码按预注册哈希存档在 `source-at-formal-launch/`。

```bash
study=artifacts/cof-m/dual-endpoint-20261203
bash $study/reproduce.sh tests
bash $study/reproduce.sh run dual artifacts/cof-m/dual-endpoint-replay '<未来截止时间，ISO-8601，含时区>'
bash $study/reproduce.sh audit artifacts/cof-m/dual-endpoint-replay
bash $study/reproduce.sh report
```

## 从实际端点积分的整机验证

2026-12-02 冻结网络宽搜索研究复查了上轮发生首次收缩的 67 条路线。保持原拍 RGB-D 和反馈位姿，搜索 60–100 cm 的参考间距。在深度确认可见的区域，66 条有可接续且起始间距超过 80 cm 的候选，至少 47 条有一拍仍大于 80 cm 且通过整机扫掠的候选。将查询域扩到完整前向 90° 后，这两项分别为 67 和 48 条。前向扇面的遮挡处是网络预测。最终在冻结的 100 条原始路线中，网络有 3 条完整穿过指定开口，3 条都未到达终点。同条件纯目标对照有另外 2 条穿缝并到达，正式测试上两者仍为 0/27。结果见 [冻结网络宽搜索报告](../artifacts/cof-m/wide-guidance-20261202/report.json)。

2026-12-02 方案 1 的前方选线使用 `cofl.experiments.cofm_forward_endpoint_evaluate`。保持 Arm1 相机和 Arm2/4 端点，每 0.2 秒重选前方参考，由双流线逆解姿态，再从实际反馈限速接续。空场 73 个周期保持 80 cm。固定 100 条路线的真实闭环中，全域 Teacher、实测深度可见 Teacher 和冻结网络分别有 72、66、68 条至少执行一拍，其中曾执行持宽动作的分别为 22、6、4 条。三者均未完成整机穿缝。全域 Teacher 的 RGB-D 按实际执行位姿离线重渲染，后两者使用每拍的新观测。实现约束、逐路线数据和视频见 [方案 1 报告](../artifacts/cof-m/forward-scheme1-20261202/report.json)。

2026-12-02 固定相机沿 Arm1，并用 `--fixed-arm24` 让 Teacher 始终从横向 Arm2/4 实际端点积分。100 条路线的原 PointTeacher 成功 0 条，71 条在门前达到机构收缩极限后仍被流场要求收缩，28 条被整机扫掠校验拒绝。37 个去重门洞的继承宽度中位数 77.1 cm，34 个可测 mesh 开口的中位数 76 cm。固定 Arm1 对正门时，横向外跨度最低 60 cm，加净空需要 64 cm。引入只依赖静态开口几何的二维双平衡线场后，9 条合成路线通过 5 条，100 条 Matterport 路线穿缝并到达 2 条，正式测试仍为 0/27。结果与复现命令见 [固定横轴报告](../artifacts/cof-m/teacher-arm24-20261202/report.json)。

2026-12-01 晚间研究完成了 100 条路线、14 栋房屋的三方闭环对照。35 条来自上一轮，8 条来自新筛出的门洞，57 条为同门洞路线变体。共 37 个去重窄口，train、validation、test 各 65、8、27 条。Teacher 安全穿缝并到达 5/100，旧权重和续训选中权重均为 0/100。两组网络在首帧均无法同时查询一对相对的实际端点。训练从第 76,784 步完整恢复，21:57 JST 保存到第 170,525 步。验证选中第 123,370 步的中途权重。逐路线结果、断点、图像、视频和复现命令见 [百条路线报告](../artifacts/cof-m/endpoint-100-20261201/report.json)。

当前入口为 `cofl.experiments.cofm_actual_endpoint_closed_loop`。每 0.2 秒从实际机体端点开始，同步积分同一个世界系流场，用双端点逆解 COG、yaw、q。所有子步通过 9 个代理实体的扫掠及 2 cm 净空检查后执行。当前运行 B，每帧重新选轴，先试 Arm2/4。积分因场支持或行程失败时可试 Arm1/3。整机校验拒绝动作时停止。两轴跨度跟随同一个 q 的耦合关系。

固定 18 条路线分布在 12 栋房屋。冻结网络与参考地图 PointTeacher 均使用这一执行器。网络读取新位姿 RGB-D，其前向 90° 查询扇面不能同时覆盖一对相对端点。参考 teacher 有完整的二维查询域。碰撞评分采用 15–25 cm 扫描 mesh 高度带，结论限于该仿真代理。

数据集有 20 栋房屋、632 条记录路线和 19,393 帧。闭环路线需另行验证起始整机、指定窄口、通过后空间及连续扫掠。筛选使用的几何参考轨迹只参与资格审查。筛选与运行结果、视频和复现命令保存在 [双端点实验目录](../artifacts/cof-m/actual-endpoint-closed-loop/)。

固定 18 条路线的安全穿缝并到达数为 Teacher 0、冻结网络 0。新增 17 条几何合格路线后，共测试 14 栋房屋的 35 条路线。其中 8 条来自正式 test split。Teacher 成功 2/35，均为 85–110 cm 任务，分别来自 train 和 validation。30 条因整机扫掠净空不足拒绝执行，另 3 条在机构行程及参考场覆盖处终止。网络 0/35，全部在首帧缺少双端点查询支持。本轮未续训。完整指标和可执行命令见 [report.json](../artifacts/cof-m/actual-endpoint-closed-loop/report.json)。

仅用于临时检查的 `test_*.py`、`cofm_*.py` 放在 Git 忽略的 `.cofm-scratch/` 内，用完删除。维护规则见 [AGENTS.md](../AGENTS.md)。

> 2026-12-01 第二轮脚本整理：另退役 26 个不再被当前入口依赖的实验/规划器脚本，以及 7 个对应测试。双端点流线积分、机构逆解、整机碰撞、当前训练和六项历史对照复现入口保留。退役源码已压缩归档，清单见 [script-cleanup manifest](../artifacts/cof-m/maintenance/script-cleanup-20261201/manifest.json)。下文历史命令可能引用退役脚本，不是当前运行入口。后续主方案回到“双端点沿流场积分→机构逆解→整机校验执行”；状态搜索规划器只作为独立对照，其成功不能替代双流线方案验证。

## 2026-12-01 清理后状态

已按新的清理授权删除旧临时产物，释放约 **28.23GB**；项目实际分配空间约 **29.04GB**，其中artifacts约 **18.59GB**。删除72个废弃`cofm*`源文件、54个废弃`test_*`文件，以及3个仅依赖退役实验的孤立仿真原型；保留的同名前缀文件是当前训练、模型、GUI或复现依赖。

20屋有效数据、当前模型及完整断点、最新结果/视频/对照和Studio场景保留。80,179个数据引用逐文件内容哈希全部匹配；88项旧保护输入检查和22项当前核心检查通过，53个保留实验模块导入成功。原AMB耦合几何和当前训练/评估源码签名不变，没有启动训练。

[清理摘要](../artifacts/cof-m/maintenance/cleanup-20261201/summary.json) · [退役源码清单及归档位置](../artifacts/cof-m/maintenance/cleanup-20261201/retired-source-files.json)。完整逐文件删除清单压缩保存在同目录`plan.json.gz`。旧大缓存/未用房屋下载已删除；少量源码和汇总归档用于回溯。历史章节中的旧实验命令不再默认可用，当前维护入口以`cofm_execution_reproduce`的6个stage为准；历史结果的原始哈希对应发布时状态，不代表清理后的工作树。最新稳定入口和当前容量在 [execution-latest.json](../artifacts/cof-m/execution-latest.json)。


## 最新研究结论：2026-12-01 11:00 JST截止

本轮训练、推理和仿真已截止，之后只做缓存审查、保存和交付。当前没有证明神经流场相对几何方法的整体绕障收益；保留旧最佳50228，不自动替换成新候选。完整结果、模型地址/哈希、配置、复现命令和视频从稳定入口 [execution-latest.json](../artifacts/cof-m/execution-latest.json) 查阅。项目专属存储根目录仍见文末100GB存储政策，不需要记每轮实验目录名。

| 同条件主对照：18任务、12屋、A/B共144回合 | 安全到达10cm终点 | 到达且整机穿过指定窄口范围 |
| --- | --- | --- |
| 匹配高度扫描参考地图＋原PointTeacher | 31/36（A14、B17） | 27/36（A12、B15） |
| 单帧RGB-D保守局部建图＋PointTeacher | 0/36 | 0/36 |
| 旧冻结RGB-D神经场＋自身局部地图安全检查 | 0/36 | 0/36 |
| 纯目标负对照＋相同安全检查 | 0/36 | 0/36 |

4回合虽到达，却绕过指定窄口范围，不能算该窄口穿越。单帧方法主要受初始整机/目标观测支持限制，不能把它们的0当作单独网络误差。任务按几何规则提前冻结，9条初始目标距离在训练范围内、9条超出；逐屋、split、距离及继承宽度档结果在JSON/CSV中。旧20屋/60路线原始场、固定7路线、原规划器/v1b/v10及失败证据保留，不与新任务重复计数。 质点控制仅引用上轮单独诊断，不与本轮AMB合并；本轮没有为不合格的新候选再跑质点闭环。

**执行链路。** 原二维质点teacher没有增加q或整机膨胀，仍为2.5cm网格、2cm硬净空、原安全代价。独立v11/v14用实际COG/yaw/q做全机构几何搜索，不是原始双端点流线积分。新v16保留至多6步前缀、逐步重验当前场/地图/反馈，v17增加受限减速，两者在一条训练路线仍失败；v18再允许120/150/180°退让后，该路线成功，且固定4训练＋1验证路线回归5/5。合计6任务、3屋、5训练＋1验证；尚无v18独立测试屋验证，不能推广为所有场景已稳定。B的物理动作规则未改，不把复用的v14结果算新实验。

两轴耦合保持 `e1=e3=0.30+q, e2=e4=0.30-q`，`q∈[-0.10,0.10]m`。碰撞覆盖中央体、4臂、4旋翼包络及扫掠共9实体；body半径9cm、臂半径2.5cm、两轴旋翼半径8.5/10cm。每0.2s按实际状态更新，CG≤0.2m/s、yaw≤0.8rad/s、q≤0.125m/s并保留组合端点速度约束。相机固定body+45°、高20cm，与第一arm固定轴方向一致。它是未用CAD标定的理想二维几何代理，没有惯性/真实飞控，也不渲染AMB自身遮挡。

A的保证仅是COG有限差分速度变化约束，不是物理端点C1。v18六任务共246次COG速度接续检查，最大跳变0.1475m/s；四个真实物理端点共984次速度差分检查，最大跳变0.5077m/s，不能用43次虚拟参考接续的结果宣称真实端点零误差。所有完整几何审计及null/缺失情况保留。

**有依据的短训练。** 全量39,205,812条旧监督中最近查询为23.14cm，而规划器在前方10cm取向量。新建独立近域标签层：训练/验证17屋、544路线、16,707帧、1,061,448点，测试屋排除；复用原固定世界canonical teacher，仅增加5–25cm目标，不改原RGB-D或旧标签，也没有重生成大型数据。隐藏近域点是特权训练目标，不是传感器观测，不加入共同可见时序损失或自由空间地图。

两组从同一76784完整断点恢复，各600更新、6000编码帧、1200窗口；保留原5帧监督、网络和损失，唯一试验项是替换25%的非时序查询槽。实际覆盖14训练屋、402路线、4945个不同帧，原采样顺序/查询RNG和Torch/CUDA随机状态配对一致。纯训练分别94.96/96.59秒，不能把断点累计耗时当本轮耗时。在线W&B服务端均确认finished：[控制组](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/vfpjxl6s)、[近域组](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/7ruz7ric)。

| 三验证屋、同90帧、相同查询 | 控制600 | 近域600 |
| --- | --- | --- |
| 近域方向均值 | 24.43° | 13.63° |
| 近域向量分量RMSE | 0.07177 | 0.03167 |
| 0.2s世界系方向差均值 | 0.6027° | 0.6488° |
| 0.2s世界系向量分量RMSE | 0.002359 | 0.002566 |

局部拟合改善，但0.2/0.4/0.8s一致性未通过事前固定保护条件，所以不选新权重。18新任务上，近域组全域方向均值22.35°，控制组20.78°；共同乐观地图支持区域内，地图11.05°、旧最佳20.71°、近域组21.56°。这个地图把未知假设为可通行，不能称实测自由空间；保守共同支持为空时保留null。原floor标签与15–25cm mesh扫描参考不同，也不能把全部差异归因于感知或网络。

在一屋两条训练路线、额外41帧环扫＋认证45cm初始安全区＋历史128的独立诊断中：近域组A/B最终实际状态均2/2满足10cm及整机穿口；同预算控制A/B均0/2到达，但均已整机穿口。因此这里改善的是严格终点精度，不能算新增穿缝能力；地图teacher和纯目标A也能到达。近域B有一回合在最后第80步进入终点，运行器仍报限步，原状态不改，独立审计按真实最终状态分列。4条近域模型驱动的实际轨迹共254帧另做了原始世界系一致性检查，结论仍未改善；同图旧模型/控制预测是离线off-policy对照，不是它们实际执行了该轨迹。

额外一条需绕障训练任务的同乐观未知策略对照中，地图/旧NN/纯目标都能开始移动，但各有提议不能认证2cm净空而被评分器判失败并终止，没有用GT重选动作。三条参考净空下界仍为正，不能称实际撞墙。这提示观测/栅格/参考几何差异仍需处理，而不是把保守未知全部清空即可解决。

**计时与可视化。** RTX5080、单训练案例、同4096查询、预热后5次，神经场预处理至插值查询均值8.96ms；加当前帧安全建图65.54ms，局部建图＋teacher63.84ms；参考图冷求解13.83ms、热查询0.44ms。渲染/文件IO、控制器搜索和环扫不计在这些字段时间内；实际MPC与渲染仍远慢于理想0.2s周期，不能宣称实时5Hz。CPU原型与GPU推理的比较只支持本机实现结论。

- [验证与loss曲线](../artifacts/cof-m/execution-latest-visuals/validation.png)、[查询域示意](../artifacts/cof-m/execution-latest-visuals/query-domain.png)。
- [A实际RGB-D/整机对照视频](../artifacts/cof-m/execution-latest-visuals/navigation-A.mp4)、[B视频](../artifacts/cof-m/execution-latest-visuals/navigation-B.mp4)。每条81显示帧解码核实，最后无RGB-D的执行状态明确留白，不补造观测。
- [终点距离曲线](../artifacts/cof-m/execution-latest-visuals/goal-distance.png)、[耦合跨度与局部弦宽](../artifacts/cof-m/execution-latest-visuals/spans.png)。弦宽是工作区内扫描参考的局部诊断，非新校准门宽/全机构可行证明；原始数值未截断，图有显示范围。

**存储、清理和复现。** 当前约57.28GB实际分配、56.00GB内容大小，按唯一inode去重，低于100GB；最终精确字节以稳定入口引用的容量审计为准。原20屋数据当前80,179个文件（含manifest）完整内容身份已存档；88项旧模型/结果/输入哈希及80,178个引用文件存在性审计通过。全量新哈希是当前快照，不冒充历史所有RGB-D未变的独立证明。已清理可重建缓存、归档后删除停用q-teacher专用测试；当时101文件/320函数的后续依赖审查未找到更多可确认无用项，新加安全/采样/选模测试保留。没有提交Git或上传HF，W&B只记录获授权的训练配置/标量。

只读检查（在已激活cofl-navigation中）：

```bash
python -m cofl.experiments.cofm_execution_recover
python -m cofl.experiments.cofm_storage
```

手动复现先打印新目录/新期限命令，不会启动任务：

```bash
python -m cofl.experiments.cofm_execution_reproduce --stage near-treatment600 --minutes 5
```

用户以后明确启动时加`--execute`；该入口拒绝覆盖旧目录、检查旧进程及100GB余量，训练仍强制在线W&B。旧研究期限不自动延长；原始命令、完整Adam/RNG/窗口游标断点和输入哈希在稳定入口JSON中。下一步应先扩大实际观测支持、在独立屋验证控制器、分离floor/高度带标签差异，再决定训练；不盲目长训，不增加无证据的QKV模块。收—放—收—放仅在确有合适任务且可安全展开时另验，本轮不强迫teacher生成该形态，也不声称飞行稳定性改善。

以下为保留的历史记录；其中旧“进行中/尚未训练”等只对应其记录时间。

**已截止研究目标（2026-11-30 18:00 Asia/Tokyo）**：权威目录 `artifacts/cof-m/relaxed-amb-20261130-1103/`。原规划器保留，独立解除最大直径配对与85–95°条件；保留两轴耦合、速率、可见性及其他原门限。最新实现/参数以JSON与源码SHA为准，下文带旧日期的“进行中”仅为历史记录。

**本轮已截止（2026-11-30 18:00 JST）**：26个独立结果阶段已完成。固定7路线三方法×A/B中，原规划器0/42，保留有限/非零中点检查的解除限制v1b也0/42；新诊断73900在同v1b为0/14。早期v1额外删除中点支持检查的结果有混杂，保留但不用于纯角度消融结论。独立v10包含own-map整机筛选、COG重锚定和终点接管，teacher为1/14，新旧NN各0/14；成功仅训练屋29hnd4uzFmX路线0323的B，距目标9.236cm、9实体扫掠净空下界2.0068cm。这不是实飞，也不能归因于只取消角度。

完整67532断点续训到76784，新增**9252更新、92520编码帧、18504窗口，纯训练1160.13秒**。在线[主Run rxoownls](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/rxoownls)、[600步控制q1owveio](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/q1owveio)均服务端确认finished。关键转向连续三次验证未达到1%实质改善，按预定规则早停；本轮选中73900仍是**未合格诊断权重**。网络、原质点teacher、五帧loss/采样/超参数及20屋训练标签均未改，没有重生成训练数据。旧最佳50228、实际初始化67532、本轮73900身份分开；73900验证一致性评分仍未胜过旧最佳50228。

20屋60路线1901帧原始场对照已完成。匹配高度资格合格的5条heldout路线，67532→73900在0.2/0.4/0.8秒同世界点方向差均值分别0.5552→0.5349°、0.7990→0.7608°、1.0751→1.0166°。完整3测试屋2686帧：相邻帧均值0.5844→0.5626°、P95 1.8284→1.7636°、向量分量RMSE 0.002578→0.002452；单帧teacher方向误差9.314→9.261°。这些改善没有转化为整机通过。测试以前已使用，不称首次盲测，也没有用测试重选权重。

匹配15–25cm扫描表面参考的共同支持区域中，保守单帧地图＋teacher方向均值1.145°，新NN8.604°；地图有效方向覆盖53.48%，NN有限输出不能当自由空间保证。原始场覆盖20屋/60路线，完整机构几何证据仅8路线/6屋：固定主对照7路线，另1条新增JF19路线单列，不能称20屋均完成整机验证。搜索未找到不等于物理不可行。

事后质点诊断修复了35cm固定前视在终点附近停滞：使用min(35cm,目标距离一半)，到达容差仍35cm。参考teacher、旧NN、新NN、乐观地图及**完全忽略障碍的纯目标负对照均6/7**，保守地图5/7。因此不能用该成功率证明NN绕障收益，更不能算完整AMB成功。这是探索性控制器诊断，不替换冻结主结果。事后固定几何核查发现，7条中6条的质点起终点直线本身满足2cm采样净空；原60条中29条满足，因此该7条不适合单凭质点成功率检验绕障学习收益。

机构执行仍受流线提取、A接续候选不足、构型与局部地图未知影响。前视单帧保守地图在28个起始回合均无法证明当前整机2cm净空；标签仅监督可见可达查询，NN没有查询有效性输出，整扇面推理有域契约缺口。原8邻接teacher有方向离散偏向；合成双门的两条流线过早汇聚。已有独立几何参考证明该合成任务可通过，不等于原场/NN成功；收—放依照用户补充仅为场景条件下的可选能力。

**容量纠正**：早先按文件内容计约49.78GB，但实际磁盘块占用曾达50.812GB，严格50GB限制在该时段未满足，不能用最终合规掩盖。已对本轮完成缓存做字节相同去重，并清理完成的68132临时推理缓存（保留全部指标、1901个SHA、3样本和重建命令）；当前实际约49.80GB、内容约48.79GB，旧有效数据/基线/完整断点未删。最终以 `audit/capacity-runtime-union-final.json` 为准，方差记录 `audit/capacity-accounting-variance.json`。50项针对性实现测试通过。完整632路线、19393帧、39205812条点观测的数值审计未发现ID、teacher向量旋转、终点标记、查询锥域、0.2s时间间隔或14/3/3分屋泄漏；这不等于独立验证几何/teacher设计。4089条实际渲染请求与反馈位姿对齐审计通过，48条到达状态无末帧观测已明确记录。

恢复先在可见终端运行 `python -m cofl.experiments.cofm_relaxed_recover`。训练、推理、仿真和截止协调器均已结束，实际owner审计为空，不重复启动。18:00已保存截止状态、缓存审查和源码快照，之后只做缓存汇总。最终入口 `delivery-final/summary.json`，18点自动报告 `delivery-auto-1800/summary.json` 另行保留。图/视频在 `visuals-final/`、`visuals-v10/`、`visuals-neural/`。本轮主要结论是**目前没有证明学习模块相对几何方法的整机导航收益**。

前轮10:00截止研究计算已结束：60路线/1901帧，17初始资格合格，7条整机几何可行路线（5屋）；闭环几何固定5路线，原AMB各方法均失败，质点参考和单帧保守地图各4/5、NN1/5。qvariant与original相同不重复计数。匹配参考为扫描表面而非完整实体真值；原宽度档不是重新校准的mesh门宽。详细缓存报告在 `artifacts/cof-m/map-research-20261129-2000/report-expanded/`。


更新日期：2026-12-01。当前研究状态见下面的本轮记录，第14节为已完成的前轮研究；其余带历史日期的“进行中/等待”叙述仅为旧过程记录。

**历史冻结模型研究（已截止，部分交付审查尚待汇总）**：绝对截止为 **2026-11-30 10:00 Asia/Tokyo**，不启动新训练。权威目录 `artifacts/cof-m/map-research-20261129-2000/`，桌面可见终端标题 `CoF-M frozen mesh geometry and closed-loop evaluation until Nov30 10JST`。已完成20屋、每屋3条不同路线，共60路线/1901帧的原始场评估及15–25cm mesh表面投影参考。60条中仅17条通过初始整机代理、目标和点连通性检查，尚不代表整条机构轨迹可行；全程几何校准及同控制器闭环正在执行。参考是扫描表面栅格，不是无缺洞实体真值。原始20屋160帧三方法首轮的raw、闭环、计时均已结束，旧结果保留在第15节对应目录。

可查看进度：`evaluation-status.json`、`evaluation-terminal.log`、`geometry-original/results.json`；配置与模型哈希在 `request.json`，数据不提交Git。协调器无训练入口，截止前检查再启动各有界阶段；重启前必须检查实际子进程和已有部分输出，不能重复运行或覆盖。

```bash
python -m cofl.experiments.cofm_map_research_coordinator \
  --root artifacts/cof-m/map-research-20261129-2000 \
  --deadline 2026-11-30T10:00:00+09:00
```

以上恢复命令应在可见终端执行；已完成阶段复用，发现残余子进程或部分阶段会停止并要求核实。截止后此命令不会启动新实验，最终缓存报告和审查仍需完成。

**11月28日前轮结论**：原算法续训及多窄口几何研究已结束，原网络无合格穿缝新权重；测试帧间方向评分改善8.80%。独立解析场＋允许展开＋固定横向Arm2/4在合成双门中通过，不等于NN或原最宽pair协议成功。完整最终审计在 `artifacts/cof-m/multigap-20261128-2240/`。命令使用已激活cofl-navigation的 `python`，Habitat仍使用独立解释器。

## 1. 当前任务定义与可用阶段

当前先生成**质点二维向量场 `F(x,y)=(Fx,Fy)`**，复用仓库中 CoFL-S 的测地
距离、安全代价、势函数、梯度平滑及场幅值计算。差异是：无语言、手动起终点、
低相机高度，以及可配置的墙面净空（默认 0.02m）。

不在生成质点场时按整机十字膨胀障碍，不使用 q 切片或 Fq。之后从 COG 附近
质点取流线、形成端点参考。耦合机构几何运动学仿真已实现，原控制器尚未可靠穿缝；
真实飞控接入和实飞尚未实现，当前进度以第16节及顶部记录为准。

| 阶段 | 状态 |
| --- | --- |
| MP3D 楼层导入、低高度 RGB-D | 已实现 |
| 手动选点、CoFL-S 数值算法生成质点场 | 已实现 |
| 窄段筛选、RGB-D 与二维局部标签导出 | 已实现 |
| 扇面双点选择、积分和 A1 参考接续 | 离线原型已实现；严格条件下未全程通过 |
| DFormer 二维场训练与跨帧评估 | 20房屋训练、主测试及局部候选对照均已完成，见第11节；非部署模型 |
| AMB 控制器、ROS 与真实飞行 | 未接通 |

## 2. 配置与重新导入场景

已准备的 MP3D 示例为 `17DRP5sb8fy`，源资产在
`artifacts/cof-m/mp3d-example-assets/`。完整 MP3D 场景需自行取得数据访问许可，
本命令不下载资产。Habitat 压缩场景包约 15GB，单场景示例目录约 158MB；
300GB 足够起步，长期容量主要取决于采集帧数。
[官方数据表](https://github.com/facebookresearch/habitat-lab/blob/main/DATASETS.md)、
[MP3D 资产说明](https://github.com/facebookresearch/habitat-sim/blob/main/DATASETS.md#matterport3d-mp3d-dataset)。

当前可用的**零半径质点 navmesh** 导入结果在
`artifacts/cof-m/matterport-point-020/`，相机相对楼面 0.2m。
旧 `matterport-preview/` 和 `matterport-preview-new/` 使用过非零半径侵蚀，
保留为历史产物，不能直接当成只有 2cm 净空的新场景使用。

重新导入示例（输出目录必须为空，每次使用新目录）：

```bash
python -m cofl.generation.matterport_scene \
  --scene artifacts/cof-m/mp3d-example-assets/17DRP5sb8fy/17DRP5sb8fy.glb \
  --scene-dataset artifacts/cof-m/mp3d-example-assets/mp3d.scene_dataset_config.json \
  --floor-y 0 --height 0.2 --resolution 0.01 \
  --habitat-python .habitat/cofm/bin/python \
  --output artifacts/cof-m/matterport-point-new
```

| 参数 | 含义 |
| --- | --- |
| `--floor-y` | Habitat Y-up 世界中的楼面高度 |
| `--height` | 相机光学中心相对楼面高度；当前还用于 navmesh 净高条件 |
| `--resolution` | 占据栅格间距；示例 1cm，CLI 默认仍为 2.5cm |
| `--floor-tolerance` | 地面扫描高度容差，默认 ±0.1m |
| `--crop-habitat XMIN XMAX ZMIN ZMAX` | 可选房间范围，Habitat 水平 X/Z 坐标 |

输出 `free.npy`、`raster.json`、`scene.json`、`studio.yaml` 和 `import.log`。
`scene.json` 是后续程序的场景清单，包括源资产位置、栅格坐标和相机配置。
**它是导入结果，不是导入命令的输入配置。** 只编辑 `flight_height_m` 不会改变
相机，网页读取 `config.camera_height`；手改后者也不会重建栅格和旧 RGB-D。
改变高度、分辨率或裁剪后应重新导入，并重新校验端点。

## 3. 设置质点净空和其他参数

在要使用的 `studio.yaml` 顶层配置，例如：

```yaml
device: cpu
cofm_point_clearance_m: 0.02
cofm_field_resolution_m: 0.025
cofm_safety_band_m: 0.02
cofm_safety_cost_weight: 5.0
scenes:
  mp3d-floor:
    path: scene.json
    label: Matterport point field / camera 0.2m / clearance 2cm
    domain_id: cofm
```

| 参数 | 控制对象 |
| --- | --- |
| `cofm_point_clearance_m` | 质点到障碍/规划边界的硬净空，默认 2cm |
| `cofm_field_resolution_m` | 质点规划和场网格间距，默认 2.5cm |
| `cofm_safety_band_m` | CoFL-S 安全代价带宽，默认 2cm |
| `cofm_safety_cost_weight` | 安全带内软代价权重，默认 5 |

硬净空与软代价分开。增大软代价带会偏好远离墙的路线，不会改变硬可行域。
navmesh 重建半径为 0，避免导入时先膨胀，再在 teacher 中重复加入净空。

**2cm 是配置的几何净空阈值，不是每排箭头距真实墙面的精确测量。**
占据单元有面积、采样有离散误差，当前用保守距离下界检查；示例 1cm 占据格
仍带来毫米至厘米级误差。场网格和箭头抽样也会让图上第一排箭头更远。
现在没有完整机体半径/臂长造成的数十厘米膨胀。需要更精细时减小占据与场
分辨率，不能把显示间距当作额外 clearance。

## 4. 打开网页与手动选点

已有正确质点场景可直接启动：

```bash
python -m cofl app \
  --config artifacts/cof-m/matterport-point-020/studio.yaml \
  --no-browser --port 8788
```

打开 <http://127.0.0.1:8788> → **cof-m Playground**。页面不会自动随机生成
起终点，先选择“地图选起点/终点”再点击地图，随后点击生成 teacher。
坐标按实际场分辨率对齐，只检查质点净空，不再要求全形态停泊。

主列表 `artifacts/cof-m/habitat-train-preview/studio.yaml` 也已将新质点场景
排在第一项，后面保留程序化测试场景。修改 catalog 后重启服务才能载入。
更换 `--output` 目录后，使用新目录的 `studio.yaml`，不要继续加载旧路径。

RGB/深度按钮切换观测；网页相机固定水平朝局部 +X，俯仰为零。路径滑条
浏览的是 **Dijkstra 质点参考路径**，并不是已经实现的 COG 质点流线积分。
点击“更新当前位置 RGB-D”采集该点图像。网页局部图是全局质点场的扇区展示；
批量标签会另外应用下节中的 RGB-D 可见性处理。

端口占用时，先在原终端 Ctrl+C 或点 **Shut down Studio**；关闭浏览器不会
停止服务。查看占用者可用 `ss -ltnp 'sport = :8788'`，确认进程后再
`kill -TERM <PID>`。前端源码变更后需 npm/Node 构建，已有资源时无需重复构建：

```bash
python -m cofl app \
  --config artifacts/cof-m/matterport-point-020/studio.yaml \
  --build --no-browser --port 8788
```

## 5. 手动任务与批量 RGB-D 采集

界面导出的 `artifacts/cof-m/studio-tasks/<id>/task.json` 可以直接作为采集任务。
也可编写 JSON 列表，坐标需在所选新场景中校验：

```json
[
  {"scene_id": "mp3d-floor", "start": [3.7, 5.6], "goal": [6.0, 0.1]}
]
```

新质点场景目录中已有这组 `tasks.json`。采集：

```bash
python -m cofl.experiments.matterport_routes \
  --config artifacts/cof-m/matterport-point-020/studio.yaml \
  --tasks artifacts/cof-m/matterport-point-020/tasks.json \
  --max-width 1.1 --min-length 0.3 --max-frames 200 \
  --camera-heading path \
  --output artifacts/cof-m/point-rgbd-new
```

批量采集默认筛选双侧宽度 ≤1.1m、连续长度 ≥0.3m 的窄段，只采窄段及前后
0.5m 路径窗口；不修改用户指定的端点。网页默认不强制窄段，可选勾选筛选。
只贴一面墙不算双侧窄通道。检查 `dataset.json` 的 accepted/rejected。
相机默认沿参考路径取景，`--camera-heading fixed` 可固定朝 +X。

输出格式为 `cofm_point_rgbd_routes_v2`；旧 v1 标签需要重新采集：

```text
dataset.json
teachers/<id>/teacher.npz              # field[Ny,Nx,2]、价值、几何距离及掩码；无 q 轴
teachers/<id>/path.npy                 # [N,2] 参考路径
teachers/<id>/task.json
route-0000/poses.json                  # state_xy、goal_ego、heading_rad、Habitat 位姿
route-0000/000000-rgb.png               # uint8 [240,320,3]
route-0000/000000-depth.npy             # float32 米制光轴 Z 深度，无效为 0
route-0000/000000-valid.npy             # bool 有效深度
route-0000/000000-field.npz             # query[N,2]、field[N,2]、terminal[N]、world_xy、world_index
```

RGB-D 对齐，水平 FOV 90°，裁剪范围 0.05–15m。局部 query 为
`[theta/(pi/4), range_m/5]`。每个任务只生成一次世界流场；各帧读取同一
field，XY 向量和目标转到相机前/左坐标。深度可见性仅控制监督掩码，不再把
不可见区域当障碍重建势场；否则同一世界位置会随视角改变标签。
非终点幅值为同一目标根前驱树上的剩余几何距离 / 5，不是单位方向，也不是
飞控的物理速度。不可达与 terminal 分开。

## 6. 算法边界、训练和部署

复用的是仓库中 CoFL-S 的数值函数，不是重新命名旧 `(x,y,q)` teacher：

```text
零半径 navmesh / 地面占据 + 用户终点
 → 质点净空与 CoFL-S 安全代价
 → 目标根 Dijkstra（代价距离与同树几何距离）
 → 势函数、梯度与平滑
 → 二维向量场 F(x,y)
 → 当前扇面选双点、积分、参考接续（A1 离线原型）
```

当前仍采用此前同意的 MP3D 地面占据平面近似；完整三维障碍、飞行器厚度、
动力学与端点耦合不属于该质点场的保证。全局 teacher 可以使用遮挡后的几何，
单帧 RGB-D 不一定能唯一推断全局最优分支。

`cofl train` 目前仍只支持原版 CoFL/CoFL-S，不能直接读取上述实验数据。
CoF-M 已有独立实验入口，见第 7 节；没有接入原版语言训练 CLI。DFormer
输入为 RGB-D、目标 XY，输出二维质点场；q 输入与第三输出已移除。checkpoint
格式为 `cofm_point_rgbd_v2`，旧 `cofm_rgbd_v1` 构型权重会明确拒绝加载，需重新训练。
真实 AMB 部署尚未接通，不能把本次离线重放当成飞行闭环。

验证质点场与原 CoFL-S 数值一致、墙边质点可行、净空可配置及局部标签：

```bash
python -m pytest -q reproduce/test_point_field.py \
  reproduce/test_cofm_studio.py reproduce/test_matterport_routes.py
```

### 约 65cm 的真实 MP3D 窄口测试

`artifacts/cof-m/mp3d-gap-065-test/` 来自 `17DRP5sb8fy`，未修改家具网格。
裁剪地图约 2.19×2.59m；相机高 0.2m，质点净空 0.02m。
在该高度用相反方向的 Habitat 深度射线测得横断面约 0.6503m，
相邻断面约 0.659m；这是家具边缘形成的短窄口，不是恒宽走廊，
也不代表其他高度的净宽。详见目录内 `gap-measurement.json`。

```bash
python -m cofl app --config artifacts/cof-m/mp3d-gap-065-test/studio.yaml --no-browser --port 8788
```

先停止占用 8788 的旧 Studio，再启动并刷新网页。场景也已加入原
`habitat-train-preview/studio.yaml` 的列表，名称含 `approx 65cm gap`。
在地图选择起点 `(0.900, 0.075)m`、终点 `(1.500, 0.075)m`，
选择质点 teacher 生成操作。已验证路径可达，且直线通过测量横断面。
`test-task.json` 保存这组点；`teacher-preview.json` 和 `tasks/` 保存预生成结果，
`map-preview.png` 是地图预览，`rgbd/` 有起点、窄口及终点三个 RGB-D 观测。
该窄口导入步骤未运行 DFormer；2026-11-22 的独立训练实验见第 7 节。


## 7. A1：连续帧采集、teacher、训练与双端点重放

本次用户已明确授权恢复 DFormer 小样本训练。完整产物在
`artifacts/cof-m/temporal-a-20261122/`。未下载或使用预训练权重。
这是同一个 MP3D 场景内的可行性实验，不是已验证的穿缝模型。

### 数据与帧关系

任务由 `configs/experiments/cofm_temporal_tasks.json` 手工指定：一条经过此前
约 65cm 家具短窄口的点路径，一条带约 90cm 栅格窄段的曲线路径。
从用户起终点生成 Dijkstra 点路径，以 0.25m/s、每 0.2s 重采样；每条最多
连续 24 帧，取窄段附近的连续窗口，不通过跳帧伪造 0.2s。相机沿平滑路径
朝向，并加入连续的小幅 yaw 扰动。真实 Habitat RGB-D 高 0.2m、HFOV 90°。
共 48 帧。相邻帧是已知 SE(2) 相对位姿的同一任务，目标世界坐标固定，
`goal_ego` 随相机位姿变化。点路径不是整机可行轨迹。

每任务只求一次固定世界 teacher。各帧标签中的 `world_index` 与 `world_xy`
标识相同的世界点，`query` 和 `field` 转到该帧相机坐标。可见性只裁剪监督，
不修改世界几何。深度是光轴 Z，所有二维规划仍采用当前地面占据近似。

### 网络与训练约束

DFormer-Tiny 编码 RGB-D，CoFL-S 查询解码器输出 `[B,N,2]`。网络没有历史
输入、语言、机身 q 或构型头；历史保存在部署参考和短时场缓存中。
输入缩放到 224×224，实验解码维度 64，全 encoder 与 decoder 都训练。
每五帧中索引余 3 的帧留作验证：38 训练帧、10 验证帧、28 个相邻训练对。
没有让包含验证帧的 pair 参与反向传播；验证帧用于选 checkpoint，因此
这里的数字是验证集指标，不是独立测试集或新场景泛化。

每次更新取一对相邻训练帧，每帧 512 个查询；256 个为两帧共同可见的相同
世界点，另 256 个为本帧自由采样。令 `R` 为机体到世界的 yaw 旋转，损失为：

```text
L = 10*MSE(F_pred, F_teacher) + 0.1*方向余弦误差
  + λ * [10*MSE(Rt*Ft, Rt1*Ft1) + 0.25*跨帧方向余弦误差]
```

跨帧项只比较相同世界点，方向项跳过 teacher 零幅值附近；平移用于查询点
对应，旋转用于向量对齐。不能直接比较两个扇面的同索引箭头。λ=0 为基线，
λ=2 为 A1 训练。AdamW lr=3e-4、weight_decay=1e-4、梯度范数裁剪 1，固定
种子 17；两组均训练 1200 步，每 100 步按同类验证目标选 checkpoint。
验证最优步分别为基线 1100、A1 900。`policy-last.pt` 保留末步，`policy.pt`
为选出的版本。早期的 300 步和仅向量约束版本单独保留，不能混作最终结果。

### 双点 A 参考与限制

`planning/endpoint_flow.py` 在当前前方扇面内搜索中心和方向，构造跨度严格
等于控制器输入值的对称双点；示例初始跨度 0.82m。只接受中点场方向与连线
夹角 85–95°、端点及连接线满足 2cm 栅格净空的候选。中心搜索步长 0.1m，
方向步长 5°、相对视轴 ±40°，因此失败不代表穷尽搜索后的不可行证明。

两端点用相同积分时间与同一速度缩放推进，dt=0.02s，前瞻最多 0.6s，
每 0.2s 更新。参考 COG 为中点，跨度为端点距离，yaw 为连线法向；这只适用
于对称横向端点，不能自动替代真实机构运动学。示例限制：最小跨度 0.60m、
跨度变化率 0.25m/s、yaw 速率 0.8rad/s、端点速度 0.5m/s，且默认只收缩。
这些是实验配置，0.60m 仅参考旧硬件资料的近似外宽，均不是现机标定。

A 保留上周期世界坐标参考和 1s 有效期场缓存；新旧场方向差小于 30°才平均，
否则以当前观测更新，不平均矛盾分支。候选只在旧参考约 2cm/5° 邻域内接续，
用保留起点和首步速度的五次权重过渡修正后续参考，并重新检查速率、净空、
垂直条件。没有可行接续就返回失败，旧参考过期后要求显式 reset，不静默
跳到另一组。B 使用相同几何与速率限制，但每帧独立选点。

本次严格要求每次更新的初始组合仍位于当前扇面。场缓存不能自动豁免此条件；
离开当前扇面的历史组合会被拒绝。没有实现“最小跨度到达后偏离原流线保持
宽度”或“放宽当前扇面限制”的策略，避免在验证时偷偷改动用户条件。

### 重现命令与产物

从采集到训练、基线比较和重放的一条命令（使用新的空目录）：

```bash
python -m cofl.experiments.cofm_temporal \
  --config artifacts/cof-m/matterport-point-020/studio.yaml \
  --tasks configs/experiments/cofm_temporal_tasks.json \
  --output artifacts/cof-m/temporal-a-new \
  --max-frames 24 --steps 1200 --device cuda \
  --width 0.82 --min-width 0.60
```

可用 `--stage collect` 单独采集；随后相同 output 配 `--stage train` 训练。
重新评估已有产物，不训练：

```bash
python -m cofl.experiments.cofm_temporal \
  --stage evaluate --output artifacts/cof-m/temporal-a-20261122 --device cuda
```

`--width` 与 `--min-width` 可改变跨度；`--allow-expansion` 可关闭单调收缩
限制。修改这些参数会改变实验条件，应使用新的产物目录或保留原 report。
产物包括 `report.json`、`baseline/`、`temporal/`、`dataset/`、逐帧
`teacher_A/trained_A/teacher_B/trained_B-references.json`、`continuity.gif`、
`continuity-metrics.png`、`preview.png` 与 `feasible-preview.png`。

### 本次实测结论（2026-11-22）

| 验证指标 | 单帧监督基线 | 加跨帧约束 |
| --- | --- | --- |
| 跨帧世界向量 RMSE | 0.122651 | 0.069351 |
| 跨帧方向差均值 | 11.80° | 7.13° |
| 跨帧方向差 P95 | 36.39° | 20.68° |
| 单帧方向相对 teacher 误差 | 24.55° | 25.08° |
| 单帧向量 RMSE | 0.228251 | 0.236489 |

teacher 在相同世界点上的跨帧 RMSE 约 1.38e-8。跨帧训练确实减少抖动，
但单帧准确率没有改善，局部仍可能出现较大方向跳变；不能把“更稳定”当作
“已足够准确”。严格 A 重放中，teacher 可生成 5/48 帧可行参考，网络为
3/48；通过的接续起点、yaw 和首步速度误差均为零，但未全程通过。
B 的 teacher/网络分别为 25/48、36/48，B 会重新选择，不能据帧数多认定
实际飞行更可靠，也不能与 A 的连续跟踪成功率混为一谈。

失败分开记录：65cm 任务的 teacher 会到达最小跨度后仍要求继续收缩；曲线
任务的旧组合会离开当前扇面；网络额外存在垂直角超限、接续或速率限制。
`reference_expired` 是此前失败后剩余参考耗尽，不是另一种网络误差。

重放采用记录的 COG/相机位姿与理想跨度反馈，不是模拟动力学，也没有让
飞行器沿网络规划后的 COG 路径重新渲染闭环观测。净空检查还使用真实地图
作为离线 oracle，只检查双点及连接线，不验证另两条臂、真实单自由度耦合
或飞控。前方截面与实际 COG 的接入尚未接通；点路径及参考生成成功不能
证明 82cm 机体已穿过 65cm 窄口。当前可复现结论是 teacher 一致性成立、
跨帧训练有效、严格双点规则还不能全程运行。

验证本次几何、帧对齐、记忆有效期、接续、二维 checkpoint 和回归：

```bash
python -m pytest -q reproduce/test_cofm_temporal.py \
  reproduce/test_matterport_routes.py reproduce/test_point_field.py \
  reproduce/test_cofm_studio.py
```


## 8. 约 8 小时的 A1 续训（2026-11-22 启动）

入口为 `python -m cofl.experiments.cofm_long_train`。一个 epoch 定义为将
28 个训练帧对随机打乱后完整遍历一次，不放回；每次访问仍重新采样 512 个
查询。此前短实验按 step 随机抽帧对，不能直接把一个 step 叫作 epoch。

RTX 5080 实测 6 个 epoch，首轮预热后每 epoch 中位约 0.629s，验证另约
0.111s。预计约 45,697 epoch 对应 8h，因此设置 46,000 epoch 与累计运行
时间 8h 双重上限，先到者停止训练。恢复进程时累计此前已运行时间，停机
期间不计入训练时间。基准记录在 `artifacts/cof-m/temporal-a-8h-20261122/benchmark/benchmark.json`。

本次继续使用同一 48 帧数据、38/10 帧划分和 teacher，不扩充或改动验证集。
从此前 `temporal/policy.pt` 验证最优模型继续，所有 encoder/decoder 都训练。
旧权重没有优化器状态，因此首次续训新建 AdamW，lr=1e-4、weight_decay=1e-4，
跨帧权重 2、梯度裁剪 1；验证不改善 10 次后学习率乘 0.5，最低 1e-6。
不因验证停滞提前结束 8h，但始终保留验证最优模型，避免把末步当最优。

后台输出在 `artifacts/cof-m/temporal-a-8h-20261122/`：

- `launcher.json`：启动 PID、命令和预计结束时间；`console.log`：训练输出。
- `run/status.json`：当前 epoch、step、运行时间、学习率及最佳验证分数。
- `run/policy.pt`：验证最优模型；`policy-last.pt`：最近保存的当前模型。
- `run/resume.pt`：模型、AdamW、学习率调度器、随机状态、epoch 内游标及累计时间。
- `run/validation.jsonl`：验证历史；每 95 epoch（约 1min）验证一次。
- `run/metrics-latest.json`、`metrics-history.jsonl`：每约 30min 对最优模型做完整流场评估。
- 结束后 `run/evaluation-final.json`：完整流场指标和严格 A/B 重放；同时输出 GIF 与曲线。

每 5min 自动原子保存断点，已实际测试 CUDA 上从第 6 epoch/168 step 恢复
至第 7 epoch/196 step。SIGTERM/SIGINT 会请求在当前更新结束后保存退出。
不重复启动同一 output，进程锁会拒绝并发运行。重启电脑不会自动恢复。

中断后恢复（原进程已停止时）：

```bash
python -m cofl.experiments.cofm_long_train \
  --resume --epochs 46000 --hours 8 --validate-every 95 \
  --output artifacts/cof-m/temporal-a-8h-20261122/run
```

读取状态：

```bash
python -c "import json; print(json.dumps(json.load(open('artifacts/cof-m/temporal-a-8h-20261122/run/status.json')), indent=2))"
```

同一小场景长时间重复训练可能过拟合。需同时看 teacher 方向误差、跨帧差、
双点接续和失败原因，不能只凭训练 loss 降低认定能穿缝。长训不会自动解除
上一节发现的最小跨度、当前扇面限制或真实 COG 接入问题。


## 9. 扩大数据后训练 8h（2026-11-24）

已启动后台流水线，根目录 `artifacts/cof-m/scale-a-20261124/`，先采集再自动
训练 8h；采集时间不计入 8h。查看 `experiment/pipeline-status.json` 和
`console.log`。训练开始后查看 `experiment/train/status.json`、`training.log`。
当前只有真实 MP3D `17DRP5sb8fy` 一个资产，扩展的是房屋内部路线和观测，
不能宣称新增房屋或跨场景泛化，也不下载许可受限的 MP3D 完整数据。

目标 256 条不同起终点路线，每条最多 32 个连续 RGB-D，共最多约 8192 帧。
从点自由空间采样起终点，筛选路径长度 1.5–14m，以双侧窄段为主，少量
开放路线作上下文；保留低高度 0.2m、0.2s 帧间隔、路径朝向及小幅 yaw 变化。
复用 CoFL-S 数值函数、几何参考路径、窄段筛选和 Habitat RGB-D；不添加语言。
每路线固定目标、固定世界 teacher，只用深度作监督掩码，每帧最多 8192
个稳定世界 ID 标签。不是简单复制旧 48 帧。

按目标所属 0.5m 空间分组哈希划分完整训练/验证路线，约 20% 为验证；
一个目标分组不会同时参与训练与验证，但场景和部分可见几何仍会重叠。
帧对不跨路线，验证帧不反向传播。全数据采用有界 LRU 按需加载，不一次性
占满显存；大数据每个相邻对最多保留 2048 个共同世界点用于对应查询。

试采集 2 路线、64 帧约 42MB，估计总数据约 5–6GB，以实测为准。
新增数据目录预算 40,000,000,000 字节，预留单路线空间；整个新实验接近
49GB 时停止训练，给最终断点/报告留出空间，总限额为 50,000,000,000 字节。
采集不足 16 条或缺少一种划分会明确失败，不会偷偷用极小数据启动训练。

采集完成后，从此前验证最优 DFormer 权重初始化，但由于数据集已改变，
新建 AdamW（lr=1e-4），不恢复旧优化器；架构与损失不变。每完整数据 epoch
验证一次，训练时限 8h；每 5min 保存可恢复断点、每 30min 输出评估。
全量验证路线用于 checkpoint 选择；为限制评估时间和输出容量，完整预测、
双点 A/B 重放和可视化采用固定 2 条训练＋2 条验证路线子集，报告中列出
具体路线，不能当作全数据的双点通过率。

入口示例（新的空目录）：

```bash
python -m cofl.experiments.cofm_scale \
  --routes 256 --hours 8 --output artifacts/cof-m/scale-a-new
```

开始采集不等于训练已经开始，实际阶段以 pipeline-status.json 为准；
最终评价需等待数据清单、训练状态及 evaluation-final.json。


## 10. 后续 W&B 与多房屋数据配额

用户要求后续训练默认启用 W&B。原 CoFL/CoFL-S formal 配置已有在线
WandbLogger；CoF-M 短训和长训入口现默认在线记录到 `CoF-M` 项目。
首次使用需在可见终端执行 `python -c "import wandb; wandb.login()"`。
网页登录不等于本机 SDK 已配置。认证/联网失败不会静默退回无 W&B 训练。
`wandb-run.json` 写实际 run URL，`--resume` 重用该目录记录的 run ID。
仅调试时才显式使用 long runner 的 `--wandb-mode disabled/offline`。

曲线包括短训 `train/*` 的 batch 指标、长训 `train/last_batch/*` 和
`train/epoch_mean/*`，验证 `val/objective`、`val/best`，学习率和定期
`eval/*` 的世界系帧间方向/向量误差。不上传 RGB-D 文件或模型权重，
只记录指标和实验配置。已停止的训练不自动恢复，旧日志未自动上传。

场景规划在 `configs/experiments/cofm_multiscene_plan.json`，目标 20 个
有合适窄口的真实 MP3D 房屋，14/3/3 个房屋作为训练/验证/测试。每房屋
本轮暂定约 32 路线×最多32帧，合计约640路线、20480帧；实测耗时后
优先保证房屋覆盖和训练时间，不要求填满50GB。这是采集目标，
不是已采集数量。优先 0.65–0.85m 窄口，其次 0.85–1.1m，须按实际
楼层高度+0.2m复核真实深度，不能仅凭 navmesh 标称宽度。无足够窄口
的房屋跳过或替换，不为凑数量复制路线。

总预算 50GB：场景资产 10GB、生成数据 32GB、权重日志 3GB、临时下载
及解压空间 5GB；实际运行需按总占用裁剪配额，不能把这些当作源资产
真实大小承诺。当前旧8192帧约5.08GB，并没有用满50GB。

`scale-a-20261124/experiment/quality-retention-proposal.json` 已对256条
旧路线按窄段、接近70cm的栅格瓶颈及抽样深度有效率排序，建议先保留
32路线/1024帧供新训练集合筛选；尚未删除。这个排序不证明其他路线
无用，须加真实网格宽度复核和观测去重后，再在新数据验证通过后删除
被替换的旧文件。旧房屋只能属于一个新 split，不能继承旧的房内验证划分。

参考规模：发布的 CoFL-S collection 有 R2R 1,005,520、RxR 2,752,991
可训练样本，共3,758,511；4042个训练shard不是4042个数据集，样本也不
一定是独立图像。论文完整增强统计3,797,991，与发布 eligible 口径/版本
不能混用。上游VLN-CE标准train有61房屋、val_unseen有11；本仓库固定
R2R-1200和RxR-1600评测清单各11房屋。完整训练episode索引未在本机，
不能据此声称已审计CoFL-S训练去重房屋数一定是61或31。

2026-11-24 用户已确认签署条款并取得下载资格，新增真实资产下载、房屋
筛选及采集已经运行，旧的“仅有一个房屋/等待授权”状态不再适用。

## 11. 本轮长期研究：原截止09:00，已获准延至2026-11-25 18:00 JST

### 主流程结果复核（2026-11-25 12:15 JST起）

自动协调器在04:06 JST保存了 `results.json`，主训练已退出。实际执行累计约4小时、
37个完整epoch及第38个epoch的部分更新，共486548步；两轮长训均未超过既定的
全视野验证选择标准，因此按预设规则停止，没有盲目续到8小时。
主模型仍为校准一轮模型 `selected-policy.pt`（SHA以c7b33d开头），不是最后一步权重。

在从未用于优化和模型选择的3栋测试房屋、2686帧上，全部存储共有world_index
对齐后比较原始神经预测，未做记忆平均：

| 测试指标 | 原单房屋模型 | 最终保留模型 |
| --- | ---: | ---: |
| 全视野帧间方向差均值 | 5.1729° | 1.6263° |
| 全视野帧间方向差P95 | 17.4204° | 4.7666° |
| 全视野向量分量RMSE | 0.018674 | 0.005179 |
| 窄口0.75m内方向差均值 | 7.1447° | 2.1572° |
| 窄口0.75m内方向差P95 | 24.8890° | 6.4152° |
| 窄口0.75m内向量分量RMSE | 0.024761 | 0.004927 |

向量单位是teacher规范化场单位，不能当成m/s。逐房屋和宽度档明细在
`test-selected/evaluation.json`。幅值RMS/teacher比0.968，非终端近零预测比例0，
未见整体零场退化；对teacher场的RMSE从0.05390降至0.03337。

端点回放只覆盖每栋测试房屋固定首条路线，共85帧。A方案9帧可行，6次可核对
连续接续，端点位置/速度跳量约2.22e-16m/1.11e-14m/s；另有大量不可行与过期帧。
B方案15帧可行，11次可核对接续，最大端点位置跳量0.3508m，有1次旧参考不覆盖。
不能把A的局部接续近零解释为全程可飞。原始refs、失败计数、时间范围和离线GT
点/弦检查、理想跨度反馈等限制均保留；真实飞行控制和整机碰撞认证仍未完成。

训练在线记录：[主长训488yfgy3](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/488yfgy3)；
最终主模型来源：[校准一轮23h6tcs7](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/23h6tcs7)。
五个本轮训练Run均经服务端核查为finished，无活动实验进程。39项相关测试通过。
80623个冻结引用文件重新验SHA，未发现变更。全部cof-m产物约24.73GB；把两套
完整旧环境、源代码等也保守计入共约34.39GB，低于50GB，没有提交数据到Git。
实际数据在 `artifacts/cof-m/multiscene-20261124/dataset/`，原始资产在该根下 `assets/`，
`frozen-dataset/dataset.json`仅是引用实际文件的固定清单，不能只拷它当成完整数据。
容量、运行终态与复核凭据见 `final-capacity-audit.json`、`final-runtime-verification.json`、
`completion-audit.json`。本次人工复核发生在截止后，没有伪称09:00前已经人工验收。

### 延长截止后的局部候选补测（已完成）

用户将截止延至18:00并明确允许补跑后，在可见终端
`CoF-M local candidate test - visible`完成同一测试集的补测，没有重新训练。
局部候选由事先声明的验证规则选自 `validation-world-round-2`，
`local-selected-policy.pt` SHA以9d923c开头，主模型仍为c7b33d。两者都未按测试结果重选。

| 保留测试指标 | 主模型 | 局部候选 |
| --- | ---: | ---: |
| 全视野帧间方向差均值/P95 | 1.6263° / 4.7666° | 2.3303° / 7.2683° |
| 全视野向量分量RMSE | 0.005179 | 0.009474 |
| 窄口0.75m内方向差均值/P95 | 2.1572° / 6.4152° | 1.9981° / 6.0844° |
| 窄口0.75m内向量分量RMSE | 0.004927 | 0.006278 |
| A回放可行帧（固定3条路线） | 9 / 85 | 12 / 85 |
| A可核查位置/速度接续次数 | 6 / 6 | 9 / 9 |

局部候选略改善窄口角度指标，但幅值相关RMSE与全视野一致性更差，不能称全面更优。
其A接续最大位置跳量2.22e-16m、速度跳量1.11e-14m/s；仅有9次可核查接续，
大量帧仍不可行，因此仍不能宣称整段连续穿缝或真实飞行成功。局部候选B有17/85
帧可行、10次位置/速度检查、4次旧参考未覆盖，最大端点位置跳量0.3404m。

两组结果与对照来源见 `final-comparison.json` 和 `test-local-selected/evaluation.json`。
补测后重新审计预测world_index、模型SHA、原始接续轨迹、幅值、冻结数据SHA和容量。
所有实验进程均已退出；补测后的保守容量上界约34.47GB，仍低于50GB。
W&B主Run已追加 `final_test/selected/*` 与 `final_test/local_companion/*` 摘要，
没有恢复训练、没有创建新训练Run。原09:00截止曾被遵守，补测是在得到延期和
明确授权后才执行；历史过程记录中的旧截止与等待状态不代表当前仍有未完成任务。

以下保留本轮采集与实验过程记录；当前结论以本小节和实际JSON为准。


本轮采集已冻结：20个原始房屋（14/3/3）、632路线、19393帧，84.65%路线属于
65–85cm档。`frozen-dataset/dataset.json` 是主训练实际使用的固定清单。
18761个相邻转场中18760个可配对，1个真实遮挡导致共同可见点为0；该转场
保留原始帧与teacher标签，明确不施加同点一致性项，也不计为零误差。
覆盖率、未配对位置和20个原始GLB的不同SHA256在 `dataset-audit.json`。

可查看[20栋房屋的RGB-D样例总览](../artifacts/cof-m/multiscene-20261124/twenty-house-rgbd-contact.png)：
每栋固定取第一条路线的首帧，标注house/split/实测宽度，没有模型预测。
对应JSON保留每张原图路径和SHA。深度图仅显示截断到3m的配色，存储深度未改。
`recorded-motion-audit.json`审查18761个相邻观测：间隔0.2s，平移中位数5cm，
yaw变化中位数2.34°、P95为6.69°、最大6.96°。当前实验不能据此承诺对更大
跨帧位姿跳变的精度；录制COG约0.25m/s，也不是执行0.2m/s参考的闭环轨迹。

全部新增输出位于 `artifacts/cof-m/multiscene-20261124/`，已被 Git 忽略，
不上传 Hugging Face。下载器只提取官方 Habitat 包的 GLB、HOUSE、NAVMESH，
90房屋这些文件合计约7.10GB，不下载原始全模态数据。下载更多候选是为了
筛选替补，最终数据中的房屋数以 `dataset-audit.json` 为准。

下载与粗筛已完成90栋；主任务使用过可见终端
`CoF-M world consistency training - visible`。旧下载、筛选终端保留结束日志。
协调器顺序执行轮换采集、审查、冻结清单、短训计时、长训及评估。
恢复时先确认旧协调器已停止，再在激活的 cofl-navigation 终端执行：

```bash
python -m cofl.experiments.cofm_research \
  --root artifacts/cof-m/multiscene-20261124
```

`research.lock` 防止两个协调器并发；成功阶段有 `*-success.json`，恢复时
跳过。训练用 `resume.pt` 恢复优化器和游标。意外中断的自有采集片段会清理
后重试，记录在 `recovery.jsonl`；几何不合格样本保留拒绝原因。
需要联网、GPU和桌面权限，本命令不会让受限会话自动获得这些权限。

筛选用5cm粗网格找候选；采集局部占据为1cm、质点场2.5cm、净空2cm，
相机为各房屋自动检测楼层上方20cm。路径必须接近实测窄口，在实际路径
法向附近±45°、每5°两侧测深，并用±2°邻近射线估计表面朝向，排除
斜量高估和拐角非对向表面。5个相邻断面中至少两个相邻断面符合宽度档，
有效最小宽度不得小于65cm。深度有效下限2mm，避免把合法2cm贴墙观测排除。
连续窗口还须包含至少
25cm接近和25cm离开。场始终是二维质点 teacher，无语言和整机构型 q。

导入会复用逐房屋navmesh和逐楼层完整栅格，再按局部窗口裁剪；缓存键包括
源资产签名、楼层、分辨率和高度等参数。真实场景对照中，单个crop导入由
37.25秒降至0.58秒，free栅格逐位一致，坐标一致；凭据在 `cache-validation.json`。

训练/验证/测试按原始房屋编号固定哈希划分，原17DR房屋因旧权重已见过，
强制放训练。裁剪用不同Studio键，但统计仍按原始房屋编号去重。
测试房屋由训练加载器排除，仅在最终只读评估时使用。`frozen-dataset/`
固定训练清单，采集目录后续变化不会偷偷增加训练样本。

`frozen-payload-inventory.json` 保存全部80623个引用文件的SHA256，包括RGB-D、
标签、teacher、位姿、场景栅格、测宽凭据和源GLB，合计约10.50GB。
`frozen-payload-summary.json` 按房屋记录123个候选位置分组；632条路线含同一
候选位置的多个起终点，不能称为632个独立窄口。相邻候选也可能属于同一门洞。
00:49 JST容量检查把旧cof-m实验、未采用资产及W&B缓存一起计入约24.09GB，
低于50GB。最终评估后仍须刷新容量检查。

复核冻结文件是否改变（只读检查，输出单独验证JSON）：

```bash
python artifacts/cof-m/multiscene-20261124/audit_frozen_payload.py --verify
```

小规模实际结果：3栋、6路线、170帧，约86MB；其中训练56帧，验证57帧，
测试57帧。这是测宽修正前的历史样本数；复核后剔除其中1条测试路线，
有效pilot为5路线141帧，训练56、验证57、测试28。训练/验证输入文件未变，
`pilot-correction-gate.json`记录了相同输入路径、原实验前mtime及内容SHA256。
3个epoch的中位训练时间为1.45秒/epoch（54对帧/epoch，
不含验证），不能直接当作扩大数据后的epoch时间。
在线运行：[pilot W&B](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/z6cfwpeu)。

同一栋验证房屋、同一冻结清单上的短训前后比较：

| 世界系相邻帧指标 | 原单房屋权重 | 短训练后 |
| --- | ---: | ---: |
| 方向差均值 | 4.46° | 2.83° |
| 方向差P95 | 15.09° | 8.89° |
| 分量向量RMSE | 0.01387 | 0.00739 |

这只是小样本链路验证，尚非多房屋最终结果。双端点A方案在该28帧诊断
路线中 teacher 与短训模型均仅2帧可行；之后存在无可行组合、参考过期。
不能把两次成功接续误差为0解读成整段可飞。回放使用录制COG、理想宽度
反馈和离线地图点/线段校验，尚不等同飞行闭环或AMB整机碰撞证明。

检查文件：`research-status.json` 当前阶段，`research-events.jsonl` 假设/对照/
评估记录，`collection-rejections.jsonl` 失败原因，`dataset-audit.json` 房屋/
容量/teacher一致性审查，训练目录 `wandb-run.json` 实际链接。
最终 `results.json` 包含冻结数据、验证和保留测试房屋结果；文件未生成时
不可声称该轮完成。在线W&B新增 `val/aligned_pair_*` 曲线，仍需以最终
固定数据的全量重叠点评估核查，不能只比较loss。

最终独立评估只加载对应split，保留全部已存标签的重叠world_index，额外输出
`by_house`、`by_width_bucket` 和 `near_gap`（距实测窄口0.75m内），不会把
全视野均值当作窄口附近误差。每次评估保存 `evaluated-policy.pt` 和检查点/
清单SHA256，便于复核各轮而不依赖后来可能覆盖的训练权重。

已完成的采样短对照：冻结14训练房屋、3验证房屋的34路线960帧；相同权重、
帧对顺序、3epoch/2283更新，对比均匀采样与50%查询取当前相机1.5m内。
后者全视野向量RMSE虽改善17.1%，窄口附近方向mean/P95/RMSE却恶化
3.6%/8.0%/5.7%，按事先判据不采用；主训练仍均匀采样。结果及完整配置在
`query-study-results.json`，两次实际在线运行：
[均匀采样](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/38gqaxsq)、
[近处加密](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/3p54q09p)。
这些是短对照结果，不能当作后续完整数据长训练结果。

完整数据计时：12833训练帧对/epoch，训练347.91秒、验证28.65秒，约6分17秒，
8小时估计77epoch。主长训在线记录在
[当前主训练](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/488yfgy3)，
此处启动记录不代表训练完成。
校准训练最后权重在同一3房屋3441验证帧上的初步结果：全视野已存查询的世界系
mean/P95/RMSE为1.718°/5.015°/.005280，旧权重为4.160°/13.459°/.017384；
窄口0.75m内为2.317°/6.757°/.005301，旧权重为5.097°/16.160°/.013435。
这些是原始神经预测的对齐统计，没有记忆平均；测试房屋尚未用于此比较。
数据、权重SHA和图在 `first-full-epoch-comparison.json` / `.png`，不能当作8小时
最终结果或飞行穿缝成功率。

只用query和goal、忽略RGB-D的固定解析负对照，在相同验证集上的帧间方向差
接近零（mean约2.16e-6°、P95约6.83e-6°），但teacher向量RMSE为0.07247，
高于一轮神经模型0.04115，并未通过既定拟合保护阈值0.06857。
它说明帧间稳定本身不足以证明障碍相关场预测质量。其单帧teacher方向误差
均值约10.10°，一轮模型约10.94°，也不能宣称神经模型在所有指标都优于它。
解析公式、输入范围和完整对照在 `analytic-goal-control.json` / `analytic-goal-control-comparison.json`；
这是验证集只读负对照，不参与模型选择，没有训练或测试集调参。

第一轮两小时时间预算已完成（18整epoch并保存第19个epoch游标），其综合loss
最优检查点在同一验证集上，全视野mean/P95/RMSE为1.910°/5.724°/.006771，
窄口附近1.710°/4.867°/.004010。相比校准一轮模型，全视野一致性较差、窄口
附近较好；不能概括为所有指标均提升。`first-long-round-comparison.json`保存
模型SHA、对照数据和下一轮假设。当前仍按原先逐房屋等权的全视野mean+P95
规则保留校准模型，未使用测试结果改变选择标准。

第二轮保持原数据/网络/损失，调度器已自动降到5e-5。训练额外保存
`policy-world.pt`：依据全部验证房屋的每对最多512个共有查询，按房屋等权的
世界系mean+P95暂选，带teacher拟合、向量RMSE和方向覆盖率保护。
原 `policy.pt` 继续保留综合验证目标最优模型。每轮结束对两个候选分别做全量
固定验证后才比较，抽样最优不等于最终最优。新增候选跟踪从第20个epoch开始，
不声称已经恢复此前未保存的逐epoch权重。恢复使用同一在线W&B和优化器状态。

02:27 JST在接触保留测试指标前，另预先记录窄口局部候选对照规则：按每个验证
房屋的0.75m窄口邻域mean+P95等权排序，仍使用相同拟合/RMSE/覆盖率保护。
它作为并列对照，原全视野模型选择规则保持不变。规则在
`final-local-comparison-plan.json`，训练结束后用 `cofm_local_selection --finalize`
冻结该候选，再评估保留测试；若与主模型SHA相同则复用同一次测试，不伪造
独立重复结果。当前preview由两小时候选领先，只是验证排序，不是测试结果。

已有验证预测还做了幅值退化检查：一轮模型的预测/teacher分量RMS比为0.963，
窄口附近为0.904；teacher幅值大于0.01而预测小于0.001的比例为0。
这批结果未出现整体趋零的现象。对teacher的RMSE为全零预测基线的0.330倍，
窄口附近0.572倍，仍有局部误差。凭据在各验证目录
`vector-amplitude-audit.json`；最终选择模型和保留测试也须复核。

接续初步诊断（同一轮权重、三验证房屋固定首路线85帧）：A有8帧可行，
5个可核对的0.2s接续中，两端点位置/速度跳量仅浮点舍入；B有14帧可行，
9个可核对接续中最大端点跳量0.328m。未覆盖的旧参考不计作零误差。
`reference-full-support-study/comparison.json` 保存明细。完整5m可见查询与原查询
在这些路线中结果相同（每帧最多3885点，原本就未触发4096上限），因此不能
把这些失败归因于抽样空洞。有效接续连续也不代表全部帧可行。
最终规划评估使用完整5m深度可见栅格，模型r/5归一化和规划约束不变；同时
保留失败、独立两端点接续计数和计算延时。该协议仍使用离线GT栅格点/线段
检查及理想跨度反馈，不是飞行闭环或整机碰撞认证。

首个失败几何也已核对：三条teacher-A路线中，两条继承旧参考后连线与精确
canonical场夹角为83.72°、84.04°，超出85–95°；另一条跨度0.620m且仍收缩，
触发当前0.60m下限。完整场定常不保证沿两条流线运输的连线始终垂直。
若起始两端点严格继承旧参考，该时刻不能同时任意旋转它们来通过角度条件。
凭据为 `reference-full-support-study/first-failure-geometry.json`。0.60m是本次
规划测试参数，尚未由真实AMB机构和飞控确认；本轮没有放宽它来抬高成功率。

采集最晚停止启动新片段的时间为00:30 JST；本轮在23:38候选全部检查完后提前
安全结束。优化截止08:25 JST，预留最终评估。
总截止09:00后不启动新实验；训练收到停止信号时保存断点后退出。
协调器不会在额度或会话限制后自动唤醒模型；环境恢复后需读取本节和
`docs/repository-context.md`、最新状态与日志，再继续检查实际进程和结果。


### 仅关闭85–95°角度门限的回放检验（2026-11-25）

没有重新训练。固定同一3栋测试房屋的首条路线、85帧及既有权重，重查完整5m
可见点场后，在同一组场上分别运行原规则与关闭角度规则；跨度、碰撞、视野、
速率、单调收缩、A历史和过期行为保持不变。原规则全部复现历史可行帧计数。
结果和权重SHA见 `angle-gate-ablation/comparison.json`，耗时约39秒。

| 固定场来源 | A：原门限→不查角度 | B：原门限→不查角度 |
| --- | ---: | ---: |
| 原单场景模型 | 3→7 /85 | 19→23 /85 |
| 主模型 | 9→6 /85 | 15→18 /85 |
| 局部候选 | 12→6 /85 | 17→20 /85 |
| canonical teacher | 13→6 /85 | 21→23 /85 |

A没有单调改善：放宽后，贪心排序会选择另一组更早出现的端点，然后跨度下限、
视野或旧参考时长不足会阻断后续接续。主模型一条路线在约0.620m跨度处因继续
收缩触及0.60m下限，另一条第1次更新时旧端点已出当前扇面；teacher的一例首个
参考只覆盖0.2s，下一步不能满足接续所需的旧参考时间范围。失败和过期未重置。
B可行帧小幅增加，但主模型最大端点位置跳量从0.3508增至0.4417m，局部模型从
0.3404增至0.7481m。不能仅按可行帧数宣称接续更好，也不能认为角度条件越严越好；
该检验说明单独去掉门限没有解决现有规划器的整体可持续性。

开关为 `EndpointFlowConfig(require_perpendicular=False)`，回放入口支持
`replay(..., require_perpendicular=False)`；默认True保留原流程。实验只在对照中
关闭，不改变已有训练结果或已完成主研究的模型选择。相关13项角度/接续测试通过，
其他跨度、速度、碰撞及扇面检查保持原义。可见终端为
`CoF-M angle gate ablation - visible`，未创建任何训练Run。
## 12. 五帧滚动窗口监督研究（2026-11-25，历史记录）

本轮与第11节的已完成研究分开。开始核时为2026-11-25 15:33 JST；用户的新截止时间仍是占位符，已询问，尚未安排正式长训练。不要沿用上一目标的18:00截止时间。当前只做实现、数据审查和有界短对照，不能视为整个目标完成。

新产物统一位于 `artifacts/cof-m/window-20261125-1533/`，该目录被Git忽略，不上传HF。复用 `artifacts/cof-m/multiscene-20261124/frozen-dataset/dataset.json`，SHA256为 `a62982b33acc746f30fd535da095517250852963c076899a4f875f82319f08b8`。20栋房屋、14/3/3房屋隔离划分及原数据不变；原主模型、局部候选和旧对照均保留。初始化为旧目录 `selected-policy.pt`，SHA256为 `c7b33db89df9a2993cf52e2daf90eb45bfe57cee77a117d8fb7571ee175f8e0c`。

`cofl.training.cofm_window` 默认5帧、stride1；窗口不跨路线/房屋/目标/时钟断点/重置或位姿跳变。训练窗口11,538个，验证窗口2,993个；一个完整五帧窗口epoch编码57,690帧（包含重叠重复帧），不等于57,690张独立图像。双帧窗口12,834个，其中允许没有公共观测的窗口，只对真实观测做拟合，时序项跳过并标记未测；旧双帧采样器排除了一个无重叠转移。审计见 `window-audit.json`：抽查51个五帧窗口，teacher世界系差最大约1.2e-7，没有发现路线断点。

每窗口采样最多256条至少被任意两帧看见的world_index轨迹，不要求五帧全部可见；每帧补足512个真实可见查询。用位姿把预测旋转到世界系，对每条轨迹的所有实际共视帧对计算向量MSE和余弦方向差，先平均该点的有效帧对，再平均有效点。五帧覆盖0.2/0.4/0.6/0.8s间隔；无重叠不是零误差。监督公式为 `10*teacher_MSE + 0.1*teacher_direction + 2*(10*world_MSE + 0.25*world_direction)`。先用常数时序权重，避免把调权收益混入窗口长度对照。

两组都以新AdamW、学习率3e-5、权重衰减1e-4、梯度裁剪1训练；每次更新处理10帧（5个双帧窗口或2个五帧窗口），逐窗口累积精确归一化的梯度。两组都冻结BatchNorm运行统计，仿射参数及其余编码器仍训练。DFormer的224像素各级7×7自适应平均池化，在训练端采用等价、无新增权重的整除平均池化，使CUDA反向可确定；checkpoint键与部署接口不变。部署仍只输入当前RGB-D、数值目标和查询点，**没有历史记忆**。teacher仍为同场景同目标的固定二维质点场，2cm硬净空、20cm相机高度、既有分辨率均不改。

模型选择在训练前固定：验证集三个房屋等权、0.2/0.4/0.8s三种间隔等权的方向均值加P95最小；要求teacher分量RMSE、teacher方向误差、窄口teacher RMSE各不超过初始化的1.1倍，每个间隔的世界系分量RMSE不超过1.1倍，逐屋有效方向覆盖率至少99%，整体幅值比0.7–1.3、非终点零向量比例不超过1%。保留零场及已有解析目标方向场作为防退化参照。未通过保护条件的训练候选仅作诊断，不冒充成功模型。

实现入口：

- `python -m cofl.experiments.cofm_window_audit --dataset artifacts/cof-m/multiscene-20261124/frozen-dataset --output <新的审计JSON>`：不训练的真实窗口审计。
- `python -m cofl.experiments.cofm_window_short --root artifacts/cof-m/window-20261125-1533 --tag <全新标签>`：在线W&B短对照、真实恢复检查及完整验证。应在可见终端运行，已存在标签不要重复启动。
- `python -m cofl.experiments.cofm_window_research --dataset artifacts/cof-m/multiscene-20261124/frozen-dataset --initial artifacts/cof-m/multiscene-20261124/selected-policy.pt --output artifacts/cof-m/window-20261125-1533 --deadline <明确的ISO日期时间+09:00>`：截止明确后，在可见终端启动协调器。正式步数/轮数需根据短测和截止时间确定，不能直接把默认轮数当作8h预算。

训练器 `cofm_window_train` 的 `--steps` 是累计优化步数，`--max-seconds` 是本次调用训练时限。超过600秒的调用必须提供带时区的 `--deadline`。只允许在线W&B；登录失败则报错，不改为offline。模型选择/测试协调器保存 `coordinator-state.json`、固定请求、每轮不可变验证快照及最终 `final-selection.json`；先固定选择，再访问以前用过的测试集。A/B保持原角度门限和其他约束，属于录制COG、理想跨度反馈的离线回放。

每个训练目录有 `resume.pt`（模型、AdamW、CPU/CUDA/NumPy随机状态、打乱顺序、窗口游标、步数/处理帧数）、`policy-last.pt`、`status.json` 和在线 `wandb-run.json`。恢复前先检查可见终端和实际进程；`run.lock`拒绝同目录并发。按 `status.json` 的 `resume_command` 补充更大的累计步数、时限和截止时间，并加 `--resume`；代码/数据/配置指纹改变会拒绝静默续跑。不要将首轮v1试跑恢复到v2训练代码。

首次非确定性GPU恢复检查发现权重最大差约1.8e-5，虽然RNG/游标一致，也不称逐位复现。早期 `pilot-validation-5` 使用了续跑后的61步模型，而双帧是60步，**排除该组为匹配对照**；新试跑在恢复前固定 `policy-step60.pt` 和 `resume-step60.pt`。严格确定性试跑又定位到CUDA自适应池化反向不支持确定性，失败Run和日志保留；后续采用上述数学等价池化重测。实际结果以本目录JSON和后续本节补充为准，不根据loss下降先宣称提升。

容量审计计入全部旧/新CoF-M资产和产物，并保守计入整套venv、Habitat、源码与文档；当前约34.4GB，限制50GB。协调器在每次子任务前检查并保留2GB余量，不擅自删除原数据/模型。没有账户额度监控，也不承诺会话或额度恢复后自动唤醒。

### 已完成的匹配短对照（正式长训练仍待截止时间）

最终有效对照为 `deterministic-v3-2/` 与 `deterministic-v3-5/`，各60次更新、600次帧编码；固定评估权重分别为各目录 `policy-step60.pt`。五帧Run随后额外走到61步只为验证恢复，不能用其 `policy-last.pt` 冒充60步对照。恢复参考 `deterministic-v3-reference-5/` 的61步连续运行与60+恢复+1在模型、优化器和全部随机/窗口状态上逐位相同，见 `deterministic-v3-recovery-verification.json`。

以下全部来自三栋验证房屋的3441帧原始预测，不是测试集，不使用运行时平均。每格为“世界系方向均值 / P95 / 向量分量RMSE”；有效方向覆盖率均为100%。

| 监督 | 0.2秒 | 0.4秒 | 0.8秒 | 等屋等间隔方向评分↓ |
| --- | --- | --- | --- | --- |
| 原初始化 | 1.718° / 5.015° / .005280 | 2.429° / 7.014° / .007637 | 3.294° / 9.368° / .010262 | 9.3673 |
| 双帧，60步 | 1.424° / 4.132° / .004474 | 2.064° / 5.964° / .006634 | 2.856° / 8.057° / .009068 | 7.9370 |
| 五帧，60步 | 1.470° / 4.259° / .004479 | 2.094° / 6.055° / .006587 | 2.874° / 8.192° / .009005 | 8.1040 |

双帧和五帧均通过事先固定的拟合/幅值保护；teacher分量RMSE分别为.040449/.040436（原.041148），幅值比分别.9518/.9431，无非终点零场。两组比初始化更连续，但**五帧方向评分暂时略差于双帧**，不能宣称五帧方法已胜出。逐屋、宽度档和窄口半径0.75m的完整多间隔指标保存在 `short-comparison.json` 及两个 `deterministic-v3-validation-*/evaluation.json`；图为 `short-validation.png`。零场teacher RMSE约.12472、原解析目标方向场约.07247，均超过拟合保护阈值，不能靠伪连续获胜。

在线W&B已向服务端核实：双帧 [5l0xjypf](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/5l0xjypf)，五帧 [kovh4p8z](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/kovh4p8z)，恢复参考 [ua67i0hg](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/ua67i0hg)，均finished且online；失败的池化尝试 [1qf99joz](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/1qf99joz) 保留为failed。服务端证据见 `wandb-verification.json`。

确定性双帧/五帧60步训练段分别约15.00s/7.34s，峰值已分配显存约0.438GB/0.897GB；其微批数量不同，吞吐有差异。没有跑完epoch：按短测估算，各自完整窗口epoch约642s/706s，这两个epoch的帧编码量不同，不能按epoch公平比较。每组完整验证请求至完成标记约63s（文件时间戳口径）。当前保守总容量约34.93GB<50GB。正式训练预算必须按相同处理帧数和优化步数，并为完整验证/测试/报告留时间；这些短测不是最终选模或A/B部署结果。

补充的共视点覆盖率定义为每对帧 `交集world_index数量 / 并集world_index数量`，累计点数后相除；0.2/0.4/0.8s分别为89.53%/81.10%/67.82%，由几何和存储观测决定，三模型相同。它与“共同点上有效方向100%”或“每对帧至少有共同点100%”是不同指标。见新目录 `coverage-baseline/`、`coverage-2/`、`coverage-5/`，只读复用预测，没有重新推理或读取test。`short-comparison.json`已包含此补充，补充前报告另存保留。上述匹配step60完整验证已追加至相应W&B Run的 `validation/*`；五帧Run另有恢复检查的step61训练点，比较时仍用step60模型。

本轮39项相关单测/回归通过，`git diff --check`通过。最终独立检查见 `requirements-audit.json`；正式训练、最终验证选模和测试A/B均列为待完成。更新后的保守容量约35.00GB，仍小于50GB。

恢复边界补查：协调器启动前会扫描实际运行的训练/评估子进程，发现同输出树的存活任务则拒绝重复启动，不凭过期状态文件判定退出。若进程在写完 `resume.pt` 后、发布状态或 `policy-last.pt` 前中断，协调器使用断点中的实际步数/帧数，并导出不可变 `policy-checkpoint-step-*.pt` 后再评估。模拟这种中断的协调器测试通过；用真实61步断点导出的快照已由部署类加载，全部参数与断点逐位一致，证据为 `coordinator-checkpoint-verification.json`。此次只检查和修复恢复流程，没有继续训练。

### 恢复目标后的600步有界短对照（2026-11-25 18:06 JST起）

目标恢复后仍未收到明确截止。为检查60步结论是否仅限于极短预算，追加一次不依赖截止安排的固定短对照：每组600次更新、6000帧编码，训练时限各240秒，保持原初始化、seed、查询量、归一化及所有超参数不变，不访问test。全部在可见终端 `CoF-M bounded 600-step matched learning curve - visible` 执行，窗口ID为 `0xdc00007`。新目录 `window-20261125-1533/pilot-step600/` 保留计划、两组独立在线Run、模型、优化器/RNG断点、完整验证、图表和报告；原60步结果不覆盖。

| 600步监督 | 0.2s：mean / P95 / RMSE | 0.4s：mean / P95 / RMSE | 0.8s：mean / P95 / RMSE | 等屋等间隔评分↓ |
| --- | --- | --- | --- | --- |
| 双帧 | 1.283° / 3.794° / .004367 | 1.885° / 5.574° / .006521 | 2.644° / 7.554° / .008849 | 7.2794 |
| 五帧 | 1.182° / 3.458° / .003895 | 1.715° / 4.975° / .005751 | 2.385° / 6.753° / .007841 | 6.6044 |

本次五帧方向评分比同预算双帧低约9.27%，与60步时暂时落后的结果不同。三个验证房屋逐屋评分降低约9.86%、12.19%、5.10%；65–85cm和85–110cm两档降低约9.59%、10.95%。窄口附近0.8s间隔的五帧mean/P95/RMSE约3.038°/8.550°/.006963，双帧约3.123°/9.118°/.007516。两组均通过固定保护条件；五帧teacher RMSE .040092、双帧 .040628，五帧幅值比.93996，未发现非终点零场。它是单seed、验证集上的初步证据，尚未证明保留测试集或A/B规划改善。

实际训练段耗时双帧144.24s、五帧69.31s；峰值已分配显存约.438GB/.897GB。两组处理帧数都为6000，但双帧包含3000窗口/5334独立帧，五帧包含1200窗口/4950独立帧；窗口结构不同导致采样组成不同，不能声称访问了完全相同的图像序列。完整窗口epoch仍未实跑，正式预算须在收到截止后安排。容量保守约35.39GB，原资产和基线不变。

W&B服务端已确认两组均online finished，step600及完整验证评分已同步：[双帧 rvozpl6j](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/rvozpl6j)、[五帧 bly00ct9](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/bly00ct9)。真实模型分别为 `pilot-step600/train-2/policy-checkpoint-step-0000600.pt` 和 `train-5/policy-checkpoint-step-0000600.pt`；恢复状态为对应 `resume.pt`。结果见 `pilot-step600/comparison.json`、`report.json`、`wandb-verification.json`，曲线为 `learning-curve.png`。这些是短试跑候选，尚未执行正式最终选模。

短对照入口 `python -m cofl.experiments.cofm_window_pilot --root artifacts/cof-m/window-20261125-1533 --steps 600 --max-seconds 240` 支持读取同计划断点，拒绝超过1200步/每组300秒的调用，并以锁和存活进程检查防止重复启动。该命令只用于本轮固定短验证；已有结果无需再跑。正式协调器及最终test/A-B仍等待明确截止时间。

### 正式训练已启动：截止2026-11-25 22:00 JST

用户随后明确“工作到10点”，按当晚22:00 Asia/Tokyo执行；前述等待记录现已解除。18:19 JST核时、检查无存活任务后，在可见终端 `CoF-M formal matched training until 22 JST - visible`（窗口0xe000007）启动正式协调器。每匹配轮双帧和五帧各5769步、57,690次帧编码；恰好对应一次完整五帧窗口遍历，双帧处理相同帧编码/优化步数，不能把两组都称为一epoch。首轮用于测真实完整遍历耗时，最多5轮，两轮无改善早停，预留1800秒用于最终验证/测试/报告。预计时长只用于安排，最终以实际步数与状态为准。

正式输出仍在新研究目录，子目录为 `train-2/`、`train-5/`、逐轮不可变 `validation-*-step-*/`。启动脚本 `formal-visible.sh`、终端信息 `formal-terminal.json`、进展 `coordinator-state.json` 和完整控制台 `formal-console.log` 均保留。双帧正式在线Run已创建：[97vufh4q](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/97vufh4q)；五帧Run到对应训练阶段才创建，不预先虚构链接。

恢复前先查实际进程和锁，不重复运行已存活任务。若协调器退出但子任务仍在运行，等待或检查该原任务；确认退出后，在可见终端用 `bash artifacts/cof-m/window-20261125-1533/formal-visible.sh` 恢复。同一计划读取已有断点和已完成评价，固定选择后才访问曾使用过的test。22:00后不启动新实验；本轮正式结果尚未产出，启动本身不算完成。

首轮双帧5769步验证评分8.436，差于正式训练前已存在的600步7.279。为保留公平对照，最终候选池同时纳入两组预先完成的共同600步快照，以及相同正式预算下的逐轮快照；评分与保护条件不改，不根据test改选。`preformal_candidates`核实短对照完成时间早于正式计划、两组各600步/6000帧、初始化/manifest和整个训练配置一致、权重SHA一致，证据在 `prior-validation-candidates.json`。

协调器维护时出现一次实际故障：父进程退出使子进程继承的W&B服务连接失效，五帧在约2100步遇到BrokenPipe；最后完整断点2070步可用。已核实原进程退出，修复子进程环境不继承 `WANDB_SERVICE`（保留登录设置），并在新可见终端 `CoF-M formal resumed from checkpoint - visible` 恢复同一Run `97x40eed` 的模型/AdamW/RNG/窗口游标。初始维护本意未中断训练，但日志服务依赖间接使子任务退出，不能描述成全程无中断。故障、修复和约30个丢弃后重算的更新/300帧见 `coordinator-recovery.json`；有效优化步数按恢复后状态计算，物理计算另加这部分，避免虚报预算。六项协调器测试通过，含候选指纹/时间与日志服务隔离；训练机制和超参数未改。

首个正式匹配轮已完成，两组均5769有效步/57,690帧编码。双帧训练段累计1384.91s，五帧两段累计666.82s，五帧完整访问11,538个窗口；该耗时不含维护停顿，五帧物理计算另有丢弃的30步。正式验证评分双帧8.43607、五帧6.44946；按共同候选池当前最优为双帧600步7.27937、五帧5769步6.44946。不能只拿退化的晚期双帧来放大五帧优势。第一轮审计见 `formal-round1-audit.json`；第二轮已启动，最终模型与test/A-B尚未确定。

### 最终结果：三轮后按预设规则早停，测试与审计已完成

用户截止为当晚22:00 JST。正式研究完成三个匹配轮后，五帧连续两轮验证未超过最佳候选，触发预设早停；没有为了耗满时限继续训练。每组累计17,307个有效优化步、173,070次帧编码，每帧512查询。双帧累计约68.20分钟训练段，五帧约32.93分钟；这些不含数据初始化、验证、维护停顿。五帧还实际执行了故障后丢弃的30步/300帧，物理总量为17,337步/173,370帧，断点恢复使其未增加最终模型的有效训练前缀。独立GPU训练缓存峰值（Torch allocated）约0.439GB/0.897GB，设备RTX5080 16GB，完整环境见 `formal-environment.json`。

| 匹配检查点 | 双帧验证评分↓ | 五帧验证评分↓ |
| --- | ---: | ---: |
| 预先600步/6000帧 | 7.27937 | 6.60439 |
| 5769步/57690帧 | 8.43607 | **6.44946** |
| 11538步/115380帧 | 8.97458 | 7.46872 |
| 17307步/173070帧 | 10.40942 | 8.34876 |

两组最大搜索预算相同，分别按验证集选取最好候选，选中步数并不相同：双帧600，五帧5769。固定选择文件 `final-selection.json` 的生成先于全部本轮test请求；测试后未调参或重选。`selection-freeze-audit.json` 和 `final-report/summary.json` 保存权重SHA及顺序核查。测试集是此前用过的三栋保留房屋，不称首次盲测。

以下使用完整2686帧的原始网络预测，同一world_index经位姿对齐后比较，不做运行时记忆平均。每格为“方向均值° / P95° / 向量分量RMSE”，RMSE沿用canonical场的归一化单位，不是m/s。

| 测试模型 | 0.2s | 0.4s | 0.8s | 等屋等间隔方向评分↓ |
| --- | --- | --- | --- | ---: |
| 原20屋初始化c7b | 1.626 / 4.767 / .005179 | 2.322 / 6.769 / .007595 | 3.197 / 9.215 / .010523 | 9.58042 |
| 验证选中双帧 | 1.193 / 3.505 / .004087 | 1.767 / 5.243 / .006233 | 2.510 / 7.380 / .008926 | 7.37540 |
| 验证选中五帧 | **1.076 / 3.252 / .003928** | **1.579 / 4.781 / .005895** | **2.206 / 6.570 / .008177** | **6.73044** |

五帧测试方向评分比选中双帧低约8.74%，比初始化低约29.75%。三个测试房屋GdvgFV5R1Z5/sKLMLpTHeUy/2azQ1b91cZZ的方向评分相对双帧分别降低10.34%/14.69%/2.93%；65–85cm、85–110cm两档分别降低8.24%/17.10%。所有共视点中的有效方向覆盖率为100%；存储可见点交并比在0.2/0.4/0.8s约88.53%/80.07%/66.35%，不把未共视区域算零误差。

窄口附近（测得窄口中心半径0.75m）结果存在取舍：五帧方向均值/P95均比双帧低，但向量分量RMSE从双帧的.003867/.005664/.008008变为.004164/.006150/.008338，分别高约7.66%/8.59%/4.12%。不能宣称全指标提升。只读误差分解 `near-gap-vector-decomposition.json` 验证了向量差平方=幅值差平方+长度加权方向差项；幅值差项实际降低，增加的是长度加权方向残差能量，角度均值/P95不能替代该能量统计。没有据此重选模型。五帧对teacher的整体/窄口RMSE约.032368/.036249，幅值比.96976，非终点零场比例0。

#### 同条件A/B接续回放

固定三屋首条路线共85帧，初始跨度.82m、最小跨度.60m、单调收缩、周期.2s、积分dt=.02s、前视半角45°、原85–95°夹角、碰撞和速率条件全部相同；teacher对照在各次评价中一致。A保留参考与有限龄世界场记忆，B每帧重选。以下是录制COG/相机轨迹和理想跨度反馈的离线回放，既不是数据可用率，也不是真实飞行成功率。

| 场来源 | A可行帧/85 | B可行帧/85 | A位置/速度接续检查数 | B位置跳量最大值m |
| --- | ---: | ---: | ---: | ---: |
| 原初始化 | 9 | 15 | 6 / 6 | .35083 |
| 双帧 | 9 | 15 | 6 / 6 | .46652 |
| 五帧 | 10 | 14 | 7 / 7 | .48788 |
| canonical teacher | 13 | 21 | 10 / 10 | .45951 |

五帧A已检查的位置/端点速度跳量最大约2.22e-16m/1.24e-14m/s，这是规划器延续旧参考前缀形成的条件接续，不能解释成神经网络零抖动。B对应10次位置/10次速度可测接续，另1次旧参考不覆盖，最大速度跳量约.11975m/s。不可测项保留None或计数，不填零。

五帧A最长连续成功观测为4帧，跨度.6s，录制COG距离约.15m；B为5帧/.8s/约.195m。该距离只统计观测点之间的录制COG，不外推最后一帧后的运动。五帧A的状态为10成功、28无可行组合、47参考过期；B为14成功、71无可行组合。未证明整段穿缝可持续。

具体失败：Gdvg和2az在约.620m当前跨度处，积分继续收缩会触及.600m下限；sKL的首次成功后失败帧，旧组合与中点流向夹角约95.568°，超过95°门限而无候选。其他阶段还有场支撑不足和旧参考过期。完整记录见 `first-failures-after-success.json`；积分候选失败次数与失败帧数分别统计。即使teacher也仅13/85帧通过A，说明当前固定规划协议仍有明显可用性限制。五帧A/B离线总计算P95约.03255s/.05197s，不含相机采集、通信和飞控。

#### 交付路径、W&B与恢复

下列路径均相对于 `artifacts/cof-m/window-20261125-1533/`：

- 五帧研究权重 `final-report/window-policy.pt`，SHA256 `91284365a433877d6ee2fca56d45b67ed7f06ec71b590a3d8a02ae8dfed9051a`；双帧 `final-report/pair-policy.pt`，SHA256 `aa01271ea2aa2f45c8d6c904022a4744c2897dd86209a5b2237ec288dc8b4236`。均为 `cofm_point_rgbd_v2`，224输入、d_model64，单帧RGB-D+数值目标/查询，无语言和历史输入。
- 全部配置：`study-plan.json`、`coordinator-request.json`、`train-2/config.json`、`train-5/config.json` 和 `pilot-step600/plan.json`。实际epoch/帧数/优化步数与硬件在 `final-report/summary.json`；详细全视野/near/逐屋/宽度档多间隔指标在 `raw-world-metrics.csv`、各 `test-*/evaluation.json`。
- A/B全部参考、失败与时延：`test-*/trained_A-references.json`/`trained_B-references.json`、`final-report/planning-metrics.json`、`first-failures.json`、`first-failures-after-success.json`。初始化参考只读复用旧研究，真实来源路径在评价JSON，不伪装成重新推理。
- 图表：`final-report/test-world-metrics.png`；对照历史与完整原始结果 `comparison.json`。源代码版本与依赖：`formal-environment.json`、两份保留的源码快照；修复后的调度与原始训练源码均保留。
- 在线正式Run：[双帧97vufh4q](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/97vufh4q)、[五帧97x40eed](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/97x40eed)。选中双帧来自预先短Run [rvozpl6j](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/rvozpl6j)。服务端已核实online/finished、有效步数17307及选中checkpoint/测试摘要，证据 `wandb-final-verification.json`。测试摘要明确指向选中模型，并非最后17307步权重。
- 最新完整恢复状态为 `train-2/resume.pt`、`train-5/resume.pt`，含模型/AdamW/RNG/窗口游标和顺序；它们是最后训练状态，部署用上述验证选中权重。训练已经结束，不能把较晚退化的 `policy-last.pt` 当作推荐模型。恢复命令：`python artifacts/cof-m/window-20261125-1533/resume-formal.py`。已完成时只报告结果地址；未完成时先检查原进程，期限内恢复同计划；超过原截止不擅自启动新研究。该命令已实际验证。

复现评价与报告可直接运行（只复用已完成结果，不重新选模）：

```bash
python -m cofl.experiments.cofm_window_report \
  --root artifacts/cof-m/window-20261125-1533
```

要重跑训练，应使用全新输出目录与新明确截止，先为该目录生成 `coverage-baseline`（用 `cofm_window_evaluate --reuse artifacts/cof-m/multiscene-20261124/validation-selected`），再运行同600步短对照，最后用正式协调器相同5769/5/2/1800参数。这样保留同一预先短候选池；只重跑正式阶段会改变可选择的checkpoint集合。源码与JSON保存了本次的完整实际参数，不用test重新选择。

上述完整复现已封装为只接受空的新同级目录的脚本。未来另行授权重跑时，在可见终端执行以下示例并填写适用的新截止时间（本轮没有执行该新训练命令）：

```bash
python artifacts/cof-m/window-20261125-1533/reproduce-study.py \
  --output artifacts/cof-m/window-reproduction \
  --deadline "2026-11-26T10:00:00+09:00"
```

它复用原冻结数据/初始化，依次准备基线、相同600步短候选、正式匹配训练、验证选模、冻结test和报告，训练仍强制在线W&B；保留容量与截止检查。脚本CLI已验证，本次已经完成的实际命令还完整保存在 `formal-visible.sh` 与各 `requests.jsonl`，不声称再次执行了整轮复现。

全量只读审计：80623个原冻结文件共10,496,363,353B逐一SHA验证无变化；旧主c7b与旧局部9d923模型均未覆盖。全部632条路线、19393帧、39,205,812个存储标签与各自固定canonical teacher核对，世界系最大绝对差约3.77e-8，确认2cm硬净空、20cm高度、2.5cm网格、无q维。证据 `frozen-payload-verification.json`、`canonical-all-labels-audit.json`。相关44项测试通过；数据/模型不提交Git、不上传HF。保守容量约36.60GB（含整个venv/Habitat、旧/新产物及测试/绘图临时目录），低于50GB。


## 13. 继续训练与穿口验证（2026-11-26，历史记录）

从前一轮验证最佳 `window-20261125-1533/final-report/window-policy.pt`（91284365...）warm start；旧最佳没有配套最佳时刻的完整AdamW状态，明确重新初始化AdamW，不冒充从旧5769步原优化器精确恢复。新训练自身的每次后续恢复都保存模型/优化器/RNG/窗口游标。所有旧结果和用户暂存区保留，不上传HF或Git数据，不重新生成训练数据。

新的 `cofm_overnight` 协调器在可见终端 `CoF-M continuation until 10 JST - visible`、窗口0x10c00007运行，初始terminal755340/coordinator755367。先做同初始化/seed/600步6000帧的3e-5与1e-5学习率短对照，其余监督、BatchNorm统计、5帧stride1和frame batch10保持不变。评分为7.19680/6.91631，尚未超过起始模型6.44946；选1e-5继续，而不是宣布已提升。在线Run分别为 [333avhpx](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/333avhpx)、[zhyd6pnu](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/zhyd6pnu)。

每2884个新增更新做完整验证，最多60个区间，连续6个区间无改善则早停，截止前留1小时做穿口回放/测试/报告，不因希望跑满时长而忽略退化。只有验证评分与原拟合/幅值/覆盖率保护共同通过才推荐新模型，旧最佳始终保留。最终模型配置固定后才使用原先用过的test，不根据test调参。当前只完成短对照及启动正式续训，整个goal尚未完成。

新根目录 `artifacts/cof-m/continuation-20261126-0009/` 内：request.json固定计划，state.json给真实阶段/child PID/候选/验证历史，console.log完整输出，terminal.json给实际命令；pilot-low-lr/resume.pt是当前选中支路完整断点，policy-checkpoint-step-*.pt为不可变检查点。恢复须先核实实际进程，新的coordinator用run lock和/proc禁止重复子任务。源码修复了“恢复时重复读取已推进支路的600步resume”问题：使用state中已保存的短候选，而非把后期状态伪装成600步。

穿口验证增加 `cofm_gap_passage`：沿路线在窄口中心前后各0.25m定义进入/离开面，检查记录是否覆盖两侧，以及这段每一帧是否有有效参考；时钟断点/未覆盖保持不可测。只叫“参考覆盖录制COG穿口段”，不当作闭环/实际飞行成功。初步只读检查旧验证路线，teacher_A/teacher_B与旧模型各3个可测录制穿口段、0个全程参考覆盖，结果 `recorded-crossing-baseline.json`。这不是几何不可穿越的证明，提示原参考协议/反馈假设需要独立审查。

真正改变COG后必须在新位姿重新获得Habitat RGB-D，不能拿旧录制帧当新位姿图像。现已新增 `cofm_gap_closed_loop`：理想有限速COG追踪、反馈跨度/yaw、每0.2s重新规划，网络在每个实际位姿经Habitat worker重新渲染。原速度/跨度/角度/FOV/净空门限保持不变；执行前检查插值弦线安全，不能把参考种子中心瞬移为实际COG。此诊断仍使用oracle栅格弦线安全及可达查询掩码，teacher更使用全局场，不是仅凭RGB-D的完整部署，更不是物理AMB动力学或飞行。

原每屋第一路线首帧在82cm初始跨度下全部不安全，6个A/B案例留在 `teacher-closed-loop/results.json`。另用固定几何规则扫描全部112条验证路线，68条存在窄口前至少25cm且82cm弦线满足2cm净空的录制位姿；按manifest顺序每屋选第一条、首个合格帧，不根据模型结果筛选。`initial-chord-scan.json`和`fixed-closed-loop-starts.json`固定此协议。第一批teacher与原最佳网络的A/B各6例均0完整通过；teacher为4例执行弦线碰撞风险而拒绝、2例无可行组合，网络为2例碰撞风险、4例无可行组合。原始记录在 `teacher-closed-loop-valid-start/` 与 `network-closed-loop-valid-start/`。碰撞风险导致停止，不能报作实际已经碰撞，也不能报作全程可行。这是三条窄口验证路线的诊断，不估计整个数据集的通过率。物理AMB机构和飞控执行仍不在当前已验证范围。“每天”重复任务在起始时间与结束日期确认前不配置，不承诺账户额度刷新后自动唤醒。

后续收尾协议已固定到 `cofm_overnight_report --root artifacts/cof-m/continuation-20261126-0009 --wait`，在可见终端 `CoF-M sensor-only queries - final diagnostics` 等待训练/测试完成，随后独立重评teacher、旧最佳和本轮验证候选。新闭环默认 `--query-support sensor`：世界格点仅由实际位姿和2.5cm格距确定，支持掩码只使用实际渲染深度，不访问teacher reachable；网络不接收世界teacher。teacher全局oracle、规划器栅格碰撞oracle与理想反馈仍独立注明，不称纯传感器自主部署。此前带oracle reachable的试验保留原目录，不与新协议混用。无有效深度时返回空支持，不计零误差。

独立 `cofm_gap_geometry` 在同样82cm初始跨度、60cm最小跨度、2cm采样净空下，先按跨度速率上限原地收缩，再在固定canonical空间路径的索引×5°yaw格上搜索；0.2s内最多2cm平移或5°旋转。三条路线初测2条找到弦线轨迹、1条在该受限格上无解；后者不是全空间不可穿证明。该oracle不受流线/FOV/85–95°门限约束，只用于区分空间与控制协议，不计入A/B穿缝成功。正式收尾会检查进入/中面/离开、实际跨度/速率，并保存实际新位姿RGB-D、原始世界预测和参考接续。

恢复训练在可见终端执行 `python artifacts/cof-m/continuation-20261126-0009/resume-visible.py`，脚本遇到原coordinator或子训练仍活着会拒绝重复启动；完成或过期也不会开启每日新训练。只重建最终诊断/报告用 `python -m cofl.experiments.cofm_overnight_report --root artifacts/cof-m/continuation-20261126-0009 --wait`，也应先确认原收尾进程没有继续运行，避免同目录并发。

验证续训退化后的额外预注册短对照：`temporal-weight20-probe/plan.json`。在相同旧best初始化、seed17、5帧/stride1、LR1e-5、600更新/6000帧预算下，仅将时序损失权重2提高到20，与已保留的同预算weight2短候选比较。依据是9252步teacher拟合RMSE仅+0.17%，而0.2/0.4/0.8s世界向量RMSE约+17–18%，需要验证监督强度是否不足；这只是待检验假设。仍强制online W&B，不加入部署记忆或修改teacher。只有验证全部保护通过且评分优于原6.44946才可进一步正式训练，否则停止该支路；不运行test来选权重。已有续训和原结果保留，不能将此额外对照收益归给训练步数。

权重20短对照真实结果：score4.829876，原best6.449457，同预算weight2为6.916306；0.2/0.4/0.8s原始世界向量RMSE比旧best下降25.6%/27.1%/27.6%，方向差均值下降22.3%/24.4%/25.6%。teacher拟合RMSE0.039775（旧0.040294），幅值RMS比0.9442、近零比例0、方向覆盖1.0，全部guard通过。`matched-temporal-probe-audit.json`核实两份600步训练config唯一不同项就是temporal_weight2→20（同seed/初值/数据/预算）。这是验证结果，尚不能称最终测试提升或穿缝成功。在线Run [5syl5dft](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/5syl5dft)。

已经按预注册条件进入 `cofm_guarded_continuation` 正式续训：沿用该Run和probe/train/resume.pt的AdamW/RNG/窗口游标，不重新初始化。每2884步验证、连续6次无改善早停、最晚09:00停止新训练并预留1小时验证/测试/实际位姿观测穿缝诊断，截止仍2026-11-26 10:00+09。当前权威状态是 `temporal-weight20-probe/formal/state.json`；根目录state/results仅指先前weight2/LR分支，不代表整个goal完成。正式best额外保存 `formal/best-resume.pt` 和best-resume.json，以便以后从验证最佳的完整优化器状态恢复，而非只有weights；最后训练状态仍在probe/train/resume.pt。恢复本支路：`python -m cofl.experiments.cofm_guarded_continuation --root artifacts/cof-m/continuation-20261126-0009`（必须在可见终端；锁和/proc拒绝重复活动子任务）。

首次正式weight20验证3484步score4.272399，继续通过guards，并已保存同一步best-resume.pt。进展以formal/state为准，不把原weight2分支的结束当整个goal完成。总收尾已由可见终端 `CoF-M complete research audit and report` 中的 `cofm_research_finish --root ... --wait` 等待strong完成，最终主报告是 `research-final.json`（不是早期weight2的final-summary.json）；它汇总三训练臂的实际更新/编码、原始多间隔test、sensor-query真实位姿A/B、源码快照、资产SHA、W&B与包含CUDA缓存的容量。

额外独立候选密度诊断：`EndpointFlowConfig.candidate_spacing_m` 默认0.1m，保留所有主对照原行为；closed-loop命令可显式加 `--candidate-spacing 0.025`。该项只细化搜索中心，不放宽85–95°/跨度/速率/FOV/碰撞门限，不修改teacher。解析偏心通道测试证明10cm候选确实可漏掉合法组合；3条真实验证路线的teacher加密后仍0/6完整穿口（`teacher-dense-proposals/results.json`），所以不能将原失败简单归因于网格稀疏，更不能把该独立诊断混成神经训练提升。主要A/B训练前后仍用0.1m候选。新增相关19项测试通过。

障碍方向自审（仅验证、独立诊断、不改既定选模）：`obstacle-response-validation-6368/results.json`。teacher相对直指目标方向偏离≥30°的224190个点（约3.2%）上，旧模型/weight20-6368的teacher方向误差均值64.32°/64.64°，直指目标负对照63.89°。因此总体world consistency改善并不能证明神经场已学会关键绕障转向；新旧模型在此处仍明显不足。原解析负对照validation frame jitter≈0但GT component RMSE0.07247，也保留在multiscene-20261124/analytic-goal-control.json，不能因其一致性零就说它更好。

基于这一validation证据，预注册额外 `turn-balanced-probe/plan.json` 的600/2400步同预算对照。`cofm_turn_balanced_train` 是独立采样适配入口，不修改仍在运行的四个训练核心文件；把普通监督extra查询的一半替换为teacher大转向点，时序anchor/帧顺序/原随机流/512总queries均保持。额外采样随机数由原RNG状态哈希派生，原RNG不前进；checkpoint身份额外记录适配器SHA/策略，部署网络与teacher未变。16项窗口/采样测试通过。先做600步，再做到2400并补同预算uniform20控制；门限为标准guards、critical30角误差至少比旧best降低5%、critical GT RMSE不变差、方向coverage≥99%、world评分不高于同预算uniform20的110%。不根据test调采样；新Run [ta53oi6s](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/ta53oi6s)。

`research-final.json`将先表示uniform20阶段汇总，整个goal仍须等待此采样短对照及合格时的后续处理。当前总状态入口 `current-run.json`；最终全goal总交付文件计划为 `goal-final.json`，不能因phase1 final-summary或phase2 research-final产生就宣称整个目标完成。

采样probe的600步未通过：world score6.032451（同预算uniform20为4.829876），critical30角误差64.63°仍未降低，按原计划继续2400，不据此宣称改进。`turn-domain-audit.json`核实大转向点仅约0.9%距目标<10cm、1.1%<20cm；62.3%距栅格障碍<10cm、77.5%查询半径<1.2m，说明问题不主要是终点离散伪影，确实涉及近场障碍区域。

独立的 `perfect-goal-sink-control.json` 是无需网络的机制核查：空旷空间完美定常 F(P)=(G-P)/5，仍使用原A/B跨度/速度/FOV门限。目标距COG2/5/10m时，两模式分别在约0.40/1.20/2.56m进度处因后续span将低于0.60m而停止；没有障碍或网络误差。对同一连续流线对，有 w/||G-C_ref|| 保持常数，故最大reference进度 D0*(1-w_min/w0)；B重选会重置对应流线族比例，不能把单次公式当B全局绝对上界。此结果只针对当前“同点目标汇聚+原始双流线积分+硬最小跨度”协议，不证明所有端点规划不可行；不能靠降低网络抖动保证解决。teacher仍保留原质点定义，没有私自改goal边界或取消最小跨度。公式单测通过。


帧间一致性机制示意图：[两帧对齐同一世界点](../artifacts/cof-m/continuation-20261126-0009/frame-consistency-schematic.png)。局部预测先按各自位姿旋转到世界系，再比较同一共同可见点的方向及向量分量；训练为五帧滚动监管，部署仍为单帧输入。该图不是实测指标。

## 14. 多窄口AMB研究最终交付（2026-11-29）

本轮训练、固定测试和缓存回放已结束；10:02 JST自动报告生成，16点后完成最终复核。没有仍在运行的训练/推理进程。原始实验记录保留，不因失败改写。主目录 `artifacts/cof-m/multigap-20261128-2240/`，最终审计 `delivery-audit.json`，缓存汇总 `goal-final.json`，逐episode `report-final/summary.json`。本轮是几何研究，不是实飞部署验收。

### 训练、模型与在线曲线

训练在可见终端运行，在线 [W&B d4fg1nqb](https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/d4fg1nqb)。从旧标准五帧主分支15020步完整模型/AdamW/RNG/窗口游标恢复，网络、teacher、loss、采样和超参数未改：RGB-D DFormer，5帧/stride1，batch10，queries512，seed17，lr1e-5，temporal_weight20。部署仍单帧RGB-D＋数值目标＋查询点，无语言、历史输入或q。

实际新增52512更新、525120帧编码，19个训练段。纯训练测量6039.75秒（1小时40分40秒）；墙钟从11月28日22:42:49到29日03:54:40约5小时11分50秒，包含验证和长等待，不能全部算训练。已查明00:16:26—03:18:40约3小时02分是在线W&B `finish()`因DNS/API超时重试而阻塞，不是训练或额度等待；证据在 `training/wandb-finish-gap-evidence.json`。最后训练快照03:53:19，协调器03:54:40因预设连续6次验证不改善早停，所有训练在04:00之前结束。06:00只记录进展，10:00停止新实验并执行审计，不以等待时间冒充新增训练或实验。分段证据在 `training/final-review.json` 与 `training/train/requests.jsonl`。

验证选中的诊断权重是50228步 `training/diagnostic-policy.pt`；最后完整断点是67532步 `training/train/resume.pt`。二者不同，50228没有配套的完整最佳时刻优化器，不能把最后断点说成最佳时刻精确恢复。`training/qualified-policy.pt`未产生，`qualified_policy=null`。选中模型关键绕障方向误差63.664°、分量RMSE0.170624，仍未通过预先的57.505°/0.164255限制。诊断选模依据验证集，固定后才做原已使用的test，不称首次盲测。

W&B服务端Run为finished。原summary部分指标曾停留第一轮，部分历史optimizer_step标签偏10步；本地checkpoint-SHA绑定记录为准，最终复核状态见 `training/wandb-final-review.json`（若存在）。不得直接把旧summary字段当最终模型指标。

| 测试帧间隔 | 方向差均值：旧→新 | P95：旧→新 | 分量RMSE：旧→新 |
|---|---|---|---|
| 0.2s | 0.6221°→0.5610° | 1.8990°→1.7458° | .002455→.002415 |
| 0.4s | 0.8821°→0.8058° | 2.7318°→2.5625° | .003611→.003512 |
| 0.8s | 1.2306°→1.1258° | 3.7525°→3.5531° | .005145→.004868 |

总体方向评分4.24036→3.86723，下降8.80%。方向覆盖率均100%，共同可见点覆盖分别88.53%/80.07%/66.35%，没有重叠不计零误差。这里是原始网络向量转到世界系的指标，不使用运行时记忆平均；场单位不是m/s。逐屋方向均改善，但部分房屋/宽度档RMSE略退化，不能宣称所有指标改善。全部分组结果见 `fixed-test/evaluation.json`。图：[训练与绕障验收](../artifacts/cof-m/multigap-20261128-2240/training-final-curves.png)、[测试前后](../artifacts/cof-m/multigap-20261128-2240/test-consistency-before-after.png)。

### 场景、机构与真实结果

复用20屋、632路线、19393帧，数据在 `artifacts/cof-m/multiscene-20261124/frozen-dataset/`。原14/3/3房屋划分未变；80623个冻结文件及旧基线SHA未变。没有生成新训练数据，没有向Git/HF上传数据；仅产生少量独立诊断场景及实际位姿RGB-D。

按几何条件筛选17个非test房屋20楼层，固定两条真实任务：29hnd4uzFmX的82.45/84.26cm窄口，s8pcmisQ38h的83.10/75.68cm窄口。清单 `scenes/prepared.json`，图 `scenes/serial-gap-selection.png`。两屋均训练屋，非未见房屋泛化测试。原teacher没有被强制经过居中参考：`canonical-path.npy`为原场路径，`path.npy`仅几何进度参考。

AMB按已有机构资料构建单自由度几何代理：e13=.30+q、e24=.30−q，q∈[−.10,.10]，body＋四arm＋四rotor共9个实体；没有惯性、空气动力学、CAD附件或飞控。任务坐标将Arm1轴定义在body+x的45°，相机固定body+45°与其共线；伸缩不转臂轴。高度20cm、RGB-D90°视野，每0.2s反馈实际COG/yaw/q。所有网络观测来自实际新位姿Habitat渲染。场景真值栅格提供碰撞保护，不称纯视觉安全保证或家具三维高度带认证。

初始q=−.01使Arm2/4跨度.82m。两轴外宽为.77+2q及.80−2q；压缩一个轴至.60m会让另轴达到.97m，真正最大直径最小.785m。不能把压缩轴一直称为“最宽两点”。

29h有368状态的全9实体几何可行轨迹，细化运动净空下界2.240cm；s8几何搜索耗尽60000状态预算，未证明可行或不可行。因此29h是已有可行性校准的主要诊断，s8只作探索性失败，不用于证明“可行环境下算法必败”。部分早期回放先于几何可行性确认，保留为探索记录，不冒充按顺序预验证的正式证据。

原teacher、旧网络、新网络在两真实任务原方案中各0/4完整通过；合成74cm双门原方案也各0/2。正式报告共26组52个A/B episode：早期短pilot2例单列，真实v1为20例，真实总速度约束版本20例，合成约束版本10例。早期执行器只分别限COG/yaw/q，发生实体点超0.5m/s，不能计有效成功；独立 `execution-bounded` 对同一状态增量统一减速，teacher和旧新网络公平重测，均没有超速或完整双门通过。实际空间入口/中心/出口穿越和接续覆盖在 `report-final/` 逐项记录；不可测保留null，不用最近路径进度替代穿门。

长任务同时是显著分布外输入：训练实际帧目标距离最大1.90066m，P95=1.42189m；29h/s8/合成任务起距为4.539/14.056/9m。故失败不能证明网络无法表达葫芦流线，也不能认定距离是唯一原因。未为此擅自改目标协议或训练数据，复核在 `scenes/goal-distance-independent-audit.json`。

### 葫芦流线：改了什么、验证到哪里

独立新场使用平滑正包络h(x)，F=(1,y·h′/h)，使y/h沿流线不变。它增加宽度包络的横向收放分量，替代原Dijkstra势梯度；不增加q、历史输入或神经模块。它是利用已知几何构造的解析teacher候选，现有网络没有用它训练。

较强对照 `hourglass-original-proposals-retry1/` 保留原前方候选、±45°视野、角度、速率和A/B接续。仅新场还不够：需明确允许展开，并固定跟踪横向Arm2/4。该组合A、B都通过两个合成74cm门并抵达终点，所有参考端点视角≤42.337°/44.936°，全9实体细化运动净空≥2.409/3.762cm，材料点速度上界≤.2202/.4225m/s。A的参考拼接近机器精度只表示前方虚拟参考接续，不表示实际端点零跟踪误差。

原“当前真正最宽pair”模式仍未通过；成功A/B分别有112/215帧的跟踪对不是最大直径对。故结论是“新场＋展开＋固定横向配对在此合成几何任务可行”，不是原最宽pair算法或NN部署成功。另有匹配起终点的 `hourglass-original-proposals-matched-start/`，原始COG播种与弯曲流管只是较弱机制诊断，不能混作扇面部署结果。图：[实际横向收放与纵向耦合](../artifacts/cof-m/multigap-20261128-2240/hourglass-executed-spans.png)。

附加harmonic/Poisson各8组raw-domain实验均未通过第一门；harmonic依赖起点源，不能直接匹配现goal-only网络，Poisson只依赖地图与目标但改变了势方程及目标区域。这些实验仅执行保护保留2cm，PDE自身自由域未统一2cm，预想的 `full025-clearance020` 修正版未执行，因截止不补跑；明确排除same-clearance公平结论，属于后续计划。不存在“PDE已经解决全域收放”的结论。h包络也未证明任意分叉房间、全自由空间种子或终点收敛；部署宽度增加是否改善飞行稳定性需要动力学/实飞，本轮未验证。

### 视频、配置、复现与恢复

- [新解析A＋实际Habitat RGB-D](../artifacts/cof-m/multigap-20261128-2240/amb/synthetic-rgbd-originalA/actual-habitat-rgbd.mp4)：50帧实际位姿，非NN；无AMB自遮挡。
- [真实MP3D几何轨迹](../artifacts/cof-m/multigap-20261128-2240/amb/search-29hnd4uzFmX-floor-0-pair-06-10-600s/trajectory.mp4)：非flow/NN成功。
- `report-final/`：原teacher/旧新NN各组第一人称、第三人称代理、俯视场及宽度曲线。52个对照MP4均可解码，12个单帧clip只展示初始失败，不能称完整运动视频。第三人称是栅格挤出/机体代理，不冒充家具mesh。
- 配置与身份：`request.json`、`training/plan.json`、各 `protocol.json`、`*-events.json`、源SHA快照。数据清单哈希a62982b3…f08b8，全部实际命令在日志和请求JSONL中。
- 断点：`training/train/resume.pt`；诊断权重：`training/diagnostic-policy.pt`；旧模型仍保留。总占用约43.88GB（含环境、CUDA缓存和临时产物），低于50GB。

截止后不要执行旧deadline命令。只重建缓存图表（不训练、不推理），使用空的新目录：

```bash
python -m cofl.experiments.cofm_multigap_report \
  --root artifacts/cof-m/multigap-20261128-2240 \
  --output artifacts/cof-m/multigap-20261128-2240/report-rebuild
```

未来另行授权继续训练时，先确认原进程已退出，在可见终端复制最后完整状态到新目录，保留本轮全部结果和旧W&B身份：

```bash
python - <<'PYRESUME'
from pathlib import Path
import shutil
src=Path('artifacts/cof-m/multigap-20261128-2240/training/train')
dst=Path('artifacts/cof-m/multigap-resume-new')
dst.mkdir(exist_ok=False)
for name in ('resume.pt','config.json'):
    shutil.copy2(src/name,dst/name)
PYRESUME
python -m cofl.experiments.cofm_window_train \
  --dataset artifacts/cof-m/multiscene-20261124/frozen-dataset \
  --initial artifacts/cof-m/window-20261125-1533/final-report/window-policy.pt \
  --output artifacts/cof-m/multigap-resume-new \
  --window-length 5 --frame-batch 10 --queries 512 --seed 17 \
  --lr 1e-5 --temporal-weight 20 --steps 70416 --max-seconds 600 \
  --deadline '<填写未来的带时区ISO时间>' --resume
```

这是从67532最后状态恢复，不是从50228诊断最佳精确恢复；新目录不复制wandb-run.json，所以训练必须创建新的在线Run。命令仅交付，截止后未执行。

## 15. 20屋扩展评估与RGB-D建图对照（2026-11-29，历史记录）

用户另行授权扩展现有模型评估，不训练、不修改权重。根目录 `artifacts/cof-m/map-benchmark-20261129-1739/`。固定20屋每屋1个8帧窗口，共160帧；14训练屋、3验证屋、3先前已用过的测试屋分开报告。所有首帧初始AMB9部件净空≥2cm，选case不看模型结果；实际所选目标距离≤1.40m，属于原训练范围。部分窗口在路线后段，不能描述为全部是接近窄口。

主对照是：单帧RGB-D建图＋原PointTeacher、参考地图＋相同正确数值目标＋原PointTeacher、同帧RGB-D＋目标的冻结神经场。主模型为前轮50228步诊断模型（非合格部署模型），旧模型只作附加对照。无语言、YOLO或新训练。原场的2.5cm网格、2cm硬净空、安全带2cm/权重5保持不变，20例重算GT场与冻结字段逐项相符。

建图只使用当前深度、相机内参/已知位姿和有效像素，按optical-Z回投影；世界对齐2.5cm格、3m半径、15—25cm高度带。free/occupied/unknown独立保存，未知阻塞为保守主对照，未知暂按free是显式optimistic附加组；五帧静态证据融合另列，不能称与单帧网络观察预算相同。目标未知不给它偷偷补成可达；场不存在记缺失与覆盖率，不记零误差。

参考地图是已有fine-crop floor/navmesh栅格，不是全屋真实家具mesh，也不等价深度高度带。GT场零拟合误差是相同teacher恒等参考，不能证明teacher本身无误。地图与NN都共享工作区范围、精确位姿和正确目标；只在评价时使用GT可达/字段，mapper与NN不接收GT占据图或查询free-mask。

已有raw结果：全体条件方向误差map1.618°/NN8.438°，map覆盖77.36%/NN100%。更公平的三方法共同支持上是map1.618°/NN7.889°；验证＋测试屋共同支持map1.148°/NN8.354°，覆盖70.13%。但严格map在保留屋关键转向区仅68/2275点=2.99%有支持，不能把条件小误差说成困难区域普遍胜出。optimistic和history5的额外假设单列；完整数据 `raw-fields/results.json`，独立审查 `raw-independent-review.json`。

raw比较不做运行时场记忆平均。闭环另每步重新渲染实际RGB-D，原A/B控制器的候选只检查共同工作区边界；GT障碍仅在参考选定之后用于碰撞风险评分并终止，不替方法筛选其他候选。NN能查询当前扇面内的遮挡点，其场补全先验不等于观测真值。它是相同field-only控制器对比，不是最强的map-aware碰撞规划系统；若三者都失败，不能据此否定局部地图。AMB模式用原2cm/0.5m/s等条件，point诊断仅质点0.2m/s、0.35m前视与0.35m目标邻域，不是完整AMB穿缝或精确停泊。

可见终端：`CoF-M 20 houses RGBD-map vs reference-map vs neural field`（raw已完成），`CoF-M three-method actual-pose closed-loop comparison 20 houses`，及独立point/预热计时终端。时延初步日志缺少部分查询成本与预热，不能直接据之声称神经架构更快；完整计时将在所有渲染退出后执行，区分CPU原型地图流水线、GPU神经计算、GT冷求解/热查询以及不可解快返回。

缓存复现（空新目录）：

```bash
python -m cofl.experiments.cofm_map_report --root artifacts/cof-m/map-benchmark-20261129-1739 --output artifacts/cof-m/map-benchmark-20261129-1739/report-rebuild
```

模型评估命令与case清单在 `raw-visible.sh`、`closed-visible.sh`、`cases/selection.json`；当前新任务尚未全部完成，闭环/完整计时以实际结果文件为准。所有资产沿用旧数据，仍保留50GB上限，数据不进Git/HF。


## 16. 解除配对限制、续训与公平对照（2026-11-30）

本节和页首是当前入口；第7—15节保留历史过程，不代表仍有训练在运行。所有相对产物地址以下列目录为根：

```text
artifacts/cof-m/relaxed-amb-20261130-1103/
```

原始规则在 `planning/endpoint_flow.py` 保留。`relaxed_supported_endpoint.py` 为本轮纯解除限制v1b：Arm1/3与Arm2/4均可选、方向枚举覆盖无向180°，不再强制85—95°；原中点有限/非零、视场、跨度、单调收缩和速率条件保留。为消除隐藏固定航向偏好，候选排名改按实际yaw/构型运动量；这些变化均在独立模块，没有覆盖旧规划器。A锁住物理端点身份，B可以换轴，但换轴须通过耦合逆解，不能直接拼接不同轴的端点。

机构仍为简化平面代理：e0=0.30m，e1=e3=e0+q，e2=e4=e0−q，q∈[−0.10,0.10]m；中央机身、4臂、4旋翼包络共9实体。两条外跨度为0.77+2q和0.80−2q，缩短一轴会伸长另一轴。实际COG≤0.2m/s、yaw≤0.8rad/s、q≤0.125m/s，并保留实体运动速度限制；每0.2s更新。相机位于COG水平位置、body固定+45°、高20cm，随实际新位姿重渲染RGB-D。未包含CAD、惯性、空气动力学、飞控和机体自身遮挡。2cm GT检查只作事后观察并在危险提议执行前结束回合，field-only不利用它重选动作；这种测试安全终止不是视觉部署避障保证。

主方法是单帧RGB-D局部地图＋原PointTeacher、匹配15—25cm扫描表面参考＋同一目标＋同一teacher、单帧RGB-D＋数值目标＋冻结NN。地图保留free/occupied/unknown；主组unknown阻塞，乐观未知和最多5帧历史独立列组。mesh不是封闭实体真值，原宽度档不是新高度带校准门宽。v10额外使用各方法自身可得地图筛选机构候选；NN也只能用自身RGB-D地图，GT仅reference组可用。该保守前视地图缺少完整机体周围支持，因此不是最强地图导航基线。

| 组别，固定7路线 | 参考地图＋teacher | 保守局部地图＋teacher | 旧NN50228 | 本轮NN73900 |
| --- | ---: | ---: | ---: | ---: |
| 原规则A/B | 0/14 | 0/14 | 0/14 | 未作为原规则主组重复运行 |
| 解除限制v1b A/B | 0/14 | 0/14 | 0/14 | 0/14 |
| 独立v10 A/B | 1/14 | 0/14 | 0/14 | 0/14 |
| 自适应质点，探索诊断 | 6/7 | 5/7 | 6/7 | 6/7 |

质点纯目标负对照也是6/7；最后一行不支持学习收益，也不替换完整AMB结果。v10的一个B成功为训练屋案例，A没有成功，不能证明连续参考A已跑通。成功案例视频 `visuals-v10/v10-cached-rgbd-diagnosis.mp4` 包含原窄口平面、9实体和实际轨迹；终点step66没有RGB-D，视频明确显示缺失，没有沿用step65冒充。新旧NN失败视频 `visuals-neural/{initial67532,selected73900}.mp4` 是固定首条主路线，标明实际缓存观测及网络箭头。

训练是同配置完整恢复，不增加神经模块。验证选模同时检查世界系一致性、teacher拟合、关键转向、幅值、近零输出与覆盖；不根据测试调参。本轮关键转向均值约63.67°，未通过资格，不能把73900称为可部署模型。新增训练耗时约19分20秒而非跑满时长，是关键转向平台期触发早停。最后断点含Adam、CPU/CUDA RNG、查询/排序RNG、order/cursor和累计帧数。

| 文件 | 用途 |
| --- | --- |
| `training/diagnostic-policy.pt` | 验证选中73900，SHA `44b29bde4ebeb92e1c628fac7c7e7445b230db1b7d4331e4b9484e02f47c8d83`，未合格 |
| `training/train/resume.pt` | 最后76784完整断点，SHA `3fd24e2f6a03e922e67d6f59de87ef851875defd3c9bb2c162853a399e30c273` |
| `training/results.json` | 初始化、选模、早停、每轮训练预算、W&B |
| `final-field-overlay/report/` | 20屋60路线逐屋/split/宽度/关键区域原始场与世界系一致性 |
| `selected73900-test/evaluation.json`、`initial67532-test/evaluation.json` | 完整2686测试帧、3屋结果 |
| `delivery-final/summary.json`、`closed-summary.csv` | 最终主报告与逐组闭环表 |
| `audit/requirements-76-final.json` | 76项要求的证据审查及受限项 |
| `source-snapshot-final.tar.gz`、`source-snapshot-final.json` | 最终源码、全部相关测试、两份文档快照与SHA |
| `audit/full-label-numeric.json` | 全19393帧数值一致性；不是物理几何认证 |
| `audit/direct-path-difficulty.json` | 全60路线质点直达难度；主7中6条直达净空合格 |
| `audit/final-independent-review/` | 独立结果解释审查 |
| `audit/capacity-accounting-variance.json` | 实际磁盘占用超限及纠正记录 |
| `audit/control-prediction-temp-cleanup.json` | 本轮68132临时缓存清理SHA及重建argv |
| `audit/*observation-archives.json` | 观测数组无损压缩清单；原字节SHA、归档SHA及恢复信息 |

用户命令均假设激活cofl-navigation并位于仓库根目录。当前恢复检查只读，不会训练、杀进程或重复仿真：

```bash
python -m cofl.experiments.cofm_relaxed_recover
```

纯缓存汇总可在新目录重建，不需要被清理的临时预测数组：

```bash
python -m cofl.experiments.cofm_relaxed_delivery \
  --root artifacts/cof-m/relaxed-amb-20261130-1103 \
  --output artifacts/cof-m/relaxed-amb-20261130-1103/cached-review-new
```

输出目录必须未存在。实际容量审查：

```bash
python artifacts/cof-m/relaxed-amb-20261130-1103/audit/runtime-capacity-audit.py
```

不要将仅weights的diagnostic-policy当作完整恢复；不要在原training目录重启已早停训练。若以后授权新实验，必须新目录、未来截止时间、新在线Run，先读原config、完整resume身份及模型保护记录。已完成临时推理的精确重建argv保存在上述清理清单；截止后本轮只允许读缓存/审计，不执行该推理命令。不要批量恢复全部压缩观测而突破50GB；只恢复当前核查所需帧，或用gzip直接读取。

完整流水线计时在 `timing-selected73900/results.json`，预热3、重复5、CUDA同步；NN约5.8—6.9ms，保守地图可解帧约44.6—56.0ms，GT冷求解约10.2—13.9ms、热查询约0.21—0.45ms，仅本机原型。缺失planner_s的闭环记录只报provider耗时，不填0伪称完整控制延迟。仿真0.2s周期不证明实现能实时5Hz运行。


本轮交付边界：研究和对照已执行，但没有得到合格部署模型。受限项包括机构几何代理、扫描表面非完整实体、20屋原始场与仅6屋机构可行证据的覆盖差异、单前视保守地图不是最强几何导航系统、只提供代表性成功/失败视频，以及曾发生的实际磁盘块容量超限。逐项审查保留这些受限记录，不宣称全部要求均通过。下一步优先修整机参考提取与真实观测支持，再构造确实需要绕障的固定任务；标签几何改变、validity头或teacher改动均需另行独立对照，不能仅追加长训练。


## 当前存储政策：100GB（2026-11-30用户更新）

本节取代历史实验中的50GB约定。按文件系统实际分配空间统计，硬链接去重；同时报告内容大小。旧实验记录中的50GB仍是当时约束，不回写历史。

项目根目录：`/home/kuma/ros/learning_ws/CoFL`。以下给出项目专属存储的最大目录边界，不展开某一次实验的命名目录：

| 地址 | 内容 |
| --- | --- |
| `/home/kuma/ros/learning_ws/CoFL/artifacts/cof-m/` | CoF-M房屋资产、训练数据、模型、断点、实验结果、日志、视频和维护记录 |
| `/home/kuma/ros/learning_ws/CoFL/.habitat/` | 本项目独立Habitat环境 |
| `/home/kuma/ros/learning_ws/CoFL/.venv/` | 本项目Python环境 |
| `/home/kuma/ros/learning_ws/CoFL/reproduce/` | 复现与验证脚本，不是训练数据目录 |

`~/.cache/uv`、`~/.nv/ComputeCache`等是跨项目共享目录，不能当作本项目独占目录整批删除。容量审计应说明共享缓存计入范围。

用户已授权清理无用旧脚本和测试数据，但必须先核查源码引用、运行进程、数据清单、配置及复现依赖。有效20屋数据、主基线、完整恢复断点和必要对照证据保留；旧版本不能仅因文件名旧而删除。本次已清理可重建Python/pytest缓存和失败的未验证重复归档，清单见 `artifacts/cof-m/maintenance/cleanup.json`。2026-12-04 把各研究目录中逐字节相同的缓存RGB-D帧改为硬链接（260,242个文件，释放37.6GB，91.70→53.45GB），清单与核验见 `artifacts/cof-m/maintenance/cleanup-20261204.json`；缓存帧只读，不得原地改写。后续依赖审查已完成，未找到额外能确认废弃的测试；这不是对所有历史脚本必要性的完全语义证明，也不按文件年代批量删除。

本轮已实际迁移39个相关源文件的容量接口/守卫，统一100,000,000,000字节、allocated/apparent较大值与inode去重，并保留各任务预留空间；迁移清单、差异与验证记录均已保存。未来新增协调器仍须调用该共享守卫。新实验仍使用新目录，不覆盖保留的模型和对照。


**本轮执行方式更新（2026-11-30）**：用户已明确允许后台执行，不再要求新开可见终端。现有协调器可继续使用，后续保存后台PID、日志、锁、恢复状态与2026-12-01 11:00 JST截止规则；不得因此重复启动原任务。此更新取代历史“长任务必须可见终端”的要求。


测试清理审查已覆盖84个文件/281个测试函数：未发现精确重复测试体。已删除仅针对退役构型teacher的 `reproduce/test_configuration_field.py`，原字节已核验归档可恢复；当前9实体、耦合、速率、质点场、坐标、容量及公平对照测试保留。其余相似测试未证明完全被替代，暂不删除。详细依赖证据和删除清单保存在本轮storage记录中。2026-12-04 复查：全量 reproduce 测试中只有 `test_spawn_observation.py` 失败（依赖12-01已退役的 `cofm_spawn_scan_execution`），已归档删除；其余测试无重复，删除后232项全部通过，见 `artifacts/cof-m/maintenance/test-cleanup-20261204/`。


**新执行层首轮证据**：独立v11采用实际反馈上的field-guided运动学预览，不再要求两端精确沿流线。首2条训练路线A/B共4回合均导航到达并通过原候选窄口平面，独立9实体扫掠、速率、位姿/观测审计通过。不能称神经网络收益或实飞成功；原teacher、网络、v1b/v10仍保留。较广固定7路线与未知支持/独立oracle候选地图对照已冻结待跑，本轮尚未训练。原终端试跑进程退出后已只读保存partial，并在新目录从完整反馈恢复；当前进程脱离终端运行。


本轮只读恢复入口：`python -m cofl.experiments.cofm_execution_recover`。它检查真实进程、协调器队列、独立后台任务、100GB实际容量及截止状态，不会启动/杀死/重复任务。需要保存快照时使用 `--output` 指向未存在的JSON文件；后台任务有PID时观察同一任务，PID消失后先审查已有部分结果与可支持的断点恢复。截止后仅作缓存审查。

本轮执行诊断补充（11月30日21:16 JST）：独立v14扩大运动方向、增加前瞻与状态多样性，并加入暂停代价；在此前停滞的训练路线0267上A/B均到达，独立全机构审计2/2通过。多项同时变化，不能解释为只解除配对/角度限制的效果。固定方案后扩展剩余六条旧路线；原v11、v13结果保留。尚未据此授权新训练。

新增几何任务阶段（11月30日21:19 JST）：20屋按固定几何规则检查45个源裁剪，12屋各得到1条新起终点任务（train9/validation1/test2），完整9实体、扫掠、速率及穿口参考复核均通过。它们不是录制数据的新训练标签；另冻结12任务同条件v11四方法×A/B执行比较。统一上限280步来自最长135次参考状态转移的两倍向上取整，不以网络表现选任务。几何参考可行不等于实际闭环成功。

观测支持诊断阶段（11月30日21:25 JST）：第一条扫描41帧逐状态/整机扫掠/请求相机位姿审计通过，并从实际RGB-D重新构建每个历史前缀，与保存的原始体素证据完全一致；先验仍单独保存。该路线local_history128的A已完成且独立整机审计通过（38次执行、扫掠净空下界3.8037cm），全组尚未完成。它使用额外认证45cm起始安全区和历史扫描，不能称为单帧视觉基线；其改善支持观测覆盖瓶颈，但不证明NN收益。

新增任务元数据审计（11月30日21:40 JST）：原12任务继承的旧录制帧、旧目标teacher缓存及“范围内”描述已移入来源记录，修正版保持起终点、初始机构、mesh及几何参考完全相同，且在执行前修正。全量训练位姿实测最大目标距离1.90066m；12任务中9条初始距离超出此范围、仅3条在范围内，必须分组，不能将长距离泛化误差混作绕障收益。另按同一几何规则筛选距离≤训练实测上限的独立任务组，不删除原OOD任务、不按网络结果挑选。训练位姿约12.34%在目标20cm内，不能声称近目标输入完全缺失。

可视化补充（11月30日21:45 JST）：当前研究的`visuals-firstcase`保存首个完整训练任务四方法A/B对照视频（A41帧、B80帧，实际RGB-D/9实体状态/未执行预览区分，终止缺观测明确留白），解码帧数核实通过。它只覆盖一个任务，不作为总体收益证据。在线W&B只读登录检查通过，但本轮尚无新Run或训练。

范围内补充筛选（11月30日21:50 JST）：9屋9条距离范围内任务通过独立完整机构参考复核（train6/validation1/test2）；其中3条与旧12任务的实际输入相同，明确复用而不重复执行。合并冻结为18条不同任务、12屋，初始距离范围内9条、距离OOD9条；每组分开报告，同条件四方法A/B排队执行。81份旧结果/输入SHA、7项本轮保护输入均未改，20屋632路线19393帧引用的80178个文件及20个房屋模型存在且非空；这是存在性/选定哈希审计，不是全体原始RGB-D逐字节重哈希或独立几何认证。

终点邻域补充审计（11月30日晚）：不改变10cm主标准，对已完成两条训练路线的实际执行前缀统计发现，NN四回合都曾进入20cm邻域且当时九实体已经穿过窄口；35cm邻域则有回合整机尚未完全穿过。该统计不是新停止/制动控制器验证，不作为实飞或总体成功率，也不据此证明优于地图teacher。它说明仅为终点17cm偏差而重训并非“能穿缝”目标的必需步骤；优先等待需绕障任务与关键方向误差证据。

近域对齐后续状态：固定24帧label小试与可复用生成器逐数组一致；独立训练/验证叠加层正在生成，测试屋排除，RGB-D不复制、原标签不改。现有76784模型在这24帧近域点方向均值约22.98°、原可见点约8.98°，只作为pilot诊断。近域采样器保持512查询预算，替换最后128个非时序锚点槽；原可见轨迹ID、positions及原查询RNG推进不变，隐藏近域点不新增时序观测。尚未启动训练或新W&B Run。

## 前方流线的接续截面验证（2026-12-02）

`EndpointSectionPlanner` 在冻结网络的前方场里尝试 60–100 cm 的 injection 点对。两条流线在同一积分时刻取接续截面。保持基本构型时，接续截面、后续一个周期的流线和实际拟执行的连接段均须符合约 80 cm 的要求。连接从实际 Arm2/4 端点位置及估计速度出发，每 0.2 秒重算，整机执行段按 0.04 秒分段检查扫掠与 2 cm 净空。当前与历史实测深度表面用于候选筛选，扫描参考只用于最后安全否决。

合成流场中，83 cm 的 injection 收至 80.90 cm 的接续截面，首周期实际命令约 80.01 cm。Matterport3D 冻结 100 条路线中，52 条首帧发现名义跨度候选截面，其中 42 条未能产生可执行提议。旧版推进 90 条、完整穿口 3 条。新版推进 27 条、完整穿口 0 条。两个版本均未安全穿口并到达终点。新版 216 个已执行周期均通过独立扫掠复核，但正式版本未实际到达其重选的接续截面。切换测试与保留截面后实际到达的证据来自合成环境。验证没有改变训练数据、网络或权重。

报告、代表性第一人称 RGB 与俯视流线视频位于 `artifacts/cof-m/section-bridge-20261202/`。报告同时记录首帧候选数、拒绝次数、旧新版相同的权重和路线清单哈希、运行容量。复现可运行下方命令，将第二个参数设为实际的未来截止时间。

```bash
bash artifacts/cof-m/section-bridge-20261202/reproduce.sh \
  artifacts/cof-m/section-bridge-replay '<未来截止时间，ISO-8601，含时区>'
```

## 首个横截面双端点跟踪（2026-12-02）

当前实现沿 COG 到数值目标的中心线以 1 cm 间隔扫描垂线。在第一条能容纳当前 Arm2/4 实际跨度且两点均有当前深度查询支持的垂线上，按 1 cm 横向采样选中点最居中的点对。每拍用两个点查询冻结网络，按 CoFL-S 仓库的地面归一化步长表分别积分。CoF-M 世界向量已用米表示，达到无支持边界即结束该对参考。每 0.2 s 由实际速度估计短段参考长度，缺少速度时用 0.5 m/s 估计，反馈为零时走独立起步规则。参考位移施加到实际 Arm2/4 后再逆解并逐子步检查速率和扫掠。

持宽投影、带 1 cm 查询支持余量的选点，以及纯目标方向对照使用独立方法名。持宽投影会对两端位移做显式对称修正，日志保留修正前的双流线参考。主方法保留原始位移。实验根目录和复现入口见 `artifacts/cof-m/transverse-20261202/reproduce.sh`，报告可从既有轨迹和 RGB-D 重新生成。

固定评估覆盖 14 栋房屋和 100 条几何合格路线，训练、验证、历史测试分别为 65、8、27 条。主方案完成 100 条独立审计，66 条有推进，0 条完整穿口，0 条到达。14,255 个已执行子步通过 9 实体扫掠复核，18 条路线在下一动作执行前被扫描参考否决。持宽投影在验证组穿过 2 条同门洞起始变体，历史测试穿口为 0/27。宽度和到达均按几何代理及已有候选门平面判断。在线 RGB-D 每拍在实际新位姿重渲染。

主方案 38 条停在无短段动作，其中 17 条的全部候选低于实际 60 cm 机构下限。另有 25 条虽找到起点，第一步仍被深度表面遮挡。从缓存独立重算 217 帧和 12,801 个积分步，抽查范围内积分与停止原因全部复现。持宽投影、扩大流线预看、同垂线配对、参考步长下限四个正式对照，各完成全部 100 条且各只穿过同一个验证门洞的两个起始变体。四组均为历史测试 0/27，且均无目标到达。近终点延伸扫描是开发组诊断，两个已穿口案例都继续找到了起点，但没有形成可执行的下一步。全部正式组的已执行动作通过了独立几何审计。

```bash
study=artifacts/cof-m/transverse-20261202
bash "$study/reproduce.sh" report "$study/final"
python "$study/consolidate.py"
```
