# 仓库上下文：CoF-M质点场与AMB几何研究

2026-12-04 仓库清理：删除 21 个只服务于 11-30 执行研究的未提交模块和 9 个对应测试（原文件在 `execution-research-20261130-2002/source-at-cutoff.tar.gz` 中逐字节相同），删除早期预览、界面验证和空目录；误删的 `matterport-point-020` 已按手册命令重新导入，`section-bridge-span-cap-20261202` 已重建（指标与 transverse 汇总逐位一致），`mp3d-gap-065-test` 无法原样重建。缓存 RGB-D 帧按内容去重为硬链接（91.70→53.45 GB）。手册精简为当前用法，旧手册原文移到 [cof-m-history.md](cof-m-history.md)。记录见 `artifacts/cof-m/maintenance/repo-cleanup-20261204.json`。

2026-12-04 11:30 至 14:00 JST 的弦线流场研究（冻结权重，未训练，目录 `artifacts/cof-m/chord-flow-20261204/`）新增 `planning/chord_flow.py`（L/R 双场、开放回看、弦线流场检查、积分到终端目标、连通走廊搜索、等弧长配对）和 `reproduce/test_cofm_chord_flow.py`；执行器增加 `cflow*` 方法，`frozen_field` 改为按需编码网络上下文（数值不变），跟踪器增加参考截断钩子，审计把 chord-flow 截面路由到“当前＋历史支持”分支。锁定的最终配置 `cflow_dp_m10` 在冻结 100 条上 25/100（test 5/27，3 个 test 门洞；平面口径 23、test 5），上一研究最好为 11/100（test 2/27）；门槛未达到，12 组审计 0 错误。增益来自连通走廊搜索与 1 cm 规划余量；双终端目标无增益；teacher 同规则 28/100。

2026-12-03 23:00 至 12-04 10:00 JST 的连续截面研究（冻结权重，未训练）新增 `planning/contiguous_section.py` 和 `experiments/cofm_contiguous_report.py`。执行器增加 `contig*`、`hist8_c0*`、`first80_c0_align` 方法、0 接触阈值、Arm1 朝目标的起步对齐，以及 `--shard` 并行。研究前一天下午的双目标研究（`twin-goal-20261203`，结果 6/100、test 0/27）提供了端点起点规则 twin_history_pre_8。本轮按用户授权，真值否决、规划检查和审计改用 0 接触阈值（只写在研究目录）。按 73 条 train+validation 预先写定的规则，选出端点起点 `hist8_c0_align`。冻结 100 条结果：COG 穿口并到达 11/100，test 2/27，均为同一 test 门洞的两个起始变体；旧平面口径 6/100、test 0/27；七组审计 0 错误，无穿透。用户主规则 `contig` 为 4/100、test 0/27；连续截面规则的 PointTeacher＋真值地图诊断为 6/100；最终配置的同类事后诊断为 8/100、test 0/27。增益来自 0 阈值和端点起点。连续截面的瓶颈是：截面跨障碍、积分只得到短桩、点场不引导横移，与网络无关。见 [研究目录](../artifacts/cof-m/contiguous-section-20261204/) 和 [手册首节](cof-m-guide.md)。

2026-12-03 首截面双端点研究（14:00 JST 截止，冻结权重，未训练）新增了 `planning/dual_endpoint_tracking.py` 和 `experiments/cofm_dual_endpoint_report.py`，执行器 `cofm_wide_guidance_evaluate` 增加了 `dual*` 和 `station*` 方法。冻结的 100 条路线上，主方案和五个单项对照（步长、3 cm 实测余量、跳截面、旧积分、旧选点）都只穿过 2 条，均为验证门洞 EDJbREhghzL:01 的两个起始变体；到达 0，历史 test 0/27。已执行子步全部通过独立扫掠审计，所有组的实际跨度都没有超过起点跨度。瓶颈主要在感知覆盖：主方案 35 次否决中有 13 个障碍从未进入视野，37 次积分失败中有 32 次的端点贴近深度表面。离目标不足约 0.4 m 时已没有合格截面。只换成 PointTeacher 场仍是 0/100；事后探索的截面预判跟踪 `station` 在完美感知下的上界为 7/100。见 [研究目录](../artifacts/cof-m/dual-endpoint-20261203/) 和[手册首节](cof-m-guide.md)。

2026-12-02 宽搜索入口 `cofl.experiments.cofm_wide_guidance_evaluate` 扫描 60–100 cm，将冻结网络前方双流线轨迹逆解为 Arm2/4 参考。位姿接续允许按实测深度减慢平移，保留该参考逆解的 yaw、q。实测点云历史供候选筛选，真值仅在选择后做一次整机扫掠否决。100 条原始路线网络通过 3 条开口，两个正式测试房屋 0/27；同条件纯目标对照通过并到达 2 条，正式测试也为 0/27。由于使用参考扫描面做安全否决，这些是几何仿真结果。见 [冻结网络宽搜索报告](../artifacts/cof-m/wide-guidance-20261202/report.json)。

2026-12-02 方案 1 将原真实端点查询改成前方可见参考，保留固定 PointTeacher 及网络权重。选型只用 train/validation，在 27 条历史 test 路线锁定配置后统一评估。规划器记录两条积分轨迹、逐点逆解、有限速率接续和单次真值安全否决。每个物理连接由反馈起点出发，否决不触发基于真值的重选。持宽与预看触发均有合成用例证据，实际 100 路线三组无完整穿缝。事后复查 29 次全域 Teacher 否决，8 次有同一决策模式下可通过一拍的备选。这组反事实只用于归因。见 [方案 1 报告](../artifacts/cof-m/forward-scheme1-20261202/report.json)。

2026-12-02 固定 Arm2/4 的整机诊断保留 Arm1 前向相机和原代理尺寸。原 PointTeacher 100 条全部在门平面前停止，71 条达到横轴 60 cm 后继续收缩，28 条扫掠净空不足（24 条受 Arm1/3 旋翼限制）。合成 86 cm 直门复现原场过早收缩。只使用 aperture 位置、方向及 mesh 宽度的静态二维双平衡线场在选型后得到 2/100，正式测试 0/27。两者用同一个实际端点积分和安全执行器，保持冻结网络。见 [固定横轴报告](../artifacts/cof-m/teacher-arm24-20261202/report.json)。

2026-12-01 晚间实验从第 76,784 步恢复完整五帧训练状态，21:57 JST 停止更新并保存第 170,525 步。验证按关键转向方向误差及拟合、幅值、覆盖率守卫选出第 123,370 步。冻结清单 100 条路线、37 个窄口，均有整机几何见证，正式 test 27 条。严格实际端点方案下，Teacher 有 6 条到达，其中 5 条完整穿过指定窄口，测试集为 0/27。两组网络的双端点查询支持均为 0/200 对，原因是既有单帧前向扇面的查询定义。Teacher 从固定场闭环执行，1,262 个实际反馈位姿在执行后批量重渲染 RGB-D。证据和命令见 [百条路线报告](../artifacts/cof-m/endpoint-100-20261201/report.json)。

实际端点版整机评估从 `AmbGeometry.pair_from_state` 出发。`actual_endpoint_flow.integrate_period` 记录原始两端向量、共同限速、端点更新和有序逆解，`cofm_actual_endpoint_closed_loop` 独立校验执行。先按场支持与机构行程选轴，再用匹配高度的参考 mesh 拒绝不安全提议。网络保持单帧前向 RGB-D，首轮观测用 Habitat 从实际位姿渲染。筛选入口 `cofm_endpoint_case_screen` 只使用路径记录及几何数据。历史状态搜索的结果保留在原实验。证据在 [双端点实验目录](../artifacts/cof-m/actual-endpoint-closed-loop/)。

> 2026-12-01 第二轮脚本整理：另退役 26 个不再被当前入口依赖的实验/规划器脚本，以及 7 个对应测试。双端点流线积分、机构逆解、整机碰撞、当前训练和六项历史对照复现入口保留。退役源码已压缩归档，清单见 [script-cleanup manifest](../artifacts/cof-m/maintenance/script-cleanup-20261201/manifest.json)。下文历史命令可能引用退役脚本，不是当前运行入口。后续主方案回到“双端点沿流场积分→机构逆解→整机校验执行”；状态搜索规划器只作为独立对照，其成功不能替代双流线方案验证。

## 2026-12-01 清理后状态

已按新的清理授权删除旧临时产物，释放约 **28.23GB**；项目实际分配空间约 **29.04GB**，其中artifacts约 **18.59GB**。删除72个废弃`cofm*`源文件、54个废弃`test_*`文件，以及3个仅依赖退役实验的孤立仿真原型；保留的同名前缀文件是当前训练、模型、GUI或复现依赖。

20屋有效数据、当前模型及完整断点、最新结果/视频/对照和Studio场景保留。80,179个数据引用逐文件内容哈希全部匹配；88项旧保护输入检查和22项当前核心检查通过，53个保留实验模块导入成功。原AMB耦合几何和当前训练/评估源码签名不变，没有启动训练。

[清理摘要](../artifacts/cof-m/maintenance/cleanup-20261201/summary.json) · [退役源码清单及归档位置](../artifacts/cof-m/maintenance/cleanup-20261201/retired-source-files.json)。完整逐文件删除清单压缩保存在同目录`plan.json.gz`。旧大缓存/未用房屋下载已删除；少量源码和汇总归档用于回溯。历史章节中的旧实验命令不再默认可用，当前维护入口以`cofm_execution_reproduce`的6个stage为准；历史结果的原始哈希对应发布时状态，不代表清理后的工作树。最新稳定入口和当前容量在 [execution-latest.json](../artifacts/cof-m/execution-latest.json)。


## 当前研究状态（2026-12-01 11:00 JST已截止）

本轮代码/数值/交付入口：[主手册](cof-m-guide.md)、[稳定结果索引](../artifacts/cof-m/execution-latest.json)。截止后仅缓存审查和保存，不自动补开训练/仿真。后台执行已获用户授权；不监控账户额度，不承诺自动唤醒。

100GB守卫按allocated/apparent较大值、inode去重，当前约57.28GB。保留20屋632路线19393帧及14/3/3划分、主要基线、完整断点、原v1b/v10和旧结果。当前80,179文件完整内容身份、88项旧保护哈希及清理理由可核查；数据不Git/HF上传，只维护这两份Markdown。项目专属最大存储目录边界见主手册末尾，详细版本路径在JSON。

原二维质点PointTeacher不加q/整机膨胀，2.5cm格/2cm净空，camera body+45°高20cm。独立完整9实体、两轴耦合、扫掠及真实速率限制仍保留；v11/v14/v16/v17/v18是独立几何MPC执行器，不是原始双流线算法的无混杂角度消融。新v18增加重验前缀/减速/退让，teacher在6条训练/验证任务全部到达穿口；未有v18独立测试屋验证，物理端点C1未保证（最大实际端点速度跳变0.5077m/s），不能宣称真实飞行稳定。

主18任务/12屋/144回合：参考teacher安全到达31/36，到达并通过指定窄口27/36；单帧保守地图/旧NN/纯目标各0/36，主要受初始整机或目标观测支持限制，不能据此证明学习优势。新任务原始场按屋、split、初始距离范围和继承宽度档分别报告，距离范围内9、OOD9。旧20屋/60路线field和固定7任务不与新增数据重复计数。

发现原39.2M监督最小查询23.14cm，而控制器查询10cm。新增独立近域标签层（17屋544路线16707帧，测试排除）与25%非锚点替换；模型、原teacher、五帧可见时序loss均未改，隐藏近域目标不计共同可见监督。两组同76784完整断点、各600更新/6000编码帧；实际14训练屋402路线4945不同帧，顺序/RNG和Torch/CUDA随机状态配对核实，在线W&B两Run均finished。近域拟合改善，但固定世界系一致性保护失败；旧最佳50228保留，新权重标UNQUALIFIED，不作为新部署模型。

额外一TRAIN屋两路线、同41帧环扫＋认证setup盘＋history128中，近域A/B最终实际状态各2/2到达穿口，控制各0/2到达但均已穿口；仅严格终点精度改善，非新增绕障能力。近域B一条最后执行步已入10cm而runner仍限步，原记录保留、独立审计分列。实际254帧原始世界系比较仍显示连续性未提升，不用运行时平均掩盖。额外同乐观未知策略三方法均不能认证2cm提议，GT只判失败终止、不重选；不称实际碰撞。

当前没有证明神经场相对几何导航的整体收益。神经场约9ms，但加安全建图约66ms、几何建图＋teacher约64ms（本机单例），MPC/渲染仍不满足5Hz。高度带mesh是扫描表面参考，原floor标签定义不同；有限NN向量不是自由证书。理想代理不含CAD/动力学/自身遮挡。后续先解决观测支持、独立屋控制器回归和标签几何定义，再决定训练；可选多段收放没有合适场景就不强求。

复现/恢复使用`python -m cofl.experiments.cofm_execution_recover`和`cofm_execution_reproduce`；默认复现只打印命令，必须用户明确`--execute`才新开有界任务。完整命令、数据/模型/源码身份、视频/曲线、失败原因和容量/清理审计均在稳定索引中。以下旧记录按各自日期理解。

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


更新日期：2026-11-30。只维护本文件和[使用手册](cof-m-guide.md)；原基线提交已有参考与许可证保留。详细实验用JSON、日志、图表与视频。

**历史目标（11月29日20:00 JST授权，已截止）**：截至2026-11-30 10:00 JST执行冻结模型三方法公平评估，不训练。根目录 `artifacts/cof-m/map-research-20261129-2000/`。已完成60条独立路线/20屋/1901帧的raw及匹配15–25cm扫描mesh表面参考（仅17条通过初始全代理与点连通性资格，不是完整路径认证），可见协调器继续几何校准、原状态/独立初始q变体、同控制器A/B与质点诊断、预热计时。新模块 `generation/mesh_band_raster.py`、`experiments/cofm_map_{expand,mesh_reference,research_coordinator}.py`、`cofm_research_{geometry,adapters}.py`。完整几何校准的11cm中心参考仅为独立可行性搜索脚手架，绝不替换主teacher的2cm质点净空。`evaluation-status.json`与真实进程核实状态，旧结果和旧源码不覆盖。初始匹配参考不是封闭实体真值；高度匹配的新teacher也不是现NN原训练标签。

**11月28日历史任务最终状态**：11月28日多窄口研究已结束，训练03:54早停，06点仅进度检查，10点停止新实验后自动审计。实际新52512更新/525120编码，诊断模型50228步、完整最后断点67532步，均非合格部署模型。测试一致性评分改善8.80%，关键绕障门限未通过，真实任务原teacher/旧新NN均未完整穿双门。权威记录 `artifacts/cof-m/multigap-20261128-2240/delivery-audit.json` 与guide第14节；下文所有较早“active/正在训练”只作为历史。

原网络/teacher/loss/sampling/超参数保持不变。独立包络新场、允许展开和固定Arm2/4在合成原proposal/FOV的A/B通过，但不是当前最大直径pair协议成功，现NN未学习该teacher。两轴耦合关系必须保留，压缩横轴会扩大纵轴；相机与Arm1均为body+45度。几何代理和栅格oracle不认证家具三维高度带或实飞。附加PDE原域未统一teacher2cm，修正版未执行，不能冒充公平对照。

数据20屋/632路线/19393帧未重生成，80623冻结文件及旧基线SHA未变，不上传Git/HF。总占用约43.88GB<50GB。长目标输入分布外与最宽配对切换是已明确限制，不能把失败归因于单一原因。当前没有活动训练，截止后的恢复需新授权、新目录、新在线Run和未来deadline，具体命令见guide第14节。

**后续新任务（17:39 JST授权）**：用户要求更多场景＋三方法对照，未授权新训练。实现与进度见guide第15节、`artifacts/cof-m/map-benchmark-20261129-1739/`。20屋160帧固定case已完成raw；闭环和完整预热计时正在执行，不能将前轮goal完成状态当作此任务完成。主方法sensor-local map+原teacher、reference map+原teacher、冻结NN，未知策略/历史预算/GT只评价与oracle用途分开。reference floor/navmesh与mapper高度带几何定义不等，必须披露。新增代码 `planning/rgbd_local_map.py`、`experiments/cofm_map_{cases,metrics,benchmark,closed_loop,report,timing}.py`，不修改模型、teacher或原数据。

## 1. 任务纠正与已确认约束

当前明确要求先按 CoFL-S 流程生成质点 F(x,y)：无语言、手动起终点、低相机
高度（当前示例 0.2m）、墙面净空可配置且默认 0.02m。之后再在 COG 附近选择
相关质点的流线作为端点运动规划，不在此阶段把整机外形嵌入场的可行域。

此前实现的 `(x,y,q)`、整机胶囊十字碰撞、q 切片和 Fq 是对用户方案的误解，
已从当前网页与采集链路移除，不能继续当作当前任务约定。旧构型算法和历史
数据仅为保留代码/产物，不参与质点场。后面的硬件约束不意味着已恢复整机场。

2026-11-22 用户明确授权实现 A 路线并运行数据采集、teacher、DFormer 短训练
与连续性验证；此前暂停 DFormer 的约定在本次实验范围内已被新指令替代。
主项目命令按已激活 cofl-navigation 使用 python 开头，Habitat 用独立解释器。

## 2. 当前实现与复用边界

| 模块 | 职责 |
| --- | --- |
| `planning/point_field.py` | 质点可行域、CoFL-S 数值函数适配、二维全局场和参考路径 |
| `generation/sector/fields/global_geodesic.py` | 原 CoFL-S 网格、安全成本、Dijkstra 与同树几何长度函数，直接复用 |
| `generation/sector/fields/sector_gt.py` | 原 CoFL-S 势函数、梯度平滑、幅值、障碍逃逸、深度可见性函数，直接复用 |
| `planning/narrow.py` | 栅格净空下界、双侧窄段筛选 |
| `generation/matterport_scene.py` | 主环境调度导入，写 free/raster/scene/studio |
| `generation/matterport_worker.py` | 独立 Habitat 导入与 RGB-D，navmesh radius=0 |
| `app/cofm/service.py` | 场景、手动点检查、调用质点 teacher、导出及观测 |
| `app/cofm/contracts.py` | 二维 HTTP DTO；path[N,2]、arrows[N,4]，无 q 切片 |
| `app/cofm/router.py` | HTTP 路由及来源/错误检查；旧随机端点请求不再提供任务 |
| `app/config.py` | Studio 场景目录及可配置质点净空/分辨率/安全成本 |
| `experiments/matterport_routes.py` | 固定世界 teacher、可见性只作监督掩码、世界点 ID 与局部标签 |
| `experiments/cofm_temporal.py` | 连续帧真实 RGB-D、两组训练、严格 A/B 离线重放及诊断可视化 |
| `training/cofm_temporal.py` | 二维 DFormer 训练、SE(2) 对齐的向量/方向一致性、验证 checkpoint 选择 |
| `runtime/temporal_field.py` | SE(2) 变换、1s 有效期世界场缓存及有限空间支持 |
| `planning/endpoint_flow.py` | 等跨度、85–95°双点选择、同步积分、A 参考首步速度接续 |
| `app/src/modes/CofMPlayground.tsx`（仓库根目录） | 手选点、RGB-D、无 q 的点场和参考路径 |
| `models/cofm.py`、`models/vendor/dformer.py` | 官方 DFormer-Tiny RGB-D 核心＋二维场头；已移除 q 和构型输出 |
| `planning/configuration_field.py` | 停用的整机构型 teacher 和共享基础几何数据类 |

上述 Python 模块路径均以 `src/cofl/` 为前缀，唯独 React 路径为仓库根目录路径。
旧 app/cofm.py 已拆为 app/cofm/ 包；模型、规划和应用服务职责不同。

复用数值函数不等于重现原 CoFL-S 全套语言 episode/worker：当前场景采用已同意
的固定楼层平面栅格和手动目标，采集只保留有用窄段窗口。网页全局场的局部
展示不是深度可见性标签；批量导出时以真实深度筛监督位置，不能再用不可见区域重建势场。
参考路径来自 Dijkstra 前驱树；A1 原型另外从双点同步积分并接续参考，尚未
接通真正的机体构型逆运动学、实际 COG 接入和飞行闭环。

## 3. 数值、参数与坐标

原算法先按质点硬净空定义自由空间；8 邻接图使用原 CoFL-S 安全代价。
从目标计算代价距离和沿同一前驱树的几何长度，再构造势函数和负梯度，
按原方法平滑方向，幅值为几何距离/v_norm（默认 5m）。不是上一版单位构型切向量。
terminal 为零；不可达不标作 STOP；inf 不得作为有限监督送入 loss。

Studio 顶层参数：cofm_point_clearance_m=0.02、cofm_field_resolution_m=0.025、
cofm_safety_band_m=0.02、cofm_safety_cost_weight=5。安全带是软成本，不是再次
膨胀机体。箭头默认隔 4 个场格抽样，并有显示数量上限，不能据留白直接测净空。

重导入必须 agent_radius=0；旧非零侵蚀的 MP3D 清单会拒绝用于质点 teacher，
避免隐藏的重复 clearance。当前新结果 matterport-point-020 使用 1cm 占据格。
point_clearance 使用 EDT 对占据单元面积的保守下界与 Lipschitz 点查询，不把
质点扩大成整机或矩形；仍存在栅格量化误差，不能保证距真实网格恰好 20mm。

规划为 x 前、y 左、z 上；Habitat Y 上、相机默认看 -Z。MP3D 映射：

```text
Xh = -(y + origin_y)
Yh = floor_y + config.camera_height
Zh = -(x + origin_x)
```

场的磁盘轴为 [Ny,Nx,2]；原 CoFL-S 数值函数按行=forward、列=left，因此适配
时转置空间轴，通道仍为 Fx/Fy。局部相机朝向 ψ：
forward=cosψ dx+sinψ dy，left=−sinψ dx+cosψ dy，向量与目标同样旋转。
RGB-D 对齐 320×240、HFOV 90°、0.05–15m；深度是米制光轴 Z，非射线距离。

## 4. 数据、状态和验证

当前使用 artifacts/cof-m/matterport-point-020/studio.yaml；主 catalog
habitat-train-preview/studio.yaml 的第一项是此质点场景，旧带侵蚀场景的文件保留
但已从该列表撤下。数据和 .habitat/cofm 都是实体目录。catalog 启动时读入，
变化后重启；新增产物目录不会自动出现在已有 catalog。

导出格式 cofm_point_field_v1 / cofm_point_rgbd_routes_v2，无 q 轴和 Fq；旧
cofm_rgbd_routes_v1 构型数据不能冒充新数据。path.npy[N,2]；field.npz 仅二维
query/field/terminal/world_xy/world_index。旧 v1 局部标签需重新采集；旧 16 帧、60 构型与历史测试报告属于停用方案，不用于
宣称当前质点任务已训练或验证完成。

测试入口：test_point_field.py（与原数值核对）、test_cofm_studio.py（墙边质点、
配置和手动任务）、test_matterport_routes.py（栅格、窄段和深度可见性），均在
reproduce/。旧 test_configuration_field.py 针对退役的(x,y,q) teacher，已清理；原字节保存在历史源码归档，需要复现历史构型算法时可恢复。
修改 DTO 后导出 OpenAPI，npm run generate:api --prefix app，再 npm run build --prefix app。

## 5. A1 实验状态与接续边界

用户要求在当前扇面寻找与控制器给出的跨度相等的双点，中点场与连线夹角
85–95°，同步积分形成 COG/yaw/跨度参考，0.2s 后更新。第一版采用单帧
DFormer＋成对训练＋规划器短时历史，不先增加视频 encoder 或隐状态网络。
双点参考保持对称端点身份；不能在变形后擅自把另一对“新最宽端点”交换进来。

每任务固定世界 teacher，各帧以已知相对位姿采样同一场。深度可见性只裁剪
监督，不把遮挡区改成障碍。相同 world_index 才可施加跨帧损失，向量先旋转
到同一世界坐标；不能比较扇面图的相同下标。相邻世界位置不是同一物理点。
采集脚本以 0.25m/s 和 dt=0.2s 连续重采样，每路线 24 帧，平滑 camera yaw
并扰动。原路线采集 CLI 保持原接口，但输出 v2 标签，不能静默消费旧局部势场。

产物 `artifacts/cof-m/temporal-a-20261122/`：两条路线 48 张真实 Habitat RGB-D，
38 训练帧、10 验证帧、28 相邻训练对。224×224 RGB-D，d_model=64，DFormer
随机初始化并全量训练；无下载预训练权重。q 输入和第三分量移除，checkpoint
为 cofm_point_rgbd_v2；旧 cofm_rgbd_v1 会拒绝并提示重新训练。原 `cofl train`
仍面向 SigLIP/语言方法，CoF-M 用独立实验 CLI。具体命令和损失见使用手册 §7。

基线与 λ=2 的世界向量 MSE＋世界方向余弦一致性两组各 1200 步，seed=17，
梯度范数限制 1。每 100 步在验证帧对选择 checkpoint，最佳步 1100/900；
不能把选 checkpoint 的验证帧称为独立测试集。跨帧向量 RMSE 从 0.122651
降到 0.069351，方向差 11.80°→7.13°；但相对 teacher 的单帧方向误差
24.55°→25.08°，没有同步改善。teacher 对齐误差约 1.38e-8。

A 保留世界参考和 1s 场缓存；初始等跨度、当前扇面、85–95°与逐状态点/
连接线净空约束都保留。0.02s 积分、0.6s 前瞻、0.2s 重规划；旧参考起点和
首步速度保留，五次权重过渡修正后续轨迹，之后重新检查速率和净空。
示例跨度 0.82m、最小 0.60m、跨度速率 0.25m/s、yaw 速率 0.8rad/s；均为
实验值，不能当作现机标定。0.60m 仅参考硬件近似外宽，不是此前随意缩到
0.25m 的几何测试。真实一自由度耦合和另外两臂未加入。

严格 A 的 teacher/网络分别只通过 5/48、3/48 个帧的参考生成，通过的接续
位置、yaw、首步速度误差为零；没有全程穿缝。teacher 失败包括最小跨度后
仍需收缩、旧组合离开当前扇面；网络额外有局部方向跳变及接续约束失败。
参考耗尽返回 reference_expired，不能悄悄放松条件或重选大跳变组合。
B 在每帧重新选择，teacher/网络为 25/48、36/48，但不保证跨帧连续。

这是固定相机轨迹重放和理想跨度反馈，非跟随网络 COG 的 Habitat 闭环，更
非 AMB 飞行。净空还依赖 oracle 地图，点/连接线不等于完整机体。前方虚拟
截面与实际 COG 的连接、端点逆运动学和真实飞控接口仍待设计，不能瞬移到
前方截面；点路径经过 65cm 窄口不证明 82cm 机体穿越成功。

后续应先解决三项独立问题：最小跨度边界如何继续前进、A 是否允许继续
跟踪历史覆盖但已离开当前扇面的组合、当前真实机体到前瞻截面的可执行
接入。不能借“训练更久”掩盖 teacher 在原始严格规则下已失败的事实。

DFormer 核心来自 VCIP-RGBD/DFormer 的固定提交 e3273009b759b578945483828ff315d560be94c9，
MIT 全文保留于 vendor 并登记于 THIRD_PARTY_NOTICES.md。

## 6. A1 长时续训状态（2026-11-22）

用户授权先测 epoch 时间，再运行约 8h。`experiments/cofm_long_train.py`
复用 `training/cofm_temporal.py` 的同一个 training_step，epoch 为无放回
遍历 28 个训练对。RTX 5080 六轮短跑中位 0.629s/epoch，另需约 0.111s 验证；
设置 46,000 epoch、8h 累计运行双重上限，验证间隔 95 epoch、断点间隔 300s。
已完成 CUDA 真实恢复测试（168→196 step），保存模型、优化器、调度器、
Torch/CUDA/NumPy RNG 和 epoch 游标；同 output 有进程锁，文件用原子替换。

本次后台实验根 `artifacts/cof-m/temporal-a-8h-20261122/`，`launcher.json`
记录 PID/命令，`run/status.json` 为运行事实来源，不能根据静态文档判断
是否仍在运行。首次从此前验证最优权重续训，旧 optimizer 不存在，故新建
AdamW lr=1e-4；平台验证停滞降 lr，最低 1e-6，保持同一 38/10 帧划分。
当前仍为单场景训练，不增加泛化宣称，也不修改严格双点可行条件。
每 30min 写完整流场指标，退出时写 evaluation-final.json、A/B 参考和可视化。
后台训练不会自动触发后续助手回复；完成结果应读取产物，不能预先宣称改善。
操作、恢复与查看命令统一见使用手册 §8。

## 7. 扩大采集后 8h 训练（2026-11-24，后台进行）

用户要求仿照 CoFL-S 扩大数据、新增产物最多 50GB，再训练 8h。
`experiments/cofm_scale.py` 是采集→训练→评估的串行驱动，运行根
`artifacts/cof-m/scale-a-20261124/experiment`；事实来源为 pipeline-status.json。
目标 256 路线、最多 8192 帧；只有 17DRP5sb8fy 一个实际房屋资产，不宣称
多房屋。随机几何端点采样是此次批量数据请求授权的离线采集方式，不改网页
手动选点交互。路径长度/窄段筛选，少量开放路线，0.2m 高度 RGB-D 与固定
世界 teacher 不变。goal 的 0.5m 空间分组决定路线级划分，验证不参与反传。

采集限额 40GB，整体 49GB 时触发停止并留最终输出空间，用户上限 50GB
使用十进制字节。试采集 64 帧约 42MB，目标预计仅 5–6GB，不为凑满容量重复
数据。已用新采集路线在 CUDA 短训一轮；改为有界 LRU 加载，限制大数据
帧对共同点索引数，避免全数据常驻 GPU。旧小数据仍保留原帧级划分行为，
新数据清单显式 route.split，不能混淆比较。

大数据训练从既有 best 权重迁移，新建优化器，8h 从采集完成后计算。
checkpoint 验证覆盖全部验证路线；定期完整场预测/严格 A/B 只取固定
训练2/验证2路线，报告明确列出，防止评估输出膨胀和超时。
细节和运行命令统一见手册 §9。当前尚不能宣称已经收集完或训练完成。


## 长任务启动偏好（2026-11-24）

用户要求后续代跑训练/采集优先放在其看得见的终端；如果不能可靠打开可见
终端，就完成代码后给出 python 开头的命令，由用户启动，不再直接启动隐藏
后台长任务。本约定不要求停止当前已授权运行的训练。

## 8. W&B 与多房屋规划（2026-11-24）

未来 CoF-M 训练默认 W&B online，project=CoF-M；原 formal CoFL/S 配置
已是 WandbLogger。跟踪封装 training/cofm_tracking.py；本机认证失败不
静默 fallback。短训记 batch 损失；长训区分 last_batch/epoch_mean，
写验证和eval指标。wandb-run.json存URL/ID，恢复重用，无默认图像或权重上传。
本次未启动训练、未补传旧日志。

configs/experiments/cofm_multiscene_plan.json规划20真实房屋14/3/3划分，
每房屋2048帧，共40960帧；50GB覆盖资产、数据、权重和临时下载。旧8192
帧约5.08GB，quality-retention-proposal.json建议初筛保留1024帧，未删除。
尚缺多房屋资产，不得将目标数当已完成数。现有采集脚本仍为单房屋驱动，
多房屋资产导入与窄口筛选还需在资产到位后实现、检验。

CoFL-S发布collection为两来源R2R/RxR、3,758,511 eligible samples；
论文3,797,991完整增强数量不同，不混用。上游标准train61/val_unseen11
仅是来源划分；本地评测清单各11，未取得完整训练索引，实际训练scene去重
数未核实。见手册§10及官方来源，不能编造31场景训练结论。

## 9. 硬件约束与代理边界

本节保留硬件资料；其中十字代理是此前停用的构型场简化，不参与当前质点场生成。

以下保留原硬件说明中的约束，资料来源为本地
`aei4249_CombinedPDF_v18.pdf` 的正文 §2.1、§3.2、§4.1–4.2。
这些值描述论文原型机；本文合并时未重新做 CAD/实机标定，不能把论文值或
简化代理当成用户现机的最终标定。完整约束整理如下。

### 1. 机械结构

- AMREBA 是四臂十字形变形无人机。四条臂沿机体系水平面内的 `+X、+Y、−X、−Y` 方向布置；从 `+X` 开始逆时针编号为 Arm 1–4。
- 四臂采用 Bi-RCA（bi-rigid chain actuator）共享刚性链结构。每条臂由两条配对刚性链构成，部署后形成可承载的直线伸缩臂。
- 相邻机械臂共享链段，链段经中心链轮重新分配；同步齿轮与减速齿轮由**一个中央舵机**驱动。
- 四臂共有 **1 个机械变形自由度**，不是四个独立伸缩自由度。
- 每条臂末端装有一套可绕该臂纵轴倾转的涵道旋翼；四个旋翼各有独立推力输入和独立倾转角输入。
- 机体有用于向内夹持的接触点（Arm 1、3）和用于向外支撑/推压的接触点（Arm 2、4），顶部可安装任务工具。

### 2. 变形运动学与硬约束

定义 `e_i` 为机体中心到第 `i` 个旋翼中心的距离，`q` 为共享变形坐标，`e0 = 0.30 m`。

```text
e1 = e3 = e0 + q
e2 = e4 = e0 - q
-0.10 m <= q <= +0.10 m
sum(e1, e2, e3, e4) = 1.20 m
```

- `q > 0`：Arm 1、3 伸长，Arm 2、4 缩短。
- `q < 0`：Arm 2、4 伸长，Arm 1、3 缩短。
- `q = 0`：四臂等长，每个旋翼中心距机体中心 `0.30 m`。
- 原型机的旋翼中心距范围为 `0.20–0.40 m`；上述边界是论文所述可用运动行程的近似数值表示。
- 机械臂沿各自固定轴线平移伸缩；变形过程中臂的方位不发生关节旋转。
- 规划器必须保持对臂等长和总长度守恒；不能独立给四臂指定长度，也不能同时缩短两个正交臂对。

### 3. 飞行与倾转运动能力

- 机体位姿为 `SE(3)`：三维位置 `(x,y,z)` 与三维姿态（roll、pitch、yaw）。
- 四个旋翼提供独立推力 `f1..f4`；四个倾转舵机提供独立角度 `alpha1..alpha4`。
- 每个旋翼绕对应机械臂的局部纵轴倾转；`alpha_i = 0` 时推力沿机体局部 `+Z` 方向。
- 论文给出的倾转机构硬件行程为 `alpha_i ∈ [-1.5π, 1.5π] rad`。
- 旋翼推力与倾转方向联合提供机体的三维力和三维力矩，支持六自由度全驱动飞行及姿态调整；论文展示了从 `0°` 到 `180°` 的滚转运动。
- 变形与飞行可以协同执行，例如在保持指定航向的同时平移并调整机体外形。

### 4. 规划所需的状态和几何边界

建议将最小规划构型写为：

```text
configuration = (position_xyz, orientation_SO3, q)
```

若规划器同时计算飞行动力学和执行器命令，可另引入机体速度、角速度、四个旋翼推力与四个倾转角等状态/输入。

- **碰撞几何**：应使用机体中心结构、四条伸缩臂、涵道旋翼以及实际接触附件的组合外形；`e_i` 仅定义旋翼中心位置，不是机器人外轮廓半径。
- **变形包络**：外形随 `q` 连续改变，通道穿越时需要检查整个机体与障碍物的间隙，以及变形和运动过程中的扫掠体积。
- **几何示例（论文原型机）**：等长构型的两轴外宽约为 `0.77 m`（Arm 1/3 方向）和 `0.80 m`（Arm 2/4 方向）；对应轴充分缩短时外宽约为 `0.57 m` 与 `0.60 m`。两轴尺寸不同源于末端附件。
- **接触任务**：Arm 1/3 的向内夹持与 Arm 2/4 的向外支撑受同一个 `q` 耦合；夹住物体后，夹持宽度会限制后续变形范围。
- **动力学**：实际控制采用考虑舵机的 NMPC；论文在每个预测时域内将伸缩视为准静态，并固定该时域的几何相关惯性参数。此项是原控制模型假设，规划器可据任务精度决定是否沿用。

### 5. 对研究计划的直接约束

1. 变形决策变量使用单一 `q`，并通过耦合方程生成四个旋翼中心位置。
2. 路径规划需要联合考虑 `SE(3)` 位姿与 `q`，至少进行随构型变化的机体碰撞检查。
3. 飞行运动能力由四旋翼推力和四倾转角提供；规划层可先输出参考位姿与 `q`，由底层 NMPC 跟踪。
4. 需要执行器级可行性时，再加入推力、倾转速度、变形速度和动力学限制；本文未给出这些量的统一可直接采用的规划边界，不应自行假定数值。

**边界原则：** 当前硬件为「6-DoF 机体运动 + 1-DoF 耦合变形 + 4 个独立旋翼倾转机构」。其中倾转机构服务于飞行力/力矩分配，不代表四条伸缩臂可独立变形。

### 当前几何代理与硬件资料的区别

代码使用横纵对称的胶囊十字：中心线端点为 `e0±q`、圆帽半径 0.10m，得到两轴外长 `0.80±2q` 米。它没有逐件还原论文中 0.77/0.80m 的不对称附件，也未建模旋翼倾转后的三维外形。停泊并集和扫掠保证仅针对该代理，硬件更换、附件或转体任务需重建包络并重新验证。

## 10. 过往 Transformer 学习讨论的接续约定

本节汇总此前学习上下文中仍有用的符号和沟通约定，不参与当前生成流程。
先前讨论依据用户提供的 Transformer Q/K/V 推导 PDF；沿用该 PDF 编号，
不能用 2017 encoder–decoder 示意图替代其 decoder-only、causal、Pre-LN 顺序。

用户关心每步的具体输入、输出、矩阵尺寸、固定权重与动态值，已经理解基本
矩阵乘法。讲解时区分 Attention 的跨 token 信息汇集、MLP 的逐 token 非线性、
Residual 的保留/梯度路径和 LayerNorm 的归一化。

过往示例使用 GPT-3 175B 一类尺寸，不是 DFormer 或所有模型的配置：

| 符号 | 示例值与含义 |
| --- | --- |
| n | 3 个 token，例如“我、喜欢、苹果” |
| d | 12288，hidden width |
| m / d_h | 96 个 head，每个 128 维 |
| d_ff | 49152，即 4d，事先定义的 MLP 中间宽度 |
| L | 96 个 block |
| N_v | 约 50000，词表大小 |

每 token 对应矩阵一行，`X∈R^(n×d)`。保留原 PDF 的步骤映射：

| 步骤 | 运算 |
| --- | --- |
| 1–2 | 标注规范和维度约定 |
| 3 | tokenization 得到 token ID |
| 4 | 从 `W_E[N_v,d]` 查表得到 embedding |
| 5 | 加位置信息，示例 `X=E+P`；其他模型可能用 RoPE |
| 6 / 6.1 | 进入 block，先做 `LN_1(X)` |
| 7 | 每头投影 Q/K/V，分别 `[n,d_h]` |
| 8 | `QKᵀ/sqrt(d_h)`，得到 `[n,n]` 分数 |
| 9 | causal mask，禁止未来 token |
| 10 | 每行 softmax 得到注意力权重 A |
| 11 | `AV`，每头 `[n,d_h]` |
| 12 | 拼接所有 head，得到 `[n,d]` |
| 13 | 输出投影 `W_O` |
| 14 | 第一次残差加法 |
| 15.1–15.4 | `LN_2` → Linear d→d_ff → GELU → Linear d_ff→d |
| 16 | 第二次残差加法 |
| 17 | 重复 L 层，得到 `X^(L)` |
| 18 | final LN，取最后位置 hidden state |
| 19 | 输出词表投影 `W_U[d,N_v]` 得到 logits |
| 20 | softmax/decoding，选择下一个 token ID |

Attention 输出并非已完成下一个 token 预测，后续 MLP、残差和输出头仍是
已训练架构的一部分。`X^(96)` 是第 96 层后的全部 token 表示，不是词表概率。
logits 是未归一化分数；输入输出 token ID 共用同一词表含义，但 `W_E` 与
`W_U` 是否共享权重要看具体实现，不能从维度相容就推断已经绑定。
LN 的均值/方差按样本动态计算，缩放/偏置可学习；残差加法本身无可学习权重。
KV cache 缓存已有位置的 K/V，不等于输出概率或最终 hidden state。


## 活动长期目标进展（2026-11-24 22时，日本时间）

用户正式设定目标，截止2026-11-25 09:00 JST；不得因启动后台任务便宣称完成。
用户已明确确认同意MP3D条款并取得下载资格。W&B本机已认证（不记录密钥）。
DISPLAY=:1，terminator可用。可见窗口标题 `CoF-M MP3D assets - visible`，
X窗口0x4e00007，已用xwininfo核实。当前正在下载授权真实房屋资产，首个
2azQ1b91cZZ.glb已落盘并通过ZIP读完CRC验证。下载模块 experiments/cofm_assets.py
从官方 mp3d_habitat.zip 用HTTP Range读取，压缩包16,085,306,031字节；
90房屋只取glb/house/navmesh共7,099,083,493字节，无需全包16GB。
目录 artifacts/cof-m/multiscene-20261124，assets/inventory.json完整90房屋
文件列表，assets/status.json与assets-console.log为实际进度；
visible-terminal.json记终端进程；research-status.json记目标尚未完成。
原用户download_mp.py只读取，未盲目执行其默认ALL（会下载1.3TB原数据）。

新增worker survey模式，半径0、净高0.2，重建navmesh自动找水平楼层。
已在旧示例验证主要层高0.01245m；发现1m高度小桌面伪楼层4.2m²，
加入面积至少8m²且至少最大楼层15%的过滤。新房屋的house有L记录，
可结合其原始Z-up楼层标高作进一步核验，不能假定所有floor_y=0。

下一步必须继续：尽快在新下载房屋survey；用粗分辨率筛路径和窄段，
对候选裁出房间局部细栅格并以真实0.2m高度深度双向测距验证宽度，
房屋级14/3/3划分，先小数据可见终端W&B短训，再扩展并评估。
大房屋全图1cm会触发1.5M栅格上限，需先粗筛再局部裁剪，不能简单
全图增大分辨率当最终精细净空。全流程尚未实现/跑通，不得冒充完成。
远程Range单元测试及既有route回归5项已通过。下载运行可重入跳过完整
文件，.part不当成功，不得仅凭旧status断言仍活跃，要查PID/文件增长。


### 长期目标续进：真实房屋筛选已运行

新增 experiments/cofm_screen.py；第二个可见终端 `CoF-M house screening - visible`
已用X窗口0x5200007核实。screen-visible-terminal.json记录启动，
screening-status.json记录逐房屋实际结果。新worker probe模式采用1×1深度、
0.001–3m、1°视场，在候选路线法向两侧、5个相邻横断面测真实宽度；
至少两个断面落65–85cm或85–110cm才纳入候选。当前代码按数量判定，
后续审查应加相邻断面连续性，避免隔离异常；不能把栅格宽度冒充实测。
2azQ1b91cZZ实测已有1个primary/7个secondary候选，QUCTc6BB5sX有2/2；
它们是不同真实房屋。其他房屋仍在检查，不保证下载的都合格。

筛选先以5cm粗navmesh和同分辨率场找路径，floor自动检测；用于候选排序，
最终采集前还需每候选局部裁剪1cm占据、2.5cm场并再检查路径是否穿过
实测瓶颈。全图1cm过大，不能直接导入。crop后坐标换算：
new_x=coarse_x+coarse_origin_x-new_origin_x；new_y相同。
每路径取瓶颈前后约1m作为起终点，细路径若绕开瓶颈则不算有效样本。

SequenceData已新增测试隔离：默认彻底排除route.split=test；
仅evaluation_split='test'在评估只读视图里把测试帧作为validation_ids供
metrics复用，不能把测试路线加入反向传播或checkpoint选择。需补专门测试。

下一步应立刻实现细裁剪采集与pilot训练，不必等90个下载全部完成。
房屋split要在pilot前确定并保持不可变：原17DR房屋已被旧权重训练，
只能属于train；pilot validation房屋以后不得转入test。建议scene_id哈希
固定train/val/test桶，再从合格房屋中填14/3/3配额。
旧screen进程目标20合格房屋，可能含secondary-only，最终选20时需
按primary数量/实测多样性排序，必要时继续检查替补房屋。

注意：worker函数已有实验超时，但目标09:00总截止尚需可见协调器负责，
不能只靠模型在线。数据、可恢复训练、W&B短训和最终测试目前尚未完成。


### 长期研究当前可恢复状态（2026-11-24 22:43 JST，覆盖上文旧待办）

目标仍 active，截止2026-11-25 09:00 JST。用户已授权下载，W&B在线已实跑，
桌面DISPLAY=:1、terminator可用。不要重新询问授权，不要恢复旧单房屋长训练。

根目录 artifacts/cof-m/multiscene-20261124，数据保持Git忽略、不上传。
现有新模块：cofm_assets / cofm_screen / cofm_multiscene_collect /
cofm_multiscene_audit / cofm_multiscene_evaluate / cofm_research。
所有模块在src/cofl/experiments，用户命令以python -m开头。

小规模实跑已完成：3真实房屋6路线170帧，56 train、57 validation、57 test，
数据85,889,995字节；benchmark3epoch(54 pairs/epoch)中位1.45449秒。
W&B实际 https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/z6cfwpeu
pilot-evaluation-baseline与pilot-evaluation-short记录完全相同验证数据上的比较：
世界系角均值4.4624->2.8285度，P95 15.0893->8.8917，RMSE .013874->.007385。
仅1验证房屋，不能扩大解释。teacher max world mismatch审查约3e-8。
双端点teacher_A和trained_A各仅2/28帧可行，后续reference_expired；
B各5/28、4/28。接续误差0只针对成功接续，不能说整段穿缝成功。
这些是真实限制，最终应保留失败，不静默reset或伪造飞行闭环。

已修复试采集Studio键大写校验问题，scene key mp3d-<house.lower()>-gap-XX；
原始house_id保留大小写用于划分/去重。96次软件失败已保留日志并恢复重试，
不能当几何失败；config-error-retry-audit.json为凭据。
少量父进程中断的未完成片段由startup恢复并记录recovery.jsonl。
新增--navmesh-cache，按源文件mtime/size和构建参数验证后逐屋复用。
精采添加window_anchor_xy对准实测gap，至少25cm接近/离开。
probe已改为至少两个相邻断面合格，旧筛选进程结果仍只作候选，精采会复核。

当前可见协调器标题 CoF-M research controller - visible，窗口0x7400007，
终端PID355342；实际命令/启动时间在research-visible-terminal.json。
协调器阶段expanded-collection，子采集PID从research-child.json读。
之前64/h采集控制器已停止，改每轮每房屋最多4路线，目标32/h（50GB是上限）。
先前验证房屋YmJkqBEsHnH已积累52路线，新调度不再追加到该房屋；其余轮换。
预留根目录43GB（含未来7.1GB完整资产、1GB权重/日志预留），旧cof-m约6.3GB。
first screening20已结束；可见replacement screening在继续target90。
assets在可见终端持续官方Range下载90房屋glb/house/navmesh总7.1GB。
截图核实窗口不等于任务仍活跃，后续查实际PID、文件增长、尾部错误。

协调器源cofm_research.py顺序：00:30前采集32/h -> audit -> frozen-dataset ->
baseline全验证 -> expanded-benchmark在线1epoch -> 多轮在线长训(2/4/6/8h累计,
每epoch全验证) -> 每轮固定验证世界系评估 -> guarded一致性选择selected-policy.pt ->
最终完整测试房屋baseline/selected评估和逐房屋规划诊断 -> results.json。
08:25停止优化、09:00总截止。连续两轮无guarded改善则停止盲目长训。
不要仅凭协调器启动或首个pilot将目标标complete。当前未完成20房屋训练/最终测试。

数据audit检查真实house split、65-110cm范围、接近/离开、时间步、文件齐全、
teacher世界标签一致性、总cof-m占用<50GB。train加载器隔离test，新增专门测试。
训练W&B增加val/aligned_pair_*；最终eval有by_house与方向有效覆盖率。
15项资产/隔离/temporal/runner测试已通过。coordinator启动后源有小幅评估/恢复
逻辑更新；其子进程会加载新源码，但当前协调器Python本身已载入旧版本，
不要假定它会热更新。仅在出现实际问题时有序停止/恢复，不要频繁重启采集。

后续必要工作：监督采集是否达到20不同房屋、14/3/3配额（目前选19缺第三test，
screen已找到82sE5b5pLXE候选，下轮会纳入）；审查新精采失败、容量和数据质量；
检查visible controller是否自动进入在线短训/长训，提供新实际Run链接；
分析多房屋验证与保留测试的世界连续性，特别双端点oracle也失败的限制。
终端读取/网络/GPU需要exec_command require_escalated，基础sandbox只能看到自身进程。
不要用Path('.venv/bin/python').resolve()启动venv，它会解析到系统uv解释器导致
ModuleNotFoundError；用absolute()保留venv入口。无需新增MD，只维护这两个文档。


22:46 JST附加审查：新增teacher-planning-diagnosis.json，对pilot非测试房屋共113帧，
局部可见teacher A=8/113，完整全局teacher oracle A=15/113，B均21/113。
完整oracle仍失败，说明不能靠长训自动解决规划约束。验证路线gZ...04完整oracle
仅连续4帧成功，随后minimum_span触发、reference_expired。未放宽最小机体宽度、
未静默重选组合来制造成功。新增replay参数oracle_full_teacher只用于privileged
诊断，默认部署/指标路径不变。原始神经预测的世界系指标不经过memory平滑。
完整数据评估新增by_house、pair_direction_coverage和checkpoint/dataset SHA256。
18项相关测试通过；最后replay诊断更改后又完成temporal回归。


### 最新关键修正：角度/表面朝向测宽v2（2026-11-24 22:59 JST）

上一次“7房屋79路线”的数据尚未过严格角度复核，现已修正，不可沿用旧数量。
多角度调查发现单路径法向会量大；但把所有斜角最小值当净宽也会把非对向
拐角误判。已在commentary明确更正此过早解释。最终采用 angular-facing-v2：
路径法向±45°每5°扫描，每方向±2°辅助估计表面切向，要求两侧表面法向与
射线方向差<=25°；5断面相距2cm，至少两个相邻断面属于同一档，任何有效
最小宽度<65cm则拒绝。深度有效阈值从错误的3cm降至2mm，支持合法2cm贴墙。
PROBE_VERSION在cofm_screen.py；新精采缓存verified-angular-facing-v2.json，
旧verified.json只作历史记录，不能当新规则合格证明。

解析几何7个测试已通过：斜向30°通道正确宽度、2cm贴墙、不把55cm斜量成
77.8cm、95cm副档、附近变窄、传感缺测、两垂直拐角不是门口。
相关批次测试21项通过，增加拐角测试后单模块7项通过。

协调器曾有序SIGTERM停止以复核，停止时93路线；cofm_revalidate_widths模块
已在可见终端完成：保留81、剔除12（未引用的原始失败pack仍留存供审计，
计入容量）。dataset-before-width-v2.json保存前清单，width-revalidation.json
记录拒绝与原因，新dataset.json只引用合格81。旧3房屋pilot剔除了1条test路线，
有效5路线141帧；train56和validation57输入完全未变，老W&B短训仍有效。
pilot-v2-dataset为修正后清单，pilot-correction-gate.json已passed并记录同路径/
mtime早于原benchmark和文件SHA256，避免无依据再做同样短训练。

实际audit：10真实房屋81路线2386帧，68primary/13secondary，84%primary，
同world_index坐标差0，teacher最大世界分量差4.858e-8，4,354,597重叠点，
all_cofm_artifact_bytes=10,481,037,027（含旧数据，仍远低50GB）。
现audit强制measurement_version=angular-facing-v2，旧测量不能蒙混进入训练。

在停止窗口还修订selected-houses.json：保留全部已验证房屋、不可变split，
用更大候选池替换尚未采集的低primary房屋；selection-quality-revision.json
保存前后表。候选名单已达14train/3validation/3test=20，但实际入库仍10栋，
20不得冒充已完成。包含新增强候选JmbYfDe2QKZ、s8pcmisQ38h、sKLMLpTHeUy等。

已在新可见终端恢复：CoF-M corrected research controller - visible，
窗口0x8800007，终端PID372644；research-visible-terminal.json为新启动记录。
实际子进程从research-child.json查，当前expanded-collection，在采JmbY...。
旧协调器355372已正常停止，根research.lock已由新实例持有。
旧中断误写expanded-collection-success marker已由revalidator删除；execute
现在先检查self.stopping再记成功，避免中断阶段被误跳过。
新协调器启动时强制pilot-correction-gate通过，已载入全部最新源码。

后续选择更公平：全验证按房屋等权平均(angle_mean+P95)排名，且pooled世界
向量RMSE<=原模型1.1倍、teacher RMSE<=原模型1.25倍为guard；保留完整逐房屋
指标与检查点/清单SHA256。其余deadline不变，00:30采集截止、08:25优化截止。
不要再重启现协调器除非发现实质错误；继续观察真实进程、文件增长、20栋
是否最终精采合格及在线W&B是否启动，最后必须审核results.json而非仅看脚本结束。


### 23:08 JST性能修正（当前任务继续）

精采瓶颈已实测：570射线角度/朝向probe约0.65–0.75秒，慢的是每crop
get_topdown_view(1cm)重算整屋，占几十秒。新增matterport_worker.cached_topdown，
以navmesh源签名+floor+resolution+tolerance生成SHA键，缓存完整楼层free/bounds
到navmesh-cache/<scene>.topdown-<hash>.npz。crop仅复用后裁剪。源变化/楼层变化
不复用，atomic npz写入。单元测试覆盖重用、跨楼层隔离、源变化失效。
真实JmbYfDe2QKZ gap02验证：首次37.2539秒、复用0.5761秒，free bitwise完全一致，
origin/尺寸/分辨率/floor完全一致。cache-validation.json与可见验证终端日志为证。
现有collector无需重启：每次import启动独立worker会读取新源码，已自动生效。
当前实际精采13栋93路线2719帧；继续观察完整20栋/14-3-3与数据总量。
full benchmark仅1epoch时timing文案改为包含warmup，避免虚假声称已排除。


### 最新：20真实房屋已核验，采样短对照已结束（23:22 JST）

源资产audit已增强：逐crop检查source_scene精确指向assets/<house>/<house>.glb，
每个原GLB流式SHA256。最新一次审查20栋186路线5438帧，14/3/3，20个原GLB
哈希互异，82.8%primary，同world_id坐标差0，teacher世界分量差5.777e-8，
全部cof-m总13.85GB。不是把同一房屋crop当多屋。当前数据继续增长至244路线7196帧。

评估增强（已实跑核对）：SequenceData(evaluation_split='validation')只加载验证
房屋，'test'只加载test。两者都是只读映射到validation_ids；原split保存在source_split，
源文件不改。训练默认None仍排除test。最终独立评估保留全部重叠world_index，
不沿用训练时2048 pair点上限；测试130帧/3000共享点场景证明eval保留3000、train2048。
新增按house、width_bucket分组和gap附近0.75m半径统计。evaluation-scope-check
真实57帧验证得到与旧结果逐数相同，evaluation-scope-comparison.json passed。
新每次评估会复制evaluated-policy.pt，附SHA256，避免后续policy.pt覆盖丢失证据。

发现小pilot近gap误差比全视野高：原模型近区mean6.227/P95 19.395/RMSE .012949，
短训近区4.745/16.162/.007002（全视野2.829/8.892/.007385）。
据此做了真正短对照，已完成，不能把这两段当8h主训练！
query-study-dataset冻结34路线960帧，14train/3val各最多2个不同candidate优先primary，
test完全未载入。query-study-plan.json在训练前写明假设和接受阈值。
两组均相同初始权重、架构、teacher、loss、seed、3epoch、2283更新；
--query-seed1717让query RNG与pair-order RNG分离，epoch-orders.jsonl证明3epoch顺序
逐SHA相同。--near-fraction0 vs .5，近区定义当前相机1.5m范围。
训练均在线W&B、在可见CoF-M online query sampling study - visible终端：
uniform https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/38gqaxsq
near-half https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/3p54q09p

结果query-study-results.json：near-half虽然全视野角mean/P95改善2.6%/3.2%、
向量RMSE改善17.1%，但near-gap mean/P95/RMSE恶化3.6%/8.0%/5.7%，三栋验证
房屋near mean均差，按预先阈值rejected，selected_near_fraction=0。
主训练保持原uniform，不要擅自给长期训练加.5近处采样。新的训练参数默认0，
query-seed默认None完全保留旧RNG行为；resume新增采样配置校验和query_rng状态。
此负对照真实完成，不能声称近处采样有效。29项相关测试已通过。

现有主协调器和collector无需重启，仍PID372762精采、00:30截止，尚未开始
full-dataset 8h主训练。后续的独立trainer/evaluator子进程会读取新源码和默认uniform。
剩余必须监督：资产下载结束/总容量、精采结束后audit+freeze+online full benchmark，
主训练实际Run链接、各轮全验证含近区和逐屋、保留test基线/选择模型、参考接续失败，
09:00停止新实验。目标仍active，不能因20栋或短对照完成而标全部完成。


### 23:31 JST续进（主长训尚未启动）

采集稳定PID372762，最新20栋428路线12947帧，root11.97GB，仍expanded-collection。
本轮属于verified wait +恢复证据核查，没有重启或改变主训练采样。
实际读取两组short-study resume.pt(weights_only=True)，与policy-last.pt全部
state_dict tensor逐项torch.equal：都相同；各含582优化器参数状态、scheduler、
query_rng、5056字节torch RNG、1个CUDA RNG，dataset SHA也匹配。
证据resume-checkpoint-inspection.json。这里只验证可加载及内容一致，没有宣称
已经进行了一次真实长训续跑；后续阶段resume仍需观察实际进程与W&B。
本机W&B0.23.1源码wandb_run.py的initial/resume config更新均allow_val_change=True，
未为此重复创建无更新的假训练Run。仍须等生成完成、freeze、online full benchmark、
8h分轮主训练和最后test；不要仅因20屋与短对照结束而complete目标。


### 23:36 JST等待采集收尾

真实collector372762仍live，数据20栋559路线17092帧（持续增长），主训练未开始。
发现X7HyMhZNoso有17条合格路线且所有可尝试key已检查完；32/h是本轮计划配额，
不是用户硬性下限，不应补入不合格路线。remaining-candidate-check.json为一次检查。
2azQ1b91cZZ也可能因1primary+secondary配额最大只到24，须按真实候选数确认。
现脚本的all houses>=32退出条件可能永远不满足，直到00:30才退出。后续要避免
候选耗尽后空等：按原main相同条件计算每个<32房屋的eligible未尝试key数
（16variant/ci，跳过已attempt，且coarse secondary在已有8条时跳过）。
若20屋都已有有效数据、所有不足32房屋均无eligible key、其余已>=32，保存
真实closed-candidate原因后，可只给collector PID发SIGTERM让其完成当前pack并退出；
不要停止父research controller。父会继续audit/freeze/online benchmark/主训练。
发信号前从/proc核实最新research-child确为本root collector，避免误停已开始的trainer。
这只是在已穷尽候选时结束采集，不能仅凭时间或旧状态提前结束仍在推进的采集。


### 最新关键状态：采集已结束并冻结（23:45 JST，主训练待开始）

所有eligible key已检查完，collection-exhaustion-check.json证明；未补不合格数据。
实际20栋632路线19393帧，14train/3val/3test；4栋少于32：D7=31、X7=17、
EDJ=28、2az=24；Ym已有52，其他达到32。23:38:51仅给collector372762 SIGTERM，
其完成原子样本并退出，父协调器继续audit。expanded-collection-success.json有效。

首个最终audit失败：X7 gap05 variant11 帧29->30，共同world IDs=0；进一步用
完整可见teacher重新计算仍36/1051个可见点、交集0，证明是真实遮挡而非4k抽样丢点。
没有删这条难例，没有臆造共享标签，也没把空集记成0误差。
审查器现在与原训练loader语义一致：显式列unpaired_transitions；只有真共享点
才核查坐标/向量，任何坐标/向量错误仍失败；每条路线至少有可用配对。
根dataset未改，全部632/19393保留。SeqData新增unpaired_transitions记录，原有
<16跳过pair的行为不变；该帧29和30仍通过各自其他邻帧接受单帧teacher监督。
新单测4帧disocclusion证明保留帧、只有(0,1)/(2,3)配对，1->2显式未配对。
最终audit passed：18760有效转场/18761，共1未配对，coverage .9999467；
teacher最大差6.355e-8，world坐标差0，全部cof-m22.49GB含旧数据，低于50GB。
失败首轮日志仍在dataset-audit-console.log和research-events.jsonl，没有掩盖。

已恢复可见新终端CoF-M main training controller - visible，窗口0x9800007，
终端PID426953，research-visible-terminal.json新启动。此次会跳过已完成采集，
重新audit成功后已写frozen-dataset/dataset.json（632路线绝对文件引用），
frozen-collection-summary.json含其SHA256。最新stage=validation-baseline，
实际子PID427197已确认live，正在3验证房屋完整预测；不要误重启或重采。
下一步expanded-benchmark在线1epoch测真实epoch时间，然后multihouse-train
分轮2/4/6/8累计小时，保留uniform query sampling（近采样短对照已否决）。
仍要提供新W&B实际URL、监督每轮val full/near/by_house、test baseline/selected、
双端点参考接续、最终审查与截止；目标未完成。


### 主训练已真实启动（23:55 JST）

expanded-benchmark完整1epoch已完成：12833步，训练347.9069秒、验证28.6475秒，
约6分17秒/epoch（含warmup的单epoch，不是假称多epoch中位数），8h估计77epoch。
实际在线校准Run https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/23h6tcs7

主协调器自动进入training-round-1，实际trainer PID429517 live，窗口仍
CoF-M main training controller - visible。主在线Run：
https://wandb.ai/zicenxiong42-the-university-of-tokyo/CoF-M/runs/488yfgy3
multihouse-train/config.json：train_frames13266 / train_pairs12833 / validation3441，
14train/3val，test2686帧未加载；unpaired1、near_fraction0保留uniform，query_seedNone。
数据manifest SHA与frozen-dataset完全匹配。第一轮--hours2累计预算，后续4/6/8h
会resume同Run/优化器/游标，08:25绝对停止优化，09:00总截止。
actual fully-frozen验证基线（validation-baseline/evaluation.json）为3房屋3441帧：
world mean4.16031/P95 13.4592/RMSE .0173843，近gap0.75m：5.09695/16.1595/.0134349。
逐屋/按宽度指标已保存；后续只能在同一冻结清单比较，不能拿tiny pilot作长训对照。
全套相关测试30项通过。目标仍active，8h主训和最终保留test尚未完成。

监督重点：状态5分钟checkpoint才更新，首epoch约6min，不能因step0旧文件就
判stopped；已用GPU实际负载与/proc确认。每2h轮次后独立全量val世界对齐+
near/by_house/by_width评估，检查相对基线和guard，连续两轮无改善停止盲训。
保存每次evaluated-policy.pt，最后test与A/B参考不能省略。必要时留意resume的
首个未完成epoch日志：旧epoch_mean只统计恢复后部分更新，若要改日志需明确
segment scope，不要因此改训练内容或重复数据。


### 00:04 JST早期全量验证结果（主训仍在进行）

已额外在可见终端CoF-M first full epoch evaluation - visible评价校准训练
expanded-benchmark/policy-last.pt（完整12833更新），没有拿best初始权重冒充训练后。
validation-after-one-epoch/evaluation.json与validation-baseline同一冻结SHA和3441帧，
全已存重叠点，无memory平滑：mean4.1603->1.7182，P95 13.4592->5.0146，
RMSE .0173843->.00527986；near gap .75m：5.09695->2.31716，16.1595->6.75739，
.0134349->.00530102。Teacher场RMSE .0548565->.0411483，非简单塌成零场。
first-full-epoch-comparison.json与.png保存指标/比值/数据权重SHA。图中准确称
“Stored sector queries”，不是未采样的完整空间。此为validation，test仍未读取。
主trainer429517仍live，已完成epoch1，step12833，继续第一轮2h；不要停止或标complete。

下一项有依据的参考评估检查：旧pilot可见teacher A integration_failures记录
field_support_missing197次，B有584次，而当前回放只用训练标签中最多4096个5m
查询点构建.025m且.02m有限支持的memory。这可能把训练抽样的稀疏空洞当成
实际传感不可见。完整world oracle A15/113 vs可见稀疏A8/113混合了遮挡和抽样影响。
可在不改训练/模型/碰撞/最小跨度的前提下，诊断使用“2m内完整可见网格查询”
的teacher与同一个网络（local_labels保持radius=5做模型r/5归一化，再过滤r<=2m，
千万不要改成/2），对照稀疏回放。网络支持任意query，可prepare_context每帧一次；
2m覆盖seed<=1.2m加span与.6s*.5m/s积分。只改参考评估采样，不得隐式使用
遮挡后的全世界GT，不得为提高成功率放宽min span/碰撞约束。先做pilot实测，
记录可行帧/成功接续次数/两端点跳量和总延时，物理minimum_span失败仍应保留。
这个后续诊断还没有实现，不要把待办当已完成。8h主训和最终test仍为必需。


### 最新关键状态：真实续跑与参考诊断（00:35 JST）

主训练仍第一轮2h，过去00:23–00:27为修正“已实测更好的一轮校准模型未纳入
候选池”做了一次有序checkpoint停/续，不是重头训练。父426973/子429517已退出。
新可见终端CoF-M continued main training - visible，窗口0xac00007，终端439077；
新真实trainer439210，继续同W&B Run488yfgy3。启动日志明确Resuming run。
实际old stopped epoch4 step61792 cursor10460；新process补2373更新完成epoch5到
64165，actual-resume-verification.json的cursor_accounting_matches=True。之后已71616步。
优化器、scheduler、两类RNG/游标均restore，数据/net/loss/near_fraction0未改。
恢复首个epoch loss只覆盖remainder，现以train/resumed_epoch_segment_mean区分，
完整epoch仍train/epoch_mean，避免部分均值冒充整epoch均值。

cofm_research已在新实例载入修正：startup把validation-after-one-epoch及已完成
validation-round-N的pinned evaluated-policy.pt加入原有同scope/teacher-RMSE/vector
RMSE guard+equal-house angleMean+P95候选池；必须数据SHA、帧数、split一致且
权重SHA匹配。已把校准1epoch模型保存为selected-policy.pt，selection.json明确
candidate_origin=validation-after-one-epoch且hash匹配；后续更好才替换。
这与继续训练的resume.pt独立，不会让训练退回1epoch或重复旧更新。

新增cofm_reference_eval.py / cofm_reference_study.py，未改训练或碰撞/跨度约束。
原假设“4k采样空洞导致field_support_missing”做了真实只读对照：pilot57验证帧
以及三验证房屋固定首路线85帧，2m/完整5m depth-visible grid。完整5m结果与
stored-sparse完全相同，查询数644..3885（这些首路线原本未触发4096 cap），
因此该组失败不能归因采样空洞，不能声称dense修复成功。
reference-full-support-study/comparison.json为三屋对照，control-verification.json
证明85帧175427共同点的网络预测完全相同、原可见集合包含于dense集合。
Query decoder无query self-attn，新增测试证明单点预测不受同batch其他query影响；
r/5归一化保持不变，深度可见性和GTreachable mask不变，不用遮挡后全世界oracle。

三屋85帧、一轮权重：teacher_A9 feasible /6checked joins；trained_A8/5，最大两
端点位置跳2.29e-16、速度1.14e-14；trained_B14feasible/9checked，max位置跳.328m，
有2个旧参考不覆盖当前时间，明确不可测而非0。memory/planner以及decode+输入准备
全计算P95约A.0428s/B.0907s（并发训练条件），不含传感采集/飞控，不是实时闭环证明。
最小跨度、真实可见性、reference_expired等失败仍保留，没有静默reset或放宽条件。
新增独立reference_join_metrics按相同timestamp核对两端点C0/C1，带checked counts。

最终multiscene_evaluate(planning=True)会用每validation/test房屋固定首路线，
完整5m可见grid重查model/teacher（不改原世界误差统计所用存储查询），记录
independent_endpoint_joins、query timing P95/max/超过.2s比例。训练data与raw
world metrics不变。当前主process已在新源启动，但实际下游full evaluator将独立
import最新版；不要把旧trainer内部4route sparse回放与最终dense protocol混淆。
33项相关测试通过，新增codecompile成功。最终8h/test仍未完成，目标active。


### 00:40 JST进一步注意

全3验证首路线85帧的5m dense/原存储查询完全同结果，原因这些案例644..3885
点本来未触发4k cap；不能泛化说全部632路线的采样都不影响，只能否定该批
失败由cap空洞造成。可见性/最小跨度/过期失败仍实存。独立endpoints检验已纳入
最终multiscene_evaluate planning，带checked counts、None不可测、C0/C1两端点，
以及完整5m可见查询（同r/5、同depth mask和GTreachable，零更改训练）。
新增latency记录max和超过period比例，旧对照已用原timing重算，未造新测量。

真实续跑已验证：actual-resume-verification.json记录old61792+new2373=64165、
epoch4/cursor10460继续至epoch5，same Run488yfgy3，selected-policy SHA匹配已
纳入的一轮候选。当前trainer439210 live，已到epoch6/81432，继续2h第一轮。
selected候选和训练resume完全独立，不能把候选模型替换误当训练回滚。

谨慎解释初期模型：校准Run23h6tcs7的一轮模型与主Run488yfgy3的一轮模型是
两个实际权重，不可混称；两者config/数据SHA、初始文件和epoch1顺序SHA已核对
一致，但实际sampled world指标不同（calib1.819/5.330，main2.562/7.597）。
未强制GPU bitwise deterministic，差异原因未唯一定位，不应承诺同seed逐bit结果。
全量1.718/5.015/.00528只属于保存SHA的calib一轮model，main各轮应读其自己的
全量evaluation，不用sampled512与full存储查询强行等同；短采样对照是单次小试，
仅据预设阈值保守保留默认uniform，不能宣称近采样必然普遍更差。


### 00:50 JST 数据可核查性补充

90房屋下载和粗筛进程均已退出，assets/status.completed_houses=90，
screening-status.checked=90；最终训练仍20屋，未把全部粗筛qualified当严格有效。
可见主协调器439112、trainer439210正常，Run488yfgy3，最近epoch8/102664。
新只读审计脚本 artifacts/cof-m/multiscene-20261124/audit_frozen_payload.py
已在可见终端CoF-M frozen corpus integrity - visible实际跑完4.17s，
保存frozen-payload-inventory.json的80623文件SHA256，10,496,363,353字节。
范围为冻结manifest引用的所有帧RGB/depth/valid/field、pose、teacher/task/path、
scene/raster/free、width_probe、canonical GLB与scene_dataset config。不做测试预测，
未使用test模型指标。后续--verify比较原始清单，发现变化非零退出；不要覆盖清单。
最终审查前应再次verify，确保训练期间源payload没变。frozen-payload-summary
按屋列出123 house/candidate-index分组；632路线含多个起止点，不能称632独立
物理缝隙，也不能保证123分组均是完全不同的门洞。
capacity-progress.json保守计入全部cof-m旧实验与 unused assets，加W&B外部缓存，
24,089,472,833字节<50GB。最终评估后刷新，不以旧快照当最终容量。
主训练第一轮2h仍未完成，results.json尚无，测试房屋还未模型评估，目标active。


### 00:52 JST 原始向量幅值审计

新增 artifacts/.../audit_vector_amplitude.py，只读取已有split-only predictions
与frozen标签，逐帧核对world_index一致，不跑forward或训练。实际baseline与
validation-after-one-epoch两组均跑完3441帧6994694查询（窄口1629523）。
各evaluation目录新增vector-amplitude-audit.json。teacher component RMS .124724；
1epoch prediction RMS .120157，比例.963382，near ratio .904072；非terminal
target norm>.01时prednorm<.001比例0，全局teacher RMSE/全零基线 .329914，
near .571612，预测cos均值 .961916，near .913687，未见整体零场退化。
这不是窄口规划可用证明，near仍比全局差。最终选定/测试须以同脚本复核，
命令python artifacts/cof-m/multiscene-20261124/audit_vector_amplitude.py validation-selected test-baseline test-selected
（仅等上述evaluation.json和predictions真实完成后执行，不能提前触碰test）。
main-online-progress.json由W&B只读API确认00:50 state=running epoch8/102664，
url488yfgy3；history查询因指定字段同一行未齐返回空，但summary正确，不能
把空history当成没上传或补造loss。trainer439210仍第一轮2h，下一正式评估待完成。


### 00:54 JST teacher A首次失效几何

只读解析已有3val-house dense-visible_teacher_A references，精确取上一成功
参考在当前timestamp的端点，在对应teacher.npz用RegularGridInterpolator核对
canonical向量（与实际memory插值区分）。first-failure-geometry.json保存于
reference-full-support-study：gZ第3帧span.720001，memory角84.9469，canonical
83.7168；EDJ第3帧span.670110，memory角83.9661，canonical84.0366，均不通过
85-95。Ym第14帧span.620010，canonical88.5144合法但minimum_span失败，
canonical未缩放width derivative-.123786。端点F均finite；不是简单field cap问题。
A严格继承reference start+第一速度，故当前旧chord已不满足angle时，改新start
旋转也无法在保持exact C0的同时通过_join的同角条件。固定世界场不等于该
chord垂直几何不变量，这组GT反例不应归咎只要网络多训就能好。minspan.60为
当前原型测试配置而非真实AMB实测标定。本轮主训练/teacher/规划条件均未修改。
最终报告要区分raw worldfield指标改善和下游参考可持续性仍差。


### 02:04 JST 第一轮2h结果与候选保存修正

第一轮真实结束16:57:06UTC，18整epoch+第19epoch cursor11104，step242098，
累计7227.08s含末次回放，优化前checkpoint active elapsed约7200s。
validation-round-1全3441帧6388645共同点：mean1.910156/P955.724290/RMSE.006771216，
teacher RMSE.03966765；near1.710323/4.866877/.004010192。和校准1epoch相比，
全局变差而near改善，不可笼统说长训全面提升。三屋等权score7.37656比calib
6.58458差，所以round-assessment-1 improved=False guardTrue stagnant1，选定
calib仍c7b...。first-long-round-comparison.json核对相同数据及3权重SHA并列全/near。
validation-round-1幅值audit也完成，ratio.97628/near.92518，近零比例0，无整体零场。

发现trainer只存综合val/objective最佳（第5epoch），未独立存主要world指标最佳。
为后续纠正这一候选捕捉偏差，保留旧policy.pt（综合目标），新增policy-world.pt
（全验证pair最多512共享点上按house均等 mean+P95 provisional，teacherRMSE<=
1.25x原始、worldRMSE<=1.1x原始、方向coverage>=.99）；最终仍原全量固定
house-equal规则，并未因near好看就事后改主判据。cofm_checkpoint_selection.py
共享score/guard，validation_score新加by_house/paired-sampled-teacherRMSE/coverage，
不改loss、train随机采样、forward或网络。世界候选跟踪从后续epoch20开始，
不得声称前19轮未保存权重已复原。两种候选各单独全量评估，source指pinned
evaluated-policy快照，避免源policy.pt未来覆盖。新metadata进入resume.pt。

旧协调器439112/子459416在16:59:39UTC发SIGTERM；17:00:06已stop保存，
step244224=19*12833+397，epoch19 cursor397、lr5e-5；两进程确实消失。
新可见终端CoF-M world consistency training - visible，window0xb400007，
terminal460880/parent460938/trainer461071，17:02:11UTC启动同Run488yfgy3，
日志明确Resuming。初始化需要一次原始checkpoint的抽样baseline约30s，随后
再恢复state/RNG；status17:02:51显示step244224/cursor397 lr5e-5，尚未是epoch20
完整结束。下一次应核对old244224+12436=256660，防重复/漏帧；同Run/W&B。
原datasetSHA/frozen payload不变。相关30tests1.22s通过，含house balancing、
防零向量guard与真正validation_score多屋样本聚合，不只mock实现镜像。

第二轮累计4h假设：自动较低LR+正确world候选捕捉能超过calib完整验证score；
保持数据/net/loss，若第二个长轮仍无guarded改进，则不再盲目续训。
最终测试仍未做，results.json不存在，目标active。剩余工作：确认e20恢复、
新world-selection.json/policy-world真实保存并完整验证；之后最终val/test/
endpoint dense协议、幅值审计、payload --verify、终态容量审计、两MD最终结果。


### 02:10 JST 新候选机制真实运行验证

当前父460938/子461071已在同W&B488yfgy3继续。world-selection-resume-verification.json
实际核对旧244224/cursor397 +12436 = 新epoch20 step256660，cursor_accounting
_matches=True；未重置/重复旧epoch。policy-world.pt与world-selection.json已真实
保存epoch20，SHA写入该verification，状态best_sampled_world_epoch=20。
本次新增采样world指标2.35163/7.27392/.008181，完整val候选尚未评估，不能
说新增候选马上提高质量。这仅证明候选保存链路可运行；已有校准一轮selected
仍未被替换。后续低LR调度继续，第二轮累计4h约04:06JST结束，完整评估
composite/world两个检查点。第1长轮stagnant1，第二轮仍无全量guarded改善则
停止盲续训，继续最终val/test和端点评估。
上一goalturn完成2h真实等待+完整评估+定位模型候选排名偏差+小修正+30测试+
实际续跑验证，属于progress而非仅重述状态。monitor functions cells271/286均
已完成，无需再wait它们。goal仍active，保留test尚无模型metrics，results未生成。


### 02:29 JST 预先声明窄口局部伴随模型对照

main全视野house-equal选择不变。为真实回应narrow优先且2h已有global/local
tradeoff，17:27:32UTC、test尚无模型指标时写final-local-comparison-plan.json：
额外validation-only near.75m equal-house mean+P95候选（同global teacher-fit/
vectorRMSE/coverage guards），最终和主选择并列报告；不读test排序、不用test
做任何训练决策。新cofm_local_selection.py读取计划列出的val候选，校验split/
3441frames/frozenSHA/house集合/权重SHA，--finalize仅允许优化完成后的final
val/test/results阶段。现默认preview可运行不拷模型；实际preview提示round1
local score6.3599胜calib8.9483（从文件为准）。两条local tests+三条checkpoint
tests5 passed .73s。无训练变化或训练重启。主461071仍live；旧monitor291
为写计划主动结束，只是停止只读监测cell，不是停止训练，后续不要wait291。

最终处理新增必需项：先只读validation候选运行
python -m cofl.experiments.cofm_local_selection --root artifacts/cof-m/multiscene-20261124 --finalize
（main训练最终结束、stage已validation-selected或更后；不要读test来选）。
若local-selected-policy.pt SHA==selected-policy.pt，则记录复用test-selected且不
造独立test；若不同，另在可见终端跑cofm_multiscene_evaluate --split test
--checkpoint .../local-selected-policy.pt --output .../test-local-selected
--dataset .../frozen-dataset。这是事先声明的并列near候选，不替换主评估规则，
不因test结果再改候选。检查local test的raw/global/near/endpoint指标和幅值，
最终results/report中注明该伴随选择与原主模型global/near取舍。
仍须先完成第二轮累计4h（约04:03–04:06JST），当前02:29训练phase2，目标active。


### 03:20 JST 数据总览、位姿覆盖与接续计数

新artifact脚本render_corpus_overview.py实际运行完成2.2s，生成20栋固定第一
路线frame0的twenty-house-rgbd-contact.png/.json，标house/split/width，JSON
含原RGB/depth路径及SHA。图片已view_image人工检查，改成manual layout无
大面积空白，深度仅显示cap3m不改原值，不是模型输出。原data/labels未变。
recorded-motion-audit.json读取全部632poses：18761adjacent含1无共同点，
translation median .05m/min.046194/max.050000，dt.2s，yaw median2.34224°/
P956.69456°/max6.95927°；train12834adjacent含1不可配，val3329，test2598。
只是原始位姿审计，不接触test模型指标，不是任意运动范围/飞行闭环证明。
记录COG约.25m/s，而参考speed.2m/s，已有非闭环限制仍保留。

cofm_reference_eval.reference_join_metrics补充checked_velocity_links、
checked_consecutive_02s_velocity_links、position_links_without_velocity_support、
unmeasured_velocity_links，避免仅有旧参考末位置就误称测过旧速度。新增
截断旧轨迹仅到.2s的边界测试：position1/velocity0，velocity max=None。
新独立evaluator进程会读取新源，不必重启主训或父协调器。既有三验证85帧
refs只读重算于reference-full-support-study/velocity-link-coverage.json：
model A5pos/5vel、B9/9且2posuncovered；teacher A6/6、B9/9且4uncovered。
未改旧比较的timing/原始轨迹。

相关测试时旧随机FP32 query独立性测试出现4.47e-6舍入失败（与新计数无关）。
将该语义测试固定seed31、复用同一FP32编码features后仅decoder用FP64，
assert1e-10，隔离query batch形状GEMM舍入并加强语义检验；实际训练仍FP32
完全未改，之前真实trained85帧共同点maxabs0的实测记录保留。相关测试
最终17passed（以最近tool结果为准）。
停止的monitor295仅为补读数据时结束只读JS，不是训练停止；主461071/父
460938继续phase training-round-2，下一步重新监测同PID到4h约04:03。
最终仍需final local companion选择及test、全量guarded比、幅值audit、
frozenpayload--verify、50GB/W&B终态/所有显式要求completion audit。


### 03:26 JST query+goal解析负对照（只读val）

为了防止把纯temporal0等同学会障碍，新增artifact analytic_goal_control.py，
在可见终端CoF-M analytic consistency control - visible（terminal479533）实际
完成19.69秒CPU只读评估，不优化、不用RGB/depth/teacher预测、不改主训练。
固定公式Fego=.2*(goal-queryego)/max(norm,.05m)，.2=1/vnorm5，.05=两格；
先写plan再评分，无参数搜索，已用已知方向的平移+yaw测试检查转换正负号。
输入是原polar query与goal_ego，gt可见free mask仅同其他模型作评分域。
3441val帧：world mean2.15597e-6°/P956.83019e-6°/RMSE1.11877e-8，teacher
RMSE .0724702，超过原guard1.25*.0548565=.0685706，guardFalse。
analytic-goal-control.json包括byhouse/bucket/near/每帧预测SHA/原formula与源码
SHA，无需保存200MB全预测。comparison.json并列原模型/校准/两小时且确认
同datasetSHA。重要：解析teacher anglemean10.09765，一轮neural10.93668，
两小时10.09443；不得宣称neural各指标都赢或仅temporal改善就学会障碍。
神经模型teacher向量RMSE .04115/.03967确实优于解析.07247，原guard有实测
负对照可拒绝天生stationary的goal-only场。该对照不是模型候选，未读取test。

主训练461071仍phase2，最近epoch31/408746/lr2.5e-5；source/net/loss未变。
monitor304结束只读JS以做该诊断，不是训练停止；之后重新监测同PID。
剩余约35分钟到累计4h。03:20新增velocity counts已落源，最终独立evaluator
进程会加载，不需重启主训。当前goal仍active，正式test与最终结果尚未做。


### 最新状态：12:15–12:20 JST 截止后主流程复核，附加测试待授权

clock实际2026-11-25 03:15UTC=12:15JST，已过09截止，未再启动任何新实验。
主协调器实际于前夜19:06UTC=04:06JST写results-ready-for-review，主训37完整
epoch+第38部分/cursor11727/486548steps/14427s，连续两长轮未胜原guarded
全局分数，stagnant2提前结束4h而非假称8h。active host cofl.experiments进程0。
5个W&B Run服务端finished，主488yfgy3/486548，selected来自calib23h6tcs7 c7b...。
保留test3屋2686frames：old world5.172857/17.420376/.01867427，selected
1.626266/4.766642/.005178712，near7.144676/24.889020/.02476072 ->
2.157162/6.415175/.004926856。teacher RMSE.053904 ->.033369。
最终幅值审核selected比.967989、近零比例0，原世界ID逐帧对应检查通过。
测试规划固定每屋首路线85帧：selected_A9可行/6pos+6vel检查，maxpos2.22e-16
vel1.11e-14；B15可行/11pos+11vel/1uncovered，maxpos.350828m。
大量失败，不能声称闭环或整段穿缝成功。原refs重算独立指标与JSON完全相等。
39相关pytest1.29s通过；80623file SHA --verify unchanged；checkpoint SHA全通过。
all cofm24.73GB，连整个.venv/.habitat/src/docs/configs/reproduce及外部wandb
cache保守上界34.3897GB<50；数据Git tracked空。容量audit刚更新。

按截止前17:27UTC声明规则，12:15只从validation候选冻结local-selection.json
（尚未读test指标才执行selection），选world-round2快照9d923c...，原全局主
模型未改。附加test-local-selected缺失，未在截止后擅自运行。已通过async
询问用户是否仅允许补跑该次测试2-3分钟，不再训练；理由正是用户明确
“到截止时间停止启动新实验”。未回答不视为授权。若同意，在可见terminal
执行cofm_multiscene_evaluate --split test --checkpoint local-selected-policy.pt
--output test-local-selected --dataset frozen-dataset；随后审核raw/near/refs/幅值。
若用户选择保持截止，则明确取消这项附加测试并结项。没有答案时保留active，
deadline阻塞首次计数本turn=1；可核查主工作已完成，缺额外承诺不能冒充都完成。
completion-audit.json core_verified=True、goal_complete=False，主正式要求证据
全通过；remaining附加local测试待允许或取消。Guide第11节已改为实际主结果，
不要再把selected模型误说是最后37epoch权重或raw世界误差接近0。


12:22 JST：截止限制及未答复补测请求连续第三个goal turn仍存在。主正式流程
完成核查，附加test-local-selected仍缺；目标标记blocked等待用户允许一次
补测或明确取消附加对照。不要把自动continuation当截止延长或授权。


### 最新结项状态：用户延至18:00且允许补跑，全部实验完成核查

用户明确把截止改2026-11-25 18:00JST并说“允许补跑”，撤销旧deadline阻塞。
12:29在可见terminal591264（window0xbc00007，标题CoF-M local candidate
test - visible）启动固定9d923c...候选，只推理。实际PID591283已退出。
local test与主test同3屋2686帧、相同manifestSHA/共同世界点/near集合，
checkpoint哈希吻合，source rawrefs独立复算与metrics完全一致。
局部模型full-world mean2.330287/P957.268267/RMSE.009473697；near
1.998144/6.084391/.006278005。主模型full1.626266/4.766642/.005178712，
near2.157162/6.415175/.004926856。局部角度略好但RMSE及全视野差，
不改原主选择c7b，不使用test重选。A12/85可行、9pos/9vel checked，
max位置2.22e-16、速度1.11e-14；B17/85、10/10 checked、4uncovered，
maxpos.340434。无全程可飞证明，失败保留。

补测后幅值audit已真实跑完，frozen80623payload --verify unchanged，
三组测试same-world和SHA与原refs审计通过，无活动实验进程，预算含全部
cofm旧产物/unused房屋/整套venv和Habitat及代码等34,470,694,790B<50GB。
final-comparison.json汇总3模型，results.json包含local_companion_test与其
validation选择凭据；completion-audit已补充supplementary_local_test=True，
remaining=None、goal_ready_for_completion=True。旧deadline-block-audit已resolved。
相关39tests先前通过后未改训练或评估源，仅补跑固定候选及文档更新。
W&B主Run488yfgy3摘要追加final_test/selected及local_companion指标，依旧
finished，不是续训；服务端验证记录final-wandb-summary-verification.json。
Guide第11节包含最新全结果和授权时序，历史等待记录仅供过程溯源。
目标各项均已有证据，无需为等18:00继续无依据实验。


### 新的普通任务：只检查去掉85–95°门限，未重新训练

用户问“这个忽略之后”，随后强调只希望检验。当前完成的原goal不重开，未创建新goal。
新增EndpointFlowConfig.require_perpendicular bool默认True，关闭时仅放宽候选
与A_join角度范围，仍拒绝无效/零中点场；replay可传同名kwarg。原默认行为与
历史模型可行帧计数6项全部复现。cofm_angle_ablation.py固定同test3屋首路线
85帧，对old/main/local/teacher跑A/B严格及无角度16cases，39.08s完成。
可见terminal614354/child614374已退出，window0xc000007。无optimizer/梯度
更新、无新W&B训练Run，3模型SHA对照前后相同；字段和原始refs已保存。
A old3->7 main9->6 local12->6 teacher13->6；B old19->23 main15->18
local17->20 teacher21->23。单独放宽并非episode成功单调，因为贪心更早选择
新seed，跨度反馈/视野/过期路径会变化，不得把A下降当成网络退化或角度必要证明。
主/local无角度2az第1更新warm_pair_inside_current_sector=False，0candidates；
Gd约span.620命中minimum_span；teacher Gd首参考.2秒下一步无法覆盖_join
需要的旧未来前缀。first-failures.json记录细节，failure候选数不等于失败帧数。
新增斜走廊测试证实角度关闭可选非垂直pair，并以独立已知长参考验证A C0/C1；
不放宽其他约束。13相关tests通过，5文件回归通过见tool输出。
Guide已加独立小节，原最终研究结果与训练checkpoint均不覆盖。
### 新长期目标：五帧滚动窗口训练（2026-11-25 15:33 JST起，尚未完成）

不要与前面已经完成的20屋研究或仅角度消融混淆。本次用户明确授权建立并执行新goal，但截止日期仍为占位符，已通过异步问题询问；未收到具体日期前，不启动按截止安排的正式长训练。独立实现/审查/有界短训练已开始。无额度监控，不承诺自动唤醒，不把试跑或后台启动当作完成。

新输出 `artifacts/cof-m/window-20261125-1533/`；20屋冻结manifest SHA a62982b33acc746f30fd535da095517250852963c076899a4f875f82319f08b8 和14/3/3划分不改。训练初始化旧主c7b，旧主/局部/结果/数据均保留。数据不提交Git/HF，只维护本文件和guide这两份MD。

新增 `training/cofm_window.py`（WindowIndex、任意>=2帧共视轨迹采样、世界系MSE/角度的逐轨迹归一化、精确微批累积、共同冻结BN统计、无权重确定性等价池化）；`experiments/cofm_window_audit.py`；`cofm_window_train.py`（在线W&B、有界步数/时限、锁、模型/AdamW/RNG/窗口顺序游标恢复、代码数据指纹）；`cofm_window_evaluate.py`（lag1/2/4全查询共视原始场、near/house/width、幅值/零场保护）；`cofm_window_short.py`（不可变step60权重与真实恢复对照）；`cofm_window_research.py`（明确截止后可见终端内协调匹配训练/全验证/早停/先冻结选择后测试）。长任务须在用户可见终端启动；协调器本身不会创建桌面终端。

5帧stride1共11538训练窗口、2993验证窗口，一window epoch=57690 frame encodes；2帧12834训练窗口（含一无交集转移，不能记零误差）、3329验证；3帧12402/3217。51窗口/长度的真实抽查teacher世界系最大差1.2e-7；所有boundary为空。模型仍单帧RGB-D+DFormer+goal/query，新增监督不是部署历史记忆。质点场、2cm硬净空、20cm相机和旧分辨率不变。

两组匹配有效frame batch10、queries512、同初值/seed、新AdamW3e-5/decay1e-4/clip1、常数lambda2。2帧每update5窗口，5帧每update2窗口；逐窗口累积但对整个有效batch的teacher/时序项精确归一化。BN统计两组都固定，affine和encoder仍训练；这相对于旧训练是共同变化，不能把相对旧模型的所有提升归因于5帧。

固定验证排名：各屋等权、lag1/2/4等权(mean+P95)；teacher向量/角度/near拟合<=初始化1.1x，各lag世界vectorRMSE<=1.1x，逐屋方向coverage>=.99，幅值比.7–1.3，非终点零场<=.01。无合格训练候选也保留最好的诊断模型，标失败，不能用未训练旧初值冒充新训练成果。test已曾用过，最终选择固定后才访问；A/B相同原85–95°门限与其他约束，COG录制+理想跨度离线，不是真飞。

首个非确定性试跑2帧60步/600frames在线Run j8ucvgjl，5帧60步后为恢复检查续到61步Run g6gkp345，参考61步Run lxhqnmn7。RNG/游标一致但权重最大差1.8e-5，记录recovery-verification.json，不能称逐位恢复。pilot-validation-5在双帧完整评估后才加载可变权重，实际为61步；该不匹配结果明确排除。严格确定性尝试Run1qf99joz于step0因CUDA adaptive_avg_pool2d backward不支持确定性失败，日志保留，未覆盖后再用新目录。

最终短对照实现使用可整除阶段的等价avg_pool2d替代训练端AdaptiveAvgPool（无新参数、state keys不变，CPU值/梯度对照通过），torch deterministic + cublas :4096:8。新在线Run：2帧5l0xjypf，5帧kovh4p8z，连续61步恢复参考ua67i0hg。deterministic-v3-recovery-verification.json证明60+restore+1对61连续运行在模型、optimizer、CPU/CUDA/NumPy RNG、窗口游标/顺序、帧数全部逐位一致。short模块在任何恢复前保存policy-step60.pt、resume-step60.pt、status-step60.json，验证只读不可变step60权重。

相关37 tests通过（窗口/评估/选择/原temporal/原reference/接续）。当前可见终端标题“CoF-M matched pilot v3 deterministic pooling - visible”，启动PID643132；训练段已结束，正依次完成两组验证（未访问新测试）。最终短结果应读取short-comparison.json，不使用早期不匹配组。训练器源码/config在v3已固定；已有v1/v2不可静默按v3恢复，source-v1留旧源码。

容量capacity-latest.json当前保守约34.4GB，包括全部旧/新cofm、完整venv/Habitat和源码等；50GB限制，协调器每子任务前检查并预留2GB。正式协调器尚未运行，没有最终测试/模型选择或整个goal完成声明。下一步：完成短验证与报告，等用户给出新明确截止，按实测安排正式匹配预算训练，保存验证选模后做initial/2/5固定test及同条件A/B，审查所有交付项。

短验证现已完成，short-comparison.json是唯一有效的60步/600frames匹配对照：
initial等屋等lag方向评分9.367264，pair7.936951，window8.104017，后两者guard均True。
window相对pair的方向评分暂差约2.1%，不能宣称5帧胜出；长lag分量RMSE略低。
window lag1/2/4 mean=1.46959/2.09432/2.87370°，P95=4.25859/6.05526/8.19196°，
componentRMSE=.00447947/.00658659/.00900491。teacher fit .0404359，幅值比.94305，
非终点零场0；pair fit .0404489。逐屋/width/near结果均在immutable验证JSON。
两组training_s约14.999/7.341，峰值allocated .438/.897GB；full-window-epoch仅
短测外推642/706s，未实跑完整epoch，且epoch帧数不等。验证request->complete
文件时间戳约63s/组。容量34,934,647,741B，包含完整venv/Habitat的保守统计。
W&B服务端确认5l0xjypf(step60)、kovh4p8z(step61含恢复检查)、ua67i0hg(step61)
均online finished，1qf99joz为failed。完整proof见wandb-verification.json。
37相关测试通过后，另加协调器单测通过：test只能在final-selection.json固定后访问，
协调器恢复不重复训练。source-manifest.json/source-v3保存代码指纹与副本；progress-report.json
记录未完成部分，short-validation.png为独立图表。没有本轮test、正式长训或最终A/B；
截止仍待用户明确填写，保持goal active，不标complete。

补齐点级共视覆盖率（不能拿pair_direction_coverage=100%代替）：所有framepair
shared_world_ids/union_world_ids按总点数累计，lag1/2/4为.895309/.810950/.678163。
三组原始预测只读复用到coverage-baseline/2/5新目录；不访问test，旧评价不覆盖。
short-comparison-before-point-coverage.json保留补充前报告，short-comparison.json
引用新完整指标。相关39tests及git diff --check通过，requirements-audit.json明确
formal_training/test/AB未完成。validation/*已在线记录至两组原W&B Run，coordinator
后续每轮也会向同训练Run追加完整验证；此记录不更新模型。最新容量约35.00GB。

自动续轮（2026-11-25约16:22 JST）仍未收到明确截止；上一轮属于进展，不是纯等待。
未启动新训练，继续修复cofm_window_research的两个真实恢复漏洞：启动前/proc核实同
输出树的存活train/evaluate子进程并拒绝重复；不再让旧status或旧policy-last掩盖较新的
resume.pt。round_checkpoint从断点恢复准确步数/frames并输出逐步不可变模型给评估器。
新增/增强测试验证孤儿进程识别、状态与模型导出滞后时无需重复训练，以及最终选模
早于test；4个协调器测试通过。真实deterministic-v3-5的step61断点实际导出为
policy-checkpoint-step-0000061.pt，CofMPolicy可加载，所有模型tensor与断点完全一致；
coordinator-checkpoint-verification.json为证据。原训练器与v3恢复指纹未改、没有优化步。
正式长训/最终test/AB仍待截止，不标goal完成。

用户恢复goal active后（2026-11-25 18:06 JST）重新核时；截止仍未填写，已异步询问。
确认没有存活子任务、v3训练源码与断点指纹一致、容量35.02GB后，补做一次独立有界
600步/6000frame encodes短对照，每组max240s、同c7b/seed17/lambda2/queries512/
fixedBN/effective batch10。新增cofm_window_pilot.py及pilot-step600/新输出，原60步
结果不覆盖，不使用test，不把这次试跑当成正式长训。可见窗口0xdc00007，启动PID669259。

pilot-step600/comparison.json证明两组各600steps/6000encodes，双帧3000windows、
5334unique frames；五帧1200windows、4950unique frames，组成并非逐图相同。
验证等屋等lag score：pair7.27936866、window6.60439424，相对降低9.2724%。
window lag1/2/4 mean=1.18218/1.71458/2.38454°，P95=3.45846/4.97453/6.75301°，
componentRMSE=.00389540/.00575059/.00784051。两组guard通过，teacher RMSE
.0406281/.0400924，window幅值.939955，无非终点零场。逐屋方向评分分别降低
9.86%/12.19%/5.10%，两宽度档9.59%/10.95%。仅单seed验证证据，不是最终test/AB。
训练时间144.236/69.312s，显存allocated .438/.897GB；完整窗口epoch尚未实跑。
在线Run rvozpl6j(2)和bly00ct9(5)均服务端确认finished/online/step600/valscore；
wandb-verification.json保存同步证据，首次五帧summary延迟后再次只读核实成功。
不可变policy-checkpoint-step-0000600.pt与resume.pt、plan.json、report.json、
learning-curve.png、逐屋/width/near完整验证均在新目录。容量约35.39GB。
当前研究证据比60步时更支持五帧正式实验，但不能越过缺失的截止时间安排正式长训；
目标保持active，正式训练/验证最终选模/test/AB及整目标交付仍未完成。

截止已解除：用户说“工作到10点吧”，按当晚2026-11-25 22:00 Asia/Tokyo；18:19:24
JST核时，前置40tests中的22窗口/协调器回归通过，无存活子任务，容量35.39GB。
18:20在可见终端“CoF-M formal matched training until 22 JST - visible”窗口0xe000007
启动formal-visible.sh；terminal674523/coordinator674545，首train child674651。
正式参数round_steps5769、max_rounds5、patience2、reserve1800、deadline22:00+09。
每组每轮57690frame encodes匹配；5帧恰一完整窗口遍历，2帧epoch定义不同。
新train-2线上Run97vufh4q，train-5待实际创建；相同c7b初始化/seed/训练配置。
coordinator-state.json/formal-console.log记录真实状态，progress-report和study-plan已
标formal running，两个历史deadline-block audits标resolved。旧数据与所有先前结果不改。
首次全窗口耗时、后续验证选模和最后initial/2/5的test/AB待实际完成；不得把启动报完成。
不监控账户额度，不依赖助手持续采样让协调器推进，22点后不启动新实验。

正式首轮pair5769步耗1384.91s，valscore8.43607269(guard/fit后续记录)，较共同pilot600
pair7.279差。修正候选保留逻辑：两组同一个预先600-step网格一并参与原score+guards选模，
不只取较晚正式快照。preformal_candidates验证旧pilot完成早于coordinator-request、整个
训练config相等、manifest/init及权重SHA相符、无test依据；首次实际校验两组通过。
仅改变checkpoint候选保留，不改训练/评价/门限，最终test仍未访问。

维护协调器时发现W&B进程依赖：父级日志SDK把WANDB_SERVICE传给后续trainer，结束
协调器导致服务退出，原train-5 PID680245在step2100 log时报BrokenPipe并真实退出。
最后完整resume2070步/20700encodes；不是仅观察超时，/proc确认原任务不存在。
保留failure.json及console、coordinator-recovery.json，记录丢弃重算30steps/300encodes。
已修正Popen环境去掉WANDB_SERVICE而保留登录设置；coordinator6tests通过。没有改
trainer/model源指纹，因此同config、同线上Run97x40eed从2070精确恢复，非从头训练。
可见恢复终端683164，恢复trainer683495；最新观察2390步、原parent已退出。
待比较有效训练预算与额外物理计算时必须分别列出重放，不能声称零中断或每组物理成本完全相同。
新增cofm_window_report.py只在最终comparison完整后审计/export JSON/CSV/PNG与模型，
不产生第三份MD，不执行训练或用test重选。

首正式轮已实际完成并审计formal-round1-audit.json：两组5769有效updates/57690encodes；
pair累计训练1384.905s，window两段累计666.816s、11538窗口恰完整一遍，维护gap不计入，
物理另加丢弃30步/300encodes。val matched2=8.43607269、5=6.44945678。共同best pool
保留预先600步后，currentbest2为step600/7.27936866，5为step5769/6.44945678。
原failure保留，train-5/failure-resolution.json标已恢复，真实/proc验证trainer683495
不继承WANDB_SERVICE、其自有wandb-core683602，证据wandb-process-isolation-verification。
当前协调器已进入round2，新train2子进程685884；test尚未访问。42相关tests通过。
formal-source-recovered.tar.gz与formal-environment.json记录修复后的调度源，模型/训练源指纹
四文件保持v3，旧formal-source.tar.gz保留初始版本。不要因为原failure文件还在就判定当前失败。


### 五帧研究最终核验（2026-11-25）

用户已指定当晚22:00，阻塞解除；完成3正式匹配轮后按patience2早停，未启动第4轮。
三轮val scores：pair8.43607/8.97458/10.40942；window6.44946/7.46872/8.34876。
共同候选池含正式前已完成、同config且SHA核验的两组600步；最终pair选600、window选5769。
final-selection.json在所有本轮test请求之前固定，test之后没有调参或改选。
完整test2686帧，三个原保留屋，曾使用过不称首次盲测。raw world lag1/2/4的window
mean1.07593/1.57899/2.20602°，P95 3.25165/4.78060/6.56962°，componentRMSE
.00392830/.00589484/.00817747；pair评分7.37540，window6.73044，initial9.58042。
所有共视方向coverage100%，存储可见点交并比.885324/.800698/.663545。
逐屋方向评分均优于pair（10.34%/14.69%/2.93%），两宽度档8.24%/17.10%。
near-gap方向mean/P95下降，但componentRMSE比pair升7.66%/8.59%/4.12%。只读分解
near-gap-vector-decomposition.json显示幅值差项下降、长度加权方向残差能量上升；
不能把角度均值/P95改善说成所有向量指标均改善。未据此改选模型。

A/B固定同3屋首路线85帧：initial9/15、pair9/15、window10/14、teacher13/21可行。
window A独立pos/vel各7checks，max2.22e-16m/1.24e-14m/s，源于规划器旧前缀接续，
不是神经网络零抖动。B各10checks，1旧参考不覆盖，maxpos.487875m、maxvel.119748m/s。
A最长4连续观测帧/.6s/.15m录制COG；B5帧/.8s/.195m。A状态10ok/28no_pair/47expired。
失败后首次诊断：Gd/2az宽约.620m触及.600m下限；sKL warm夹角95.568°超95°，零候选。
这些是录制COG+理想跨度反馈，非实际飞行、非闭环规划COG，完整AMB逆运动学仍未实现。

两组正式有效步17307/encodes173070；window物理多30丢弃重算步/300encodes。
训练段累计pair4091.921s、window1975.860s，峰值Torch allocated .439/.897GB；
实际window3完整窗口epoch，pair6.7426等价窗口epoch，不以epoch直接公平比较。
最新resume.pt保存model/AdamW/CPU-CUDA-NumPy RNG/order/cursor，部署用验证选中模型，
不要部署较差的policy-last。resume-formal.py已验证完成后仅返回报告，不重复训练。
原80,623文件/10,496,363,353B逐一SHA验证无变化，旧c7b/9d923模型未改；全632路线、
19393帧、39,205,812标签核对固定teacher，max world差3.77344e-8，height.2、clearance.02、
resolution.025、无q全部通过。44相关tests通过，git diff --check通过。
正式W&B Run97vufh4q/97x40eed均服务端online finished/step17307，已发布选中step600/5769
的测试摘要（不是最后权重），wandb-final-verification.json有证据，保留原baseline Run不改。
final-report/summary.json、raw-world-metrics.csv、planning-metrics.json、first-failures*.json、
test-world-metrics.png和pair/window-policy.pt是交付。only两MD维护、无Git数据/HF上传。
当前容量约36.60GB，最终精确值见capacity-final.json；没有活动训练，22点后不启动新实验。


### 新夜间研究启动证据（2026-11-26）
cofm_overnight.py固定短LR候选3e-5/1e-5、同best9128初始化、seed17/5帧batch10/queries512。
旧data/init只读，新root continuation-20261126-0009，截止最近10:00+09；每2884新增步验证，
最多60区间/patience6/reserve3600，在线强制，保留50GB约束。新Run333avhpx/zhyd6pnu，
600步val7.1968005/6.9163060，baseline6.4494568；已选1e-5继续，暂不推荐替换旧最佳。
parent755367，window0x10c00007，动态真实进展看state.json，不能凭启动说goal完成。
新增cofm_gap_passage.py和对应测试（1passed），定义recorded crossing±.25m和完整参考覆盖，
避免把单帧可行当穿缝成功。旧val缓存只读结果3可测crossings，teacher/model的A/B均0全覆盖；
不等价物理不可穿。新位置closed-loop必须重新渲染RGB-D，不能复用旧图像假冒新位姿。
CofMService.observation当前Matterport分支不传heading；真实闭环应使用matterport_worker render
显式position_habitat/rotation_xyzw_habitat。现有EndpointFlowPlanner参考种子在COG前方，缺少
实际COG connector，不能把初始参考中心直接teleport成机器人位置。后续研究需保留这些边界。
旧源用户已git staged，本轮不unstage/reset，不更改训练核心四文件指纹。cofm_overnight修复
续调度已推进pilot时从state.pilots取600候选，防round_checkpoint(step600)读到后期resume报错。
当前parent编译于修复前但首跑可继续，修复供之后明确退出后的恢复使用；不主动杀掉原子任务。

当前新goal穿口诊断已实现cofm_gap_closed_loop.py（4条新增相关tests通过），区分teacher全局oracle与真实新位姿RGB-D网络。原首帧82cm弦线6例均unsafe；独立固定几何扫描112条val、68合格路线，每屋第一合格route/frame固定到fixed-closed-loop-starts.json。理想有限速追踪器不teleport；严格门限不变，teacher/model各6例均0pass。teacher4次执行碰撞风险拦截+2无组合，model2次风险拦截+4无组合。不是物理飞行，仍用oracle reachable查询支撑及栅格弦线安全，不能声称仅靠观测完成碰撞保证。已真实渲染实际位置，不复用旧帧；原数据未变。后续instrumentation增加执行后state、模型SHA、rawworld预测、耗时和独立reference joins，需用新输出目录重评才有这些字段，不能把旧run描述成已记录全部新字段。

00:40前后自审修正：早期闭环用了oracle reachable筛查询，不符合完全观测来源。新增observable_queries只用pose/depth固定world lattice，closed_loop默认query-support sensor；8项新增几何/闭环/穿口tests、合并相关36tests通过。旧oracle试跑结果不改，新final-loop目录使用sensor-only；planner仍用oracle栅格free，所以不能称纯RGB-D闭环部署。只重启仍在wait的report PID770012，没有杀训练；新可见report终端PID770872。cofm_overnight_report固定候选后依次teacher/baseline/candidate实际新位姿渲染诊断、geometry oracle、冻结资产SHA/容量/index审计、W&B最终摘要和PNG/JSON。geometry oracle初测2/3路径，但不遵循流线/FOV/perpendicular条件，不计A/B通过；不能将1/3受限搜索失败说成全空间不可行。新resume-visible.py拒绝原parent/child活着时重复，截止后不自动启动每日任务。

因前三正式验证均退化（9252步fit+0.17%但worldRMSE约+17–18%），在尚未读取本轮test前预注册独立temporal-weight20-probe：600步/6000帧、LR1e-5、seed17、5/stride1、同9128初值，仅lambda2→20，与旧pilot-low-lr step600同预算比。只按val guards且score<6.44946才允许进一步正式训练，不合格则停止。不修改原coordinator或live训练四文件，不依据test调参。可见终端773980；源cofm_temporal_weight_probe.py，计划/结果/在线URL保存在该probe目录。此新增支路预算必须计入最终总计，原postreport若未含它需最终补审，不能漏报。

权重20probe已完成且qualified/formal_eligible=True。matched-temporal-probe-audit核实config唯一diff temporal_weight2→20；相同600steps/6000encodes、同数据/seed/init/sourcehash。score4.829876，旧6.449457，同预算λ2=6.916306；raw_world_RMSE比旧降25.6/27.1/27.6%，direction均值降22.3/24.4/25.6%，GTfit0.039775 vs0.040294，amp.9442/zero0/coverage1。仍只有validation，不叫test/飞行成功。新coordinator cofm_guarded_continuation.py，从probe精确Adam/RNG/cursor续训。parent775674/terminal775644，child775782，formal/state.json才是当前主分支；根report是早期λ2独立负结果。每2884验证、patience6/max60/reserve3600，截止10:00+09，未来resume命令见guide。best-resume.pt完整保留600起步及之后每次验证改进状态；last在probe/train/resume。formal选中后独立test及sensor-query新位姿真实渲染A/B，不依赖旧test选超参。最终交付需汇总λ2所有预算+λ20预算（其600包含在自身累计里，不重复计），并补CUDA缓存约1.04GB等容量；旧report已启动进程没加载后来cache/probe补丁，需最终重建或主汇总补全。

01:00 JST前后strong首次正式3484验证4.272399 qualifiedTrue，best-resume已到3484；继续600+n*2884，当前source/模型接口没有变。全goal总report的可见postprocessor是cofm_research_finish（terminal777599），等strong/results后写research-final.json、research-selected-policy.pt、research-test-world-metrics.png、research-validation-history.png。root/final-summary只phase1旧λ2，不是整个goal结束。全局postprocessor源在启动前已纳入runtime缓存/全部3臂/模型与bestoptimizer一致性/评估及新位姿编码计数，后续勿轻易改活进程对应源。
另独立diagnostic新增EndpointFlowConfig.candidate_spacing_m（默认.1完全保持），CLI --candidate-spacing .025仅teacher验证，不放宽门限不改teacher。解析偏心通道old0/dense1证明抽样漏解可能；真实3val路线dense仍0/6pass，所以这不能单独解决CG追踪/跨度约束。结果teacher-dense-proposals单独JSON，不混入主AB，主前后默认.1。19相关tests通过；训练4个核心源码文件没动，因此live resume指纹仍兼容。

新的障碍响应审计只val，非新选模guard回溯：关键turn>=30°224190点(约3.2%)，旧/20-6368方向均值64.3216/64.6422，directgoal63.8944，尽管whole world jitter更好，关键方向仍差。≥60°subset98573点direction约92°，near subset更差。必须在最终说明，不能称已学会绕障。补预注册turn-balanced-probe600/2400，onlyval，标准guards+critical角<=.95旧、criticalRMSE<=旧、coverage>=.99、worldscore<=1.1同预算uniform20；无test调参。独立cofm_turn_balanced_train适配器patch入口sample_window/source_identity，保存sourceSHA和sampling_policy，不改四个live core。只替换supervised extras尾部一半，anchor prefix/positions/basePCG64流不动，hard_rng由state+frameID SHA派生可精确resume。finally修正status恢复命令为适配入口（run中base状态命令暂时仍旧，别拿来恢复balanced）；必须用适配器resume，标准入口config身份不匹配会拒绝。16相关tests通过。probe driver cofm_turn_balance_probe.py，600+2400同arm连续；每预算另保存完整resume-checkpoint-step*.pt，2400补uniform-control-2400新run。若合格才考虑正式，不合格保留负结果。预算要额外计balanced与该control，不能只计原3臂。uniform20现9252best3.800389，12136为3.892215 staleness1。goal-active。

01:36 JST：uniform20已15020验证score3.662368 qualifiedTrue，仍active，之前12136退化后恢复；不能当整个研究已停。turn-balanced600失败 score6.032451 vsmatched4.829876，critical64.6345无改善，formal_eligibleFalse；继续预注册2400并补control2400尚待结果。turn-domain-audit证实critical并非主要终点伪影：224190/6994694=3.205%，目标<.1m0.898%、<.2m1.129%，clr<.1m62.26%、queryr<1.2m77.49%。
新增无NN机制对照cofm_goal_sink_check.py/对应test（1pass），perfect-goal-sink-control.json：F=(G-P)/5完全定常无障碍，A/B目标2/5/10m都在CG约.4/1.2/2.56m因minspan停止，最终span.60–.615。证据说明原始共享目标汇聚flow会在无障碍也收缩，当前硬minspan可能独立导致不可行，不能指望训练连续性单独修复。推导同一连续pair的w/||G-Cref||恒定；B重选可换比例，公式只作为每段流线族条件非B全局界。保留全部原门限、不改teacher。scope为现协议反例，不宣布A/AMB普遍不可行，不把理想chord/free-space叫实际飞行。


### 2026-11-28多窄口研究实现索引

当前任务见guide第14节和 `artifacts/cof-m/multigap-20261128-2240/request.json`。新增 `simulation/amb.py`、`amb_render.py`、`amb_geometry_search.py` 为独立几何代理，不进入质点teacher；`experiments/cofm_multigap_train.py` 只调度既有训练；`cofm_multigap_screen.py` 固定几何任务；`cofm_multigap_evaluate.py` 记录实际新位姿RGB-D与整机代理检查；`cofm_multigap_study.py` 自动串联原始/展开对照；`cofm_hourglass_field.py`、`cofm_hourglass_amb.py` 是明示改变场与跟踪协议的独立解析诊断。老数据、基线和用户暂存区不覆盖。正在训练的启动源在training/coordinator-launched.py保留，磁盘恢复版补充缓存容量统计与部分诊断目录恢复，训练核心身份不变。

本轮独立复核补充：`amb/hourglass-protocol-independent-audit.json` 已证明“新场+允许展开+固定Arm2/4”在原proposal/FOV的A/B中都通过合成双门；不同于只在COG播种的弱诊断。它没有满足“当前真正最宽对”语义（跟踪对与widest不同帧明确统计），没有新NN学会该场。几何执行组合速率问题另做execution-bounded同条件对照；原first-pass v1有实体点超速，不报有效成功。29h全代理几何轨迹独立复查通过，s8几何搜索达到60000状态预算，不宣称物理无解。训练截至21388步（本轮新增6368）仍无corrected合格候选，实时状态优先于本文中间快照。


## 2026-11-30 当前研究交接

入口为guide第16节，最新产物根 `artifacts/cof-m/relaxed-amb-20261130-1103/`。实际实验与18:00截止协调器均已结束，最终真实进程审计无活动owner；18点后只做缓存审查与交付。原始/解除限制v1b/v10/自适应质点是独立组，禁止合并归因。完整执行代理在 `simulation/amb.py` 未变；规划变体放 `planning/relaxed_*.py`，新实验与审计放 `experiments/cofm_*`。不要把 `app/cofm` 当模型实现。

训练新增9252更新，67532→76784；选中73900未合格，旧最佳50228保留。本轮不重做teacher/训练标签，无语言、无q场、单帧RGB-D输入；五帧只训练监督。原20屋14/3/3划分、632路线19393帧不变。当前推理整扇面与可见可达标签支持不同、无validity头，是后续需要独立处理的契约问题；新增模块/标签/teacher均须新对照，不可暗改旧结果。

原始场20屋60路线1901帧；整机几何资格8路线6屋，其中主对照7、新JF路线单列。原42和v1b42均0，v10 teacher1/14、旧新NN0；不把全部失败称学习获胜。自适应质点旧新NN与无障碍感知纯目标场均6/7，不支持学习绕障收益，且规则属事后探索。A参考连续与实际全端点C1不同，换轴B存在虚拟跳变。

所有旧有效资产保护SHA和80623文件全量校验在audit中。50项针对性测试通过；全19393帧存储标签代数一致性审计通过，不代表真实几何/完整深度可见性已独立认证。缓存按内容去重保留原路径字节；只清理本轮完成的临时推理预测，指标、SHA样本和重建命令保留。早先实际磁盘块超过50GB的约束偏差必须在最终审查披露；现已约49.8GB，不能只看apparent大小宣称全程合规。只维护两MD，不Git/HF上传。

恢复只读命令 `python -m cofl.experiments.cofm_relaxed_recover`，先查真实owner；有进程不重启。无进程且已完成训练不自动续训。完整76784断点和诊断73900权重是不同文件，路径/哈希见guide。W&B主Run rxoownls、控制q1owveio均在线finished。截止后只做缓存分析，新的实验/训练需用户重新授权未来deadline。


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

用户已授权清理无用旧脚本和测试数据，但必须先核查源码引用、运行进程、数据清单、配置及复现依赖。有效20屋数据、主基线、完整恢复断点和必要对照证据保留；旧版本不能仅因文件名旧而删除。本次已清理可重建Python/pytest缓存和失败的未验证重复归档，清单见 `artifacts/cof-m/maintenance/cleanup.json`。其余旧脚本/测试数据待依赖审计后继续清理，不能宣称已全部清完。

后续协调器必须实际更新容量守卫到100,000,000,000字节，并检查allocated空间；只改文档不代表旧脚本50GB守卫已经更新。新实验仍使用新目录，不覆盖保留的模型和对照。


**本轮执行方式更新（2026-11-30）**：用户已明确允许后台执行，不再要求新开可见终端。现有协调器可继续使用，后续保存后台PID、日志、锁、恢复状态与2026-12-01 11:00 JST截止规则；不得因此重复启动原任务。此更新取代历史“长任务必须可见终端”的要求。


测试清理审查已覆盖84个文件/281个测试函数：未发现精确重复测试体。已删除仅针对退役构型teacher的 `reproduce/test_configuration_field.py`，原字节已核验归档可恢复；当前9实体、耦合、速率、质点场、坐标、容量及公平对照测试保留。其余相似测试未证明完全被替代，暂不删除。详细依赖证据和删除清单保存在本轮storage记录中。


**新执行层首轮证据**：独立v11采用实际反馈上的field-guided运动学预览，不再要求两端精确沿流线。首2条训练路线A/B共4回合均导航到达并通过原候选窄口平面，独立9实体扫掠、速率、位姿/观测审计通过。不能称神经网络收益或实飞成功；原teacher、网络、v1b/v10仍保留。较广固定7路线与未知支持/独立oracle候选地图对照已冻结待跑，本轮尚未训练。原终端试跑进程退出后已只读保存partial，并在新目录从完整反馈恢复；当前进程脱离终端运行。


本轮只读恢复入口：`python -m cofl.experiments.cofm_execution_recover`。它检查真实进程、协调器队列、独立后台任务、100GB实际容量及截止状态，不会启动/杀死/重复任务。需要保存快照时使用 `--output` 指向未存在的JSON文件；后台任务有PID时观察同一任务，PID消失后先审查已有部分结果与可支持的断点恢复。截止后仅作缓存审查。

新增几何任务阶段（11月30日21:19 JST）：20屋按固定几何规则检查45个源裁剪，12屋各得到1条新起终点任务（train9/validation1/test2），完整9实体、扫掠、速率及穿口参考复核均通过。它们不是录制数据的新训练标签；另冻结12任务同条件v11四方法×A/B执行比较。统一上限280步来自最长135次参考状态转移的两倍向上取整，不以网络表现选任务。几何参考可行不等于实际闭环成功。

观测支持诊断阶段（11月30日21:25 JST）：第一条扫描41帧逐状态/整机扫掠/请求相机位姿审计通过，并从实际RGB-D重新构建每个历史前缀，与保存的原始体素证据完全一致；先验仍单独保存。该路线local_history128的A已完成且独立整机审计通过（38次执行、扫掠净空下界3.8037cm），全组尚未完成。它使用额外认证45cm起始安全区和历史扫描，不能称为单帧视觉基线；其改善支持观测覆盖瓶颈，但不证明NN收益。

新增任务元数据审计（11月30日21:40 JST）：原12任务继承的旧录制帧、旧目标teacher缓存及“范围内”描述已移入来源记录，修正版保持起终点、初始机构、mesh及几何参考完全相同，且在执行前修正。全量训练位姿实测最大目标距离1.90066m；12任务中9条初始距离超出此范围、仅3条在范围内，必须分组，不能将长距离泛化误差混作绕障收益。另按同一几何规则筛选距离≤训练实测上限的独立任务组，不删除原OOD任务、不按网络结果挑选。训练位姿约12.34%在目标20cm内，不能声称近目标输入完全缺失。

可视化补充（11月30日21:45 JST）：当前研究的`visuals-firstcase`保存首个完整训练任务四方法A/B对照视频（A41帧、B80帧，实际RGB-D/9实体状态/未执行预览区分，终止缺观测明确留白），解码帧数核实通过。它只覆盖一个任务，不作为总体收益证据。在线W&B只读登录检查通过，但本轮尚无新Run或训练。

范围内补充筛选（11月30日21:50 JST）：9屋9条距离范围内任务通过独立完整机构参考复核（train6/validation1/test2）；其中3条与旧12任务的实际输入相同，明确复用而不重复执行。合并冻结为18条不同任务、12屋，初始距离范围内9条、距离OOD9条；每组分开报告，同条件四方法A/B排队执行。81份旧结果/输入SHA、7项本轮保护输入均未改，20屋632路线19393帧引用的80178个文件及20个房屋模型存在且非空；这是存在性/选定哈希审计，不是全体原始RGB-D逐字节重哈希或独立几何认证。

终点邻域补充审计（11月30日晚）：不改变10cm主标准，对已完成两条训练路线的实际执行前缀统计发现，NN四回合都曾进入20cm邻域且当时九实体已经穿过窄口；35cm邻域则有回合整机尚未完全穿过。该统计不是新停止/制动控制器验证，不作为实飞或总体成功率，也不据此证明优于地图teacher。它说明仅为终点17cm偏差而重训并非“能穿缝”目标的必需步骤；优先等待需绕障任务与关键方向误差证据。

近域对齐后续状态：固定24帧label小试与可复用生成器逐数组一致；独立训练/验证叠加层正在生成，测试屋排除，RGB-D不复制、原标签不改。现有76784模型在这24帧近域点方向均值约22.98°、原可见点约8.98°，只作为pilot诊断。近域采样器保持512查询预算，替换最后128个非时序锚点槽；原可见轨迹ID、positions及原查询RNG推进不变，隐藏近域点不新增时序观测。尚未启动训练或新W&B Run。
