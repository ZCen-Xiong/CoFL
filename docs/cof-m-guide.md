# CoF-M 使用手册：场景、数据、训练与闭环评估

本手册只写当前用法和各研究的结论入口。协作约定见 [AGENTS.md](../AGENTS.md)；逐轮研究的经过和仓库沿革见 [仓库上下文](repository-context.md)；2026-12-04 精简前的手册原文（含全部旧章节和旧命令）保存在 [cof-m-history.md](cof-m-history.md)。所有命令都在仓库根目录、已激活的 `cofl-navigation` 环境中用 `python` 运行；Habitat 渲染使用独立解释器 `.habitat/cofm/bin/python`。

## 1. 当前状态（2026-12-04）

| 项目 | 位置 / 数值 |
| --- | --- |
| 冻结权重 | `artifacts/cof-m/endpoint-100-20261201/policy-selected-continuation.pt`（第 123,370 步，按验证选中；完整断点在同目录 `train/`） |
| 训练数据 | `artifacts/cof-m/multiscene-20261124/frozen-dataset/`：20 栋 MP3D 房屋（train/validation/test = 14/3/3）、632 条路线、19,393 帧 |
| 冻结评估队列 | `artifacts/cof-m/endpoint-100-20261201/frozen-cohort/cases.json`：100 条路线、14 栋房屋、37 个去重门洞，train/validation/test = 65/8/27 |
| 开发组 | `artifacts/cof-m/wide-guidance-20261202/development.json`：18 条（train 10、validation 8） |
| 当前最好闭环结果 | 弦线流场＋连通走廊 `cflow_dp_m10`：整机穿口并到达 25/100，test 5/27（门槛 ≥60/100、test ≥14/27 未达到） |

各研究都冻结权重和数据，旧结果保留。主指标是整机穿口和安全到达（success_cog：COG 在声明开口内穿过并到达目标 10 cm 内），同时报告实际分母、房屋划分、去重门洞、执行前安全否决和已执行动作的扫掠审计。

## 2. 场景导入与配置

示例 MP3D 房屋 `17DRP5sb8fy` 的源资产在 `artifacts/cof-m/mp3d-example-assets/`。完整 MP3D 需自行取得数据许可；导入命令不下载资产。按零半径质点 navmesh 导入（输出目录必须为新目录）：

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
| `--height` | 相机光学中心相对楼面高度，同时用于 navmesh 净高条件 |
| `--resolution` | 占据栅格间距（示例 1 cm，CLI 默认 2.5 cm） |
| `--floor-tolerance` | 地面扫描高度容差，默认 ±0.1 m |
| `--crop-habitat XMIN XMAX ZMIN ZMAX` | 可选房间范围（Habitat 水平 X/Z） |

输出 `free.npy`、`raster.json`、`scene.json`、`studio.yaml`、`import.log`。`scene.json` 是导入结果，不是输入配置；改高度、分辨率或裁剪都要重新导入。navmesh 半径必须为 0，旧的非零侵蚀场景会被质点 teacher 拒绝，避免重复计入净空。

现成的示例导入是 `artifacts/cof-m/matterport-point-020/`（1 cm 栅格、相机 0.2 m；2026-12-04 按上面命令重建）。在 `studio.yaml` 顶层设置质点参数：

```yaml
device: cpu
cofm_point_clearance_m: 0.02   # 质点硬净空
cofm_field_resolution_m: 0.025 # 质点规划与场网格
cofm_safety_band_m: 0.02       # CoFL-S 软安全代价带宽
cofm_safety_cost_weight: 5.0   # 软代价权重
scenes:
  mp3d-floor:
    path: scene.json
    label: Matterport point field / camera 0.2m / clearance 2cm
    domain_id: cofm
```

硬净空与软代价分开：增大软代价带只会偏好离墙远的路线，不改变可行域。2 cm 是配置阈值，栅格量化仍有毫米到厘米级误差，不能把箭头显示间距当成额外净空。

坐标约定：规划为 x 前、y 左、z 上；Habitat 为 Y 上、相机默认看 −Z，`Xh = -(y + origin_y)`、`Yh = floor_y + camera_height`、`Zh = -(x + origin_x)`。RGB-D 为 320×240、HFOV 90°、0.05–15 m，深度是米制光轴 Z。

## 3. Studio 网页与手动任务

```bash
python -m cofl app --config artifacts/cof-m/matterport-point-020/studio.yaml --no-browser --port 8788
```

打开 <http://127.0.0.1:8788> → **cof-m Playground**，先用"地图选起点/终点"点选，再生成 teacher。网页只检查质点净空；路径滑条显示 Dijkstra 质点参考路径。前端源码改动后加 `--build`。端口占用时先在原终端 Ctrl+C 或点 **Shut down Studio**，再用 `ss -ltnp 'sport = :8788'` 确认占用进程。

界面导出的 `task.json` 或手写列表都可作为采集任务（坐标需在所选场景中有效）。示例场景的 `tasks.json` 就是下面这一条：

```json
[{"scene_id": "mp3d-floor", "start": [3.7, 5.6], "goal": [6.0, 0.1]}]
```

单场景按窄段采集 RGB-D 与局部标签：

```bash
python -m cofl.experiments.matterport_routes \
  --config artifacts/cof-m/matterport-point-020/studio.yaml \
  --tasks artifacts/cof-m/matterport-point-020/tasks.json \
  --max-width 1.1 --min-length 0.3 --max-frames 200 \
  --camera-heading path --output artifacts/cof-m/point-rgbd-new
```

默认只采双侧宽度 ≤1.1 m、连续长度 ≥0.3 m 的窄段及前后 0.5 m。输出格式 `cofm_point_rgbd_routes_v2`：`teachers/<id>/teacher.npz`（二维场 `[Ny,Nx,2]`，无 q 轴）、`path.npy`、每帧 `rgb.png`/`depth.npy`/`valid.npy`/`field.npz`（`query`、`field`、`terminal`、`world_xy`、`world_index`）。每个任务只求一次世界系 teacher，各帧把向量和目标转到相机坐标；深度可见性只裁剪监督，不改变世界几何。非终点幅值是剩余几何距离 / 5 m，不可达与 terminal 分开。

## 4. 质点 teacher 与网络

```text
零半径 navmesh / 地面占据 + 用户终点
 → 质点净空与 CoFL-S 安全代价 → 目标根 Dijkstra（代价距离与同树几何距离）
 → 势函数、梯度与平滑 → 二维向量场 F(x,y)（PointTeacher）
```

复用仓库中 CoFL-S 的数值函数，在固定高度的 XOY 平面规划；机构构型、两轴耦合和整机扫掠属于执行层，不进入质点场。网络为 DFormer-Tiny RGB-D 编码＋CoFL-S 查询解码器，输入单帧 RGB-D、数值目标和查询点，输出 `[B,N,2]`，无语言、无 q。checkpoint 格式 `cofm_point_rgbd_v2`。`cofl train` 只支持原版 CoFL/CoFL-S，CoF-M 使用下面的独立入口。

基础回归测试：

```bash
python -m pytest -q reproduce/test_point_field.py reproduce/test_cofm_studio.py reproduce/test_matterport_routes.py
```

## 5. 多房屋数据集

- 实际数据在 `artifacts/cof-m/multiscene-20261124/dataset/`，源资产在同根 `assets/`。`frozen-dataset/dataset.json` 是训练实际使用的固定清单，只引用实际文件，不能单独拷走当数据。
- 20 栋房屋按房屋编号固定划分 14/3/3，测试房屋由训练加载器排除。84.65% 的路线属于 65–85 cm 档；632 条路线含同一候选位置的多个起终点，不等于 632 个独立窄口。
- 采集口径：局部占据 1 cm、质点场 2.5 cm、净空 2 cm，相机在各房屋楼面上方 20 cm；宽度用路径法向 ±45° 的成对深度射线实测，有效最小宽度不低于 65 cm；连续窗口含至少 25 cm 接近和 25 cm 离开；帧间隔 0.2 s。
- 完成审计在同根 `completion-audit.json`；早期的数据集审计与位姿变化审计文件已在 2026-12-01 清理中删除，其结论记录在 [cof-m-history.md](cof-m-history.md) 第 11 节。房屋筛选计划在 [configs/experiments/cofm_multiscene_plan.json](../configs/experiments/cofm_multiscene_plan.json)。
- 采集入口为 `python -m cofl.experiments.cofm_multiscene_collect --root <新目录>`（`--routes-per-house`、`--pilot`、`--deadline`）。冻结研究不重新生成数据。

## 6. 训练

五帧滚动窗口训练：用实际共同可见的世界点，约束 0.2/0.4/0.8 s 对齐后的预测，同时保留 teacher 拟合、方向、幅值与覆盖率项。部署网络仍是单帧，没有历史输入。训练只在有证据和明确授权时进行，使用在线 W&B（项目 `CoF-M`；首次在可见终端运行 `python -c "import wandb; wandb.login()"`），固定验证选模，保存验证选中权重和最后完整断点。

当前权重由 [run-training.sh](../artifacts/cof-m/endpoint-100-20261201/run-training.sh) 训练，通用形式（新输出目录、未来的带时区截止）：

```bash
WANDB_MODE=online python -m cofl.experiments.cofm_window_train \
  --dataset artifacts/cof-m/multiscene-20261124/frozen-dataset \
  --initial <初始权重.pt> --output <新目录> \
  --window-length 5 --frame-batch 10 --queries 512 --seed 17 \
  --lr 1e-5 --temporal-weight 20 --checkpoint-seconds 90 \
  --steps <总步数> --max-seconds <秒> --deadline <ISO-8601 含时区>
```

中断后对同一输出目录加 `--resume`；从别处断点接续用 `--resume-from <resume.pt>`。选模评估见同目录 [run-evaluation.sh](../artifacts/cof-m/endpoint-100-20261201/run-evaluation.sh)（`cofm_near_query_evaluate`，验证屋）。

帧级拐弯训练（2026-12-08，[turnlearn 报告](../artifacts/cof-m/turnlearn-20261208/report.md)）：`cofm_turn_train` 每步 16 帧 × 512 查询，最多一半取拐弯标签，参数分三组各自学习率，可选 `--ema-decay`、`--lr-schedule cosine`、`--mirror`；`--model bev` 使用 `CofMBEVPolicy`（`src/cofl/models/cofm_bev.py`，checkpoint 格式 `cofm_point_rgbd_bev_v1`，`CofMPolicy.load` 自动分派，现有评估器不用改）。BEV 分支按相机比支撑面高 0.25 m 构造几何；0.8 m 队列以 0.6 m 虚拟支撑面为基准，相对几何一致，但最终权重在 0.8 m 迁移上变差（原因未验证）。

```bash
INITIAL=<初始权重.pt> DEADLINE=<ISO-8601 含时区> bash artifacts/cof-m/turnlearn-20261208/run-train.sh <名字> bev \
  --lr-new 1e-3 --lr-base 1e-4 --lr-backbone 1e-5 --lr-schedule cosine --ema-decay 0.999 --mirror 0.5
```

## 7. AMB 几何代理与闭环评估

**几何代理。** 两轴耦合 `e1=e3=0.30+q`、`e2=e4=0.30−q`，`q∈[−0.10, 0.10] m`；Arm2/4 外跨度 60–100 cm。碰撞覆盖中央体、4 臂、4 旋翼包络共 9 个实体及其扫掠（body 半径 9 cm、臂半径 2.5 cm、两轴旋翼半径 8.5/10 cm）。每 0.2 s 按实际状态重规划，COG ≤0.2 m/s、yaw ≤0.8 rad/s、q ≤0.125 m/s。相机固定在 body +45°（沿 Arm1），默认高 20 cm；评估器、实测地图、known-free、`mask_query` 地面投影和审计都从场景 `scene.json` 的 `config.camera_height` 与 `teacher_free_source.band_relative_floor_m` 读取相机高度和机体高度带（未声明时为 0.20 m 与 15–25 cm，2026-12-06 起，见 [height-20261206](../artifacts/cof-m/height-20261206/report.md)）。查询支持平面按方法名由 `support_plane_for` 决定：默认投到地面；`_vplane`（用户 2026-12-06 确认）投到相机下方 0.25 m 的虚拟平面，相机 0.25 m 时与地面投影相同，相机 0.85 m 时在 0.60 m（见 [clutter-20261206](../artifacts/cof-m/clutter-20261206/report.md)）。这是未经 CAD 标定的二维运动学代理，没有惯性和飞控，也不渲染机体自身遮挡。

**执行器。** 统一入口 `cofl.experiments.cofm_wide_guidance_evaluate`，`--methods` 选择规划方法（各研究新增的方法见其 README），`--shard K/N` 并行（同时启动多个分片时相隔几秒，避免 `protocol.json` 竞争），`--resume` 续跑。每拍按实际 COG、yaw、q 和新位姿的 RGB-D 重新规划，执行前用参考扫描面做一次真值否决，不用真值重选。

```bash
python -m cofl.experiments.cofm_wide_guidance_evaluate \
  --cases artifacts/cof-m/endpoint-100-20261201/frozen-cohort/cases.json \
  --checkpoint artifacts/cof-m/endpoint-100-20261201/policy-selected-continuation.pt \
  --methods cflow_dp_m10 --split train validation \
  --output <新目录> --deadline <ISO-8601 含时区>
```

**独立审计。** 复算每个已执行子步的 9 实体扫掠、位姿与观测一致性，并生成成功/失败视频：

```bash
python -m cofl.experiments.cofm_transverse_report --root <运行目录> \
  --cases artifacts/cof-m/endpoint-100-20261201/frozen-cohort/cases.json --no-baseline
```

**闭环用词（2026-12-05 统一）。** 一条路线的闭环是：起步，然后若干拍。每拍依次是 选点 → 参考 → 短段 → 检查 → 执行。下表右列是以前混用过的叫法，今后统一使用左列。

| 用词 | 含义 | 曾用叫法 |
|---|---|---|
| 拍 | 0.2 s 的重规划与执行周期，每拍都用本拍 RGB-D 完整重做选点 | 周期、period |
| 子步 | 拍内 0.04 s 的执行单元，一拍 5 个，每个都做扫掠审计 | substep |
| 外跨度 W | Arm2/4 两旋翼外缘的间距，60–100 cm | 宽度、span |
| 目标连线 | 本拍 COG 到用户数值目标的连线 | 目标轴、goal axis |
| 垂线 | 与目标连线垂直的直线；从 COG 向前每 1 cm 一条 | 截面、站位、station |
| 点对 | 同一垂线上相距 W 的两点，即左右端点的候选位置。**合格**：两点及其连线上的每一点都有支持 | 弦、chord、截面 |
| 支持 | 查询点在本拍或历史帧中被 `mask_query` 判为可见（地面投影） | 有流、flow support |
| 起点点对 | 第一条有合格点对的垂线上选中的点对 | 首截面、首行、seed |
| 走廊 | 从起点点对向前，每条垂线都有合格点对、相邻点对中点横移 ≤ 2 cm 的连续链 | 连通走廊、corridor |
| 孪生目标 | 目标处、垂直于目标连线的 ± W/2 两点，是左右端点各自的终点 | twin goals |
| 流线积分 | 走廊没到目标时，从走廊末端附近起，左右端点分别在冻结网络场中等弧长积分，得到两条流线 | L/R 曲线、streamline |
| 双端点参考 | 走廊或流线积分给出的左右端点路径（按弧长配对） | 参考、reference |
| 跟踪点 | 双端点参考的中线上，前方"前视距离"处的点 | pursuit point、lookahead |
| 短段 | 本拍要执行的动作（COG 位移、yaw、q），由跟踪点逆解得到；COG 位移长度称步长（= 当前速度 × 0.2 s） | 候选、stride |
| 实测地图 | 只由相机 RGB-D 建的地图：15–25 cm 带内的障碍，加上 known-free（确认是空的）区域 | measured map |
| 实测检查 | 短段的扫掠对实测地图的余量 ≥ 实测余量，且机体都落在 known-free 内。可部署 | measured check |
| 安全否决 | 执行前用仿真真值检查短段，有接触就安全停车。只是仿真里的安全网，不可部署 | 真值否决、truth veto |
| 穿口（success_cog） | COG 在声明门洞内穿过门洞平面，并到达目标 10 cm 内 | — |

实验层面的叫法：`B4`、`B9a` 等是夜间任务中按尝试顺序给实现选择的编号；`lockN` 是在看 test 之前固定的配置快照，每个跑一次 100 条 final；方法名中的 `look20` 表示前视距离 0.20 m，`m20` 表示实测余量 2.0 cm。各规则的白话说明见 `artifacts/cof-m/simplify-20261205/README.md`。

**选型规则。** 只在开发组和 train+validation 上选型，先写定选择规则，再锁定预注册（含源码哈希）后才跑 test；每个研究目录记录 test 评估次数。审计依赖各运行目录里缓存的 RGB-D 帧，删除帧会让审计报 `missing cached observation`。

## 8. 研究记录索引

| 日期 | 研究目录 | 结论（整机穿口并到达，冻结 100 条） | 入口 |
| --- | --- | --- | --- |
| 12-11 | `layered-20261211` | 弦线规则（12-09 R0–R5＋12-10 K/P＋历史帧支持）上的规划分层 L：P 与平移只在规划里重选，机体只纯跟踪。当前最好 G8H-0＝L＋只用 P 判据 1＋重选未完成时跟踪第 0 层＋q = 0 起步：train+validation 规则 AE 97 条安全到达 teacher 57、12080417 54（G5H 起点规则 A 49 / 48）；三种保持跨度规则均变差、已取消；未用 test | [report](../artifacts/cof-m/layered-20261211/report.md) |
| 12-08 | `turnlearn-20261208` | 网络内部加俯视几何分支（`CofMBEVPolicy`，同一帧深度确定性抬升到俯视网格，接口仍是单帧 RGB-D＋数值目标＋查询点）＋新训练器 `cofm_turn_train`：验证房屋拐弯塌缩 0.415 / 0.348（热启动 0.999 / 1.0），按写定判据学会拐弯；原结构同训练器不行。纯流场 dev：门洞安全到达 11/73 对热启动 5/73（+6/−0，均在训练房屋），clutter 12/40 对 10/40，0.8 m 迁移 12/40 对 19/40 变差；未用 test | [report](../artifacts/cof-m/turnlearn-20261208/report.md) |
| 12-07 | `flowturn-20261207` | 纯流场跟随（无整机检查，`cofm_pureflow_evaluate`）：dev 上 teacher 门洞 1/73、clutter 8/40，不是整机上界（前旋翼与圆盘不受两点场约束）；7 个训练变体均未学会拐弯（验证塌缩 0.82–1.0），可学性 75–79%、容量足够；C4 预注册 test（第 16–19 次）0.2 m 25/75 对 23/75，0.8 m 39/75 对 31/75（集中于一屋）；换种子（C4s2）dev 闭环收益未复现，续训（C4L）离线更好、闭环更差，两端点流向分歧随拐弯增加 | [report](../artifacts/cof-m/flowturn-20261207/report.md) |
| 12-04 | `chord-flow-20261204` | L/R 双场、开放回看、弦线连续流场、连通走廊＋1 cm 余量：25/100，test 5/27；双终端目标无增益；teacher 同规则 28/100 | [README](../artifacts/cof-m/chord-flow-20261204/README.md) |
| 12-04 | `contiguous-section-20261204` | 0 接触授权；端点起点 `hist8_c0_align` 11/100，test 2/27；连续截面 4/100 | [README](../artifacts/cof-m/contiguous-section-20261204/README.md) |
| 12-03 | `dual-endpoint-20261203` | 首截面双端点＋持宽：穿口 2/100、到达 0；瓶颈在感知覆盖 | [report](../artifacts/cof-m/dual-endpoint-20261203/report.json) |
| 12-03 | `twin-goal-20261203` | 双目标＋端点起点 twin_history_pre_8：6/100，test 0/27 | [仓库上下文](repository-context.md) |
| 12-02 | `transverse-20261202` | 首合格垂线＋CoFL-S 积分 0/100；持宽等四组各 2/100（AGENTS.md 证据入口） | [consolidated-report](../artifacts/cof-m/transverse-20261202/consolidated-report.json) |
| 12-02 | `section-bridge-20261202`、`section-bridge-span-cap-20261202` | 80 cm 前方截面长连接，复盘跨度 70→96 cm；限宽更早停车 | [report](../artifacts/cof-m/section-bridge-20261202/report.json) |
| 12-02 | `wide-guidance-20261202` | 60–100 cm 宽搜索：网络穿口 3、test 0/27；含开发组清单 | [report](../artifacts/cof-m/wide-guidance-20261202/report.json) |
| 12-02 | `forward-scheme1-20261202` | 前方可见参考：三组均无完整穿缝 | [report](../artifacts/cof-m/forward-scheme1-20261202/report.json) |
| 12-02 | `teacher-arm24-20261202` | 固定 Arm2/4：原 teacher 0/100，静态双平衡线场 2/100 | [report](../artifacts/cof-m/teacher-arm24-20261202/report.json) |
| 12-01 | `endpoint-100-20261201` | 冻结队列与当前权重的来源；teacher 5/100，网络 0/100 | [report](../artifacts/cof-m/endpoint-100-20261201/report.json) |
| 12-01 | `actual-endpoint-closed-loop` | 实际端点积分执行器；35 条中 teacher 2、网络 0 | [report](../artifacts/cof-m/actual-endpoint-closed-loop/report.json) |
| 11-30 | `execution-research-20261130-2002`、`relaxed-amb-20261130-1103` | 执行链路 v11–v18、近域短训（未采用）；扫描地图＋teacher 31/36 到达，单帧方法 0/36 | [execution-latest.json](../artifacts/cof-m/execution-latest.json) |
| 11-29 | `map-research-20261129-2000` | 20 屋原始场与 RGB-D 建图对照 | [仓库上下文](repository-context.md) |
| 11-28 | `multigap-20261128-2240` | 多窄口续训，无合格新权重 | [仓库上下文](repository-context.md) |
| 11-24 | `multiscene-20261124` | 20 屋数据集与五帧窗口训练基线 | 第 5 节 |

11-30 执行研究的复现入口 `cofm_execution_reproduce` / `cofm_execution_recover` 及其依赖已于 2026-12-04 从工作树删除；原文件完整保存在 `artifacts/cof-m/execution-research-20261130-2002/source-at-cutoff.tar.gz`，需要时先解包。

## 9. 存储与维护

- 项目上限 100 GB（2026-11-30 起），按文件系统实际分配空间计，硬链接按 inode 去重，同时报告内容大小。检查：`python -m cofl.experiments.cofm_storage`。新协调器启动前须调用共享守卫 `require_headroom`。
- 项目专属存储：`artifacts/cof-m/`（资产、数据、模型、断点、结果、视频、维护记录）、`.habitat/`、`.venv/`、`reproduce/`。`~/.cache/uv`、`~/.nv/ComputeCache` 等是跨项目共享目录，计入但不能整批删除。
- 数据与权重不提交 Git、不上传。新实验用新目录，不覆盖保留的模型和对照。清理前核对源码引用、运行进程、数据清单和复现依赖；保留有效 20 屋数据、基线、完整断点和对照证据。
- 权重登记（2026-12-08 起）：需要以后找回或复现的权重，每份在 `artifacts/cof-m/weights/<名称>/` 建目录，放以下内容：
  - 权重硬链接、`SHA256SUMS`；
  - 祖先权重 `lineage/`；
  - 源码快照 `source/`（基准提交 + 未提交改动的补丁和归档）；
  - `README.md`（来源、各场景性能、弱点、复现命令）；
  - `metrics.json`；
  - 配图 `figures/`。
  - 总表和标准见 [`weights/INDEX.md`](../artifacts/cof-m/weights/INDEX.md)。
  - 清理研究目录时，登记目录里的硬链接不受影响。
- 各研究目录中逐字节相同的缓存 RGB-D 帧已改为硬链接（2026-12-04），缓存帧只读，不得原地改写。
- 临时检查脚本放在 Git 忽略的 `.cofm-scratch/`，用 `test_` 或 `cofm_` 前缀，用完删除。
- 维护记录都在 `artifacts/cof-m/maintenance/`：`cleanup.json`、`cleanup-20261201/`、`script-cleanup-20261201/`（11-30 前退役源码归档）、`cleanup-20261204.json`（帧去重）、`test-cleanup-20261204/`、`repo-cleanup-20261204.json`（未提交研究代码清理、误删目录的恢复记录）。
