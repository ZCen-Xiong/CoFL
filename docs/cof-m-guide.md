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

## 7. AMB 几何代理与闭环评估

**几何代理。** 两轴耦合 `e1=e3=0.30+q`、`e2=e4=0.30−q`，`q∈[−0.10, 0.10] m`；Arm2/4 外跨度 60–100 cm。碰撞覆盖中央体、4 臂、4 旋翼包络共 9 个实体及其扫掠（body 半径 9 cm、臂半径 2.5 cm、两轴旋翼半径 8.5/10 cm）。每 0.2 s 按实际状态重规划，COG ≤0.2 m/s、yaw ≤0.8 rad/s、q ≤0.125 m/s。相机固定在 body +45°（沿 Arm1）、高 20 cm。这是未经 CAD 标定的二维运动学代理，没有惯性和飞控，也不渲染机体自身遮挡。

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

**选型规则。** 只在开发组和 train+validation 上选型，先写定选择规则，再锁定预注册（含源码哈希）后才跑 test；每个研究目录记录 test 评估次数。审计依赖各运行目录里缓存的 RGB-D 帧，删除帧会让审计报 `missing cached observation`。

## 8. 研究记录索引

| 日期 | 研究目录 | 结论（整机穿口并到达，冻结 100 条） | 入口 |
| --- | --- | --- | --- |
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
- 各研究目录中逐字节相同的缓存 RGB-D 帧已改为硬链接（2026-12-04），缓存帧只读，不得原地改写。
- 临时检查脚本放在 Git 忽略的 `.cofm-scratch/`，用 `test_` 或 `cofm_` 前缀，用完删除。
- 维护记录都在 `artifacts/cof-m/maintenance/`：`cleanup.json`、`cleanup-20261201/`、`script-cleanup-20261201/`（11-30 前退役源码归档）、`cleanup-20261204.json`（帧去重）、`test-cleanup-20261204/`、`repo-cleanup-20261204.json`（未提交研究代码清理、误删目录的恢复记录）。
