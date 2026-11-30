# CoF-M 使用手册：配置、生成、训练与部署

更新日期：2026-11-25。本手册是用户操作入口；实现与硬件资料见
[仓库上下文](repository-context.md)。所有命令从仓库根目录执行，默认已激活
`cofl-navigation`，因此使用 `python`。Habitat 使用独立解释器。

**最新结果（2026-11-25）**：五帧监督正式对照、保留测试集和A/B回放已结束，见第12节末尾“最终结果”。推荐复查的五帧研究权重为 `artifacts/cof-m/window-20261125-1533/final-report/window-policy.pt`；网络部署仍是单帧RGB-D。测试方向评分优于双帧，但窄口向量RMSE和规划可行性存在混合结果，尚无真实飞行或整段穿缝成功证明。前文的“等待截止/正在训练”均为历史过程记录。

## 1. 当前任务定义与可用阶段

当前先生成**质点二维向量场 `F(x,y)=(Fx,Fy)`**，复用仓库中 CoFL-S 的测地
距离、安全代价、势函数、梯度平滑及场幅值计算。差异是：无语言、手动起终点、
低相机高度，以及可配置的墙面净空（默认 0.02m）。

不在生成质点场时按整机十字膨胀障碍，不使用 q 切片或 Fq。之后从 COG 附近
质点取流线、形成端点参考已有 A1 离线原型；真实机构耦合控制和飞行闭环尚未实现。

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
  reproduce/test_cofm_studio.py reproduce/test_configuration_field.py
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
## 12. 五帧滚动窗口监督研究（2026-11-25，新目标进行中）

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
