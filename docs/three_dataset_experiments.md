# 三数据集精简实验任务书：Hilti / Oxford Spires / M2DGR

> 交给执行实验的智能体（下称"执行者"）。
> 代码：SPHERE-LIVO 分支 `claude/affectionate-einstein-6xq4zp` 的最新提交。
> 报告写法遵守 `docs/skills/experiment-report/SKILL.md`。
> **本任务书取代之前所有尚未完成的计划**：漂移诊断的剩余复核和 FAST-LIVO2 对照、`visual_pose_only_experiments.md` 中的 81 次方案、M2DGR 任务书的阶段 B/C 全套档位，都不再执行。

---

## 0. 目的

只回答一个问题：**"视觉只修正位姿"（`visual_pose_only`）在三个数据集上是否能提升精度。**

背景：漂移诊断发现，视觉更新在 exp16 上把陀螺仪 z 轴零偏系统性地带偏，航向和高度误差约翻倍。`visual_pose_only` 让视觉更新只改位姿、不改零偏和速度（Schmidt 更新），见 `docs/visual_pose_only_experiments.md` 第 1 节。

每个数据集只跑三档：

| 档位 | 内容 |
|---|---|
| **S-LIO** | 只用 LiDAR 和 IMU（`img_en: 0`） |
| **Base** | 默认方法配置 |
| **PoseOnly** | 默认方法配置 + 消融 `visual_pose_only` |

---

## 1. 统一设置

- **一次编译**：编译最新提交，运行全部单元测试并记录输出原文。三个数据集的所有运行都用这一个二进制。
- **方法参数**：一律用 `config/sphere_method.yaml`，不按数据集修改。
- **图像原始分辨率**：所有相机 `scale: 1.0`。
- **局部地图**：所有数据集 `local_map/map_sliding_en: true`、`half_map_size_m: 30`（以米为单位，与 Hilti 一致）。
- **种子**：每档 2 个相位（0、1），由公共外部节点选组。S-LIO 是确定性的，跑 1 次。
- 不开 RViz；一次只跑一个实验，期间不做其他占用 CPU 的工作；每次运行新目录，保存完整配置、二进制 SHA256、提交号、轨迹、timing CSV、`mat_pre.txt`/`mat_out.txt`、日志、指标。
- **回放速率**：每个数据集选一个能让 Base 跑满覆盖检查的速率（Hilti 0.5×；Oxford 和 M2DGR 原始分辨率计算量大，先用 0.5× 试，跟不上就降到 0.2×）。同一数据集内三档必须用相同速率。

---

## 2. 各数据集

### 2.1 Hilti 2022（20 次）

- 序列：exp09、exp10、exp15、exp16（四条难序列；简单序列上几种配置历来相差不到 1 mm，不再跑）。
- 配置：现有 Hilti 传感器配置，三台相机改 `scale: 1.0`（720×540）。
- 次数：每条序列 S-LIO 1 + Base 2 + PoseOnly 2 = 5，共 20。

### 2.2 Oxford Spires（每条序列 5 次）

- 序列：本地已有的序列（至少 `observatory-quarter-01`）。**最多用 2 条**。
- 配置：`config/sphere_oxford.yaml`（通过 `launch/mapping_sphere_oxford.launch` 加载，会自动叠加 `sphere_method.yaml`），修改两处：
  - 三台相机 `scale: 0.5` 改为 `1.0`（1440×1080）；
  - 加 `local_map/half_map_size_m: 30`。原配置 `half_map_size: 30` 是体素个数，Oxford 体素 0.8 m，相当于只保留 ±24 m。
- 取帧：配置里 `frame_stride: 2`，相位 0、1 由外部节点或 `multi_fisheye/frame_phase` 选择，两档一致即可。
- 评测：`scripts/evaluate_oxford_tum.py`（已包含 Oxford 的机体坐标系转换，SE(3) 对齐、不拟合尺度）。
- 次数：每条序列 S-LIO 1 + Base 2 + PoseOnly 2 = 5。

### 2.3 M2DGR（15 次，先做准备）

> **已扩展**：M2DGR 正式运行改按 `docs/m2dgr_omni_figures.md` 第 3 节执行（加 W95、Omni、O-LIO 三档，共 30 次，并出对比图）。准备工作和下面的配置不变。

序列：`hall_02`、`gate_03`、`walk_01`（`E:\FastLIVO2_GS\data\M2DGR\`，原始 bag）。相机只用 `/camera/left`、`/camera/third`、`/camera/fourth`、`/camera/fifth`。

**准备（不跑完整实验）**——补完阶段 A 遗留项：
1. 确定 `third`、`fourth`、`fifth` 对应的标定名，并给出 4 台相机的 LiDAR 投影叠加图，确认对齐（方法见 `docs/m2dgr_experiments.md` 第 1.3 节和 A3）；
2. 用 `sync_tolerance: 0.045`、`time_compensation: true`，在 hall_02 前 30 s 统计配对率和每台相机的时间偏移（timing CSV 的 `camera_time_offsets_ms` 列）。

**配置**：
- LiDAR：`lidar_type: 2`、`scan_line: 32`、`timestamp_unit: 0`（负时间由代码自动处理）；
- IMU：`/handsfree/imu`，`extrinsic_T: [0.27255, -0.00053, 0.17954]`，`extrinsic_R` 为单位阵；
- LiDAR/IMU 其他参数：**直接沿用 Hilti 的值，不做调参**；
- 相机：`WideFisheyeCamera`，`max_incidence_deg: 85`（如果某台是 backleft，那一台用 75），`scale: 1.0`（1280×1024），`compressed_images: true`，`frame_stride: 2`，`sync_tolerance: 0.045`，`time_compensation: true`。

**次数**：每条序列 S-LIO 1 + Base 2 + PoseOnly 2 = 5，共 15。hall_02 的 S-LIO 同时用来验证 LiDAR 负时间修正（日志出现一次 "Velodyne point times are negative"）。

**M2DGR 配置提交到仓库 `config/m2dgr/`，Oxford 修改后的配置提交为 `config/sphere_oxford_full.yaml`。**

---

## 3. 执行顺序

1. 编译、单元测试；
2. Hilti 20 次 → **交中间报告**（只含 Hilti）；
3. Oxford（≤ 10 次）；
4. M2DGR 准备 → 15 次；
5. 交最终报告。

总计约 45 次运行。

---

## 4. 判定规则（每档只有 2 个相位，按数据集汇总）

- 每条序列、每个相位算一个配对差：PoseOnly − Base。一个数据集的所有配对差放在一起（Hilti 8 个，M2DGR 6 个，Oxford 2–4 个）。
- **更好 / 更差**：至少 75% 的配对差方向一致，且配对差均值的绝对值大于它的标准误（标准差 / √配对数）。
- 否则写**相当**。配对数少于 4 时只描述，不下结论。
- 同样方法比较 Base − S-LIO 和 PoseOnly − S-LIO（视觉贡献）。

---

## 5. 汇报内容

最终报告"结论"一节必须回答：
1. 每个数据集上，PoseOnly 相对 Base 是更好、更差还是相当；
2. 每个数据集上，Base 和 PoseOnly 的视觉贡献（相对 S-LIO）是正是负；
3. 原始分辨率下每帧视觉耗时 P50/P95 和内存峰值是否可以接受。

主表：每个数据集一张，列出每条序列的 S-LIO、Base（两个相位的值及均值）、PoseOnly（同上）。有稠密真值的序列（Hilti exp16、Oxford）报 ATE 和 1 s RPE，其余报位置 RMSE。

机制只做最少的部分：
- Hilti exp16 和 Oxford：前 20 s 对齐后的误差分解（水平、高度、航向、横滚、俯仰），三档对比；
- 所有序列：末尾 20 s 的陀螺仪 z 和加速度计 z 零偏，Base − S-LIO 与 PoseOnly − S-LIO 的差。

---

## 6. 什么情况下停下来汇报

- PoseOnly 试跑时，VIO 行前后零偏或速度发生变化（开关没生效）；
- 任一档覆盖检查不通过、发散，或降到 0.2× 回放仍然跟不上；
- M2DGR 准备阶段外参投影明显对不上，或 S-LIO 明显发散。

停下时给出现象、日志和你的判断，不要自行修改代码、标定或方法参数。

---

## 7. 暂不做的（等本轮结论出来再定）

Omni-LIVO 对比、FAST-LIVO2 对照、针孔雅可比在 M2DGR 上的消融、M2DGR 的 W95 / 关闭时间补偿 / E 档、多视角外观、简单序列的复测、新旧版本的一致性检查。
