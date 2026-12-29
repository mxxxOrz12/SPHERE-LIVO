# SPHERE-LIVO 在 M2DGR 上的实验任务书

> 交给执行实验的智能体（下称"执行者"）。
> 代码：SPHERE-LIVO 分支 `claude/affectionate-einstein-6xq4zp` 上包含本文件的提交。合并版本已作为新基线，不再要求与旧版本逐字节一致。
> 报告写法遵守 `docs/skills/experiment-report/SKILL.md`。

---

## 0. 目的

M2DGR 的环视鱼眼标称 190°，画面四角的入射角超过 90°。本任务回答三个问题：

1. **能否跑通**：SPHERE-LIVO 在一个新的地面机器人平台（4 台环视鱼眼 + VLP-32C + 消费级 IMU）上是否稳定。
2. **大视场有没有用**：把视场限制在 180° 以内（`max_incidence_deg: 85`）和用满视场（`95`）相比，精度和可用补丁数有什么差别。这是 SPHERE 相对 Omni-LIVO 的核心卖点：基于图像平面变换的方法用不了超过 180° 的部分。
3. **和 Omni-LIVO 比**：同样的相机、LiDAR 和 IMU 设置下的精度。

---

## 1. 数据集要点

来源：<https://github.com/SJTU-VISYS/M2DGR>（README 和 `calib/calibration_results.txt`）。

| 项目 | 内容 |
|---|---|
| 环视鱼眼 | 6 台 FLIR CM3-U3-13Y3C-CS，彩色，1280×1024，15 Hz，标称 190° |
| 朝天鱼眼 | `/camera/head`：**不使用**（外参标注 "to be changed"，按矩阵算出来朝下，与"朝天"矛盾；畸变多项式只单调到约 90°） |
| 图像话题 | `/camera/left`、`/right`、`/third`、`/fourth`、`/fifth`、`/sixth` 下的 `/image_raw/compressed`（JPEG） |
| 相机模型 | 每台 4 个畸变系数，用 OpenCV（Kannala-Brandt）标定，与 SPHERE 的 k1–k4 相同 |
| LiDAR | Velodyne VLP-32C，10 Hz，`/velodyne_points`；每个点有 `time` 字段（LIO-SAM 配置按秒读取） |
| IMU | Handsfree A9，150 Hz，`/handsfree/imu`（M2DGR 官方 LIO-SAM 配置用的就是它） |
| 真值 | 仓库 `GT/` 下的 TUM 文件。room 系列：Vicon 动捕；hall、door、lift：Leica 激光跟踪仪；gate、street、walk、circle：RTK/INS |

### 1.1 按标定参数算出的视场（1280×1024，未缩放）

| 相机（标定名） | 水平 FOV | 垂直 FOV | 画面四角最大入射角 | 畸变多项式单调到 |
|---|---:|---:|---:|---:|
| left | 162° | 119° | 100° | > 170° |
| right | 161° | 119° | 97° | > 170° |
| midleft | 162° | 119° | 101° | > 170° |
| midright | 162° | 120° | 99° | > 170° |
| backright | 166° | 118° | — | > 170° |
| backleft | — | — | — | **约 77°** |

### 1.2 使用的相机：4 台

**只使用这 4 个话题：`/camera/left`、`/camera/third`、`/camera/fourth`、`/camera/fifth`**（均为 `/image_raw/compressed`），两方法相同。

`left` 对应标定名 left（朝前）。`third`、`fourth`、`fifth` 各对应哪个标定名，官方没有说明，由阶段 A3 确定。

**backleft 的特殊情况**：它的多项式在约 77° 之后折回。如果 A3 发现这 4 个话题中有一个对应 backleft：
- SPHERE 中该相机在 W85、W95 两档都设 `max_incidence_deg: 75`（`WideFisheyeCamera` 设得更大会在启动时被拒绝），其余相机按档位设置；
- Omni 用的 vikit 等距模型不做这项检查，77°–90° 之间会悄悄投影错。照常运行，但在报告中注明这台相机的风险。
- 在阶段 A 报告中明确写出这一点。

### 1.3 外参换算（按"标定矩阵为相机 → LiDAR"理解）

标定文件里每台相机给的是 4×4 矩阵 `[R | t]`。按"把相机坐标系下的点变换到 LiDAR 坐标系"理解，六台相机的光轴方向是：left、right 朝前（+X），midleft 朝左（+Y），midright 朝右（−Y），backleft、backright 朝后（−X），各相机位于 LiDAR 下方约 17 cm。这个布局合理，所以采用这种理解。

SPHERE 和 Omni 配置里的 `Rcl`、`Pcl` 是 **LiDAR → 相机**，需要求逆：`Rcl = Rᵀ`，`Pcl = −Rᵀ·t`。按此算出全部 6 台（行优先），A3 确定对应关系后从中取 4 台：

| 相机 | Rcl | Pcl / m |
|---|---|---|
| left | `[0,-1,0, 0,0,-1, 1,0,0]` | `[0.16123, -0.16711, -0.24221]` |
| right | `[0,-1,0, 0,0,-1, 1,0,0]` | `[-0.16025, -0.16724, -0.24201]` |
| midleft | `[1,0,0, 0,0,-1, 0,1,0]` | `[-0.00109, -0.16718, -0.16004]` |
| midright | `[-1,0,0, 0,0,-1, 0,-1,0]` | `[0.00021, -0.16674, -0.16013]` |
| backleft | `[0,1,0, 0,0,-1, -1,0,0]` | `[-0.16031, -0.16715, -0.24175]` |
| backright | `[0,1,0, 0,0,-1, -1,0,0]` | `[0.16037, -0.16689, -0.24313]` |

注意：这些旋转矩阵是整数（0、±1），更像设计值而不是标定值。**必须用第 3 节的投影检查确认对得上**。

IMU 外参：标定文件中 Handsfree IMU 为 `[I | (-0.27255, 0.00053, -0.17954)]`。FAST-LIVO2 的 `extrin_calib/extrinsic_T` 是 LiDAR 原点在 IMU 坐标系下的位置，即 **`extrinsic_T: [0.27255, -0.00053, 0.17954]`、`extrinsic_R` 为单位阵**；这与 M2DGR 官方 LIO-SAM 配置的 `extrinsicTrans` 数值一致。

---

## 2. 约束

1. 遵守此前任务书的通用约束：统一 0.5× 回放；不开 RViz；一次只跑一个实验；每次运行新目录；保存合成后的完整配置、二进制 SHA256、提交号、轨迹、timing CSV、日志、指标。
2. **不修改标定和真值**。外参或时间字段如有问题，汇报后由我决定，不要自行改代码。
3. 方法参数使用 `config/sphere_method.yaml`，**不针对 M2DGR 修改**。
4. LiDAR 和 IMU 参数两方法完全相同，只在第 4 节规定的范围内选择一次，然后冻结。
5. 所有 M2DGR 配置文件提交到仓库 `config/m2dgr/` 下。

---

## 3. 阶段 A：数据准备与检查（不跑完整实验）

### A1. 序列

本轮只用已经下载好的 3 条序列，位于 `E:\FastLIVO2_GS\data\M2DGR\`：

| 序列 | 时长 | 真值 | 场景 |
|---|---:|---|---|
| hall_02 | 128 s | Leica | 室内大厅 |
| gate_03 | 283 s | RTK/INS | 室外，白天 |
| walk_01 | 291 s | RTK/INS | 室外，白天，往返 |

时长取自 M2DGR README，以实际 bag 为准。

**使用原始 bag**（`hall_02.bag`、`gate_03.bag`、`walk_01.bag`），不用同目录下的 `*_color_corrected.bag`。两方法都先把图像转成灰度再处理，颜色校正对算法影响有限；而校正后的 bag 来源和处理方式没有记录，用原始数据更便于复现。如果阶段 A 发现原始图像有严重问题（例如明显偏色导致灰度对比度很低），在阶段 A 报告中说明，由我决定是否改用校正版。

### A2. bag 内容检查

对 3 条序列执行 `rosbag info`，并确认：
- 各话题的消息类型和频率，与第 1 节一致；
- `/velodyne_points` 的字段列表；取一帧，打印每个点 `time` 字段的最小值和最大值。**最大值约 0.1 说明单位是秒，约 1e5 说明是微秒**；
- `/handsfree/imu` 静止时加速度模长约 9.8（单位 m/s²），而不是约 1（单位 g）；
- 图像压缩格式（JPEG / PNG）。

### A3. 话题与相机的对应关系

官方只写了话题名 `left`、`right`、`third` 到 `sixth`，没有说明 `third` 到 `sixth` 各对应哪一台。本实验只用 `left`、`third`、`fourth`、`fifth`。

做法：这 4 个话题各取同一时刻的一帧，用第 1.3 节的 6 组外参分别把同一时刻的 LiDAR 点投影上去（按深度着色），对得上的那组就是该话题的标定名。产出一张对应表（话题 → 标定名 → 朝向），以及每台相机一张叠加图（放进附录）。同时说明这 4 台相机合起来的水平覆盖范围。

**判读**：LiDAR 点与图像边缘（墙角、门框、柱子）偏差在几个像素以内即可接受。偏差明显或方向不对时停下来汇报，不要自行调外参。

### A4. 时间同步

- 统计同一时刻 4 台相机的时间戳最大差（P50/P95/最大值），据此设置 `multi_fisheye/sync_tolerance`（取 P95 的 2 倍，至少 5 ms）；
- 粗查相机、LiDAR、IMU 之间的时间偏移：如果 LiDAR-IMU 时间差在 10 ms 以上，汇报。

### A5. 真值参考点

GT 是 TUM 格式。不同真值系统测的是机器人上不同的点：
- Leica 测棱镜，标定文件给了棱镜在 LiDAR 坐标系中的位置 `(-0.21374, 0.00146, 0.68356)`；
- RTK/INS 测天线，位置为 `(-0.09825, 0.00582, 0.72673)`（对 `street`、`gate` 等以 GT 文件中实际是天线还是 INS 中心为准）；

**更正（2026-12-29）：hall_02 的棱镜 x 应取 `+0.21374`。** 标定文件给的 `-0.21374` 与数据不符：
用真值拟合参考点（SE(3) 对齐，不改轨迹），四种方法的轨迹都得到棱镜在 IMU 前方 0.54 m（LiDAR 系 x 约 +0.27 m），
前后两半分别拟合为 0.545 和 0.524 m，时间偏移为 0。

| hall_02 参考点 | FAST-LIO2 | FAST-LIVO2 | Omni | Ours |
|---|---:|---:|---:|---:|
| 原评测（x 为 -0.214） | 446.3 | 446.9 | 447.0 | 446.9 |
| x 改为 +0.214 | 89.8 | 90.4 | 90.3 | 90.4 |
| 直接用拟合位置（只作参考） | 78.0 | 77.4 | 77.2 | 77.2 |

单位 mm，视觉方法为相位 0。拟合后剩余误差沿运动方向 78 mm，垂直方向只有 13 mm，相当于真值时间戳有约 0.07 s 的抖动。
所以这条序列仍然区分不了方法。论文用正负号改正后的数值，对所有方法使用同一个参考点，并加脚注说明。
gate_03 用同样方法检查，拟合天线位置为 0.189 m，与标定的 0.174 m 相符，室外序列不用改。
标定值与拟合值还差约 5 cm，建议用 hall_01 再核对一次正负号。

评测做法：把估计的 IMU 位姿换算到对应参考点后，用 SE(3) 对齐（不拟合尺度、不调时间偏移）计算位置 ATE。本轮三条序列都没有姿态真值，只报位置误差。**两方法用完全相同的评测脚本**，脚本提交到仓库 `scripts/`。

---

## 4. 阶段 B：配置

### B1. SPHERE 传感器配置 `config/m2dgr/m2dgr_sensor.yaml`

| 部分 | 设置 |
|---|---|
| LiDAR | `lidar_type: 2`（Velodyne），`scan_line: 32`，`preprocess/timestamp_unit` 按 A2 结果设置（0 秒，1 毫秒，2 微秒，3 纳秒；默认 2） |
| IMU | `/handsfree/imu`；`extrinsic_T: [0.27255, -0.00053, 0.17954]`，`extrinsic_R` 为单位阵 |
| 局部地图 | `map_sliding_en: true`，`half_map_size_m: 30` |
| 相机 | `multi_fisheye`：`camera_count: 4`（话题 left、third、fourth、fifth，内参和外参按 A3 的对应表），`compressed_images: true`，每台 `scale: 1.0`（原始分辨率 1280×1024，不压缩），`sync_tolerance` 按 A4，`frame_stride: 2`（15 Hz → 7.5 Hz） |

`preprocess/timestamp_unit` 是本次新增参数，只影响 Velodyne 点云（`lidar_type: 2`）。如果 A2 发现 `time` 字段是秒而沿用默认值 2，点云去畸变会基本失效，扫描结束时间也会算错。

**阶段 A 已确认**：M2DGR 的 `time` 单位是秒，且基本都是负数（约 −100 ms 到 +0.6 ms），说明消息时间戳标的是扫描**结束**时刻。代码已处理这种情况：Velodyne 点云出现负时间时，自动把最早的点平移到 0，并把消息时间戳前移同样的量，日志会打印一次 "Velodyne point times are negative"。所以 M2DGR 设 `timestamp_unit: 0` 即可，不需要其他处理。

**相机未硬件同步**：阶段 A 测得 4 台相机同组时间差 P95 接近 40 ms（相机周期约 67 ms）。联合视觉更新原本假设同组图像同时拍摄。代码已加入**每台相机的时间补偿**（`multi_fisheye/time_compensation: true`）：滤波状态对应组内平均时间，每台相机按自己的拍摄时间与组时间之差 dt，用当前角速度和速度把位姿外推 dt，等效为当帧修正的相机外参。timing CSV 末尾的 `camera_time_offsets_ms` 列记录每台相机的 dt（毫秒）。

M2DGR 设置：
- `multi_fisheye/time_compensation: true`；
- `multi_fisheye/sync_tolerance: 0.045`（同组允许的最大时间差）。相机各自独立触发，没有"同一次触发"可言，窗口内的任意组合都可以成组，时间差由补偿处理；窗口只需小于相机周期（约 67 ms），保证每台相机在一组里只出一帧。45 ms 能覆盖阶段 A 测得的分布；
- 在 B1 的配置里替换"`sync_tolerance` 按 A4"。阶段 B 开始前，用 hall_02 前 30 s 确认配对率（每路未配对帧应明显低于阶段 A 的 4–26%）和 `camera_time_offsets_ms` 的分布（应在 ±25 ms 量级）。

### B2. 三档相机模型

| 档位 | 四台相机的 `cam_model` | 说明 |
|---|---|---|
| **E** | `EquidistantCamera` | 原 vikit 模型 |
| **W85** | `WideFisheyeCamera`，`max_incidence_deg: 85` | 视场限制在 170° 以内 |
| **W95** | `WideFisheyeCamera`，`max_incidence_deg: 95` | 用满标称 190° |

先在 `hall_02` 相位 0 上比较 E 和 W85：两者应非常接近（入射角 85° 以内时像素投影一致，差别只来自可见性判断）。

### B3. LiDAR/IMU 参数的选择（只做一次）

起点：Hilti V1-map 的 LiDAR/IMU 参数（`voxel_size: 0.5`，`max_points_num: 100`，`filter_size_surf: 0.2`，`acc_cov: 0.6`，`gyr_cov: 0.001`）。Handsfree A9 是消费级 IMU，Hilti 的 IMU 噪声参数可能不适用。

做法：只在 `hall_02` 和 `gate_03` 上跑 SPHERE 的 LIO-only（一室内一室外），候选范围限定为：
- `filter_size_surf` ∈ {0.2, 0.4}；
- (`acc_cov`, `gyr_cov`) ∈ {(0.6, 0.001), (0.1, 0.1), (1.0, 0.01)}；
- `preprocess/blind`：按 A2 中机器人自身遮挡的点云范围设置一次。

选两条序列 ATE 之和最小的一组，冻结后两方法共用，后续不再调整。

### B4. Omni-LIVO 配置 `config/m2dgr/m2dgr_omni.yaml`

- LiDAR、IMU、局部地图参数与 B3 冻结值完全相同；
- 同样 4 台相机，`EquidistantCamera`，相同内参、`scale: 1.0`、相同 `Rcl`/`Pcl`；
- 视觉参数沿用 Hilti 实验中的 Omni 配置；
- Omni 只接收原始图像：用 `image_transport republish compressed raw` 为 4 个话题各起一个解压节点；
- 取帧（每 2 组取 1 组）由公共外部节点完成，两方法使用同一份图像组。

---

## 5. 阶段 C：正式实验

对第 A1 节的 3 条序列：

| 档位 | 相位 | 次数 |
|---|---|---:|
| S-LIO（SPHERE，`img_en: 0`） | — | 1 |
| O-LIO（Omni，`img_en: 0`） | — | 1 |
| W85 | 0、1 | 2 |
| W95 | 0、1 | 2 |
| Omni | 0、1 | 2 |
| W85-noTC（W85 但 `time_compensation: false`） | 0、1 | 2 |

共 3 × 10 = 30 次。另外，B2 中的 E 档只在 `hall_02` 上跑相位 0。

W85-noTC 与 W85 配对，用来说明时间补偿的作用。Omni 没有这项补偿，报告中要写明这一点：SPHERE 与 Omni 的差距里有一部分可能来自时间补偿，W85-noTC 与 Omni 的对比才是不含这项差异的比较。

顺序：hall_02 → gate_03 → walk_01。全部完成后交报告。

注意：B3 的 LiDAR/IMU 参数是在 hall_02、gate_03 上选的，这两条序列的结果对 LIO 参数略有偏向；walk_01 没有参与选参，报告中单独说明它的结果。

---

## 6. 汇报内容

报告写法遵守 `docs/skills/experiment-report/SKILL.md`。正文必须回答第 0 节的三个问题，主要内容：

1. **阶段 A 的结论**：时间字段单位、话题对应表、外参投影是否对得上、同步统计、真值参考点的处理方式。
2. **主表**：每条序列的 S-LIO、W85、W95、O-LIO、Omni（W85、W95、Omni 写两个相位的均值，并给出两个相位的值）。
3. **大视场的作用**：W95 − W85 的逐序列差值；两档被接受补丁数的中位数和第 90 百分位；视觉更新被接受的比例。
4. **视觉贡献**：每档 LIVO 减去对应 LIO-only。
5. **运行情况**：覆盖检查、最大位姿间隔、每帧视觉耗时 P95、mapper 内存峰值（1 s 采样）。

判定规则（每档只有 2 个相位）：两个相位方向一致，且均值差至少为基线误差的 5% 和 2 mm 中的较大者，才写"更好"或"更差"，否则写"相当"。

---

## 7. 什么情况下停下来汇报

- 外参投影明显对不上，或话题对应关系无法确定；
- `time` 字段单位与预期不符，或者设了 `timestamp_unit` 之后 LIO-only 仍然明显发散；
- 任一档在调通序列上覆盖检查不通过；
- E 与 W85 在 `hall_02` 上差异超过 5%。

停下时给出现象、相关日志和你的判断，不要自行修改代码或标定继续。
