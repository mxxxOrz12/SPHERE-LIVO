# SPHERE-LIVO 在 Newer College 多相机数据上的实验任务书

> 交给执行实验的智能体（下称"执行者"）。
> 代码：SPHERE-LIVO 分支 `claude/affectionate-einstein-6xq4zp` 上包含本文件的提交。
> 报告写法遵守 `docs/skills/experiment-report/SKILL.md`。

---

## 0. 目的

Omni-LIVO 论文在 Newer College 多相机扩展数据（Ouster OS0-128 + Alphasense 多相机 + IMU）上报告了结果。本任务在其中三条难序列上回答两个问题：

1. **能否跑通**：SPHERE-LIVO 在快速运动（Quad-Hard）、楼梯（Stairs，垂直运动、空间狭窄）、矿洞（Underground-Hard，光照差）三类场景下是否稳定。
2. **和 Omni-LIVO 比**：同一台机器、相同 LiDAR/IMU 参数和相同图像输入下两方法的精度；同时把复现出的 Omni 结果与 Omni 论文表中的数值对照，确认复现正常。

这套数据的相机视场不超过 180°，本任务不评估大视场，只比较精度、稳定性和资源占用。

---

## 1. 数据

用户已下载完成三条序列（Hugging Face `ori-drs/newer_college_dataset`），均通过校验：

| 序列 | 大小 | 场景 |
|---|---:|---|
| Quad-Hard | 9.45 GiB | 四方院，手持快速晃动 |
| Stairs | 5.59 GiB | 楼梯间，上下楼 |
| Underground-Hard | 9.97 GiB | 地下矿洞，光照差，快速运动 |

数据目录为本次下载脚本的输出目录（执行者下载时已知）。传感器型号、话题、频率、真值格式以阶段 A 的实际检查为准，本任务书不预设。

---

## 2. 约束

1. 通用约束不变：不开 RViz（截图除外，见第 6 节）；一次只跑一个实验，期间不做其他占用 CPU 的工作；每次运行新目录；保存合成后的完整配置、二进制 SHA256、提交号、轨迹、timing CSV、日志、指标、mapper 内存峰值（1 s 采样）。
2. **一次编译**：编译最新提交，运行全部单元测试并记录输出原文，本任务所有运行都用这一个二进制。
3. **不修改标定和真值**。外参、时间字段、点云字段有问题时，汇报后由我决定，不要自行改代码。
4. 方法参数一律用 `config/sphere_method.yaml`，不针对本数据集修改。
5. 所有相机 `scale: 1.0`（原始分辨率），两方法相同。**Omni 不降分辨率、不减相机、不削弱任何设置**；内存不足时按第 5 节处理。
6. 局部地图：`local_map/map_sliding_en: true`、`half_map_size_m: 30`。
7. LiDAR 和 IMU 参数两方法完全相同，按 B2 确定一次后冻结。
8. 配置文件提交到 `config/ncd/`，评测脚本提交到 `scripts/`。

---

## 3. 阶段 A：数据检查（不跑完整实验）

### A1. 文件清单

列出每条序列下载得到的全部文件（文件名、大小）、标定文件和真值文件。如果一条序列被拆成多个 bag（例如相机与 LiDAR 分开），说明拆分方式，回放时一起播放，不要合并改写 bag。对每个 bag 执行 `rosbag info`，列出话题、消息类型、频率、时长。

### A2. LiDAR 点云字段

- 打印 Ouster 话题的字段列表（名称、类型、偏移），与 `include/preprocess.h` 中 `ouster_ros::Point` 的定义逐项对照（`t` 为 `uint32`，`ring` 为 `uint8` 等）。**字段类型不一致时停下汇报**，因为 `pcl::fromROSMsg` 会读错。
- 取一帧，打印 `t` 的最小值和最大值：约 1e8 说明单位是纳秒，对应 `lidar_type: 3` 的处理（除以 1e6 得毫秒）。
- 确认消息时间戳是扫描起点还是终点（`t` 全为非负且从 0 开始即为起点）。
- 确认每帧点数和 `ring` 的取值范围（128 线应为 0–127）。

### A3. IMU

- 列出 bag 中所有 IMU 话题（Alphasense 内置 IMU、Ouster 内置 IMU 等）及频率、单位（静止时加速度模长约 9.8 还是约 1）。
- 选用与相机同一时钟的 IMU（通常是 Alphasense 的）；如果 Omni-LIVO 论文或其官方配置明确用了另一个，改用那个，并写明依据。两方法用同一个。

### A4. 相机

- 列出相机话题、数量、分辨率、帧率、彩色或灰度、是否压缩。
- 从官方标定文件读出每台相机的投影模型和参数。若为 Kalibr 的 `pinhole-equi`，对应 SPHERE 的 k1–k4；若为其他模型（例如 `omni`），停下汇报。
- 按 M2DGR 任务书第 1.1 节的做法，算出每台相机的水平/垂直视场、画面四角最大入射角、畸变多项式单调到的角度。
- **外参**：写清楚从标定文件到 `Rcl`/`Pcl`（LiDAR → 相机）以及 `extrinsic_R`/`extrinsic_T`（LiDAR 在 IMU 坐标系下）的换算链，每一步注明矩阵方向。
- **投影检查**：每台相机取一帧，把同一时刻的 LiDAR 点投影上去（按深度着色），产出叠加图（放附录）。边缘偏差在几个像素以内即可接受；偏差明显或方向不对时停下汇报。

### A5. 时间同步

- 统计同一组相机的时间戳最大差（P50/P95/最大值）。P95 小于 1 ms 视为硬件同步，SPHERE 设 `multi_fisheye/time_compensation: false`；否则设 `true`，`sync_tolerance` 按 M2DGR 的做法设置。
- 检查相机、LiDAR、IMU 是否在同一时钟下。这里的"时间偏移"指**时钟偏差**，不是相邻采样的时间间隔：
  - 相机曝光时刻与 LiDAR 帧起点之间的相位差不需要接近 0。SPHERE 在 `sync_packages` 中把 LIO 状态切到每帧图像的时刻（`src/LIVMapper.cpp` 中 `img_capture_time`），任意相位都能处理；
  - "LiDAR 帧与最近一帧图像的时间差"只反映两路传感器的相位，大于 10 ms 不是停下的理由；
  - LiDAR 转速与相机触发各自独立时，这个相位差会随时间缓慢变化，同样不影响结果，只记录不判定；
  - 需要检查的是时钟本身：官方标定中的相机-IMU 时间偏移（如 Kalibr 的 `timeshift_cam_imu`）是否超过 10 ms，以及两路 IMU（或 IMU 与 LiDAR 运动）分段对照时是否出现时钟漂移或跳变；
  - 只有官方时钟偏差超过 10 ms，或两路 IMU 对照出现漂移、跳变时才汇报。

### A6. 真值与评测

- 写明真值文件格式、频率、对应的坐标系（例如设备 base 坐标系），以及从估计的 IMU 位姿换算到该坐标系所用的变换（来自官方标定）。
- 评测：SE(3) 对齐，不拟合尺度，不调时间偏移，报位置 ATE；真值有姿态时同时报旋转 ATE。两方法用同一评测脚本。
- 查明 Omni-LIVO 论文中 Newer College 结果的指标定义（单位、对齐方式、是否用全段），写进报告，并按相同定义另算一列，供 Omni 论文值对照。

阶段 A 全部通过时直接进入阶段 B，不必等待；遇到第 7 节的情况再停下。

---

## 4. 阶段 B：配置

### B1. SPHERE 配置 `config/ncd/ncd_sphere.yaml`

| 部分 | 设置 |
|---|---|
| LiDAR | `lidar_type: 3`，`scan_line: 128`，`blind` 按 A2 中设备自身遮挡的范围设一次 |
| IMU | 按 A3；外参按 A4 的换算 |
| 局部地图 | `map_sliding_en: true`，`half_map_size_m: 30` |
| 相机 | `multi_fisheye`：全部可用相机，内外参按 A4；`cam_model` 与方法默认一致（`WideFisheyeCamera`，`max_incidence_deg: 85`；某台相机多项式单调范围不到 85° 时按其范围下调，并在报告中注明）；`scale: 1.0`；`frame_stride` 取使相机组频率最接近 10 Hz 的整数；`frame_phase` 为 0 或 1 |
| 同步 | 按 A5 |

### B2. LiDAR/IMU 参数（只定一次）

1. 如果 Omni-LIVO 官方仓库或论文给出了 Newer College 的配置，**直接采用其 LiDAR/IMU 参数**，两方法共用，不再调整。
2. 如果没有，从 `config/NTU_VIRAL.yaml`（同为 Ouster）的 LiDAR/IMU 参数出发，只在 Quad-Hard 上跑 SPHERE 的 LIO-only 做一次小范围选择：
   - `filter_size_surf` ∈ {0.2, 0.4}；
   - (`acc_cov`, `gyr_cov`) ∈ {(0.1, 0.1), (0.5, 0.3), (1.0, 0.01)}；
   - `point_filter_num` 固定为 3（OS0-128 每帧点数多，先保证内存）。

   取 ATE 最小的一组冻结。报告中注明 Quad-Hard 参与了选参。

### B3. Omni-LIVO 配置 `config/ncd/ncd_omni.yaml`

- LiDAR、IMU、局部地图参数与 B2 冻结值完全相同；
- 相同相机、相同内参、`scale: 1.0`、相同 `Rcl`/`Pcl`，`cam_model: EquidistantCamera`；
- 视觉参数：Omni 官方有 Newer College 配置时用官方值，否则沿用此前 Hilti 实验中的 Omni 配置；
- Omni 需要原始图像时，用 `image_transport republish` 解压；取帧由公共外部节点完成，两方法使用同一份图像组；
- **检查 Omni 对 Ouster 点时间的处理**：打印 Omni 预处理后一帧的点时间跨度，应约为 100 ms。M2DGR 上 Omni 曾把 Velodyne 的时间跨度算成约 0.1 µs；如果这里也出现单位错误，停下汇报，不要自行修改 Omni 代码。

---

## 5. 阶段 C：正式实验

每条序列：

| 档位 | 相位 | 次数 |
|---|---|---:|
| S-LIO（SPHERE，`img_en: 0`） | — | 1 |
| O-LIO（Omni，`img_en: 0`） | — | 1 |
| SPHERE（默认配置） | 0、1 | 2 |
| Omni | 0、1 | 2 |

共 3 × 6 = 18 次（不含 B2 选参）。顺序：Quad-Hard → Stairs → Underground-Hard。

- **回放速率**：先用 0.5×；SPHERE 覆盖检查不通过时降到 0.2×。同一序列四档用相同速率。
- **内存不足**：任一方法被系统因内存不足终止时，用相同配置重跑一次；仍失败则记为"内存不足中断"，并记录终止前的内存峰值和运行到的时间。不为此降分辨率或减少相机。
- 覆盖检查：首位姿延迟 < 2 s，最大位姿间隔 < 0.25 s，位姿数 ≥ 预期的 95%。

---

## 6. 汇报内容

1. **阶段 A 结论**：点云字段与时间单位、IMU 选择、相机模型与视场、外参换算链与投影检查、同步统计、真值坐标系与评测定义。
2. **主表**：每条序列的 S-LIO、O-LIO、SPHERE、Omni（SPHERE、Omni 写两个相位的均值，并给出两个相位的值），最后一列为 Omni 论文值（按论文指标定义另算的我方结果放在相邻列）。
3. **视觉贡献**：SPHERE − S-LIO、Omni − O-LIO。
4. **运行情况**：覆盖检查、最大位姿间隔、被接受补丁数的中位数和第 90 百分位、每帧视觉耗时 P95、mapper 内存峰值。
5. **图**（放附录，正文引用）：
   - 每条序列一张俯视轨迹图（真值、SPHERE 相位 0、Omni 相位 0）和一张位置误差随时间曲线；
   - 每条序列 SPHERE 相位 0 结束时的点云（`pcd_save_en: true`，5 cm 下采样后保存 PLY），相机为彩色时保存彩色点云；
   - 每条序列 3 张代表性相机帧，Underground-Hard 额外给出全程图像平均亮度曲线。

判定规则（每档 2 个相位）：两个相位方向一致，且均值差至少为基线误差的 5% 和 2 mm 中的较大者，才写"更好"或"更差"，否则写"相当"。

---

## 7. 需要停下汇报的情况

- 点云字段类型与 `ouster_ros::Point` 不一致，或 `t` 单位不是纳秒；
- 相机模型不是 `pinhole-equi`，或投影检查对不上；
- 相机、LiDAR、IMU 之间存在超过 10 ms 的时钟偏差，或两路 IMU 对照出现时钟漂移、跳变（采样相位及其缓慢变化不算，见 A5）；
- 真值坐标系无法从官方标定确定；
- Omni 的点时间处理出现单位错误；
- SPHERE 在任一序列上发散（ATE 超过 S-LIO 的 3 倍，或轨迹明显飞出）。
