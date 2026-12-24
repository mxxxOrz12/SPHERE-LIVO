# SPHERE-LIVO 消融实验任务书

> 交给执行实验的智能体（下称"执行者"）。
> 代码：SPHERE-LIVO 分支 `claude/affectionate-einstein-6xq4zp` 上包含本文件的提交。
> **开始条件**：先通过 `docs/stairs_divergence_check.md` 第 6.3 节的验证。全部运行用同一个新二进制，验证之前的 Ours 和 w/o vision 结果都不沿用。
> 报告写法遵守 `docs/skills/experiment-report/SKILL.md`。

---

## 0. 目的

回答两个问题，用于论文的消融表：

1. **视觉有没有用**：完整方法和去掉视觉相比，哪些序列变好、哪些变差。
2. **各模块有没有用**：依次去掉一项，看精度变化。

只跑 SPHERE，不跑 Omni 和其他 baseline。

---

## 1. 变体

| 论文列名 | `ablation:=` | 改了什么 |
|---|---|---|
| w/o vision | `no_vision` | `common/img_en: 0`，只用 LiDAR 和 IMU |
| w/o map | `no_shared_map` | 每台相机各用自己的补丁地图，不跨相机共享 |
| w/o bright | `no_brightness_model` | 不估计各相机的亮度增益和偏置 |
| w/o select | `texture_selection` | 按图像纹理选补丁，不按信息量 |
| 1-Cam | `single_camera` | 只用 `cam0`，补丁预算不变（120） |
| **Ours** | `none` | 完整方法 |

说明：
- `no_vision`、`single_camera` 是本次新增的配置文件。为支持单相机，`src/LIVMapper.cpp` 的相机数量检查由 2–6 放宽到 1–6，其余代码未改。
- 1-Cam 固定用传感器配置中的 `cam0`，运行前就定下，**不按结果挑相机**。报告中写明各数据集 `cam0` 的话题和朝向。
- w/o map 时每台相机的地图上限各为 15000 个补丁，总量多于完整方法。报告中列出 `map_points`，说明这一点。

---

## 2. 序列和次数

序列在运行前固定，不按结果增删。"起点"指回放从 bag 的第几秒开始（`rosbag play -s`）。

| 序列 | Ours 和各视觉变体 | w/o vision | 选它的原因 |
|---|---|---|---|
| Hilti exp06 | 相位 0、1 | 起点 0 | 稠密真值，波动约 0.2 mm；之前视觉使误差降低约 7 mm |
| Hilti exp09 | 相位 0–3 | 起点 0、0.5 s | 难序列，波动几十毫米 |
| Hilti exp16 | 相位 0–3 | 起点 0、0.5 s | 难序列，稠密真值；之前加视觉后误差变大 |
| Newer College Quad-Hard | 相位 0、1 | 起点 0 | 快速运动 |
| Newer College Stairs | 相位 0、1 × 起点 0、0.5 s | 起点 0、0.5 s | 狭窄楼梯；同一相位两次运行曾相差 24 mm，需要更多样本 |

相位只对应图像子集，不反映初值的影响，所以 Stairs 加了起点。起点改变时，图像组仍按整个 bag 编号，相位的含义不变。先用 IMU 数据确认各序列前 1.5 s 设备静止；不静止就不用 0.5 s 的起点，停下汇报。

| | w/o vision | 其余 5 列 | 合计 |
|---|---:|---:|---:|
| exp06、Quad-Hard（各） | 1 | 5 × 2 | 11 |
| exp09、exp16（各） | 2 | 5 × 4 | 22 |
| Stairs | 2 | 5 × 4 | 22 |
| **五条合计** | 8 | 80 | **88** |

---

## 3. 统一设置

1. **一次编译**：编译最新提交，运行全部单元测试并保存输出原文。88 次运行全部用同一个二进制，不引用旧批次的结果。
2. 方法参数一律用 `config/sphere_method.yaml`，变体只通过 `config/ablation/` 中的文件切换，不另外改任何参数。
3. 传感器配置沿用已有的：Hilti 用三数据集批次的原始分辨率配置，Newer College 用 `config/ncd/ncd_sphere.yaml`，LiDAR/IMU 参数按采集批次选用（`docs/stairs_divergence_check.md` 第 4 节）。
4. 所有相机 `scale: 1.0`；`map_sliding_en: true`，`half_map_size_m: 30`。
5. 回放 0.5×。某条序列有任一变体覆盖检查不通过时，该序列的全部变体改用 0.2× 重跑。
6. 评测脚本、对齐方式和真值与之前各批次相同。exp06、exp16 报稠密 ATE，exp09 报稀疏位置 RMSE。
7. 通用约束不变：不开 RViz；一次只跑一个实验；每次运行新目录；保存合成后的完整配置、二进制 SHA256、提交号、轨迹、timing CSV、日志、指标、内存峰值。

---

## 4. 正式运行前的检查

### 4.1 可重复性

**背景**：`47e2feb` 与 `d26e556` 的 Stairs / Ours / 相位 0 相差 24.2 mm，而两个版本的估计代码相同。原因是从 FAST-LIVO2 继承的启动逻辑：收到第一帧 LiDAR 之前的 IMU 会被丢弃，丢多少取决于消息到达的先后，所以每次回放的重力初值略有不同。现在改为只按时间戳决定（`include/start_gate.h`）：IMU 从第一帧扫描的起点开始用，图像从第一帧扫描的终点之后开始用。

1. **核对原因（不新跑）**：在上述两次运行的 ROS 日志中，比较 `IMU Initials: Gravity` 一行，以及第一个位姿的差。写明重力初值是否不同。
2. **重复运行**：新二进制跑 Stairs / Ours / 相位 0 / 起点 0 共 3 次，Stairs / w/o vision / 起点 0 共 2 次。
   - 同一配置的各次轨迹应**逐字节相同**，日志中 `[ Start ]` 的扫描起止时间和 `IMU Initials: ... messages until ...` 一行也应相同（`IMU messages held` 的数目可以不同）；
   - 不相同就停下汇报，附上这两行日志和第一个不同的位姿；
   - 每个配置取第一次计入正式结果，其余 3 次是额外运行。
3. **对初值的敏感程度**：Quad-Hard / Ours / 相位 0 另跑一次起点 0.5 s（额外运行）。与起点 0 相差超过 2 mm 时，Quad-Hard 也按 Stairs 的方式取 4 个样本，总数变为 99 次。

所有回放都加 `--wait-for-subscribers`，并在 mapper 和外部节点启动 5 s 后再开始，避免开头丢消息。

与旧批次的 ATE 不再要求一致，只在附录中列出差值。

### 4.2 变体确实生效

每个变体先在 Stairs 相位 0 上跑，用 timing CSV 和保存的合成配置逐项确认，全部符合才继续。这些运行同样计入正式结果。

| 变体 | 应看到 |
|---|---|
| w/o vision | 合成配置中 `common/img_en` 为 0；没有视觉更新记录 |
| w/o map | `innovations/shared_spherical_map` 为 false；`camera_quotas` 仍有多台相机 |
| w/o bright | `brightness_gains` 全程为 1，`brightness_biases` 全程为 0 |
| w/o select | `incremental_pool_size` 全程为 0 |
| 1-Cam | `camera_quotas` 只有一个数；`active_ids` 只出现 0 |

### 4.3 图像输入一致

同一序列、同一相位下，各视觉变体处理的图像时刻必须相同。比较各变体 timing CSV 的 `timestamp` 列，与 Ours 相同的比例应在 99% 以上。

1-Cam 要特别检查：单相机不需要等其他相机配对，如果取帧计数在 mapper 内部进行，选中的帧可能与多相机不同。不一致时改用公共外部节点选帧，不要改相机或相位。

---

## 5. 执行顺序

**第一步（24 次）**：五条序列的 w/o vision 和 Ours。

完成后用第 6 节的规则判断每条序列上 Ours 相对 w/o vision 是更好、更差还是相当，交一份中间报告：
- 更好的序列至少 1 条，且不少于更差的序列：直接继续第二步，不必等我确认；
- 否则停下，等我决定。视觉整体不起作用时，比较视觉内部的模块没有意义。

中间报告另附 Stairs 和 exp16 的分析，只用已有日志：
1. Ours 与 w/o vision 的误差随时间曲线，标出差距拉大的时段；
2. 同一时间轴上的 `accepted_patches`、`guard_status` 和 `lidar_weak_ratio`；
3. 接受补丁少于 20 个仍提交视觉更新的帧占多少，差距拉大的时段里又占多少。

**第二步（64 次）**：w/o map、w/o bright、w/o select、1-Cam，顺序 Stairs → Quad-Hard → exp06 → exp16 → exp09。

---

## 6. 判定规则

按相同的相位和起点配对，差值 = 变体 − Ours。与 w/o vision 比时：Stairs 按起点配对；其余序列用 w/o vision 的均值与各相位的 Ours 比。

| 样本数 | 写"更好"或"更差"的条件 |
|---|---|
| 2 | 两个样本方向一致，且均值差不小于基线误差的 5% 和 2 mm 中的较大者 |
| 4 | 至少 3 个样本方向一致，且均值差大于配对差的标准差 |

其余写"相当"。发散或覆盖检查未通过的运行不计入均值，在表中标"失败"并说明。

---

## 7. 汇报内容

1. **主表**：行为五条序列，列为 w/o vision、w/o map、w/o bright、w/o select、1-Cam、Ours，每格写均值 ± 标准差（mm）。按第 6 节标出相对 Ours 更好或更差的格子。
2. **每个模块一段**：在哪几条序列上有用，哪几条没用，差多少。没有作用或起反作用的照实写。
3. **资源表**：各变体每帧视觉耗时 P95、内存峰值、接受补丁数中位数。
4. **附录**：全部逐次结果、第 4 节检查记录、误差曲线。

---

## 8. 需要停下汇报的情况

- 编译或单元测试失败；
- 第 4 节任一检查不通过；
- 第一步结束后不满足继续的条件；
- Ours 在任一序列上发散。

不要自行修改代码、方法参数、标定、真值或序列选择。
