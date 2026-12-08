# M2DGR 大视场对比实验与作图任务书（SPHERE vs Omni-LIVO）

> 交给执行实验的智能体（下称"执行者"）。
> 代码：SPHERE-LIVO 分支 `claude/affectionate-einstein-6xq4zp` 的最新提交。
> 报告写法遵守 `docs/skills/experiment-report/SKILL.md`。
> 本任务**并入** `docs/three_dataset_experiments.md` 的 M2DGR 部分：M2DGR 的准备工作照旧，正式运行按本文第 3 节的表执行（在原来 15 次的基础上加 15 次）。Hilti、Oxford 部分不变。

---

## 0. 目的

做出**能放进组会和论文的实验对比图**，直观回答：在视场超过 180° 的鱼眼上，Omni-LIVO 是否因为相机模型受限而吃亏，SPHERE 用满视场后是否更准。

为什么用 M2DGR、不用 Hilti：按两个数据集的标定参数计算，
- Hilti cam0 最大入射角 88°，画面里没有超过 90° 的区域，入射角超过 60° 的像素占 13%；
- M2DGR left 最大入射角 100°，超过 60° 的像素占 36%，超过 90° 的占 4.9%。

Omni-LIVO 用针孔公式投影和求雅可比：入射角 ≥ 90°（相机系 z ≤ 0）的点被直接丢弃；入射角 60° 时雅可比径向放大 4 倍，80° 时放大 33 倍。之前在 Hilti 上做的针孔雅可比消融没有看到差别，这和 Hilti 视场不够大是一致的，**差别如果存在，应该在 M2DGR 上出现**。

本任务**结果如实报告**：如果 Omni 在 M2DGR 上并不比 SPHERE 差，同样要画图、写清楚。

---

## 1. 本次代码改动

| 改动 | 说明 |
|---|---|
| SPHERE `debug/patch_dump`（默认 `false`） | 设为 `true` 时，把每帧**选中**的补丁写入 `Log/result/<seq_name>_patches.csv`，列为 `timestamp,camera,u,v,incidence_deg`（像素坐标用该相机的投影模型计算）。只做记录，不影响算法 |
| Omni 记录补丁 `scripts/omni_patch_dump.diff` | 给 Omni-LIVO 打的只做记录的补丁：环境变量 `OMNI_PATCH_DUMP=<文件路径>` 存在时，把每帧选中的点按同样的列写出。在 Omni 仓库根目录（含 `Omni-LIVO/` 子目录的那一层）执行 `git apply <路径>/omni_patch_dump.diff`；如果你的 Omni 包目录就是 `Omni-LIVO` 本身，在包目录里用 `git apply -p2`。打补丁后重新编译 Omni，**确认未设置环境变量时轨迹与打补丁前一致**（同一相位跑一次 hall_02 前 30 s 对比即可） |
| 作图脚本 `scripts/plot_comparison_figures.py` | 四个子命令：`overlay`（补丁叠加图）、`hist`（入射角分布）、`traj`（轨迹俯视图 + 误差随时间）、`bars`（误差柱状图）。统一白底、大字号、固定配色（真值黑、SPHERE 蓝、Omni 橙、S-LIO 绿）。用法见脚本开头说明 |

**主程序在开发环境中未用 ROS 编译**，编译是第一步。作图脚本已用合成数据测试过。

---

## 2. 配置

在三数据集任务书 M2DGR 配置的基础上：

| 档位 | 程序 | 相机模型 | 其他 |
|---|---|---|---|
| **S-LIO** | SPHERE | — | `img_en: 0` |
| **O-LIO** | Omni | — | `img_en: 0` |
| **Base**（W85） | SPHERE | `WideFisheyeCamera`，`max_incidence_deg: 85` | 三数据集任务书的 Base |
| **PoseOnly** | SPHERE | 同 Base | 三数据集任务书的 PoseOnly |
| **W95** | SPHERE | `WideFisheyeCamera`，`max_incidence_deg: 95` | 其余同 Base。**这是用满视场的档位** |
| **Omni** | Omni | `EquidistantCamera`，内参与 SPHERE 相同 | 见下 |

Omni 配置（`config/m2dgr/m2dgr_omni.yaml`，提交到仓库）：
- LiDAR、IMU、局部地图参数与 SPHERE 完全相同（沿用 Hilti 的值，`half_map_size` 按 Omni 的语义设为 30 米）；
- 同样 4 台相机（`/camera/left`、`/camera/third`、`/camera/fourth`、`/camera/fifth`），相同内参、`scale: 1.0`、相同 `Rcl`/`Pcl`；
- 视觉参数沿用 Hilti 实验中的 Omni 配置（E5-U），不调；
- 图像解压：`image_transport republish compressed raw`，每个话题一个节点；
- 取帧和相位与 SPHERE 一致（每 2 组取 1 组），两方法拿到同一份图像组；
- Omni 没有相机时间补偿，这一点在报告中写明。若某台相机对应标定名 `backleft`（多项式约 77° 后折回），Omni 在该相机上 77°–90° 之间会投影错误，照常运行并注明。

所有 SPHERE 档位和 Omni 档位都打开补丁记录（`debug/patch_dump: true`；Omni 设 `OMNI_PATCH_DUMP`）。

---

## 3. 运行（M2DGR，3 条序列）

序列：`hall_02`、`gate_03`、`walk_01`。

| 档位 | 相位 | 每条序列次数 | 来源 |
|---|---|---:|---|
| S-LIO | — | 1 | 三数据集任务书 |
| Base（W85） | 0、1 | 2 | 三数据集任务书 |
| PoseOnly | 0、1 | 2 | 三数据集任务书 |
| **W95** | 0、1 | 2 | 新增 |
| **Omni** | 0、1 | 2 | 新增 |
| **O-LIO** | — | 1 | 新增 |

每条序列 10 次，共 30 次（新增 15 次）。顺序：hall_02 → gate_03 → walk_01；每条序列内交替运行 SPHERE 和 Omni。

开始前在 hall_02 相位 0 上试跑 W95 和 Omni 各一次，确认：
- 两个补丁 CSV 都有内容，入射角范围合理（W95 可以出现 85°–95°；Omni 不应出现 ≥ 90°）；
- 用 `overlay` 画一帧，补丁位置与图像内容对得上（补丁落在纹理上，而不是天空或车体）。

---

## 4. 要出的图（全部用 `scripts/plot_comparison_figures.py`）

每张图都保存 PNG，放进报告附录目录 `figures/`，文件名写在报告里。

| # | 图 | 做法 | 回答的问题 |
|---|---|---|---|
| F1 | **补丁叠加图** | `overlay`，W95 与 Omni 两行，4 台相机四列，`--intrinsics` 传 4 台相机内参（画 60°/90° 线）。hall_02 选 1 帧、gate_03 选 1 帧：选画面四角有明显结构（墙角、柱子、车辆）的时刻，两方法用同一时刻 | Omni 是否用不到画面边缘，SPHERE 是否用上了 |
| F2 | **入射角分布** | `hist`，每条序列一张，W85、W95、Omni 三条曲线（相位 0） | 三档补丁的入射角分布有什么不同，大入射角补丁各占多少 |
| F3 | **轨迹与误差随时间** | `traj`，每条序列一张，真值 + W95 + Omni + S-LIO（相位 0；轨迹先换算到真值参考点，与 ATE 评测一致） | 误差在哪一段拉开，和画面边缘纹理多的时段是否对应 |
| F4 | **精度柱状图** | `bars`，三条序列 × {S-LIO, O-LIO, Base, W95, Omni}，均值 ± 标准差（S-LIO/O-LIO 只有一个值，标准差填 0） | 总体对比 |

F1 选帧时，同时给出该帧的时间戳和选择理由（一句话）。F3 若 Omni 与 W95 的误差曲线在某段明显分开，从该段再选 1 帧补画 F1。

另外交一张 **Hilti 的参考图**（不新跑）：用三数据集任务书中 Hilti exp16 已有的 S-LIO、Base、PoseOnly 相位 0 结果，画 `traj`。

---

## 5. 判定与汇报

判定规则同三数据集任务书第 4 节（M2DGR 每档 6 个配对差：3 条序列 × 2 个相位）。

"结论"一节必须回答：
1. **W95 相对 Omni**：更好、更差还是相当（位置 ATE）；
2. **W95 相对 Base（W85）**：用满视场有没有帮助；
3. **大入射角补丁的占比**：W95、Base、Omni 三档中入射角 > 60° 和 > 90° 的补丁比例（来自 F2）；
4. 如果 W95 好于 Omni：差距是否集中在大入射角补丁多的时段（结合 F1、F3）；
5. 时间补偿的影响不能从本实验分离（Omni 没有这项功能），在结论中注明。

主表：每条序列的 S-LIO、O-LIO、Base、PoseOnly、W95、Omni（两个相位的值及均值），加每帧视觉耗时 P50/P95 和内存峰值。

---

## 6. 什么情况下停下来汇报

- 打补丁的 Omni 在未设环境变量时，与打补丁前的轨迹差异明显超出 Omni 自身两次运行之间的差异（同一段、同一版本跑两次作为基准）。Omni 和 FAST-LIVO2 一样，多线程和回放时序会让两次运行有毫米到厘米级的差别，不能要求完全一致；
- 试跑时补丁 CSV 为空，或叠加图上补丁明显对不上图像；
- 三数据集任务书第 6 节列出的情况。

停下时给出现象、日志和你的判断，不要自行修改代码、标定或方法参数。
