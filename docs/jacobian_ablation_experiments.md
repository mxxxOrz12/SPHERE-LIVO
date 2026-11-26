# 针孔雅可比消融实验任务书

> 交给执行实验的智能体（下称"执行者"）。
> 代码：SPHERE-LIVO 分支 `claude/affectionate-einstein-6xq4zp` 上包含本文件的提交。
> 前提：`docs/gpt_prompt_merge_check.md` 的合并验证已经通过。
> 报告写法遵守 `docs/skills/experiment-report/SKILL.md`。

---

## 0. 要验证什么

FAST-LIVO2 和 Omni-LIVO 在鱼眼相机上**用鱼眼模型做像素投影，却用针孔模型的公式求光度残差的雅可比**（Omni-LIVO `src/vio.cpp` 中的 `computeProjectionJacobian`：`J = [fx/z, 0, −fx·x/z²; 0, fy/z, −fy·y/z²]`）。

对理想等距鱼眼，这个雅可比相对真实值的放大倍数是：

| 入射角 θ | 径向（1/cos²θ） | 切向（tanθ/θ） |
|---:|---:|---:|
| 30° | 1.33 | 1.10 |
| 60° | 4.0 | 1.65 |
| 80° | 33 | 4.06 |

SPHERE 用的是与鱼眼投影一致的雅可比。本实验回答两个问题：

1. **在 SPHERE 里把雅可比换成针孔版本（其他完全不变），精度会不会变差？**
2. **如果变差，是不是集中在大入射角的补丁多的时候？**

这是论文里"针孔雅可比在大入射角处失效"一条的实验依据。

---

## 1. 本次代码改动

| 改动 | 说明 |
|---|---|
| `innovations/fisheye_jacobian`（默认 `true`） | `false` 时，光度残差改用针孔雅可比 `f/z`，像素投影本身不变。只用于消融。已加入 `config/sphere_method.yaml`，对应消融文件 `config/ablation/pinhole_jacobian.yaml` |
| 启动检查 | `fisheye_jacobian: false` 与 `WideFisheyeCamera` 的 `max_incidence_deg ≥ 90` 同时使用时报错：针孔雅可比在 90° 处无定义 |
| timing CSV 末尾新增三列 | `selected_incidence_p50`、`selected_incidence_p90`：本帧被选中补丁中心的入射角中位数和第 90 百分位（度）；`selected_high_incidence_ratio`：入射角大于 60° 的比例。没有选中补丁时为 −1 |

注意：针孔雅可比同时影响**观测选择**（信息量评分用到雅可比）和**状态更新**。本实验测的是两者合在一起的效果，这与 Omni-LIVO 的实际情况一致。

默认值下算法行为不变（新增的三列只是记录）。**主程序在开发环境中未用 ROS 编译。**

---

## 2. 约束

沿用此前任务书的通用约束：0.5× 回放；不开 RViz；一次只跑一个实验；每次运行新目录；保存完整配置、二进制 SHA256、提交号、轨迹、timing CSV、`mat_pre.txt`/`mat_out.txt`、日志、指标；相位由公共外部节点选组；不按序列调参。

---

## 3. 步骤

### 步骤 0：编译与回归

1. 编译本提交，运行两个单元测试。
2. 用默认配置（`fisheye_jacobian: true`）在 exp04、exp09 上跑相位 0，与合并验证中同序列、同相位的轨迹比较，必须**逐字节相同**。不同就停下来汇报。

### 步骤 1：Hilti 2022（主实验）

九条序列：exp04、exp05、exp06、exp07、exp09、exp10、exp15、exp16、exp21。方法参数用 `config/sphere_method.yaml`，相机为 `EquidistantCamera`（与之前所有 Hilti 实验相同）。

| 档位 | 配置 | 相位 | 说明 |
|---|---|---|---|
| **J-fisheye** | 默认 | 0 | 新跑，用于获得入射角记录 |
| **J-fisheye** | 默认 | 1、2、3 | **复用** v2 实验中 V1-map 的结果，前提是合并验证在九条序列相位 0 上都逐字节一致。若合并验证只覆盖了部分序列，则缺的序列这三个相位也要新跑 |
| **J-pinhole** | 加载消融 `pinhole_jacobian` | 0、1、2、3 | 新跑 |

新跑约 9 + 36 = 45 次。

### 步骤 2：M2DGR（补充，视进度）

仅在 `docs/m2dgr_experiments.md` 的阶段 B 完成、W85 档已跑完之后进行。在同样的序列和两个相位上加一档：

| 档位 | 配置 |
|---|---|
| **W85-pinhole** | W85 档 + 消融 `pinhole_jacobian` |

与 W85 配对比较。M2DGR 的画面四角入射角更大，如果问题 2 成立，这里的差距应当比 Hilti 更明显。

---

## 4. 分析与汇报

报告写法遵守 `docs/skills/experiment-report/SKILL.md`。正文要回答第 0 节的两个问题。

### 4.1 精度（问题 1）

- 主表：每条序列 J-fisheye 与 J-pinhole 的 4 相位均值 ± 标准差（稠密序列报 ATE 和 1 s RPE，稀疏序列报 RMSE）。
- 配对表：J-pinhole − J-fisheye，逐相位列出。
- 分组汇总：4 条稠密、8 条稀疏，分别等权平均。
- 判定规则：至少 3/4 个相位方向一致，且均值差大于配对差的标准差，才写"更好/更差"。

### 4.2 机制（问题 2）

1. **入射角分布**：两档的 `selected_incidence_p50/p90`、`selected_high_incidence_ratio` 的整体分布（按序列给中位数）。
2. **按入射角分组看更新质量**：把每帧按 `selected_high_incidence_ratio` 分三组（< 10%、10–30%、> 30%），对每组分别统计两档的：
   - 视觉更新被接受的比例（`guard_status` 为 committed）；
   - 更新后代价未下降而回滚的比例（`final_cost_rejected`）；
   - 每帧回溯次数（`guard_backtracks`）和被拒绝的步数（`guard_rejected_steps`）的均值；
   - 每帧视觉修正量（由 `mat_pre.txt`/`mat_out.txt` 同一时刻的 VIO 前后状态算出，位置 mm、姿态度）的中位数。

   **预期**：如果针孔雅可比确实在大入射角处出问题，J-pinhole 在"> 30%"这一组的回溯次数、回滚比例应明显高于 J-fisheye，而在"< 10%"组两档接近。
3. **序列层面**：把每条序列的"J-pinhole − J-fisheye 误差差"与该序列的 `selected_high_incidence_ratio` 中位数画在一张散点图上，看是否正相关。

### 4.3 写作提示

- 如果 J-pinhole 精度没有明显变差，如实写"相当"，并用 4.2 的数据说明原因（例如被选中补丁大多在 60° 以内，或者下降保护挡住了坏的步长）。这同样是有用的结论，论文里对这一条的表述要相应调整。
- 不要只报对我们有利的序列。

---

## 5. 什么情况下停下来汇报

- 步骤 0 回归不一致；
- J-pinhole 出现覆盖检查不通过或发散（这本身也是结果，但先汇报现象、时刻和日志再继续）；
- 新增的三列在 J-fisheye 中大量为 −1（说明记录有问题）。
