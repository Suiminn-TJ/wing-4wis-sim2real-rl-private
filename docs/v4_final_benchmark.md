# V4 机翼多模态最终验收

| 策略 | 完赛 | 净空 | 横向 | 位姿 | 效率 | 执行质量 | 实时性 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Mode-1-Only | 67 | 96 | 95 | 40 | 0 | 100 | 100 |
| Mode-1-Shuffle | 86 | 50 | 18 | 43 | 50 | 62 | 70 |
| Mode-2-Only | 87 | 100 | 98 | 69 | 69 | 49 | 99 |
| B2 | 100 | 100 | 100 | 100 | 100 | 33 | 99 |
| Mode-1-Direct | 73 | 96 | 96 | 40 | 0 | 54 | 99 |
| B3 | 100 | 96 | 98 | 98 | 100 | 37 | 99 |
| B4 | 100 | 100 | 98 | 99 | 100 | 35 | 0 |
| V4-RL (PPO) | 100 | 96 | 64 | 98 | 99 | 36 | 93 |

W1–W5 的各指标按优劣方向在 8 策略内归一化到 0–100，再在维度内等权平均。并列指标给相同分。效率以封顶耗时计分，揉库次数和里程另列。有效换模次数用于解释策略行为，实时性评分采用同平台策略决策延迟。显著性推断使用下文的原始效应量。

## 验收结论

共 1440 次配对原生尝试，其中 W1–W5 1200 次。最小物理净空 68.21 mm，碰撞 0 次、落翼 0 次、监护触停 0 次。50 mm 和 1 ms 安全门槛通过。

V4-RL 在 W1–W5 完赛 360/360，常规行驶段有效换模 1606 次。公共居中执行确认 168 次进入 Mode 5，见逐次换模记录。W4 72/72，W5 72/72。

PPO 的独立裁判最低净空为 69.43 mm，无效换模计数 0。360/360 完赛、69 mm 和零无效换模联合门槛通过。

加固以 170d458 的发布结果为对照。重训使用提前 6 mm 的有条件换模触发，将时间代价从 0.20 提到 0.40 每秒，并在训练中加入公开预测制动。留出评测发现窄入口的扫掠插值余量会造成静止死锁，终验按入口几何提高制动扫掠采样精度。窄走廊紧接原地转向时，共享执行层还负责在离开转向区前调整横向与航向余差。这段居中计入公共执行层。三套权重和留出夹具均沿用预登记配置。

| 维度代表指标 | V4-RL (PPO) | 显著领先 | 区间跨零或触零 | 显著落后 |
| --- | ---: | --- | --- | --- |
| 完赛 · Finish rate | 100 % | Mode-1-Only、Mode-1-Shuffle、Mode-2-Only、Mode-1-Direct | B2、B3、B4 | — |
| 净空 · Minimum clearance | 69.4 mm | — | Mode-1-Only、Mode-1-Shuffle、Mode-2-Only、B2、Mode-1-Direct、B3、B4 | — |
| 横向 · Cross-track RMS | 17.8 mm | Mode-1-Only、Mode-1-Shuffle、Mode-1-Direct | Mode-2-Only、B3 | B2、B4 |
| 位姿 · Heading RMS | 0.83 deg | Mode-1-Shuffle、B3 | — | Mode-1-Only、Mode-2-Only、B2、Mode-1-Direct、B4 |
| 效率 · Capped time IQM | 24.6 s | Mode-1-Only、Mode-1-Shuffle、Mode-2-Only、Mode-1-Direct | B2、B3、B4 | — |
| 执行质量 · Steering tracking excess | 1.13 s | B2、B4 | B3 | Mode-1-Only、Mode-1-Shuffle、Mode-2-Only、Mode-1-Direct |
| 实时性 · Decision P95 | 3.82 ms | Mode-1-Shuffle、B4 | — | Mode-1-Only、Mode-2-Only、B2、Mode-1-Direct、B3 |

## W3 共享居中净贡献

下表在同一场景和同一模型下仅切换终段居中开关。所有方法沿用同一动作掩码与预测安全盾。固定模式列按策略请求定义，居中时的 Mode 5 属于公共执行。

| 策略 | 开启完赛 | 关闭完赛 | 开启 IQM（s） | 关闭 IQM（s） | 开启减关闭（s） | 关闭最低净空（mm） |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Mode-1-Only | 0/24 | 0/24 | 135.00 | 135.00 | +0.00 | 146.20 |
| Mode-1-Shuffle | 19/24 | 10/24 | 47.95 | 104.50 | -56.55 | 71.53 |
| Mode-2-Only | 24/24 | 17/24 | 21.67 | 37.52 | -15.86 | 72.03 |
| B2 | 24/24 | 15/24 | 22.36 | 57.63 | -35.27 | 70.13 |
| Mode-1-Direct | 0/24 | 0/24 | 135.00 | 135.00 | +0.00 | 146.20 |
| B3 | 24/24 | 8/24 | 22.36 | 121.26 | -98.90 | 70.82 |
| B4 | 24/24 | 15/24 | 22.54 | 51.88 | -29.34 | 72.92 |
| V4-RL (PPO) | 72/72 | 14/72 | 22.73 | 135.00 | -112.27 | 71.12 |

七维指标的置信区间为探索性 95% 配对区间。

## 原机翼任务 D

| 策略 | 完赛 | 封顶 IQM (s) | 最低物理净空 (mm) |
| --- | ---: | ---: | ---: |
| Mode-1-Only | 0/24 | 135.00 | 1714.41 |
| Mode-1-Shuffle | 0/24 | 135.00 | 1771.01 |
| Mode-2-Only | 2/24 | 135.00 | 87.79 |
| B2 | 6/24 | 135.00 | 83.83 |
| Mode-1-Direct | 0/24 | 135.00 | 1714.41 |
| B3 | 4/24 | 135.00 | 68.21 |
| B4 | 0/24 | 135.00 | 112.38 |
| V4-RL (PPO) | 13/72 | 135.00 | 70.52 |

D 使用原生倾斜机翼、P1/P5 交权裁判及原始 1 ms 监护。八个策略都通过 SE(2) 几何掩码，选项由同一原路线执行器执行。D 单独成层，以保留原路线的传感和交权约束。开发复测中有一次支撑柱附近的公开扫描仍有缺口，盲探速度虽仅约 26 mm/s，仍触发了原生 53 mm 预停。终验对两套公开位姿均检查支撑柱膨胀包络，进入该包络时要求扫描或勘测提供完整制动见证。V4-RL 有 22 次提前交权和 37 次超时。提前交权表示原裁判在交权时未同时确认 P1、终点真实位姿驻留和执行器回中。

本轮 D 的 PPO 完赛 13/72，170d458 的前一协议为 35/72。本轮同时重训权重并改用 SE(2) 掩码与预测安全盾，完赛差值按两套协议分别记录。

## 原生回放视频

W4 极端工况与 W5 标称泊车使用同一仿真时钟分屏。车体位姿、确认模态和仪表读数取自同场评测。原机翼视频选择预登记标称组中按留出种子、拟合种子顺序排列的首个 PPO 完赛，任务耗时 101.44 s，回放保留原生位姿并标出最终交权。

[W4 极端工况](../artifacts/v4-demo-videos/demo_w4_side_by_side.mp4) · [W5 侧方泊车](../artifacts/v4-demo-videos/demo_w5_parallel_dock.mp4) · [原机翼 D](../artifacts/v4-demo-videos/demo_wing_3d_sim2sim.mp4) · [视频与轨迹散列](../artifacts/v4-demo-videos/source.json)

## 图表与协议

![图 1 七维能力与耗时–净空帕累托前沿](../artifacts/v4-final-figures/fig1_radar_pareto.png)
图 1 七维能力与耗时–净空帕累托前沿 · [矢量 PDF](../artifacts/v4-final-figures/fig1_radar_pareto.pdf)

![图 2 四项主要指标的配对效应与 95% 区间](../artifacts/v4-final-figures/fig2_forest_ci.png)
图 2 四项主要指标的配对效应与 95% 区间 · [矢量 PDF](../artifacts/v4-final-figures/fig2_forest_ci.pdf)

![图 3 各策略在 W1–W5 和四种物理条件下的完赛率与封顶耗时](../artifacts/v4-final-figures/fig3_task_condition_heatmap.png)
图 3 各策略在 W1–W5 和四种物理条件下的完赛率与封顶耗时 · [矢量 PDF](../artifacts/v4-final-figures/fig3_task_condition_heatmap.pdf)

![图 4 跟踪、终点位置误差与安全净空分布](../artifacts/v4-final-figures/fig4_accuracy_safety_distributions.png)
图 4 跟踪、终点位置误差与安全净空分布 · [矢量 PDF](../artifacts/v4-final-figures/fig4_accuracy_safety_distributions.pdf)

![图 5 舵角跟踪、换模质量与机动效率](../artifacts/v4-final-figures/fig5_actuator_health_maneuvers.png)
图 5 舵角跟踪、换模质量与机动效率 · [矢量 PDF](../artifacts/v4-final-figures/fig5_actuator_health_maneuvers.pdf)

![图 6 W4 和 W5 同场轨迹与 W4 同步时序](../artifacts/v4-final-figures/fig6_hero_trajectory_timeline.png)
图 6 W4 和 W5 同场轨迹与 W4 同步时序 · [矢量 PDF](../artifacts/v4-final-figures/fig6_hero_trajectory_timeline.pdf)

- 图 6 W4 同场轨迹 · 种子 94101，extreme，拟合种子 41001。Mode-1-Shuffle timeout，123.24 s、24 次换向。V4-RL (PPO) success，39.00 s、0 次换向。
- 图 6 W5 同场轨迹 · 种子 94101，nominal，拟合种子 41001。Mode-1-Shuffle success，27.22 s、4 次换向。V4-RL (PPO) success，13.30 s、0 次换向。

- 同一场景、种子和扰动内配对，基线与三个独立拟合种子共享场景。10,000 次 bootstrap 在工况×物理扰动内重采样场景种子，并共享拟合种子抽样。差值使用 PPO 减基线。
- 封顶 IQM 对未完赛按 135 s 计值。成功 IQM 的分母为各方法完赛样本。终点误差包含未完赛的真实停止点。横向与航向 P95 先按单次记录的时间加权计算，再按配对试验汇总。
- 确认的 5↔3 往返在同一路段 1.8 s 内发生、净航向变化小于 5° 且路线推进量小于 70 mm 时，计作无效换模。舵角跳变使用冻结 SDK 同拍原始分配结果，超差时长使用原始关节坐标中实测值与下发参考之差。
- 延迟在同一 WSL 主机的并行原生评测进程内测量，先计算单次试验的 P50/P95，再求跨试验均值。决策时间包括特征组装、决策和本周期调用的揉库规划与跟踪。ONNX 列只统计实际推理调用。
- W1–W5 的正常转向命令采用 0.46 m 最小规划半径。常规跟踪不可行时，策略可给出满足半径限制的可逆转向弧，弧段和普通速度请求都经过同一制动扫掠。D 保留原生动作执行接口。固定策略遇到无可用运动选项时零速保持。
- 图 6 的解耦折线在原地旋转路段留空，因为该路段没有平移切线。背景色对应 V4-RL 的实际确认模态。

使用同一 MuJoCo 环境复现训练与评测。D 路线的独立核验复用仓库的 V2 测试依赖。

~~~bash
python -m wing_mj.v4.train "$TRAIN" --demo-episodes-per-level 55 --wave-episodes 25 --alignment-episodes 15
python -m wing_mj.v4.final_eval "$TRAIN" "$BASE" --methods Mode-1-Only Mode-1-Shuffle Mode-2-Only B2 Mode-1-Direct B3 B4
python -m wing_mj.v4.final_eval "$TRAIN" "$PPO" --methods "V4-RL (PPO)"
python -m wing_mj.v4.final_eval "$TRAIN" "$W3_OFF" --scenes W3 --no-terminal-centering
python -m wing_mj.v4.final_report "$BASE" "$TRAIN" "$VERIFICATION" --ppo-raw "$PPO" --centering-off "$W3_OFF"
~~~

V2 82/82、V3 8/8、V4 20 项通过，发布版 SDK SHA-256 40/40。V4 加固新增 10 项通过。 本次复跑包含 V2 正式 75 项和补充 7 项，并核对历史归档 SHA。

改进 P4 交接后，V2 Gazebo 标称路线的五次独立冷启动结果依次为 完赛（最低净空 117.88 mm）、完赛（最低净空 158.20 mm）、完赛（最低净空 96.03 mm）、完赛（最低净空 160.14 mm）、完赛（最低净空 128.22 mm）。历史触停的详细对照、两次未重现的基线冷启动，以及开发中两类阈值死锁均见复核记录。 [P4 复核](v4_gazebo_p4_audit.md)

| 训练种子 | Torch–ONNX 动作一致 | 最大概率绝对误差 | 模型 |
| ---: | ---: | ---: | --- |
| 41001 | 2146/2146 | 2.98e-07 | [ONNX](../artifacts/v4-final-benchmark/actor-41001.onnx) |
| 41002 | 2264/2264 | 2.98e-07 | [ONNX](../artifacts/v4-final-benchmark/actor-41002.onnx) |
| 41003 | 2178/2178 | 2.68e-07 | [ONNX](../artifacts/v4-final-benchmark/actor-41003.onnx) |

[逐次实测](../artifacts/v4-final-benchmark/episodes.csv) · [W3 居中逐场配对](../artifacts/v4-final-benchmark/centering-cases.csv) · [场景×工况](../artifacts/v4-final-benchmark/cohorts.csv) · [指标区间](../artifacts/v4-final-benchmark/estimates.csv) · [配对效应与置信区间](../artifacts/v4-final-benchmark/paired-effects.csv) · [逐次确认换模](../artifacts/v4-final-benchmark/switch-events.jsonl) · [回归与 SDK](../artifacts/v4-final-benchmark/verification.json) · [训练与留出隔离](../artifacts/v4-final-benchmark/split-audit.json) · [评测协议](../artifacts/v4-final-benchmark/protocol.json) · [文件散列](../artifacts/v4-final-benchmark/sha256.csv)


## 审稿人核心质疑逐条实证回应表

| 质疑 | 核验证据与结果 |
| --- | --- |
| 执行层公平与速度 | 八策略共用下游掩码和制动，W3 居中净贡献单列。PPO 封顶 IQM 为 24.60 s，B2 24.21 s、B3 24.55 s、B4 24.02 s，PPO 仍慢于该区间。 |
| Gazebo 非确定性 | 对照历史原生触停帧与公开扫掠回执，将控制与捕获中心移到 P4 原容差盘内的远柱侧。新冷启动回执逐次保留。 |
| 安全盾与真值隔离 | 预测盾读取滞后公开位姿、覆盖与轮上反馈，计入观测年龄、出站延迟和制动距离。独立 1 ms 裁判判定物理净空、接触和支承。 |
| SE(2) 接口 | 参考几何、曲率、解耦角、局部边界和掩码由 `ChassisPolicyABI` 构建。ONNX 输入为公开张量与掩码。 |
| 接触标定与证明外推 | 保留双引擎低摩擦参数及同源残差实据。不变量分 L1、L2、L3，列出证明前提及闭环能证实的内容。 [接触核查](v4_contact_alignment.md) · [不变量](invariants_report.md) |
