# WingModeRL V5 本地仿真工作台

**当前冻结版为 V5-OMNI。** 双击 [启动仿真.cmd](启动仿真.cmd)，在 [8767 工作台](http://127.0.0.1:8767/?case=P1&studio=1) 画线并设置朝向。仅运行本机仿真。用 Ctrl+C 关闭服务。

[冻结清单与核验结果](wall_lab/冻结清单.md) · [走廊录包离线接口](wall_lab/offline/接口说明.md) · [历史对照](wall_lab/index.html)

## 此前的 V5 基线与历史用法

以下 8765 版用于复现历史数据。需要时在 V5 根目录于 WSL 执行 `bash run.sh server --open`。下文的启动方式与默认方案仅对应旧版。

直接打开 [index.html](index.html) 可以离线画线、保存 JSON、查看 18 组内置回放。[评估与回放](analysis.html) 能离线查询全部逐次统计和 10 段录像。新任务计算、完整轨迹、最近仿真和故障回放要用上述本机服务。

[工作台界面](docs/studio.png) · [设备轴与车头](docs/device_right.png) · [位置估计与真值](docs/position_fault.png) · [自绘任务的同条件对照](docs/own_pair.png)

## 从你关心的朝向开始

1. 先看 P1。在 10 m 的直线中，3～7 m 的朝向取行进方向右侧。绿色区间允许自由选择车头，金色区间要求满足标注。按空格播放，点曲线或拖进度条。展开“四轮反馈、定位与交权”查看请求、转角和轮速。三维视图可拖动镜头、滚轮缩放。
2. 选中地图后点“在此图重画”。依次点击必经点，按住 Shift 约束横竖方向，Esc 结束。拖动顶点或编辑左侧坐标。重叠路径按右侧路段编号区分去程、回程。当前版本将所有点击点都作为必经点，拐点不平滑。
3. 选中路段，设起止米数或拖双滑块。点击“右侧”再保存，或用“画朝向”在路线上按下并拖动。可追加多个区间。固定地图朝向不随行进方向转动。点号旁的 ↻ 可标记原地旋转，顺时针为负。Ctrl+Z 撤销，Ctrl+Y 重做。
4. 选 X1 看设备轴。假设设备比车头逆时针偏 25°，向东走时设备要朝南，车头目标为 −115°。青色为设备轴，金色为参考车头。请按实际安装偏角填写，全任务共用。该示例没有测量 OS1 安装外参，也没有评价补图质量。
5. 点击“检查包络”，再“运行仿真”。几何通过只说明参考路径获得静态包络证据。红色标记可能是硬冲突，也可能是预测制动裕量不足。工作台不会替你改线。相邻区间在同一点需要不同姿态时，若已验证可原地衔接，可手动采纳停转建议，随后重新仿真。
   展开“预测净空余量”可以试填总车心误差和朝向误差。以车体半对角线 R 为半径，从最小参考净空下界减去 69 mm、车心偏移和 2R sin(角误差/2)。数值为负只表示未获得几何保证。这个界限不含地图、动态制动或定位时延的额外影响，也不改变运行输入。T7A 可试 0、15、30 mm。必经点按 50 mm 减去车心误差计算，转心相对漂移保守扣除两次车心误差。强制区间用指定容差减车头误差、设备外参不确定度和沿段投影偏差引起的目标角变化上界。X1 可试车头 1.5°、安装 2°，合计超过 3° 容差 0.5°。几项都是假设的总误差预算，未校核区间外的提前进入和推迟退出。

6. “最近仿真”可恢复最近 20 条完整本机轨迹及标注。路径更改后需重跑。条件、初态与策略下拉框是下一次运行的设置，正在看的记录以播放条标题和右侧验收区为准。自绘仿真保存在 `personal/`，不会覆盖正式结果。保存 JSON 可单独保留草图。
   要比较自己画的路线，第一次运行后只改控制方案，第二次跑完点“对比本次记录”。对照组从最近 20 条完整记录中选取，每个方案取最新一条。原始输入、规划、引擎版本、扰动、种子和实际初态均须相同。可拖动时间轴同时看两条轨迹，点表中“回放”返回对应的原始标注。个人数据不会计入封存统计。
7. 在“评估与回放”选范围、场景和条件，点一条记录就能做同条件双轨播放。选择“行驶中断流与定位偏差”可看停车响应、末帧是否交权。紫色表示控制器取得的位置估计，蓝色表示 MuJoCo 实际轨迹。

[中段朝右](videos/01_P1_look_right.mp4) · [折线对照](videos/02_P4_ppo.mp4) · [原地掉头](videos/03_P8_spin.mp4) · [复合巡检](videos/04_P9_inspection.mp4) · [窄角](videos/08_T7_throat.mp4) · [超时](videos/10_T10_guard.mp4) · [本轮数据解读](report.html)

## 在原机运行

保留已有 WSL 发行版 `WingModeRL-22.04`、用户 `wingrl`、V4 仿真仓库 `/home/wingrl/wing_mujoco_v4` 和实验环境 `/home/wingrl/wing_corridor_20261218`。脚本会加载后者的 `env.sh`，使用 `/home/wingrl/wing_mujoco_ws/.venv`、`/home/wingrl/.local/wing-sim` 和 `/home/wingrl/wing_mujoco_runs/v2-fast-minimal-verified` 中已有的 Python 虚拟环境、MuJoCo、冻结演员、原生库和 ffmpeg。实际版本见 [环境记录](protocol/environment.json)。本项目不包含第二份模型或虚拟环境，复制 V5 文件夹到全新电脑并不足以重跑。

在 Windows PowerShell 进入工作目录。

```powershell
wsl.exe -d WingModeRL-22.04 -u wingrl --cd /mnt/f/Sim2Real/WingModeRL_V5
```

下面均在该 WSL 目录执行。`run.sh` 自动加载环境。`one` 的相对任务路径和输出相对 V5，其他入口传入自定义路径时使用绝对路径。若端口已占用，改用 `bash run.sh server --port 8766 --open`。

```bash
cd /mnt/f/Sim2Real/WingModeRL_V5
Y="$PWD"
bash run.sh prepare --check-only
bash run.sh test -v
bash run.sh server --port 8765
```

单次仿真或切换控制方案。返回码 0 表示检查通过或执行成功，执行未通过返回 1，任务拒绝返回 2。遇到异常应检查报错和原始文件。拒绝和失败照常保存。`one` 每次创建一个新目录，避免同名覆盖。

```bash
bash run.sh one P1 --seed 810001 --policy V5-OMNI --movie
bash run.sh one P4 --policy V5-OPT
bash run.sh one P4 --policy V5-EQUAL
bash run.sh one P4 --policy V5-RL-41001
bash run.sh one P4 --policy Omni
bash run.sh one P4 --policy Expert
bash run.sh one P4 --policy P41003
bash run.sh one P10_881900 --profile D2p
bash run.sh one P8 --profile D3
bash run.sh one P4 --seed 810003 --profile position_mm_50
bash run.sh one T7A --seed 731001
bash run.sh one examples/device_right.json --seed 902101
bash run.sh one examples/SE2.csv --map T4C --seed 810001
bash run.sh one examples/XY.csv --map P1 --start-yaw 0
bash run.sh one examples/needs_turn.json --check-only
bash run.sh one examples/corner_turn.json --check-only
```

`P41001` 至 `P41003` 是原始 PPO，`V5-RL-41001` 至 `V5-RL-41003` 是把相同权重接入 V5 可执行候选集合的迁移对照。没有训练 V5 演员。`V5-OPT` 使用三段内的运动代价估计，`V5-EQUAL` 把各平移候选的限速统一为 0.33 m/s。`V5-OMNI` 为默认方案，初态仍从 SDK 1 启动。控制方案没有写入任务。

## 任务文件

最小示例可直接另存为 JSON。使用 `x` 向右、`y` 向上的地图坐标，单位为米。0° 指向 +x，正角逆时针，角度按展开值输入。没有标注的路径由规划器分配车身姿态。文件里路段和顶点从 0 计数，界面从 1 计数。

```json
{
  "schema": 1,
  "path": [[0,0],[10,0]],
  "start_yaw_deg": 0,
  "map": {"free_rects": [[-0.8,-0.85,10.8,0.85]]},
  "heading_constraints": [
    {"segment":0,"start_m":3,"end_m":7,"type":"relative_to_path",
     "angle_deg":-90,"tolerance_deg":3,"required":true,"axis":"body"}
  ],
  "spins": [],
  "unconstrained_heading":"auto",
  "allow_path_deviation":false,
  "allow_stop_and_rotate":true
}
```

- `segment` 对应原始有向线段。区间从该段起点累计，不能跨段。`world` 固定地图角，`relative_to_path` 相对该段切线。给出 `end_angle_deg` 表示按里程线性变角，变化量绝对值最多 180°。容差大于 0° 且至多 3°。目前仅支持硬约束。
- `axis` 选 `device` 时必须在顶层给出 `device_yaw_deg`。车头地图角等于任务轴地图角减安装偏角。看 [X1](examples/device_right.json)。
- `spins` 例子为 `[{"vertex":1,"delta_deg":-180}]`，角度绝对值大于 3° 且不超过 360°。单圈分解为有向半圈，保留符号。看 [X2 角点停转](examples/corner_turn.json)、[X3 整圈](examples/complete_rotation.json)、[X4 交叉](examples/crossing.json)。
- `path` 含 2～101 个 XY 点，单段至少 1 mm，总长不超过 100 m，坐标绝对值不超过 100 m。有效格式不保证能在统一的 135 s 任务上限内走完。原地转向不在 JSON 中重复 XY。明确指定朝向的 CSV 使用 `x_m,y_m,yaw_deg`，同位不同航向生成原地转向，每步变化不超过 180°。只有 XY 时用 `x_m,y_m`。CSV 采用选中地图。命令行导入 CSV 请明确地图，缺省为 T2A。
- `map.free_rects` 是可通行轴对齐矩形的并集，矩形格式为 `[xmin,ymin,xmax,ymax]`。最多 40 个。`map.objects` 至多 50 个，格式见 [P1 场景](protocol/tasks/P1.json)。仅接收与模型车体高度带相交的立柱或悬挑物。网页导入无地图的 JSON 时沿用当前地图，命令行无地图时默认空直廊 `[-1,-1,11,1]`。配对测试请保存完整地图。
- 直接点选内置 P1～P11、T1～T10 的各变体。X1～X4 是附加示例，命令行按文件名运行。`examples/mouse_test.json` 是浏览器绘制后保存的路径。当前不接收点云、SLAM 或起点导航任务。

## 复核、重绘与重跑

先检查交付文件。第一次运行 `sha256sum` 只用于核对未重新生成过的交付快照，交付后新建的个人仿真不在清单内。冻结矩阵另有独立的源码和输入校验。以下步骤复核已有物理证据并重生成派生的表格、图和网页，不重训、也不重新执行主矩阵。

```bash
cd /mnt/f/Sim2Real/WingModeRL_V5
Y="$PWD"
sha256sum --quiet -c SHA256SUMS
bash run.sh prepare --check-only
bash run.sh verify --workers 4
bash run.sh recovery --workers 3
bash faults.sh --check --workers 2
bash watchdog.sh --check --workers 3
bash lead.sh --check --workers 3
bash device.sh --check
bash run.sh report
```

已有完整表格时可以仅重绘。使用原始结果键可重做单条或两条同步录像。录像展示保存的 MuJoCo 姿态和车轮运动，渲染帧仅用于展示，验收按物理采样。额外视频写进个人目录。

```bash
Y="$PWD"
mkdir -p "$Y/personal"
bash run.sh report --replot
bash run.sh video --tag P4__D2__810001__P41003 P4__D2__810001__V5-OMNI --speed 2 --out "$Y/personal/pair.mp4"
bash run.sh video --only 1 3 4 --out "$Y/personal/films"
bash run.sh video --resume
bash run.sh recovery --tag P4__D2__810001__V5-OPT --decision 29 --archive "$Y/personal/branch"
```

保留原实验，在新的输出位置重算整套仿真需要数 GB 空间。主实验的 `--stage` 可选 `nominal`、`regression`、`stress`、`sensing`，省略则全部按顺序执行。保持 `target` 指向同一新目录并再次执行对应命令即可按 SHA 恢复。避免并行写入同一输出。实际墙钟计时和 NPZ 文件哈希随运行而变，物理重放与判定才是比较依据。

```bash
Y="$PWD"
target="$Y/personal/repeat_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$target"
bash run.sh batch --out "$target/results" --workers 8
bash run.sh verify --results "$target/results" --out "$target/audit" --workers 4
bash run.sh recovery --results "$target/results" --out "$target/counterfactual" --workers 3
bash faults.sh --results "$target/results" --out "$target/diagnostic" --workers 2
bash faults.sh --check --results "$target/results" --out "$target/diagnostic" --workers 2
bash watchdog.sh --results "$target/results" --out "$target/watchdog" --workers 3
bash lead.sh --results "$target/results" --screen "$target/watchdog" --out "$target/lead" --workers 3
bash device.sh --workers 2 --out "$target/audit/device"
bash run.sh report --results "$target/results" --branches "$target/counterfactual" --out "$target" --tables-only
```

`prepare --out "$target/new_protocol"` 可重建同构任务清单。生成时会记录规划耗时等环境相关元数据，从而改变矩阵哈希。对照实验统一使用已经封存的 `protocol`。同哈希要求保留原始 V4 checkout、权重、基线和 V5 注册引擎。

## 如何查证

| 位置 | 内容 |
| --- | --- |
| [协议](protocol/matrix.lock.json)、[试次](protocol/jobs.csv)、[扰动](protocol/profiles.json) | 引擎、依赖、阈值、路线、初态、方法、对照 |
| [几何核查](protocol/geometry.csv)、[候选](protocol/draws.csv)、[反例](audit/negative_witnesses.csv) | 正式集生成与事前拒绝 |
| `results/<阶段>/<场景>__<条件>__<初态>__<方法>.json` 和同名 NPZ | 轨迹哈希、事件、指标、完整状态和控制输入 |
| [逐次总表](tables/episodes.csv)、[失败](tables/failures.csv)、[区间](tables/intervals.csv)、[旋转](tables/turns.csv) | 成功分母、末帧交权、原因和真实轨迹关联键 |
| [配对](tables/paired.csv)、[扰动](tables/paired_stress.csv)、[选择空间](tables/action_space.csv)、[分支](tables/mode_requests.csv) | 10,000 次重采样与单次不换模干预 |
| [扫描可用性](tables/scan_availability.csv)、[触发窗口](tables/scan_triplets.csv) | 逐次有效回波和退出前的三帧几何重投 |
| [回归](tables/legacy_pairs.csv)、[保护裕量](tables/reference_clearance.csv) | 旧 T 任务和精确经过瓶颈的风险 |
| [设备外参](audit/device/calibration.csv)、[断流](diagnostic/moving_loss.csv)、[停滞退出](watchdog/all.csv) | 补充诊断。退出不能算完成任务 |
| [停车提前量汇总](lead/summary.csv)、[分支明细](lead/forks.csv) | 以已知终止时刻安排的事后诊断，保留原失败结果 |
| `src/v5_task.py`、`v5_plan.py`、`v5_control.py`、`v5_select.py` | 任务表达、离散搜索与连续速度优化、跟踪及选模 |
| `src/v5_exam.py`、`v5_verify.py`、`v5_stats.py`、`v5_report.py` | 独立验收、原始数据校验、配对和分析 |
| `web/`、`src/v5_server.py`、`v5_view.py`、`v5_video.py` | 本地交互、三维回放和录像 |

NPZ 的 `trace_columns`、`decision_columns`、`wheel_channels` 给出列顺序。四轮依次为 FL、FR、RL、RR。转角为 rad，转速为 rpm。`initial` 是起始状态，`qpos_qvel` 每 20 ms 记录真实广义状态。`exam_delta_1e7` 沿时间以 int64 累加，再除以 1e7，可得 1 ms 采样的 x、y、yaw。航向连续分析需解缠。`obs` 为 270 维，`mask` 为原始合法动作，`menu` 仅在筛选候选的方案出现。`prob` 仅学习策略有意义，确定性控制保留缺省值。`tracking` 只用于 V5。D3 另有扫描时刻、原点和距离。

`dense_rms_m` 按有序验收窗口计算，未走完整条线留空。`order_cte_rms_m` 采用原始进度判据，漏点时可能明显增大。工作台的实时横差依照当时控制器引导段计算。区间未到达不视作零误差。`earliest_violated_peak_s` 表示违约区间峰值时刻的最小值。停顿统计使用平移速度低于 0.018 m/s、角速度低于 0.035 rad/s 且未进入驻留或退出状态的累计时长。1.8 s 内 A→B→A 均计快速往返。轮胎滑移来自载荷加权仿真接触记录。

`lead.sh` 只研究停滞检测未触发且末帧未确认交权的 29 条记录。按原终止时刻回推 20、200、1000 和 2000 ms，再向前对齐至 20 ms 控制周期，实际提前量见 `actual_lead_ms`。全部 116 次重跑核对干预前历史，复用原交权状态机和保护阈值。提前约 20 ms 时 19/29 确认交权，约 200 ms 时为 29/29，最慢需 4.04 s 才能确认。不能由此推断控制器能提前预警或允许实车时延达到 200 ms。失败样本的公共前缀在 `results/`，干预后时序在 `lead/tails/`。

`results/` 约 5.97 GiB，保存正式失败和成功的压缩原始数据。平时浏览与重新绘图可复用这些记录。新增自绘仿真单独保存在 `personal/`，编辑、预检和查看回放不产生新的任务副本。

`audit/development` 保留开发失败与开发批次汇总，`audit/v4_redundant.csv` 是已核对原件的 WSL 重复文件清单。原始试次、权重、正式协议和历史实验不属于可清理的过程文件。
