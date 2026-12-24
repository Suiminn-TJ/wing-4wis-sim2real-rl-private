# WingModeRL V5 走廊仿真使用说明

**当前冻结版只运行 V5-OMNI。** 请双击 [启动手绘仿真.cmd](启动手绘仿真.cmd)，或使用上层的 [启动仿真.cmd](../启动仿真.cmd)。[冻结清单](冻结清单.md)包含最终分母、安全边界和校验命令。[真实走廊录包接口](offline/接口说明.md)独立于仿真。

默认工况为标称安装的组合扰动。设备箭头若指同一台模拟雷达，标称安装角应填 +25°，定位与朝向使用同一份独立标定。若设备独立，请选对应安装工况，单独填设备的安装角。仿真安装角不能用于真实录包。

## 以下为历史研究对照与复现方法

### 先试一次向右看

在 Windows 双击 [启动墙面校正仿真.cmd](启动墙面校正仿真.cmd)。等窗口显示本机网址，浏览器会打开[同一台雷达的对照](http://127.0.0.1:8767/wall_lab/index.html?case=shared)。端口为 8767，Ctrl+C 关闭。若浏览器未自动打开，可以手动点这个链接。只看结果可以直接打开 [index.html](index.html)，离线可查全表、精选回放、[视频](movies/shared.mp4)和[对照图](plots/shared.png)。

1. 对照中，车体向东行驶 10 m，第 3～7 m 设备朝南。紫色箭头表示模拟设备的真实方向。切换“实际设备方向误差”可看强制区间，区间外没有考核数据。拖动游标或点曲线，分别打开两侧的“三维回放”。
2. 点右上角“编辑同机任务”，或在服务运行时[直接进入](http://127.0.0.1:8767/?case=DeviceRight&setup=shared)。初态 1105201，标称 +25°，模拟安装 +22°。X17 把独立标定值用于定位和箭头换算。点“运行仿真”，可与同条件下的 Z17 对比。Z17 只校准定位。若雷达和巡检设备独立，使用普通逐束或组合工况并单独填写设备安装角。
3. 点“在此图重画”，依次点选有序必经点，Shift 限制横纵方向，Esc 结束。选路段，拖起止滑块，选车身或设备，设地图角或沿行进方向的相对角。右侧为 −90°。点击保存标注，重复路径按路段编号区分。用点号旁的旋转按钮标记规定方向的原地转身。未标注区间自动决定朝向，允许提前减速和转向。
4. 先核对“检查包络”给出的冲突路段、位置和建议，再运行。保留原始点击点、区间和强制姿态。设备轴按车头逆时针为正。“保存 JSON”导出原画。个人试次存入本目录 personal，每次独立，不影响注册分母。三维视图可拖动、缩放，展开反馈面板可查四轮和交权。
5. 检查结果时，同时看任务通过、真实设备方向与末帧交权。点击“最近仿真”可重放个人结果。改了有效测距、初态、路径或安装条件的试次，不能作为相同测距的控制器配对。

## 选择条件

| 条件 | 适用设置 |
| --- | --- |
| 普通路径，或任务设备独立且安装角已知 | V17 配 rolling，1.7 m 逐束扫描。V34 为 3.4 m 对照，L34 还做命令平滑 |
| 定位雷达与任务设备分开，测距安装偏差为 ±3° 或 0° | check_m3、check_p3、check_zero。V17 使用标称值，Z17 使用独立标定，Z34 同时假定 3.4 m 有效测距 |
| 同一台雷达同时测距和接受朝向要求 | same_m3、same_p3、same_zero。V17 和 Z17 为对照，X17 共用标定，X34 同时假定 3.4 m 有效测距。需要标称 +25° 的模拟安装座及至少一个设备箭头 |
| 方向一致性告警 | I17 使用约 4 s 窗口，D17 按位移积累、最多 15 s。二者可在证据充分时请求退出，不能替代外参标定。crawl_m3 等为限速 0.10 m/s 试验 |

同机任务只更换换算依据。标定来自相同安装状态的另一段直线仿真，任务输入不携带标定真值。单次约 9.54 s，单列于任务时间之外。保留原车头、路径、安全及交权要求，再根据模拟安装角按 1 ms 真值和过界插值复核真实设备方向。任一不符都算失败。一个方向误差可能被另一个抵消，设备箭头看似对准也不能抹掉原判失败。曲线为 20 ms 显示采样，精确峰值用验收记录。

图上的“测”为静态墙面匹配不足，“弱”为刚好达到 3 个有效扇区，“缺”为带缺测预检中的风险位置，“失”为实际请求退出的车心。预检在组合工况按约 0.1 m 步长抽样，每个参考位姿模拟 8 组噪声和缺测，默认最多 400 处。只要一组未匹配就提示。提示不更改控制、不保证能够通过，也可能误报。预检不含动态畸变。

全部为本机 MuJoCo 仿真。墙面来自预先已知的正交墙段，初始朝向象限可信。二维模拟扫描为每圈 720 束、100 ms，参考安装平移为车体系前方 105 mm、右侧 22 mm。需要同步反馈，定位和回波按采集时间检查。首束年龄超过 200 ms 时不能当作新数据。预测保护为 69 mm，仿真真值保护为 53 mm，几何底线为 50 mm。三者均不能直接当成实车制动距离。3.4 m 仅为额外有效回波的仿真假设。没有底盘输出、板端时延、OS1 实测可视性或补图质量结论。

## 复现命令

Windows PowerShell 进入现有 WSL 环境。

```powershell
wsl.exe -d WingModeRL-22.04 -u wingrl --cd /mnt/f/Sim2Real/WingModeRL_V5
```

下列命令在 WSL 中执行。脚本自动加载 ~/wing_corridor_20261218/env.sh，使用本机既有 V4、V5 和 yaw_lab。环境为 Python 3.10.12、MuJoCo 3.17.0、NumPy 2.2.6。V4 提交 70c6c5fd2e2f76d692722aad61d184d7f3ce1a58。

```bash
cd /mnt/f/Sim2Real/WingModeRL_V5
bash wall_lab/run.sh test
bash wall_lab/run.sh desk_wall --open
# 另开终端，或者先用 Ctrl+C 退出本机服务。
bash wall_lab/run.sh one_wall DeviceRight --variant X17 --profile same_m3 --seed 1105201
bash wall_lab/run.sh one_wall DeviceRight --variant Z17 --profile same_m3 --seed 1105201
bash wall_lab/run.sh one_wall P9 --variant I17 --profile check_p3 --seed 1065101
bash wall_lab/run.sh one_wall P10_1091215 --variant Z34 --profile check_m3 --seed 1092401
bash wall_lab/run.sh one_wall P10_1103407 --variant X34 --profile same_p3 --seed 1105103
bash wall_lab/run.sh one_wall P3 --variant V17 --profile rolling --seed 994101 --movie
# 自绘文件可用绝对路径替换任务名。
# bash wall_lab/run.sh one_wall /mnt/f/Sim2Real/my_route.json --variant V17 --profile rolling
```

单场景返回 0 表示通过，1 表示任务未通过，2 表示输入或几何被拒绝。对照中故意保留了失败。终端会输出当前目录。个人试验的 input.json、scene.json、run.json、run.npz、metrics.json 分别保存原画、已编译场景、运行配置、原始状态和验收结果。同机任务还保留 original_exam.json 和 physical_axis.json。

## 数据复核与重绘

先核查原件。正式队列已经登记，无需重新冻结。各 study 脚本加 --verify 只核对已存结果，去掉 --verify 后只补缺失项。要全新复跑，可在一份独立副本中保留 spec 和标定记录，将该副本的 runs 改名后再执行对应队列。不要在交付目录删除原始结果。重绘和重算可能改变派生文件及其散列，请在副本上操作。

```bash
(cd wall_lab && sha256sum --quiet -c SHA256SUMS)
bash wall_lab/next.sh delivery_check --recompute
for study in sweep_study qualify mount_roll integrity_study travel_study interruption field_study common_study distance_trial
do
  bash wall_lab/next.sh "$study" --verify --workers 5 || break
done
bash wall_lab/next.sh field_review --workers 5
bash wall_lab/next.sh common_review --workers 5
bash wall_lab/next.sh distance_review --workers 5
bash wall_lab/next.sh insights
bash wall_lab/next.sh stopping --workers 5
bash wall_lab/next.sh brake_geometry --workers 5
bash wall_lab/next.sh export_public --check
bash wall_lab/next.sh overview --force
bash wall_lab/next.sh render_findings
bash wall_lab/run.sh movie_wall shared
```

- [逐次索引](evidence/library/library.csv) 包括新运行、早期引用和相同规划复用，storage 列加以区分。对照不能把重复引用当作独立样本。失败同样保留轨迹。[配对差值](evidence/library/paired.csv)使用 10 000 次重采样。新折线重采路线与共享初态，固定任务按共享初态。共同通过数和新增失败见 paired_pass、lost。
- [独立设备](calibrated_trial/evidence/effects.csv)与[同机任务](same_lidar/evidence/effects.csv)各使用独立的 30 条折线和 5 个配对初态。[同机逐区间](same_lidar/evidence/axes.csv)同时给出按控制器换算的判定和按真实安装角的判定。初态间的标定记录也在多条路径共享。每组 spec 包含登记任务、抽样记录和散列。
- [有效测距对照](range_check/evidence/matched.csv)与[预警漏报及误报](range_check/evidence/alerts_audit.csv)分组统计。[末帧复查](range_check/evidence/frame_replay.csv)只改最后收到的一帧，不代表整条路线恢复成功。[停车位移](lost_signal/evidence/braking.csv)从实际断流时刻算起，[保护后包络](evidence/library/envelopes.csv)从停止请求算起。

## 只读测量回放

下面的离线接口只用 NumPy 和本目录的估计模块。既有录制来自仿真。未接入 ROS、真实雷达或驱动器，未从未知硬件记录推定位置精度。示例输出文件使用新目录，不覆盖同名文件。

```bash
cd /mnt/f/Sim2Real/WingModeRL_V5
capture=$(mktemp -d)
bash wall_lab/next.sh export_public P9__rolling_mount__1053901__V17 --out "$capture/input.npz"
bash wall_lab/next.sh public_replay "$capture/input.npz" --csv "$capture/poses.csv"
bash wall_lab/next.sh direction_replay "$capture/input.npz"
bash wall_lab/next.sh mount_fit "$PWD/wall_lab/rolling_mount/sessions/left_981901.npz"
```

此 P9 样例预期方向不一致，direction_replay 返回 1。返回 2 表示缺乏可用位移证据，3 表示观测失效。返回 0 只说明具备证据的窗口内没有告警。标定程序会拒绝不合格记录。

NPZ 严格限定以下键，禁用 pickle。坐标单位为米和弧度，车身前方为 x 正向，左侧为 y 正向。

| 键 | 含义 |
| --- | --- |
| tick_ms、pose_ms | 长度 N 的有符号整数毫秒。控制时钟从 0 开始，步长 20 ms，定位为实际采集时刻 |
| pose、twist、valid | N×3 地图位姿、N×3 同步车体系速度与偏航角速度、N 个有效位 |
| segments、mount | M×2×2 的先验墙段端点及长度 3 的雷达安装平移和航向 |
| first_ms、arrival_ms | 每圈首束采集和实际送达时刻，按 20 ms 栅格给出 |
| units、direction | 每圈 720 个 uint16 距离，单位 2 mm，0 为缺测。标量 ±1 表示逐束扫描次序，0 表示同时采集参考 |

禁止把未来回波提前交给控制器。实测接入前仍需核对坐标轴、传感器外参、遮挡、时钟同步、回波分布与定位可靠性。
