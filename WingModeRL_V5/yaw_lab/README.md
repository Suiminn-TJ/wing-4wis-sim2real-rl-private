# V5 航向偏差实验

## 从本机打开

- **双击「启动航向实验.cmd」**。加载后进入 [逐次复盘](http://127.0.0.1:8766/yaw_lab/analysis.html)，从右上角进入独立的仿真工作台。窗口内按 Ctrl+C 退出。
- 直接用 Edge 打开 `analysis.html` 可离线看 30 个初态、8 种方案的同步曲线。滚到试次库可查主实验及补充实验的全部指标。三维回放和自绘任务需要本地服务。
- [10 米直线，第 3～7 米朝右](movies/p1.mp4) · [相同 80 ms 定位延迟对照](movies/lag.mp4)。两段都取归档的 MuJoCo 关节和轮速，2 倍速，判定依据为 1 ms 原始数据。
- 试运行可先选 P1、初态 810001、航向偏差 3°。改为「原版」「F」「S」各跑一次。P3 还可选择独立预标定。标定会在另一条直道上独立运行，时间单列。个人试验只存本目录 `personal/`，不会写进正式评估。

## 复现

在 Windows PowerShell 打开本机已有的 WSL 环境。以下脚本自动加载原来的 `~/wing_corridor_20261218/env.sh`、冻结的 V4、走廊和 V5 代码。无 ROS 或真实底盘控制。

```powershell
wsl.exe -d WingModeRL-22.04 -u wingrl --cd /mnt/f/Sim2Real/WingModeRL_V5
```

```bash
bash yaw_lab/run.sh test -v
bash yaw_lab/run.sh desk --port 8766
# 在另一个终端运行单场景，或用 JSON 路径替换 P1
bash yaw_lab/run.sh one P1 --variant F --profile yaw_deg_3 --seed 810001 --movie
bash yaw_lab/run.sh one P1 --variant S --profile yaw3_pose80 --seed 810001
bash yaw_lab/run.sh one P10_957418 --variant S --profile yaw_deg_3 --seed 991401
# 指定全新目录避免覆盖。此处用相同的仿真传感器种子保持偏差一致
tag=$(date +%Y%m%d_%H%M%S)
bash yaw_lab/run.sh one CalLine --variant C --profile yaw_deg_3 --seed 810001 --out personal/cal_$tag --save-calibration
bash yaw_lab/run.sh one P3 --variant Fwarm --profile yaw_deg_3 --seed 810001 --calibration personal/cal_$tag/calibration.json
```

单任务命令中的 ± 方向由既有扰动发生器决定。正式 `session3` 和 `new3` 使用按会话独立固定的偏差符号，不能只靠相同初态和 `yaw_deg_3` 重建。复核这些数据用下列登记实验入口。脚本只对缺失的登记试次运行仿真，对已存在记录做校验。完整重算可复制本目录的源码和两套 `spec` 到同级新目录，在新目录运行同名脚本，保留原结果。勿在现有目录重新执行封存步骤。

```bash
bash yaw_lab/run.sh audit
bash yaw_lab/run.sh study --check --workers 4
bash yaw_lab/run.sh study --workers 8
bash yaw_lab/run.sh check --workers 5
bash yaw_lab/run.sh supplement --workers 8
bash yaw_lab/run.sh supplement --action check --workers 5
bash yaw_lab/run.sh compare
bash yaw_lab/run.sh view
bash yaw_lab/run.sh one --demo p1
bash yaw_lab/run.sh one --demo lag
```

复核现有清单请在重绘、重建前使用 `(cd yaw_lab && sha256sum --quiet -c SHA256SUMS)`。重新运行后的性能计时及媒体编码字节可能不同。保存主实验最初版本的 `spec/lock.json` 和补充实验 `followup/spec/lock.json`。开发用的原始临时包可通过 `bash yaw_lab/run.sh pilot raw base` 重建，接着用 `bash yaw_lab/run.sh lag` 计算指令滞后。

## 读数口径

- 主实验 1,620 条含新运行 1,530 条与校验后直接引用的 90 条旧对照。原版 3° 下的 30 次已逐次物理重跑。补充实验另运行 465 次，配对复用 165 条，不重复计数。[逐次复核](evidence/yaw3_original.csv) · [事件窗口](evidence/windows.csv) · [原版与七个变体](evidence/replication.csv) · [配对差异](evidence/paired.csv) · [补充明细](evidence/sync_trials.csv) · [补充配对](evidence/sync_paired.csv)。
- `A` 为法向抗饱和积分，`B` 为速度扰动观测，`Cdir` 只补偿平移，`Ccmd` 用滞后指令替代轮速，`C` 用轮速和定位位移估计航向偏差，`smooth` 单独平滑跟踪反馈，`F` 合并 C 和跟踪平滑，`Fwarm` 加独立预标定。`S` 按独立时间戳回查轮速与陀螺仪区间，在短时降速时保持有效历史。
- [估计器](heading.py) 只接收时间戳、定位、四轮换算的车体系速度与角速度。`S` 需轮速和陀螺仪同步，传输时间未知或抖动时不得照搬。传感仿真中位置修正约 10 Hz，轮速 50 Hz，首次拟合至少 0.45 m 位移。公共航向参与坐标变换、航向反馈和原保护。平滑后的姿态只进跟踪器，未平滑的公共姿态用于保护和推进。
- 新增扰动均为机制试验。坐标系共同偏转绕起点施加，9 s 跳变将偏差符号反转，缓变在 6～16 s 衰减。超龄停机仍记任务失败。保护触发后没有交权证据的记录不能当作安全停车。69 mm 属预测保护参考，53 mm 为真值预停线，50 mm 为底线。
- [直道诊断](evidence/steadystate.csv) 取第 4～6 米。[净空拆分](evidence/gap_decomposition.csv) 在真实最窄窗口末帧，先替换定位坐标、再替换航向。该顺序下的静态差额只作敏感性诊断。横向诊断按有序折线，忽略航向门限。正式判分调用原始判据并核对插值进出区间。
- [起步约束](evidence/from_start.csv) · [原地转身入区](evidence/pivot_entry.csv) · [指令估计超时末 5 秒](evidence/cmd_timeout.csv)。区间统计按相同路线和初态配对重采样 10,000 次，共用初态种子整体抽取，未知路线再按整条路线抽取。运动品质只取双通过配对。原始 30、第一批 150、补充 150 分开看。补充回归含已经发现的问题路线。
- `runs/<阶段>` 和 `followup/runs/<阶段>` 保存原始数据。`study.read_data` 会按校验值加载复用的历史数组和新增字段，需保留上级目录。成功试次中未用到的 270 维向量可省略。`check.py` 从原始输入重放估计器，核对偏差、动作掩码、初态和全程判分。
- 新模拟任务和标定只用于开发机。位置与朝向共同旋转、固定侧滑或雷达安装偏角无法从轮速与定位位移单独分辨。未进行训练、实车性能测量或板端验证。
