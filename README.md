# WingModeRL V5 · 走廊巡检仿真

本分支在 V4 基线 `70c6c5f` 上增加 [WingModeRL_V5](WingModeRL_V5/)。可以手绘路线、指定设备朝向，查看车身运动、墙面定位和停车交权。当前冻结控制器为 **V5-OMNI**，仅用于仿真。

[冻结清单](WingModeRL_V5/wall_lab/冻结清单.md) · [手绘工作台说明](WingModeRL_V5/README.md) · [巡检演示](WingModeRL_V5/wall_lab/movies/inspection.mp4) · [失败记录](WingModeRL_V5/wall_lab/frozen/failures.csv) · [走廊录包接口](WingModeRL_V5/wall_lab/offline/接口说明.md)

## 参与开发

```bash
git clone --branch V5 --single-branch --depth 1 https://github.com/Suiminn-TJ/wing-4wis-sim2real-rl-private.git
cd wing-4wis-sim2real-rl-private/WingModeRL_V5
git switch -c dev/my-change
```

提交改动时请将 Pull Request 的目标分支选为 `V5`。没有写入权限的开发者可先 Fork，再克隆自己的副本。建议把新实验保存在独立目录，保留冻结结果及原始清单。

| 入口 | 用途 |
| --- | --- |
| [src](WingModeRL_V5/src/) 和 [tests](WingModeRL_V5/tests/) | 手绘任务、规划、控制及测试 |
| [wall_lab](WingModeRL_V5/wall_lab/) | 墙面校正、仿真工作台和控制器测试 |
| [wall_lab/frozen](WingModeRL_V5/wall_lab/frozen/) | 默认配置、逐次记录、成对比较和反例 |
| [examples](WingModeRL_V5/examples/) | JSON 与 CSV 任务示例 |

下载后可直接在浏览器打开 `WingModeRL_V5/index.html` 查看历史回放。运行新的 MuJoCo 仿真需要原有 WSL 环境、独立的 V4 检出、走廊实验依赖、原生库和权重，详见[原机环境](WingModeRL_V5/README.md#在原机运行)和[版本记录](WingModeRL_V5/protocol/environment.json)。原机可用 `启动仿真.cmd` 进入 8767 端口的工作台。

## 冻结评测与轨迹

V5-OMNI 在两批新路线中通过 290/300 次，10 次失败均为墙面失锁。另有核心回归 40/40。结果只适用于该仿真协议。

Git 中保留源码、测试、任务、实验回执、统计、视频和校验清单。完整冻结评测所引用的 600 份轨迹见 [V5-OMNI 附件](https://github.com/Suiminn-TJ/wing-4wis-sim2real-rl-private/releases/tag/v5-omni)。下载两个 ZIP，在 `WingModeRL_V5` 目录下解压，保留包内 `wall_lab/` 层级。用 Python 3 运行以下校验。

```bash
python -B wall_lab/verify_bundle.py --quick
```

该命令检查冻结记录、轨迹路径、源文件和配置。三个原始 SHA256SUMS 还覆盖了早期实验的 23,003 份轨迹，这些批量输出保留在原机。无参数的全量核验需要原机完整数据。

## V4 历史基线



<!-- v4-demo-preview -->
![机翼巡检仿真预览](artifacts/v4-demo-videos/demo_preview.gif)

[W4 极端工况分屏](artifacts/v4-demo-videos/demo_w4_side_by_side.mp4) · [W5 侧方泊车分屏](artifacts/v4-demo-videos/demo_w5_parallel_dock.mp4) · [原生 3D 机翼巡检](artifacts/v4-demo-videos/demo_wing_3d_sim2sim.mp4) · [V4 基准与验收](docs/v4_final_benchmark.md)
<!-- /v4-demo-preview -->

