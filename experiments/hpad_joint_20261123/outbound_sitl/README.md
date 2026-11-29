# RM27 双面场景：单程悬停和计划降落

这是 Ubuntu-26.04 WSL 的 PX4 SITL 单程基线。H 台自动起飞，完成视觉惯性定位初始化，经上次跑通的走廊到固定棋盘格前悬停，在前方地面完成计划降落并解除武装，随后退出。板面是仿真场景标志；到点使用 PX4 融合位置与固定航线。没有二次解锁或返航状态。

运行前按 [冻结输入](FROZEN_INPUTS.md) 准备本地 WSL 环境。公共仓库不保存本机二进制和原始日志。

在 WSL 内运行：

```bash
cd ~/drone_sim/experiments/hpad_joint_20261123
bash outbound_sitl/launch.sh --check
bash outbound_sitl/launch.sh auto_kf_dual_outbound_my01
```

用新的、以 `auto_kf_dual_outbound_` 开头的名称。运行结束看`outbound_sitl/runs/<轮次>/` 的 `outbound_audit.json`；只有其中 `verdict: PASS` 才是单程通过。入口也以该审计为退出状态。原运行器继续输出 `check.txt`，它用旧的 5 米或降落回机库口径，不能代替单程判据。

如需调整参数，复制 [profile.json](profile.json)，改完把新文件作为第二个参数：

```bash
cp outbound_sitl/profile.json my_outbound.json
bash outbound_sitl/launch.sh --check my_outbound.json
bash outbound_sitl/launch.sh auto_kf_dual_outbound_my02 my_outbound.json
```

| 配置 | 用途 |
| --- | --- |
| `route` | 下移位置、前/右/下位移、速度、悬停时间与用于核验的世界坐标、地面高度区间。航线位移以 Offboard 接管时的本地坐标为原点；`hover_enu_m` 是审计用的独立坐标。 |
| `startup` | 预检、起飞高度、惯性初始化激励和等待时长、稳定观察时长、整轮采集上限。 |
| `display` | 是否打开独立 Gazebo 观察窗口及其帧率。关闭观察窗口仍会保留仿真服务器、相机和 SLAM 窗口。 |

`startup.tag_brake=false` 是新单程默认：VIO 就绪后，飞控确认 Position 模式并自行刹停；低速、定位有效和出库检查都通过后才允许进入 Offboard。Tag 仍用于起飞时确认离台、激励阶段约束和建立 H 台与本地坐标的对应；它不再驱动这一段刹停。`true` 仅用于与旧试次对照。

`dwell_sim_s=3.15` 是进入位置/速度容差后，在仿真时钟上连续确认到点的时间；`completion_hold_s=2` 是到点事件之后、切到计划降落之前的额外等待，使用飞手的单调时钟。两者在 39000 轮同时存在。缩短其中之一会影响悬停定义。

`baseline.sha256` 固定了场景 SDF、完整双面场地资产、Tag、飞行模型、关键飞控/VIO 程序与参数。检查失败须核实差异，不能直接更新哈希代替复验。每轮落盘实际配置、源码指纹、依赖清单和原始日志。独立监督的净空门槛保持预警 2.0 m、停止 1.2 m；其真值不输入导航。临时文件、运行目录和旧实验都不需要提交。


故障排查分支保留了 r03 的默认 profile。可通过同一个入口试用修复配置：等待 VIO 时限制近台漂移，起飞爬升通过后使用已有 H 台水平参考执行同一条路线，末端速度稳定后再开始悬停计时。Tag 刹停配置仍为 false，默认配置不会启用这些改动。

```bash
bash outbound_sitl/launch.sh auto_kf_dual_outbound_trial01 outbound_sitl/profile_pad_reference.json
```

运行结果及复验边界见 [H 台等待与航线参考复核](REPAIR_20261130.md)。

验收依据来自 PX4 原始日志、Gazebo 真值以及飞手和监督日志：首次解锁及离地、视觉惯性初始化、一次受控 Offboard、板前到点及悬停、计划接管降落、接地后解除武装、无监督报警以及进程清理。真值悬停要求离测量目标不超过 0.55 m、高度差不超过 0.30 m、速度不超过 0.20 m/s，具有连续证据；落点也要求进入 0.55 m 半径。用 `--historical-prefix` 检查旧往返日志的前半程时，结果单列为 `PREFIX_PASS`，不会算作新入口的实飞复验。

```bash
cd outbound_sitl
python3 -B -m unittest -v test_baseline.py
```
