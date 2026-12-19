# RM27 无人机导航仿真

本项目在 Gazebo 的 RMUC 场地中验证 Harrier 的视觉惯性定位、Offboard 航线控制和自主降落。单程基线覆盖 **H 台起飞 → VIO 初始化 → 板前悬停 → 计划降落与停桨**。f04 在同一 ToF 配置下两轮完整通过，覆盖板前停桨、同图复飞、掉头、返航和 H 台精降。

![Gazebo 中的 Harrier、H 台与 AprilTag](docs/images/harrier_hangar_tags.png)

## 无人机配置

| 部件 | 型号或配置 | 用途 |
| --- | --- | --- |
| 机体 | Drone-Harrier 四旋翼 | Gazebo 使用 `drone_harrier` 模型 |
| 飞控与电调 | 微空 MicoAir 743 V2 AIO 35A | PX4 飞控及电机输出 |
| 机载计算 | 香橙派 CM5，RK3588S，4 GB 内存、32 GB 存储 | 机载视觉与任务计算 |
| 动力 | 4 × T-MOTOR 1204 6500 KV，1816 螺旋桨 | 实机动力选型 |
| 前视双目 | DECXIN 成品双目 | 双目惯性定位；仿真每路 960 × 720、30 Hz，基线 50 mm |
| 下视相机 | OV9281 灰度全局快门，1280 × 800，目标 120 Hz | 下视 AprilTag 观测；仿真已接入，实物装机待验证 |
| 下视测距 | ToF，直接接入 PX4 | 提供到下方表面的距离；SITL 用于复飞与 H 台末段高度辅助 |

仿真使用 Harrier 的外形与传感器布局，PX4 SITL 采用 `gz_x500_mono_cam` 机型参数。质量、惯量和动力参数沿用 X500 仿真配置，未按实机标定。详见[硬件与模型说明](rm27_sim/models/drone_harrier/README_HARDWARE.md)和[配置清单](rm27_sim/models/drone_harrier/hardware.json)。

## 验证结果

| 验证对象 | 实测结果 | 证据 |
| --- | --- | --- |
| 默认单程 r03 | 通过。H 台起飞、VIO 初始化、板前悬停、计划降落和解武；额外悬停 2.003 s，板前落点水平误差 19.03 cm | [单程验收与原始记录](docs/verification/hpad_outbound_20261130/README.md) |
| 单程近台参考候选 padreference04 | 通过。板前落点水平误差 2.68 cm；同组另两轮因离台确认和遥控状态超时退出，默认仍用 r03 | [候选审计](docs/verification/hpad_outbound_20261130/padreference04.json) |
| 独立嵌套 AprilTag 精降 | 通过。2026-12-05 从 H 台附近开始独立测试，落点水平误差约 2.17 mm，并确认正常接地解武 | [精降审计](docs/verification/f04_20261207/runs/direct_f04_continuous_live_20261205_nested_tag_01/continuous_audit.json) |
| f04 连续任务 | 同配置两轮独立审计均为 `PASS`。H 台水平误差分别为 1.36 mm、1.51 mm，垂向误差均为 −2.00 mm | [两轮审计与原始记录](docs/verification/f04_20261208/README.md) |
| f04 组合航线（显式启用） | 两轮匹配无动力和有动力整轮通过；去程阶段到板前 36.56–36.62 s，正式返航到下视确认 38.38–38.64 s，H 台误差 1.21 / 3.07 mm | [配置、计时与复算](docs/verification/f04_20261215_combined/README.md) |
| ToF 高度辅助 | 首轮复飞 / H 台末段有 93 / 12 个不同测距帧改变垂向指令，冷启动复验为 74 / 22 帧 | [ToF 与停桨记录](docs/verification/f04_20261208/README.md) |

板前落点误差以单程计划落点为基准，H 台误差以台上目标点为基准。f04 基线含一次同配置独立冷启动复验，结果均来自 PX4/Gazebo SITL。

## 任务接入状态

| 任务 | 接入状态 | 当前验证范围 |
| --- | --- | --- |
| 对方基地装甲板撞击及接触后自稳、悬停 | 尚未接入 | 现有单程验证板前悬停、计划降落和停桨，未验证撞击后的姿态恢复或悬停 |
| 我方基地移动装甲板与飞镖拦截 | 尚未接入 | 现有流程使用固定场景和静态 Tag，未集成移动装甲板任务或飞镖拦截场景 |

## 定位、复飞与精降的衔接

- **定位与控制。** Gazebo 提供双目图像和 IMU 数据，ORB-SLAM3 估计本地位姿，PX4 融合外部视觉并执行 Offboard 设定值。Gazebo 真值单独记录，用于审计。
- **停桨与复飞。** f04 在板前停桨后保留 VIO 进程和原地图，释放旧 Offboard。确认接地、静止且定位参考一致后，重新取得控制权限，垂直复飞并在空中掉头。
- **Tag 引导与接地。** 前视 Tag 引导进近，下视 Tag 用于对中和建立接触高度基准。近地 Tag 出画时沿用锁定参考，继续检查融合高度和横漂。PX4 确认接地后才执行正常解武。
- **ToF 高度修正。** 板前地面和 H 台面分别建立测距基准。符合条件的测距辅助复飞和末段下降，去程沿用 PX4 融合高度。跨台边、进入盲区或数据过期时，回退到原高度控制。仿真默认关闭 ToF 辅助。

[系统结构与源码索引](docs/ARCHITECTURE.md) · [Harrier 模型、相机与 Tag 坐标](docs/HARRIER_HANGAR.md)

## VIO 减负与本机调试

a09/b04 是 f04 组合航线的可选配置。关闭 Viewer 的 a09 在本机 SITL 的去程、掉头和返航中，VIO 平均 CPU 降 **16.9%**，常驻内存中位数从 **1,213 降至 900 MiB**，PX4 水平视觉融合从 **18.64 升至 19.80 Hz**。默认验收配置仍为 a07/b04。

[准备 a09、无头／Viewer 启动、终端位置与阶段监视](experiments/hpad_joint_20261123/relaunch_sitl_20261130/vio_light/README.md) · [负载统计与通过／失败轮次](docs/verification/f04_20261216_vio_light/README.md)

**v2.3.0 可选基线：** PX4 确认位置接管后，辅助双目从全速降到 **5 Hz**，主 VIO 不限频。接管至任务结束，整套 SITL 平均 CPU 从 **14.16 降至 10.91 个电脑逻辑核当量（−23%）**，候选与全速对照均完成整轮。见[构建与启动](experiments/hpad_joint_20261123/relaunch_sitl_20261130/vio_light/README.md#v230-接管后辅助双目-5-hz)、[验收证据](docs/verification/f04_20261219_bootstrap5/README.md)与[历史版本台账](docs/VERSIONS.md)。

## 离线测试与回放

在 Linux 或 WSL 的仓库根目录运行。离线源码测试使用 Python、NumPy 和 OpenCV；复算 PX4 日志还需 pyulog。安装与版本说明见[运行手册](docs/OPERATIONS.md)。

~~~bash
python3 -B -m unittest discover -s tests
(cd experiments/hpad_joint_20261123/outbound_sitl && python3 -B -m unittest)
(cd experiments/hpad_joint_20261123/relaunch_sitl_20261130 && python3 -B -m unittest)
~~~

f04 测试随仓库提供路线、相机图像和测距样本。加载完整仿真环境可执行全部 138 项；离线环境会跳过三项依赖 ROS/PX4/Gazebo 消息的测试。单程测试中依赖本机历史构建或素材的用例也会标记为跳过。

## 单程 SITL 复现

验收环境为 WSL Ubuntu 26.04、ROS 2 Lyrical、Gazebo Jetty 10.5、PX4 SITL、Micro XRCE Agent 和 AprilTag。先按[冻结输入](experiments/hpad_joint_20261123/outbound_sitl/FROZEN_INPUTS.md)准备 ORB-SLAM3、飞控构建和场景素材；仓库提供源码和样本，本机二进制及大型生成网格需单独准备。

从已通过的 r03 开始：

~~~bash
cd experiments/hpad_joint_20261123
bash outbound_sitl/launch.sh --check
bash outbound_sitl/launch.sh auto_kf_dual_outbound_training01
~~~

`--check` 校验单程配置与输入。正式运行后查看 `outbound_sitl/runs/<轮次>/outbound_audit.json` 的 `verdict`。如要继续研究精降或返航，使用 [f04 入口](experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md)，按无动力预检、独立精降、完整任务的顺序验证。f04 的 `--check` 会实际启动仿真检查 Offboard，但不发送 ARM。

## 证据归档与复审

[验收目录](docs/verification/README.md)保留按批次归档的审计结论、运行索引与原始记录。按目录内的 SHA-256 清单校验，再按[单程复审](docs/verification/hpad_outbound_20261130/README.md)或 [f04 整轮复审](docs/verification/f04_20261208/README.md)重跑审计。独立审计读取 PX4 ULog、过程事件和 Gazebo 真值，因此可以区分正常停桨、保护落地和未完成任务。

新增试验先固定场景、控制版本和阈值，再做对照。保存运行号、实际参数、首个失败状态和证据路径；调整定位或高度策略时，先用旧日志复现问题，再跑新的仿真。试验设计与验收口径见[研究与工程训练](docs/EXPERIMENTS.md)。

| 目录 | 内容 |
| --- | --- |
| [rm27_sim/](rm27_sim) | 场地、Harrier 模型、相机和 AprilTag 资产 |
| [experiments/](experiments) | 单程和 f04 的运行入口、控制器、配置与测试 |
| [docs/](docs) | 环境、系统结构、工程训练及验收 |
| [PX4-Autopilot/](PX4-Autopilot) | 固定版本的 PX4 源码；[构建方法](docs/PX4_SOURCE.md) |
| [docs/history/](docs/history) | D435i、早期 VIO 与场地制作记录 |
