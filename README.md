# RM27 无人机导航仿真

在 Gazebo 的 RMUC 场地中验证 Harrier 从 H 台起飞、视觉惯性定位、沿航线飞行和计划降落。项目分两条验证路线：**已验收的单程**用于回归训练；**f04 连续任务**用于研究板前停桨后如何保留 VIO 地图、复飞并精确返回 H 台。

![Gazebo 中的 Harrier、H 台与 AprilTag](docs/images/harrier_hangar_tags.png)

## 当前验收进度

| 验证对象 | 实测结果 | 证据 |
| --- | --- | --- |
| 默认单程 r03 | 通过。H 台起飞、VIO 初始化、板前悬停、计划降落和解武；额外悬停 2.003 s，板前落点水平误差 19.03 cm | [单程验收与原始记录](docs/verification/hpad_outbound_20261130/README.md) |
| 单程近台参考候选 padreference04 | 通过。板前落点水平误差 2.68 cm；同组另两轮因离台确认和遥控状态超时退出，默认仍用 r03 | [候选审计](docs/verification/hpad_outbound_20261130/padreference04.json) |
| 独立嵌套 AprilTag 精降 | 通过。2026-12-05 从 H 台附近开始独立测试，落点水平误差约 2.17 mm，并确认正常接地解武 | [精降审计](docs/verification/f04_20261207/runs/direct_f04_continuous_live_20261205_nested_tag_01/continuous_audit.json) |
| f04 连续任务 | 原配置无动力预检通过：进入并释放 Offboard，3,193 组四路电机输出全零。有动力全流程尚未通过验收 | [预检与全流程记录](docs/verification/f04_20261207/README.md) |
| ToF 高度辅助 | 30 cm 和 50 cm 台架测距合格，回放剔除 22 条盲区误读。两轮整机都收到测距，但 VIO 预检超时，有动力闭环待验证 | [测距与预检记录](docs/verification/f04_20261207/README.md) |

单程表里的误差以**板前计划落点**为基准，独立精降以 **H 台目标点**为基准。两组结果对应不同场景和任务，分别验收。表中的飞行结果均来自 SITL。

## 飞机怎样定位和返航

1. **定位与控制：** Gazebo 生成双目图像和 IMU 数据，ORB-SLAM3 估计本地位姿。PX4 融合外部视觉位置，执行 Offboard 设定值并反馈模式、定位和接地状态。Gazebo 真值只进入独立审计。
2. **板前停桨与复飞：** f04 在计划降落后保持 VIO 进程与原地图，释放旧 Offboard。接地、静止和同一定位参考重新确认后，才建立下一段 Offboard 权限，垂直复飞并掉头。
3. **H 台引导与精降：** 返航近台由前视 Tag 引导，下视 Tag 接手横向对中并建立接触高度参考。近地看不全 Tag 时沿用已锁定的参考，继续检查 PX4 融合高度和横漂；接地和解武由 PX4 确认。
4. **ToF 的作用：** 下视 ToF 量的是到下方表面的距离。同一表面上的有效读数可以辅助复飞和末段下降；跨台边、进入盲区或数据过期时回到原高度估计。仿真默认关闭该选项。

坐标、传感器职责及对应源码见[系统结构](docs/ARCHITECTURE.md)；相机、Tag 和模型配置见[Harrier 机库](docs/HARRIER_HANGAR.md)。

## 从离线复验开始

在 Linux 或 WSL 的仓库根目录运行。离线源码测试使用 Python、NumPy 和 OpenCV；复算 PX4 日志还需 pyulog。安装与版本说明见[运行手册](docs/OPERATIONS.md)。

~~~bash
python3 -B -m unittest discover -s tests
(cd experiments/hpad_joint_20261123/outbound_sitl && python3 -B -m unittest)
(cd experiments/hpad_joint_20261123/relaunch_sitl_20261130 && python3 -B -m unittest)
~~~

f04 测试随仓库提供路线、相机图像和测距样本。加载完整仿真环境可执行全部 128 项；离线环境会跳过三项依赖 ROS/PX4/Gazebo 消息的测试。单程测试中依赖本机历史构建或素材的用例也会标记为跳过。

## 在 SITL 中复跑

验收环境为 WSL Ubuntu 26.04、ROS 2 Lyrical、Gazebo Jetty 10.5、PX4 SITL、Micro XRCE Agent 和 AprilTag。先按[冻结输入](experiments/hpad_joint_20261123/outbound_sitl/FROZEN_INPUTS.md)准备 ORB-SLAM3、飞控构建和场景素材；仓库提供源码和样本，本机二进制及大型生成网格需单独准备。

从已通过的 r03 开始：

~~~bash
cd experiments/hpad_joint_20261123
bash outbound_sitl/launch.sh --check
bash outbound_sitl/launch.sh auto_kf_dual_outbound_training01
~~~

`--check` 校验单程配置与输入。正式运行后查看 `outbound_sitl/runs/<轮次>/outbound_audit.json` 的 `verdict`。如要继续研究精降或返航，使用 [f04 入口](experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md)，按无动力预检、独立精降、完整任务的顺序验证。f04 的 `--check` 会实际启动仿真检查 Offboard，但不发送 ARM。

## 查结果、复算和新增试验

[验收目录](docs/verification/README.md)保留原审计结论、189 个 f04 运行与试验目录的索引，以及 8 轮可下载的代表性原始数据。下载相应记录包，按目录内的 SHA-256 清单校验，再按[单程复审](docs/verification/hpad_outbound_20261130/README.md)或[精降复审](docs/verification/f04_20261207/README.md)重跑审计。独立审计读取 PX4 ULog、过程事件和 Gazebo 真值，因此可以区分正常停桨、保护落地和未完成任务。

新增试验先固定场景、控制版本和阈值，再做对照。保存运行号、实际参数、首个失败状态和证据路径；调整定位或高度策略时，先用旧日志复现问题，再跑新的仿真。试验设计与验收口径见[研究与工程训练](docs/EXPERIMENTS.md)。

| 目录 | 内容 |
| --- | --- |
| [rm27_sim/](rm27_sim) | 场地、Harrier 模型、相机和 AprilTag 资产 |
| [experiments/](experiments) | 单程和 f04 的运行入口、控制器、配置与测试 |
| [docs/](docs) | 环境、系统结构、工程训练及验收 |
| [PX4-Autopilot/](PX4-Autopilot) | 固定版本的 PX4 源码；[构建方法](docs/PX4_SOURCE.md) |
| [docs/history/](docs/history) | D435i、早期 VIO 与场地制作记录 |
