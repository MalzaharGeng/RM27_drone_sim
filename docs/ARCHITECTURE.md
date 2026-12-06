# RM27 仿真系统结构

Gazebo 提供场景、机体和传感器；ORB-SLAM3 用双目与 IMU 估计位姿；PX4 融合外部视觉位置并执行模式切换和控制；任务程序依据飞控反馈推进任务。Gazebo 真值走一条独立记录链，仅供评估。

| 层 | 路径 | 职责 |
| --- | --- | --- |
| 场景与机体 | [rm27_sim](../rm27_sim)、[机库场景](../experiments/hpad_joint_20261123/hangar_front_tag) | Harrier 机身、相机、碰撞、H 台与场地 Tag |
| 固件 | [PX4-Autopilot](../PX4-Autopilot) | 模式、估计、位置控制和接地；版本见[源码清单](PX4_SOURCE_MANIFEST.json) |
| VIO | [ORB_SLAM3](https://github.com/MalzaharGeng/ORB_SLAM3)、[仿真节点](../experiments/hpad_joint_20261123/viewer_fresh_20261126/node_src) | 对齐图像与 IMU、跟踪地图、发布外部视觉反馈 |
| 单程控制 | [outbound_sitl](../experiments/hpad_joint_20261123/outbound_sitl) | H 台起飞、板前悬停、计划降落与解武 |
| 连续任务候选 | [f04](../experiments/hpad_joint_20261123/relaunch_sitl_20261130) | 保持 VIO 实例和地图，处理复飞、掉头、返航、Tag 交接和 H 台精降 |
| 评估 | [verification](verification) | 冻结输入、原始记录、独立审计与量化结果 |

H 台 Tag 把本地 NED 参考与场地 ENU 对齐。前视 Tag 用于返航近台引导，下视 Tag 用于对中和接触高度基准。近地看不全 Tag 时沿用已经锁定的参考，接地与解武由 PX4 状态确认。

ToF 候选把量程有效且光斑落在同一表面的斜距投影为高度差。板前地面与 H 台面使用不同锚点，融合不改变 VIO 地图原点或 PX4 高度源。详见[候选运行入口](../experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md)。
