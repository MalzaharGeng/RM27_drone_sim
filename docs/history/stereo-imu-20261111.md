# 双目惯性链路迁移（2026-11-11）

仿真从纯双目位姿注入改为 ORB-SLAM3 的 `IMU_STEREO` 和 Px4Bridge。Gazebo 双目与 IMU 对齐后输出外部视觉和真实导航健康状态，用于检验与机载路径一致的估计接口。D435i 仿真配置属于迁移前的对照。

[整理前的完整记录](https://github.com/MalzaharGeng/RM27_drone_sim/blob/f540061aa20f58c3221206762e25d13da22a9fa5/docs/REAL_ALGO_SIM_PLATFORM_20261111.md)保留原始命令、参数和判断过程。
