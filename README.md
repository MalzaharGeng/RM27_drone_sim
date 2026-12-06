# RM27 无人机导航仿真

在 Gazebo 的 RMUC 场地中验证 Harrier 的起飞、视觉惯性定位、Offboard 航线和降落。独立审计使用 PX4 ULog、控制事件和 Gazebo 真值；导航控制不读取真值。

| 项目 | 当前结论 | 入口 |
| --- | --- | --- |
| H 台出库、板前悬停和降落 | 单程基线 r03 通过，落点水平误差 19.03 cm | [运行手册](experiments/hpad_joint_20261123/outbound_sitl/README.md) · [验收](docs/verification/hpad_outbound_20261130/README.md) |
| H 台独立嵌套 Tag 精降 | 2026-12-05 通过，落点水平误差约 2.17 mm | [精降记录](docs/verification/f04_20261207/README.md) |
| 同图复飞、返航与停桨 | f04 候选。完整链路无动力预检通过；公开证据未确认有动力全流程通过 | [候选入口](experiments/hpad_joint_20261123/relaunch_sitl_20261130/README.md) |
| ToF 高度辅助 | 测距和盲区回放通过；带 ToF 的两轮整机预检超时 | [结果与原始证据](docs/verification/f04_20261207/README.md) |

新检出先跑[离线复验](docs/OPERATIONS.md)，再准备已冻结的仿真环境。工程训练按“审计旧日志 → 无动力预检 → 独立精降 → 全流程”的顺序进行。[研究方法](docs/EXPERIMENTS.md)说明如何冻结输入、选择指标和判断失败。

![Gazebo 中的 Harrier 机库和 AprilTag](docs/images/harrier_hangar_tags.png)

- [系统结构](docs/ARCHITECTURE.md)：场景、VIO、PX4 和任务控制的边界。
- [运行记录](docs/verification/README.md)：区分原始日志、独立审计和历史结论。
- [历史资料](docs/history/README.md)：D435i、旧 VIO 接口、场地构建与早期试验。
