# v2.3.0：位置接管后辅助双目 5 Hz（2026-12-19）

[版本台账](../../VERSIONS.md) · [构建与复跑](../../../experiments/hpad_joint_20261123/relaunch_sitl_20261130/vio_light/README.md#v230-接管后辅助双目-5-hz)

本机 WSL PX4/Gazebo SITL，a09/b04、组合航线、Tag 和 ToF 开启，Viewer 和原始内录关闭。全速对照 bootstrap0_ab01、5 Hz 候选 bootstrap5_ab03 均通过匹配无动力审计及有动力整轮。候选启动时辅助双目约 30.3 Hz；ULog 确认 PX4 进入位置控制，随后去程实测辅助双目 5.0 Hz。主 VIO 保持原频率。

| 接管至任务结束 | 全速对照 | v2.3.0 |
| --- | ---: | ---: |
| 整套 SITL 平均 CPU（电脑逻辑核当量） | 14.16 | 10.91（−23%） |
| 辅助双目平均 CPU（电脑逻辑核当量） | 5.04 | 1.09（−78%） |
| 整套进程内存中位数（PSS） | 7,000 MiB | 6,529 MiB |
| PX4 水平视觉融合频率（主机时间估计） | 19.73 Hz | 20.31 Hz |
| 最大融合断档（主机时间估计） | 147 ms | 132 ms |

5 Hz 轮同图复飞、掉头、返航、Tag 交接、ToF 两阶段及正常停桨均通过，H 台水平误差 2.06 mm。本对照只比较电脑 SITL 的运行记录，不作为 ARM 板的性能数据。根据操作者提供的信息，操作失误轮 bootstrap5_ab02 不纳入这组统计；其原审计保存在本机。

- [CPU／内存 A/B 汇总](comparison.json)
- [5 Hz 整轮审计](bootstrap5_ab03/continuous_audit.json) · [无动力审计](bootstrap5_ab03/flight_audit.json) · [融合与定位](bootstrap5_ab03/vio_fusion.json) · [辅助双目频率](bootstrap5_ab03/stereo_rate.json)
- [全速整轮审计](bootstrap0_ab01/continuous_audit.json) · [无动力审计](bootstrap0_ab01/flight_audit.json) · [融合与定位](bootstrap0_ab01/vio_fusion.json)
- [原始记录包（四轮）](record.tar.gz) · [归档校验](SHA256SUMS)

记录包含匹配无动力和有动力的 ULog、真值、控制日志、场景及构建清单。这里的整轮成绩来自上述原始验收轮；仓库安装器把通过轮的限频、交接和 PX4 参数配置复现到新运行目录。
