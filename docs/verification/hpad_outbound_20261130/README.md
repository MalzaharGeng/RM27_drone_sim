# H 台单程验收 · 2026-11-30

| 配置 | 审计 | 额外悬停 | 落点水平误差 |
| --- | --- | ---: | ---: |
| r03 默认 | [通过](r03.json) | 2.003 秒 | 0.1903 米 |
| 修复配置，padreference04 | [通过](padreference04.json) | 2.005 秒 | 0.0268 米 |

基线和候选均在本地完整双面场景中完成起飞、VIO 初始化、板前悬停、计划落地和解除武装。修复配置还有两轮失败，分别触发离台确认、遥控状态超时。默认配置保留 r03。

[运行入口](../../../experiments/hpad_joint_20261123/outbound_sitl/README.md) · [完整复验记录](../../../experiments/hpad_joint_20261123/outbound_sitl/REPAIR_20261130.md)
