# H 台单程验收（2026-11-30）

默认 r03 和近台参考候选 padreference04 分别通过。r03 的额外悬停为 2.003 s、落点误差 19.03 cm；padreference04 为 2.005 s 和 2.68 cm。候选另有两轮退出，原因是离台确认和遥控状态超时。默认仍用 r03。

[r03 审计](r03.json) · [r03 原始记录](r03.tar.gz) · [候选审计](padreference04.json) · [候选原始记录](padreference04.tar.gz) · [校验值](SHA256SUMS) · [单程入口](../../../experiments/hpad_joint_20261123/outbound_sitl/README.md)

[完整试验记录](https://github.com/MalzaharGeng/RM27_drone_sim/blob/f540061aa20f58c3221206762e25d13da22a9fa5/docs/verification/hpad_outbound_20261130/README.md)保留历史命令与逐轮解释。

原始包包含 ULog、Gazebo 真值、控制日志、场景签名和实际 profile。解包后在仓库根运行：

~~~bash
record=docs/verification/hpad_outbound_20261130
(cd "$record" && sha256sum -c SHA256SUMS)
work=$(mktemp -d)
tar -xzf "$record/r03.tar.gz" -C "$work"
python3 -B experiments/hpad_joint_20261123/outbound_sitl/audit.py "$work/auto_kf_dual_outbound_20261130_r03"
~~~
