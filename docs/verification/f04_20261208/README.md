# f04 ToF 整轮验收（2026-12-08）

`direct_f04_continuous_live_20261208_termpose01` 在 PX4/Gazebo SITL 中完成一次 Start、H 台起飞、板前降落停桨、同图重定位、二次解锁和垂直复飞。掉头后由 VIO 返航，前视 Tag 引导进近，下视嵌套 Tag 接管，最终在 H 台正常接地和解武。[独立审计](continuous_audit.json)为 `PASS`，同配置独立冷启动复验待完成。

| 指标 | 实测 |
| --- | --- |
| 复飞升高（Gazebo 真值） | 1.209 m |
| H 台落点误差（相对台上目标） | 水平 1.36 mm，垂向 −2.00 mm |
| Start 至完成 | 仿真 197.532 s；墙钟 339.360 s |
| 四路归零（PX4 ULog） | 板前 588/588 组，H 台 357/357 组 |
| 实际改变垂向指令的 ToF 帧 | 复飞 93 帧，H 台末段 12 帧，`verified_both_stages=true` |

旧轮 `viba2yaw02` 中，两层 Tag 各自解算的机身位置最大相差 12.59 cm。连续拒收拆散了速度窗口，触发超时保护。新轮以同次曝光的姿态约束倾斜，两层仍独立解算位置与航向。下降期间 112 帧同时获得两层候选，层间最大差 1.51 cm，无层间分歧拒收；有效速度帧最大间隔由 480 ms 降至 84 ms。下视接管后停止处理前视帧，过期诊断从 9 次降至 3 次，短时持位后均恢复。

板前与 H 台分别建立测距基准，去程不使用 ToF 修正。接地时气压高度为 +0.142 m，日志记为不一致；正常接地与解武由原判据和 ULog 确认。

匹配的无动力轮 `direct_f04_continuous_dry_20261208_termpose01` 通过[独立预检](flight_audit.json)：135 个连续有效测距帧、2,218 组四路零输出，Offboard 正常进入和释放。完整仿真环境下 138 项单测通过。

## 复审

[记录包](record.tar.gz)包含两轮 ULog、审计输入、实际启动命令和场景/构建清单。有动力轮另附真值、连续控制反馈、下视诊断和冻结源码。两轮源码归档相同，记录包保留一份。归档 SHA-256 为 `a275726bedeab302e86325ec3827b80865b4f74e4315b267996c77f2c93c878c`。重新启动仿真见 [f04 入口](../../../experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md)。

在仓库根目录运行，复审需 NumPy 和 pyulog：

~~~bash
cand=experiments/hpad_joint_20261123/relaunch_sitl_20261130
records=docs/verification/f04_20261208
dry=direct_f04_continuous_dry_20261208_termpose01
live=direct_f04_continuous_live_20261208_termpose01
(cd "$records" && sha256sum -c SHA256SUMS)
work=$(mktemp -d)
tar -xzf "$records/record.tar.gz" -C "$work"
python3 -B "$cand/audit_f04_run.py" "$work/$dry"
python3 -B "$cand/stage2/continuous_audit.py" "$work/$live"
~~~

复审在解包目录生成两份新审计。结果应为 `PASS`，并且有动力审计的 `tof_height_aid.verified_both_stages` 为 `true`。
