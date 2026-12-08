# f04 ToF 整轮基线（2026-12-08）

同一套 PX4/Gazebo SITL 配置在两次独立运行中均通过整轮审计。第二轮从此前仿真进程全部退出的状态启动。每轮都只触发一次 Start，完成 H 台起飞、板前正常降落停桨、原 VIO 地图重定位、二次解锁、垂直复飞、掉头返航、前视与下视 Tag 接力，以及 H 台正常接地和解武。两轮均打开 ORB-SLAM3 Viewer。

| 指标 | 首轮 `termpose01` | 冷启动复验 `termpose02` |
| --- | ---: | ---: |
| 整轮独立审计 | [PASS](continuous_audit.json) | [PASS](repeat/continuous_audit.json) |
| 匹配无动力预检 | [PASS](flight_audit.json) | [PASS](repeat/flight_audit.json) |
| 复飞升高（Gazebo 真值） | 1.209 m | 1.209 m |
| H 台落点水平误差，验收上限 8 cm | 1.36 mm | 1.51 mm |
| H 台落点垂向误差 | −2.00 mm | −2.00 mm |
| Start 至完成（仿真时间） | 197.532 s | 203.220 s |
| 四路电机全零（板前 / H 台） | 588/588，357/357 | 646/646，370/370 |
| 改变垂向指令的不同 ToF 帧（复飞 / H 台末段） | 93 / 12 | 74 / 22 |

两轮的 `tof_height_aid.verified_both_stages` 均为 `true`。板前与 H 台分别建立测距基准，去程沿用 PX4 融合高度。首轮接地时的气压高度估计比接触基准高 0.142 m，日志标记不一致；两轮的正常解武均由回执和 ULog 确认。

旧轮 `viba2yaw02` 中，内外层 Tag 解算位置最大相差 12.59 cm，连续拒收打断速度窗口并触发超时。修复后，两层用同次曝光的姿态约束倾斜，分别由各自角点解算位置和航向。两轮下降时的最大层间差分别为 1.51 cm 和 1.69 cm，均无层间分歧拒收，有效速度帧的最大间隔均为 84 ms。下视接管后停止处理前视帧；本次复验的 5 次短时过期诊断未触发退出。

## 固定配置

运行使用 `full_nested_tag`、VIO 节点 `a07`、ORB 库 `b04`、Ogre 渲染和中央 ToF 光束；设置 `RM27_TOF_AID=1`、`RM27_TOF_OBSERVE=0`、`RM27_ORB_FRAME_BIAS=1`、`RM27_VIBA2_EXCITATION=1`、`RM27_VIBA2_RECORD=0`。控制源码、PX4/VIO 构建和 ToF 生成器清单逐字节一致；生成场景归一化输出路径后相同。冻结源码归档 SHA-256 为 `a275726bedeab302e86325ec3827b80865b4f74e4315b267996c77f2c93c878c`。带 ToF 的配置通过显式参数启用，仓库默认单程仍用 r03。

[启动步骤与匹配预检要求](../../../experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md#viba2-航向激励与-tof-整轮基线)。每次复跑使用新的 dry 和 live 运行号，先取得同配置无动力 PASS，再启动有动力轮。

## 复审

[首轮记录包](record.tar.gz)和[冷启动复验记录包](repeat/record.tar.gz)包含各自的原始 ULog、审计输入、实际启动命令及场景和构建清单。有动力轮另附真值、控制反馈和下视诊断。两轮共用的冻结源码归档保留在首轮记录包中。

在仓库根目录运行，复审需 NumPy 和 pyulog：

~~~bash
set -e
cand=experiments/hpad_joint_20261123/relaunch_sitl_20261130
records=docs/verification/f04_20261208
(cd "$records" && sha256sum -c SHA256SUMS)
work=$(mktemp -d)
tar -xzf "$records/record.tar.gz" -C "$work"
tar -xzf "$records/repeat/record.tar.gz" -C "$work"
for suffix in 01 02; do
  dry="direct_f04_continuous_dry_20261208_termpose$suffix"
  live="direct_f04_continuous_live_20261208_termpose$suffix"
  python3 -B "$cand/audit_f04_run.py" "$work/$dry"
  python3 -B "$cand/stage2/continuous_audit.py" "$work/$live"
done
~~~

复审在解包目录生成四份新审计。四份的 `verdict` 都应为 `PASS`，两份有动力审计的 `tof_height_aid.verified_both_stages` 都应为 `true`。
