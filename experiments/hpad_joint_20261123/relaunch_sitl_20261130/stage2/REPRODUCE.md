# f04 仿真入口与验收

先按[环境准备](../../../../docs/OPERATIONS.md)配齐冻结输入。启动器核对场景、VIO 构建、时钟和 PX4 预检；运行期间保持 Viewer 打开。每个编号只能使用一次。

~~~bash
cd experiments/hpad_joint_20261123/relaunch_sitl_20261130
python3 -B -m unittest

# 不发送 ARM：检查相机、状态、Offboard 接管和释放。
bash stage2/run_continuous_once.sh direct_f04_continuous_dry_example01 nested_tag --check
python3 -B audit_f04_run.py evidence/direct_f04_continuous_dry_example01

# 同配置无动力预检通过后，复跑独立嵌套牌精降。
bash stage2/run_continuous_once.sh direct_f04_continuous_live_example01 nested_tag
python3 -B stage2/continuous_audit.py evidence/direct_f04_continuous_live_example01
~~~

| Profile | 行为 |
| --- | --- |
| `single_tag` | 独立精降，单牌对照 |
| `nested_tag` | 独立精降，嵌套下视牌 |
| `full` | 板前停桨、同图复飞、掉头和返航，单牌 |
| `full_nested_tag` | 同一完整路线，嵌套下视牌 |
| `full_nested_tag` 加 `RM27_TOF_AID=1` | 板前复飞与 H 台末段使用合格 ToF 修正 |

整轮只接受独立审计的 `PASS`：原地图复飞、前视和下视 Tag 接力、H 台正常接地与解武、两次四路电机归零、末端水平误差不超过 8 cm。保护降落单独记为失败。

## ToF 验证

~~~bash
python3 -B analysis/replay_tof_height.py \
  evidence/direct_f04_continuous_dry_20261207_tof_aid01 evidence/tof_bench_20261206_03
RM27_TOF_AID=1 bash stage2/run_continuous_once.sh direct_f04_continuous_dry_tof_example01 full_nested_tag --check
python3 -B audit_f04_run.py evidence/direct_f04_continuous_dry_tof_example01
~~~

带 ToF 的旧 Ogre 2 路径在 WSL 上出现相机帧延迟。更新后的控制模式沿用 Ogre，相机配置不变；测距使用窄视场 3 × 3 光束，只取中央光束。用 `bash stage2/continuous_tof_bench.sh tof_bench_ogre_example01 ogre` 校验测距。该仿真配置按原 STL 径向和垂向包络生成机身圆柱碰撞体，隔离 DART 的三角网格粘滞；传感器、机体质量和动力参数不变。整机预检通过后，将同一轮无动力证据显式传给 `RM27_GUARDED_DRY_PROOF`，再用 `RM27_TOF_AID=1` 跑有动力整轮。除整轮通过外，核对 `tof_height_aid.verified_both_stages` 证明复飞与 H 台都有 ToF 实际改变指令。真机通过 PX4 已有下视测距接收链路，安装方向、接触基准与量程另行标定。

## 已记录的复验

载入 ROS Lyrical、`$HOME/px4_ws_201/install/setup.bash`、`$HOME/harrier_apriltag_ws/install/local_setup.bash`，并把 ROS 的 `gz_transport_vendor/lib/python` 与 `gz_msgs_vendor/lib/python` 加入 `PYTHONPATH`，可以执行含真实 PX4 消息类型的全部 128 项测试。

~~~bash
python3 -B -m unittest test_continuous_tof_height test_continuous_contact_wait test_continuous_turn_recovery
python3 -B stage2/continuous_export_tag.py /tmp/rm27_nested_tag.svg
python3 -B stage2/continuous_turn_clearance.py \
  evidence/direct_f04_stage2_review_20261203/return_board_height_geometry.json /tmp/rm27_turn_geometry.json
cmp /tmp/rm27_turn_geometry.json stage2/continuous_turn_geometry.json
~~~

每轮运行包含实际命令、场景哈希和源码归档。外部 VIO/PX4 构建和生成素材需单独保留。[原始记录与独立回放](../../../../docs/verification/f04_20261207/README.md)说明如何解包和复审。

### 板前接触台架

使用失败轮次中静止的真值位姿，从相同高度和姿态在场地中沉降。台架不启动飞控和相机，对原网格和圆柱施加相同垂向载荷。真值用于生成台架和评分，完整飞行不读取台架输入。

~~~bash
bash stage2/continuous_contact_release_bench.sh contact_release_example01 /path/to/truth.csv STATIONARY_SIM_US
~~~

读 `contact_release.json`：原网格没有脱离、圆柱升高至少 10 cm 时，通过对照试验。

### ToF 全流程的 ORB 局部优化修复

`RM27_TOF_AID=1` 使用原 a07 节点和单独构建的 ORB Viewer 库。在 BA2 已完成的地图上，局部惯性 BA 若将最新时间关键帧的 IMU 位置移动超过 4 cm，就保留优化前的关键帧、地图点和观测。启动阶段的优化、原 VIO 地图与时钟、PX4 保护、飞行高度与净空均沿用原方案。Viewer 库的构建清单必须与新无动力审计匹配，有动力入口会拒绝旧清单。

~~~bash
python3 -B stage2/continuous_build_orb_local_ba.py build/orb_local_ba_b01
sha256sum -c build/orb_local_ba_b01/orb_inputs.sha256
tmp=$(mktemp -d /tmp/rm27-ba-regression.XXXXXXXX)
c++ -std=c++17 stage2/continuous_orb_local_ba_regression.cc -o "$tmp/test"
"$tmp/test"
python3 -B analysis/diagnose_return_vio.py --verify-replay \
  evidence/direct_f04_continuous_live_20261207_tof_contact01 \
  evidence/direct_f04_continuous_live_20261207_tof_contact02

dry=direct_f04_continuous_dry_local_ba_example01
live=direct_f04_continuous_live_local_ba_example01
RM27_TOF_AID=1 bash stage2/run_continuous_once.sh "$dry" full_nested_tag --check
python3 -B audit_f04_run.py "evidence/$dry"
# 确认上述独立审计通过后：
RM27_TOF_AID=1 RM27_GUARDED_DRY_PROOF="$dry" bash stage2/run_continuous_once.sh "$live" full_nested_tag
python3 -B stage2/continuous_audit.py "evidence/$live"
python3 -B analysis/diagnose_return_vio.py "evidence/$live"
~~~

构建依赖已验收的本机 `~/ORB_SLAM3/build` 对象和 `viewer_forward_20261127`、`tracking_handoff`、`kf_motion/debounce_v2` 对象；不会修改这些输入。新证据中的 `vio_gate_snapshot.csv` 使用相机的源仿真时间与 Gazebo 源系统时间配对，`vio_local_map.csv` 记录相同帧的跟踪优化分支。旧轮次没有精确曝光映射时，回放只核对同 ID 的 EV、实收回执与 ULog，不使用接收时刻代替曝光时刻。

掉头时若下视测得机身向外漂而 PX4 沿同一方向估计为向内，且两者的速度差已经消耗掉一部分刹停前馈余量，就提前锁航向，进入原有刹停和回中流程。原刹停净空、前馈上限、同参考确认及超时不变。回放只验证新策略何时触发，旧轮次实际轨迹仍按旧结果记录。

~~~bash
python3 -B -m unittest test_continuous_turn_recovery
python3 -B analysis/replay_turn_recovery.py evidence/direct_f04_continuous_live_20261208_handoff01 \
  --clearance evidence/direct_f04_continuous_live_20261208_handoff01/continuous_turn_geometry.json
~~~
