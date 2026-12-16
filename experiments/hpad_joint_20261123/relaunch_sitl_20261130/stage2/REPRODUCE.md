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

载入 ROS Lyrical、`$HOME/px4_ws_201/install/setup.bash`、`$HOME/harrier_apriltag_ws/install/local_setup.bash`，并把 ROS 的 `gz_transport_vendor/lib/python` 与 `gz_msgs_vendor/lib/python` 加入 `PYTHONPATH`，可以执行含真实 PX4 消息类型的全部 138 项测试。

~~~bash
python3 -B -m unittest test_continuous_tof_height test_continuous_contact_wait test_continuous_turn_recovery
python3 -B stage2/continuous_export_tag.py /tmp/rm27_nested_tag.svg
python3 -B stage2/continuous_turn_clearance.py \
  evidence/direct_f04_stage2_review_20261203/return_board_height_geometry.json /tmp/rm27_turn_geometry.json
cmp /tmp/rm27_turn_geometry.json stage2/continuous_turn_geometry.json
~~~

每轮运行包含实际命令、场景哈希和源码归档。外部 VIO/PX4 构建和生成素材需单独保留。[整轮记录与独立回放](../../../../docs/verification/f04_20261208/README.md)说明如何解包和复审。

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

### ORB 上一帧偏置区间候选

`PoseInertialOptimizationLastFrame` 的运动约束与偏置随机游走约束连接同样的前后两帧。候选 `b03` 将两条偏置约束改成使用该运动约束的帧间预积分协方差。原本使用了上一关键帧到当前帧的更长窗口。关键帧分支原来就是同一个窗口，候选不改变这一分支的权重，也不改已有局部 BA 写入门、地图、PX4 或飞行保护。

选择器 `RM27_ORB_FRAME_BIAS=1` 仅用于带 ToF 的全流程，默认仍是 `b01`。在任何有动力运行前先取得匹配 `b03` 构建清单的无动力审计；`b01` 的预检不能代替它。候选状态为待有动力掉头验证。

~~~bash
python3 -B stage2/continuous_build_orb_frame_bias.py build/orb_frame_bias_b03
sha256sum -c build/orb_frame_bias_b03/orb_inputs.sha256
python3 -B -m unittest test_continuous_orb_frame_bias
tmp=$(mktemp -d /tmp/rm27-frame-bias-test.XXXXXXXX)
c++ -std=c++17 -pthread -I/usr/include/eigen3 stage2/continuous_orb_frame_bias_regression.cc -o "$tmp/test"
RM27_ORB_FRAME_BIAS_TRACE="$tmp/concurrent.csv" "$tmp/test"

dry=direct_f04_continuous_dry_framebias_example01
RM27_ORB_FRAME_BIAS=1 RM27_TOF_AID=1 bash stage2/run_continuous_once.sh "$dry" full_nested_tag --check
python3 -B audit_f04_run.py "evidence/$dry"
python3 -B analysis/audit_orb_frame_bias.py "evidence/$dry"
~~~

`vio_frame_bias_trace.csv` 在实际执行惯性逐帧优化时记录曝光时间、当前帧、锚点、实际积分区间、所用偏置协方差、预积分位移/速度/旋转、重力、优化前后状态和同一批匹配的投影残差。`analysis/audit_orb_frame_bias.py --require-trace` 按曝光和帧号与桥接源快照精确关联；静止预检没有执行到惯性优化时没有这份 CSV，不能从预检判定估计器性能。构建命令还可使用 `--legacy-bias-interval` 输出单独的旧权重诊断库，供离线 A/B；正式候选启动选择器拒绝该模式。

旧有动力证据的离线排查：
~~~bash
python3 -B analysis/diagnose_turn_reference.py evidence/direct_f04_continuous_live_20261208_handoff02
~~~

### VIBA2 航向激励与 ToF 整轮基线

`RM27_VIBA2_EXCITATION=1` 配合 `RM27_ORB_FRAME_BIAS=1 RM27_TOF_AID=1` 选择 b04。原 H 台低高度激励加入有界航向往返，回到原航向后才允许切到位置控制。ORB 用当前地图的实际关键帧旋转检查水平重力与机体加速度偏置的可区分性，最小/最大奇异值比例至少 0.05 才进入原 VIBA2 求解。原偏置先验、局部 BA 门、原高度、净空和退出判据保持。新增 H 台扫掠证书只覆盖本 SITL 模型的碰撞圆柱及实际 propeller 网格；虚拟施力臂没有碰撞体。

`RM27_VIBA2_RECORD=1` 可把实际送入 TrackStereo 的左右图与 IMU 写入该轮 `orb_input_recording/`，会多用存储并增加计算负担。若使用，dry/live 必须相同；启动器同时核对新 ORB 库、候选控制源码与扫掠证明。旧证据不能冒充匹配 dry。

~~~bash
python3 -B stage2/continuous_build_viba2_excitation.py build/orb_viba2_excitation_b04
sha256sum -c build/orb_viba2_excitation_b04/orb_inputs.sha256
tmp=$(mktemp -d /tmp/rm27-viba2-certificate.XXXXXXXX)
python3 -B stage2/continuous_viba2_clearance.py "$tmp/geometry.json"
cmp stage2/continuous_viba2_geometry.json "$tmp/geometry.json"
c++ -std=c++17 -I/usr/include/eigen3 stage2/continuous_viba2_observability_regression.cc -o "$tmp/regression"
"$tmp/regression"
python3 -B -m unittest test_continuous_bootstrap_yaw

export RM27_TOF_AID=1 RM27_TOF_OBSERVE=0 RM27_ORB_FRAME_BIAS=1 RM27_VIBA2_EXCITATION=1 RM27_VIBA2_RECORD=0
dry=direct_f04_continuous_dry_viba2_yaw_example01
live=direct_f04_continuous_live_viba2_yaw_example01
bash stage2/run_continuous_once.sh "$dry" full_nested_tag --check
python3 -B audit_f04_run.py "evidence/$dry"
# 确认新无动力审计通过后：
RM27_GUARDED_DRY_PROOF="$dry" bash stage2/run_continuous_once.sh "$live" full_nested_tag
python3 -B stage2/continuous_audit.py "evidence/$live"
python3 -B analysis/audit_viba2_excitation.py "evidence/$live" --require-qualified
~~~

### 下视接管与整轮验收

前视完成进近后，观察器切换到下视。嵌套牌两层都使用曝光时刻的姿态约束倾斜，再各自根据角点解算位置和航向。继续检查层间一致性、速度估计窗口与观测时限。

2026-12-08 的 `termpose01` 和独立冷启动的 `termpose02` 均用上面的 b04 配置通过整轮。验收时同时检查 `continuous_audit.json` 的 `verdict == "PASS"` 和 `tof_height_aid.verified_both_stages == true`。[实测、场景清单与复审记录](../../../../docs/verification/f04_20261208/README.md)。

## 组合航线与去返程计时

`RM27_ALL_ROUTES=1` 是单独启用的组合航线，只接受 `full_nested_tag`、a07 / b04 与本 ToF 配置。它在出发时重叠爬升和南移，以低速通过南侧出口，长直段设为 0.75 m/s；返航在中段加快复飞上升，在原下视与刹停条件满足时提高航向给定，并连接爬升和巡航。板前驻留、原图复飞、Tag 交接与精降判据保留。默认关闭此开关，旧基线的航线和速度仍可复跑。

在具备原冻结输入的运行目录执行。每轮使用新运行号；两轮必须使用同一配置。无动力审计通过后再启动有动力整轮。

~~~bash
export RM27_ALL_ROUTES=1 RM27_TOF_AID=1 RM27_TOF_OBSERVE=0
export RM27_ORB_FRAME_BIAS=1 RM27_VIBA2_EXCITATION=1 RM27_VIBA2_RECORD=0
dry=direct_f04_continuous_dry_allroutes_example01
live=direct_f04_continuous_live_allroutes_example01
bash stage2/run_continuous_once.sh "$dry" full_nested_tag --check
python3 -B audit_f04_run.py "evidence/$dry"
# 只在上一步返回 PASS 后执行。
RM27_GUARDED_DRY_PROOF="$dry" bash stage2/run_continuous_once.sh "$live" full_nested_tag
python3 -B stage2/continuous_audit.py "evidence/$live"
python3 -B analysis/audit_all_routes_timing.py "evidence/$live"
~~~

组合的静态几何证书绑定路线坐标、原返航几何和校核代码，并随匹配无动力清单核对。若要重算证书，在原冻结素材环境下使用新输出路径：

~~~bash
python3 -B stage2/continuous_all_routes_survey.py \
  evidence/direct_f04_stage2_review_20261203/return_board_height_geometry.json \
  /tmp/rm27_combined_geometry_review.json
cmp stage2/continuous_all_routes_geometry.json /tmp/rm27_combined_geometry_review.json
~~~

[实测时间、原始日志和复审入口](../../../../docs/verification/f04_20261215_combined/README.md)。

[a09 VIO 减负、无头／Viewer 与终端监视](../vio_light/README.md) 在独立运行目录中复用这一组合航线。
