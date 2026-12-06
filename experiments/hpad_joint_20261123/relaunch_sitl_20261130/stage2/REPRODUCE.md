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

带 ToF 配置在 WSL 的 Ogre 2 路径两次未通过 VIO 预检，先解决传感器时序。通过后将同一轮无动力证据显式传给 `RM27_GUARDED_DRY_PROOF`，再用 `RM27_TOF_AID=1` 跑有动力整轮。除整轮通过外，核对 `tof_height_aid.verified_both_stages` 证明复飞与 H 台都有 ToF 实际改变指令。真机通过 PX4 已有下视测距接收链路，安装方向、接触基准与量程另行标定。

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
