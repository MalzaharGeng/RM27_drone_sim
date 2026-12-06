# 从离线复验到 SITL

## 1. 在新检出验证代码与日志

在仓库根执行。离线候选测试使用 Python、NumPy 和 OpenCV；重跑 PX4 日志审计还需 pyulog。发行版缺少系统包时，可以在 Python 虚拟环境安装 `numpy opencv-python pyulog`。

~~~bash
python3 -B -m unittest discover -s tests
(cd experiments/hpad_joint_20261123/outbound_sitl && python3 -B -m unittest)
(cd experiments/hpad_joint_20261123/relaunch_sitl_20261130 && python3 -B -m unittest)
(cd docs/verification/f04_20261207 && sha256sum -c SHA256SUMS)
~~~

单程部分回归使用本机历史二进制和素材；缺少这些材料的用例会明确标记为跳过。候选自带图像、路线、测距和日志样本；依赖 ROS/PX4/Gazebo 消息的三项测试要加载仿真环境再运行。[运行索引](verification/f04_20261207/index.csv)可用来选取回放对象。

## 2. 准备冻结的仿真环境

验收环境为 WSL Ubuntu 26.04、ROS 2 Lyrical、Gazebo Jetty 10.5、PX4 SITL、Micro XRCE Agent 和 AprilTag。需要图形显示时保持 ORB-SLAM3 Viewer 打开。按[单程冻结输入](../experiments/hpad_joint_20261123/outbound_sitl/FROZEN_INPUTS.md)准备 PX4、ORB、ROS 工作区和场景素材。PX4 源码的导出与构建见[构建手册](PX4_SOURCE.md)。

f04 启动还校验 a06/a07 构建、f04 场地纹理和历史无动力预检。历史 SHA 清单保留采集主机路径、构建产物和配置；新主机须准备同一冻结环境才能执行对应入口。仓库包含复验所需的源码和样本，未包含全套本机二进制及大型生成网格。

## 3. 从单程开始

~~~bash
cd experiments/hpad_joint_20261123
bash outbound_sitl/launch.sh --check
bash outbound_sitl/launch.sh auto_kf_dual_outbound_training01
~~~

第一条启动命令只校验 profile 和输入。正式试验生成 `outbound_sitl/runs/<轮次>/outbound_audit.json`，查 `verdict`。现场已有仿真进程时，先结束自己拥有的试验会话；启动脚本会检查共享端口与锁。

独立精降和连续返航按 [f04 入口](../experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md)运行。先验证无动力链路，再做独立精降，最后执行同图复飞和返航。
