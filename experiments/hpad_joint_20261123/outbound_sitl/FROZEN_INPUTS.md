# H 台单程的冻结输入

本目录记录的是完整双面地图上的单程试飞。默认 `profile.json` 对应本地 r03；整套运行以 `baseline.sha256` 里的 SHA-256 为准。仓库提供场景、控制源码和输入校验；PX4、ORB-SLAM3 和 ROS 的本机构建产物不入库。

运行位置为原 Ubuntu 26.04 WSL 仿真工作区。若从 GitHub 恢复，在独立工作区准备以下输入，再执行启动检查：

1. 在仓库根目录运行下面的命令，生成到一个尚不存在的目录。10 个 STL 逐个比对冻结哈希；脚本不会修改仓库公共模型。

   ```bash
   python3 experiments/hpad_joint_20261123/outbound_sitl/materialize_scene.py /tmp/rm27-hpad-scene
   ```

   将输出按原相对路径放入独立运行工作区。场景 SDF 的安全网路径指向原 WSL 工作区；复用该目录布局可保持场景字节和运行记录一致。

2. `frozen_inputs/` 收录这轮使用的 `env.sh`、高度参考模块、Tag 网格和 ORB-SLAM3 配置。使用这些冻结文件，不替换公共场景的默认输入。将 `frozen_inputs/ORB_SLAM3/config/` 中两份配置放回外部 ORB-SLAM3 工作区。

3. 按 `baseline.sha256` 准备 PX4 SITL 构建、飞控状态快照、视觉节点、ORB-SLAM3 库和 XRCE Agent。场景入口还核对 `viewer_forward_20261127/sha256sums.txt`、`viewer_fresh_20261126/inputs.sha256` 和 `acceptance_20261126/criteria.sha256`。原运行工作区有完整冻结归档；从 GitHub 单独克隆无法替代这些二进制输入。

4. 在运行工作区执行 `bash experiments/hpad_joint_20261123/outbound_sitl/launch.sh --check`。哈希不符就检查输入来源；不要改清单来绕过检查。

[基线验收](VALIDATION_20261130.md)来自原仿真日志。源码检查可以在检出仓库后运行；缺少历史日志时，历史回放测试会跳过。
