#!/usr/bin/env bash
# Build exactly the two candidate messages for a separate read-only observer.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cand=$(dirname "$here")
[[ $# == 0 ]]
out="$cand/build/stage2_flip_messages"
mkdir "$out"
mkdir -p "$out/src/px4_msgs/msg"
definition="$cand/build/px4_flip_transport/msg"
cp "$definition/"FlipRecovery{Status,Control}.msg "$out/src/px4_msgs/msg/"
cat > "$out/src/px4_msgs/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.10)
project(px4_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/FlipRecoveryStatus.msg" "msg/FlipRecoveryControl.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
cat >"$out/src/px4_msgs/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>px4_msgs</name><version>0.0.0</version>
  <description>Read-only SITL overlay for RM27 flip messages.</description>
  <maintainer email="sitl@example.invalid">RM27 SITL</maintainer><license>BSD-3-Clause</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>rosidl_default_generators</build_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
set +u
source /opt/ros/lyrical/setup.bash
set -u
cd "$out"
colcon build --packages-select px4_msgs --event-handlers console_cohesion+
sha256sum "$here/build_flip_msgs.sh" "$out/src/px4_msgs/"{CMakeLists.txt,package.xml} \
    "$out/src/px4_msgs/msg/"FlipRecovery{Status,Control}.msg > "$out/inputs.sha256"
