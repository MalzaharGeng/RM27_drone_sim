#!/usr/bin/env bash
set -euo pipefail
cd "$HOME/drone_sim"
e=experiments/hpad_joint_20261123
m=rm27_sim/models
w=wb_handoff_20261114/workpkg_20261115
sha256sum -- \
  "$e/hangar_front_tag/rm27_hangar_front_tag.sdf" "$e/hpad_geometry.json" \
  "$m/rmuc_2027/"model.{config,sdf} "$m/rmuc_2027/meshes/"color_{black,darkgrey,grey,beige_a,beige_b,white,red,blue,deepblue,cyan}.stl \
  "$m/drone_harrier/"model.{config,sdf} "$m/rm27_hangar_apriltags/meshes/"tag{0,1}_{black,white}.obj \
  "$m/gabel_airframe/meshes/gabel_collision.stl" "$m/gabel_airframe/meshes/harrier_rm27/"*.stl \
  "$e/runner.sh" "$e/start_px4.sh" "$e/forward_view/forward_bootstrap.py" "$e/handoff_guard/"{pilot,geometry}.py "$e/tag_first/pilot.py" "$e/hangar_exit/pilot.py" \
  "$e/right_brake/r3/"{pilot,brake,pad}.py "$e/kf_motion/tag_velocity.py" "$e/tag_bootstrap/"{localize,pilot,pose_geometry}.py \
  "$e/viewer_forward_20261127/"{orb_exec.sh,watch_gui.sh,libORB_SLAM3.so,node_build/stereo_inertial_sim_node} \
  "$e/dual_view_20261127/"{swap_paced.so,swap.c,gazebo_watch.config,restore_size.py} \
  "$e/height20/px4_ned/px4" "$w/newpkg_fix18/runenv/"{np01_lifecycle.py,run_stereo_inertial_sim_fix18.sh} \
  "$w/newpkg_fix19/recordenv/np01_identity_record.py" \
  "$HOME/Micro-XRCE-DDS-Agent/build3/MicroXRCEAgent" PX4-Autopilot/build/px4_sitl_default/rootfs/{gz_env.sh,parameters.bson,parameters_backup.bson} PX4-Autopilot/build/px4_sitl_default/etc/init.d-posix/px4-rc.gzsim config/pilot_navigation_link_5m.json env.sh scripts/{pilot_navigation_bt,pilot_navigation_boot,pilot_authority,np01_truth_supervisor,takeoff_altitude_policy,diag_exit_policy,excite_height_reference,check_run,log_cap,telemetry,truth_gz_node,truth_recorder,write_manifest}.py \
  "$HOME/ORB_SLAM3/config/"{RM27_Harrier_IMU_Stereo_baseline,px4_vio_sim_transport}.yaml
