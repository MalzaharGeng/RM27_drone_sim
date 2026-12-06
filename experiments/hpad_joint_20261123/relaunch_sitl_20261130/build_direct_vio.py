"""Build a candidate VIO bridge without modifying ORB, PX4 or the old node."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import shlex
import subprocess

HERE = Path(__file__).resolve().parent
ORB = Path.home()/"ORB_SLAM3"
BUILD = HERE.parent/"viewer_fresh_20261126"/"node_build"
CORE = ORB/"build"/"liborbslam3_px4_core.a"
TARGET = "stereo_inertial_sim_node"


def swap(text, old, new, count=1):
    if text.count(old) != count:
        raise RuntimeError(f"locked VIO source changed: {old!r}")
    return text.replace(old,new)


CONTROL = r'''
        controlSub=node->create_subscription<ControlMode>(
            topic("/fmu/out/vehicle_control_mode",Version<ControlMode>::value),qos,
            [this](ControlMode::ConstSharedPtr m){
                const auto now=SystemMicros();
                if(m->timestamp<=controlTimestamp || m->timestamp>now+100000 || now>m->timestamp+420000) {
                    telemetry.attitudeOffboardSteadyUs=0;
                    return;
                }
                controlTimestamp=m->timestamp;
                telemetry.attitudeModeAtSimUs=telemetry.simNowUs;
                const bool pureAttitude=m->flag_armed && m->flag_control_offboard_enabled
                    && m->flag_control_attitude_enabled && !m->flag_control_manual_enabled
                    && !m->flag_control_auto_enabled && !m->flag_multicopter_position_control_enabled
                    && !m->flag_control_position_enabled && !m->flag_control_velocity_enabled
                    && !m->flag_control_acceleration_enabled && !m->flag_control_altitude_enabled
                    && !m->flag_control_climb_rate_enabled && !m->flag_control_termination_enabled;
                telemetry.attitudeOffboardSteadyUs=directAttitude && pureAttitude ? SteadyMicros() : 0;
            });
'''


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("build_id")
    ap.add_argument("--native-stereo",action="store_true")
    ap.add_argument("--guarded-return",action="store_true",
                    help="expose the optional continuous-SITL EV relay input")
    a=ap.parse_args()
    if not a.build_id.isalnum():
        ap.error("use a new alphanumeric build id")
    out=HERE/"build"/("direct_vio_"+a.build_id)
    out.mkdir(exist_ok=False)
    inc=ORB/"include"/"Px4Vio.h"
    bridge_header=ORB/"include"/"Px4Bridge.h"
    bridge=ORB/"src"/"Px4Bridge.cc"
    core=ORB/"src"/"Px4Vio.cc"
    stereo_src=HERE.parent/'viewer_fresh_20261126'/'node_src'/'src'/'stereo_slam_node.cpp'
    node=HERE.parent/"viewer_fresh_20261126"/"node_src"/"src"/(TARGET+".cpp")
    texts={p:p.read_text() for p in (inc,bridge_header,bridge,core)}
    texts[inc]=swap(texts[inc],"    uint8_t navState = 255;",
                  "    uint8_t navState = 255;\n    uint64_t attitudeOffboardSteadyUs = 0;\n"
                  "    bool sitlTelemetryClock = false, simClockFault = false;\n"
                  "    uint64_t simNowUs = 0, simClockSteadyUs = 0;\n"
                  "    uint64_t statusAtSimUs = 0, fusionAtSimUs = 0, attitudeModeAtSimUs = 0;")
    s=texts[core]
    s=swap(s,"double number(",'''// Only the candidate with a live advancing simulator clock uses simulator cadence.
bool telemetryFresh(const Telemetry& t, uint64_t now, uint64_t rx, uint64_t sim,
                    uint64_t real_us, uint64_t sim_us, uint64_t host_cap_us) {
    if(!t.sitlTelemetryClock) return fresh(now,rx,real_us);
    return !t.simClockFault && fresh(now,t.simClockSteadyUs,200000)
        && fresh(now,rx,host_cap_us) && fresh(t.simNowUs,sim,sim_us);
}
double number(''')
    s=swap(s,"fresh(steady,t.statusSteadyUs,1000000)",
           "telemetryFresh(t,steady,t.statusSteadyUs,t.statusAtSimUs,1000000,680000,2200000)",2)
    s=swap(s,"fresh(steady,t.fusionSteadyUs,1500000)",
           "telemetryFresh(t,steady,t.fusionSteadyUs,t.fusionAtSimUs,1500000,1280000,2650000)",2)
    s=swap(s,"    const bool mayWaitForInitialLocal",
           "    const bool bootstrapMode=t.navState==0 || t.navState==1 || t.navState==15 ||\n"
           "        (t.navState==14 && telemetryFresh(t,steady,t.attitudeOffboardSteadyUs,t.attitudeModeAtSimUs,1100000,680000,2200000));\n"
           "    const bool mayWaitForInitialLocal")
    s=swap(s,"(t.navState==0 || t.navState==1 || t.navState==15)","bootstrapMode",2)
    s=swap(s,"        // POSCTL/Offboard/auto control already relies on an existing position.\n"
             "        if(t.navState!=0 && t.navState!=1 && t.navState!=15)",
             "        // POSCTL/auto/position Offboard already rely on an existing position.\n"
             "        if(!bootstrapMode)")
    texts[core]=s
    s=texts[bridge]
    s=swap(s,'#include <px4_msgs/msg/vehicle_status.hpp>',
           '#include <px4_msgs/msg/vehicle_status.hpp>\n#include <px4_msgs/msg/vehicle_control_mode.hpp>\n#include <rosgraph_msgs/msg/clock.hpp>')
    s=swap(s,'using Status=','using ControlMode=px4_msgs::msg::VehicleControlMode;\nusing Status=')
    s=swap(s,'    Config config;', '''    Config config;
    rclcpp::Subscription<ControlMode>::SharedPtr controlSub;
    rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr simClockSub;
    uint64_t controlTimestamp=0, statusTimestamp=0, fusionTimestamp=0;
    bool currentTimestamp(uint64_t ts, uint64_t &prior) {
        const uint64_t now=SystemMicros();
        if(ts<=prior || ts>now+100000 || now>ts+420000) return false;
        prior=ts;
        return true;
    }
    const bool directAttitude=std::getenv("RM27_DIRECT_ATTITUDE_VIO") &&
        std::string(std::getenv("RM27_DIRECT_ATTITUDE_VIO"))=="1";
''')
    clock_code=r'''
        telemetry.sitlTelemetryClock=directAttitude;
        if(directAttitude) {
            simClockSub=node->create_subscription<rosgraph_msgs::msg::Clock>("/clock",qos,
                [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m){
                    if(m->clock.sec<0) { telemetry.simClockFault=true; return; }
                    const uint64_t ts=uint64_t(m->clock.sec)*1000000+m->clock.nanosec/1000;
                    if(ts<telemetry.simNowUs) telemetry.simClockFault=true;
                    if(ts>telemetry.simNowUs) {
                        telemetry.simNowUs=ts;
                        telemetry.simClockSteadyUs=SteadyMicros();
                    }
                });
        }
'''
    s=swap(s,'        syncSub=node->',clock_code+CONTROL+'        syncSub=node->')
    s=swap(s,'[this](Status::ConstSharedPtr m){telemetry.haveStatus=true;',
       '[this](Status::ConstSharedPtr m){if(directAttitude&&!currentTimestamp(m->timestamp,statusTimestamp))return;'
       'telemetry.statusAtSimUs=telemetry.simNowUs;telemetry.haveStatus=true;')
    s=swap(s,'[this](Flags::ConstSharedPtr m){flags=*m;',
       '[this](Flags::ConstSharedPtr m){if(directAttitude&&!currentTimestamp(m->timestamp,fusionTimestamp))return;'
       'telemetry.fusionAtSimUs=telemetry.simNowUs;flags=*m;')

    anchor='                        <<",\\"reference_epoch\\":"<<sample.referenceEpoch'
    s=swap(s,anchor,'''                        <<",\\"map_id\\":"<<sample.mapId
                        <<",\\"imu_initialized\\":"<<sample.imuInitialized
                        <<",\\"inertial_ba2\\":"<<sample.ba2
                        <<",\\"tracking_valid\\":"<<sample.valid
                        <<",\\"sample_wall_us\\":"<<sample.sampleUs
'''+anchor)
    if a.guarded_return:
        # The bridge uses a private ROS context, so command-line global
        # remapping cannot select its publisher. Telemetry subscriptions
        # and the health topic intentionally keep their original names.
        s=swap(s,'publisher=node->create_publisher<Odom>(topic("/fmu/in/vehicle_visual_odometry",Version<Odom>::value),',
               'const char* guarded=std::getenv("RM27_VIO_CONTINUITY_GUARD");\n'
               '        const char* evTopic=guarded && std::string(guarded)=="1" ?\n'
               '            "/rm27/vio_guard/raw" : "/fmu/in/vehicle_visual_odometry";\n'
               '        publisher=node->create_publisher<Odom>(topic(evTopic,Version<Odom>::value),')
    texts[bridge]=s
    stereo=stereo_src.read_text()
    stereo=swap(stereo,'    out.header.frame_id = "slam_world";',
        '    const auto nav = slam_->GetNavigationState();\n'
        '    if (!nav.valid) return;\n'
        '    out.header.frame_id = "slam_world/" + std::to_string(nav.mapId) + "/"\n'
        '      + std::to_string(nav.referenceEpoch) + "/" + std::to_string(nav.initialKeyFrameId);')
    if a.native_stereo:
        native=(HERE/"native_stereo_receiver.inc").read_text()
        stereo='#include <gz/transport/Node.hh>\n#include <gz/msgs/image.pb.h>\n#include <deque>\n#include <mutex>\n'+stereo
        start=stereo.index("    auto img_qos = ")
        end=stereo.index("    pose_pub_ =",start)
        stereo=stereo[:start]+native+"\n"+stereo[end:]
        stereo=swap(stereo,'  ~StereoSlamNode() override\n  {',
                    '  ~StereoSlamNode() override\n  {\n    native_timer_.reset(); gz_.reset();')
        stereo=swap(stereo,"private:\n  double stamp",'''private:
  std::mutex native_mutex_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> native_left_, native_right_;
  std::unique_ptr<gz::transport::Node> gz_;
  rclcpp::TimerBase::SharedPtr native_timer_;
  double stamp''')
        stereo=swap(stereo,"    auto l_msg = left_;\n    auto r_msg = right_;",'''    // An unmatched first eye may be from the preceding exposure.
    // Retain the newer eye so the next callback can complete its pair.
    const double left_ts=stamp(left_->header.stamp), right_ts=stamp(right_->header.stamp);
    if (left_ts<=0. || right_ts<=0. || std::abs(left_ts-right_ts)>1e-7) {
      if (left_ts<right_ts) left_.reset();else right_.reset();
      ++n_skew_;
      return;
    }
    if (left_ts<=last_stamp_) { left_.reset(); right_.reset(); return; }
    auto l_msg = left_;
    auto r_msg = right_;''')
        stereo=swap(stereo,"count_publishers(left_topic_)","size_t(n_left_>0)")
        stereo=swap(stereo,"count_publishers(right_topic_)","size_t(n_right_>0)")
        stereo=stereo.replace('/tmp/slam_trajectory_tum.txt','stereo_trajectory_tum.txt')
        (out/"native_stereo").touch()
    texts[stereo_src]=stereo
    for src,data in texts.items():
        (out/src.name).write_text(data)
    commands=subprocess.check_output(["ninja","-C",str(BUILD),"-t","commands",TARGET],text=True).splitlines()
    stereo_cmds=subprocess.check_output(["ninja","-C",str(BUILD),"-t","commands","stereo_slam_node"],
                                         text=True).splitlines()

    def compile_cpp(source, changed=False):
        args=shlex.split(next(line for line in (stereo_cmds if source == stereo_src else commands)
                             if f" -c {source}" in line))
        dest=out/(source.name+".o")
        old=args[args.index("-o")+1]
        if a.native_stereo and source==stereo_src:
            ia=shlex.split(next(line for line in commands if f" -c {node}" in line))
            gz_inc=[ia[i+1] for i,x in enumerate(ia[:-1]) if x=="-isystem" and "/opt/gz_" in ia[i+1]]
            for x in gz_inc:
                args[1:1]=["-isystem",x]
        args[1:1]=["-I"+str(out),"-I"+str(source.parent)]
        for flag,val in (("-MT",str(dest)),("-MF",str(dest)+".d"),("-o",str(dest)),
                         ("-c",str(out/source.name if changed else source))):
            args[args.index(flag)+1]=val
        subprocess.run(args,cwd=BUILD,check=True)
        return old,str(dest)

    with ThreadPoolExecutor(3) as pool:
        cpp=[pool.submit(compile_cpp,src,changed) for src,changed in ((bridge,True),(node,False))]
        stereo_job=pool.submit(compile_cpp,stereo_src,True)
        flags=ORB/"build"/"CMakeFiles"/"orbslam3_px4_core.dir"/"flags.make"
        attrs=[arg for line in flags.read_text().splitlines() if line.startswith("CXX_")
               for arg in shlex.split(line.split("=",1)[1])]
        core_o=out/"Px4Vio.o"
        subprocess.run(["c++","-I"+str(out),*attrs,"-c",str(out/core.name),"-o",str(core_o)],check=True)
        link=shlex.split(next(x for x in commands if f" -o {TARGET} " in x).split(" && ")[1])
        for item in cpp:
            old,new=item.result()
            link[link.index(old)]=new
        link[link.index(str(CORE))]=str(core_o)
        link[link.index("-o")+1]=str(out/TARGET)
        subprocess.run(link,cwd=BUILD,check=True)
        stereo_link=shlex.split(next(x for x in stereo_cmds if " -o stereo_slam_node " in x).split(" && ")[1])
        old,new=stereo_job.result()
        stereo_link[stereo_link.index(old)]=new
        stereo_link[stereo_link.index("-o")+1]=str(out/"stereo_slam_node")
        if a.native_stereo:
            dll=[x for x in link if "/opt/gz_" in x and (".so" in x or x.startswith("-Wl,-rpath"))]
            dll.extend(x for x in link if "libprotobuf.so" in x or "libabsl" in x)
            stereo_link.extend(dll)
        subprocess.run(stereo_link,cwd=BUILD,check=True)
    with (out/"inputs.sha256").open("w") as f:
        for path in [inc,bridge_header,bridge,core,node,stereo_src,*[out/p.name for p in texts],out/TARGET,out/"stereo_slam_node",*([Path(__file__).resolve(),HERE/"native_stereo_receiver.inc"] if a.guarded_return else [])]:
            f.write(f"{hashlib.file_digest(path.open('rb'),'sha256').hexdigest()}  {path}\n")


if __name__=="__main__":
    main()
