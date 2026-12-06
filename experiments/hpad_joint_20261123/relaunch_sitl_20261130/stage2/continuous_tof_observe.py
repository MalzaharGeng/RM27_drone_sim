"""Generate and record a passive downward ToF surrogate for RM27 SITL."""

import argparse
import csv
import math
from pathlib import Path
import signal
import struct
import threading
import time
from xml.etree import ElementTree as ET

TOPIC = "/rm27/tof/down/scan"
SENSOR = "rm27_down_tof_observer"


def lidar(topic, *, finite_fov=False):
    # Ogre requires nonzero FOV. Its 3-by-3 render retains one on-axis ray
    # for the measurement; off-axis pixels never enter the controller.
    # The lever arm is a simulation fixture, not a measured extrinsic.
    samples, lo, hi = (3, -.01, .01) if finite_fov else (1, 0., 0.)
    return ET.fromstring(f"""
        <sensor name="{SENSOR}" type="gpu_lidar">
          <pose>0.09 0 -0.009 0 1.5707963267948966 0</pose>
          <topic>{topic}</topic>
          <always_on>1</always_on>
          <update_rate>30</update_rate>
          <ray>
            <scan>
              <horizontal><samples>{samples}</samples><resolution>1</resolution><min_angle>{lo}</min_angle><max_angle>{hi}</max_angle></horizontal>
              <vertical><samples>{samples}</samples><resolution>1</resolution><min_angle>{lo}</min_angle><max_angle>{hi}</max_angle></vertical>
            </scan>
            <range><min>0.02</min><max>3.0</max><resolution>0.001</resolution></range>
          </ray>
        </sensor>
    """)

def use_body_contact_primitive(base, stl):
    """Keep the CAD bounds; avoid DART's sticking mesh contact in SITL."""
    collision = base.find("collision[@name='gabel_body_collision']")
    if collision is None or collision.find("pose") is not None:
        raise ValueError("unexpected Harrier collision pose")
    geometry = collision.find("geometry")
    if (geometry is None or len(geometry)!=1
            or geometry.findtext("mesh/uri")!="model://gabel_airframe/meshes/gabel_collision.stl"
            or tuple(map(float,geometry.findtext("mesh/scale","1 1 1").split()))!=(1.,1.,1.)):
        raise ValueError("unexpected Harrier collision mesh")
    raw = stl.read_bytes()
    if len(raw)<84 or len(raw)!=84+50*struct.unpack_from("<I",raw,80)[0]:
        raise ValueError("expected the binary Harrier collision STL")
    vertices = [struct.unpack_from("<fff",raw,i+j) for i in range(84,len(raw),50) for j in (12,24,36)]
    if not vertices or not all(math.isfinite(v) for xyz in vertices for v in xyz):
        raise ValueError("invalid Harrier collision vertices")
    radius = max(math.hypot(x,y) for x,y,_ in vertices)
    low,high = min(v[2] for v in vertices),max(v[2] for v in vertices)
    if not (.065<=radius<=.075 and -.037<=low<0<high<=.037 and abs(low+high)<.0001):
        raise ValueError("Harrier collision outside the surveyed body bounds")
    # The surveyed turn envelope already uses this bounding radius and
    # maximum half height. Preserve that bound under all sampled tilts.
    geometry.remove(geometry.find("mesh"))
    cylinder=ET.SubElement(geometry,"cylinder")
    ET.SubElement(cylinder,"radius").text=str(radius)
    ET.SubElement(cylinder,"length").text=str(2*max(-low,high))


def make_world(world_path, model_path, output, *, engine="ogre2", body_collision_mesh=None):
    world = ET.parse(world_path)
    scene = world.getroot().find("world")
    if scene is None or scene.get("name") != "rm27_world":
        raise ValueError("expected the RM27 world")
    matches = [i for i in scene.findall("include") if i.findtext("uri") == "model://drone_harrier"]
    if len(matches) != 1:
        raise ValueError("expected exactly one Harrier include")
    include = matches[0]
    pose = include.find("pose")
    if (include.attrib or pose is None or pose.attrib or include.findtext("name") != "Drone-Harrier"
            or sorted(e.tag for e in include) != ["name", "pose", "uri"]):
        raise ValueError("unexpected Harrier include layout")
    model = ET.parse(model_path).getroot().find("model")
    if model is None or model.get("name") != "drone_harrier" or model.find("pose") is not None:
        raise ValueError("unexpected Harrier model")
    base = model.find("link[@name='base_link']")
    if base is None or base.find(f"sensor[@name='{SENSOR}']") is not None:
        raise ValueError("unexpected Harrier sensor layout")
    if body_collision_mesh is not None:
        use_body_contact_primitive(base,body_collision_mesh)
    sensor = lidar(TOPIC, finite_fov=engine=="ogre")
    base.append(sensor)
    model.set("name", include.findtext("name"))
    model.insert(0, pose)
    index = list(scene).index(include)
    scene.remove(include)
    scene.insert(index, model)
    # All visual, inertial, and actuator properties remain in the original model.
    with output.open("xb") as stream:
        world.write(stream, encoding="utf-8", xml_declaration=True)


def make_bench(output, engine="ogre2"):
    scene = ET.fromstring("""
      <sdf version="1.9"><world name="tof_bench">
        <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system">
          <render_engine>ogre2</render_engine>
        </plugin>
        <model name="floor"><static>true</static><pose>0 0 -0.05 0 0 0</pose>
          <link name="floor"><visual name="surface">
            <geometry><box><size>6 6 .1</size></box></geometry>
          </visual></link>
        </model>
        <model name="deck"><static>true</static><pose>0 0 .1 0 0 0</pose>
          <link name="deck"><visual name="surface">
            <geometry><box><size>1 1 .2</size></box></geometry>
          </visual></link>
        </model>
      </world></sdf>
    """)
    world = scene.find("world")
    world.find("plugin/render_engine").text = engine
    # Same height for every probe. Change only the surface under the ray.
    # The near probe intentionally looks into the 20 mm blind region.
    for label, x, z in (("deck", 0., .509), ("floor", 1., .509), ("near", 0., .219)):
        probe = ET.SubElement(world, "model", name="probe_" + label)
        ET.SubElement(probe, "static").text = "true"
        ET.SubElement(probe, "pose").text = f"{x} 0 {z} 0 0 0"
        link = ET.SubElement(probe, "link", name="base_link")
        link.append(lidar(TOPIC + "/" + label, finite_fov=engine=="ogre"))
    with output.open("xb") as stream:
        ET.ElementTree(scene).write(stream, encoding="utf-8", xml_declaration=True)

def center_range(scan):
    rays = len(scan.ranges)
    if rays == 1:
        return scan.ranges[0]
    if rays == 9 and scan.count == scan.vertical_count == 3:
        return scan.ranges[4]
    return math.nan


def observe(output, topic=TOPIC):
    from gz.msgs.laserscan_pb2 import LaserScan
    from gz.transport import Node

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    with output.open("x", buffering=1) as stream:
        w = csv.writer(stream)
        w.writerow(("sim_us", "host_mono_us", "range_m", "min_m", "max_m", "valid"))
        def receive(msg):
            t = msg.header.stamp
            value = center_range(msg)
            w.writerow((int(t.sec) * 1_000_000 + t.nsec // 1000, time.monotonic_ns() // 1000,
                        value, msg.range_min, msg.range_max,
                        int(math.isfinite(value) and msg.range_min < value < msg.range_max)))
        node = Node()
        if not node.subscribe(LaserScan, topic, receive):
            raise RuntimeError("could not subscribe to native ToF scan")
        try:
            stop.wait()
        finally:
            node.unsubscribe(topic)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="cmd", required=True)
    build = sub.add_parser("world")
    for key in ("world", "model", "output"):
        build.add_argument(key, type=Path)
    build.add_argument("--engine", choices=("ogre", "ogre2"), default="ogre2")
    build.add_argument("--body-collision-mesh",type=Path)
    bench = sub.add_parser("bench")
    bench.add_argument("output", type=Path)
    bench.add_argument("--engine", choices=("ogre", "ogre2"), default="ogre2")
    reader = sub.add_parser("observe")
    reader.add_argument("output", type=Path)
    reader.add_argument("--topic", default=TOPIC)
    args = cli.parse_args()
    if args.cmd == "world":
        make_world(args.world, args.model, args.output, engine=args.engine,
                   body_collision_mesh=args.body_collision_mesh)
    elif args.cmd == "bench":
        make_bench(args.output, args.engine)
    else:
        observe(args.output, args.topic)
