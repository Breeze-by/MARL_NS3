#!/usr/bin/env python3
"""Run the stage-v2 Waffle contact calibration in a dedicated Gazebo Classic instance."""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

MODEL = "local-runs/base26-v2/h02/effective_contact_robot.sdf"
WORLD = "local-runs/base26-v2/h02/effective_world.sdf"
ROBOT = "turtlebot3_waffle"
NATIVE = r"""
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <gazebo/gazebo_client.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/transport/transport.hh>
#include <google/protobuf/util/json_util.h>

void contacts(const boost::shared_ptr<const gazebo::msgs::Contacts>& message) {
  const auto arrival = std::chrono::steady_clock::now().time_since_epoch();
  std::string payload;
  if (!google::protobuf::util::MessageToJsonString(*message, &payload).ok()) return;
  std::cout << "{\"stream\":\"gazebo_physics_contacts\",\"arrival_monotonic_ns\":"
            << std::chrono::duration_cast<std::chrono::nanoseconds>(arrival).count()
            << ",\"gazebo\":" << payload << "}" << std::endl;
}
int main(int argc, char** argv) {
  gazebo::client::setup(argc, argv);
  gazebo::transport::NodePtr node(new gazebo::transport::Node());
  node->Init("exp02cal");
  auto subscription = node->Subscribe("~/physics/contacts", &contacts);
  for (;;) std::this_thread::sleep_for(std::chrono::seconds(1));
}
"""


def save(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n")


def stop_group(process):
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            continue
        # Reap any child whose group leader exited first.
        if sig == signal.SIGTERM:
            continue
        break
    return process.wait(timeout=4)


def host(repo, port, plugin_task=None):
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        probe.bind(("127.0.0.1", port))
    root = repo / "local-runs" / (plugin_task or "e02cal")
    root.mkdir(parents=True, exist_ok=True)
    run = root / ("calibration" if plugin_task else time.strftime("run-%Y%m%d-%H%M%S", time.gmtime()))
    run.mkdir()
    inside = "/tmp/e02/" + run.name
    base = repo.parent.parent / "base-01-econ"
    args = [
        "/usr/bin/bwrap", "--unshare-user", *(["--unshare-net"] if plugin_task else []),
        "--uid", "0", "--gid", "0",
        "--die-with-parent", "--ro-bind", str(base / "isolation/rootfs"), "/",
        "--tmpfs", "/tmp", "--ro-bind", "/proc", "/proc", "--dev-bind", "/dev", "/dev",
        "--ro-bind", "/sys", "/sys", "--ro-bind", str(base), "/project",
        "--ro-bind", str(repo), "/mnt", "--bind", str(root), "/tmp/e02", "--chdir", inside,
        "/usr/bin/env", "-i", "PATH=/usr/sbin:/usr/bin:/sbin:/bin", "HOME=/tmp",
        "LANG=C.UTF-8", "ROS_DOMAIN_ID=96", "ROS_LOCALHOST_ONLY=1",
        "RMW_IMPLEMENTATION=rmw_fastrtps_cpp", "PYTHONDONTWRITEBYTECODE=1",
        "GAZEBO_MASTER_URI=http://127.0.0.1:" + str(port), "GAZEBO_IP=127.0.0.1",
        "GAZEBO_MODEL_DATABASE_URI=",
        "GAZEBO_MODEL_PATH=/project/workspace/install/multi_robot/share/multi_robot/models:"
        "/project/assets/gazebo_models",
        "ROS_LOG_DIR=" + inside + "/ros_logs", "LIBGL_ALWAYS_SOFTWARE=1",
        "/bin/bash", "--noprofile", "--norc", "-ec",
        'source /opt/ros/humble/setup.bash\n'
        'source /project/workspace/install/setup.bash\nexec "$@"',
        "bash", "python3", "-B", "/mnt/tools/exp02/calibrate.py", "--inside", inside,
    ]
    if plugin_task:
        args.extend(["--plugin-task", plugin_task])
    print(run, flush=True)
    save(run / "launch.json", {"argv": args, "domain": 96, "port": port})
    with (run / "console.log").open("w") as log:
        proc = subprocess.Popen(args, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        timed_out = False
        try:
            code = proc.wait(timeout=150)
        except subprocess.TimeoutExpired:
            timed_out = True
            raise
        finally:
            code = stop_group(proc)
            with socket.socket() as probe:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                try:
                    probe.bind(("127.0.0.1", port))
                    port_released = True
                except OSError:
                    port_released = False
            try:
                os.killpg(proc.pid, 0)
                group_absent = False
            except ProcessLookupError:
                group_absent = True
            save(run / "cleanup.json", {
                "process_group": proc.pid, "exit_code": code, "timeout": timed_out,
                "group_absent": group_absent, "port_released": port_released,
            })
    print(f"CAL exit={code}, process group absent={group_absent}, port released={port_released}",
          flush=True)
    return code or int(not (group_absent and port_released))


def make_world(run):
    model_path = Path("/mnt") / MODEL
    (run / "effective_contact_robot.sdf").write_bytes(model_path.read_bytes())
    model = ET.parse(model_path).getroot().find("model")
    original = ET.parse(Path("/mnt") / WORLD).getroot().find("world")
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="exp02cal")
    for child in (original.find("gravity"), original.find("physics"),
                  original.find("model[@name='ground_plane']")):
        world.append(copy.deepcopy(child))
    state = copy.deepcopy(original.find("plugin[@name='gz01_observer_state']"))
    state.find("update_rate").text = "100.0"
    world.append(state)
    world.append(model)

    # Preserve the released side wall's collision, dimensions and default surface.
    wall = ET.SubElement(world, "model", name="cal_wall")
    ET.SubElement(wall, "static").text = "true"
    template = original.find("model[@name='my_floor']/link[@name='wall_002']")
    link = copy.deepcopy(template)
    link.find("pose").text = "0.28 0 1.25 0 0 0"
    wall.append(link)

    # Two low strips catch the outer edges of the wheels outside the 0.265 m body.
    wheel_wall = ET.SubElement(world, "model", name="cal_wheel_wall")
    ET.SubElement(wheel_wall, "static").text = "true"
    for name, y in (("left", 2.148), ("right", 1.852)):
        link = copy.deepcopy(template)
        link.set("name", name)
        link.find("pose").text = f"0.195 {y} 0.0225 0 0 0"
        link.find("collision/geometry/box/size").text = "0.15 0.012 0.045"
        link.find("visual/geometry/box/size").text = "0.15 0.012 0.045"
        wheel_wall.append(link)
    ET.indent(sdf)
    ET.ElementTree(sdf).write(run / "calibration.world", encoding="unicode")
    save(run / "contract.json", {
        "waffle_source": MODEL, "installed_driver": "libbase01_diff_drive.so",
        "world_source": WORLD, "world_settings": "ODE 0.001 s, 1000 updates/s, gravity -9.8",
        "gazebo_rng_seed": 620296, "command_mps": 0.04, "command_period_sim_s": 0.05,
        "bumper_hz": 10, "ros_pose_observer_hz": 100,
        "chassis_wall_near_x_m": 0.205, "wheel_wall_near_x_m": 0.12,
        "body_collision_box_m": [0.265, 0.265, 0.089],
        "body_collision_box_pose_in_robot_m": [-0.064, 0, 0.048],
        "isolation": "single robot; ROS local-only domain 96; no SLAM, Nav2 or policy",
    })


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def wrench(msg):
    return [[msg.force.x, msg.force.y, msg.force.z],
            [msg.torque.x, msg.torque.y, msg.torque.z]]


def xyz(msg):
    return [msg.x, msg.y, msg.z]


def exercise(run, server, native=None):
    import rclpy
    from gazebo_msgs.msg import ContactsState, ModelStates
    from gazebo_msgs.srv import SetEntityState
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    rclpy.init()
    node = rclpy.create_node("exp02_cal_observer")
    sim_ns = 0
    pose = None

    with (run / "ros.jsonl").open("w", buffering=1) as stream:
        def record(kind, arrival=None, **fields):
            event = {
                "stream": kind, "arrival_monotonic_ns": (
                    time.monotonic_ns() if arrival is None else arrival
                ), "last_ros_clock_ns": sim_ns, **fields,
            }
            stream.write(json.dumps(event, separators=(",", ":")) + "\n")

        def clock(msg):
            nonlocal sim_ns
            arrival = time.monotonic_ns()
            sim_ns = stamp_ns(msg.clock)
            record("clock", arrival, source_sim_ns=sim_ns)

        def contact(msg):
            arrival = time.monotonic_ns()
            record("ros_contacts", arrival, source_sim_ns=stamp_ns(msg.header.stamp),
                   frame_id=msg.header.frame_id,
                   states=[{
                       "collision1": state.collision1_name, "collision2": state.collision2_name,
                       "depths_m": list(state.depths), "wrenches": list(map(wrench, state.wrenches)),
                       "total_wrench": wrench(state.total_wrench), "info": state.info,
                       "positions_m": list(map(xyz, state.contact_positions)),
                       "normals": list(map(xyz, state.contact_normals)),
                   } for state in msg.states])

        def model_states(msg):
            nonlocal pose
            arrival = time.monotonic_ns()
            if ROBOT not in msg.name:
                return
            i = msg.name.index(ROBOT)
            pose = msg.pose[i]
            twist = msg.twist[i]
            q = pose.orientation
            record("model_pose", arrival, entity=ROBOT, position_m=xyz(pose.position),
                   orientation_xyzw=[q.x, q.y, q.z, q.w],
                   linear_mps=xyz(twist.linear), angular_radps=xyz(twist.angular))

        node.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)
        node.create_subscription(ContactsState, "/contacts", contact, qos_profile_sensor_data)
        node.create_subscription(ModelStates, "/gazebo/model_states", model_states,
                                 qos_profile_sensor_data)
        command = node.create_publisher(Twist, "/cmd_vel", 10)
        state = node.create_client(SetEntityState, "/gazebo/set_entity_state")

        def spin_until(predicate, timeout):
            deadline = time.monotonic() + timeout
            while not predicate():
                if server.poll() is not None:
                    raise RuntimeError(f"gzserver exited with status {server.returncode}")
                if time.monotonic() >= deadline:
                    raise TimeoutError("Waiting for Gazebo readiness, state, or simulation clock")
                rclpy.spin_once(node, timeout_sec=0.05)

        def drive(name, seconds, velocity):
            begin = sim_ns
            record("phase", name=name, edge="start", velocity_mps=velocity)
            msg = Twist()
            msg.linear.x = float(velocity)
            end = begin + int(seconds * 1e9)
            tick = begin
            while sim_ns < end:
                command.publish(msg)
                tick += 50_000_000
                spin_until(lambda: sim_ns >= min(end, tick), 6)
            record("phase", name=name, edge="end", velocity_mps=velocity)

        try:
            spin_until(lambda: sim_ns > 0 and pose is not None
                       and command.get_subscription_count() > 0
                       and node.count_publishers("/contacts") > 0
                       and state.service_is_ready()
                       and (native or run / "gazebo_contacts.jsonl").is_file()
                       and (native or run / "gazebo_contacts.jsonl").stat().st_size > 0, 25)
            drive("separated_initial", 2, 0)
            drive("chassis_approach_hold", 7, 0.04)
            drive("chassis_retreat", 4, -0.04)
            drive("separated_post_retreat", 2, 0)
            request = SetEntityState.Request()
            request.state.name = ROBOT
            request.state.reference_frame = "world"
            request.state.pose.position.y = 2.0
            request.state.pose.orientation.w = 1.0
            future = state.call_async(request)
            spin_until(future.done, 4)
            if not future.result().success:
                raise RuntimeError("Gazebo wheel-lane relocation rejected")
            record("fixture", name="relocate_to_wheel_lane", target_xy_m=[0, 2])
            drive("wheel_separated", 2, 0)
            drive("wheel_approach_hold", 7, 0.04)
            drive("wheel_retreat", 4, -0.04)
            drive("separated_final", 1, 0)
        finally:
            command.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


def records(file):
    with file.open() as stream:
        for line in stream:
            yield json.loads(line)


def summarize(run, native=None):
    rows = list(records(run / "ros.jsonl"))
    starts = {r["name"]: r["last_ros_clock_ns"] for r in rows
              if r["stream"] == "phase" and r["edge"] == "start"}
    ends = {r["name"]: r["last_ros_clock_ns"] for r in rows
            if r["stream"] == "phase" and r["edge"] == "end"}
    phases = {name: {
        "sim_start_ns": start, "sim_end_ns": ends[name], "ros_samples": 0,
        "ros_wall_samples": 0, "ros_wall_first_ns": None, "ros_wall_last_ns": None,
        "gazebo_packets": 0, "gazebo_wall_packets": 0, "gazebo_wall_first_ns": None,
        "gazebo_wall_last_ns": None, "gazebo_wall_pairs": [], "gazebo_peak_depth_m": None,
        "pose_count": 0, "x_min_m": None, "x_max_m": None, "min_chassis_wall_gap_m": None,
    } for name, start in starts.items()}
    pairs = {name: set() for name in phases}

    def phase(stamp):
        return next((name for name, p in phases.items()
                     if p["sim_start_ns"] <= stamp < p["sim_end_ns"]), None)

    def bump(p, source, stamp):
        p[f"{source}_wall_{'packets' if source == 'gazebo' else 'samples'}"] += 1
        if p[f"{source}_wall_first_ns"] is None:
            p[f"{source}_wall_first_ns"] = stamp
        p[f"{source}_wall_last_ns"] = stamp

    def target(pair):
        return any(x.startswith(("cal_wall::", "cal_wheel_wall::")) for x in pair)

    for event in rows:
        if event["stream"] == "model_pose":
            name = phase(event["last_ros_clock_ns"])
            if name is None:
                continue
            p = phases[name]
            x, y, _ = event["position_m"]
            if p["pose_count"] == 0:
                p["x_min_m"] = p["x_max_m"] = x
            p["pose_count"] += 1
            p["x_min_m"] = min(p["x_min_m"], x)
            p["x_max_m"] = max(p["x_max_m"], x)
            if abs(y) < 0.25:
                qx, qy, qz, qw = event["orientation_xyzw"]
                # Maximum world x of all eight chassis collision box corners.
                xx, xy, xz = 1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qw*qz), 2*(qx*qz + qw*qy)
                edge = x - 0.064*xx + 0.048*xz + 0.1325*(abs(xx) + abs(xy)) + 0.0445*abs(xz)
                gap = 0.205 - edge
                previous = p["min_chassis_wall_gap_m"]
                p["min_chassis_wall_gap_m"] = gap if previous is None else min(gap, previous)
        if event["stream"] != "ros_contacts":
            continue
        stamp = event["source_sim_ns"]
        name = phase(stamp)
        if name is None:
            continue
        p = phases[name]
        p["ros_samples"] += 1
        if any(target((s["collision1"], s["collision2"])) for s in event["states"]):
            bump(p, "ros", stamp)
    if native:
        # The plugin keeps every tick in the trace and only non-ground
        # contacts in the JSONL. Never infer missing samples from time gaps.
        with Path(str(native) + ".stamps").open() as trace:
            for line in trace:
                name = phase(int(line))
                if name is not None:
                    phases[name]["gazebo_packets"] += 1
    for event in records(native or run / "gazebo_contacts.jsonl"):
        if native and event["kind"] != "native_contacts":
            continue
        packet = event["gazebo"]
        stamp = int(packet["time"].get("sec", 0)) * 1_000_000_000 + packet["time"].get("nsec", 0)
        name = phase(stamp)
        if name is None:
            continue
        p = phases[name]
        if not native:
            p["gazebo_packets"] += 1
        target_seen = False
        for contact in packet.get("contact", []):
            pair = tuple(sorted((contact["collision1"], contact["collision2"])))
            if not target(pair):
                continue
            pairs[name].add(pair)
            target_seen = True
            peak = max(contact.get("depth", []), default=0.0)
            p["gazebo_peak_depth_m"] = max(p["gazebo_peak_depth_m"] or 0.0, peak)
        if target_seen:
            bump(p, "gazebo", stamp)
    for name, p in phases.items():
        p["gazebo_wall_pairs"] = sorted(pairs[name])
    negative = phases["separated_initial"]
    positive = phases["chassis_approach_hold"]
    wheel = phases["wheel_approach_hold"]
    criteria = {
        "confirmed_separation": (
            negative["pose_count"] > 0 and negative["min_chassis_wall_gap_m"] > 0.10
            and negative["ros_samples"] > 0 and negative["gazebo_packets"] > 0
            and negative["ros_wall_samples"] == negative["gazebo_wall_packets"] == 0
        ),
        "confirmed_chassis_detection": (
            positive["ros_wall_samples"] > 0 and any(
                any(name.endswith("::base_collision") for name in pair)
                for pair in positive["gazebo_wall_pairs"]
            )
        ),
        "wheel_only_witness": (
            wheel["gazebo_wall_packets"] > 0 and wheel["ros_samples"] > 0
            and wheel["ros_wall_samples"] == 0 and all(
                any(name.endswith(("::wheel_left_collision", "::wheel_right_collision"))
                    for name in pair) for pair in wheel["gazebo_wall_pairs"]
            )
        ),
    }
    save(run / "summary.json", {"criteria": criteria, "phases": phases})
    print(criteria, flush=True)
    return 0 if all(criteria.values()) else 1


def isolated(run):
    make_world(run)
    native_source = run / "gazebo_contacts.cc"
    native_source.write_text(NATIVE)
    flags = subprocess.check_output(["pkg-config", "--cflags", "--libs", "gazebo", "protobuf"],
                                    text=True).split()
    subprocess.run(["g++", str(native_source), "-o", str(run / "gazebo_contacts"),
                    *flags, "-std=c++17"], check=True)
    env = dict(os.environ)
    env["GAZEBO_PLUGIN_PATH"] = "/opt/ros/humble/lib:" + env.get("GAZEBO_PLUGIN_PATH", "")
    with (run / "gzserver.log").open("w") as output:
        server = subprocess.Popen(
            ["gzserver", "--verbose", "--seed", "620296", "-s", "libgazebo_ros_init.so",
             str(run / "calibration.world")], stdout=output, stderr=subprocess.STDOUT, env=env,
        )
        native = None
        try:
            master = int(os.environ["GAZEBO_MASTER_URI"].rsplit(":", 1)[1])
            deadline = time.monotonic() + 12
            while True:
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Gazebo calibration master did not start")
                try:
                    with socket.create_connection(("127.0.0.1", master), timeout=0.2):
                        break
                except OSError:
                    time.sleep(0.05)
            with (run / "gazebo_contacts.jsonl").open("w") as output_raw, (
                    run / "gazebo_transport.log").open("w") as errors:
                native = subprocess.Popen([str(run / "gazebo_contacts")], stdout=output_raw,
                                          stderr=errors)
                exercise(run, server)
        finally:
            for proc in (native, server):
                if proc is not None and proc.poll() is None:
                    proc.terminate()
            for proc in (native, server):
                if proc is not None:
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
    return summarize(run)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=11996)
    parser.add_argument("--inside", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--plugin-task", help="new Waffle contact calibration under local-runs/<name>")
    args = parser.parse_args()
    if args.plugin_task and (not args.plugin_task.startswith("tb") or not args.plugin_task.isalnum()):
        parser.error("Expected an alphanumeric task name beginning with tb")

    def interrupt(signum, frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, interrupt)
    if args.inside:
        if args.plugin_task:
            sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
            from tools.tb_t98.native_contacts import calibrate
            return calibrate(args.inside)
        return isolated(args.inside)
    return host(Path(__file__).resolve().parents[2], args.port, args.plugin_task)


if __name__ == "__main__":
    sys.exit(main())
