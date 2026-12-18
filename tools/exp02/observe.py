#!/usr/bin/env python3
"""Passive EXP-02 JSONL recorder for the project's Humble rootfs.

Run with the case's ROS environment and an unused --output path. A flushed
observer_ready row confirms subscription creation, before publisher discovery.
After launch, verify per-topic counts in observer_stats or observer_end.

source_sim_ns is the message's clock or header stamp, when present.
clock_sim_ns is only the last observed /clock, especially for headerless
model_states and cmd_vel. Its callback time is clock_rx_mono_ns. DDS time
is middleware metadata in a separate clock domain. A clean observer_end
marks a flushed file through the last processed callback.

For a separate Gazebo Classic all-collision-pair stream, use the same rootfs,
network and GAZEBO_MASTER_URI as gzserver. After `gz topic -l` exposes the
world's /gazebo/<world>/physics/contacts, run:
    exec stdbuf -oL gz topic -e "/gazebo/$GAZEBO_WORLD/physics/contacts" -u > native_contacts.pbtxt
Preserve one protobuf ShortDebugString per line, including time-only frames.
The normal ODE/Classic transport needs no extra contact sensors or SDF changes.
This requires non-minimal Gazebo transport and a connected native subscriber;
discover the real world name in the topic list. The CLI supplies simulation
timestamps in the protobuf and has no local receive timestamps.
"""

import argparse
from collections import Counter
from functools import partial
import json
import math
import os
from pathlib import Path
import signal
import time


ROBOTS = ("tb1", "tb2", "tb3")
NS_PER_S = 1_000_000_000
STATUS_CODES = {
    0: "unknown", 1: "accepted", 2: "executing", 3: "canceling",
    4: "succeeded", 5: "canceled", 6: "aborted",
}


def stamp_ns(stamp):
    return stamp.sec * NS_PER_S + stamp.nanosec


def header_fields(header):
    return {"source_sim_ns": stamp_ns(header.stamp), "frame_id": header.frame_id}


def finite(value):
    return value if math.isfinite(value) else None


def xyz(vector):
    return [finite(vector.x), finite(vector.y), finite(vector.z)]


def xyzw(quaternion):
    return [*xyz(quaternion), finite(quaternion.w)]


def pose_fields(pose):
    return {"position": xyz(pose.position), "orientation": xyzw(pose.orientation)}


def twist_fields(twist):
    return {"linear": xyz(twist.linear), "angular": xyz(twist.angular)}


def wrench_fields(wrench):
    return {"force": xyz(wrench.force), "torque": xyz(wrench.torque)}


def clock_fields(message):
    ns = stamp_ns(message.clock)
    return {"sim_ns": ns, "source_sim_ns": ns}


def model_fields(message):
    return {"models": {
        name: {**pose_fields(pose), **twist_fields(twist)}
        for name, pose, twist in zip(message.name, message.pose, message.twist, strict=True)
    }}


def contact_fields(message):
    return {**header_fields(message.header), "states": [
        {"collision1_name": state.collision1_name, "collision2_name": state.collision2_name,
         "depths": [finite(value) for value in state.depths], "info": state.info,
         "contact_positions": [xyz(point) for point in state.contact_positions],
         "contact_normals": [xyz(normal) for normal in state.contact_normals],
         "wrenches": [wrench_fields(wrench) for wrench in state.wrenches],
         "total_wrench": wrench_fields(state.total_wrench)}
        for state in message.states
    ]}


def path_fields(message):
    positions = [xyz(item.pose.position) for item in message.poses]
    return {**header_fields(message.header), "points": [point[:2] for point in positions],
            "pose_z": [point[2] for point in positions],
            "pose_orientations": [xyzw(item.pose.orientation) for item in message.poses],
            "pose_sim_ns": [stamp_ns(item.header.stamp) for item in message.poses],
            "pose_frame_ids": [item.header.frame_id for item in message.poses]}


def status_fields(message):
    return {"statuses": [
        {"goal_id": bytes(item.goal_info.goal_id.uuid).hex(), "status": item.status,
         "accepted_sim_ns": stamp_ns(item.goal_info.stamp)}
        for item in message.status_list
    ]}


def feedback_fields(message):
    feedback = message.feedback
    return {**header_fields(feedback.current_pose.header), **pose_fields(feedback.current_pose.pose),
            "goal_id": bytes(message.goal_id.uuid).hex(),
            "distance_remaining": finite(feedback.distance_remaining),
            "number_of_recoveries": feedback.number_of_recoveries,
            "navigation_time_ns": stamp_ns(feedback.navigation_time),
            "estimated_time_remaining_ns": stamp_ns(feedback.estimated_time_remaining)}


def transform_fields(message):
    return {"transforms": [
        {**header_fields(item.header), "child_frame_id": item.child_frame_id,
         "translation": xyz(item.transform.translation), "rotation": xyzw(item.transform.rotation)}
        for item in message.transforms
    ]}


def odom_fields(message):
    return {**header_fields(message.header), "child_frame_id": message.child_frame_id,
            **pose_fields(message.pose.pose), **twist_fields(message.twist.twist)}


def map_fields(message):
    return {**header_fields(message.header), "map_load_sim_ns": stamp_ns(message.info.map_load_time),
            "width": message.info.width, "height": message.info.height,
            "resolution": finite(message.info.resolution), "origin": pose_fields(message.info.origin)}


def qos_fields(profile):
    return {"reliability": profile.reliability.name, "durability": profile.durability.name,
            "history": profile.history.name, "depth": profile.depth}


class Recorder:
    def __init__(self, node, output):
        self.node = node
        self.output = output
        self.clock_sim_ns = None
        self.clock_rx_mono_ns = None
        self.topics = {}
        self.subscriptions = {}

    def write(self, kind, **fields):
        row = {"kind": kind, **fields}
        self.output.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

    def boundary(self, kind, **fields):
        self.write(kind, rx_wall_ns=time.time_ns(), rx_mono_ns=time.monotonic_ns(),
                   clock_sim_ns=self.clock_sim_ns, clock_rx_mono_ns=self.clock_rx_mono_ns, **fields)

    def subscribe(self, kind, topic, robot, msg_type, encode, qos):
        from rclpy.qos_event import SubscriptionEventCallbacks, UnsupportedEventTypeError

        callback = partial(self.receive, kind, topic, robot, encode)
        events = SubscriptionEventCallbacks(
            incompatible_qos=partial(self.qos_event, topic, "incompatible_qos"),
            message_lost=partial(self.qos_event, topic, "message_lost"), use_default_callbacks=False,
        )
        try:
            sub = self.node.create_subscription(msg_type, topic, callback, qos, event_callbacks=events)
            event_callbacks = True
        except UnsupportedEventTypeError:
            # Some Humble RMWs do not expose both events. Keep the stream and
            # flag the unavailable diagnostic counters explicitly.
            sub = self.node.create_subscription(
                msg_type, topic, callback, qos,
                event_callbacks=SubscriptionEventCallbacks(use_default_callbacks=False),
            )
            event_callbacks = False
        self.subscriptions[topic] = sub
        self.topics[topic] = {
            "kind": kind, "robot": robot, "qos": qos_fields(qos), "received": 0,
            "first_rx_mono_ns": None, "last_rx_mono_ns": None, "max_rx_gap_ns": None,
            "qos_event_callbacks": event_callbacks,
            "incompatible_qos": 0 if event_callbacks else None,
            "message_lost": 0 if event_callbacks else None,
        }
        if kind == "contacts":
            self.topics[topic].update(empty_frames=0, nonempty_frames=0, contact_states=0)
        elif kind == "status":
            self.topics[topic]["status_counts"] = Counter()

    def qos_event(self, topic, event, info):
        self.topics[topic][event] = info.total_count
        fields = {"topic": topic, "event": event, "total_count": info.total_count,
                  "total_count_change": info.total_count_change}
        if event == "incompatible_qos":
            fields["last_policy_kind"] = int(info.last_policy_kind)
        self.boundary("observer_qos_event", **fields)

    def receive(self, kind, topic, robot, encode, message, info):
        rx_mono_ns = time.monotonic_ns()
        rx_wall_ns = time.time_ns()
        fields = encode(message)
        if kind == "clock":
            self.clock_sim_ns = fields["sim_ns"]
            self.clock_rx_mono_ns = rx_mono_ns

        stats = self.topics[topic]
        stats["received"] += 1
        if stats["last_rx_mono_ns"] is None:
            stats["first_rx_mono_ns"] = rx_mono_ns
        else:
            stats["max_rx_gap_ns"] = max(stats["max_rx_gap_ns"] or 0,
                                         rx_mono_ns - stats["last_rx_mono_ns"])
        stats["last_rx_mono_ns"] = rx_mono_ns
        if kind == "contacts":
            states = fields["states"]
            stats["nonempty_frames" if states else "empty_frames"] += 1
            stats["contact_states"] += len(states)
        elif kind == "status":
            stats["status_counts"].update(str(item["status"]) for item in fields["statuses"])

        fields.setdefault("source_sim_ns", None)
        self.write(kind, topic=topic, robot=robot, seq=stats["received"],
                   rx_wall_ns=rx_wall_ns, rx_mono_ns=rx_mono_ns,
                   dds_source_ns=info.get("source_timestamp") or None,
                   dds_receive_ns=info.get("received_timestamp") or None,
                   clock_sim_ns=self.clock_sim_ns, clock_rx_mono_ns=self.clock_rx_mono_ns, **fields)

    def snapshot(self):
        return {topic: {
            **stats, "publishers": [
                {"node": endpoint.node_name, "namespace": endpoint.node_namespace,
                 "type": endpoint.topic_type, "qos": qos_fields(endpoint.qos_profile)}
                for endpoint in self.node.get_publishers_info_by_topic(topic)
            ],
        } for topic, stats in self.topics.items()}


def subscribe_to_case(recorder, robots):
    from action_msgs.msg import GoalStatusArray
    from gazebo_msgs.msg import ContactsState, ModelStates
    from geometry_msgs.msg import Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage

    sensor = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
    reliable = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    latched = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    recorder.subscribe("clock", "/clock", None, Clock, clock_fields, sensor)
    recorder.subscribe("model_states", "/gazebo/model_states", None, ModelStates, model_fields, sensor)
    recorder.subscribe("contacts", "/contacts", None, ContactsState, contact_fields, sensor)
    recorder.subscribe("map", "/merge_map", None, OccupancyGrid, map_fields, sensor)
    for robot in robots:
        for kind, suffix, msg_type, encode, qos in (
            ("contacts", "contacts", ContactsState, contact_fields, sensor),
            ("plan", "plan", NavPath, path_fields, reliable),
            ("local_plan", "local_plan", NavPath, path_fields, reliable),
            ("status", "navigate_to_pose/_action/status", GoalStatusArray, status_fields, latched),
            ("feedback", "navigate_to_pose/_action/feedback", NavigateToPose.Impl.FeedbackMessage,
             feedback_fields, reliable),
            ("odom", "odom", Odometry, odom_fields, sensor),
            ("cmd_vel", "cmd_vel", Twist, twist_fields, sensor),
            ("tf", "tf", TFMessage, transform_fields, reliable),
            ("tf_static", "tf_static", TFMessage, transform_fields, latched),
            ("map", "map", OccupancyGrid, map_fields, sensor),
            ("shared_navigation_map", "shared_navigation/map", OccupancyGrid, map_fields, sensor),
        ):
            recorder.subscribe(kind, f"/{robot}/{suffix}", robot, msg_type, encode, qos)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="new JSONL file")
    parser.add_argument("--robots", nargs="+", default=ROBOTS, choices=ROBOTS)
    args = parser.parse_args()
    if len(set(args.robots)) != len(args.robots):
        parser.error("--robots must be unique")

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    class MessageInfoExecutor(SingleThreadedExecutor):
        # The installed Humble executor drops the second element from take_message.
        # Retain its RMW timestamps here without patching any shared ROS code.
        def _take_subscription(self, sub):
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, sub.raw)

        async def _execute_subscription(self, sub, message_info):
            if message_info is not None:
                sub.callback(*message_info)

    stop_signal = None

    def stop(signum, _frame):
        nonlocal stop_signal
        stop_signal = signal.Signals(signum).name

    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, stop)

    # Line buffering flushes every record, including readiness, before the next
    # ROS callback. Exclusive creation protects previous evidence.
    with args.output.open("x", buffering=1, encoding="utf-8") as output:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node(f"exp02_observer_{os.getpid()}", enable_rosout=False,
                                 start_parameter_services=False)
        executor = MessageInfoExecutor(context=node.context)
        executor.add_node(node)
        recorder = Recorder(node, output)
        error = None
        try:
            subscribe_to_case(recorder, args.robots)
            recorder.boundary("observer_ready", schema_version=1, pid=os.getpid(), robots=args.robots,
                              ros_domain_id=node.context.get_domain_id(), rmw=rclpy.get_rmw_implementation_identifier(),
                              status_codes=STATUS_CODES, topics=recorder.topics)
            next_stats = time.monotonic() + 5
            while stop_signal is None and rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
                if time.monotonic() >= next_stats:
                    recorder.boundary("observer_stats", topics=recorder.snapshot())
                    next_stats = time.monotonic() + 5
        except Exception as exc:
            error = repr(exc)
            raise
        finally:
            try:
                # Close the file even if graph introspection or node shutdown fails.
                recorder.boundary("observer_end", signal=stop_signal, error=error, topics=recorder.topics)
            finally:
                executor.shutdown()
                node.destroy_node()
                rclpy.try_shutdown()


if __name__ == "__main__":
    main()
