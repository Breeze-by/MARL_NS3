#!/usr/bin/env python3
"""Start the EXP-02 read-only Gazebo Classic contact listener before gzserver.

With --build-only --world-plugin, build the in-process ContactManager
recorder used by new Waffle orders. No external listener runs in that mode.

native_waiting means the launcher started. native_topic_advertised means the
exact topic has a Gazebo Contacts publisher. native_ready means the first actual
packet arrived. Start gzserver before waiting for native_ready.

The <output>.stamps sidecar (sim_ns_lines_v1) contains one ASCII integer source
timestamp in nanoseconds per received packet, in packet_seq order starting at
line 1. Empty, ground-only, duplicate and reordered packets all contribute a
line. The collector flushes the sidecar before native_end. Use the trace for
source coverage only when native_end.stamp_trace_complete is true and the
actual line count matches both stamp_trace_lines and packets.
"""

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
from urllib.parse import urlsplit


DEFAULT_MASTER = "http://127.0.0.1:11692"
STAMP_TRACE_FORMAT = "sim_ns_lines_v1"


def build(directory, *, prebuilt_only=False, world_plugin=False):
    source = Path(__file__).with_suffix(".cc")
    executable = directory / ("libtb_native_contacts.so" if world_plugin else ".exp02-native-contacts")
    if executable.exists() and executable.stat().st_mtime_ns >= source.stat().st_mtime_ns:
        return executable
    if prebuilt_only:
        raise FileNotFoundError(f"Build {executable} with --build-only before starting the run")

    flags = subprocess.check_output(
        ["pkg-config", "--cflags", "--libs", "gazebo", "protobuf"], text=True,
    ).split()
    # Compile into a temporary directory on the same filesystem so publication
    # is atomic even when two task launchers start in quick succession.
    with tempfile.TemporaryDirectory(dir=directory, prefix=".exp02-native-build-") as work:
        temporary = Path(work) / "native-contacts"
        options = ["-DTB_WORLD_PLUGIN", "-fPIC", "-shared"] if world_plugin else []
        subprocess.run(["g++", *options, str(source), "-o", str(temporary), *flags, "-std=c++17"], check=True)
        temporary.replace(executable)
    return executable


def has_contact_publisher(topic, env, timeout):
    try:
        result = subprocess.run(
            ["gz", "topic", "-i", topic], env=env, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, text=True, timeout=timeout,
        )
    except subprocess.TimeoutExpired:
        return False
    _, marker, sections = result.stdout.partition("\nPublishers:\n")
    publishers, end, _ = sections.partition("\nSubscribers:\n")
    return (result.returncode == 0 and "Type: gazebo.msgs.Contacts" in result.stdout.splitlines()
            and bool(marker and end and publishers.strip()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="new JSONL file")
    parser.add_argument("--world", help="exact name from the world SDF")
    parser.add_argument("--world-plugin", action="store_true", help="build a WorldPlugin instead of a client")
    parser.add_argument("--server-stop", action="store_true", help="also build the Waffle shutdown plugin")
    parser.add_argument("--master-uri", default=os.environ.get("GAZEBO_MASTER_URI", DEFAULT_MASTER))
    parser.add_argument("--startup-timeout", type=float, default=180.0, help="wall seconds through first packet")
    build_mode = parser.add_mutually_exclusive_group()
    build_mode.add_argument("--build-only", action="store_true", help="compile in the output directory and exit")
    build_mode.add_argument("--prebuilt-only", action="store_true", help="require a current native executable")
    args = parser.parse_args()
    output = args.output.resolve()
    if args.server_stop and not (args.build_only and args.world_plugin):
        parser.error('--server-stop requires a world plugin build')
    if args.build_only:
        print(build(output.parent, world_plugin=args.world_plugin))
        if args.server_stop:
            source = Path(__file__).resolve().parents[1]/'tb_t98/server_stop.cc'
            dest = output.parent/'libtb_server_stop.so'
            flags = subprocess.check_output(['pkg-config','--cflags','--libs','gazebo','protobuf'], text=True).split()
            subprocess.run(['g++','-fPIC','-shared',source,'-o',dest,*flags,'-std=c++17','-pthread'],check=True)
            print(dest)
        return 0
    if args.world_plugin:
        parser.error("--world-plugin requires --build-only")
    if not args.world:
        parser.error("--world is required when recording")
    master = urlsplit(args.master_uri)
    if master.scheme != "http" or not master.hostname or not master.port:
        parser.error("--master-uri must be http://HOST:PORT")
    if not 0 < args.startup_timeout <= 180:
        parser.error("--startup-timeout must be in (0, 180]")

    env = dict(os.environ, GAZEBO_MASTER_URI=args.master_uri)
    topic = f"/gazebo/{args.world}/physics/contacts"
    stamps = output.with_name(output.name + ".stamps")
    deadline = time.monotonic_ns() + round(args.startup_timeout * 1_000_000_000)
    stop_signal = None

    def stop(signum, _frame):
        nonlocal stop_signal
        stop_signal = signal.Signals(signum).name

    def record(kind, **fields):
        stream.write(json.dumps({"kind": kind, "arrival_monotonic_ns": time.monotonic_ns(), **fields}) + "\n")

    def startup_end(reason):
        record("native_end", reason=stop_signal or reason, packets=0,
               stamp_trace_lines=0, stamp_trace_complete=False)
        return int(stop_signal is None)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with output.open("x", encoding="utf-8", buffering=1) as stream:
        record("native_waiting", world=args.world, master_uri=args.master_uri, pid=os.getpid(),
               startup_timeout_s=args.startup_timeout, stamp_trace_format=STAMP_TRACE_FORMAT,
               stamp_trace_file=stamps.name)
        try:
            # Create both evidence files exclusively. C++ appends to them after exec.
            with stamps.open("x", encoding="ascii"):
                pass
            executable = build(output.parent, prebuilt_only=args.prebuilt_only)
            while stop_signal is None and time.monotonic_ns() < deadline:
                try:
                    with socket.create_connection((master.hostname, master.port), timeout=0.2):
                        break
                except OSError:
                    time.sleep(0.1)
            else:
                return startup_end("master_timeout")

            while stop_signal is None:
                remaining = (deadline - time.monotonic_ns()) / 1_000_000_000
                if remaining <= 0:
                    return startup_end("topic_timeout")
                if has_contact_publisher(topic, env, min(1.5, remaining)):
                    break
                time.sleep(min(0.25, max(0, (deadline - time.monotonic_ns()) / 1_000_000_000)))
            if time.monotonic_ns() >= deadline or stop_signal:
                return startup_end("topic_timeout")
            record("native_topic_advertised", topic=topic)

            # Keep the harness's PID and signal ownership across exec.
            os.execve(executable, [str(executable), args.world, str(output), str(deadline)], env)
        except (OSError, subprocess.SubprocessError) as exc:
            record("native_end", reason="startup_error", error=str(exc), packets=0,
                   stamp_trace_lines=0, stamp_trace_complete=False)
            raise


if __name__ == "__main__":
    raise SystemExit(main())
