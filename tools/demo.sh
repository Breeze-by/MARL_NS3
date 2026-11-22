#!/usr/bin/env bash
# 本机 V4 仿真演示入口。source 本文件可单独使用观察和停止命令。

MARL_DEMO_SCRIPT=$(realpath -- "${BASH_SOURCE[0]}")
MARL_DEMO_ROOT=${MARL_DEMO_SCRIPT%/tools/demo.sh}

marl_view() (
  local domain=$1
  shift
  local base="$(realpath "$MARL_DEMO_ROOT/../..")/base-01-econ"
  local auth=${XAUTHORITY:-"$HOME/.Xauthority"}
  if [[ -z ${DISPLAY:-} || ! -r "$auth" ]]; then
    printf '%s\n' '请从本机图形桌面终端打开观察程序。' >&2
    return 1
  fi
  exec bwrap --unshare-user --uid 0 --gid 0 --die-with-parent \
    --ro-bind "$base/isolation/rootfs" / --tmpfs /tmp \
    --ro-bind /tmp/.X11-unix /tmp/.X11-unix --ro-bind "$auth" /tmp/Xauthority \
    --ro-bind /proc /proc --dev-bind /dev /dev --ro-bind /sys /sys \
    --ro-bind "$base" /project --ro-bind "$MARL_DEMO_ROOT" /mnt --chdir /mnt \
    /usr/bin/env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin HOME=/tmp LANG=C.UTF-8 \
    DISPLAY="$DISPLAY" XAUTHORITY=/tmp/Xauthority QT_QPA_PLATFORM=xcb \
    QT_X11_NO_MITSHM=1 LIBGL_ALWAYS_SOFTWARE=1 \
    ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    GAZEBO_MASTER_URI=http://127.0.0.1:11692 GAZEBO_MODEL_DATABASE_URI= \
    GAZEBO_MODEL_PATH=/project/workspace/install/multi_robot/share/multi_robot/models:/project/assets/gazebo_models \
    /bin/bash --noprofile --norc -ec '
      source /opt/ros/humble/setup.bash
      source /project/workspace/install/setup.bash
      exec "$@"
    ' bash "$@"
)

marl_gazebo() {
  marl_view 92 gzclient "$@"
}

marl_rviz() {
  local domain=${1:-92} topic=${2:-/merge_map} frame=${3:-merge_map}
  marl_view "$domain" /bin/bash --noprofile --norc -ec '
    cfg=$(mktemp --suffix=.rviz)
    cat >"$cfg" <<EOF
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Map
      Name: Map
      Enabled: true
      Value: true
      Alpha: 1
      Use Timestamp: false
      Topic:
        Value: $1
        Reliability Policy: Reliable
        Durability Policy: Transient Local
        History Policy: Keep Last
        Depth: 5
  Global Options:
    Fixed Frame: $2
    Background Color: 45; 49; 58
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: TopDownOrtho
      Target Frame: <Fixed Frame>
      Scale: 40
Window Geometry:
  Height: 740
  Width: 1200
EOF
    exec rviz2 -d "$cfg" --ros-args -p use_sim_time:=true
  ' bash "$topic" "$frame"
}

marl_stop() {
  "$MARL_DEMO_SCRIPT" --stop "$@"
}

if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
  return
fi

exec python3 -B - "$MARL_DEMO_SCRIPT" "$@" <<'PY'
import argparse
from contextlib import suppress
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory, mkdtemp
import time


TEMPLATES = {
    "corr":  {"a0": "q06", "d0": "q02", "d500": "q04", "b": "q08"},
    "rooms": {"a0": "q01", "d0": "q03", "d500": "q07", "b": "q05"},
}


def prepare(repo, mode, scene, directory):
    task = repo / "local-runs/q418"
    sys.path[:0] = [str(task), str(repo / "workspace/gz01")]
    from boot import validate_ready
    from post_case import preflight

    template = task / "ready" / (TEMPLATES[scene][mode] + ".json")
    ready = json.loads(template.read_text())
    relative = directory.relative_to(repo)
    case = str(relative / "run")
    socket = str(relative / "hub.sock")
    evidence = str(relative / "network")
    ram = f"/dev/shm/marl-{directory.name}"
    session = time.time_ns() % 2_000_000_000 + 1
    ready.update(
        purpose=f"Local V4 demonstration: {mode} {scene}",
        status="LOCAL_DEMONSTRATION",
        case_relative_phase=case,
        authorized_gz01_execution=True, authorized_net01_execution=True,
        root_review={"scope": "User-invoked local visual demonstration"},
    )
    net = ready["network"]
    net.update(
        session_id=session, socket_relative_repo=socket,
        socket_container="/mnt/" + socket, hub_output_relative_repo=evidence,
        native_evidence_ram=ram,
    )
    slot = dict(
        case_relative_repo=case, network_relative_repo=evidence,
        socket_relative_repo=socket, native_evidence_ram=ram, session_id=session,
        native_rng_seed=net["native_rng_seed"], native_rng_run=net["native_rng_run"],
        expected_ros_delay=net.get("ros_delay"), physical_path=net["comparison_condition"],
        hold_applicable=mode in ("d0", "d500"),
    )
    path = directory / "ready.json"
    with path.open("x") as stream:
        json.dump(ready, stream, indent=2)
    validate_ready(path)
    for relative_path, expected in net["adapter_sha256"].items():
        actual = hashlib.sha256((repo / "net01" / relative_path).read_bytes()).hexdigest()
        if actual != expected:
            raise ValueError(f"source binding changed: {relative_path}")
    preflight({}, slot, ready)
    return path, slot, ready


def stop_runner(repo, directory):
    marker = directory / "stop-requested"
    if marker.exists():
        return True
    # launch.log is opened inside the inner runner's protected stop scope.
    case = directory / "run"
    if (not (case / "launch.log").exists() or (case / "result.json").exists()
            or (case / "network-controller-exit.json").exists()):
        return False
    relative = directory.relative_to(repo)
    case_marker = f"GZ01_CASE=/mnt/{relative}/run"
    ready_path = f"/mnt/{relative}/ready.json"
    try:
        owner = json.loads((directory / "run.owned-runner.json").read_text())
        pid = owner["pid"]
        proc = Path("/proc") / str(pid)
        # The pidfd binds the signal to the process whose identity we verify.
        pidfd = os.pidfd_open(pid)
        try:
            env = (proc / "environ").read_bytes().split(b"\0")
            argv = (proc / "cmdline").read_bytes().split(b"\0")
            if (owner["marker"] != case_marker or case_marker.encode() not in env
                    or b"/mnt/net01/run_network_case.py" not in argv or ready_path.encode() not in argv):
                return False
            # The foreground launcher and --stop share one request per run.
            try:
                marker.touch(exist_ok=False)
            except FileExistsError:
                return True
            try:
                signal.pidfd_send_signal(pidfd, signal.SIGINT)
            except OSError:
                marker.unlink()
                raise
        finally:
            os.close(pidfd)
    except (FileNotFoundError, ProcessLookupError, json.JSONDecodeError):
        return False
    return True


def open_viewer(script, directory, name, command):
    log_path = directory / f"{name}.log"
    with log_path.open("x") as log:
        return subprocess.Popen(
            ["bash", "-c", 'source "$1"; shift; "$@"', "bash", str(script), *command],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )


def close_viewers(viewers):
    for process in viewers.values():
        if process.poll() is None:
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def run_demo(args, repo, script):
    stop_requested = False

    def request_stop(_signal, _frame):
        nonlocal stop_requested
        if not stop_requested:
            stop_requested = True
            print("\n已请求停止，等待仿真按原有流程收尾。", flush=True)

    signal.signal(signal.SIGINT, request_stop)
    directory = Path(mkdtemp(prefix="dmo-", dir=repo / "local-runs"))
    print(f"本轮目录 {directory}", flush=True)
    path, slot, ready = prepare(repo, args.mode, args.map, directory)
    if stop_requested:
        return 130

    pending = {}
    if args.gazebo:
        pending["gazebo"] = ["marl_gazebo"]
    if args.merge_map:
        domain = "92" if args.mode == "a0" or args.map_side == "robot" else "91"
        pending["rviz"] = ["marl_rviz", domain]
    if pending:
        print("机器人初始化完成后将打开所选窗口。", flush=True)

    host_log = directory / "host.log"
    startup_log = directory / "run/startup-spawn-events.jsonl"
    viewers = {}
    stop_sent = False
    with host_log.open("x") as log:
        host = subprocess.Popen(
            [sys.executable, "-B", "net01e/followup01/production_host.py", "--ready", str(path)],
            cwd=repo, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            while host.poll() is None:
                if stop_requested and not stop_sent:
                    stop_sent = stop_runner(repo, directory)
                if (pending and not stop_requested and startup_log.exists()
                        and '"startup_spawn_ready_sent"' in startup_log.read_text()):
                    for name, command in pending.items():
                        try:
                            viewers[name] = open_viewer(script, directory, name, command)
                        except OSError as error:
                            print(f"{name} 窗口无法打开：{error}", file=sys.stderr)
                    pending.clear()
                for name, viewer in list(viewers.items()):
                    code = viewer.poll()
                    if code is not None:
                        if code != 0:
                            print(f"{name} 窗口退出，日志见 {directory / (name + '.log')}", file=sys.stderr)
                        del viewers[name]
                try:
                    host.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    continue
        finally:
            close_viewers(viewers)

    from post_case import verify

    try:
        verify({}, slot, ready, directory / "stop-proof.json")
    except (OSError, RuntimeError, KeyError, ValueError, StopIteration) as error:
        print(f"停止或复制验证未完成，保留临时记录。{error}", file=sys.stderr)
        print(f"请查看 {host_log}", file=sys.stderr)
        return 130 if stop_requested else host.returncode or 1
    ram = Path(slot["native_evidence_ram"])
    if ram.exists() and not ram.is_symlink():
        shutil.rmtree(ram)
    print(f"本轮已收尾，记录位于 {directory}")
    return 130 if stop_requested else host.returncode


def main():
    script = Path(sys.argv[1])
    repo = script.parents[1]
    parser = argparse.ArgumentParser(prog="demo.sh", description="启动一轮 V4 三机器人仿真")
    parser.add_argument("--mode", choices=("a0", "d0", "d500", "b"), default="a0",
                        help="ROS 直通、0 ms 网关、500 ms 固定延时或 ns-3 Wi-Fi，默认 a0")
    parser.add_argument("--map", choices=("corr", "rooms"), default="corr", help="走廊或房间，默认 corr")
    parser.add_argument("--gazebo", action=argparse.BooleanOptionalAction, default=False,
                        help="打开 Gazebo 全局画面，默认关闭")
    parser.add_argument("--merge-map", action=argparse.BooleanOptionalAction, default=False,
                        help="打开 RViz 合并地图，默认关闭")
    parser.add_argument("--map-side", choices=("central", "robot"), default="central",
                        help="合并图来源为中央端或机器人侧，默认 central")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--check", action="store_true", help="检查配置及启动条件后退出")
    actions.add_argument("--stop", metavar="CASE_DIR", type=Path, help="请求停止指定演示轮次")
    args = parser.parse_args(sys.argv[2:])

    if args.stop:
        directory = args.stop.resolve(strict=True)
        if directory.parent != repo / "local-runs" or not directory.name.startswith("dmo-"):
            parser.error("请传入启动命令打印的 local-runs/dmo-… 目录。")
        if not stop_runner(repo, directory):
            parser.exit(1, "本轮内部进程尚未就绪或已退出，请查看运行日志。\n")
        print("已请求停止。请等待运行终端收尾。")
        return 0

    if args.check:
        with TemporaryDirectory(prefix="dmo-", dir=repo / "local-runs") as directory:
            prepare(repo, args.mode, args.map, Path(directory))
        print(f"配置、源绑定、内存与单实例检查通过：{args.mode} {args.map}")
        return 0

    if args.gazebo or args.merge_map:
        auth = Path(os.environ.get("XAUTHORITY") or Path.home() / ".Xauthority")
        if not os.environ.get("DISPLAY") or not os.access(auth, os.R_OK):
            parser.error("打开图形窗口需要本机图形桌面的终端。")
    return run_demo(args, repo, script)


try:
    sys.exit(main())
except (OSError, RuntimeError, KeyError, ValueError) as error:
    print(f"启动入口失败：{error}", file=sys.stderr)
    sys.exit(1)
PY
