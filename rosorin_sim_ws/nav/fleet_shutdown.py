"""Order the 13 ROS processes in each integrated car, using normal launch signals."""
import signal
from collections import deque
from pathlib import Path

from launch.actions import EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import matches_action
from launch.events.process import SignalProcess

ORDER=('lifecycle_manager','bt_navigator','waypoint_follower','behavior_server',
       'controller_server','planner_server','smoother_server','velocity_smoother',
       'multirobot_slam_toolbox_node','robot_state_publisher','ekf_node',
       'complementary_filter_node','raw_imu.py')


def handlers():
    live={}
    queue=deque()

    def stop(action):
        return EmitEvent(event=SignalProcess(signal_number=signal.SIGINT,process_matcher=matches_action(action)))

    def closing(event,context):
        if not event.due_to_sigint or not context.noninteractive or set(live)!=set(ORDER):
            return
        queue.extend(live[k] for k in ORDER)
        print('Fleet: ordered navigation shutdown',flush=True)
        # Keep the existing Humble escalation timers, as in tb_t98.
        timers=[OpaqueFunction(function=a._shutdown_process,kwargs={'send_sigint':False}) for a in queue]
        return timers+[stop(queue[0])]

    def executable(event):
        cmd=event.cmd
        if cmd[0]=='taskset' and cmd[1]=='-c':
            return Path(cmd[3]).name
        return Path(cmd[0]).name

    def started(event,context):
        key=executable(event)
        if key not in ORDER:
            return
        live[key]=event.action
        if set(live)==set(ORDER):
            context.register_event_handler(OnShutdown(on_shutdown=closing))

    def exited(event,context):
        live.pop(executable(event),None)
        if queue and event.action is queue[0]:
            while queue and queue[0] not in live.values():
                queue.popleft()
            if queue:
                return [stop(queue[0])]

    return [RegisterEventHandler(OnProcessStart(on_start=started)),
            RegisterEventHandler(OnProcessExit(on_exit=exited))]
