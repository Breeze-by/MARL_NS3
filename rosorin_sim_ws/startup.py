"""Session-local ROSOrin startup checks. No motion or time-control commands."""
import json
import time


def discover(session, gateway, coordinator, observer_writers):
    return bool(observer_writers and gateway and coordinator
                and gateway['session_id'] == coordinator['session_id'] == session
                and gateway['clock_reader_ready'] and gateway['clock_writer_discovered']
                and coordinator['gateway_clock_ready']
                and not gateway['failure'] and not coordinator['failure'])


def defer_spawn(actions, first, case, session):
    """Keep the original spawn object and its exit handlers. Gazebo starts paused."""
    from launch.actions import OpaqueFunction, TimerAction

    marker = case / 'rosorin-clock-ready.json'

    def check(context):
        if marker.exists():
            if json.loads(marker.read_text())['session_id'] != session:
                raise ValueError('Clock discovery belongs to another work order')
            return [first]
        return [TimerAction(period=0.1, actions=[OpaqueFunction(function=check)])]

    actions[actions.index(first)] = OpaqueFunction(function=check)


class Startup:
    def __init__(self, observer, session):
        from std_msgs.msg import String
        self.node = observer
        self.session = session
        self.marker = observer.directory / 'rosorin-clock-ready.json'
        self.output = observer.directory / 'rosorin-startup.jsonl'
        self.control = None
        self.released = False
        self.last = None
        self.next_poll = 0
        self.subscription = observer.create_subscription(String, '/net01/time_control_state',
                                                          self.receive, 1)

    def receive(self, msg):
        status = json.loads(msg.data)
        if status['session_id'] == self.session:
            self.control = status

    def poll(self, phase='waiting'):
        now = time.monotonic()
        if phase == 'waiting' and now < self.next_poll:
            return
        self.next_poll = now + .1
        node = self.node
        gateway, control = node.network_state or {}, self.control or {}
        writers = node.count_publishers('/clock')
        ready = discover(self.session, gateway, control, writers)
        sample = dict(phase=phase, gateway_seen=gateway.get('session_id') == self.session,
                      gateway_reader=gateway.get('clock_reader_ready'),
                      gateway_writers=gateway.get('clock_publishers'),
                      coordinator_seen=bool(control), coordinator_ready=control.get('gateway_clock_ready'),
                      observer_writers=writers, clock_received=node.sim is not None,
                      peer_writer=node.count_publishers('/peer_keepout_state'),
                      peer_state=node.peer_state is not None,
                      peer_receipt=node.peer_received_sim is not None,
                      gateway_failure=gateway.get('failure'), clock_failure=control.get('failure'))
        if sample != self.last:
            self.last = sample
            row = dict(session_id=self.session, monotonic=now, sim=node.sim, **sample)
            with self.output.open('a') as log:
                print(json.dumps(row), file=log)
            print('ROSOrin startup', json.dumps(row), flush=True)
        if not self.released and ready and phase == 'waiting':
            tmp = self.marker.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(session_id=self.session, monotonic=now)))
            tmp.replace(self.marker)
            self.released = True
        if phase != 'waiting':
            node.destroy_subscription(self.subscription)
            self.node = None
