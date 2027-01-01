"""One isolated ROS graph with the independent recorder, no simulator."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from tools.exp02.observe import ROBOTS, subscribe_to_case
from tools.tb_t98 import secure_dds

secure_dds.create(secure_dds.ROOT)
os.environ.update(secure_dds.security_env(secure_dds.ROOT, 92))
out = Path('/tmp/check.jsonl')
cmd = [*sys.argv[1:], sys.executable, '-B', '/mnt/tools/exp02/observe.py', '--output', str(out)]
with subprocess.Popen(cmd) as process:
    try:
        until = time.monotonic() + 120
        while not out.exists() or not out.stat().st_size:
            if process.poll() is not None or time.monotonic() >= until:
                raise RuntimeError('Missing independent recorder readiness')
            time.sleep(.1)
        ready = json.loads(out.read_text().splitlines()[0])
        assert ready['pid'] == process.pid and ready['kind']=='observer_ready'
        rclpy.init(args=[])
        node = rclpy.create_node('observer_fixture',enable_rosout=False)
        writers = {}
        class Fixture:
            def subscribe(self, kind, topic, robot, msg_type, encode, qos):
                writers[topic] = (node.create_publisher(msg_type, topic, qos), msg_type())
        subscribe_to_case(Fixture(), ROBOTS)
        until = time.monotonic()+45
        while not all(pub.get_subscription_count() for pub,msg in writers.values()):
            if process.poll() is not None or time.monotonic()>until:
                raise RuntimeError('DDS discovery incomplete')
            time.sleep(.05)
        # The writer can see the reader before the secure match on the
        # receiving side completes. Require data on each stream before SIGINT.
        received = set()
        until = time.monotonic()+40
        while received != writers.keys():
            if time.monotonic()>until or process.poll() is not None:
                raise RuntimeError(f'Missing topics: {writers.keys()-received}')
            for pub,msg in writers.values():
                if pub.topic_name not in received:
                    pub.publish(msg)
            time.sleep(.2)
            for line in out.read_text().splitlines(keepends=True):
                if line.endswith('\n'):
                    received.add(json.loads(line).get('topic',''))
            received.discard('')
        node.destroy_node()
        rclpy.shutdown()
        time.sleep(5)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        process.wait(timeout=60)
    end = json.loads(out.read_text().splitlines()[-1])
    assert end['kind']=='observer_end' and end['signal']=='SIGINT' and not end['error']
    assert end['topics'].keys() == writers.keys() and all(r['received'] for r in end['topics'].values())
    print('topics',len(writers),'records',sum(r['received'] for r in end['topics'].values()),'exit',process.returncode)
    if process.returncode:
        raise SystemExit(1)
