"""Open-loop ROSORIN/Gazebo response and wheel-odometry checks. No TF or pose feedback."""
import argparse
import csv
import json
import math
from pathlib import Path
import signal
import statistics
import subprocess
import time
from xml.etree import ElementTree as ET

import rclpy
from gazebo_msgs.msg import ModelStates, ContactsState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64MultiArray

from drive.check import world, read_pose
from drive.model import model


def set_solver(scene, solver):
    # Compare ODE's direct stepper to the default iterative stepper, on a new world only.
    if solver is not None:
        method = ET.SubElement(ET.SubElement(scene.find('world/physics'), 'ode'), 'solver')
        ET.SubElement(method, 'type').text = 'world' if solver.startswith('world') else 'quick'
        if solver.startswith('world-cfm'):
            settings = ET.SubElement(scene.find('world/physics/ode'), 'constraints')
            ET.SubElement(settings, 'cfm').text = str(float(solver.removeprefix('world-cfm')))
        elif solver.startswith('sor'):
            ET.SubElement(method, 'sor').text = str(float(solver.removeprefix('sor')))
        elif solver!='world':
            ET.SubElement(method, 'iters').text = str(int(solver))


def prepare(mu, solver, extended):
    scene = ET.fromstring(world)
    set_solver(scene, solver)
    env = scene.find('world')
    # Keep the bench floor. Remove range-test walls for open-loop straight lines.
    for obj in env.findall("model"):
        if obj.get("name") != 'ground' and not (extended and obj.get("name")=='wall'):
            env.remove(obj)
    env.find('physics/real_time_update_rate').text = '1000'
    vehicle = ET.fromstring(model())
    for friction in vehicle.findall(".//friction/ode/mu"):
        friction.text = str(mu)
    env.append(vehicle)
    return ET.tostring(scene, encoding='unicode')


def yaw_difference(a, b):
    return math.remainder(b - a, 2*math.pi)


def delta(start, end):
    x, y, a = start
    dx, dy = end[0]-x, end[1]-y
    return [dx*math.cos(a)+dy*math.sin(a), dy*math.cos(a)-dx*math.sin(a), yaw_difference(a, end[2])]


def measure(node, writer, extended):
    # World poses are observer-only. Only the raw wheel odometer clock schedules pulses.
    live = {}
    def state(msg):
        i = msg.name.index('tb1')
        v = msg.twist[i]
        live['actual'] = read_pose(msg.pose[i])
        live['v'] = math.hypot(v.linear.x, v.linear.y)
        live['w'] = v.angular.z

    def wheel(msg):
        t = msg.header.stamp
        live['t'] = t.sec * 1000 + t.nanosec // 1000000
        live['wheel'] = read_pose(msg.pose.pose)

    node.create_subscription(ModelStates, '/model_states', state, 1)
    node.create_subscription(Odometry, '/tb1/odom', wheel, 10)
    node.create_subscription(Float64MultiArray, '/tb1/drive_diagnostics',
                             lambda m: live.update(diag=m.data), 10)
    pub = node.create_publisher(Twist, '/tb1/cmd_vel', 1)
    stop = node.create_publisher(Bool, '/tb1/motion_stop', 1)

    def wait_for(done):
        deadline = time.monotonic()+20
        while not done():
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic()>deadline:
                raise TimeoutError(list(live))

    wait_for(lambda: all(k in live for k in ('t','actual','diag')) and
             pub.get_subscription_count() and stop.get_subscription_count())
    writer.writerow(['phase','odom_ms','cmd_x','cmd_w','x','y','yaw','ox','oy','oyaw',
                     'speed','w','diag_s','seq','accepted_s','effective_x','effective_w','latched'])
    def run(phase, ms, x=0., w=0., silence=False):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = x, w
        until = live['t'] + ms
        records = []
        while live['t'] < until:
            t = live['t']
            if not silence:
                pub.publish(cmd)
            d = live['diag']
            writer.writerow([phase,t,None if silence else x,None if silence else w,
                             *live['actual'],*live['wheel'],live['v'],live['w'],*d[:5],d[14]])
            records.append(live.copy())
            wait_for(lambda: live['t'] > t)
        return records

    def change(before):
        actual, wheel = [delta(before[key],live[key]) for key in ('actual','wheel')]
        return dict(physical=actual, odometry=wheel,
                    error_m=math.dist(actual[:2],wheel[:2]),
                    error_deg=math.degrees(yaw_difference(actual[2],wheel[2])))

    if extended:
        # Positive contact control, simulation only. Do not drive hardware with this profile.
        hits = []
        def contact(msg):
            for hit in msg.states:
                if 'wall::' in hit.collision1_name or 'wall::' in hit.collision2_name:
                    hits.append(msg.header.stamp.sec*1000 + msg.header.stamp.nanosec//1_000_000)
                    break

        node.create_subscription(ContactsState, '/tb1/contacts', contact, rclpy.qos.qos_profile_sensor_data)
        run('settle', 1000)
        start=live.copy()
        run('reverse_5m', 25000, -.2)
        run('stop1',1000)
        result={'reverse':change(start)}
        run('forward_5m', 25000, .2)
        run('stop2',1000)
        result['return']=change(start)
        start=live.copy()
        run('circle_left',12560,.15,.5)
        run('circle_right',12560,.15,-.5)
        run('stop3',1000)
        result['figure8']=change(start)
        result['previous_contacts']=len(hits)
        # Programmed 2.6 m stroke facing the original bench wall at x=1.95 m.
        approach=run('blocked',13000,.2)
        run('stop4',1000)
        result['wall_contact_ms']=hits
        if hits:
            after=next((r for r in approach if r['t']>=hits[0]),None)
            if after is not None:
                result['blocked']=change(after)
        return result

    run('settle', 1000)
    result = dict(idle=change(run('stationary', 2500)[0]), pulses=[])
    def pulse(label, ms, x=0., w=0., mode='zero'):
        pre = run(label, ms, x, w)
        # Record the final sent pulse for loss; other stops start at explicit request.
        if mode=='latch':
            stop.publish(Bool(data=True))
        post = run(label+'_'+mode, 1500, silence=mode!='zero')
        before = pre[-1] if mode=='loss' else post[0]
        stationary = [r['v'] < .005 and abs(r['w']) < .02 for r in post]
        index = next((i for i in range(len(post)-10) if all(stationary[i:i+11])),None)
        steady = statistics.median(r['w' if w else 'v'] for r in pre[-20:])
        row = dict(label=label, mode=mode, x=x, w=w, gain=steady/(w or abs(x)),
                   duration_ms=post[0]['t']-pre[0]['t'], **change(pre[0]),
                   max_travel_m=max(math.dist(before['actual'][:2],r['actual'][:2]) for r in post),
                   stop_ms=None if index is None else post[index]['t']-before['t'],
                   stayed_still=all(stationary[-10:]))
        if mode=='loss':
            row['timeout_ms']=next(round((r['diag'][0]-r['diag'][2])*1000) for r in post if r['diag'][3]==0)
        print(json.dumps(row),flush=True)
        result['pulses'].append(row)

    for speed in [.05,.10,.20]:
        pulse('step_'+str(speed), 1600, speed)
    pulse('reverse_1m', 5000, -.2)
    pulse('forward_1m', 5000, .2)
    pulse('right', 3140, w=-.5)
    start=live.copy()
    for i in range(4):
        run(f'leg{i}', 2500, .2)
        run(f'leg{i}_stop', 600)
        run(f'turn{i}', 3140, w=.5)
        run(f'turn{i}_stop', 600)
    result['square'] = change(start)
    for speed in [.05,.10,.20]:
        pulse('drop_'+str(speed), 1600, speed, mode='loss')
    pulse('estop', 1600, .2, mode='latch')
    seq=live['diag'][1]
    stop.publish(Bool(data=False))
    attempts=run('restart_forbidden', 1000, .2, .5)
    result['rejected_motion'] = all(r['diag'][14]==1 and r['diag'][1]==seq for r in attempts)
    result['locked'] = result['rejected_motion'] and all(
        r['v']<.005 and abs(r['w'])<.02 for r in attempts)
    return result


def main(output, mu, solver, extended):
    output.mkdir()
    scene = output/'bench.world'
    scene.write_text(prepare(mu, solver, extended))
    rclpy.init()
    node = rclpy.create_node('motion_response')
    with (output/'gazebo.log').open('x') as log, (output/'trace.csv').open('x') as trace:
        server = subprocess.Popen(['gzserver','--verbose','--seed','1031','-s','libgazebo_ros_init.so',
                                  str(scene),'--ros-args','--params-file','/media/nav/clock.yaml','--'],
                                  stdout=log, stderr=subprocess.STDOUT)
        try:
            data = measure(node,csv.writer(trace),extended)
        finally:
            server.send_signal(signal.SIGINT)
            server.wait(timeout=10)
            node.destroy_node()
            rclpy.shutdown()
    lcp_errors = (output/'gazebo.log').read_text().count('LCP internal error')
    result = dict(mu=mu, solver=solver, lcp_errors=lcp_errors, **data)
    (output/'results.json').write_text(json.dumps(result, indent=2))
    if lcp_errors:
        raise RuntimeError(f'ODE reported {lcp_errors} LCP errors')
    if extended:
        if data['previous_contacts'] or 'blocked' not in data:
            raise RuntimeError('unexpected contacts or missing positive contact control')
    elif not data['locked'] or any(not r['stayed_still'] or r['stop_ms'] is None
                                   for r in data['pulses']):
        raise RuntimeError('physical stop or latch not verified')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('mu',type=float)
    parser.add_argument('solver',nargs='?',help='sor0.9, sor1, world, world-cfm1e-4, or quick solver iteration count')
    parser.add_argument('--extended',action='store_true',help='5 m return, figure eight, simulated wall contact')
    main(**vars(parser.parse_args()))
