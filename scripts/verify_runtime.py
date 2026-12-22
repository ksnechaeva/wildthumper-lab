#!/usr/bin/env python3
"""Drive the simulation through MAVProxy and verify measured feedback in ROS 2."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import pexpect
from pymavlink import mavutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

ROOT = Path('/lab')
JOINTS = [f'arm_{i}' for i in range(1, 7)]
LOG = Path('/tmp/wild-verification')
LOG.mkdir(exist_ok=True)

def note(message):
    print(message, flush=True)

def run():
    env = os.environ.copy()
    for key in ('DISPLAY', 'SITL_RITW_TERMINAL', 'TMUX', 'STY', 'ZELLIJ'):
        env.pop(key, None)
    env['PYTHONUNBUFFERED'] = '1'
    processes = []
    output = []
    proxy = None
    samples = {}
    frames = set()
    minima = [float('inf')] * 6
    maxima = [-float('inf')] * 6
    flight = None
    rclpy.init()
    node = rclpy.create_node('lab_runtime_verification')

    def clock(msg):
        samples['clock'] = msg.clock.sec + msg.clock.nanosec * 1e-9

    def joints(msg):
        values = dict(zip(msg.name, msg.position))
        if all(j in values for j in JOINTS):
            q = tuple(values[j] for j in JOINTS)
            samples['joints'] = q
            for i, x in enumerate(q):
                minima[i] = min(minima[i], x)
                maxima[i] = max(maxima[i], x)

    def odom(msg):
        p = msg.pose.pose.position
        quat = msg.pose.pose.orientation
        yaw = math.atan2(2*(quat.w*quat.z+quat.x*quat.y),
                         1-2*(quat.y*quat.y+quat.z*quat.z))
        samples['pose'] = (p.x, p.y, p.z, yaw)

    def transforms(msg):
        frames.update(t.child_frame_id for t in msg.transforms)

    node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', joints, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/model/wildthumper/odometry', odom, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', transforms, 10)
    mav = mavutil.mavlink_connection('udpin:127.0.0.1:14550')

    def launch(filename, *args):
        path = LOG / (Path(filename).stem + '.log')
        stream = path.open('w')
        output.append(stream)
        proc = subprocess.Popen([filename, *args], cwd=ROOT, env=env,
                                stdout=stream, stderr=subprocess.STDOUT,
                                start_new_session=True)
        processes.append(proc)
        return proc

    def tick():
        nonlocal flight
        if proxy is not None:
            try:
                proxy.read_nonblocking(size=8192, timeout=0)
            except pexpect.TIMEOUT:
                pass
            except pexpect.EOF as error:
                raise RuntimeError('SITL/MAVProxy terminated') from error
        rclpy.spin_once(node, timeout_sec=.1)
        while True:
            msg = mav.recv_match(type='HEARTBEAT', blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != 255 and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                flight = msg

    def wait_for(predicate, description, timeout=240):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            tick()
            if predicate():
                note('OK: ' + description)
                return
            if processes[0].poll() is not None:
                raise RuntimeError('Gazebo launch terminated')
        raise TimeoutError(description)

    def command(cmd):
        note('MAVProxy> ' + cmd)
        proxy.sendline(cmd)

    def advance(seconds):
        start = samples['clock']
        wait_for(lambda: samples['clock']-start >= seconds,
                 f'{seconds}s simulation time', max(120, seconds*45))

    def armed():
        return bool(flight and flight.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def planar(a,b):
        return math.dist(a[:2],b[:2])

    def turn(a,b):
        return abs(math.atan2(math.sin(a[3]-b[3]), math.cos(a[3]-b[3])))

    try:
        launch('./scripts/start_sim.sh', 'headless:=true')
        proxy = pexpect.spawn('./sitl-start.sh', cwd=str(ROOT), env=env, encoding='utf-8',
                              codec_errors='replace', timeout=1)
        stream = (LOG / 'mavproxy.log').open('w', buffering=1)
        output.append(stream)
        proxy.logfile_read = stream
        wait_for(lambda: flight is not None, 'MAVLink heartbeat', 240)
        wait_for(lambda: {'clock','joints','pose'} <= samples.keys(),
                 'Gazebo clock, six joints and odometry', 240)
        wait_for(lambda: all(f'arm_{i}_link' in frames for i in range(1,7)),
                 'TF for all six arm links', 120)
        advance(3)
        p0 = samples['pose']
        command('mode MANUAL')
        wait_for(lambda: flight is not None and mavutil.mode_string_v10(flight) == 'MANUAL',
                 'MANUAL mode', 60)
        command('rc 1 1500')
        command('rc 3 1500')
        for _ in range(4):
            command('arm throttle')
            try:
                wait_for(armed, 'armed', 25)
                break
            except TimeoutError:
                continue
        if not armed():
            raise RuntimeError('Arming rejected. Inspect MAVProxy log.')
        arm_proc = launch('./scripts/demo_arm.sh','loop')
        advance(3)
        command('rc 3 1580')
        start_pose, start_joints = samples['pose'], samples['joints']
        simultaneous = False
        for _ in range(12):
            old_pose, old_joints = samples['pose'], samples['joints']
            advance(1)
            dist = planar(old_pose, samples['pose'])
            ang = max(abs(a-b) for a,b in zip(old_joints,samples['joints']))
            note(f'Measured: {dist:.4f} m over 1s, {ang:.4f} rad')
            if dist > .03 and ang > .08:
                simultaneous = True
                break
        if not simultaneous:
            raise RuntimeError('No simultaneous base and joint movement')
        note('PASS: simultaneous platform and arm movement')
        old_pose = samples['pose']
        command('rc 1 1560')
        advance(5)
        if turn(old_pose,samples['pose']) <= .05:
            raise RuntimeError('No measured turn')
        note('PASS: platform turned')
        command('rc 1 1500')
        command('rc 3 1500')
        advance(5)
        old_pose = samples['pose']
        advance(2)
        if planar(old_pose,samples['pose']) >= .035:
            raise RuntimeError('Platform did not stop')
        note('PASS: platform stopped')
        command('disarm')
        wait_for(lambda: not armed(), 'disarmed', 60)
        advance(20)
        spans = [b-a for a,b in zip(minima,maxima)]
        note('Joint position ranges (rad): ' + ', '.join(f'{x:.3f}' for x in spans))
        if min(spans)<.1:
            raise RuntimeError('At least one joint did not move')
        note('PASS: all six joints moved')
        os.killpg(arm_proc.pid,signal.SIGINT)
        arm_proc.wait(timeout=10)
        launch('./scripts/demo_arm.sh','home')
        wait_for(lambda: max(abs(q) for q in samples['joints'])<.08,
                 'measured home position', 240)
        note('PASS: measured motion, turn, stop, home and TF')
    finally:
        if proxy is not None and proxy.isalive():
            for cmd in ('rc 3 1500','rc 1 1500','disarm'):
                try:
                    proxy.sendline(cmd)
                except (OSError, pexpect.ExceptionPexpect):
                    break
            proxy.close(force=True)
        for proc in reversed(processes):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()
        for f in output:
            f.close()
        for path in sorted(LOG.glob('*.log')):
            note('=== ' + str(path) + ' (last lines) ===')
            note('\n'.join(path.read_text(errors='replace').splitlines()[-80:]))
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    run()
