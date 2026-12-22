#!/usr/bin/env python3
"""Compare positions in the same one-second windows of simulation time."""
import math
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from arm import NAMES


def stamp(msg):
    s = msg.header.stamp
    return s.sec + s.nanosec*1e-9


def main():
    rclpy.init()
    node = rclpy.create_node('check_motion')
    samples = {}
    def arm(msg):
        q = dict(zip(msg.name,msg.position))
        if all(n in q for n in NAMES):
            samples['arm'] = stamp(msg), [q[n] for n in NAMES]
    def odom(msg):
        p = msg.pose.pose.position
        samples['base'] = stamp(msg), (p.x,p.y)
    node.create_subscription(JointState,'/joint_states',arm,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/model/wildthumper/odometry',odom,qos_profile_sensor_data)
    last = None
    deadline = time.monotonic()+120
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.15)
        if len(samples)!=2:
            continue
        t,q = samples['arm']
        u,p = samples['base']
        if abs(t-u)>.08:
            continue
        if last is None:
            last = t,p,q
        elif t-last[0]>=1:
            dt = t-last[0]
            dist = math.dist(p,last[1])
            angle = max(abs(a-b) for a,b in zip(q,last[2]))
            print(f'{dt:.2f} s   {dist:.3f} m   {angle:.3f} rad',flush=True)
            if dt<1.2 and dist>.03 and angle>.08:
                print('Оба движения зарегистрированы за один интервал.')
                return
            last = t,p,q
    raise SystemExit('Нет подтверждения за 120 с. Проверьте /clock, одометрию, суставы и команды.')


if __name__ == '__main__':
    main()
