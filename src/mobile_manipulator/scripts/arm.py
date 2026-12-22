#!/usr/bin/env python3
import math
import sys
import time

HOME = (0.,)*6
POSES = [HOME, (0,.72,0,0,0,0), (0,.82,-1.15,0,0,0),
         (1.1,.82,-1.15,.85,.58,1.4), (-.95,.7,-.85,-.9,-.6,-1.1), HOME]
NAMES = [f'arm_{i}' for i in range(1,7)]


def interpolate(a,b,t):
    s = .5 - .5*math.cos(math.pi*min(1,max(0,t)))
    return tuple(x+s*(y-x) for x,y in zip(a,b))


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    args = remove_ros_args(sys.argv)[1:] or ['demo']
    if args not in (['home'],['demo'],['loop']):
        sys.exit('arm.py [home|demo|loop]')
    rclpy.init()
    node = rclpy.create_node('arm_demo')
    pubs = [node.create_publisher(Float64,f'/arm/j{i}/target',1) for i in range(1,7)]
    actual = {}
    def update(msg):
        actual.update(zip(msg.name,msg.position))
        actual['stamp'] = time.monotonic()
    node.create_subscription(JointState,'/joint_states',update,qos_profile_sensor_data)
    now = lambda: node.get_clock().now().nanoseconds/1e9
    deadline = time.monotonic()+25
    try:
        while not (now()>0 and all(n in actual for n in NAMES)
                   and all(p.get_subscription_count() for p in pubs)):
            rclpy.spin_once(node,timeout_sec=.1)
            if time.monotonic()>deadline:
                sys.exit('Проверьте SITL, /clock, /joint_states и мост.')
        a = tuple(actual[n] for n in NAMES)
        while rclpy.ok():
            for b in ([HOME] if args==['home'] else POSES):
                duration = max(3.4 if b!=HOME else 2.5,
                               1.65*max(abs(x-y) for x,y in zip(a,b)))
                start = now()
                last = start-.03
                tick = time.monotonic()
                while rclpy.ok():
                    rclpy.spin_once(node,timeout_sec=.025)
                    current = now()
                    if time.monotonic()-min(tick,actual['stamp'])>5 or current<start:
                        sys.exit('Нет обновлений времени или суставов. Проверьте Gazebo.')
                    if current-last < .025:
                        continue
                    tick, last = time.monotonic(), current
                    t = (current-start)/duration
                    for pub,q in zip(pubs,interpolate(a,b,t)):
                        pub.publish(Float64(data=q))
                    if t>=1:
                        break
                a = b
            if args!=['loop']:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
