import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    share = Path(get_package_share_directory('mobile_manipulator'))
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    base = LaunchConfiguration('base_only').perform(context) == 'true'
    world = share / 'description' / ('base.sdf' if base else 'lab.sdf')
    paths = str(share/'models') + os.pathsep + os.getenv('GZ_SIM_RESOURCE_PATH','')
    sim = ExecuteProcess(cmd=['gz','sim','-r'] + (['-s'] if headless else []) + [str(world)],
                         additional_env={'GZ_SIM_RESOURCE_PATH':paths},
                         output='screen', on_exit=[Shutdown(reason='Gazebo closed')])
    if base:
        return [sim]
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
              '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
              '/model/wildthumper/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry']
    topics += [f'/arm/j{i}/target@std_msgs/msg/Float64]gz.msgs.Double' for i in range(1,7)]
    bridge = Node(package='ros_gz_bridge',executable='parameter_bridge',
                  arguments=topics,output='screen',parameters=[{'use_sim_time':True}])
    robot = (share/'description/robot.urdf').read_text()
    state = Node(package='robot_state_publisher',executable='robot_state_publisher',
                 parameters=[{'use_sim_time':True,'robot_description':ParameterValue(robot,value_type=str)}])
    nodes = [sim,bridge,state]
    if not headless:
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/lab.rviz')],
                          parameters=[{'use_sim_time':True}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(key,default_value='false',choices=['true','false'])
        for key in ('headless','base_only')
    ] + [OpaqueFunction(function=start)])
