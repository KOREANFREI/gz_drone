import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch.actions import TimerAction

def generate_launch_description():
    # 1) Gazebo 실행 (3번 터미널에서 하던 것 그대로)
    start_gazebo_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '/home/user/ros2_ws/gz_ros2_drone_ws/warehouse_env.sdf'],
        output='screen',
        emulate_tty=True,
    )

    # 2) ROS ↔ Gazebo 브리지 (2번 터미널에서 하던 것 그대로)
    bridge_args = [
        '/X4/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
        '/model/X4/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
    ]

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        arguments=bridge_args,
    )

    # 3) 드론 순회 노드 (3번 터미널에서 하던 것 그대로)
    drone_patrol_node = Node(
        package='project',
        executable='drone_patrol_node',
        name='drone_patrol_commander',
        output='screen',
        # sim time 아예 안 씀
    )

    # 4) 브리지가 올라올 시간을 조금 주고 드론 노드 실행
    delayed_drone_start = TimerAction(
        period=3.0,
        actions=[drone_patrol_node]
    )

    return LaunchDescription([
        start_gazebo_server,
        bridge_node,
        delayed_drone_start,
    ])
