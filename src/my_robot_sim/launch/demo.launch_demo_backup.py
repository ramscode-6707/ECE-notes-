from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_my_robot_sim = get_package_share_directory('my_robot_sim')

    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_my_robot_sim,
                'launch',
                'simulation.launch.py'
            )
        )
    )

    # Gazebo simulation clock -> ROS 2
    clock_bridge = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    # Gazebo LiDAR -> ROS 2 LaserScan
    lidar_bridge = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    # Start joint state broadcaster first
    joint_state_broadcaster = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'controller_manager', 'spawner',
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager'
        ],
        output='screen'
    )

    # Start diff-drive controller after the joint state broadcaster
    diff_drive_controller = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'controller_manager', 'spawner',
            'diff_drive_controller',
            '--controller-manager', '/controller_manager'
        ],
        output='screen'
    )

    obstacle_avoidance = Node(
        package='obstacle_avoidance',
        executable='obstacle_avoidance',
        output='screen'
    )

    return LaunchDescription([

        # 1. Gazebo + robot
        simulation_launch,

        # 2. Simulation clock
        TimerAction(
            period=2.0,
            actions=[clock_bridge]
        ),

        # 3. Start first controller
        TimerAction(
            period=3.0,
            actions=[joint_state_broadcaster]
        ),

        # 4. Start diff-drive after first controller
        TimerAction(
            period=4.0,
            actions=[diff_drive_controller]
        ),

        # 5. Start LiDAR bridge
        TimerAction(
            period=3.0,
            actions=[lidar_bridge]
        ),

        # 6. Start autonomous controller after everything else
        TimerAction(
            period=5.0,
            actions=[obstacle_avoidance]
        )
    ])
