"""
warehouse_navigation.launch.py
==============================
Launches all nodes for the Warehouse Navigation System:

  1. warehouse_map_server  – publishes the procedural warehouse map
  2. simulated_robot       – simulates robot kinematics + odometry + TF
  3. robot_navigator       – A* planner + velocity controller
  4. task_manager          – high-level mission sequencer (demo mode)
  5. rviz2                 – visualisation (optional, set launch_rviz:=true)

Usage:
  ros2 launch warehouse_navigation warehouse_navigation.launch.py
  ros2 launch warehouse_navigation warehouse_navigation.launch.py launch_rviz:=true
  ros2 launch warehouse_navigation warehouse_navigation.launch.py demo_mode:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='Launch RViz2 for visualisation'
    )
    demo_mode_arg = DeclareLaunchArgument(
        'demo_mode',
        default_value='true',
        description='Run automatic demo mission sequence'
    )
    demo_delay_arg = DeclareLaunchArgument(
        'demo_delay',
        default_value='3.0',
        description='Seconds between demo tasks'
    )
    start_x_arg = DeclareLaunchArgument(
        'start_x', default_value='1.0',
        description='Robot start X position (metres)'
    )
    start_y_arg = DeclareLaunchArgument(
        'start_y', default_value='1.0',
        description='Robot start Y position (metres)'
    )

    pkg_share = FindPackageShare('warehouse_navigation')
    rviz_config = PathJoinSubstitution([pkg_share, 'rviz', 'warehouse.rviz'])


    map_server_node = Node(
        package='warehouse_navigation',
        executable='warehouse_map_server.py',
        name='warehouse_map_server',
        output='screen',
        parameters=[],
    )

    sim_robot_node = Node(
        package='warehouse_navigation',
        executable='simulated_robot.py',
        name='simulated_robot',
        output='screen',
        parameters=[{
            'start_x':   LaunchConfiguration('start_x'),
            'start_y':   LaunchConfiguration('start_y'),
            'start_yaw': 0.0,
            'dt':        0.05,
        }],
    )

    navigator_node = Node(
        package='warehouse_navigation',
        executable='robot_navigator.py',
        name='robot_navigator',
        output='screen',
        parameters=[],
    )

    task_manager_node = TimerAction(
        period=2.0,
        actions=[Node(
            package='warehouse_navigation',
            executable='task_manager.py',
            name='warehouse_task_manager',
            output='screen',
            parameters=[{
                'demo_mode':  LaunchConfiguration('demo_mode'),
                'demo_delay': LaunchConfiguration('demo_delay'),
            }],
        )],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('launch_rviz')),
        output='screen',
    )

    return LaunchDescription([
        launch_rviz_arg,
        demo_mode_arg,
        demo_delay_arg,
        start_x_arg,
        start_y_arg,
        LogInfo(msg='🏭 Starting Warehouse Navigation System...'),
        map_server_node,
        sim_robot_node,
        navigator_node,
        task_manager_node,
        rviz_node,
    ])
