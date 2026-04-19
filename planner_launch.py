import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    home = os.path.expanduser('~')
    map_yaml_path = os.path.join(home, 'ros2_ws/src/ras598_assignment_2/map.yaml')
    scout_script_path = os.path.join(home, 'ros2_ws/src/ras598_assignment_2/ras598_assignment_2/grading_scout.py')
    rviz_config_path = os.path.join(home, 'ros2_ws/src/ras598_assignment_2/planning.rviz')

    return LaunchDescription([
        # Stage Simulator
        ExecuteProcess(
            cmd=['bash', '-c', 'QT_QPA_PLATFORM=wayland ros2 launch stage_ros2 demo.launch.py world:=cave use_stamped_velocity:=false'],
            output='screen'
        ),

        # Map Server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{
                'yaml_filename': map_yaml_path,
                'use_sim_time': True
            }]
        ),

        # Lifecycle Manager
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            output='screen',
            parameters=[{'autostart': True, 'node_names': ['map_server']}]
        ),

        # Grading Scout
        ExecuteProcess(
            cmd=['python3', scout_script_path],
            output='screen'
        ),

        # RViz
        ExecuteProcess(
            cmd=['rviz2', '-d', rviz_config_path],
            output='screen'
        ),

        # Planner Node
        Node(
            package='ras598_assignment_2',
            executable='planner',
            name='planner_node',
            output='screen'
        ),
    ])