"""PCB 로봇 URDF를 읽어 robot_description과 정적 TF를 방송한다.

turtlebot3_gazebo/launch/robot_state_publisher.launch.py를 바탕으로,
TURTLEBOT3_MODEL 관련 부분을 지우고 final_project/urdf/pcb_robot.urdf를 읽도록 바꿨다.
URDF의 joint가 모두 fixed라서 base_footprint -> base_link -> base_scan, 바퀴 4개가
/tf_static으로 한 번 방송된다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    urdf_path = os.path.join(
        get_package_share_directory('final_project'), 'urdf', 'pcb_robot.urdf')
    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation (Gazebo) clock if true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': robot_desc,
            }],
        ),
    ])
