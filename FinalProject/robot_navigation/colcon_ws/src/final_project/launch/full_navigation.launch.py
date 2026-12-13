"""실제 PCB 로봇 자율주행에 필요한 것을 명령어 하나로 실행한다.

  1. pcb_robot_state_publisher  : URDF -> 정적 TF (base_footprint -> base_link -> base_scan)
  2. odom_dynamic_tf            : ESP32 /odom -> 동적 TF (odom -> base_footprint)
  3. nav_bringup_final          : map_server + AMCL (또는 slam_toolbox) + planner + MPPI + BT
  4. rviz2 -d final_config.rviz

micro-ROS Agent는 별도 터미널에서 실행한다 (README 실행 방법 참고).

사용 예:
  ros2 launch final_project full_navigation.launch.py                 # final_map으로 자율주행
  ros2 launch final_project full_navigation.launch.py slam:=True      # 실물 맵핑
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_dir = get_package_share_directory('final_project')
    launch_dir = os.path.join(pkg_dir, 'launch')

    # git clone 후 map / rviz / BT 파일을 cp로 옮겨 두는 위치 (README 2장)
    ws_dir = os.path.join(os.path.expanduser('~'), 'robot_navigation', 'colcon_ws')

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')
    rviz_config = LaunchConfiguration('rviz_config')
    robot_radius = LaunchConfiguration('robot_radius')

    # nav2_params.yaml은 narrow_world(TurtleBot3 burger, 반지름 0.105m) 기준으로 튜닝했다.
    # PCB 로봇은 바퀴 바깥 끝까지 약 x ±0.114, y ±0.088m라서 감싸는 원의 반지름이 약 0.145m이므로
    # 실제 로봇을 띄울 때만 robot_radius를 덮어쓴다 (local, global 둘 다).
    params_file = RewrittenYaml(
        source_file=os.path.join(pkg_dir, 'config', 'nav2_params.yaml'),
        param_rewrites={'robot_radius': robot_radius},
        convert_types=True,
    )

    declare_args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('slam', default_value='False',
                              description='True: slam_toolbox로 맵핑, False: map + AMCL'),
        DeclareLaunchArgument('map', default_value=os.path.join(ws_dir, 'map', 'final_map.yaml')),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(ws_dir, 'rviz', 'final_config.rviz')),
        DeclareLaunchArgument('robot_radius', default_value='0.15',
                              description='PCB 로봇 반지름 (costmap)'),
    ]

    # 1. 정적 TF
    state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pcb_robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # 2. 동적 TF
    odom_tf = Node(
        package='final_project',
        executable='odom_dynamic_tf',
        name='odom_dynamic_tf',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 3. Nav2
    nav_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'nav_bringup_final.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam': slam,
            'map': map_yaml,
            'params_file': params_file,
            'autostart': 'true',
        }.items(),
    )

    # 4. RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription(declare_args + [state_publisher, odom_tf, nav_bringup, rviz])
