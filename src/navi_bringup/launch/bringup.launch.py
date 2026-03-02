#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_name = 'navi_bringup'
    share_dir = get_package_share_directory(pkg_name)

    # ---- Launch args ----
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    nav2_params = LaunchConfiguration('params_file')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false'
    )

    declare_map_yaml = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(share_dir, 'maps', 'greenhouse_map.yaml')
    )

    declare_nav2_params = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(share_dir, 'config', 'nav2_params.yaml')
    )

    # ============================================================
    # 重要：map_serverは /map を出すだけ。TFの map は出さない。
    # あなたの方針（s_fusionの odom->base_link だけで行く）なら、
    # map->odom を static TF として追加して TF 木を繋げる。
    # ============================================================
    static_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        # x y z yaw pitch roll (実装によって引数順の表記差があるが、これは一般的な0固定)
        # map -> odom を完全一致として扱う
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        output='screen'
    )

    # ---- map_server (Nav2) ----
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'yaml_filename': map_yaml},
        ],
    )

    # ---- planner_server (Nav2) ----
    # 注意：planner_serverは内部で global_costmap を立ち上げ、TF(map<->base_link)が必須
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params],
    )

    # ---- lifecycle manager (Nav2) ----
    # controller_server等は起動しないので、管理対象も map_server と planner_server のみにする
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_nav2_min',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'autostart': True},
            {'node_names': ['map_server', 'planner_server']},
        ],
    )

    # ---- Your custom nodes ----
    cmd_vel_fsm_node = Node(
        package=pkg_name,
        executable='cmd_vel_fsm_node',
        name='cmd_vel_fsm_node',
        output='screen',
        # parameters=[ ... ]  # 必要ならここに
    )

    purepursuit = Node(
        package=pkg_name,
        executable='purepursuit',
        name='purepursuit',
        output='screen',
        # parameters=[ ... ]
    )

    turn_controller_node = Node(
        package=pkg_name,
        executable='turn_controller_node',
        name='turn_controller_node',
        output='screen',
        # parameters=[ ... ]
    )

    cmd_vel_and_state_csv_logger = Node(
        package=pkg_name,
        executable='cmd_vel_and_state_csv_logger',
        name='cmd_vel_and_state_csv_logger',
        output='screen',
        # parameters=[ ... ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map_yaml,
        declare_nav2_params,

        static_map_to_odom,

        map_server,
        planner_server,
        lifecycle_manager,

        cmd_vel_fsm_node,
        purepursuit,
        turn_controller_node,
        cmd_vel_and_state_csv_logger,
    ])

