#!/usr/bin/env python3

import launch
import os

from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
        IfElseSubstitution,
        EnvironmentVariable,
        LaunchConfiguration,
        PathJoinSubstitution,
        PythonExpression,
        )

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    ld = launch.LaunchDescription()

    pkg_name = "mrs_octomap_tools"

    this_pkg_path = get_package_share_directory(pkg_name)

    # #{ uav_name

    uav_name = LaunchConfiguration('uav_name')

    ld.add_action(DeclareLaunchArgument(
        'uav_name',
        default_value=os.getenv('UAV_NAME', "uav1"),
        description="The uav name used for namespacing.",
    ))

    # #} end of uav_name

    # #{ log_level

    ld.add_action(DeclareLaunchArgument(name='log_level', default_value='info'))

    # #} end of log_level

    # #{ standalone

    standalone = LaunchConfiguration('standalone')

    ld.add_action(DeclareLaunchArgument(
        'standalone',
        default_value='true',
        description='Whether to start a as a standalone or load into an existing container.'
    ))

    # #} end of standalone

    # #{ container_name

    container_name = LaunchConfiguration('container_name')

    ld.add_action(DeclareLaunchArgument(
        'container_name',
        default_value='',
        description='Name of an existing container to load into (if standalone is false)'
    ))

    # #} end of container_name

    # #{ use_sim_time

    use_sim_time = LaunchConfiguration('use_sim_time')

    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value=os.getenv('USE_SIM_TIME', "false"),
        description="Should the node subscribe to sim time?",
    ))

    # #} end of use_sim_time

    # #{ custom_config

    custom_config = LaunchConfiguration('custom_config')

    # this adds the args to the list of args available for this launch files
    # these args can be listed at runtime using -s flag
    # default_value is required to if the arg is supposed to be optional at launch time
    ld.add_action(DeclareLaunchArgument(
        'custom_config',
        default_value="",
        description="Path to the custom configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
        ))

    # behaviour:
    #     custom_config == "" => custom_config: ""
    #     custom_config == "/<path>" => custom_config: "/<path>"
    #     custom_config == "<path>" => custom_config: "$(pwd)/<path>"
    custom_config = IfElseSubstitution(
            condition=PythonExpression(['"', custom_config, '" != "" and ', 'not "', custom_config, '".startswith("/")']),
            if_value=PathJoinSubstitution([EnvironmentVariable('PWD'), custom_config]),
            else_value=custom_config
            )

    # #} end of custom_config

    # #{ node_name

    node_name = LaunchConfiguration('node_name')

    ld.add_action(DeclareLaunchArgument(
        'node_name',
        default_value='octomap_rviz_visualizer',
        description='Name of the visualizer node.'
    ))

    # #} end of node_name

    # #{ octomap_topic

    octomap_topic = LaunchConfiguration('octomap_topic')

    ld.add_action(DeclareLaunchArgument(
        'octomap_topic',
        default_value='octomap_server/octomap_global_full',
        description='The octomap topic to visualize.'
    ))

    # #} end of octomap_topic

    # #{ octree_type

    octree_type = LaunchConfiguration('octree_type')

    ld.add_action(DeclareLaunchArgument(
        'octree_type',
        default_value='octree',
        choices=['octree', 'color_octree'],
        description='Type of the visualized octree.'
    ))

    plugin = IfElseSubstitution(
            condition=PythonExpression(['"', octree_type, '" == "color_octree"']),
            if_value='ColorOcTreeVisualizer',
            else_value='OcTreeVisualizer'
            )

    # #} end of octree_type

    # #{ visualizer node

    config_files = [
        this_pkg_path + '/config/octomap_rviz_visualizer.yaml'
    ]

    visualizer_node = ComposableNode(
        package=pkg_name,
        plugin=plugin,
        namespace=uav_name,
        name=node_name,
        parameters=[
            {'config_files': config_files},
            {'custom_config': custom_config},
            {"use_sim_time": use_sim_time},
        ],
        remappings=[
            # topics in
            ("~/octomap_in", octomap_topic),
            # topics out
            ("~/occupied_cells_vis_array_out", "~/occupied_cells_vis_array"),
            ("~/occupied_cells_vis_array_throttled_out", "~/occupied_cells_vis_array_throttled"),
            ("~/free_cells_vis_array_out", "~/free_cells_vis_array"),
            ("~/free_cells_vis_array_throttled_out", "~/free_cells_vis_array_throttled"),
            ("~/octomap_point_cloud_centers_out", "~/octomap_point_cloud_centers"),
            ("~/octomap_free_centers_out", "~/octomap_free_centers"),
        ],
    )

    # #} end of visualizer node

    # #{ load into container

    ld.add_action(LoadComposableNodes(
        target_container=container_name,
        composable_node_descriptions=[visualizer_node],
        condition=UnlessCondition(standalone)
    ))

    # #} end of load into container

    # #{ standalone container

    ld.add_action(ComposableNodeContainer(
        namespace=uav_name,
        name=[node_name, '_container'],
        package='rclcpp_components',
        executable='component_container_mt',
        output='screen',
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        composable_node_descriptions=[visualizer_node],
        condition=IfCondition(standalone)
    ))

    # #} end of standalone container

    return ld
