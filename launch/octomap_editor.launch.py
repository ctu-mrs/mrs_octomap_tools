#!/usr/bin/env python3

import launch
import os

from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
        default_value="octomap",
        description="The namespace of the editor.",
    ))

    # #} end of uav_name

    # #{ log_level

    log_level = LaunchConfiguration('log_level')

    ld.add_action(DeclareLaunchArgument(name='log_level', default_value='info'))

    # #} end of log_level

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

    # #{ map_path

    map_path = LaunchConfiguration('map_path')

    ld.add_action(DeclareLaunchArgument(
        'map_path',
        default_value=os.path.join(os.path.expanduser('~'), 'maps'),
        description='Directory to load the maps from and save them into.'
    ))

    # #} end of map_path

    # #{ octree_type

    octree_type = LaunchConfiguration('octree_type')

    ld.add_action(DeclareLaunchArgument(
        'octree_type',
        default_value='octree',
        choices=['octree', 'color_octree'],
        description='Type of the edited octree.'
    ))

    plugin = IfElseSubstitution(
            condition=PythonExpression(['"', octree_type, '" == "color_octree"']),
            if_value='ColorOcTreeEditor',
            else_value='OcTreeEditor'
            )

    # #} end of octree_type

    # #{ editor node

    config_files = [
        this_pkg_path + '/config/octomap_editor.yaml'
    ]

    editor_node = ComposableNode(
        package=pkg_name,
        plugin=plugin,
        namespace=uav_name,
        name='octomap_editor',
        parameters=[
            {'config_files': config_files},
            {'custom_config': custom_config},
            {"map_path": map_path},
        ],
        remappings=[
            # topics out
            ("~/octomap_out", "~/octomap"),
        ],
    )

    # #} end of editor node

    # #{ container

    container_name = 'octomap_editor_container'

    ld.add_action(ComposableNodeContainer(
        namespace=uav_name,
        name=container_name,
        package='rclcpp_components',
        executable='component_container_mt',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        composable_node_descriptions=[editor_node],
    ))

    # #} end of container

    # #{ visualizer

    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(this_pkg_path + '/launch/octomap_rviz_visualizer.launch.py'),
        launch_arguments={
            'uav_name': uav_name,
            'log_level': log_level,
            'standalone': 'false',
            'container_name': ['/', uav_name, '/', container_name],
            'use_sim_time': 'false',
            'node_name': 'octomap_vis',
            'octomap_topic': 'octomap_editor/octomap',
            'octree_type': octree_type,
        }.items()
    ))

    # #} end of visualizer

    return ld
