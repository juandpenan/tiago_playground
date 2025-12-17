# Copyright (c) 2025 Tiago Playground. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import subprocess
from os import environ, pathsep

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    SetEnvironmentVariable,
    IncludeLaunchDescription,
    OpaqueFunction
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start_gzserver(context, *args, **kwargs):
    pkg_path = get_package_share_directory('tiago_playground')

    # Get world_name first (from br2_gazebo_worlds)
    world_name = LaunchConfiguration('world_name').perform(context)
    base_world_path = None
    
    if world_name:
        # Try to load world from br2_gazebo_worlds
        try:
            br2_pkg_path = get_package_share_directory('br2_gazebo_worlds')
            base_world_path = os.path.join(br2_pkg_path, 'worlds', world_name + '.world')
            if not os.path.exists(base_world_path):
                print(f"Warning: World '{world_name}' not found in br2_gazebo_worlds")
                base_world_path = None
        except Exception as e:
            print(f"Warning: Could not access br2_gazebo_worlds: {e}")
            base_world_path = None
    
    # Get configuration file path for agents
    agents_config = LaunchConfiguration('agents_config').perform(context)
    
    if agents_config and agents_config != '':
        config_path = agents_config
        if not os.path.isabs(config_path):
            config_path = os.path.join(pkg_path, 'config', agents_config)
        
        world_output = os.path.join(pkg_path, 'worlds', 'generated_world.world')
        script_path = os.path.join(pkg_path, 'scripts', 'generate_world.py')
        
        print(f"Generating world from config: {config_path}")
        if base_world_path:
            print(f"Using base world: {base_world_path}")
            result = subprocess.run(
                ['python3', script_path, config_path, world_output, '--base-world', base_world_path],
                capture_output=True,
                text=True
            )
        else:
            result = subprocess.run(
                ['python3', script_path, config_path, world_output],
                capture_output=True,
                text=True
            )

        if result.returncode != 0:
            print(f"Error generating world: {result.stderr}")
            # Fallback to base world or empty world
            if base_world_path and os.path.exists(base_world_path):
                world = base_world_path
            else:
                world = os.path.join(pkg_path, 'worlds', 'empty.world')
        else:
            print(result.stdout)
            world = world_output
    else:
        # No agents config, just use the base world
        if base_world_path and os.path.exists(base_world_path):
            world = base_world_path
        else:
            world = os.path.join(pkg_path, 'worlds', 'empty.world')

    # Start the server under the gdb framework.
    debug = LaunchConfiguration('debug').perform(context)
    if debug == 'True':
        gazebo_server_cmd_line = (
            ['xterm', '-e', 'gdb', '-ex', 'run', '--args'] +
            ['gz', 'sim', world, '-r', '-s']
        )


    # start_gazebo_server_cmd = ExecuteProcess(
    #     cmd=gazebo_server_cmd_line, output='screen')

    start_gazebo_server_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                         'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -s ', world]}.items()
    )

    start_gazebo_client_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'),
                         'launch',
                         'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [' -g ']}.items(),
    )


    return [start_gazebo_server_cmd, start_gazebo_client_cmd]


def generate_launch_description():
    model_path = ''
    resource_path = ''

    # Add tiago_playground path
    pkg_path = get_package_share_directory('tiago_playground')
    model_path += os.path.join(pkg_path, 'models')
    resource_path += pkg_path + model_path

    # Also add br2_gazebo_worlds path for compatibility
    try:
        br2_pkg_path = get_package_share_directory('br2_gazebo_worlds')
        model_path += pathsep + os.path.join(br2_pkg_path, 'models')
        resource_path += pathsep + br2_pkg_path
    except Exception:
        pass

    if 'GZ_SIM_MODEL_PATH' in environ:
        model_path += pathsep + environ['GZ_SIM_MODEL_PATH']
    if 'GZ_SIM_RESOURCE_PATH' in environ:
        resource_path += pathsep + environ['GZ_SIM_RESOURCE_PATH']

    declare_world_name = DeclareLaunchArgument(
        'world_name', default_value='',
        description='World name from br2_gazebo_worlds to use as base (agents will be added to it)'
    )
    
    declare_agents_config = DeclareLaunchArgument(
        'agents_config',
        default_value='agents_config.yaml',
        description='YAML file with agent configuration (name or full path)'
    )
    declare_debug = DeclareLaunchArgument(
        'debug', default_value='False',
        choices=['True', 'False'],
        description='If debug start the gazebo world into a gdb session in an xterm terminal'
    )

    start_gazebo_server_cmd = OpaqueFunction(function=start_gzserver)

    # Create the launch description and populate
    ld = LaunchDescription()

    ld.add_action(SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', model_path))
    ld.add_action(SetEnvironmentVariable('GZ_SIM_MODEL_PATH', model_path))
    
    ld.add_action(declare_agents_config)
    ld.add_action(declare_debug)
    ld.add_action(declare_world_name)

    ld.add_action(start_gazebo_server_cmd)

    return ld
