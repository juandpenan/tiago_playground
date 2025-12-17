#!/usr/bin/env python3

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

"""
Script to generate a Gazebo world file with dynamic agents based on YAML configuration.
Agents will walk between specified waypoints at a constant velocity.
"""

import argparse
import yaml
import math
import sys
import os


def calculate_distance(point1, point2):
    """Calculate Euclidean distance between two 3D points."""
    return math.sqrt(
        (point2[0] - point1[0])**2 +
        (point2[1] - point1[1])**2 +
        (point2[2] - point1[2])**2
    )


def calculate_yaw(point1, point2):
    """
    Calculate yaw angle to face from point1 to point2.
    
    Args:
        point1: Starting point [x, y, z]
        point2: Target point [x, y, z]
    
    Returns:
        Yaw angle in radians
    """
    dx = point2[0] - point1[0]
    dy = point2[1] - point1[1]
    return math.atan2(dy, dx)


def normalize_angle(angle):
    """Normalize angle to [-pi, pi] range."""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle < -math.pi:
        angle += 2 * math.pi
    return angle


def shortest_angular_distance(from_angle, to_angle):
    """Calculate shortest angular distance between two angles."""
    diff = normalize_angle(to_angle - from_angle)
    return diff


def generate_trajectory_script(waypoints, velocity, angular_velocity):
    """
    Generate Gazebo actor trajectory script with orientation.
    
    Args:
        waypoints: List of [x, y, z] coordinates
        velocity: Walking velocity in m/s
        angular_velocity: Angular velocity in rad/s for turning
    
    Returns:
        String containing the trajectory script XML
    """
    script = "              <trajectory id='0' type='walking'>\n"
    
    current_time = 0.0
    current_yaw = 0.0
    
    # Calculate initial yaw (facing first waypoint to second)
    if len(waypoints) > 1:
        current_yaw = calculate_yaw(waypoints[0], waypoints[1])
    
    for i, waypoint in enumerate(waypoints):
        # Calculate target yaw (direction to next waypoint)
        if i < len(waypoints) - 1:
            target_yaw = calculate_yaw(waypoint, waypoints[i + 1])
        else:
            # Last waypoint: face toward first waypoint
            target_yaw = calculate_yaw(waypoint, waypoints[0])
        
        # Calculate angular distance and rotation time
        angular_distance = abs(shortest_angular_distance(current_yaw, target_yaw))
        rotation_time = angular_distance / angular_velocity if angular_velocity > 0 else 0.0
        
        # Add rotation waypoint (rotate in place before moving)
        if rotation_time > 0.01:  # Only add if significant rotation needed
            script += f"                <waypoint>\n"
            script += f"                  <time>{current_time:.2f}</time>\n"
            script += (f"                  <pose>{waypoint[0]:.2f} {waypoint[1]:.2f} "
                      f"{waypoint[2]:.2f} 0 0 {current_yaw:.4f}</pose>\n")
            script += f"                </waypoint>\n"
            
            current_time += rotation_time
            current_yaw = target_yaw
        
        # Add movement waypoint (after rotation)
        script += f"                <waypoint>\n"
        script += f"                  <time>{current_time:.2f}</time>\n"
        script += (f"                  <pose>{waypoint[0]:.2f} {waypoint[1]:.2f} "
                  f"{waypoint[2]:.2f} 0 0 {current_yaw:.4f}</pose>\n")
        script += f"                </waypoint>\n"
        
        # Calculate time to next waypoint (linear movement)
        if i < len(waypoints) - 1:
            distance = calculate_distance(waypoint, waypoints[i + 1])
            travel_time = distance / velocity
            current_time += travel_time
    
    # Add final waypoint to return to start (loop)
    if len(waypoints) > 0:
        # Calculate rotation to face start
        target_yaw = calculate_yaw(waypoints[-1], waypoints[0])
        angular_distance = abs(shortest_angular_distance(current_yaw, target_yaw))
        rotation_time = angular_distance / angular_velocity if angular_velocity > 0 else 0.0
        
        if rotation_time > 0.01:
            script += f"                <waypoint>\n"
            script += f"                  <time>{current_time:.2f}</time>\n"
            script += (f"                  <pose>{waypoints[-1][0]:.2f} {waypoints[-1][1]:.2f} "
                      f"{waypoints[-1][2]:.2f} 0 0 {current_yaw:.4f}</pose>\n")
            script += f"                </waypoint>\n"
            
            current_time += rotation_time
            current_yaw = target_yaw
        
        # Move back to start
        distance = calculate_distance(waypoints[-1], waypoints[0])
        travel_time = distance / velocity
        current_time += travel_time
        
        script += f"                <waypoint>\n"
        script += f"                  <time>{current_time:.2f}</time>\n"
        script += (f"                  <pose>{waypoints[0][0]:.2f} {waypoints[0][1]:.2f} "
                  f"{waypoints[0][2]:.2f} 0 0 {current_yaw:.4f}</pose>\n")
        script += f"                </waypoint>\n"
    
    script += "              </trajectory>\n"
    
    return script


def generate_actor(agent_name, waypoints, velocity, angular_velocity):
    """
    Generate Gazebo actor XML.
    
    Args:
        agent_name: Name of the agent
        waypoints: List of [x, y, z] coordinates
        velocity: Walking velocity in m/s
        angular_velocity: Angular velocity in rad/s
    
    Returns:
        String containing the actor XML
    """
    if not waypoints or len(waypoints) < 2:
        print(f"Warning: Agent {agent_name} needs at least 2 waypoints. Skipping.")
        return ""
    
    trajectory = generate_trajectory_script(waypoints, velocity, angular_velocity)
    
    actor_xml = f"""
    <actor name='{agent_name}'>
      <skin>
        <filename>https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae</filename>
        <scale>1.0</scale>
      </skin>
      <animation name='walking'>
        <filename>https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae</filename>
        <interpolate_x>true</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.000000</delay_start>
        <auto_start>true</auto_start>
{trajectory}
      </script>
    </actor>
"""
    
    return actor_xml


def generate_world_file(config, output_path, base_world_path=None):
    """
    Generate complete Gazebo world file.
    
    Args:
        config: Dictionary containing the configuration
        output_path: Path to save the generated world file
        base_world_path: Path to base world file to append agents to (optional)
    """
    velocity = config.get('velocity', 1.0)
    angular_velocity = config.get('angular_velocity', 1.5)  # rad/s (~86 deg/s, typical human)
    agents = config.get('agents', [])
    
    # If base world is provided, load and modify it
    if base_world_path and os.path.exists(base_world_path):
        print(f"Loading base world from: {base_world_path}")
        try:
            with open(base_world_path, 'r') as f:
                base_content = f.read()
            
            # Find the closing </world> tag and insert agents before it
            world_close_tag = '</world>'
            if world_close_tag in base_content:
                # Generate actors
                actors_xml = "\n    <!-- Dynamic Agents -->\n"
                for agent in agents:
                    agent_name = agent.get('name', 'unnamed_agent')
                    waypoints = agent.get('waypoints', [])
                    actor_xml = generate_actor(agent_name, waypoints, velocity, angular_velocity)
                    actors_xml += actor_xml
                
                # Insert actors before closing world tag
                world_content = base_content.replace(world_close_tag, actors_xml + '\n  ' + world_close_tag)
            else:
                print("Warning: Could not find </world> tag in base world file")
                world_content = base_content
        except Exception as e:
            print(f"Error loading base world: {e}. Creating new world instead.", file=sys.stderr)
            world_content = generate_default_world(agents, velocity, angular_velocity)
    else:
        # Create a new world from scratch
        world_content = generate_default_world(agents, velocity, angular_velocity)
    
    # Write to file
    try:
        with open(output_path, 'w') as f:
            f.write(world_content)
        print(f"Successfully generated world file: {output_path}")
        print(f"Created {len(agents)} agents with velocity {velocity} m/s and "
              f"angular velocity {angular_velocity} rad/s")
    except Exception as e:
        print(f"Error writing world file: {e}", file=sys.stderr)
        sys.exit(1)


def generate_default_world(agents, velocity, angular_velocity):
    """
    Generate a default world file from scratch.
    
    Args:
        agents: List of agent configurations
        velocity: Walking velocity in m/s
        angular_velocity: Angular velocity in rad/s
    
    Returns:
        String containing the complete world XML
    """
    # Start building the world file
    world_content = """<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="dynamic_agents_world">
    
    <!-- Physics -->
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    
    <!-- Plugins -->
    <plugin
      filename="gz-sim-physics-system"
      name="gz::sim::systems::Physics">
    </plugin>
    <plugin
      filename="gz-sim-user-commands-system"
      name="gz::sim::systems::UserCommands">
    </plugin>
    <plugin
      filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster">
    </plugin>
    
    <!-- Lighting -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    
    <!-- Ground Plane -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
            <specular>0.8 0.8 0.8 1</specular>
          </material>
        </visual>
      </link>
    </model>
    
    <!-- Dynamic Agents -->
"""
    
    # Add all actors
    for agent in agents:
        agent_name = agent.get('name', 'unnamed_agent')
        waypoints = agent.get('waypoints', [])
        actor_xml = generate_actor(agent_name, waypoints, velocity, angular_velocity)
        world_content += actor_xml
    
    # Close the world file
    world_content += """
  </world>
</sdf>
"""
    
    return world_content


def main():
    """Main function."""
    parser = argparse.ArgumentParser(
        description='Generate Gazebo world file with dynamic agents from YAML config'
    )
    parser.add_argument(
        'config_file',
        type=str,
        help='Path to YAML configuration file'
    )
    parser.add_argument(
        'output_file',
        type=str,
        help='Path to output world file'
    )
    parser.add_argument(
        '--base-world',
        type=str,
        default=None,
        help='Path to base world file to append agents to (optional)'
    )
    
    args = parser.parse_args()
    
    # Load configuration
    try:
        with open(args.config_file, 'r') as f:
            config = yaml.safe_load(f)
    except FileNotFoundError:
        print(f"Error: Configuration file '{args.config_file}' not found", file=sys.stderr)
        sys.exit(1)
    except yaml.YAMLError as e:
        print(f"Error parsing YAML file: {e}", file=sys.stderr)
        sys.exit(1)
    
    # Generate world file
    generate_world_file(config, args.output_file, args.base_world)


if __name__ == '__main__':
    main()
