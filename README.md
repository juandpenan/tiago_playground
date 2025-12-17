# Tiago Playground

A ROS2 package for simulating the TIAGo robot in Gazebo with dynamic human agents. This package generates Gazebo world files with configurable agents that walk between waypoints, creating realistic human-robot interaction scenarios.

## Features

- **Dynamic World Generation**: Automatically generate Gazebo world files from YAML configuration
- **Multiple Walking Agents**: Support for multiple human-like agents with realistic motion
- **Waypoint-based Navigation**: Agents follow predefined waypoints with physics-based timing
- **Orientation Control**: Agents rotate to face their movement direction using linear interpolation
- **Base World Extension**: Append agents to existing Gazebo worlds from br2_gazebo_worlds
- **Full TIAGo Integration**: Spawn TIAGo robot with all standard capabilities (navigation, manipulation, etc.)

## Installation

### Prerequisites

- ROS2 Jazzy
- Gazebo Harmonic
- Python 3
- Git

### Step 1: Create Workspace

```bash
mkdir -p ~/tiago_ws/src
cd ~/tiago_ws/src
```

### Step 2: Clone This Repository

```bash
git clone https://github.com/juandpenan/tiago_playground.git
```

### Step 3: Install Dependencies

```bash
cd ~/tiago_ws
vcs import src < src/tiago_playground/tiago_playground.repos
```

### Step 4: Install ROS Dependencies

```bash
cd ~/tiago_ws
rosdep install --from-paths src --ignore-src -r -y
```

### Step 5: Build the Workspace

```bash
cd ~/tiago_ws
colcon build
source install/setup.bash
```

## Configuration

### Agent Configuration

Agents are configured using YAML files in the `config/` directory. The default configuration is `agents_config.yaml`.

#### Configuration File Structure

```yaml
agents:
  - name: "person_1"
    waypoints:
      - [x1, y1, z1]  # First waypoint [meters]
      - [x2, y2, z2]  # Second waypoint
      - [x3, y3, z3]  # Third waypoint
      # ... more waypoints
    
  - name: "person_2"
    waypoints:
      - [x1, y1, z1]
      - [x2, y2, z2]
      # ... more waypoints

# Common velocity for all agents (m/s) - typical human walking speed
velocity: 0.8

# Angular velocity for turning (rad/s) - typical human rotation speed
# 1.2 rad/s ≈ 69 degrees/second
angular_velocity: 1.2
```

#### Configuration Parameters

- **agents**: List of agent definitions
  - **name**: Unique identifier for the agent (string)
  - **waypoints**: List of [x, y, z] coordinates in meters that the agent will walk between
- **velocity**: Walking speed in meters per second (default: 0.8 m/s for indoor walking)
- **angular_velocity**: Turning speed in radians per second (default: 1.2 rad/s)

#### Example Configurations

**Simple Patrol Pattern**
```yaml
agents:
  - name: "security_guard"
    waypoints:
      - [0.0, 0.0, 1.0]
      - [10.0, 0.0, 1.0]
      - [10.0, 10.0, 1.0]
      - [0.0, 10.0, 1.0]

velocity: 1.0
angular_velocity: 1.5
```

**Multiple Agents with Different Paths**
```yaml
agents:
  - name: "person_bedroom"
    waypoints:
      - [-3.0, 4.0, 1.0]
      - [-3.0, 2.0, 1.0]
      - [-1.0, 0.0, 1.0]
      - [2.0, -1.0, 1.0]
  
  - name: "person_kitchen"
    waypoints:
      - [3.0, 3.5, 1.0]
      - [1.0, 4.0, 1.0]
      - [-1.0, 4.5, 1.0]

velocity: 0.8
angular_velocity: 1.2
```

### Creating Custom Agent Paths

1. **Identify your environment**: Look at the world you're using to understand the layout
2. **Place waypoints**: Define waypoints that make sense for human movement (hallways, rooms, doorways)
3. **Consider z-coordinate**: Usually set to 1.0 for ground level walking
4. **Test and adjust**: Run the simulation and adjust waypoints if agents collide with obstacles

## Usage

### Basic Launch

Launch TIAGo in a world with dynamic agents:

```bash
ros2 launch tiago_playground tiago_playground_gazebo.launch.py \
  world_name:=house \
  is_public_sim:=True \
  use_agents:=True
```

