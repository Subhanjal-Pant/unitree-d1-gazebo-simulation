# Scout Mini coverage path following (Fields2Cover + Nav2) — Gazebo, ROS 2 Humble

An AgileX Scout Mini drives a complete coverage path over a field in Gazebo Classic.
[Fields2Cover](https://github.com/Fields2Cover/Fields2Cover) plans the path (headland,
parallel passes, snake order, U-turns) and the Nav2 MPPI controller follows it.
The Gazebo world shows the field, headland and crop rows, and a side-mounted RGB-D
camera looks at the plants.

## Setup (once)

Inside the dev container, from the workspace root:

```bash
sudo apt update
sudo apt install -y ros-humble-fields2cover ros-humble-navigation2 ros-humble-nav2-mppi-controller
bash src/f2c_scout_planner/tools/setup_scout_model.sh src   # downloads + adapts the Scout model
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch f2c_scout_planner sim.launch.py controller:=mppi op_width:=1.2
```

Useful options: `field_length:=15.0 field_width:=8.0`, `route_type:=boustrophedon`,
`controller:=rpp` (Nav2 Regulated Pure Pursuit) or `controller:=pure_pursuit` (own
controller), `crop_collision:=true` (solid plants), `follow:=false` (plan only).
Write numbers with a decimal point (`15.0`).

The terminal prints the deviation from the planned path every 10 s
(`[mppi] ... straight: mean ... cm, max ... cm | turn: mean ... cm, max ... cm`).

Camera topics: `/scout_mini/side_camera/image_raw`, `/scout_mini/side_camera/depth/image_raw`,
`/scout_mini/side_camera/points`.

## How it fits together

| Part | What it does |
|---|---|
| `src/coverage_path_node.cpp` | Fields2Cover: headland, passes, route order, Dubins U-turns → `/coverage_path` |
| `scripts/nav2_path_sender.py` | Adds a straight lead-in to the first row and sends the path to Nav2 |
| `config/nav2_controllers.yaml` | Nav2 controller server: MPPI and RPP |
| `scripts/path_follower.py` | Own Pure Pursuit controller (alternative to Nav2) |
| `scripts/tracking_error.py` | Measures distance from the planned path (rows vs turns) |
| `launch/field_world.py` | Generates the Gazebo field (headland, crop rows) from the same settings |
| `launch/side_camera.py` | Side RGB-D camera definition (added to the model by the setup script) |
| `tools/setup_scout_model.sh` | Downloads the Scout model and applies the changes listed below |

## Limitations

- Simulation only. Odometry is Gazebo ground truth (no wheel encoder / IMU / GPS fusion).
- The field is a synthetic rectangle; plants are visual only; no obstacles.
- Nav2's obstacle layer is disabled (the LiDAR marked the ground as an obstacle when the robot pitched).
- Scout model friction, torque and acceleration were changed so the skid-steer robot can turn;
  these values are not validated against the real robot.
- Nav2 controllers use mostly default parameters.

## Credits

- **Scout Mini Gazebo model:** not included in this repository. `tools/setup_scout_model.sh`
  downloads it from [bascetta74/ugv_gazebo_sim](https://github.com/bascetta74/ugv_gazebo_sim)
  (commit `3b9de23`), a ROS 2 port of [agilexrobotics/ugv_gazebo_sim](https://github.com/agilexrobotics/ugv_gazebo_sim)
  by AgileX Robotics, and applies these changes: Gazebo model-path fix, simplified collision
  shapes, wheel friction (sideways μ = 0.3), wheel torque 40 N·m, wheel acceleration 10 rad/s²,
  hidden LiDAR rays, and a side RGB-D camera. Please check those repositories for their license terms.
- **Fields2Cover** (Gonzalo Mier et al., BSD-3) and **Nav2** (Open Navigation, Apache-2.0) are used as installed ROS packages.

Author: Subhanjal Pant
