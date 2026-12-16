<div align="center">

# 🛰️ MIVIA Rover — Virtual Geofencing

**UWB-based localization · Predictive boundary control · ROS 2 teleoperation**

![ROS 2](https://img.shields.io/badge/ROS_2-Robotics-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![UWB](https://img.shields.io/badge/Localization-UWB-00897B)
![DualSense](https://img.shields.io/badge/Controller-DualSense-003791?logo=playstation&logoColor=white)
![Status](https://img.shields.io/badge/Status-Development-orange)

*Drive freely within a virtual boundary, with software-assisted motion constraints.*

</div>

## Overview

This project extends the MIVIA Rover ROS 2 architecture with a virtual geofencing system. The operator manually drives the rover using a Sony DualSense controller, while a supervisory node is designed to limit motion toward the boundaries of a configurable convex polygon.

The system uses Ultra-Wideband (UWB) position and quality measurements from the rover's existing DWM1001 driver. Its objective is to preserve manual driving freedom while progressively reducing outward velocity near the perimeter and allowing motion back toward the permitted area.

The project is intended to run onboard the rover, without relying on an external computer during field demonstrations. The actual perimeter and anchor placement are deployment-specific.

## Features

- 🎮 DualSense teleoperation with configurable velocity limits and deadzone.
- 📡 UWB position and quality-factor processing.
- 📐 Configurable convex polygon geofence.
- 🔮 Short-horizon position prediction.
- 🛑 Direction-dependent progressive slowdown and stopping logic.
- 📊 Quality-derived position covariance and optional exponential smoothing.
- ⏱️ Watchdog logic for missing localization and command updates.

> [!IMPORTANT]
> This repository is a development implementation, not a validated safety system. Integration issues in the current snapshot must be resolved before field deployment (see [Integration status](#integration-status)).

## System architecture

The diagram uses the actual executable, class and topic names from the repository. It represents the intended logical flow, not an isolated command pipeline: the current implementation shares `/cmd_vel_lss` between input and output.

```mermaid
flowchart TD
    PAD[DualSense Controller] --> JOY["joy_node / dualsense_driver"]
    JOY -->|/joy| DS["DualsenseNode / dualsense_node"]
    DS -->|/cmd_vel_lss| GEO["InFenceNode / in_fence_node"]
    UWB[DWM1001 driver] -->|Position + QF| POSE["UwbPoseNode / uwb_pose_node"]
    POSE -->|/uwb_pos_Qf_or| GEO
    GEO -->|/cmd_vel_lss| ROVER[MIVIA Rover]
    GEO -. shared topic feedback .-> GEO
```

### ROS 2 nodes

| Executable | ROS 2 node name | Python class / source | Responsibility |
| --- | --- | --- | --- |
| `joy_node` (package `joy`) | `dualsense_driver` | External driver | Publishes controller input on `/joy`. |
| `dualsense_node` | `dualsense_node` | `DualsenseNode` (`dualsense_node.py`) | Converts joystick axes into velocity commands. |
| `uwb_pose_node` | `uwb_pose_node` | `UwbPoseNode` (`uwb_pose_node.py`) | Combines UWB position and quality, estimates course and publishes pose with covariance. |
| `in_fence_node` | `in_fence_node` (launch override: `in_fence_vertices_node`) | `InFenceNode` (`in_node.py`) | Predicts motion, evaluates polygon edges and scales linear velocity. |

`uwb_codec.py` is a helper module, not a standalone ROS 2 node. It converts quality factors into uncertainty and encodes/decodes pose messages.

> [!NOTE]
> `infence.launch.py` currently requests the executable `in_node`, whereas `setup.py` registers `in_fence_node`. The diagram uses the registered executable name. The shared velocity topic must also be separated before deployment.

### ROS 2 interfaces

| Topic | Message type | Purpose |
| --- | --- | --- |
| `/joy` | `sensor_msgs/msg/Joy` | Controller input |
| `/dwm1001_les_mode/tag/position` | `geometry_msgs/msg/PointStamped` | UWB position |
| `/dwm1001_les_mode/tag/quality` | `dwm1001_msg/msg/Float64Stamped` or `std_msgs/msg/Float64` | UWB quality factor |
| `/uwb_pos_Qf_or` | `geometry_msgs/msg/PoseWithCovariance` | Position, estimated course and covariance |
| `/cmd_vel_lss` | `geometry_msgs/msg/Twist` | Currently shared by raw and filtered commands; separation required |

## How geofencing works

### 1. UWB localization

The existing UWB driver supplies position estimates and a quality factor (QF) between 0 and 100. The pose node maps QF to a position standard deviation using:

$$\sigma(QF)=\sigma_{max}\left(\frac{\sigma_{min}}{\sigma_{max}}\right)^{QF/100}$$

The default standard deviation ranges from 0.05 m (QF = 100) to 0.50 m (QF = 0). The message stores position variance in its covariance matrix. Course is estimated from successive positions once sufficient displacement has occurred; this is not a direct measurement of chassis heading.

### 2. Predictive boundary evaluation

For each polygon edge, the controller computes an inward-facing unit normal $n_i$ and a signed distance to the predicted position:

$$p_{pred}=p+t_{lh}v[\cos\theta,\sin\theta]^T$$

$$d_i=n_i^T p_{pred}+c_i$$

Positive signed distances indicate the interior half-plane. The velocity projection onto each inward normal distinguishes motion toward an edge from motion away from it.

### 3. Progressive velocity scaling

For motion toward an edge, the linear velocity scale is 1 beyond the slowdown zone, decreases linearly between the slowdown and stop thresholds, and becomes 0 at or below the stop threshold. Motion away from an edge is not restricted by that edge.

$$v_{out}=v_{in}\min_i(s_i)$$

The angular command is passed through during normal control. The current code attempts to increase the stop margin with localization uncertainty; the variance-to-distance conversion still needs correction.

## Repository structure

```text
lss_project/
└── lss_project/                  # ROS 2 package
    ├── config/
    │   └── params.yaml
    ├── launch/
    │   ├── bringup.launch.py
    │   ├── dualsense.launch.py
    │   └── infence.launch.py
    ├── lss_project/
    │   ├── __init__.py
    │   ├── dualsense_node.py
    │   ├── in_node.py
    │   ├── uwb_codec.py
    │   └── uwb_pose_node.py
    ├── resource/
    ├── test/
    ├── package.xml
    ├── setup.cfg
    └── setup.py
```

## Getting started

### Prerequisites

- A ROS 2 environment compatible with the MIVIA Rover.
- Python 3, `colcon`, `ament_python`, `rclpy`, `geometry_msgs`, `sensor_msgs`, `std_msgs`, `joy`, `launch_ros` and `ament_index_python`.
- MIVIA Rover with its existing UWB driver and configured anchors.
- Sony DualSense controller.
- `dwm1001_msg` if the driver publishes stamped quality messages.

The ROS 2 distribution is not specified in the repository. Use the distribution installed on the rover.

### Installation

Resolve the packaging and integration issues listed below before building or operating the rover.

```bash
source /opt/ros/<your_ros_distro>/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Al3Leo/lss_project.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select lss_project
source install/setup.bash
```

Runtime dependencies must also be declared in `package.xml` for reliable dependency resolution.

### Launch

After correcting the launch files and command routing, start the existing UWB driver and rover base using their platform-specific procedures. The intended unified entry point is:

```bash
ros2 launch lss_project bringup.launch.py
```

The bringup file must also include `uwb_pose_node`, or it can be started separately:

```bash
ros2 run lss_project uwb_pose_node
```

Inspect the ROS graph and localization data before enabling motion:

```bash
ros2 node list
ros2 topic list
ros2 topic echo /uwb_pos_Qf_or
```

## Configuration

Edit `lss_project/config/params.yaml` to configure the controller and geofence. The vertices must describe a nondegenerate convex polygon in counterclockwise order, in the same coordinate frame as the UWB positions.

```yaml
in_fence_vertices_node:
  ros__parameters:
    fence_vertices: [0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0]
    d_stop_base: 0.40
    d_sldw: 0.80
    rate_hz: 50.0
    t_lh: 0.20
    t_timeout: 0.50
    v_max: 1.5
```

| Parameter | Configured value | Description |
| --- | ---: | --- |
| `fence_vertices` | 10 × 10 m square | Example perimeter, not the assigned field area |
| `d_stop_base` | 0.40 m | Base stopping margin |
| `d_sldw` | 0.80 m | Slowdown band width |
| `rate_hz` | 50 Hz | Control loop frequency |
| `t_lh` | 0.20 s | Prediction horizon |
| `t_timeout` | 0.50 s | Command and localization timeout |
| `v_max` | 1.5 m/s | Linear speed clamp |

DualSense configuration specifies linear and angular velocity limits of 1 and a deadzone of 0.05. Use floating-point values (`1.0`) for the velocity limits to match the declared ROS parameter types.

## Integration status

The following items were identified by static inspection of the current source snapshot:

- [ ] Import `os` and `glob` in `setup.py`.
- [ ] Align launch filenames, executable names and YAML paths (`infence.launch.py`, `in_fence_node`, `params.yaml`).
- [ ] Define the missing `config` variable in `dualsense.launch.py` and ensure node names match YAML sections.
- [ ] Include the UWB pose node in the bringup and declare runtime dependencies.
- [ ] Separate raw joystick commands from filtered rover commands to avoid bypass and self-feedback on `/cmd_vel_lss`.
- [ ] Convert position variance to standard deviation before using it as a distance margin.
- [ ] Explicitly reject stale localization, including watchdog-republished poses; verify quality-message freshness independently.
- [ ] Validate heading estimation during reverse motion and stationary rotation, controller axis mapping, polygon geometry, rover footprint and physical braking distance.

## Testing and validation

The repository includes standard ROS 2 lint test files. Run them after resolving the build issues:

```bash
colcon test --packages-select lss_project
colcon test-result --verbose
```

Suggested functional validation (not reported as completed):

| Scenario | Expected behavior |
| --- | --- |
| Interior motion | Commands pass through within configured limits |
| Approach to an edge | Linear velocity decreases progressively |
| Outward motion near boundary | Linear motion is blocked |
| Motion toward interior | Recovery motion is permitted |
| Missing or stale input | Safe stop |
| Corner approach | Most restrictive edge determines velocity |

Validate in simulation or controlled low-speed conditions before increasing speed. Field performance and safety guarantees have not been established by the supplied materials.

## Project context

Developed for the **MIVIA Rover Geofencing** project assignment. The project requirements include anchor placement, real-time UWB localization, inside/outside boundary evaluation, command filtering and an onboard practical demonstration.

## License

No license has been declared in the current repository snapshot.

---

<div align="center">

**MIVIA Rover · ROS 2 · UWB Geofencing**

[Repository](https://github.com/Al3Leo/lss_project)

</div>
