# goffy_bot_icp

Standalone ROS 2 (Jazzy) & Gazebo Harmonic package for **LiDAR-only 2D Scan-to-Map ICP SLAM**—no IMU, wheel odometry, or external SLAM toolbox is used for localization or mapping.

---

## How It Works (`icp_mapper_node`)

1. **Scan Conversion (`scanToPoints`):**
   - Subscribes to `/scan` (`sensor_msgs/msg/LaserScan`, `SensorDataQoS`) and looks up the static `base_link -> laser_frame` transform via `tf2_ros::Buffer`.
   - Converts valid range readings into 2D points `(x, y)` in `base_link`.

2. **Constant-Velocity Prediction:**
   - Predicts the current pose in `map` frame using the previous frame's incremental motion `(vel_dx_, vel_dy_, vel_dyaw_)` so far-range wall points remain within the correspondence radius during fast turns.

3. **Scan-to-Map Point-to-Plane ICP (`alignScanToMap`):**
   - Aligns the current scan directly against the accumulated global map (`map_points_`) using a persistent `0.30 m` spatial hash grid (`map_grid_`) for $O(1)$ nearest-neighbor lookup.
   - Estimates local wall normals via 2×2 covariance eigen-decomposition (`estimateNormal`) and solves a 3×3 Gauss-Newton step `(dx, dy, dyaw)` with Huber-like IRLS weighting and Levenberg-Marquardt damping (falling back to point-to-point for isolated points).
   - Rejects unphysical jumps (`> 0.5 m` or `> 0.5 rad` from the predicted pose) and holds the previous pose if convergence fails.

4. **TF, Keyframe Voxel Map & Trajectory:**
   - Broadcasts `map -> base_link` TF on `/tf`.
   - Promotes a keyframe when the robot moves `>= 0.20 m` or rotates `>= 0.15 rad`, deduplicating new map points into a `0.05 m` voxel hash set (`occupied_voxels_`) so revisiting areas never duplicates points.
   - Publishes `/icp_map` (`sensor_msgs/msg/PointCloud2`) at `2.0 Hz` when updated and `/icp_trajectory` (`nav_msgs/msg/Path`) on `>= 0.05 m` / `>= 0.05 rad` motion.

---

## Nodes, Topics & Parameters

### `icp_mapper_node`
- **Subscribed:** `/scan` (`sensor_msgs/msg/LaserScan`)
- **Published:**
  - `/icp_map` (`sensor_msgs/msg/PointCloud2`, `map` frame)
  - `/icp_trajectory` (`nav_msgs/msg/Path`, `map` frame)
  - `/tf` (`map -> base_link`)
- **Parameters:**
  - `scan_topic` (`"/scan"`)
  - `map_frame` (`"map"`)
  - `base_frame` (`"base_link"`)
  - `min_point_spacing` (`0.05` m — voxel grid resolution)
  - `keyframe_dist` (`0.20` m)
  - `keyframe_angle` (`0.15` rad)
  - `map_publish_rate` (`2.0` Hz)

### `teleop_twist_stamped_node`
- **Published:** `/diff_drive_base_controller/cmd_vel` (`geometry_msgs/msg/TwistStamped`)
- **Controls:** `w/s` linear velocity, `a/d` angular velocity, `x` or `space` stop, `q` quit.

---

## Build & Run

```bash
cd /home/wizard/workspaces/slam_nav_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select goffy_bot_icp
source install/setup.bash
```

1. **Launch Simulation, RViz2 (`icp_mapping.rviz`), Controllers & `icp_mapper_node`:**
   ```bash
   ros2 launch goffy_bot_icp icp_mapping.launch.py
   ```
2. **Drive the robot with keyboard teleop (in a second terminal):**
   ```bash
   ros2 run goffy_bot_icp teleop_twist_stamped_node
   ```

---

## Directory Structure

```
goffy_bot_icp/
├── config/controllers.yaml        # diff_drive_controller & joint_state_broadcaster config
├── include/goffy_bot_icp/         # C++ headers (icp_mapper.h, teleop_twist_stamped.h)
├── launch/icp_mapping.launch.py   # Gazebo + bridges (/scan, /clock) + RViz2 + icp_mapper_node
├── rviz/icp_mapping.rviz          # RViz2 config (/icp_map, /icp_trajectory, /scan, TF)
├── src/                           # C++ sources (icp_mapper.cpp, teleop_twist_stamped.cpp)
├── urdf/goffy_bot.urdf.xacro      # Robot URDF (2D GPU LiDAR + diff drive)
└── worlds/custom_world.sdf        # Simulation arena
```
