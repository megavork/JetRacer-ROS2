# 14. RRT* LiDAR Local Planner

The project RRT* node can follow a goal selected in RViz while avoiding
obstacles visible in the current LiDAR scan. It is a **local planner**, not a
global route planner: it does not plan through the full `/map` or decide how to
travel between distant rooms.

## What the node does

1. Subscribes to `scan` and transforms each LiDAR ray into `base_footprint`.
2. Builds a 6 × 6 m egocentric occupancy grid. Ray segments are marked free,
   ray hits are occupied, and cells without scan evidence remain unknown.
3. Receives RViz `PoseStamped` goals on `/goal_pose`, transforms them from their
   frame (normally `map`) into the robot frame, and plans toward a waypoint up
   to 2 m away.
4. Uses RRT* to find a collision-free path through known free cells, then
   follows that path using the existing Pure Pursuit controller.
5. Publishes the steering/throttle command on `cmd_vel_rrt` (mux priority 6).

The selected goal's orientation is currently ignored. The robot must be facing
generally toward the goal; goals behind the vehicle are rejected. If a path
cannot be found in observed free space, the planner stops and clears that goal.
Select a new, closer goal after checking the scan and local grid.

## First hardware test

Use the already-running SLAM/base/LiDAR stack. **Do not start a second
`autonomy.launch.py` with its base or LiDAR enabled**; that would try to start
hardware that is already running.

On the Jetson, first build the changed packages and run the focused planner
tests while the robot is stationary:

```bash
cd /workspaces/JetRacer-ROS2
source /opt/ros/foxy/setup.bash
colcon build --symlink-install --packages-select \
  jetracer_navigation jetracer_bringup jetracer_description
source install/setup.bash
colcon test --packages-select jetracer_navigation \
  --ctest-args -R test_rrt_planner --output-on-failure
colcon test-result --verbose
```

Continue only if the build succeeds and the RRT tests pass. If the changes are
not yet present in `/workspaces/JetRacer-ROS2`, synchronize them there before
building; this assistant cannot copy files to the Jetson.

Open another Jetson terminal for LiDAR collision protection:

```bash
ros2 run jetracer_behavior collision_assurance --ros-args \
  --params-file /workspaces/JetRacer-ROS2/src/jetracer_bringup/config/main_config.yaml
```

Open a third Jetson terminal for the planner. The lower speed override is
deliberately conservative for the first trial:

```bash
ros2 run jetracer_navigation rrt_star_planner.py --ros-args \
  --params-file /workspaces/JetRacer-ROS2/src/jetracer_bringup/config/main_config.yaml \
  -p start:=true -p max_speed:=0.08 -p safe_mode_max_speed_ms:=0.08
```

Before asking the robot to move, check that `/scan` is live, `/goal_pose` has a
subscriber, and collision protection is running:

```bash
ros2 topic hz /scan
ros2 topic info /goal_pose
ros2 node list
```

In RViz, use **2D Goal Pose** to choose a point about 0.5–1 m ahead, in a clear
area already visible in the LiDAR scan. Keep the robot's physical power switch
within reach and stay beside it. Have a working teleop control ready; teleop
has higher mux priority than RRT and can override it.

The RViz `RRTLocalGrid` display shows known free/occupied/unknown cells, and
`RRTPath` shows the current local path. A goal that disappears without motion
usually means the scan is stale, the goal is behind the vehicle, or no safe
path could be found; read the RRT terminal message before selecting a closer
goal.

To disable the planner while it remains connected:

```bash
ros2 param set /rrt_star_planner start false
```

Then stop the terminal processes with `Ctrl+C`. Do not test unattended.

## Configuration

Parameters are in `src/jetracer_bringup/config/main_config.yaml`.

| Parameter | Initial value | Purpose |
| :--- | :--- | :--- |
| `grid_resolution` | `0.05` m | Cell size in the local occupancy grid. |
| `inflation_radius` | `0.35` m | Clearance around LiDAR obstacle hits. |
| `local_goal_horizon` | `2.0` m | Maximum distance of each local planning waypoint. |
| `step_size` | `0.25` m | Distance between RRT* tree nodes. |
| `min_turning_radius` | `0.40` m | Ackermann turning constraint used during tree growth. |
| `wheelbase` | `0.255` m | JetRacer wheelbase used by Pure Pursuit. |
| `max_speed` | `0.10` m/s | Conservative default speed; the first-test command overrides it to `0.08` m/s. |
| `scan_stride` | `2` | Use every second LiDAR beam while retaining useful free-space coverage. |

Unknown grid cells are not traversable. The grid is local and rebuilt from
recent LiDAR data; it is not the persistent SLAM map. For now, choose short goals
in the currently observed area. Global planning across rooms, recovery
behaviors, and goal orientation control are future work.

The `collision_assurance` node provides an independent LiDAR stop, while the
existing `safety_supervisor` and `twist_mux` retain their higher-priority stop
behavior.
