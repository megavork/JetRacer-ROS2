#!/usr/bin/env python3
"""
Hardware-Aware RRT* Local Path Planner

This node implements a local RRT* planner that uses LiDAR data to build an
egocentric occupancy grid, plans toward a user-selected RViz goal, and follows
the path using a built-in Pure Pursuit controller. Output goes to `cmd_vel_rrt`
(twist_mux priority 6).
"""

import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import tf2_ros

from geometry_msgs.msg import Twist, Point, PoseStamped
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Path
from visualization_msgs.msg import Marker, MarkerArray


def transform_point_2d(x, y, translation_x, translation_y, yaw):
    """Transform an XY point using a planar translation and rotation."""
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        translation_x + x * cos_yaw - y * sin_yaw,
        translation_y + x * sin_yaw + y * cos_yaw,
    )


def limit_goal_distance(x, y, max_distance):
    """Keep a local planning waypoint within the planner's receding horizon."""
    distance = math.hypot(x, y)
    if distance <= max_distance:
        return x, y
    scale = max_distance / distance
    return x * scale, y * scale


class RRTNode:
    """A node in the RRT* tree."""
    __slots__ = ['x', 'y', 'cost', 'parent']
    def __init__(self, x: float, y: float):
        self.x = x
        self.y = y
        self.cost = 0.0
        self.parent = None


class RRTStarPlanner(Node):
    def __init__(self):
        super().__init__('rrt_star_planner')

        # Execution parameters
        self.declare_parameter('planning_frequency', 10.0)
        self.declare_parameter('max_planning_time_ms', 30)
        self.declare_parameter('max_iterations', 400)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('safe_mode', False)

        # Grid parameters
        self.declare_parameter('grid_width_m', 6.0)
        self.declare_parameter('grid_height_m', 6.0)
        self.declare_parameter('grid_resolution', 0.05)
        self.declare_parameter('inflation_radius', 0.35)

        # RRT* parameters
        self.declare_parameter('step_size', 0.25)
        self.declare_parameter('search_radius', 0.6)
        self.declare_parameter('goal_tolerance', 0.3)
        self.declare_parameter('goal_sample_rate', 0.1)

        # Controller & Vehicle constraints
        self.declare_parameter('pure_pursuit_lookahead', 0.6)
        self.declare_parameter('max_speed', 0.5)
        self.declare_parameter('safe_mode_max_speed_ms', 0.10)
        self.declare_parameter('wheelbase', 0.255)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('min_turning_radius', 0.40)
        self.declare_parameter('local_goal_horizon', 2.0)
        self.declare_parameter('scan_stride', 2)

        # Toggles
        self.declare_parameter('start', False)
        self.declare_parameter('enable_markers', True)

        # Fetch params
        self._load_params()
        self.add_on_set_parameters_callback(self._param_callback)

        # TF and Subscriptions
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        
        self.create_subscription(LaserScan, 'scan', self._scan_callback, qos_profile_sensor_data)
        self._goal_sub = self.create_subscription(
            PoseStamped, 'goal_pose', self._goal_callback, 10)
        
        # Publishers
        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel_rrt', 10)
        self._grid_pub = self.create_publisher(OccupancyGrid, 'rrt_star/local_grid', 1)
        self._path_pub = self.create_publisher(Path, 'rrt_star/path', 1)
        self._marker_pub = self.create_publisher(MarkerArray, 'rrt_star/markers', 1)

        # Grid state
        self._grid = None
        self._last_scan_time = None
        self._goal_pose = None
        self._base_frame = 'base_footprint'

        # Main planning timer
        freq = self.get_parameter('planning_frequency').value
        self.create_timer(1.0 / freq, self._planning_loop)

        self.get_logger().info("RRT* Planner initialized.")

    def _load_params(self, updates=None):
        def fetch(name):
            return updates.get(name, self.get_parameter(name).value) if updates else self.get_parameter(name).value

        resolution = float(fetch('grid_resolution'))
        if not math.isfinite(resolution) or resolution <= 0.0:
            raise ValueError('grid_resolution must be a finite positive number')
        step = float(fetch('step_size'))
        if not math.isfinite(step) or step <= 0.0:
            raise ValueError('step_size must be a finite positive number')
        min_turning_radius = float(fetch('min_turning_radius'))
        if not math.isfinite(min_turning_radius) or min_turning_radius <= 0.0:
            raise ValueError('min_turning_radius must be a finite positive number')
        goal_horizon = float(fetch('local_goal_horizon'))
        if not math.isfinite(goal_horizon) or goal_horizon <= 0.0:
            raise ValueError('local_goal_horizon must be a finite positive number')
        scan_stride = int(fetch('scan_stride'))
        if scan_stride < 1:
            raise ValueError('scan_stride must be at least 1')

        self._max_time = float(fetch('max_planning_time_ms')) / 1000.0
        self._max_iter = int(fetch('max_iterations'))
        self._dry_run = fetch('dry_run')
        self._safe_mode = fetch('safe_mode')
        
        self._res = resolution
        self._gw = int(fetch('grid_width_m') / self._res)
        self._gh = int(fetch('grid_height_m') / self._res)
        self._inflate_cells = int(fetch('inflation_radius') / self._res)
        
        self._step = step
        self._search_r = fetch('search_radius')
        self._goal_tol = fetch('goal_tolerance')
        self._goal_rate = fetch('goal_sample_rate')
        
        self._lookahead = fetch('pure_pursuit_lookahead')
        self._max_v = fetch('max_speed')
        self._safe_v = fetch('safe_mode_max_speed_ms')
        self._wheelbase = fetch('wheelbase')
        self._max_steer = fetch('max_steering_angle')
        self._min_turn_r = min_turning_radius
        self._goal_horizon = goal_horizon
        self._scan_stride = scan_stride
        self._start_enabled = fetch('start')
        self._show_markers = fetch('enable_markers')

        # We keep the robot at the center-bottom of the grid.
        self._origin_x = - (self._gw * self._res) * 0.1  # 10% behind robot
        self._origin_y = - (self._gh * self._res) * 0.5  # centered laterally

    def _param_callback(self, params):
        updated = {p.name: p.value for p in params}
        was_enabled = self._start_enabled
        try:
            self._load_params(updated)
        except (TypeError, ValueError, ZeroDivisionError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        if was_enabled and not self._start_enabled:
            self._goal_pose = None
            self._publish_stop()
        return SetParametersResult(successful=True)

    def _world_to_grid(self, x, y):
        gx = math.floor((x - self._origin_x) / self._res)
        gy = math.floor((y - self._origin_y) / self._res)
        return gx, gy

    def _grid_to_world(self, gx, gy):
        x = gx * self._res + self._origin_x
        y = gy * self._res + self._origin_y
        return x, y

    def _is_valid(self, x, y):
        gx, gy = self._world_to_grid(x, y)
        if 0 <= gx < self._gw and 0 <= gy < self._gh:
            # Unknown and occupied cells are both unsafe for motion.
            return self._grid[gy, gx] == 0
        return False

    def _mark_ray(self, grid, start_x, start_y, end_x, end_y, obstacle_hit):
        """Mark observed free cells along a LiDAR ray and its hit, if any."""
        distance = math.hypot(end_x - start_x, end_y - start_y)
        steps = max(1, int(math.ceil(distance / (self._res * 0.5))))
        for index in range(steps + 1):
            if obstacle_hit and index == steps:
                continue
            fraction = index / steps
            x = start_x + fraction * (end_x - start_x)
            y = start_y + fraction * (end_y - start_y)
            gx, gy = self._world_to_grid(x, y)
            if 0 <= gx < self._gw and 0 <= gy < self._gh and grid[gy, gx] != 100:
                grid[gy, gx] = 0

        if obstacle_hit:
            gx, gy = self._world_to_grid(end_x, end_y)
            if 0 <= gx < self._gw and 0 <= gy < self._gh:
                grid[gy, gx] = 100

    def _check_collision(self, n1, n2):
        """Bresenham-like collision check."""
        dist = math.hypot(n2.x - n1.x, n2.y - n1.y)
        steps = int(dist / (self._res / 2.0))
        if steps == 0:
            return self._is_valid(n2.x, n2.y)
        for i in range(steps + 1):
            t = i / steps
            x = n1.x + t * (n2.x - n1.x)
            y = n1.y + t * (n2.y - n1.y)
            if not self._is_valid(x, y):
                return False
        return True

    def _goal_callback(self, msg: PoseStamped):
        if not self._start_enabled:
            self.get_logger().warn("RRT planner is disabled; goal ignored.")
            return
        if not msg.header.frame_id:
            self.get_logger().error("Ignoring goal with an empty frame_id.")
            self._goal_pose = None
            self._publish_stop()
            return
        x = msg.pose.position.x
        y = msg.pose.position.y
        if not math.isfinite(x) or not math.isfinite(y):
            self.get_logger().error("Ignoring goal with non-finite coordinates.")
            self._goal_pose = None
            self._publish_stop()
            return

        self._goal_pose = msg
        self.get_logger().info(
            f"Received local-planner goal in frame '{msg.header.frame_id}'.")

    def _resolve_local_goal(self):
        """Transform the RViz goal into base coordinates and apply the local horizon."""
        goal = self._goal_pose
        if goal is None:
            return None

        if goal.header.frame_id == self._base_frame:
            goal_x = goal.pose.position.x
            goal_y = goal.pose.position.y
        else:
            try:
                transform = self._tf_buffer.lookup_transform(
                    self._base_frame, goal.header.frame_id, rclpy.time.Time())
            except tf2_ros.TransformException as error:
                self.get_logger().warn(
                    f"Cannot transform goal from '{goal.header.frame_id}' to "
                    f"'{self._base_frame}': {error}",
                    throttle_duration_sec=2.0)
                return None

            rotation = transform.transform.rotation
            yaw = math.atan2(
                2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
            translation = transform.transform.translation
            goal_x, goal_y = transform_point_2d(
                goal.pose.position.x, goal.pose.position.y,
                translation.x, translation.y, yaw)

        if not math.isfinite(goal_x) or not math.isfinite(goal_y):
            self.get_logger().error("Resolved goal has non-finite coordinates.")
            self._goal_pose = None
            self._publish_stop()
            return None

        if math.hypot(goal_x, goal_y) <= self._goal_tol:
            self.get_logger().info("Goal reached.")
            self._goal_pose = None
            self._publish_stop()
            return None

        if goal_x <= 0.0:
            self.get_logger().warn(
                "Goal is at or behind the vehicle. Select a goal in front of it.")
            self._goal_pose = None
            self._publish_stop()
            return None

        return limit_goal_distance(goal_x, goal_y, self._goal_horizon)

    def _scan_callback(self, msg: LaserScan):
        """Build an egocentric grid; cells without LiDAR evidence stay unknown."""
        try:
            trans = self._tf_buffer.lookup_transform(
                self._base_frame, msg.header.frame_id,
                rclpy.time.Time())
        except tf2_ros.TransformException as error:
            self.get_logger().warn(
                f"Cannot transform scan from '{msg.header.frame_id}' to "
                f"'{self._base_frame}': {error}",
                throttle_duration_sec=2.0)
            return

        rotation = trans.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
        tx = trans.transform.translation.x
        ty = trans.transform.translation.y

        grid = np.full((self._gh, self._gw), -1, dtype=np.int8)

        # The known robot footprint is clear unless LiDAR reports a hit there.
        x_centers = self._origin_x + (np.arange(self._gw) + 0.5) * self._res
        y_centers = self._origin_y + (np.arange(self._gh) + 0.5) * self._res
        footprint = (
            (np.abs(x_centers[np.newaxis, :]) <= 0.165) &
            (np.abs(y_centers[:, np.newaxis]) <= 0.115))
        grid[footprint] = 0

        beam_indices = list(range(0, len(msg.ranges), self._scan_stride))
        if msg.ranges and beam_indices[-1] != len(msg.ranges) - 1:
            beam_indices.append(len(msg.ranges) - 1)

        for index in beam_indices:
            measured_range = msg.ranges[index]
            if math.isnan(measured_range) or measured_range < msg.range_min:
                continue
            hit = math.isfinite(measured_range) and measured_range < msg.range_max
            ray_range = measured_range if hit else msg.range_max
            angle = msg.angle_min + index * msg.angle_increment + yaw
            end_x = tx + ray_range * math.cos(angle)
            end_y = ty + ray_range * math.sin(angle)
            self._mark_ray(grid, tx, ty, end_x, end_y, hit)

        if self._inflate_cells > 0:
            occupied_y, occupied_x = np.nonzero(grid == 100)
            inflated = np.copy(grid)
            radius = self._inflate_cells
            for y, x in zip(occupied_y, occupied_x):
                for dy in range(-radius, radius + 1):
                    for dx in range(-radius, radius + 1):
                        if dx * dx + dy * dy > radius * radius:
                            continue
                        gx, gy = x + dx, y + dy
                        if 0 <= gx < self._gw and 0 <= gy < self._gh:
                            inflated[gy, gx] = 100
            grid = inflated

        self._grid = grid
        self._last_scan_time = time.monotonic()

            start_gx, start_gy = self._world_to_grid(0.0, 0.0)
            near_start = (
                (np.abs(g_xs - start_gx) <= self._inflate_cells)
                & (np.abs(g_ys - start_gy) <= self._inflate_cells)
            )

            if np.any(near_start):
                hit_x = self._origin_x + (g_xs[near_start] + 0.5) * self._res
                hit_y = self._origin_y + (g_ys[near_start] + 0.5) * self._res
                distances = np.hypot(hit_x, hit_y)
                nearest = int(np.argmin(distances))
                self.get_logger().warn(
                    f"Raw hit near RRT start: "
                    f"x={hit_x[nearest]:.2f} m, y={hit_y[nearest]:.2f} m, "
                    f"distance={distances[nearest]:.2f} m, "
                    f"angle={math.degrees(math.atan2(hit_y[nearest], hit_x[nearest])):.1f} deg",
                    throttle_duration_sec=5.0,
                )

            gx, gy = self._world_to_grid(0.0, 0.0)
            self.get_logger().warn(
                f"RRT start cell [{gx}, {gy}] = {int(grid[gy, gx])}",
                throttle_duration_sec=5.0,
            )

            # Publish OccupancyGrid for visualization
            if self._show_markers:
                grid_msg = OccupancyGrid()
                grid_msg.header.stamp = self.get_clock().now().to_msg()
                grid_msg.header.frame_id = self._base_frame
                grid_msg.info.resolution = self._res
                grid_msg.info.width = self._gw
                grid_msg.info.height = self._gh
                grid_msg.info.origin.position.x = self._origin_x
                grid_msg.info.origin.position.y = self._origin_y
                grid_msg.data = grid.flatten().tolist()
                self._grid_pub.publish(grid_msg)

        if self._show_markers:
            grid_msg = OccupancyGrid()
            grid_msg.header.stamp = self.get_clock().now().to_msg()
            grid_msg.header.frame_id = self._base_frame
            grid_msg.info.resolution = self._res
            grid_msg.info.width = self._gw
            grid_msg.info.height = self._gh
            grid_msg.info.origin.position.x = self._origin_x
            grid_msg.info.origin.position.y = self._origin_y
            grid_msg.data = grid.flatten().tolist()
            self._grid_pub.publish(grid_msg)

    def _publish_stop(self):
        msg = Twist()
        self._cmd_pub.publish(msg)

    def _planning_loop(self):
        if not self._start_enabled:
            return

        if self._goal_pose is None:
            self._publish_stop()
            return

        if (self._grid is None or self._last_scan_time is None or
                time.monotonic() - self._last_scan_time > 1.0):
            self.get_logger().warn("Stale LiDAR data, stopping.", throttle_duration_sec=2.0)
            self._goal_pose = None
            self._publish_stop()
            return

        local_goal = self._resolve_local_goal()
        if local_goal is None:
            self._publish_stop()
            return
        goal_x, goal_y = local_goal

        start_time = time.monotonic()

        nodes = [RRTNode(0.0, 0.0)]
        
        # Fast numpy array for nearest neighbor search
        nodes_xy = np.zeros((self._max_iter + 1, 2))
        nodes_xy[0] = [0.0, 0.0]
        
        goal_reached = False
        best_node = None

        for i in range(1, self._max_iter):
            if time.monotonic() - start_time > self._max_time:
                break

            # Sample
            if np.random.rand() < self._goal_rate:
                rnd_x, rnd_y = goal_x, goal_y
            else:
                rnd_x = np.random.uniform(
                    max(0.0, self._origin_x),
                    self._origin_x + self._gw * self._res)
                rnd_y = np.random.uniform(self._origin_y, self._origin_y + self._gh * self._res)

            # Nearest
            active_xy = nodes_xy[:len(nodes)]
            dists = np.sum((active_xy - [rnd_x, rnd_y])**2, axis=1)
            nearest_idx = np.argmin(dists)
            nearest = nodes[nearest_idx]

            # Steer
            theta = math.atan2(rnd_y - nearest.y, rnd_x - nearest.x)
            new_node = RRTNode(
                nearest.x + self._step * math.cos(theta),
                nearest.y + self._step * math.sin(theta)
            )

            max_heading_change = 2.0 * math.asin(min(
                1.0, self._step / (2.0 * self._min_turn_r)))
            if not self._turn_is_feasible_at(
                    nearest.parent, nearest, new_node, max_heading_change):
                continue

            # Collision check
            if not self._check_collision(nearest, new_node):
                continue

            # Add node
            new_node.cost = nearest.cost + self._step
            new_node.parent = nearest
            nodes.append(new_node)
            nodes_xy[len(nodes)-1] = [new_node.x, new_node.y]

            # Rewire (RRT*)
            active_xy = nodes_xy[:len(nodes)-1]
            dists = np.sum((active_xy - [new_node.x, new_node.y])**2, axis=1)
            near_indices = np.where(dists <= self._search_r**2)[0]

            for n_idx in near_indices:
                near_node = nodes[n_idx]
                d = math.hypot(new_node.x - near_node.x, new_node.y - near_node.y)
                
                # Rewire to new_node as parent
                if (near_node.parent is not None and new_node.cost + d < near_node.cost and
                        self._check_collision(new_node, near_node)):
                    turn_is_feasible = self._turn_is_feasible_at(
                        nearest, new_node, near_node, max_heading_change)
                    if turn_is_feasible:
                        for child in nodes:
                            if child.parent is near_node and not self._turn_is_feasible_at(
                                    new_node, near_node, child, max_heading_change):
                                turn_is_feasible = False
                                break
                    if turn_is_feasible:
                        near_node.parent = new_node
                        near_node.cost = new_node.cost + d

            # Goal check
            if math.hypot(new_node.x - goal_x, new_node.y - goal_y) <= self._goal_tol:
                goal_reached = True
                best_node = new_node
                break

        # If the exact waypoint is not reached, choose the closest forward
        # progress point. Each candidate path remains inside observed free space.
        if not goal_reached and len(nodes) > 1:
            candidates = [node for node in nodes[1:] if node.x > 0.05]
            if candidates:
                best_node = min(
                    candidates,
                    key=lambda node: (node.x - goal_x) ** 2 + (node.y - goal_y) ** 2)

        if best_node is None or best_node.parent is None:
            self.get_logger().warn(
                "No safe path toward the goal in currently observed free space.")
            self._goal_pose = None
            self._publish_stop()
            return

        # Backtrack path
        path_nodes = []
        curr = best_node
        while curr is not None:
            path_nodes.append(curr)
            curr = curr.parent
        path_nodes.reverse()

        # Execute pure pursuit tracking
        self._execute_path(path_nodes)
        
        # Visualizations
        if self._show_markers:
            self._publish_visuals(path_nodes, nodes, goal_x, goal_y)

    @staticmethod
    def _turn_is_feasible_at(incoming_parent, node, outgoing_child, max_heading_change):
        if incoming_parent is None:
            incoming_yaw = 0.0
        else:
            incoming_yaw = math.atan2(
                node.y - incoming_parent.y, node.x - incoming_parent.x)
        outgoing_yaw = math.atan2(
            outgoing_child.y - node.y, outgoing_child.x - node.x)
        difference = math.atan2(
            math.sin(outgoing_yaw - incoming_yaw),
            math.cos(outgoing_yaw - incoming_yaw))
        return abs(difference) <= max_heading_change

    def _execute_path(self, path_nodes):
        """Pure Pursuit path following."""
        if len(path_nodes) < 2:
            self._publish_stop()
            return

        # Find lookahead point
        target = path_nodes[-1]
        for node in path_nodes:
            d = math.hypot(node.x, node.y)
            if d >= self._lookahead:
                target = node
                break

        # Calculate steering (Pure Pursuit equation)
        # alpha = angle to target. Ld = distance to target.
        # steering = atan2(2 * L * sin(alpha) / Ld)
        Ld = math.hypot(target.x, target.y)
        if Ld < 0.05:
            self._publish_stop()
            return

        alpha = math.atan2(target.y, target.x)
        steering_angle = math.atan(2.0 * self._wheelbase * math.sin(alpha) / Ld)
        
        # Clamp steering
        steering_angle = max(min(steering_angle, self._max_steer), -self._max_steer)

        # Speed scaling based on curvature
        curvature_penalty = 1.0 - (abs(steering_angle) / self._max_steer) * 0.5
        v_target = (self._safe_v if self._safe_mode else self._max_v) * curvature_penalty

        msg = Twist()
        if not self._dry_run:
            msg.linear.x = float(v_target)
            msg.angular.z = float(steering_angle)
        self._cmd_pub.publish(msg)

    def _publish_visuals(self, path_nodes, all_nodes, gx, gy):
        now = self.get_clock().now().to_msg()

        # Publish nav_msgs/Path
        path_msg = Path()
        path_msg.header.stamp = now
        path_msg.header.frame_id = self._base_frame
        for node in path_nodes:
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = self._base_frame
            pose.pose.position.x = node.x
            pose.pose.position.y = node.y
            path_msg.poses.append(pose)
        self._path_pub.publish(path_msg)

        # Publish MarkerArray (Tree and Goal)
        markers = MarkerArray()
        
        # Tree
        tree_marker = Marker()
        tree_marker.header.frame_id = self._base_frame
        tree_marker.header.stamp = now
        tree_marker.ns = 'rrt_tree'
        tree_marker.id = 0
        tree_marker.type = Marker.LINE_LIST
        tree_marker.action = Marker.ADD
        tree_marker.scale.x = 0.01
        tree_marker.color.a = 0.3
        tree_marker.color.r = 0.0
        tree_marker.color.g = 1.0
        tree_marker.color.b = 0.0
        
        for n in all_nodes:
            if n.parent is not None:
                p1 = Point(x=n.x, y=n.y, z=0.0)
                p2 = Point(x=n.parent.x, y=n.parent.y, z=0.0)
                tree_marker.points.extend([p1, p2])
        markers.markers.append(tree_marker)

        # Goal
        goal_marker = Marker()
        goal_marker.header.frame_id = self._base_frame
        goal_marker.header.stamp = now
        goal_marker.ns = 'rrt_goal'
        goal_marker.id = 1
        goal_marker.type = Marker.SPHERE
        goal_marker.action = Marker.ADD
        goal_marker.pose.position.x = gx
        goal_marker.pose.position.y = gy
        goal_marker.scale.x = 0.2
        goal_marker.scale.y = 0.2
        goal_marker.scale.z = 0.2
        goal_marker.color.a = 0.8
        goal_marker.color.r = 1.0
        goal_marker.color.g = 0.5
        goal_marker.color.b = 0.0
        markers.markers.append(goal_marker)

        self._marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = RRTStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
