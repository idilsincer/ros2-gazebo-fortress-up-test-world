"""Occupancy-grid frontier exploration and visual red-target servoing.

`maze_explorer` is the only node that drives the vehicle.  Inputs:

    /sensors/scan            sensor_msgs/LaserScan   (noisy range sensor)
    /odometry/filtered       nav_msgs/Odometry       (EKF estimate)
    /vision/target_detected  std_msgs/Bool           (week-2 detector)
    /vision/target_offset    geometry_msgs/PointStamped
    /vision/detections       vision_msgs/Detection2DArray
    /vision/debug_image     sensor_msgs/Image       (hue verification)

Outputs:

    /model/auv/cmd_vel       geometry_msgs/Twist
    /explorer/path           nav_msgs/Path           (estimated trajectory)
    /explorer/plan           nav_msgs/Path           (current A* plan)
    /map                     nav_msgs/OccupancyGrid
    /mission/complete        std_msgs/Bool           (latched true)

No ground truth, no map of the maze and no target coordinates are used.
"""

import math


import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool
from vision_msgs.msg import Detection2DArray

from up_week3.planning import LocalGrid, smooth_path
from up_week3.target_vision import (bbox_to_range, image_to_bgr, panel_from_scan,
                                    red_pixel_stats)

EXPLORE = 'EXPLORE'
TRACK = 'TRACK'
DONE = 'DONE'


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_odom(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MazeExplorer(Node):

    PARAMS = {
        # actuator
        'max_linear_speed': 0.60,
        'max_angular_speed': 1.20,
        'max_lateral_speed': 0.25,
        'acceleration_limit': 1.0,
        # exploration
        'map_resolution': 0.10,
        'map_size': 40.0,
        'robot_radius': 0.50,
        'safety_distance': 0.10,
        'inflation_radius': 0.50,
        'frontier_min_cells': 3,
        'replan_period': 1.0,
        'waypoint_tolerance': 0.30,
        'k_heading': 1.80,
        # visual servo
        'target_offset_tolerance': 0.08,
        'target_distance': 1.00,
        'target_distance_tolerance': 0.25,
        'target_hold_time': 5.0,
        'target_width': 1.20,
        'target_lost_timeout': 5.0,
        'k_yaw': 0.45,
        'k_lateral': 0.15,
        'k_distance': 0.35,
        # colour verification
        'hsv_max_hue': 2,
        'hsv_min_saturation': 80,
        'hsv_min_value': 45,
        'min_verified_area': 120.0,
        # mission
        'mission_timeout': 600.0,
    }
    def __init__(self):
        super().__init__('maze_explorer')
        for name, value in self.PARAMS.items():
            descriptor = ParameterDescriptor(read_only=name in ('map_resolution', 'map_size'))
            self.declare_parameter(name, value, descriptor)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.state = EXPLORE
        self.grid = None
        self.pose = None            # (x, y, yaw) from the EKF
        self.scan = None
        self.scan_pending = False
        self.nearby_points = np.empty((0, 2))
        self.last_scan_wall = 0.0
        self.plan = []              # list of (x, y) world points
        self.goal_cell = None
        self.last_plan_time = 0.0
        self.trail = []
        self.last_trail_time = 0.0
        self.visited_goals = []
        self.failed_goals = []
        self.stuck_since = None
        self.last_position = None
        self.recover_until = 0.0
        self.recover_count = 0

        # vision state
        self.images = {}
        self.latest_image = None
        self.latest_detections = None
        self.detected = False
        self.offset = None
        self.last_verified_time = 0.0
        self.hold_start = None
        self.hold_last_sample = None
        self.mission_done = False
        self.mission_start = None
        self.last_reject_log = 0.0
        self.target_range = None
        self.latest_verified_target = None
        self.processed_detection = None
        self.stale_logged = False

        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = self.get_clock().now()

        scan_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=1,
                              durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(LaserScan, '/sensors/scan', self.scan_cb,
                                 scan_qos)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 self.odom_cb, 20)
        # This image comes from the detector's own processed frame. Its
        # reliable delivery keeps colour checks paired with /vision/detections.
        self.create_subscription(Image, '/vision/debug_image', self.image_cb, 5)
        self.create_subscription(Bool, '/vision/target_detected',
                                 self.detected_cb, 10)
        self.create_subscription(PointStamped, '/vision/target_offset',
                                 self.offset_cb, 10)
        self.create_subscription(Detection2DArray, '/vision/detections',
                                 self.detections_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/model/auv/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/explorer/path', 10)
        self.plan_pub = self.create_publisher(Path, '/explorer/plan', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)
        self.done_pub = self.create_publisher(Bool, '/mission/complete', latched)

        self.create_timer(0.05, self.control_tick)
        self.create_timer(1.0, self.map_tick)
        self.create_timer(0.5, self.mission_tick)
        self.get_logger().info(
            'maze_explorer ready: frontier exploration + visual servo, '
            'safety_distance=%.2f m' %
            float(self.get_parameter('safety_distance').value))

    # ------------------------------------------------------------- parameters
    def _on_set_parameters(self, params):
        for parameter in params:
            name = parameter.name
            if name not in self.PARAMS:
                continue
            try:
                value = float(parameter.value)
            except (TypeError, ValueError):
                return SetParametersResult(successful=False,
                                           reason=f'{name} must be numeric')
            if not math.isfinite(value):
                return SetParametersResult(
                    successful=False, reason=f'{name} must be finite')
            if name in ('max_linear_speed', 'max_angular_speed',
                        'max_lateral_speed', 'map_resolution', 'map_size',
                        'robot_radius', 'safety_distance', 'inflation_radius',
                        'replan_period',
                        'waypoint_tolerance', 'target_hold_time',
                        'target_lost_timeout', 'mission_timeout') and value <= 0:
                return SetParametersResult(
                    successful=False, reason=f'{name} must be > 0')
            if name in ('k_heading', 'k_yaw', 'k_lateral', 'k_distance') and \
                    value < 0:
                return SetParametersResult(
                    successful=False, reason=f'{name} must be >= 0')
            if name in ('target_offset_tolerance', 'target_distance_tolerance',
                        'hsv_max_hue', 'min_verified_area') and value < 0:
                return SetParametersResult(
                    successful=False, reason=f'{name} must be >= 0')
            if name == 'target_offset_tolerance' and value > 1.0:
                return SetParametersResult(
                    successful=False,
                    reason='target_offset_tolerance must be <= 1.0')
            if name in ('acceleration_limit', 'target_distance', 'target_width',
                        'frontier_min_cells') and value <= 0:
                return SetParametersResult(successful=False, reason=f'{name} must be positive')
            if name in ('hsv_min_saturation', 'hsv_min_value') and not 0 <= value <= 255:
                return SetParametersResult(successful=False, reason=f'{name} must be 0..255')
            if name == 'hsv_max_hue' and value > 90:
                return SetParametersResult(successful=False, reason='hue tolerance must be <= 90')
            if name == 'safety_distance' and value > 2.0:
                return SetParametersResult(
                    successful=False,
                    reason='safety_distance must be <= 2.0 m')
            if name == 'max_linear_speed' and value > 2.0:
                return SetParametersResult(
                    successful=False,
                    reason='max_linear_speed must be <= 2.0 m/s')
        return SetParametersResult(successful=True)

    # --------------------------------------------------------------- callbacks
    def scan_cb(self, msg):
        self.scan = msg
        self.scan_pending = True
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        nearby = (ranges >= msg.range_min) & (ranges < 1.6)
        self.nearby_points = np.column_stack((
            ranges[nearby] * np.cos(angles[nearby]),
            ranges[nearby] * np.sin(angles[nearby])))
        self.last_scan_wall = self.seconds()

    def odom_cb(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw_from_odom(msg))
        if self.grid is None:
            size = float(self.get_parameter('map_size').value)
            resolution = float(self.get_parameter('map_resolution').value)
            self.grid = LocalGrid(resolution, size,
                                  (self.pose[0] - size / 2,
                                   self.pose[1] - size / 2))
            self.mission_start = self.get_clock().now()
            self.get_logger().info(
                'Local occupancy grid created at origin (%.1f, %.1f)'
                % (self.grid.origin[0], self.grid.origin[1]))


    def image_cb(self, msg):
        self.latest_image = msg
        stamp = msg.header.stamp
        self.images[(stamp.sec, stamp.nanosec)] = msg
        if len(self.images) > 20:
            self.images.pop(next(iter(self.images)))

    def detected_cb(self, msg):
        self.detected = bool(msg.data)

    def offset_cb(self, msg):
        self.offset = (msg.point.x, msg.point.y, msg.point.z)

    def detections_cb(self, msg):
        self.latest_detections = msg

    # ----------------------------------------------------------------- helpers
    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _param(self, name):
        return float(self.get_parameter(name).value)

    def _front_range(self):
        """Minimum lidar range in a +-30 degree frontal cone."""
        if self.scan is None or not self.scan.ranges:
            return None
        count = len(self.scan.ranges)
        if count == 0:
            return None
        half = math.pi / 6.0
        front_angles = []
        for index in range(count):
            angle = self.scan.angle_min + index * self.scan.angle_increment
            if abs(wrap(angle)) <= half:
                value = self.scan.ranges[index]
                if math.isfinite(value) and value > 0.0:
                    front_angles.append(float(value))
        return min(front_angles) if front_angles else None

    def _nearest_wall(self):
        if self.scan is None:
            return None
        values = [float(v) for v in self.scan.ranges
                  if math.isfinite(v) and v > 0.0]
        return min(values) if values else None

    # ---------------------------------------------------------------- mapping
    def update_map(self):
        if self.grid is None or self.scan is None or self.pose is None:
            return
        if not self.scan_pending or self.seconds() - self.last_scan_wall > 1.0:
            return
        self.scan_pending = False
        self.grid.mark_inspected(*self.pose[:2])
        try:
            self.grid.update_scan(
                self.pose[0], self.pose[1], self.pose[2],
                self.scan.ranges, self.scan.angle_min,
                self.scan.angle_increment, self.scan.range_min,
                self.scan.range_max)
        except Exception as exc:  # never crash on a malformed scan
            self.get_logger().warning(
                f'Dropping malformed scan: {exc}', throttle_duration_sec=5.0)

    def map_tick(self):
        self.update_map()
        if self.grid is None:
            return
        col, row = self.grid.world_to_cell(self.pose[0], self.pose[1])
        self.grid.mark_robot(col, row)
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.info.resolution = self.grid.resolution
        msg.info.width = self.grid.width
        msg.info.height = self.grid.height
        msg.info.origin.position.x = self.grid.origin[0]
        msg.info.origin.position.y = self.grid.origin[1]
        msg.info.origin.orientation.w = 1.0
        msg.data = self.grid.data.reshape(-1).tolist()
        self.map_pub.publish(msg)

    # ------------------------------------------------------------- planning
    def compute_plan(self):
        if self.grid is None or self.pose is None:
            return False
        inflation = max(self._param('inflation_radius'),
                        self._param('robot_radius') + self._param('safety_distance'))
        result = self.grid.nearest_frontier(
            self.pose[0], self.pose[1], inflation,
            int(self.get_parameter('frontier_min_cells').value),
            self.visited_goals + self.failed_goals)
        now = self.seconds()
        if result is None:
            return False
        goal, path = result
        goal_world = self.grid.cell_to_world(*goal)
        free = self.grid.inflate(inflation)
        smooth = smooth_path(free, path)
        points = [self.grid.cell_to_world(c, r) for c, r in smooth]
        if len(points) < 2:
            return False
        self.plan = points
        self.goal_cell = goal
        self.last_plan_time = now
        self.publish_plan(points)
        self.get_logger().info(
            'New frontier goal (%.2f, %.2f), %d path points'
            % (goal_world[0], goal_world[1], len(points)))
        return True

    def publish_plan(self, points):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.plan_pub.publish(msg)

    # ------------------------------------------------------------- control
    def set_command(self, vx, vy, wz):
        now = self.get_clock().now()
        dt = (now.nanoseconds - self.cmd_time.nanoseconds) * 1e-9
        self.cmd_time = now
        accel = self._param('acceleration_limit')
        max_linear = self._param('max_linear_speed')
        max_angular = self._param('max_angular_speed')
        max_lateral = self._param('max_lateral_speed')
        vx = max(-0.3, min(max_linear, vx))
        vy = max(-max_lateral, min(max_lateral, vy))
        wz = max(-max_angular, min(max_angular, wz))
        if dt > 0.0:
            step = accel * dt
            vx = self.cmd[0] + max(-step, min(step, vx - self.cmd[0]))
            vy = self.cmd[1] + max(-step, min(step, vy - self.cmd[1]))
        vx, vy, wz = self.clearance_limited_command(vx, vy, wz)
        self.cmd = (vx, vy, wz)
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_pub.publish(message)

    def clearance_limited_command(self, vx, vy, wz):
        points = self.nearby_points
        if not len(points) or not (vx or vy or wz):
            return vx, vy, wz

        def clearance(dx, dy, yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            x, y = points[:, 0] - dx, points[:, 1] - dy
            # The collision box in the vehicle SDF is 0.85 by 0.424 m.
            side_x = abs(c * x + s * y - 0.012) - 0.425
            side_y = abs(-s * x + c * y) - 0.212
            distance = (np.hypot(np.maximum(side_x, 0), np.maximum(side_y, 0)) +
                        np.minimum(np.maximum(side_x, side_y), 0))
            return distance

        current = clearance(0.0, 0.0, 0.0)
        minimum = float(current.min())
        # Planning already enforces the configured wall gap. The local
        # guard prevents imminent contact when a mapped corner has drifted.
        emergency_margin = min(self._param('safety_distance'), 0.045)
        floor = min(emergency_margin, minimum) - 0.003

        def safe(linear_x, linear_y, angular):
            for t in (0.15, 0.30, 0.45):
                angle = angular * t
                forward = math.sin(angle) / angular if angular else t
                cross = (1 - math.cos(angle)) / angular if angular else 0.0
                dx = forward * linear_x - cross * linear_y
                dy = cross * linear_x + forward * linear_y
                if clearance(dx, dy, angle).min() < floor:
                    return False
            return True

        candidates = ((vx, vy, wz), (0.5 * vx, 0.5 * vy, 0.5 * wz),
                      (0.0, 0.0, wz), (0.5 * vx, 0.5 * vy, 0.0))
        for candidate in candidates:
            if safe(*candidate):
                return candidate
        if minimum < emergency_margin + 0.020:
            nearest = points[np.argmin(current)]
            speed = min(0.12, self._param('max_linear_speed'), self._param('max_lateral_speed'))
            retreat = -speed * nearest / np.linalg.norm(nearest)
            if safe(*retreat, 0.0):
                return float(retreat[0]), float(retreat[1]), 0.0
        return 0.0, 0.0, 0.0

    def stop(self):
        self.cmd = (0.0, 0.0, 0.0)
        self.set_command(*self.cmd)

    def follow_plan(self):
        if not self.plan or self.pose is None:
            return 0.0, 0.0
        x, y, yaw = self.pose
        # Drop passed waypoints.
        while len(self.plan) > 1 and \
                math.hypot(self.plan[0][0] - x, self.plan[0][1] - y) < \
                self._param('waypoint_tolerance'):
            self.plan.pop(0)
        target = self.plan[0]
        heading_error = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        max_linear = self._param('max_linear_speed')
        max_angular = self._param('max_angular_speed')
        wz = max(-max_angular, min(max_angular,
                                   self._param('k_heading') * heading_error))
        if abs(heading_error) > 0.9:
            speed = 0.0
        else:
            speed = max_linear * (1.0 - 0.6 * abs(heading_error) / math.pi)
        front = self._front_range()
        safety = self._param('safety_distance') + self._param('robot_radius')
        if front is not None:
            if front < safety:
                speed = 0.0
            elif front < safety + 0.30:
                speed *= max(0.0, (front - safety) / 0.30)
        speed = min(speed, 1.4 * math.hypot(target[0] - x, target[1] - y))
        return speed, wz

    def explore_step(self):
        now = self.seconds()
        self.update_map()
        if now < self.recover_until:
            self.set_command(0.0, 0.0, self._param('max_angular_speed') * 0.7)
            return

        if not self.plan and now - self.last_plan_time >= self._param('replan_period'):
            planned = self.compute_plan()
            self.last_plan_time = now
            if not planned and not self.plan:
                # No reachable frontier: turn in place to scan unseen
                # directions (the target panel may become visible) and keep
                # retrying the frontier search.
                self.set_command(0.0, 0.0,
                                 self._param('max_angular_speed') * 0.5)
                self.get_logger().info(
                    'No reachable frontier; scanning in place.',
                    throttle_duration_sec=10.0)
                return

        # Reaching the goal cell ends the current plan.
        if self.goal_cell is not None:
            goal_world = self.grid.cell_to_world(*self.goal_cell)
            if math.hypot(goal_world[0] - self.pose[0],
                          goal_world[1] - self.pose[1]) < 0.18:
                self.visited_goals.append(goal_world)
                self.plan = []
                self.goal_cell = None
                return

        if not self.plan:
            self.stop()
            return

        speed, wz = self.follow_plan()
        self.set_command(speed, 0.0, wz)

        # Stuck detection: commanded forward motion without displacement.
        if self.last_position is None:
            self.last_position = self.pose[:2]
        moved = math.hypot(self.pose[0] - self.last_position[0],
                           self.pose[1] - self.last_position[1])
        if abs(self.cmd[2]) < 0.4 and moved < 0.08:
            if self.stuck_since is None:
                self.stuck_since = now
            elif now - self.stuck_since > 4.0:
                self.stuck_since = None
                self.recover_count += 1
                self.recover_until = now + 1.2
                self.plan = []
                if self.goal_cell is not None:
                    world = self.grid.cell_to_world(*self.goal_cell)
                    self.failed_goals.append(world)
                    self.get_logger().warning(
                        'Stuck; rotating to recover (attempt %d).'
                        % self.recover_count)
                    self.goal_cell = None
                self.last_plan_time = now - self._param('replan_period')
        else:
            self.stuck_since = None
            self.last_position = self.pose[:2]
            if moved > 0.5:
                self.recover_count = 0

    # ------------------------------------------------------------- visual servo
    def verify_target(self):
        """Accept only the true red panel, never the near-red distractor."""
        if self.latest_detections is None:
            return False, None
        stamp = self.latest_detections.header.stamp
        key = stamp.sec, stamp.nanosec
        timestamp = stamp.sec + stamp.nanosec * 1e-9
        age = self.seconds() - timestamp
        if not -0.05 <= age <= 1.8:
            return False, None
        if key == self.processed_detection:
            return self.latest_verified_target
        image = self.images.get(key)
        if image is None:
            # The image and detection are delivered by different publishers.
            # Retain the preceding confirmed sample until its freshness limit.
            if self.processed_detection is not None:
                sec, nanosec = self.processed_detection
                if self.seconds() - sec - nanosec * 1e-9 <= 1.8:
                    return self.latest_verified_target
            return False, None
        self.processed_detection = key
        self.latest_verified_target = False, None
        detections = self.latest_detections.detections
        if not detections:
            return False, None
        best = max(detections, key=lambda d: d.bbox.size_x * d.bbox.size_y)
        bbox = (best.bbox.center.position.x - 0.5 * best.bbox.size_x,
                best.bbox.center.position.y - 0.5 * best.bbox.size_y,
                best.bbox.size_x, best.bbox.size_y)
        try:
            image = image_to_bgr(image)
            pure, like, ratio = red_pixel_stats(
                image, bbox,
                int(self.get_parameter('hsv_max_hue').value),
                int(self.get_parameter('hsv_min_saturation').value),
                int(self.get_parameter('hsv_min_value').value))
        except Exception as exc:
            self.get_logger().warning(
                f'Colour verification failed: {exc}', throttle_duration_sec=5.0)
            return False, None
        verified = (pure >= self._param('min_verified_area') and
                    (like == 0 or ratio >= 0.6))
        if not verified:
            now = self.seconds()
            if now - self.last_reject_log > 3.0:
                self.last_reject_log = now
                self.get_logger().info(
                    'Rejected red candidate (pure=%d, red-like=%d, ratio=%.2f);'
                    ' likely the near-red distractor.' % (pure, like, ratio))
            return False, None
        width = self.latest_image.width
        self.verified_offset = 2 * best.bbox.center.position.x / width - 1
        distance = bbox_to_range(bbox, width, 1.2217, self._param('target_width'))
        panel = panel_from_scan(bbox, width, 1.2217, self._param('target_width'),
                                self.scan)
        self.range_verified = panel is not None or (
            bbox[0] > 2 and bbox[0] + bbox[2] < width - 2)
        if panel is not None:
            self.verified_offset, distance = panel
        self.latest_verified_target = True, distance
        return self.latest_verified_target

    def tracking_step(self):
        now = self.seconds()
        verified, distance = self.verify_target()
        if verified and distance is not None:
            self.last_verified_time = now
            self.target_range = distance
            self.stale_logged = False
        elif not self.stale_logged and \
                now - self.last_verified_time > self._param('target_lost_timeout'):
            self.stale_logged = True
            self.get_logger().info(
                'Target out of view; resuming exploration.')

        if now - self.last_verified_time > self._param('target_lost_timeout'):
            # Never drive towards a candidate that has not passed the colour
            # check (this is what keeps the vehicle away from the distractor).
            self.state = EXPLORE
            self.hold_start = None
            self.plan = []
            self.goal_cell = None
            self.last_plan_time = 0.0
            return

        if not verified:
            # A recent but currently unseen target: stand still instead of
            # following a stale bbox / offset.
            if self.hold_start is not None and now - self.hold_last_sample > 1.8:
                self.hold_start = None
            self.stop()
            return

        offset_x = self.verified_offset
        distance = self.target_range if self.target_range is not None else 2.0
        goal_distance = self._param('target_distance')
        tolerance = self._param('target_distance_tolerance')
        offset_tolerance = self._param('target_offset_tolerance')

        distance_error = distance - goal_distance
        vx = max(-0.25, min(self._param('max_linear_speed'),
                            self._param('k_distance') * distance_error))
        wz = max(-self._param('max_angular_speed'),
                 min(self._param('max_angular_speed'),
                     -self._param('k_yaw') * offset_x))
        vy = max(-self._param('max_lateral_speed'),
                 min(self._param('max_lateral_speed'),
                     -self._param('k_lateral') * offset_x *
                     self._param('max_lateral_speed') * 2.0))

        # Wall safety always wins over the visual servo.
        front = self._front_range()
        nearest = self._nearest_wall()
        if nearest is not None and nearest < self._param('safety_distance'):
            vx = min(vx, 0.0)
        if front is not None and front < 0.18:
            vx = 0.0

        if (self.range_verified and abs(offset_x) <= offset_tolerance
                and abs(distance_error) <= tolerance):
            sec, nanosec = self.processed_detection
            sample = sec + nanosec * 1e-9
            if self.hold_start is None:
                self.hold_start = sample
                self.get_logger().info('Target acquired at goal pose; holding.')
            elif sample - self.hold_last_sample > 1.8:
                self.hold_start = sample
            self.hold_last_sample = sample
            if sample - self.hold_start >= self._param('target_hold_time'):
                self.finish_mission(offset_x, distance)
                return
            self.stop()
            return
        self.hold_start = None
        if abs(offset_x) > offset_tolerance:
            vx = min(vx, 0.0)
        self.set_command(vx, vy, wz)

    def finish_mission(self, offset_x, distance):
        self.state = DONE
        self.mission_done = True
        self.stop()
        msg = Bool()
        msg.data = True
        self.done_pub.publish(msg)
        self.get_logger().info(
            'MISSION COMPLETE: offset_x=%.3f, range=%.2f m, hold=%.1f s'
            % (offset_x, distance, self._param('target_hold_time')))

    # ------------------------------------------------------------------ ticks
    def control_tick(self):
        if self.pose is None or self.mission_done:
            if self.mission_done:
                self.stop()
            return
        if self.scan is None or self.seconds() - self.last_scan_wall > 1.0:
            self.stop()
            if self.hold_start is not None and self.seconds() - self.hold_last_sample > 1.8:
                self.hold_start = None
            return
        nearest = self._nearest_wall()
        if self.state == EXPLORE and self.latest_detections is None:
            self.stop()
            return
        if self.state == EXPLORE:
            verified, distance = (self.verify_target() if self.detected and
                                  self.offset is not None else (False, None))
            if verified:
                self.last_verified_time = self.seconds()
                self.state = TRACK
                self.hold_start = None
                self.stale_logged = False
                self.stop()
                self.get_logger().info(
                    'Confirmed red target at %.2f m; visual servo engaged.' % distance)
            else:
                self.explore_step()
        elif self.state == TRACK:
            self.tracking_step()
        if nearest is not None and nearest < self._param('safety_distance') * 0.5 \
                and self.state != DONE:
            # Hard stop if the range sensor says we are about to touch.
            self.set_command(0.0, 0.0, 0.0)

        # Publish the estimated trajectory.
        now = self.get_clock().now()
        if (now.nanoseconds - self.last_trail_time) > 5e8:
            self.last_trail_time = now.nanoseconds
            pose = PoseStamped()
            pose.header.stamp = now.to_msg()
            pose.header.frame_id = 'odom'
            pose.pose.position.x = self.pose[0]
            pose.pose.position.y = self.pose[1]
            yaw = self.pose[2]
            pose.pose.orientation.z = math.sin(yaw * 0.5)
            pose.pose.orientation.w = math.cos(yaw * 0.5)
            self.trail.append(pose)
            path = Path()
            path.header = pose.header
            path.poses = self.trail
            self.path_pub.publish(path)

    def mission_tick(self):
        now = self.get_clock().now()
        if self.mission_done:
            msg = Bool()
            msg.data = True
            self.done_pub.publish(msg)
            return
        if self.mission_start is None:
            return
        elapsed = (now.nanoseconds - self.mission_start.nanoseconds) * 1e-9
        if elapsed > self._param('mission_timeout'):
            self.get_logger().warning(
                'Mission timeout (%.0f s) reached without completing the '
                'visual approach.' % elapsed)
            self.state = DONE
            self.stop()
            self.mission_start = None


def main(args=None):
    rclpy.init(args=args)
    node = MazeExplorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
