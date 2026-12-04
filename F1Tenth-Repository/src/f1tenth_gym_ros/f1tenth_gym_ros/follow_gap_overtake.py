import math
import signal
import time
import numpy as np

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry


class FollowGap(Node):

    def __init__(self):
        super().__init__('follow_gap_overtake_controller')

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Odometry subscriber for lap tracking.
        self.odom_sub = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10
        )

        # Controller parameters
        self.max_steering = 0.42
        self.wheelbase = 0.3302
        self.lookahead_min = 0.90
        self.lookahead_max = float(self.declare_parameter('lookahead_max', 1.60).value)
        self.lookahead_base = 0.80
        self.lookahead_speed_gain = float(self.declare_parameter('lookahead_speed_gain', 0.25).value)
        self.cruise_speed = float(self.declare_parameter('cruise_speed', 2.8).value)
        self.p_lat = float(self.declare_parameter('max_lateral_accel', 2.5).value)
        self.p_acc = float(self.declare_parameter('max_acceleration', 1.5).value)
        self.p_dec = float(self.declare_parameter('max_deceleration', 2.5).value)
        self.p_comf = float(self.declare_parameter('comfortable_decel', 3.0).value)
        self.get_logger().info(f'Speed params: cruise={self.cruise_speed}, lat={self.p_lat}, acc={self.p_acc}, dec={self.p_dec}, comf={self.p_comf}, la_max={self.lookahead_max}, la_gain={self.lookahead_speed_gain}')
        self.vehicle_width = 0.30
        self.safety_margin = 0.15

        self.max_look_angle = 1.22
        self.max_processed_range = float(
            self.declare_parameter('lidar_obstacle_range', 12.0).value
        )
        self.trajectory_horizon = float(
            self.declare_parameter('trajectory_horizon', 10.5).value
        )
        self.min_valid_obstacle_range = 0.10
        self.gap_threshold = 1.20

        self.last_scan_time = None
        self.last_steering = 0.0
        self.last_target_angle = 0.0
        self.last_speed = 0.0
        self.last_speed_update_time = time.monotonic()

        # Latest vehicle pose from odometry (world coordinates).
        self.pose_x = None
        self.pose_y = None
        self.pose_yaw = None

        # Five static obstacle centers from SaoPaulo_obs_map.
        # Coordinates are converted from the 2000x2000 map image.
        self.static_obstacles = [
            {'id': 'O1', 'x': 5.321,  'y': 45.006},
            {'id': 'O2', 'x': 29.023, 'y': -24.491},
            {'id': 'O3', 'x': 45.605, 'y': 19.987},
            {'id': 'O4', 'x': -1.360, 'y': 3.942},
            {'id': 'O5', 'x': 31.169, 'y': 54.126},
        ]

        # Persistent map-obstacle tracking state.
        self.map_obstacle_id = None
        self.map_obstacle_side = 0

        # Persistent obstacle avoidance state.
        self.overtake_active = False
        self.overtake_side = 0
        self.overtake_clear_scans = 0
        self.overtake_started_at = 0.0

        self.overtake_trigger_range = 3.0
        self.overtake_release_range = 3.8
        self.overtake_release_scans = 25
        self.overtake_min_hold = 0.60

        self.left_side_clearance = 0.0
        self.right_side_clearance = 0.0

        # Lap counter and lap timing.
        self.lap_count = 0
        self.lap_times = []
        self.last_lap_time = None
        self.fastest_lap_time = None
        self.fastest_lap_number = None
        self.lap_start_time = None

        # Start/finish gate is initialized from the first odometry pose.
        self._lap_gate_initialized = False
        self._lap_departed = False
        self._lap_origin_x = 0.0
        self._lap_origin_y = 0.0
        self._lap_origin_yaw = 0.0
        self._lap_prev_s = None
        self._lap_prev_l = None
        self._lap_prev_yaw = None
        self._lap_prev_time = None
        self._lap_last_crossing_time = None

        # Gate validation settings.
        self._lap_gate_half_width = 3.0
        self._lap_heading_tolerance = 0.8
        self._lap_departure_distance = 0.5
        self._lap_cooldown = 5.0
        # --- lap fix: gate direction from real motion ---
        self._lap_gate_ready = False
        self._lap_gate_yaw = 0.0
        self._lap_gate_setup_distance = 2.5
        self._lap_motion_threshold = 0.05

        # Display lap dashboard once per second.
        self.lap_dashboard_timer = self.create_timer(
            1.0,
            self.lap_dashboard_callback
        )

        # Stop the car if LiDAR data becomes unavailable.
        self.watchdog = self.create_timer(
            0.2,
            self.watchdog_callback
        )

        self.publish_command(0.0, 0.0)

        self.get_logger().info(
            'Follow-the-Gap controller started. Waiting for LiDAR...'
        )

    def publish_command(self, steering, speed):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ego_racecar/base_link'

        msg.drive.steering_angle = float(steering)
        msg.drive.speed = float(speed)

        self.drive_pub.publish(msg)
        self.last_speed = float(speed)
        self.last_speed_update_time = time.monotonic()


    @staticmethod
    def _wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _format_lap_time(seconds):
        if seconds is None:
            return "--:--.---"

        minutes = int(seconds // 60)
        remaining = seconds - minutes * 60

        return f"{minutes:02d}:{remaining:06.3f}"

    def odom_callback(self, msg):

        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation

        x = position.x
        y = position.y

        # Convert quaternion to yaw.
        sin_yaw = 2.0 * (
            orientation.w * orientation.z
            + orientation.x * orientation.y
        )

        cos_yaw = 1.0 - 2.0 * (
            orientation.y ** 2
            + orientation.z ** 2
        )

        yaw = math.atan2(sin_yaw, cos_yaw)

        # Store the latest world pose for map-based obstacle detection.
        self.pose_x = x
        self.pose_y = y
        self.pose_yaw = yaw

        now = time.monotonic()

        # Step 1: remember the spawn position (origin of the gate).
        if not self._lap_gate_initialized:

            self._lap_origin_x = x
            self._lap_origin_y = y
            self._lap_origin_yaw = yaw

            self._lap_prev_s = 0.0
            self._lap_prev_l = 0.0
            self._lap_prev_yaw = yaw
            self._lap_prev_time = now

            # The lap timer starts only when the car really moves.
            self.lap_start_time = None
            self._lap_gate_ready = False
            self._lap_gate_yaw = yaw
            self._lap_gate_initialized = True

            self.get_logger().info(
                "Lap tracking initialized. Waiting for the car to move..."
            )

            return

        dx = x - self._lap_origin_x
        dy = y - self._lap_origin_y
        distance_from_origin = math.hypot(dx, dy)

        # Step 2: start the lap timer when the car leaves the spawn point.
        if (
            self.lap_start_time is None
            and distance_from_origin >= self._lap_motion_threshold
        ):
            self.lap_start_time = now

        # Step 3: orient the gate along the REAL driving direction
        # (the spawn yaw may not match the direction of the track).
        if not self._lap_gate_ready:

            if distance_from_origin >= self._lap_gate_setup_distance:

                self._lap_gate_yaw = math.atan2(dy, dx)
                self._lap_gate_ready = True
                self._lap_departed = True

                self.get_logger().info(
                    "Lap gate armed. Driving direction "
                    f"{math.degrees(self._lap_gate_yaw):.1f} deg "
                    f"(spawn yaw {math.degrees(self._lap_origin_yaw):.1f} deg)."
                )

                self._lap_prev_s = distance_from_origin
                self._lap_prev_l = 0.0
            else:
                self._lap_prev_s = None
                self._lap_prev_l = None

            self._lap_prev_yaw = yaw
            self._lap_prev_time = now
            return

        cos_gate = math.cos(self._lap_gate_yaw)
        sin_gate = math.sin(self._lap_gate_yaw)

        # Distance along the driving direction of the first meters.
        signed_s = dx * cos_gate + dy * sin_gate

        # Lateral distance from the start/finish gate.
        lateral = -dx * sin_gate + dy * cos_gate

        previous_s = self._lap_prev_s

        # Detect crossing from the approach side to the finish side.
        if (
            self._lap_departed
            and previous_s is not None
            and previous_s < 0.0
            and signed_s >= 0.0
        ):

            denominator = signed_s - previous_s

            if denominator > 1e-9:

                fraction = -previous_s / denominator

                crossing_lateral = (
                    self._lap_prev_l
                    + fraction * (lateral - self._lap_prev_l)
                )

                yaw_delta = self._wrap_angle(
                    yaw - self._lap_prev_yaw
                )

                crossing_yaw = self._wrap_angle(
                    self._lap_prev_yaw + fraction * yaw_delta
                )

                heading_error = self._wrap_angle(
                    crossing_yaw - self._lap_gate_yaw
                )

                crossing_time = (
                    self._lap_prev_time
                    + fraction * (now - self._lap_prev_time)
                )

                valid_lateral = (
                    abs(crossing_lateral)
                    <= self._lap_gate_half_width
                )

                valid_heading = (
                    abs(heading_error)
                    <= self._lap_heading_tolerance
                )

                cooldown_ok = (
                    self._lap_last_crossing_time is None
                    or crossing_time - self._lap_last_crossing_time
                    >= self._lap_cooldown
                )

                accepted = valid_lateral and valid_heading and cooldown_ok

                # Diagnostic: shows why a lap was counted or rejected.
                self.get_logger().info(
                    f"Gate crossing: lateral={crossing_lateral:+.2f} m "
                    f"(max {self._lap_gate_half_width:.1f}), "
                    f"heading_error={math.degrees(heading_error):+.1f} deg "
                    f"(max {math.degrees(self._lap_heading_tolerance):.0f}), "
                    f"cooldown_ok={cooldown_ok} -> "
                    f"{'COUNTED' if accepted else 'REJECTED'}"
                )

                if accepted:
                    self.record_completed_lap(crossing_time)

        self._lap_prev_s = signed_s
        self._lap_prev_l = lateral
        self._lap_prev_yaw = yaw
        self._lap_prev_time = now

    def record_completed_lap(self, crossing_time):

        if self.lap_start_time is None:
            self.lap_start_time = crossing_time
            return

        lap_time = crossing_time - self.lap_start_time

        if lap_time <= 0.0:
            return

        self.lap_count += 1
        self.last_lap_time = lap_time
        self.lap_times.append(lap_time)

        # Update fastest lap.
        if (
            self.fastest_lap_time is None
            or lap_time < self.fastest_lap_time
        ):
            self.fastest_lap_time = lap_time
            self.fastest_lap_number = self.lap_count

        self._lap_last_crossing_time = crossing_time

        # Start timing the next lap.
        self.lap_start_time = crossing_time

        # Print completed lap and full lap history.
        lines = [
            "+------+------------+",
            "| LAP  | LAP TIME   |",
            "+------+------------+",
        ]

        for index, elapsed in enumerate(self.lap_times, start=1):
            marker = " *" if index == self.fastest_lap_number else ""
            lines.append(
                f"| {index:4d} | "
                f"{self._format_lap_time(elapsed):<10} |{marker}"
            )

        lines.append("+------+------------+")
        lines.append("* = FASTEST LAP")

        self.get_logger().info(
            f"COMPLETED LAP {self.lap_count}: "
            f"{self._format_lap_time(lap_time)}\n"
            + "\n".join(lines)
        )

    def lap_dashboard_callback(self):

        if self.lap_start_time is None:
            return

        current_time = time.monotonic()

        current_lap_time = (
            current_time - self.lap_start_time
        )

        lines = [
            "",
            "+--------------------------------------+",
            "|          F1TENTH LAP DASHBOARD       |",
            "+--------------------------------------+",
            f"| Completed laps : {self.lap_count:<17}|",
            f"| Current lap    : {self.lap_count + 1:<17}|",
            f"| Lap timer      : {self._format_lap_time(current_lap_time)}     |",
            f"| Last lap       : {self._format_lap_time(self.last_lap_time)}     |",
            f"| Fastest lap    : {self._format_lap_time(self.fastest_lap_time)}     |",
            f"| Fastest lap #  : {str(self.fastest_lap_number or '--'):<17}|",
            "+--------------------------------------+",
        ]

        self.get_logger().info("\n".join(lines))

    def watchdog_callback(self):
        if self.last_scan_time is None:
            self.publish_command(0.0, 0.0)
            return

        elapsed = (
            self.get_clock().now() - self.last_scan_time
        ).nanoseconds / 1e9

        if elapsed > 0.5:
            self.publish_command(0.0, 0.0)

    def scan_callback(self, scan):

        self.last_scan_time = self.get_clock().now()

        if not scan.ranges or scan.angle_increment <= 0.0:
            self.publish_command(0.0, 0.0)
            return

        # 1. Process all LiDAR measurements.
        raw = np.asarray(scan.ranges, dtype=float)

        angles = (
            scan.angle_min
            + np.arange(len(raw)) * scan.angle_increment
        )

        processed = np.zeros_like(raw)

        valid = (
            np.isfinite(raw)
            & (raw > self.min_valid_obstacle_range)
            & (raw <= scan.range_max)
        )

        processed[valid] = np.minimum(
            raw[valid],
            self.max_processed_range
        )

        # Infinite readings represent open space.
        processed[np.isinf(raw)] = min(
            scan.range_max,
            self.max_processed_range
        )

        # 2. Extract the forward field of view for Follow-the-Gap.
        view = np.abs(angles) <= self.max_look_angle

        local_angles = angles[view]
        local_ranges = processed[view].copy()

        # MAP-LIDAR CONFIRMATION:
        # Match measured LiDAR endpoints against the five
        # known static obstacle centers in the map.

        map_matches = []
        detected_map_id = None
        detected_map_lateral = 0.0
        front_obstacle_min = float('inf')

        if (
            self.pose_x is not None
            and self.pose_y is not None
            and self.pose_yaw is not None
        ):
            map_valid = (
                np.isfinite(raw)
                & (raw > 0.10)
                & (
                    raw
                    <= min(scan.range_max, self.max_processed_range)
                )
            )

            valid_indices = np.flatnonzero(map_valid)

            if len(valid_indices) > 0:
                measured_ranges = raw[valid_indices]
                measured_angles = angles[valid_indices]

                local_x = measured_ranges * np.cos(measured_angles)
                local_y = measured_ranges * np.sin(measured_angles)

                cos_yaw = math.cos(self.pose_yaw)
                sin_yaw = math.sin(self.pose_yaw)

                world_x = (
                    self.pose_x
                    + cos_yaw * local_x
                    - sin_yaw * local_y
                )

                world_y = (
                    self.pose_y
                    + sin_yaw * local_x
                    + cos_yaw * local_y
                )

                for obstacle in self.static_obstacles:
                    dx = obstacle['x'] - self.pose_x
                    dy = obstacle['y'] - self.pose_y

                    forward = (
                        cos_yaw * dx + sin_yaw * dy
                    )

                    lateral = (
                        -sin_yaw * dx + cos_yaw * dy
                    )

                    center_range = math.hypot(dx, dy)

                    if forward <= 0.20:
                        continue

                    if center_range > self.overtake_trigger_range + 0.50:
                        continue

                    endpoint_distances = np.hypot(
                        world_x - obstacle['x'],
                        world_y - obstacle['y']
                    )

                    # The mapped obstacle is approximately 0.44 m
                    # wide. Allow a tolerance for its boundary,
                    # LiDAR sampling and map/pose discretization.
                    matching_points = endpoint_distances <= 0.50

                    if np.any(matching_points):
                        map_matches.append((
                            center_range,
                            obstacle['id'],
                            lateral,
                            float(np.min(
                                endpoint_distances[matching_points]
                            ))
                        ))

        if map_matches:
            map_matches.sort(key=lambda item: item[0])

            (
                front_obstacle_min,
                detected_map_id,
                detected_map_lateral,
                map_match_error
            ) = map_matches[0]

        obstacle_detected = detected_map_id is not None

        def sector_clearance(low, high):
            mask = (
                (angles >= low)
                & (angles <= high)
                & np.isfinite(processed)
                & (processed > 0.10)
            )

            values = processed[mask]

            if len(values) < 5:
                return 0.0

            return float(np.percentile(values, 25))

        self.left_side_clearance = sector_clearance(0.35, 1.05)
        self.right_side_clearance = sector_clearance(-1.05, -0.35)

        now = time.monotonic()

        # Start an avoidance manoeuvre when a compact object
        # is detected in the forward corridor.
        if not self.overtake_active and obstacle_detected:

            if abs(
                self.left_side_clearance
                - self.right_side_clearance
            ) > 0.10:

                self.overtake_side = (
                    1 if self.left_side_clearance
                    > self.right_side_clearance else -1
                )

            else:
                self.overtake_side = (
                    1 if self.last_target_angle >= 0.0 else -1
                )

            self.overtake_active = True
            self.overtake_started_at = now
            self.overtake_clear_scans = 0
            self.map_obstacle_id = detected_map_id
            self.map_obstacle_side = self.overtake_side

            self.get_logger().info(
                'AVOIDANCE STARTED: '
                f'obstacle={self.map_obstacle_id}, '
                f'{"LEFT" if self.overtake_side > 0 else "RIGHT"}, '
                f'distance={front_obstacle_min:.2f}m, '
                f'left={self.left_side_clearance:.2f}m, '
                f'right={self.right_side_clearance:.2f}m'
            )

        elif self.overtake_active:

            if obstacle_detected:
                self.map_obstacle_id = detected_map_id

            if not obstacle_detected:
                self.overtake_clear_scans += 1
            else:
                self.overtake_clear_scans = 0

            held_time = now - self.overtake_started_at

            if (
                self.overtake_clear_scans
                >= self.overtake_release_scans
                and held_time >= self.overtake_min_hold
            ):

                self.get_logger().info(
                    'OBSTACLE CLEARED: returning to Follow-the-Gap.'
                )

                self.overtake_active = False
                self.overtake_side = 0
                self.overtake_clear_scans = 0
                self.map_obstacle_id = None
                self.map_obstacle_side = 0



        valid_local = np.flatnonzero(local_ranges > 0.0)

        if len(valid_local) < 5:
            self.publish_command(0.0, 0.0)
            return

        # 3. Find the nearest obstacle and create one safety bubble.
        closest_index = min(
            valid_local,
            key=lambda i: local_ranges[i]
        )

        closest_distance = float(local_ranges[closest_index])

        bubble_radius = math.atan2(
            self.vehicle_width / 2.0 + self.safety_margin,
            max(closest_distance, 0.05)
        )

        bubble_points = int(
            math.ceil(bubble_radius / scan.angle_increment)
        )

        bubble_start = max(0, closest_index - bubble_points)
        bubble_end = min(
            len(local_ranges) - 1,
            closest_index + bubble_points
        )

        gap_ranges = local_ranges.copy()
        gap_ranges[bubble_start:bubble_end + 1] = 0.0

        # 4. Find candidate gaps using adaptive thresholds.
        gaps = []

        thresholds = (
            self.gap_threshold,
            max(0.80, self.gap_threshold * 0.75),
            0.60
        )

        selected_threshold = None

        for threshold in thresholds:

            current_gaps = []
            i = 0

            while i < len(gap_ranges):

                if gap_ranges[i] >= threshold:
                    gap_start = i

                    while (
                        i < len(gap_ranges)
                        and gap_ranges[i] >= threshold
                    ):
                        i += 1

                    gap_end = i - 1

                    if gap_end - gap_start + 1 >= 5:
                        current_gaps.append(
                            (gap_start, gap_end)
                        )
                else:
                    i += 1

            if current_gaps:
                gaps = current_gaps
                selected_threshold = threshold
                break

        # Select a target direction.
        if gaps:

            def gap_score(gap):

                center = (gap[0] + gap[1]) // 2
                angle = local_angles[center]

                continuity = abs(
                    self._wrap_angle(
                        angle - self.last_target_angle
                    )
                )

                forward_cost = abs(angle)

                side_penalty = 0.0

                if self.overtake_active:
                    if angle * self.overtake_side < -0.03:
                        side_penalty = 0.85

                return (
                    0.55 * continuity
                    + 0.30 * forward_cost
                    + side_penalty
                )

            best_gap = min(gaps, key=gap_score)

            gap_start, gap_end = best_gap
            gap_center = (gap_start + gap_end) // 2

            # Select the deepest point near the gap center.
            inner_start = max(
                gap_start,
                gap_center - max(1, (gap_end-gap_start)//4)
            )

            inner_end = min(
                gap_end,
                gap_center + max(1, (gap_end-gap_start)//4)
            )

            target_index = max(
                range(inner_start, inner_end + 1),
                key=lambda i: gap_ranges[i]
            )

        else:
            # No wide gap: choose the maximum measured free direction.
            target_index = int(np.argmax(gap_ranges))

            if gap_ranges[target_index] <= 0.0:
                self.publish_command(0.0, 0.0)
                return

        target_angle = float(local_angles[target_index])

        lookahead_distance = (
            self.lookahead_base
            + self.lookahead_speed_gain * self.last_speed
        )

        lookahead_distance = max(
            self.lookahead_min,
            min(self.lookahead_max, lookahead_distance)
        )

        target_distance = min(
            lookahead_distance,
            float(gap_ranges[target_index])
        )

        target_distance = max(target_distance, 0.10)

        # Follow-the-Gap preferred steering using Pure Pursuit.
        preferred_curvature = (
            2.0 * math.sin(target_angle) / target_distance
        )

        preferred_steering = math.atan(
            self.wheelbase * preferred_curvature
        )

        preferred_steering = max(
            -self.max_steering,
            min(self.max_steering, preferred_steering)
        )

        # 5. Build a Cartesian point cloud from LiDAR.
        # All visible returns are treated as potential obstacles,
        # including track walls and the five static obstacles.

        sample_indices = np.arange(0, len(raw), 3)

        sample_ranges = raw[sample_indices]
        sample_angles = angles[sample_indices]

        point_valid = (
            np.isfinite(sample_ranges)
            & (sample_ranges > 0.05)
            & (sample_ranges <= min(scan.range_max, self.max_processed_range))
        )

        sample_ranges = sample_ranges[point_valid]
        sample_angles = sample_angles[point_valid]

        points_x = sample_ranges * np.cos(sample_angles)
        points_y = sample_ranges * np.sin(sample_angles)

        forward_points = points_x > -0.20

        points = np.column_stack((
            points_x[forward_points],
            points_y[forward_points]
        ))

        if len(points) < 10:
            self.publish_command(0.0, 0.0)
            return

        # 6. Test candidate Ackermann trajectories.
        horizon = self.trajectory_horizon
        path_samples = np.arange(0.10, horizon + 0.001, 0.10)

        # Increase clearance as speed increases.
        required_clearance = (
            self.vehicle_width / 2.0
            + self.safety_margin
            + 0.08
            + min(0.15, 0.025 * max(self.last_speed, 0.0))
        )

        # Include the preferred and previous steering angles.
        # This improves steering continuity.
        steering_candidates = np.unique(
            np.round(
                np.append(
                    np.linspace(
                        -self.max_steering,
                        self.max_steering,
                        19
                    ),
                    [preferred_steering, self.last_steering]
                ),
                4
            )
        )

        steering_candidates = np.unique(
            np.round(
                np.append(
                    steering_candidates,
                    [preferred_steering, self.last_steering]
                ),
                4
            )
        )

        results = []

        for candidate in steering_candidates:

            curvature = math.tan(candidate) / self.wheelbase

            safe_distance = 0.0
            minimum_clearance = float('inf')

            for distance in path_samples:

                if abs(curvature) < 1e-8:
                    path_x = distance
                    path_y = 0.0
                else:
                    path_x = math.sin(
                        curvature * distance
                    ) / curvature

                    path_y = (
                        1.0 - math.cos(
                            curvature * distance
                        )
                    ) / curvature

                dx = points[:, 0] - path_x
                dy = points[:, 1] - path_y

                nearest_distance = float(
                    np.sqrt(dx * dx + dy * dy).min()
                )

                # Reject trajectories approaching walls or obstacles.
                if nearest_distance < required_clearance:
                    break

                safe_distance = float(distance)

                minimum_clearance = min(
                    minimum_clearance,
                    nearest_distance
                )

            results.append((
                float(candidate),
                safe_distance,
                minimum_clearance
            ))

        # 7. Select a safe trajectory.
        # Positive steering is LEFT; negative steering is RIGHT.
        selection_results = results

        if self.overtake_active and self.overtake_side != 0:

            preferred_side = [
                result for result in results
                if result[0] * self.overtake_side > 0.005
            ]

            opposite_side = [
                result for result in results
                if result[0] * self.overtake_side < -0.005
            ]

            preferred_max = max(
                (result[1] for result in preferred_side),
                default=0.0
            )

            opposite_max = max(
                (result[1] for result in opposite_side),
                default=0.0
            )

            # Keep the preferred side if it has a safe path.
            if preferred_max >= 0.45:
                selection_results = preferred_side

            # Otherwise, try the opposite side if it is safe.
            elif opposite_max >= 0.45:
                selection_results = opposite_side

                old_side = self.overtake_side
                self.overtake_side = -old_side
                self.map_obstacle_side = self.overtake_side

                self.get_logger().warning(
                    'PREFERRED SIDE BLOCKED: '
                    f'preferred_max={preferred_max:.2f}m, '
                    f'opposite_max={opposite_max:.2f}m. '
                    'Switching avoidance direction.'
                )

            # Neither side is safe. Keep directional candidates
            # so the normal emergency-stop condition is applied.
            else:
                selection_results = preferred_side + opposite_side

                if not selection_results:
                    selection_results = results

        maximum_safe_distance = max(
            result[1] for result in selection_results
        )

        if maximum_safe_distance < 0.45:

            now_warning = time.monotonic()

            if (
                not hasattr(self, '_last_no_safe_warning')
                or now_warning - self._last_no_safe_warning >= 1.0
            ):
                self.get_logger().warning(
                    'No safe trajectory available. '
                    f'max_safe={maximum_safe_distance:.2f}m. '
                    'Emergency stop.'
                )
                self._last_no_safe_warning = now_warning

            self.publish_command(0.0, 0.0)
            return

        # Prefer trajectories that preserve the longest safe distance.
        viable = [
            result for result in selection_results
            if result[1] >= maximum_safe_distance - 0.10
        ]

        def trajectory_score(result):

            steering, safe_distance, clearance = result

            continuity_cost = abs(
                steering - self.last_steering
            )

            gap_alignment_cost = abs(
                steering - preferred_steering
            )

            clearance_reward = min(clearance, 1.5)

            side_penalty = 0.0

            if self.overtake_active:
                if steering * self.overtake_side < -0.015:
                    side_penalty = 0.85

            return (
                1.20 * gap_alignment_cost
                + 0.90 * continuity_cost
                + side_penalty
                - 0.15 * clearance_reward
            )

        best_steering, safe_distance, actual_clearance = min(
            viable,
            key=trajectory_score
        )

        # Use the validated steering candidate directly.
        # Do not smooth it into an unvalidated trajectory.
        steering = best_steering

        self.last_steering = steering
        self.last_target_angle = target_angle

        # 8. Adaptive speed control.
        curvature = math.tan(steering) / self.wheelbase

        desired_speed = self.cruise_speed

        if abs(curvature) > 1e-6:

            corner_speed = math.sqrt(
                self.p_lat / abs(curvature)
            )

            desired_speed = min(
                desired_speed,
                corner_speed
            )

        stop_margin = 0.35

        # Account for sensor, processing and command reaction delay.
        reaction_time = 0.12
        reaction_distance = max(
            0.0,
            self.last_speed
        ) * reaction_time

        available_distance = max(
            0.0,
            safe_distance - stop_margin - reaction_distance
        )

        obstacle_speed = math.sqrt(
            2.0 * self.p_comf * available_distance
        )

        desired_speed = min(
            desired_speed,
            obstacle_speed
        )

        now = time.monotonic()

        dt = max(
            0.001,
            min(now - self.last_speed_update_time, 0.1)
        )

        if safe_distance <= 0.45:
            speed = 0.0

        else:

            max_acceleration = self.p_acc
            max_deceleration = self.p_dec

            if safe_distance < 1.40:
                max_deceleration = max(
                    4.0,
                    self.p_dec,
                    self.p_comf
                )

            speed_change = desired_speed - self.last_speed

            if speed_change > 0.0:
                max_change = max_acceleration * dt
            else:
                max_change = max_deceleration * dt

            speed_change = max(
                -max_change,
                min(max_change, speed_change)
            )

            speed = max(
                0.0,
                self.last_speed + speed_change
            )

        # Diagnostic log once per second.
        now_log = time.monotonic()

        if (
            not hasattr(self, '_last_trajectory_log')
            or now_log - self._last_trajectory_log >= 1.0
        ):

            self.get_logger().info(
                f'Trajectory: steering={steering:+.3f} rad, '
                f'safe_distance={safe_distance:.2f} m, '
                f'horizon={horizon:.2f} m, '
                f'clearance={actual_clearance:.2f} m, '
                f'required_clearance={required_clearance:.2f} m, '
                f'target={math.degrees(target_angle):+.1f} deg, '
                f'speed={speed:.2f} m/s, '
                f'gap_threshold={selected_threshold}, 'f'overtake={self.overtake_active}, 'f'side={self.overtake_side}'
            )

            self._last_trajectory_log = now_log

        self.publish_command(steering, speed)


stop_requested = False


def request_stop(signum, frame):
    global stop_requested
    stop_requested = True


def main(args=None):
    global stop_requested
    stop_requested = False

    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    node = FollowGap()

    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)

    finally:
        node.get_logger().info('Stopping vehicle...')

        for _ in range(5):
            node.publish_command(0.0, 0.0)
            time.sleep(0.05)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
