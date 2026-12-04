import math
import time
import json
import os
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType

from pathlib import Path

import gym
import numpy as np
import rclpy

from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, Int32, Float64, String
from v70_benchmark import LapBenchmark
from tf2_ros import TransformBroadcaster


def validate_v68_braking(params, dt, integrator):
    from f110_gym.envs.dynamic_models import pid, vehicle_dynamics_st
    from f110_gym.envs.base_classes import Integrator
    keys = ("mu", "C_Sf", "C_Sr", "lf", "lr", "h", "m", "I", "s_min", "s_max",
            "sv_min", "sv_max", "v_switch", "a_max", "v_min", "v_max")
    args = [params[k] for k in keys]
    def derivative(state, u):
        return vehicle_dynamics_st(state, u, *args)
    for initial in (5.0, 8.0, 10.0, 12.0, 15.0):
        s = np.array([0., 0., 0., initial, 0., 0., 0.])
        for _ in range(int(15.0/dt)):
            if s[3] <= 0.01:
                break
            a, sv = pid(0., 0., s[3], s[2], params['sv_max'], params['a_max'], params['v_max'], params['v_min'])
            u = np.array([sv, a])
            k1 = derivative(s, u)
            if integrator is Integrator.RK4:
                k2 = derivative(s+dt*k1/2, u)
                k3 = derivative(s+dt*k2/2, u)
                k4 = derivative(s+dt*k3, u)
                s = s+dt*(k1+2*k2+2*k3+k4)/6
            elif integrator is Integrator.Euler:
                s = s+dt*k1
            else:
                raise RuntimeError("Unknown Gym integrator")
        allowed = initial*initial/10.0 + 0.25
        if not np.all(np.isfinite(s)) or s[3]>0.01 or s[0]>allowed or s[0]<0:
            raise RuntimeError(f"V68 BRAKE PREFLIGHT FAILED: v={initial} stop={s[0]:.3f} allowed={allowed:.3f}; keep V6.7")
        print(f"V68 BRAKE PREFLIGHT | v={initial:.1f} | stop={s[0]:.3f} | allowed={allowed:.3f} | PASS", flush=True)


class OvertakingCooldown:
    """One-shot simulator ground-truth pass detection and acknowledged cooldown."""
    def __init__(self):
        self.seen = [False, False]
        self.since = [None, None]
        self.passed = [False, False]
        self.state = "PASS_RED_BLUE"
        self.until = None

    def observe(self, t, xy, yaw, progress):
        events = []
        if self.state != "PASS_RED_BLUE":
            return events
        for j, i in enumerate((1, 2)):
            dx, dy = xy[0] - xy[i]
            c, s = math.cos(yaw[i]), math.sin(yaw[i])
            forward = c*dx+s*dy
            lateral = -s*dx+c*dy
            aligned = math.cos(yaw[0]-yaw[i]) >= 0.5
            close = aligned and abs(lateral) <= 2.5 and math.hypot(dx,dy) <= 6.0
            lead = progress[0]-progress[i]
            if close and forward < -0.8 and lead < 0.5:
                self.seen[j] = True
                self.passed[j] = False
                self.since[j] = None
            # Confirm rear of Ego is clear of opponent's front, with margin.
            if not self.passed[j]:
                valid = self.seen[j] and close and forward >= 1.0 and lead >= 0.5
                if not valid:
                    self.since[j] = None
                elif self.since[j] is None:
                    self.since[j] = t
                elif t-self.since[j] >= 0.20:
                    self.passed[j] = True
                    events.append(f"PASS_CONFIRMED | {'RED' if j == 0 else 'BLUE'} | sim={t:.2f}")
        if all(self.passed):
            self.state = "DISABLE_PENDING"
            events.append(f"BOTH_PASSED | requesting OFF | sim={t:.2f}")
        return events

    def desired(self, t):
        if self.state == "COOLDOWN" and t >= self.until:
            self.state = "ENABLE_PENDING"
        if self.state == "DISABLE_PENDING":
            return False
        if self.state == "ENABLE_PENDING":
            return True
        return None

    def acknowledge(self, value, t):
        if self.state == "DISABLE_PENDING" and value is False:
            self.state = "COOLDOWN"
            self.until = t+12.0
            return f"COOLDOWN_START | OFF | sim={t:.2f} | until={self.until:.2f}"
        if self.state == "ENABLE_PENDING" and value is True:
            self.state = "COMPLETE"
            return f"COOLDOWN_END | ON | sim={t:.2f}"
        raise RuntimeError("Unexpected cooldown acknowledgement")


class V684Convoy:
    """Simulation-only longitudinal catch-up governor; no steering or passing command."""
    def __init__(self):
        self.order = None
        self.previous = None

    @staticmethod
    def pair_gap(follower, leader, progress, xy, yaw):
        gap = float(progress[leader] - progress[follower])
        dx, dy = xy[leader] - xy[follower]
        c, s = math.cos(yaw[follower]), math.sin(yaw[follower])
        longitudinal = c*dx+s*dy
        lateral = -s*dx+c*dy
        # Local same-direction measurement supplements accumulated distance.
        if (math.hypot(dx, dy) <= 8.0 and abs(lateral) <= 2.0 and
                math.cos(yaw[leader]-yaw[follower]) >= 0.7 and abs(gap) <= 12.0):
            gap = min(gap, longitudinal)
        return gap

    @staticmethod
    def pair_cap(gap, leader_speed, follower_speed, max_speed):
        if gap <= 1.25:
            return 0.0
        # A follower far behind uses its own safe racing speed. Near the
        # leader, converge toward a time-headway gap, with stopping reserve.
        desired = 2.5 + 0.35*follower_speed
        pace = leader_speed + 0.75*(gap-desired)
        b, reaction = 3.0, 0.40
        available = max(0.0, gap-1.10) + leader_speed**2/(2.0*5.0)
        brake_cap = math.sqrt((b*reaction)**2+2.0*b*available)-b*reaction
        return max(0.0, min(max_speed, pace, brake_cap))

    def limit(self, actions, progress, xy, yaw, speeds, dt, max_speed):
        if not (np.all(np.isfinite(progress)) and np.all(np.isfinite(xy)) and
                np.all(np.isfinite(yaw)) and np.all(np.isfinite(speeds))):
            actions[1:, 1] = 0.0
            self.previous = np.zeros(4)
            return []
        speeds = np.maximum(0.0, speeds)
        if self.order is None:
            self.order = [0] + sorted((1,2,3), key=lambda i: float(progress[i]), reverse=True)
            self.previous = speeds.copy()
        records = []
        for idx in range(1,4):
            follower, leader = self.order[idx], self.order[idx-1]
            gap = self.pair_gap(follower, leader, progress, xy, yaw)
            ego_gap = self.pair_gap(follower, 0, progress, xy, yaw)
            cap = min(self.pair_cap(gap, speeds[leader], speeds[follower], max_speed),
                      self.pair_cap(ego_gap, speeds[0], speeds[follower], max_speed))
            raw = float(actions[follower,1])
            actions[follower,1] = min(raw, cap, self.previous[follower]+8.5*dt)
            records.append((follower,leader,gap,ego_gap,raw,float(actions[follower,1])))
        self.previous = actions[:,1].copy()
        return records


class MultiAgentBridge(Node):

    def __init__(self):

        super().__init__("multi_agent_bridge")

        self.num_agents = 4

        self.names = [
            "ego_racecar",
            "robot1",
            "robot2",
            "robot3"
        ]

        self.scan_topics = [
            "/scan",
            "/robot1/scan",
            "/robot2/scan",
            "/robot3/scan"
        ]

        self.drive_topics = [
            "/drive",
            "/robot1/drive",
            "/robot2/drive",
            "/robot3/drive"
        ]

        self.odom_topics = [
            "/ego_racecar/odom",
            "/robot1/odom",
            "/robot2/odom",
            "/robot3/odom"
        ]

        self.map_path = str(
            Path.home() /
            "F1Tenth-Repository/src/f1tenth_gym_ros/"
            "maps/SaoPaulo_obs_map"
        )

        formation_file = (
            Path(__file__).resolve().parent /
            "starting_formation.json"
        )

        formation = sorted(
            json.loads(formation_file.read_text()),
            key=lambda item: item["robot"]
        )

        if [r["robot"] for r in formation] != list(range(4)):
            raise RuntimeError("Invalid starting formation")

        self.initial_poses = np.array([
            [r["x"], r["y"], r["yaw"]]
            for r in formation
        ], dtype=float)

        # V7.0 owns the ten-lap finish; suppress the legacy zone-based finish.
        if int(os.environ.get("F1TENTH_TARGET_LAPS", "10")) != 10:
            raise RuntimeError("V7.0 requires 10 laps")
        os.environ["F1TENTH_TARGET_LAPS"] = "1000000"
        self.env = gym.make(
            "f110_gym:f110-v0",
            map=self.map_path,
            map_ext=".png",
            num_agents=self.num_agents
        )

        self.v68_max_speed = float(os.environ.get("V68_MAX_SPEED", "15.0"))
        if not 5.0 <= self.v68_max_speed <= 15.0:
            raise RuntimeError("V68_MAX_SPEED must be in [5, 15]")
        # V686 nominal model prerequisites; not a cornering validation.
        params = self.env.unwrapped.params
        if not (float(params['mu'])*9.81 >= 10.0 and float(params['a_max']) >= 9.0 and float(params['v_switch']) >= 7.319):
            raise RuntimeError("V686 MODEL PREFLIGHT FAILED: insufficient nominal acceleration/friction")
        print("V686 MODEL PREFLIGHT | nominal model PASS", flush=True)
        validate_v68_braking(self.env.unwrapped.params, self.env.unwrapped.timestep,
                             self.env.unwrapped.integrator)
        self.obs, _, self.done, _ = self.env.reset(
            self.initial_poses
        )

        if np.asarray(self.obs["scans"]).shape != (4, 1080):
            raise RuntimeError("Invalid LiDAR dimensions")

        if self.done or np.any(self.obs["collisions"]):
            raise RuntimeError("Initial formation collision")

        # Commands: [steering angle, speed]

        self.commands = np.zeros((4, 2), dtype=float)

        self.last_command = np.full(4, -np.inf)

        self.command_timeout = 0.30

        self.race_started = False
        self.race_halted = False

        self.collision_latch = np.zeros(4, dtype=bool)
        self.v68_travel = np.zeros(4, dtype=float)
        self.v68_start_offset = np.array([float(r["distance"]) for r in formation])
        self.v68_last_xy = np.column_stack((self.obs["poses_x"], self.obs["poses_y"]))
        self.v68_released = False
        self.v684_convoy = V684Convoy()
        self.v68_release_clients = [self.create_client(SetParameters, f"/gap_follow_robot{i}/set_parameters") for i in (1,2,3)]
        self.v68_pending = [None]*3
        self.v68_ack = [False]*3
        self.v68_distance_pub = self.create_publisher(Float64, "/race/ego_distance", 10)
        self.v68_release_pub = self.create_publisher(Bool, "/race/opponents_released", 10)
        self.v68_release_timer = self.create_timer(0.5, self.v68_release_callback)

        # V682: only Ego, once after BOTH red and blue are passed.
        self.v682 = OvertakingCooldown()
        self.v682_sim_steps = 0
        self.v682_dt = float(self.env.unwrapped.timestep)
        self.v682_client = self.create_client(SetParameters, "/gap_follow_ego/set_parameters")
        self.v682_pending = None
        self.v682_requested = None
        self.v682_retry_at = 0.0

        self.v70 = LapBenchmark(Path(__file__).with_name("v70_centerline.csv"),
                                self.v68_last_xy, Path(os.environ["V70_RUN_DIR"]))
        self.v70_last_actions = np.zeros((4,2))
        self.v70_still_steps = 0
        self.v70_metric_pubs = []
        for name in self.names:
            self.v70_metric_pubs.append({key:self.create_publisher(typ, f"/{name}/{key}", 10)
                for key,typ in (("last_lap_duration",Float64),("fastest_lap",Float64),
                    ("total_10_laps_time",Float64),("finished",Bool),("applied_drive",AckermannDriveStamped))})
        self.v70_completed_pub = self.create_publisher(Bool,"/race/completed",10)
        self.v70_elapsed_pub = self.create_publisher(Float64,"/race/elapsed_time",10)
        self.v70_total_pub = self.create_publisher(Float64,"/race/total_duration",10)
        self.v70_summary_pub = self.create_publisher(String,"/race/summary",10)
        self.v70_saved_second = -1
        self.tf_broadcaster = TransformBroadcaster(self)

        self.scan_publishers = []
        self.odom_publishers = []
        self.collision_publishers = []
        self.lap_publishers = []
        self.lap_time_publishers = []
        self.drive_subscribers = []

        self.halted_pub = self.create_publisher(
            Bool, "/race/halted", 10
        )

        # CREATE INDIVIDUAL ROS INTERFACES

        for i in range(self.num_agents):

            name = self.names[i]

            self.scan_publishers.append(
                self.create_publisher(
                    LaserScan,
                    self.scan_topics[i],
                    10
                )
            )

            self.odom_publishers.append(
                self.create_publisher(
                    Odometry,
                    self.odom_topics[i],
                    10
                )
            )

            self.collision_publishers.append(
                self.create_publisher(
                    Bool,
                    f"/{name}/collision",
                    10
                )
            )

            self.lap_publishers.append(
                self.create_publisher(
                    Int32,
                    f"/{name}/lap_count",
                    10
                )
            )

            self.lap_time_publishers.append(
                self.create_publisher(
                    Float64,
                    f"/{name}/lap_time",
                    10
                )
            )

            self.drive_subscribers.append(
                self.create_subscription(
                    AckermannDriveStamped,
                    self.drive_topics[i],
                    lambda msg, index=i:
                        self.drive_callback(msg, index),
                    10
                )
            )

        # ORIGINAL SIMULATION TIMER SETTINGS

        self.physics_timer = self.create_timer(
            0.01,
            self.physics_callback
        )

        self.publish_timer = self.create_timer(
            0.004,
            self.publish_callback
        )

        self.status_timer = self.create_timer(
            0.1,
            self.publish_status
        )

        self.get_logger().info(
            "MULTI-AGENT ROS BRIDGE: READY"
        )

        self.get_logger().info(
            f"Map: {self.map_path}"
        )

        self.get_logger().info(
            "Number of robots: 4"
        )

        for i, name in enumerate(self.names):

            x, y, yaw = self.initial_poses[i]

            self.get_logger().info(
                f"{name} | "
                f"x={x:.3f} | "
                f"y={y:.3f} | "
                f"yaw={yaw:.3f} | "
                f"collision={self.obs['collisions'][i]}"
            )

        self.get_logger().info(
            "Waiting for all four controllers..."
        )

    # RECEIVE INDIVIDUAL DRIVE COMMANDS

    def drive_callback(self, msg, index):

        if self.race_halted:
            return
        steering = float(msg.drive.steering_angle)
        speed = float(msg.drive.speed)

        if not (
            math.isfinite(steering) and
            math.isfinite(speed)
        ):
            self.commands[index] = [0.0, 0.0]
            self.last_command[index] = -np.inf
            return

        self.commands[index, 0] = np.clip(
            steering, -0.35, 0.35
        )

        self.commands[index, 1] = np.clip(
            speed, 0.0, self.v68_max_speed
        )

        self.last_command[index] = time.monotonic()

    # SIMULATE ALL FOUR VEHICLES TOGETHER

    def physics_callback(self):

        if self.race_halted:
            return

        now = time.monotonic()

        fresh = (
            now - self.last_command
            <= self.command_timeout
        )

        if not self.race_started:

            if not np.all(fresh):
                return

            self.race_started = True

            self.get_logger().info(
                "ALL FOUR CONTROLLERS READY"
            )

        actions = self.commands.copy()

        # Independent bridge gate: no opponent can accelerate before release.
        if not self.v68_released:
            actions[1:, 1] = np.minimum(actions[1:, 1], 0.6)
        elif np.all(fresh):
            progress = self.v68_start_offset + self.v68_travel
            xy = np.column_stack((self.obs["poses_x"], self.obs["poses_y"]))
            records = self.v684_convoy.limit(
                actions, progress, xy, np.asarray(self.obs["poses_theta"], dtype=float),
                np.asarray(self.obs["linear_vels_x"], dtype=float),
                self.v682_dt, self.v68_max_speed)
            if records:
                status = " | ".join(f"R{i}->R{lead}: gap={g:.2f} ego={eg:.2f} raw={raw:.2f} applied={out:.2f}" for i,lead,g,eg,raw,out in records)
                self.get_logger().info("V684_CONVOY | " + status, throttle_duration_sec=1.0)

        # Stop all robots if any controller loses connection.

        if not np.all(fresh):
            actions[:, 1] = 0.0
            if self.v684_convoy.previous is not None:
                self.v684_convoy.previous[:] = 0.0

        # After every car finishes ten laps, command zero speed together.
        if self.v70.all_finish_time is not None:
            actions[:,1] = 0.0
        self.v70_last_actions = actions.copy()
        self.obs, _, self.done, _ = self.env.step(actions)

        xy = np.column_stack((self.obs["poses_x"], self.obs["poses_y"]))
        delta = np.linalg.norm(xy-self.v68_last_xy, axis=1)
        self.v68_last_xy = xy
        # Physics-step odometry length, not straight-line distance from start.
        if np.all(np.isfinite(delta)) and np.all(delta <= 0.30):
            self.v68_travel += delta

        collisions = np.asarray(
            self.obs["collisions"],
            dtype=bool
        )

        self.collision_latch |= collisions

        if np.any(collisions) or self.done:
            self.v70.elapsed += self.v682_dt
            self.v70_halt(False, f"Collision: {collisions.tolist()} | Gym done: {self.done}")
            return
        try:
            was_finishing = self.v70.all_finish_time is not None
            speeds = np.asarray(self.obs["linear_vels_x"],dtype=float)
            for name,lap,duration,total,best in self.v70.update(xy,speeds,self.v682_dt):
                self.get_logger().info(f"V70 LAP | {name} | {lap}/10 | Lap: {duration:.3f} s | Fastest: {best:.3f} s | Total elapsed: {total:.3f} s")
            if self.v70.all_finish_time is not None:
                if not was_finishing:
                    self.get_logger().info(f"V70 ALL 10 LAPS | {self.v70.all_finish_time:.3f} s | braking all four cars")
                lateral = np.asarray(self.obs["linear_vels_y"],dtype=float)
                still = np.all(np.hypot(speeds,lateral)<=0.03)
                self.v70_still_steps = self.v70_still_steps+1 if still else 0
                if self.v70_still_steps >= 20:
                    self.v70_halt(True,"All four completed ten laps and stopped")
                elif self.v70.elapsed-self.v70.all_finish_time>15.0:
                    self.v70_halt(False,"Final braking timeout")
            else:
                self.v682_update(xy,fresh)
        except Exception as exc:
            self.v70_halt(False,f"Benchmark error: {exc}")

    def v70_halt(self,success,reason):
        self.race_halted = True
        self.commands[:,1] = 0.0
        self.v70_last_actions[:,1] = 0.0
        self.v70.collisions = self.collision_latch.tolist()
        self.v70.halt(success,reason)
        self.get_logger().info(f"V70 {'RACE COMPLETE' if success else 'RACE ABORTED'} | {reason}")
        for i,name in enumerate(self.names):
            m=self.v70.metrics(i)
            self.get_logger().info(f"V70 RESULT | {name} | Laps: {m['laps_completed']}/10 | Fastest: {m['fastest_lap_s']:.3f} s | Total 10: {m['total_10_laps_time_s']:.3f} s")
        self.publish_status()

    def v682_update(self, xy, fresh):
        self.v682_sim_steps += 1
        t = self.v682_sim_steps * self.v682_dt
        if not np.all(fresh):
            # Do not confirm a new pass when any controller is disconnected.
            self.v682.since = [None, None]
        else:
            progress = self.v68_start_offset + self.v68_travel
            for event in self.v682.observe(t, xy, self.obs["poses_theta"], progress):
                self.get_logger().info("V682_COOLDOWN | " + event)
        if self.v682_pending is not None:
            if not self.v682_pending.done():
                self.get_logger().warning("V682_COOLDOWN | Waiting for parameter acknowledgement", throttle_duration_sec=2.0)
                return
            try:
                response = self.v682_pending.result()
                ok = len(response.results) == 1 and response.results[0].successful
            except Exception as exc:
                self.get_logger().warning(f"V682_COOLDOWN | service error: {exc}")
                ok = False
            self.v682_pending = None
            if ok:
                event = self.v682.acknowledge(self.v682_requested, t)
                self.get_logger().info("V682_COOLDOWN | " + event)
            else:
                self.get_logger().warning("V682_COOLDOWN | parameter rejected; retrying", throttle_duration_sec=2.0)
        desired = self.v682.desired(t)
        if desired is None or t < self.v682_retry_at:
            return
        if not self.v682_client.service_is_ready():
            self.get_logger().warning("V682_COOLDOWN | Ego parameter service unavailable", throttle_duration_sec=2.0)
            return
        req = SetParameters.Request()
        req.parameters = [Parameter(name="overtaking_enabled", value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=desired))]
        self.v682_requested = desired
        self.v682_pending = self.v682_client.call_async(req)
        self.v682_retry_at = t + 0.25

    def v68_release_callback(self):
        if self.race_halted or not self.race_started:
            return
        # Starting formation distances approximate track progress. They are not
        # exact centerline projection; overtaking/lateral travel may bias them.
        progress = self.v68_start_offset + self.v68_travel
        gap = float(progress[0]-np.max(progress[1:]))
        if not self.v68_released:
            if self.v68_travel[0] < 20.0 or gap < 5.0:
                self.get_logger().info(f"V68_PHASE | WAIT | Ego distance: {self.v68_travel[0]:.2f} | Estimated lead: {gap:.2f}", throttle_duration_sec=2.0)
                return
            self.v68_released = True
            self.get_logger().info(f"V68_PHASE | RELEASE | Ego distance: {self.v68_travel[0]:.2f} | Estimated lead: {gap:.2f} | Cap: {self.v68_max_speed:.2f}")
        for i, client in enumerate(self.v68_release_clients):
            if self.v68_ack[i]:
                continue
            pending = self.v68_pending[i]
            if pending is not None:
                if not pending.done():
                    continue
                self.v68_pending[i] = None
                try:
                    response = pending.result()
                    self.v68_ack[i] = bool(response.results) and all(r.successful for r in response.results)
                except Exception:
                    self.v68_ack[i] = False
                if self.v68_ack[i]:
                    self.get_logger().info(f"V68_PHASE | robot{i+1} cap acknowledged: {self.v68_max_speed:.2f}")
                    continue
            if client.service_is_ready():
                req = SetParameters.Request()
                req.parameters = [Parameter(name="role_speed_limit", value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.v68_max_speed))]
                self.v68_pending[i] = client.call_async(req)

    # PUBLISH SENSOR DATA AND TRANSFORMS

    def publish_callback(self):

        stamp = self.get_clock().now().to_msg()

        transforms = []

        for i, name in enumerate(self.names):

            x = float(self.obs["poses_x"][i])
            y = float(self.obs["poses_y"][i])
            yaw = float(self.obs["poses_theta"][i])

            vx = float(self.obs["linear_vels_x"][i])
            vy = float(self.obs["linear_vels_y"][i])
            wz = float(self.obs["ang_vels_z"][i])

            # ODOMETRY

            odom = Odometry()

            odom.header.stamp = stamp
            odom.header.frame_id = "map"

            odom.child_frame_id = (
                f"{name}/base_link"
            )

            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y

            odom.pose.pose.orientation.z = (
                math.sin(yaw / 2.0)
            )

            odom.pose.pose.orientation.w = (
                math.cos(yaw / 2.0)
            )

            odom.twist.twist.linear.x = vx
            odom.twist.twist.linear.y = vy
            odom.twist.twist.angular.z = wz

            self.odom_publishers[i].publish(odom)

            # MAP -> BASE LINK

            base_tf = TransformStamped()

            base_tf.header.stamp = stamp
            base_tf.header.frame_id = "map"
            base_tf.child_frame_id = (
                f"{name}/base_link"
            )

            base_tf.transform.translation.x = x
            base_tf.transform.translation.y = y

            base_tf.transform.rotation.z = (
                math.sin(yaw / 2.0)
            )

            base_tf.transform.rotation.w = (
                math.cos(yaw / 2.0)
            )

            transforms.append(base_tf)

            # BASE LINK -> LASER

            laser_tf = TransformStamped()

            laser_tf.header.stamp = stamp
            laser_tf.header.frame_id = (
                f"{name}/base_link"
            )

            laser_tf.child_frame_id = (
                f"{name}/laser"
            )

            laser_tf.transform.rotation.w = 1.0

            transforms.append(laser_tf)

            # FRONT WHEEL STEERING TRANSFORMS

            steering = float(self.v70_last_actions[i, 0])

            for side in ["left", "right"]:

                wheel_tf = TransformStamped()

                wheel_tf.header.stamp = stamp

                wheel_tf.header.frame_id = (
                    f"{name}/front_{side}_hinge"
                )

                wheel_tf.child_frame_id = (
                    f"{name}/front_{side}_wheel"
                )

                wheel_tf.transform.rotation.z = (
                    math.sin(steering / 2.0)
                )

                wheel_tf.transform.rotation.w = (
                    math.cos(steering / 2.0)
                )

                transforms.append(wheel_tf)

            # INDIVIDUAL LIDAR SCAN

            scan = LaserScan()

            scan.header.stamp = stamp
            scan.header.frame_id = f"{name}/laser"

            scan.angle_min = -2.35
            scan.angle_max = 2.35
            scan.angle_increment = 4.7 / 1080.0

            scan.range_min = 0.0
            scan.range_max = 30.0

            scan.ranges = np.asarray(
                self.obs["scans"][i],
                dtype=np.float32
            ).tolist()

            self.scan_publishers[i].publish(scan)

        self.tf_broadcaster.sendTransform(transforms)

    # COLLISION AND LAP MONITORING

    def publish_status(self):

        for i in range(self.num_agents):

            collision = Bool()

            collision.data = bool(
                self.collision_latch[i]
            )

            self.collision_publishers[i].publish(
                collision
            )

            lap = Int32()

            metric = self.v70.metrics(i)
            lap.data = metric["laps_completed"]

            self.lap_publishers[i].publish(lap)

            lap_time = Float64()

            lap_time.data = metric["current_lap_duration_s"]

            self.lap_time_publishers[i].publish(
                lap_time
            )

            pubs = self.v70_metric_pubs[i]
            for topic,key in (("last_lap_duration","last_lap_duration_s"),("fastest_lap","fastest_lap_s"),("total_10_laps_time","total_10_laps_time_s")):
                pubs[topic].publish(Float64(data=float(metric[key])))
            pubs["finished"].publish(Bool(data=metric["finished"]))
            drive = AckermannDriveStamped()
            drive.header.stamp = self.get_clock().now().to_msg()
            drive.drive.steering_angle = float(self.v70_last_actions[i,0])
            drive.drive.speed = float(self.v70_last_actions[i,1])
            pubs["applied_drive"].publish(drive)
        self.v70_completed_pub.publish(Bool(data=self.v70.status=="COMPLETED"))
        self.v70_elapsed_pub.publish(Float64(data=float(self.v70.elapsed)))
        self.v70_total_pub.publish(Float64(data=float(self.v70.all_finish_time if self.v70.all_finish_time is not None else -1.0)))
        summary = self.v70.summary()
        summary["collisions"] = self.collision_latch.tolist()
        self.v70_summary_pub.publish(String(data=json.dumps(summary,allow_nan=False)))
        if int(self.v70.elapsed) != self.v70_saved_second:
            self.v70_saved_second=int(self.v70.elapsed)
            self.v70.save()
        halted = Bool()
        halted.data = self.race_halted

        self.halted_pub.publish(halted)
        distance = Float64(); distance.data = float(self.v68_travel[0])
        self.v68_distance_pub.publish(distance)
        release = Bool(); release.data = self.v68_released and all(self.v68_ack)
        self.v68_release_pub.publish(release)


def main():

    rclpy.init()

    node = None

    try:

        node = MultiAgentBridge()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:
            if node.v70.status not in ("COMPLETED","ABORTED"):
                node.v70.halt(False,"Bridge stopped before race completion")
            node.env.close()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

