# F1TENTH Autonomous Racing — São Paulo Obstacle Map

**Final configuration:** V6.8.7 reactive controller + V7.0 race management and terminal dashboard.

This simulation project uses ROS 2 Humble, F1TENTH Gym, and RViz to investigate LiDAR-based autonomous driving, static obstacle avoidance, and four-vehicle racing. The final experiment completed 10 laps per vehicle without a reported collision. The 15 m/s setting is a command ceiling, not a measured peak speed.

> The final experiment was completed on Ubuntu 22.04.5 LTS / ROS 2 Humble / Python 3.10.12. The source, recorded results and environment snapshot are included. External video and bag links must be added before submission. A clean installation on another computer has not been tested.

## Demonstration and recorded data

- Full demonstration video: **[link to be added]**
- ROS 2 bag (8.1 GiB, SQLite3): **[link to be added]**
- Experimental results: [`Results/lap_results.csv`](Results/lap_results.csv) and [`Results/race_summary.json`](Results/race_summary.json).

## System architecture

```mermaid
flowchart LR
    G[F1TENTH Gym physics] --> B[Multi-agent ROS bridge]
    B --> S[LiDAR and odometry]
    M[Occupancy grid map] --> C[Four reactive C++ controllers]
    S --> C
    C --> A[Ackermann commands]
    A --> B
    B --> G
    B --> T[Lap benchmark and terminal tracker]
    B --> R[ROS bag recording and RViz]
```

### Part 1 — Single vehicle

The saved single-vehicle baseline is `gap_early_v2_5ms_stable.cpp`. It uses Follow-the-Gap with a frontal field of view, a safety bubble around the closest obstacle, gap retention, wall-centering correction, steering smoothing, and LiDAR/occupancy-grid footprint checks. The final archive also contains the single-agent Gym bridge, map configuration, and the ROS package build files. See [single-vehicle tutorial](docs/01-single-vehicle.md) for the proposed baseline reproduction; it has not been rerun in the final experiment.

### Part 2 — Multi-agent racing

The final controller is `autodrive_ws/src/gap_follow_gym/src/gap_follow_node.cpp`. It extends the reactive baseline with local obstacle-aware steering selection, dynamic LiDAR-cluster tracking, and adaptive speed release. It does not use the experimental V6.9.1 predictive speed profile or V6.9.2 racing-line steering.

The V6.8.7 speed envelope limits commands using effective curvature and available braking distance:

- Effective curvature combines steering-based curvature and measured yaw-rate curvature when valid.
- Lateral speed limit: `sqrt(a_lat / kappa)`.
- Stopping distance: `v * reaction_time + v^2 / (2 * braking_deceleration) + reserve`.
- Acceleration above the baseline requires fresh sensor data, a checked padded footprint corridor, and a static-map association heuristic. Unknown nearby returns can prevent a speed boost.

Only Ego has active overtaking enabled. The three opponents initially have a 0.6 m/s cap. The bridge releases their caps when Ego has traveled at least 20 m and its estimated lead is at least 5 m. After confirmed passes of Red and Blue, Ego overtaking is disabled for 12 simulation seconds after the parameter change is acknowledged, then re-enabled. A longitudinal convoy governor reduces opponent commands to support following; estimated progress is not a formal guarantee against overtaking.

| Configuration | Value |
|---|---:|
| Agents | 4 |
| LiDAR beams | 1080 |
| LiDAR angular field | 4.7 rad |
| Map resolution | 0.04877 m/pixel |
| Static obstacles | 5 |
| Physics timestep | 0.01 s |
| Sensor publish timer | 0.004 s (nominal) |
| Command speed ceiling | 15 m/s |
| Laps per vehicle | 10 |

The benchmark projects each vehicle's position onto a closed centerline and accumulates signed arclength. Each lap is a complete loop from that vehicle's own spawn location. The centerline is used for timing, not for steering. When the fourth vehicle completes its tenth lap, the bridge commands zero speed to all vehicles; completion is reported after all four speed magnitudes remain at or below 0.03 m/s for 20 physics steps. A collision or benchmark failure aborts the run.

## Final experimental results

Times are simulation seconds. Each vehicle has its own starting position. The table describes one recorded experiment, not a statistical reliability guarantee.

| Finish order | Vehicle | Laps | Fastest lap (s) | Average lap (s) | Total 10 laps (s) | Peak longitudinal speed (m/s) | Collisions |
|---:|---|---:|---:|---:|---:|---:|---:|
| 1 | Ego (green) | 10 | 128.497 | 141.038 | 1410.384 | 8.946 | 0 |
| 2 | Orange | 10 | 131.217 | 141.994 | 1419.945 | 9.048 | 0 |
| 3 | Blue | 10 | 129.988 | 143.291 | 1432.914 | 9.057 | 0 |
| 4 | Red | 10 | 130.367 | 143.926 | 1439.257 | 9.142 | 0 |

- **Total laps:** 40/40
- **Collisions:** 0
- **All vehicles completed:** 1439.257 simulation seconds
- **All vehicles stopped:** 1439.910 simulation seconds
- **Final braking interval:** 0.653 simulation seconds
- **Reference track length:** 342.687 m

![Lap times](Results/lap_times.png)

![Finish times](Results/finish_times.png)

## Part 3 — ROS bag recording and replay

The recorded bag contains 5,091,244 messages over 1391.759 recording seconds. Its metadata reports LiDAR, odometry, drive commands, applied commands, map, transforms, per-vehicle lap metrics and race summary. Recording time and simulation time are distinct. Replay should be verified with the original publishers stopped.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
ros2 bag record -a -o f1tenth_run_01
# Stop recording with Ctrl+C after the race is complete.
ros2 bag info f1tenth_run_01
# With the simulator and controllers stopped:
ros2 bag play f1tenth_run_01
```

## Reproduction notes

The supplied bridge and launcher expect `~/F1Tenth-Repository`; the original controller package is in `~/autodrive_ws/src/gap_follow_gym`. The final launch expects `multi_agent/multi_agent.rviz`. Preserve the exact controller and Gym source patches, use a compatible upstream Gym checkout and confirm dependency versions before building. The single-agent `sim.yaml` contains an absolute machine-specific map path and must be adjusted to the evaluator's home directory. See [installation](docs/00-installation.md), [single vehicle](docs/01-single-vehicle.md), [multi-agent racing](docs/02-multi-agent.md), and [recording and replay](docs/03-rosbag.md).

## Attribution and limitations

The F1TENTH Gym and original ROS bridge contain upstream MIT license notices; retain these notices and document the exact upstream repository and revision in the final submission. The controller is designed and tested for simulation, not deployment on a physical vehicle. Map association, gap selection and convoy progress are heuristic. The recorded experiment establishes collision-free completion for that run only.

### Upstream revisions

- F1TENTH Gym: https://github.com/f1tenth/f1tenth_gym — `4fdb9c7e6fb7c701290f4dc18377d07c1681724f`.
- ROS repository: https://github.com/widegonz/F1Tenth-Repository — `7e79e592232571e2a340287e7e2a8f22a0812927`.
- Environment: [`environment/environment.txt`](environment/environment.txt) and [`environment/python_packages.txt`](environment/python_packages.txt). The package list is an observation, not a portable pip requirements file.

## Previous Midterm Project

[Part 1 — Original Midterm Documentation](README_midterm.md)
