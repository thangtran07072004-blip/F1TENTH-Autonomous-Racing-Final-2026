# F1TENTH Autonomous Multi-Agent Racing — Final Project

**Final implementation:** V6.8.7 reactive C++ controller + V7.0 multi-agent race management and terminal dashboard.

This project uses ROS 2 Humble, F1TENTH Gym and RViz to study LiDAR-based autonomous driving, static-obstacle avoidance and four-vehicle racing on the São Paulo circuit. In the recorded final experiment, all four vehicles completed 10 laps with no reported collisions. The 15 m/s value is the configured command ceiling, not the measured peak speed.

> Experiment environment: Ubuntu 22.04.5 LTS, ROS 2 Humble and Python 3.10.12. A clean installation on a separate computer has not yet been independently verified.

## Submission checklist

| Required deliverable | Location |
|---|---|
| Repository | [Final project repository](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026) (public) |
| Video | [MP4 download](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/f1tenth.sao.paulo.final.project.mp4) |
| Source code | [C++ controller](autodrive_ws/src/gap_follow_gym/) and [Python multi-agent system](F1Tenth-Repository/multi_agent/) |
| Explanation of updates | [Technical explanations](docs/03-project-updates.md) |
| ROS bag files | [Release assets](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/tag/f1tenth_finalproject) and [reconstruction / replay guide](docs/02-rosbag.md) |

## Demonstration and recorded data

- Latest demonstration video: [Download MP4 directly from GitHub Releases](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/f1tenth.sao.paulo.final.project.mp4) (489.66 MB) | [Release page](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/tag/f1tenth_finalproject) | [Google Drive mirror](https://drive.google.com/file/d/1ewsK5mgdpsKPXW2aQ88I_8_oorF8TLN2/view?usp=sharing). This is the subsequent demonstration recording supplied by the project author; the verified ROS bag and numerical results below refer to `run_video_20261207_005923`.
- ROS 2 bag (8.7 GiB, SQLite3): [Download all five archive parts and checksums from GitHub Releases](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/tag/f1tenth_finalproject) | [Download, verify, reconstruct and replay instructions](docs/02-rosbag.md) | [Google Drive mirror](https://drive.google.com/drive/folders/1VlCc5xrVU04Nt7c2qIeTD5u3aQDuhVqZ?usp=sharing).
- Experimental results: **Results/lap_results.csv**, **Results/race_summary.json**
- Performance charts: **Results/lap_times.svg**, **Results/finish_times.svg**

## Repository contents

| Path | Purpose |
|---|---|
| **F1Tenth-Repository/multi_agent/** | Multi-agent bridge, role controller launcher, lap benchmark, terminal dashboard and RViz configuration |
| **F1Tenth-Repository/src/f1tenth_gym_ros/** | ROS 2 support package, vehicle model, maps and visualization resources |
| **autodrive_ws/src/gap_follow_gym/** | Final V6.8.7 reactive C++ controller |
| **f1tenth_gym/** | Patched F1TENTH Gym dynamics source used by the final simulation |
| **Results/** | Final race summary, lap results and charts |
| **docs/** | Installation, race operation, project update explanations, ROS bag download and replay instructions |
| **environment/** | Experiment environment snapshot |

## Explanation of project updates

See [Final project updates and technical explanations](docs/03-project-updates.md) for the motivation, implementation, source-code references, equations and experimental evidence for the V6.8.7 and V7.0 improvements.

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

## Final controller and race management

The final controller is **autodrive_ws/src/gap_follow_gym/src/gap_follow_node.cpp**. It uses LiDAR-based Follow-the-Gap steering with obstacle-aware target selection, dynamic LiDAR-cluster tracking, wall/footprint safety checks and adaptive speed control.

The V6.8.7 speed envelope accounts for effective curvature and available braking distance:

- Effective curvature combines steering-based curvature and measured yaw-rate curvature when valid.
- Lateral speed limit: `sqrt(a_lat / kappa)`.
- Stopping distance: `v * reaction_time + v^2 / (2 * braking_deceleration) + reserve`.
- Speed increases require fresh sensor data, a checked padded footprint corridor and a static-map association check.

Only Ego has active overtaking enabled. The three opponents have active overtaking disabled; physical passing is not formally prevented. Their initial speed caps are released after Ego has travelled at least 20 m and its estimated lead is at least 5 m. After Ego has passed both Red and Blue, overtaking is paused for 12 simulation seconds after the parameter change is acknowledged, then re-enabled. A longitudinal convoy governor encourages the three opponents to follow one another; this is a heuristic rather than a formal no-overtaking guarantee.

| Configuration | Value |
|---|---:|
| Vehicles | 4 |
| LiDAR beams | 1080 |
| LiDAR angular field | 4.7 rad |
| Map resolution | 0.04877 m/pixel |
| Static obstacles | 5 |
| Physics timestep | 0.01 s |
| Nominal sensor publish timer | 0.004 s |
| Command speed ceiling | 15 m/s |
| Laps per vehicle | 10 |

The benchmark projects each vehicle's position onto a closed centerline and accumulates signed arclength. The centerline is used for lap timing, not steering. When the fourth vehicle completes its tenth lap, the bridge commands zero speed to all vehicles. Completion is reported after all four speed magnitudes remain at or below 0.03 m/s for 20 physics steps. A collision or benchmark failure aborts the run.

## Final experimental results

Recorded run: `run_video_20261207_005923` (local machine run identifier). All four controller nodes logged `V687_SPEED` in `/rosout` (11,376 messages total); no `V691_SPEED`, `V692_PROFILE` or `V692_LINE` markers were found. The CSV and JSON in this repository were reconstructed from the supplied full race-summary output; the original files and bag archive are linked above.

Times are simulation seconds. Each vehicle has its own starting position. These results describe one recorded experiment, not a statistical reliability guarantee.

| Finish order | Vehicle | Laps | Fastest lap (s) | Average lap (s) | Total 10 laps (s) | Peak longitudinal speed (m/s) | Collisions |
|---:|---|---:|---:|---:|---:|---:|---:|
| 1 | Ego (green) | 10 | 128.372 | 136.469 | 1364.693 | 8.659 | 0 |
| 2 | Orange | 10 | 131.632 | 139.723 | 1397.226 | 8.593 | 0 |
| 3 | Blue | 10 | 127.973 | 141.514 | 1415.143 | 8.809 | 0 |
| 4 | Red | 10 | 129.460 | 142.137 | 1421.366 | 8.231 | 0 |

- **Total laps:** 40/40
- **Reported collisions:** 0
- **All vehicles completed:** 1421.366 simulation seconds
- **All vehicles stopped:** 1422.320 simulation seconds
- **Final braking interval:** 0.954 simulation seconds
- **Reference track length:** 342.687 m

![Lap times](Results/lap_times.svg)

![Finish times](Results/finish_times.svg)

## ROS bag recording and replay

The recorded bag contains 5,622,699 messages over 1492.851 seconds of recording. Its metadata reports LiDAR, odometry, drive commands, applied commands, map, transforms, per-vehicle lap metrics and race summary. Recording time and simulation time are different. The complete ROS bag archive is distributed in five parts with SHA256 checksums via [GitHub Releases](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/tag/f1tenth_finalproject). Follow the [download and reconstruction guide](docs/02-rosbag.md) before replay. All release assets were confirmed uploaded; a full remote download and offline replay have not been independently tested.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
ros2 bag record -a -o f1tenth_run_01
# Stop recording with Ctrl+C after the race is complete.
ros2 bag info f1tenth_run_01
# Stop the simulator and controllers before replay.
ros2 bag play f1tenth_run_01
```

## Reproduction

Follow the instructions in this order:

1. **Installation and environment:** [docs/00-installation.md](docs/00-installation.md)
2. **Four-vehicle race:** [docs/01-multi-agent.md](docs/01-multi-agent.md)
3. **ROS bag recording and replay:** [docs/02-rosbag.md](docs/02-rosbag.md)

Use ROS domain 50 and localhost-only communication for the São Paulo Gym simulation. Preserve the supplied controller and Gym source patches, and verify dependency compatibility before building on another computer.

## Attribution and limitations

The F1TENTH Gym and ROS bridge contain upstream MIT license notices; retain these notices and document the upstream repositories and revisions in the submitted report. This controller is designed and tested in simulation, not for deployment on a physical vehicle. Map association, gap selection and convoy progress use heuristics. The recorded experiment demonstrates collision-free completion for this run only. Public access to the supplied Drive links, the contents of the latest demonstration video, and full bag replay have not been independently verified.

### Upstream revisions

- F1TENTH Gym: https://github.com/f1tenth/f1tenth_gym — `4fdb9c7e6fb7c701290f4dc18377d07c1681724f`.
- ROS repository: https://github.com/widegonz/F1Tenth-Repository — `7e79e592232571e2a340287e7e2a8f22a0812927`.
- Environment snapshot: **environment/environment.txt** and **environment/python_packages.txt**. The package list is an observation, not a portable pip requirements file.
