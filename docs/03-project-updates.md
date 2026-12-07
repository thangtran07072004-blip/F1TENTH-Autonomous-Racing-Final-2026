# Explanation of final project updates

Final software: **V6.8.7 reactive controller + V7.0 race management**.

This document explains the implemented improvements by subsystem, why they are useful, where they are implemented, and how the final experiment evaluates them. It describes the final source, not an independently verified chronological diff against the midterm submission.

## 1. LiDAR-based steering and obstacle avoidance

**Problem:** A gap-only controller can select an apparently open direction that is too close to a wall or obstacle for the full vehicle footprint. It can also switch steering targets repeatedly.

**Implementation:** The C++ controller processes the frontal LiDAR sector, masks the nearest obstacle region, selects a traversable gap, retains a suitable previous gap, and applies wall-heading and trajectory checks. The collision guards examine the vehicle footprint along a predicted constant-curvature arc using LiDAR and the occupancy grid. The occupancy grid is a safety reference, not a precomputed racing line.

**Source:** [gap_follow_node.cpp](../autodrive_ws/src/gap_follow_gym/src/gap_follow_node.cpp), including the map collision and safe-distance routines.

## 2. V6.8.7 adaptive high-speed control

**Problem:** A fixed low speed wastes clear straights; an unconditional high speed can exceed available stopping distance and cornering capability.

**Implementation:** The final speed envelope retains the lower-speed controller and conditionally allows higher commands. It estimates effective curvature as the maximum of steering curvature, valid measured yaw-rate curvature and a small positive floor. The lateral-speed limit is:

`v_curve = sqrt(a_lat / kappa_eff)`

where `v_curve` is speed (m/s), `a_lat` is the nominal lateral acceleration limit (m/s²), and `kappa_eff` is effective curvature (1/m). The role launcher sets the nominal lateral limit to 7.5 m/s².

The braking envelope uses:

`d_stop = v * t_react + v² / (2 * a_brake) + reserve`

where `v` is speed (m/s), `t_react` is reaction time (s), `a_brake` is positive braking deceleration (m/s²), and `reserve` is a distance margin (m). The high-speed guard uses a curvature-dependent nominal braking value of 3–5 m/s² under the supplied parameters, with a reaction-time floor of 0.30 s. The bridge checks the installed Gym straight-line braking model before racing.

The command is limited by role speed, curve speed and the observed braking envelope. High-speed release requires fresh scan/odometry data, a padded footprint check, and association of nearby returns with occupied map cells. Tight turns can use a shorter visible preview without waiving the stopping-distance constraint. V6.8.7 also includes a side-clear exit gate requiring at least 3 m of checked corridor and clearance, subject to the remaining risk gates. Nominal acceleration targets are 9.0 m/s² on open straights and 8.5 m/s² otherwise, further limited by the model-based grip and power budgets.

**Source:** [V6.8.7 speed envelope](../autodrive_ws/src/gap_follow_gym/src/gap_follow_node.cpp#L2941-L3103), [role parameters](../F1Tenth-Repository/multi_agent/run_role_controllers.py).

**Interpretation:** 15 m/s is a command ceiling, not a measured speed or a guaranteed safe speed. Map association and the simulated braking envelope are heuristic, not a real-vehicle safety certification.

## 3. Multi-agent racing and role management

**Problem:** Four independent vehicles require distinct sensor/command streams, reset positions, and coordinated interaction.

**Implementation:** The bridge creates four vehicles in a reproducible starting formation. The launcher runs separate instances of the same C++ controller, remapping scan, drive and odometry topics for the three opponents. Only Ego has active overtaking enabled initially. Opponents start with a 0.6 m/s cap; the bridge releases their caps after the Ego progress/lead conditions are satisfied. An overtaking cooldown pauses Ego's active overtaking for 12 simulation seconds after the specified Red/Blue pass condition and parameter acknowledgment. A convoy governor limits opponent commands based on relative progress, separation and speed.

Active overtaking being disabled does not formally prevent physical passing. Static-obstacle avoidance remains active.

**Sources:** [role launcher](../F1Tenth-Repository/multi_agent/run_role_controllers.py), [multi-agent bridge](../F1Tenth-Repository/multi_agent/multi_agent_bridge.py), [starting formation](../F1Tenth-Repository/multi_agent/starting_formation.json).

## 4. V7.0 lap benchmark and automatic race termination

**Problem:** Each vehicle begins at a different position; a common finish-zone counter alone does not measure ten full laps from each vehicle's own spawn.

**Implementation:** The benchmark projects positions onto a closed reference centerline and accumulates signed, locally continuous arclength. Each full reference-loop distance counts as one lap. Crossing times are interpolated within the simulation step. Invalid pose jumps and ambiguous projections trigger errors. The centerline is used for evaluation only, not controller steering.

Each car is evaluated for ten laps. Once all four reach ten laps, the bridge commands zero speed to every vehicle and confirms a sustained stop (speed magnitude at most 0.03 m/s for 20 physics steps). A collision, benchmark error, or final braking timeout aborts the run. The benchmark saves per-lap CSV data and an atomic JSON summary.

**Sources:** [lap benchmark](../F1Tenth-Repository/multi_agent/v70_benchmark.py), [reference centerline](../F1Tenth-Repository/multi_agent/v70_centerline.csv), [bridge race lifecycle](../F1Tenth-Repository/multi_agent/multi_agent_bridge.py#L453-L553).

## 5. Visualization, recording and reproducibility

The terminal dashboard displays live lap durations, fastest laps, completion progress, speed and collision status from ROS topics. RViz displays the map and vehicles. ROS bag records sensor inputs, commands, odometry, transforms and race metrics for offline inspection.

**Sources:** [dashboard](../F1Tenth-Repository/multi_agent/v70_race_dashboard.py), [RViz launch](../F1Tenth-Repository/multi_agent/multi_agent_visualization.launch.py), [installation](00-installation.md), [race operation](01-multi-agent.md), [recording and replay](02-rosbag.md).

## 6. Evidence from the verified experiment

| Metric | Recorded value |
|---|---:|
| Completed laps | 40/40 |
| Reported collisions | 0 |
| All vehicles finished | 1421.366 simulation seconds |
| All vehicles stopped | 1422.320 simulation seconds |
| Highest measured longitudinal speed during evaluated laps | 8.809 m/s (Blue) |
| ROS bag messages | 5,622,699 |
| ROS bag recording duration | 1492.851 s |
| V6.8.7 diagnostic messages in bag | 11,376 |

The verified experiment is `run_video_20261207_005923`. Its results are available in [CSV](../Results/lap_results.csv) and [JSON](../Results/race_summary.json), with [lap-time](../Results/lap_times.svg) and [finish-time](../Results/finish_times.svg) charts. The latest demonstration MP4 in the [GitHub Release](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/tag/f1tenth_finalproject) is a subsequent recording, not independently verified as the same run. The original experiment bag is linked in the [README](../README.md).

The results support successful completion of this recorded experiment. They do not establish a statistically measured improvement over the midterm or guarantee collision-free operation in other environments. Clean installation and full offline replay have not been independently verified.
