# Four-vehicle race

Complete [installation](00-installation.md). Stop any previous single-agent or race nodes. Allow at least 20 GiB of free disk space if recording video and packaging the bag (the verified experiment bag used 8.7 GiB). Launch in the order below, in separate terminals. Wait for the bridge/map and recorder before starting controllers.

## Terminal 1 — bridge and reset

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
export F1TENTH_TARGET_LAPS=10
export V68_MAX_SPEED=15.0
export V70_RUN_DIR="$PWD/multi_agent/final_runs/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$V70_RUN_DIR"
echo "$V70_RUN_DIR" > multi_agent/final_runs/current_run.txt
python3 -u multi_agent/multi_agent_bridge.py 2>&1 | tee "$V70_RUN_DIR/bridge.log"
```

## Terminal 2 — RViz

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
ros2 launch "$PWD/multi_agent/multi_agent_visualization.launch.py"
```

## Terminal 3 — recorder (before controllers)

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
RUN="$(cat multi_agent/final_runs/current_run.txt)"
ros2 bag record -a -o "$RUN/f1tenth_run_01"
```

## Terminal 4 — dashboard

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
RUN="$(cat multi_agent/final_runs/current_run.txt)"
python3 -u multi_agent/v70_race_dashboard.py --run-dir "$RUN"
```

## Terminal 5 — four controllers

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
source ~/autodrive_ws/install/setup.bash
export V68_MAX_SPEED=15.0
export EXE="$HOME/autodrive_ws/install/gap_follow_gym/lib/gap_follow_gym/gap_follow_node"
test -x "$EXE" && grep -aFq 'V687_SPEED |' "$EXE" && \
  ! grep -aEq 'V691_SPEED|V692_PROFILE|V692_LINE' "$EXE" && \
  python3 -u multi_agent/run_role_controllers.py
```

Once all four cars finish ten laps, the bridge brakes all vehicles and reports COMPLETED after the stop check. Stop the recorder with Ctrl+C, then inspect the saved results. Stop the other nodes before replay. Restarting the bridge resets the original formation; use a new run directory for every trial.
