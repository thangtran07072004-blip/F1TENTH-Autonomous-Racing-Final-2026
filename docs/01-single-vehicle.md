# Part 1 — Single autonomous vehicle

The preserved early V2 controller is the stable single-vehicle baseline. It uses Follow-the-Gap, wall-centering, steering smoothing and map/LiDAR footprint guards. It is separate from the final V6.8.7 controller. The commands below are a proposed reproduction with the saved baseline; the final 40-lap experiment validates Part 2, not a fresh Part 1 run.

Complete installation first. Stop all multi-agent nodes. Set the single-agent sim.yaml `num_agent: 1`, verify the map_path and starting pose, and rebuild f1tenth_gym_ros if changing its installed config. The supplied config points to the obstacle map; choose SaoPaulo_map for a no-obstacle baseline. Keep the original source intact by compiling the early controller in a separate workspace.

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
mkdir -p ~/f1tenth_single_ws/src
cp -a ~/autodrive_ws/src/gap_follow_gym ~/f1tenth_single_ws/src/
cp ~/autodrive_ws/controller_backups/gap_early_v2_5ms_stable.cpp \
  ~/f1tenth_single_ws/src/gap_follow_gym/src/gap_follow_node.cpp
cd ~/f1tenth_single_ws
colcon build --packages-select gap_follow_gym --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

In another terminal, after the map and scan are available:

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
source ~/f1tenth_single_ws/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
ros2 run gap_follow_gym gap_follow_node --ros-args -p straight_speed:=5.0
```

The 5 m/s command ceiling is a proposed baseline setting; the exact original single-vehicle launch parameters were not included in the final archive. Observe steering, wall clearance and obstacle avoidance in RViz. Stop the single-agent experiment before Part 2.
