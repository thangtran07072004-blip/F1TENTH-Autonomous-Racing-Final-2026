# ROS bag recording and replay

Use Terminal 3 in the multi-agent tutorial to record all available topics before starting the controllers. Stop it with Ctrl+C after the dashboard reports race completion and all vehicles have stopped. The experiment bag used SQLite3 and reported 8.7 GiB, 5,622,699 messages and 1492.851 seconds of recording. The bag is distributed in the [Google Drive folder](https://drive.google.com/drive/folders/1VlCc5xrVU04Nt7c2qIeTD5u3aQDuhVqZ?usp=sharing); the same folder is linked from the root README.

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
RUN="$(cat multi_agent/final_runs/current_run.txt)"
ros2 bag info "$RUN/f1tenth_run_01"
cat "$RUN/race_summary.json"
```

Download `F1TENTH_Final_ROSBag.tar` and extract with `tar -xf F1TENTH_Final_ROSBag.tar`. For a downloaded bag, extract its entire directory (metadata.yaml and all db3 files) and set BAG to that directory. Stop the simulator, controllers, live map server and robot-state publishers before replay. Launch RViz by itself using the supplied configuration. In a separate terminal, source ROS and export the same domain settings, then play the bag.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
rviz2 -d "$HOME/F1Tenth-Repository/multi_agent/multi_agent.rviz"
```

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
BAG=/path/to/f1tenth_run_01
ros2 bag info "$BAG"
ros2 bag play "$BAG"
# Optional half-speed playback:
# ros2 bag play "$BAG" --rate 0.5
```

Confirm map, TF, vehicle poses and scan topics appear in RViz. A late subscriber may miss one-time map/static transform messages; start RViz before playback and inspect QoS if necessary. Replay of the final bag has not yet been independently verified. Bag time is recording time, not simulation time.
