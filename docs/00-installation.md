# Installation and environment

These instructions prepare the final four-vehicle F1TENTH racing project.

Tested experiment: Ubuntu 22.04.5 LTS, ROS 2 Humble, Python 3.10.12. See the environment snapshot. The instructions below reconstruct the layout used in the experiment; a fresh install has not been executed. Use a separate test machine/account to avoid overwriting existing workspaces. The source paths in the final bridge are intentionally unchanged.

## 1. Prerequisites

Install ROS 2 Humble Desktop using the official Humble Ubuntu installation guide. On a machine with its apt repository already configured:

```bash
sudo apt update
sudo apt install git python3-pip python3-colcon-common-extensions python3-rosdep \
  ros-humble-ackermann-msgs ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-rosbag2-storage-default-plugins
```

## 2. Restore the Gym environment

From the extracted repository root (do not overwrite an existing `~/f1tenth_gym`):

```bash
REPO="$PWD"
git clone https://github.com/f1tenth/f1tenth_gym.git ~/f1tenth_gym
git -C ~/f1tenth_gym checkout 4fdb9c7e6fb7c701290f4dc18377d07c1681724f
cp "$REPO"/f1tenth_gym/gym/f110_gym/envs/{base_classes.py,f110_env.py} \
  ~/f1tenth_gym/gym/f110_gym/envs/
```

Install Gym according to the installation instructions at that pinned upstream revision, using the Python 3.10 interpreter that can import ROS 2 (`rclpy`). The modified files must be used by the installed module. The observed environment includes gym 0.19.0, numpy 1.22.0, scipy 1.8.0, numba 0.68.0, llvmlite 0.50.0 and pyglet 1.4.11; compatibility of these reported versions on a fresh install has not been verified. Old Gym releases can require compatible Python packaging tooling. Do not run pip install -r on the full environment snapshot: it includes apt-managed ROS packages and editable checkouts. The upstream Gym installation and any dependency resolution must succeed before continuing.

```bash
source /opt/ros/humble/setup.bash
python3 -c 'import gym,rclpy,numpy; import f110_gym.envs.base_classes as b; print(b.__file__)'
```

## 3. Build the supplied ROS packages

Copy the supplied workspace trees into a fresh home directory, preserving the exact layout. Run from the extracted repository root. These instructions assume neither workspace exists already.

```bash
cp -a F1Tenth-Repository ~/F1Tenth-Repository
cp -a autodrive_ws ~/autodrive_ws
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=50
export ROS_LOCALHOST_ONLY=1
cd ~/F1Tenth-Repository
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select f1tenth_gym_ros
source install/setup.bash
cd ~/autodrive_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select gap_follow_gym --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

If rosdep is uninitialized, initialize it and run rosdep update first. Resolve any dependency error before proceeding. Confirm that the controller was built from V6.8.7:

```bash
sha256sum ~/autodrive_ws/src/gap_follow_gym/src/gap_follow_node.cpp
# expected: 1bab374c937a5a7248ccb6cc9c36d6b1d64a370b5e875d4dd7ef4a4cb02ee8f1
EXE="$HOME/autodrive_ws/install/gap_follow_gym/lib/gap_follow_gym/gap_follow_node"
grep -aFq 'V687_SPEED |' "$EXE" && ! grep -aEq 'V691_SPEED|V692_PROFILE|V692_LINE' "$EXE" && echo 'V6.8.7 verified'
# If verification fails, clean-build from the verified source in a new build/install directory.
```

Continue with [multi-agent racing](01-multi-agent.md).
