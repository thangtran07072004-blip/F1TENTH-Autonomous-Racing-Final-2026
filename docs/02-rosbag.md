# ROS bag recording and replay

## Download the submitted ROS bag directly from GitHub

The verified experiment archive is available in [GitHub Releases](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/tag/f1tenth_finalproject) as five binary parts, totaling 9,321,308,160 bytes (approximately 8.68 GiB). These are parts of one tar archive, not five independent ROS bags. Download all five parts and both checksum files into the same empty directory.

| Required asset | Size (bytes) |
|---|---:|
| [F1TENTH_Final_ROSBag.tar.part-00](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/F1TENTH_Final_ROSBag.tar.part-00) | 1,887,436,800 |
| [F1TENTH_Final_ROSBag.tar.part-01](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/F1TENTH_Final_ROSBag.tar.part-01) | 1,887,436,800 |
| [F1TENTH_Final_ROSBag.tar.part-02](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/F1TENTH_Final_ROSBag.tar.part-02) | 1,887,436,800 |
| [F1TENTH_Final_ROSBag.tar.part-03](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/F1TENTH_Final_ROSBag.tar.part-03) | 1,887,436,800 |
| [F1TENTH_Final_ROSBag.tar.part-04](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/F1TENTH_Final_ROSBag.tar.part-04) | 1,771,560,960 |
| [SHA256SUMS.txt](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/SHA256SUMS.txt) | 495 |
| [ORIGINAL_SHA256.txt](https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject/ORIGINAL_SHA256.txt) | 91 |

Alternatively, use the following Linux commands (requires curl and approximately 30 GiB of free storage for the parts, reconstructed archive and extracted bag). This downloads only the bag and checksums, not the video.

```bash
mkdir -p "$HOME/f1tenth_final_bag"
cd "$HOME/f1tenth_final_bag"

(
set -e
BASE="https://github.com/thangtran07072004-blip/F1TENTH-Autonomous-Racing-Final-2026/releases/download/f1tenth_finalproject"
for i in 00 01 02 03 04; do
  FILE="F1TENTH_Final_ROSBag.tar.part-$i"
  curl --fail --location --retry 3 --output "$FILE" "$BASE/$FILE"
done
for FILE in SHA256SUMS.txt ORIGINAL_SHA256.txt; do
  curl --fail --location --retry 3 --output "$FILE" "$BASE/$FILE"
done

# Verify every downloaded part before joining.
sha256sum -c SHA256SUMS.txt

# Reconstruct the original archive in numerical order.
cat F1TENTH_Final_ROSBag.tar.part-{00,01,02,03,04} > F1TENTH_Final_ROSBag.tar

# Verify the reconstructed archive before extracting.
sha256sum -c ORIGINAL_SHA256.txt

tar -xf F1TENTH_Final_ROSBag.tar
test -f f1tenth_run_01/metadata.yaml
)
```

Proceed to replay only if all checks report OK and extraction succeeds. The extracted directory contains the ROS 2 bag metadata and SQLite3 database files. The original unsplit archive and supporting logs are also available in the [Google Drive mirror](https://drive.google.com/drive/folders/1VlCc5xrVU04Nt7c2qIeTD5u3aQDuhVqZ?usp=sharing).

All seven bag-related Release assets have been verified as uploaded by GitHub's API. The local part checksums passed before upload. A complete remote download, reconstructed archive checksum check and replay have not been independently performed.

## Record a new experiment

Use Terminal 3 in the multi-agent tutorial to record all available topics before starting the controllers. Stop it with Ctrl+C after the dashboard reports race completion and all vehicles have stopped. The experiment bag used SQLite3 and reported 8.7 GiB, 5,622,699 messages and 1492.851 seconds of recording. The verified bag is distributed through the GitHub Release above, with Google Drive as a mirror.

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

## Replay the submitted bag

Use the extracted directory from the download instructions above. If using the unsplit Google Drive archive instead, extract it with `tar -xf F1TENTH_Final_ROSBag.tar` and set BAG to the resulting bag directory. Stop the simulator, controllers, live map server and robot-state publishers before replay. Launch RViz by itself using the supplied configuration. In a separate terminal, source ROS and export the same domain settings, then play the bag.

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
BAG="$HOME/f1tenth_final_bag/f1tenth_run_01"
ros2 bag info "$BAG"
ros2 bag play "$BAG"
# Optional half-speed playback:
# ros2 bag play "$BAG" --rate 0.5
```

Confirm map, TF, vehicle poses and scan topics appear in RViz. A late subscriber may miss one-time map/static transform messages; start RViz before playback and inspect QoS if necessary. Replay of the final bag has not yet been independently verified. Bag time is recording time, not simulation time.
