# Troubleshooting

| Problem | Cause / fix |
|---|---|
| `Package 'replay' not found` | Terminal not re-sourced since the package was built. `source ~/qkrt-nav/an_ws/install/setup.bash` |
| Recording fails: storage plugin `mcap` not found | `sudo apt install ros-humble-rosbag2-storage-mcap` |
| Launch fails: `config/<name>.yaml` not found | Profile is in `choices` but the YAML file doesn't exist. Create it or remove it from `choices` |
| Bags show up in `install/` instead of `src/replay/bags` | Package built without `--symlink-install`. Delete `build/replay` + `install/replay`, rebuild with the flag |
| Bag folder has no `metadata.yaml` | Recorder was killed (Ctrl+C twice, SSH dropped). Data is usually there: `ros2 bag reindex <bag>` |
| `open_bag`: No bags found | Wrong `bag_dir`, or `bags/` is empty |
| `open_bag`: No .mcap file | Bag is an old `.db3`, or the recording crashed. Pick another with `-p bag:=...` |
| Changes to `replay.cpp` have no effect | C++ needs a rebuild: `colcon build --packages-select replay` |
| Foxglove 3D view is empty / no robot | Set display frame to `map`/`odom`. Check `/tf_static` and `/robot_description` were recorded (start recorder before the sim) |
| Robot model missing mesh parts | Foxglove can't resolve `package://` mesh paths. Set `ROS_PACKAGE_PATH` to the installed `share` folders (e.g. `an_ws/install/sentry_description/share`) before starting Foxglove |
| `/scan`: "N infinity values detected" (red) | Coloring by range; `inf` = no hit (valid ROS). Set the scan's Color mode to Flat |
| `LINE_LIST marker edges:1 has no points` | SLAM's loop-closure edge marker is empty because no loop closure happened. Harmless |
| `imu_calibration.py` / `bag_to_csv.py`: "Topic /imu_comm_hub not in ..." | Bag has no messages on that topic (e.g. sim bags). Pass `topic:=/imu` (node) or `--topic /imu` (script) |
| IMU stats look huge / plots show spikes | Something moved during the recording. Record again with robot and turret still |
| Changed `IMU_BIAS` / IMU covariance in `comm_hub.py`, real EKF unchanged | Real EKF listens to `/imu_base_compensated`, which nothing publishes. See [imu_calibration.md](imu_calibration.md#the-real-robot-ekf-doesnt-currently-use-the-imu) |
| `ModuleNotFoundError: rosbags` | `pip install --user rosbags` (or `rosdep install --from-paths src/replay --ignore-src -y`) |
| `sudo apt install ./foxglove-studio-*.deb` → "Unsupported file" | Glob didn't match because you're not in `Downloads`. Use the full path |
