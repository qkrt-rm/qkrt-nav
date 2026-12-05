# Setup

## 1. ROS dependencies

From the workspace root:

```bash
rosdep install --from-paths src/replay --ignore-src -y
```

Installs everything listed in `package.xml`:

- Recording/viewing: `rclcpp`, `launch`, `ament_index_python`, `python3-yaml`, `ros2bag`, `rosbag2_storage_mcap` (required: `record.launch.py` records with `-s mcap`, and fails with "storage plugin not found" without it)
- IMU calibration: `rclpy`, `rosbag2_py`, `sensor_msgs`, `python3-numpy`, `python3-pandas`, `python3-scipy`, `python3-matplotlib`, and `rosbags` (a pip package; rosdep installs it with pip via the `python3-rosbags-pip` key)

## 2. Build

From the workspace root (`an_ws`), never from inside `src/`:

```bash
colcon build --packages-select replay --symlink-install
source install/setup.bash
```

- `--symlink-install` is **required**. `record.launch.py` finds `src/replay/bags` by following the installed launch file's symlink back to `src/`. Without it, bags end up in `install/`. If you ever built without it, delete `build/replay` and `install/replay` and rebuild.
- With symlink install, edits to the launch file and YAML profiles apply without rebuilding. **Edits to `replay.cpp` always need a rebuild.**
- A new terminal (or a terminal opened before the first build) must re-run `source install/setup.bash`, or ROS won't find the `replay` package.

## 3. Foxglove

Foxglove is the viewer. It runs on **your laptop**, never on the robot.

**Desktop (recommended)**

1. Download the Linux **x64** `.deb` from [foxglove.dev](https://foxglove.dev) (ARM64 is only for ARM boards like a Jetson/Pi).
2. Install with the full path to the file:
   ```bash
   sudo apt install ~/Downloads/foxglove-studio-latest-linux-amd64.deb
   ```
3. Check: `which foxglove-studio` should print `/usr/bin/foxglove-studio`.

Foxglove is not a ROS package, so `rosdep` will not install it.

**Web (no install)**

Use [app.foxglove.dev](https://app.foxglove.dev) in Chrome or Edge. Needs a free Foxglove account. See [viewing.md](viewing.md#web-version).

## 4. Import the shared layout

The layout (panels, topics, colors, plots) lives in `config/foxglove_default.json`.

1. In Foxglove open the **Layouts** menu (current layout name in the top bar, or the app menu — location varies by version).
2. **Import** → pick `config/foxglove_default.json`.

Do this once per machine/browser. Foxglove reuses the last layout, so every bag `open_bag` opens will use it. When you change the layout, **Save → Export** it over the same JSON and commit it so others can re-import.
