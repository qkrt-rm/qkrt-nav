# replay

Record ROS 2 bags with standard topic profiles, open them in [Foxglove](https://foxglove.dev) to step through what the robot saw, planned, and did, and calibrate the IMU from recorded bags.

```
record.launch.py ──► src/replay/bags/<YYYY-MM-DD>_<HH-MM-SS>_<config>/<name>_0.mcap ──► open_bag ──► Foxglove
```

## Quick start

```bash
# one-time setup (see docs/setup.md)
rosdep install --from-paths src/replay --ignore-src -y
# + install Foxglove desktop (.deb from foxglove.dev), import config/foxglove_default.json

# build (from an_ws) — --symlink-install is REQUIRED, see docs/recording.md
colcon build --packages-select replay --symlink-install
source install/setup.bash

# record (start this BEFORE the sim so /tf_static and /robot_description are captured)
ros2 launch replay record.launch.py config:=sim
# ... drive around, then Ctrl+C once

# view the newest bag in Foxglove
ros2 run replay open_bag

# or record from the robot bringup
ros2 launch sentry_bringup real_robot.launch.py record:=true            # record_config:=imu|sim|real...
```

## Docs

| Doc | Covers |
|---|---|
| [docs/setup.md](docs/setup.md) | Installing dependencies, Foxglove desktop/web, importing the layout |
| [docs/recording.md](docs/recording.md) | `record.launch.py` arguments, topic profiles, bag naming, auto-delete |
| [docs/viewing.md](docs/viewing.md) | `open_bag`, Foxglove panels and layout, web version |
| [docs/imu_calibration.md](docs/imu_calibration.md) | Recording still IMU data, `imu_calibration.py`, which values to copy |
| [docs/troubleshooting.md](docs/troubleshooting.md) | Common errors and what they mean |

## Package layout

```
replay/
  launch/record.launch.py      record a bag using a topic profile
  src/replay.cpp               open_bag node: opens a bag in Foxglove
  src/imu_calibration.py       one-shot node: bag -> CSV -> IMU noise stats + plots
  src/bag_to_csv.py            export an Imu topic to CSV (standalone, uses rosbags)
  config/<profile>.yaml        topic lists for recording (sim, real, imu, default)
  config/foxglove_default.json shared Foxglove layout
  bags/                        recorded bags (gitignored)
  docs/                        setup and usage docs
```
