# Recording

```bash
ros2 launch replay record.launch.py config:=sim
```

Stop with **Ctrl+C once** and wait for `process has finished cleanly`. Pressing it twice makes launch kill the recorder before it finishes writing.

## Arguments

| Argument | Default | Meaning |
|---|---|---|
| `config` | `default` | Topic profile: loads `config/<config>.yaml` |
| `out_dir` | `src/replay/bags` | Where bags are saved |
| `keep` | `5` | Keep only the N most recent bags (including the new one). `0` = never delete |

```bash
ros2 launch replay record.launch.py config:=sim keep:=10
ros2 launch replay record.launch.py config:=sim keep:=0          # keep everything
ros2 launch replay record.launch.py config:=sim out_dir:=/media/usb/bags
```

## Topic profiles

Each profile is a YAML file in `config/` with a single `topics` list:

```yaml
# sim.yaml: what this profile is for
topics:
  - /clock
  - /tf
  - /tf_static
```

- File name = profile name: `config:=sim` loads `sim.yaml`. Lowercase `snake_case`, `.yaml` extension.
- Every profile name must also be in the `choices` list in `record.launch.py`, and every name in `choices` must have a file — otherwise launch fails.
- Topics that don't exist during a run just record 0 messages; nothing breaks.
- Always include `/tf_static` and `/robot_description` if you'll view the bag in Foxglove. Both are published **once at startup**, so start the recorder **before** the sim/robot.
- Include `/clock` for sim bags.
- Include `/rosout` to get every node's log messages in Foxglove's Log panel.

Profiles:

| Profile | For |
|---|---|
| `sim` | Gazebo runs: includes `/clock` |
| `real` | Real robot: `sim` minus `/clock`, plus `/imu_comm_hub` and `/diagnostics` |
| `imu` | IMU calibration: IMU topics, odometry, TF (see [imu_calibration.md](imu_calibration.md)) |
| `default` | Fallback (currently empty: fill it in before using `config:=default`) |

`sim.yaml` covers sensors, odometry, SLAM (`slam_toolbox`) and AMCL topics, the full Nav2 path pipeline (`/unsmoothed_plan` → `/plan` → `/plan_smoothed` → `/local_plan` → `/cmd_vel`), costmaps, vision and logs. Topics like `/bond`, `*/transition_event`, `/parameter_events` and the raw depth camera are deliberately left out (noise or very large).

## Recording from the robot bringup

Both bringup launch files can start the recorder:

```bash
ros2 launch sentry_bringup simulated_robot.launch.py record:=true                        # profile: sim
ros2 launch sentry_bringup real_robot.launch.py record:=true                             # profile: real
ros2 launch sentry_bringup real_robot.launch.py record:=true record_config:=imu
```

The recorder starts before the robot nodes, so `/tf_static` and `/robot_description` are captured. `keep` and `out_dir` aren't passed through (defaults: 5 bags, `src/replay/bags`).

## Bag naming

```
src/replay/bags/<YYYY-MM-DD>_<HH-MM-SS>_<config>/<YYYY-MM-DD>_<HH-MM-SS>_<config>_0.mcap
e.g. bags/2026-12-05_14-30-00_sim/2026-12-05_14-30-00_sim_0.mcap
```

Date first, so sorting by name = sorting by time. `open_bag` relies on this to find the newest bag. The format is `BAG_TIME_FORMAT` in `record.launch.py`; anything that parses bag names must match it.

## Auto-delete

Before each recording, the oldest bags are deleted so only `keep` remain (counted across all profiles).

- Only folders matching the naming pattern are ever deleted. Anything else in `bags/` is safe.
- **To keep a bag forever**, rename it or move it out of `bags/` (e.g. `bags_saved/first_good_slam_run`).
- Deletion is permanent, there is no trash.

`bags/` and `*.mcap` are gitignored.

## Format: MCAP vs .db3

Bags are recorded as **MCAP** (`-s mcap`). ROS 2 Humble's default is `.db3` (SQLite).

| | .db3 | .mcap |
|---|---|---|
| Message definitions | Not stored, reader needs ROS + the msg packages | Stored in the file, readable anywhere |
| Foxglove | Custom messages may fail to decode | Native, everything decodes |
| Crash safety | Can be left incomplete | Data up to the crash is readable |
| Compression | Rarely used | Built-in per-chunk compression |

Don't add `--compression-mode file`: it wraps the bag as `.mcap.zstd`, which Foxglove can't open.

## Recording on the real robot (over SSH)

- Run the recorder inside **`tmux`** so a dropped SSH connection doesn't kill it mid-run.
- Bags are saved on the robot. Copy them to your laptop to view (`rsync` the `bags/` folder; it only copies new bags and can resume).
- Copy bags you care about before `keep` deletes them.

## Checking a bag

```bash
ros2 bag info src/replay/bags/<bag>
```

Shows duration and per-topic message counts. A topic with 0 messages wasn't published during the run.
