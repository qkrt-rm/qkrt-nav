# IMU calibration

Measure the IMU's gyro bias and noise from a still recording, and get the numbers to put in `comm_hub.py`.

```
record still bag ──► imu_calibration.py ──► bias + covariance + plots ──► paste 2 numbers into comm_hub.py
                     (bag -> CSV -> stats)
```

## 1. Record

Robot **and turret** completely still, nobody touching it, at least **5 minutes** (hours if you want a meaningful Allan variance).

```bash
ros2 launch sentry_bringup real_robot.launch.py record:=true record_config:=imu
# or standalone:
ros2 launch replay record.launch.py config:=imu keep:=0
```

- Run it inside `tmux` on the robot so an SSH drop doesn't kill it.
- The bringup launch doesn't pass `keep` through, so auto-delete keeps only 5 bags. Move or rename a good calibration bag out of `bags/` afterwards.
- `config/imu.yaml` records `/imu`, `/imu_comm_hub`, `/odom`, `/odometry/filtered`, TF, `/clock` and `/rosout`.
- **Use real-robot data.** The Gazebo IMU is essentially noise-free, so sim numbers are meaningless.

## 2. Analyze

```bash
ros2 run replay imu_calibration.py --ros-args -p bag:=<bag folder name>
```

| Parameter | Default | Meaning |
|---|---|---|
| `bag` | *(empty)* | Bag folder name in `src/replay/bags`, or a relative/absolute path. Exports a CSV, then analyzes it |
| `topic` | `/imu_comm_hub` | `sensor_msgs/Imu` topic to export |
| `csv_path` | *(empty)* | Analyze an existing CSV instead (takes priority over `bag`) |
| `show_plots` | `true` | `false` = only save PNGs (automatic when there's no display, e.g. over SSH) |

With no `bag` and no `csv_path` it analyzes the newest existing CSV in `bags/`.

**Output** (all saved in the bag folder):

- `<bag>_imu_comm_hub.csv`: one row per message: `stamp, gyro_x/y/z, accel_x/y/z, qx/qy/qz/qw` (stamp = sensor header time)
- Logged: gyro/accel mean, variance and covariance; roll/pitch/yaw variance and yaw drift; Allan deviation (ARW, bias instability); ready-to-paste ROS covariance arrays; residual gyro z bias
- Plots: `_timeseries` (signal + mean), `_histograms` (noise vs. normal fit), `_orientation` (roll/pitch/yaw + drift line), `_allan` (log-log Allan deviation)

Check the timeseries plot first: it should be flat noise. Spikes or steps mean something moved and the numbers are invalid.

### Exporting a CSV only

```bash
python3 src/replay/src/bag_to_csv.py [bag_folder] [--topic /imu_comm_hub]
```

No bag = newest bag. Works without ROS sourced (uses the `rosbags` library) and reads both `.mcap` and old `.db3` bags.

## 3. What to copy

The EKF only fuses the IMU's **yaw rate**, so only two numbers matter. Both go in `sentry_communication/sentry_communication/comm_hub.py`.

| Output line | Where it goes |
|---|---|
| `Residual gyro z bias ... : <value>` | **Add** it to the current `IMU_BIAS` (e.g. `IMU_BIAS = 0.10`, residual `-0.046` → `0.054`) |
| `angular_velocity_covariance: [..., <last value>]` | The **last** value replaces `0.01` in `imu_msg.angular_velocity_covariance[8] = ...` |

Never set a covariance to 0 (tells the EKF the sensor is perfect).

Bias drifts with temperature; re-run the calibration if the heading drifts while the robot is still.

## ⚠️ The real-robot EKF doesn't currently use the IMU

`sentry_localization/config/ekf.yaml` subscribes to `imu0: /imu_base_compensated`. Only the **sim** EKF is overridden to `/imu_comm_hub` (in `local_localization.launch.py`). Nothing publishes `/imu_base_compensated` anymore: it came from `imu_turret_compensator.py`, removed in commit `f0ee1ba`. So on the real robot `/odometry/filtered` is wheel odometry only, and the values above have no effect until this is fixed:

- **IMU on the chassis:** point the real EKF's `imu0` at `/imu_comm_hub`.
- **IMU on the turret:** its yaw rate includes turret rotation; restore the compensator (`git show f0ee1ba^ --stat` to find it) and keep using `/imu_base_compensated`.

## Checking the result

1. **Spin test:** mark a start heading, rotate exactly N full turns in place, stop. Compare `/odometry/filtered` yaw to the true heading. Repeat after each change.
2. Record tests with `record:=true` and plot `/odom`, `/imu_comm_hub` and `/odometry/filtered` angular z together in Foxglove to see which sensor the filter follows.

`ekf.yaml` is commented with what each field and matrix row means. Tuning beyond the two values above (odom vs. IMU weighting, `process_noise_covariance` for `vyaw`) is optional; change one thing at a time and keep the bags.
