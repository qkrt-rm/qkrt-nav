#!/usr/bin/env python3
# TODO: double check default topic (/imu_comm_hub)
"""
Written half by me and half by claude because plotting stuff is not something im doing by hand.

One-shot node: export IMU data from a bag (or load a CSV), compute noise stats, plot them, shut down.

    ros2 run replay imu_calibration.py --ros-args -p bag:=<bag folder name or path>   # bag -> CSV -> stats
    ros2 run replay imu_calibration.py --ros-args -p bag:=<bag> -p topic:=/imu        # other Imu topic
    ros2 run replay imu_calibration.py --ros-args -p csv_path:=<file.csv>             # existing CSV
    ros2 run replay imu_calibration.py                                                # newest CSV in bags/
    add -p show_plots:=false to only save PNGs

Record with the robot completely still. Plots are saved next to the CSV as <csv>_<plot>.png.
"""
import glob
import os

import matplotlib
import numpy as np
import pandas as pd
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation

from bag_to_csv import export

# no display (e.g. over SSH) -> render to files only
if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
    matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

# installed file is a symlink to src/replay/src/imu_calibration.py -> go up to src/replay
DEFAULT_BAG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'bags')
AXES = ['x', 'y', 'z']


class ImuCalibration(Node):
    def __init__(self):
        super().__init__('imu_calibration')
        self.declare_parameter('csv_path', "")
        self.declare_parameter('bag', "")
        self.declare_parameter('topic', "/imu_comm_hub")
        self.declare_parameter('show_plots', True)
        self.csv_path = self.get_parameter('csv_path').value
        self.show_plots = self.get_parameter('show_plots').value
        self.bag = self.get_parameter('bag').value
        self.topic = self.get_parameter('topic').value

        self.t = None          # seconds since first sample, shape (N,)
        self.gyro = None       # rad/s, shape (N, 3)
        self.accel = None      # m/s^2, shape (N, 3)
        self.q = None          # quaternion x, y, z, w, shape (N, 4)

    # ---------- data ----------

    def newest_csv(self):
        # bag folders start with the date -> last sorted CSV is from the newest bag
        csvs = sorted(glob.glob(os.path.join(DEFAULT_BAG_DIR, '*', '*.csv')))
        return csvs[-1] if csvs else None

    def parse_data(self, df):
        stamp = df['stamp'].to_numpy()
        self.t = stamp - stamp[0]
        self.gyro = df[['gyro_x', 'gyro_y', 'gyro_z']].to_numpy()
        self.accel = df[['accel_x', 'accel_y', 'accel_z']].to_numpy()
        self.q = df[['qx', 'qy', 'qz', 'qw']].to_numpy()

        n, duration = len(self.t), self.t[-1]
        self.rate_hz = 1.0 / np.mean(np.diff(self.t))
        self.get_logger().info(f"{n} samples over {duration:.1f} s (~{self.rate_hz:.1f} Hz)")
        if duration < 60:
            self.get_logger().warn("Under a minute of data; estimates will be rough.")

    # ---------- stats ----------

    def gyro_stats(self):
        self.gyro_mean = np.mean(self.gyro, axis=0)
        self.gyro_var = np.var(self.gyro, axis=0, ddof=1)  # ddof = 1 to be technically correct
        self.gyro_covar = np.cov(self.gyro.T)

        self.get_logger().info(f"Gyro mean (bias, rad/s): {self.gyro_mean}")
        self.get_logger().info(f"Gyro var ((rad/s)^2): {self.gyro_var}")
        self.get_logger().info(f"Gyro covariance (off-diagonals should be close to 0):\n{self.gyro_covar}")

    def accel_stats(self):
        self.accel_mean = np.mean(self.accel, axis=0)
        self.accel_var = np.var(self.accel, axis=0, ddof=1)
        self.accel_covar = np.cov(self.accel.T)

        self.get_logger().info(f"Accel mean (m/s^2, |z| should be ~9.81 if level): {self.accel_mean}")
        self.get_logger().info(f"Accel var ((m/s^2)^2): {self.accel_var}")
        self.get_logger().info(f"Accel covariance (off-diagonals should be close to 0):\n{self.accel_covar}")

    def orientation_stats(self):
        # IMUs that don't report orientation publish all-zero quaternions
        if np.allclose(self.q, 0):
            self.get_logger().warn("Orientation is all zeros (not reported); skipping orientation stats.")
            self.rpy = None
            return

        # quaternion (x, y, z, w)
        rpy = Rotation.from_quat(self.q).as_euler('xyz')
        roll, pitch, yaw = rpy[:, 0], rpy[:, 1], np.unwrap(rpy[:, 2])
        self.rpy = np.column_stack([roll, pitch, yaw])

        # yaw drift: slope of the best-fit line through yaw vs time (rad/s)
        slope, intercept = np.polyfit(self.t, yaw, 1)
        self.yaw_drift = slope
        self.yaw_fit = slope * self.t + intercept

        # variance of each angle; for yaw, remove the drift trend first
        yaw_detrended = yaw - self.yaw_fit
        self.orient_var = np.array([
            np.var(roll, ddof=1),
            np.var(pitch, ddof=1),
            np.var(yaw_detrended, ddof=1),
        ])

        self.get_logger().info(
            f"Mean roll/pitch (rad) (should be close to zero for a still, level imu): "
            f"{np.mean(roll):.4f}, {np.mean(pitch):.4f}")
        self.get_logger().info(f"Yaw drift (should be small if not zero): {self.yaw_drift:.2e} rad/s")
        self.get_logger().info(f"Orientation var (roll, pitch, yaw): {self.orient_var}")

    def allan_variance(self):
        n = len(self.gyro)  # number of readings

        # chunk sizes in readings: from 1 up to a tenth of the recording, log-spaced
        # guys i hope this works
        m_max = n // 10
        if m_max < 2:
            self.get_logger().warn("Too little data for Allan variance; skipping.")
            self.taus = None
            return
        m_values = np.unique(np.logspace(0, np.log10(m_max), 50).astype(int))

        # tau in seconds for each chunk size (shared by all three axes)
        self.taus = m_values / self.rate_hz

        # one Allan deviation per tau, per axis: rows = tau, columns = x, y, z
        self.sigma = np.zeros((len(m_values), 3))

        for axis in range(3):
            signal = self.gyro[:, axis]
            for i, m in enumerate(m_values):
                k = len(signal) // m               # number of whole chunks
                chunks = signal[:k * m].reshape(k, m)
                chunk_means = chunks.mean(axis=1)  # one average per chunk

                diffs = np.diff(chunk_means)       # neighbour differences
                avar = 0.5 * np.mean(diffs ** 2)   # Allan variance
                self.sigma[i, axis] = np.sqrt(avar)  # Allan deviation

        if self.taus[-1] < 1.0:
            self.get_logger().warn("Recording too short to read ARW at tau = 1 s; value below is extrapolated.")
        for axis, name in enumerate(AXES):
            arw = np.interp(1.0, self.taus, self.sigma[:, axis])  # sigma at tau = 1 s
            bias_inst = np.min(self.sigma[:, axis]) / 0.664
            self.get_logger().info(
                f"Gyro {name}: ARW = {arw:.2e} rad/sqrt(s), bias instability = {bias_inst:.2e} rad/s")

    # ---------- plots ----------

    def save(self, fig, name):
        path = f"{os.path.splitext(self.csv_path)[0]}_{name}.png"
        fig.tight_layout()
        fig.savefig(path, dpi=120)
        self.get_logger().info(f"Saved {path}")

    def plot_timeseries(self):
        fig, axs = plt.subplots(2, 1, sharex=True, figsize=(11, 7))
        for data, mean, ax, title, unit in [
            (self.gyro, self.gyro_mean, axs[0], 'Gyro', 'rad/s'),
            (self.accel, self.accel_mean, axs[1], 'Accel', 'm/s²'),
        ]:
            for i, name in enumerate(AXES):
                line, = ax.plot(self.t, data[:, i], lw=0.6, label=f'{name} (mean {mean[i]:.3g})')
                ax.axhline(mean[i], color=line.get_color(), ls='--', lw=1)
            ax.set_title(f'{title} vs time')
            ax.set_ylabel(unit)
            ax.legend(loc='upper right', fontsize=8)
            ax.grid(alpha=0.3)
        axs[1].set_xlabel('time (s)')
        self.save(fig, 'timeseries')

    def plot_histograms(self):
        fig, axs = plt.subplots(2, 3, figsize=(12, 6))
        for row, (data, mean, var, title) in enumerate([
            (self.gyro, self.gyro_mean, self.gyro_var, 'Gyro'),
            (self.accel, self.accel_mean, self.accel_var, 'Accel'),
        ]):
            for i, name in enumerate(AXES):
                ax = axs[row, i]
                ax.hist(data[:, i], bins=60, density=True, alpha=0.7)
                # overlay the normal distribution implied by mean/variance: a good fit = white noise
                std = np.sqrt(var[i])
                if std > 0:
                    x = np.linspace(mean[i] - 4 * std, mean[i] + 4 * std, 200)
                    ax.plot(x, np.exp(-0.5 * ((x - mean[i]) / std) ** 2) / (std * np.sqrt(2 * np.pi)), 'r')
                ax.set_title(f'{title} {name}  σ²={var[i]:.2e}', fontsize=9)
        fig.suptitle('Noise distribution (red = normal fit)')
        self.save(fig, 'histograms')

    def plot_orientation(self):
        if self.rpy is None:
            return
        fig, axs = plt.subplots(3, 1, sharex=True, figsize=(11, 7))
        for i, name in enumerate(['roll', 'pitch', 'yaw']):
            axs[i].plot(self.t, np.degrees(self.rpy[:, i]), lw=0.6)
            axs[i].set_ylabel(f'{name} (deg)')
            axs[i].grid(alpha=0.3)
        axs[2].plot(self.t, np.degrees(self.yaw_fit), 'r--',
                    label=f'drift {np.degrees(self.yaw_drift) * 60:.3f} deg/min')
        axs[2].legend(loc='upper right', fontsize=8)
        axs[2].set_xlabel('time (s)')
        fig.suptitle('Orientation vs time')
        self.save(fig, 'orientation')

    def plot_allan(self):
        if self.taus is None:
            return
        fig, ax = plt.subplots(figsize=(8, 6))
        for i, name in enumerate(AXES):
            ax.loglog(self.taus, self.sigma[:, i], label=f'gyro {name}')
        ax.axvline(1.0, color='gray', ls=':', lw=1)
        ax.set_xlabel('τ (s)')
        ax.set_ylabel('Allan deviation (rad/s)')
        ax.set_title('Gyro Allan deviation\n(slope -1/2 region at τ=1 s → ARW, flat bottom → bias instability)')
        ax.grid(which='both', alpha=0.3)
        ax.legend()
        self.save(fig, 'allan')

    # ---------- main flow ----------

    def report(self):
        # values ready to paste into a sensor_msgs/Imu covariance (3x3 row-major, diagonal)
        def ros_cov(var):
            return '[' + ', '.join(f'{v:.3e}' for v in np.diag(var).flatten()) + ']'

        log = self.get_logger()
        log.info("---- covariance values (sensor_msgs/Imu, row-major 3x3) ----")
        log.info(f"angular_velocity_covariance:    {ros_cov(self.gyro_var)}")
        log.info(f"linear_acceleration_covariance: {ros_cov(self.accel_var)}")
        if self.rpy is not None:
            log.info(f"orientation_covariance:         {ros_cov(self.orient_var)}")
        log.info(f"Residual gyro z bias (add to IMU_BIAS in comm_hub.py if using /imu_comm_hub): "
                 f"{self.gyro_mean[2]:.3e} rad/s")

    def csv_from_bag(self):
        # accept a full/relative path, or just the folder name inside bags/
        bag_path = self.bag if os.path.isdir(self.bag) else os.path.join(DEFAULT_BAG_DIR, self.bag)
        if not os.path.isdir(bag_path):
            self.get_logger().error(f"Bag not found: {self.bag} (also looked in {DEFAULT_BAG_DIR})")
            return None
        self.get_logger().info(f"Exporting {self.topic} from {bag_path}")
        try:
            csv_path, count = export(bag_path, self.topic)
        except RuntimeError as e:
            self.get_logger().error(str(e))
            return None
        self.get_logger().info(f"Wrote {count} messages -> {csv_path}")
        return csv_path

    def run(self):
        if self.bag and not self.csv_path:
            self.csv_path = self.csv_from_bag()
            if not self.csv_path:
                return 1
        if not self.csv_path:
            self.csv_path = self.newest_csv()
            if not self.csv_path:
                self.get_logger().error(f"No CSVs found in {DEFAULT_BAG_DIR}. Run bag_to_csv.py first.")
                return 1
        if not os.path.isfile(self.csv_path):
            self.get_logger().error(f"CSV not found: {self.csv_path}")
            return 1
        self.get_logger().info(f"Loading {self.csv_path}")

        df = pd.read_csv(self.csv_path)
        self.get_logger().info(f"Shape: {df.shape}")
        self.get_logger().info(f"Head:\n{df.head()}")
        self.parse_data(df)

        self.gyro_stats()
        self.accel_stats()
        self.orientation_stats()
        self.allan_variance()
        self.report()

        self.plot_timeseries()
        self.plot_histograms()
        self.plot_orientation()
        self.plot_allan()
        if self.show_plots and matplotlib.get_backend().lower() != 'agg':
            plt.show()  # blocks until the plot windows are closed
        return 0


def main():
    rclpy.init()
    node = ImuCalibration()
    code = node.run()
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
