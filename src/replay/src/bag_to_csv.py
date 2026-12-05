#!/usr/bin/env python3
"""
Written by claude because converting files manually is a waste of time

Export sensor_msgs/Imu messages from a bag to CSV.

Uses the `rosbags` library (pip install rosbags): reads .mcap and .db3, no ROS needed.

Usage (from an_ws):
    python3 src/replay/src/bag_to_csv.py [bag_folder] [--topic /imu]
If bag_folder is omitted, the newest bag in src/replay/bags is used.

Writes <bag_folder>/<bag_name>_<topic>.csv, e.g. bags/X/X_imu.csv
Columns: stamp (header time, seconds), gyro_x/y/z (rad/s), accel_x/y/z (m/s^2), qx/qy/qz/qw
"""
import argparse
import csv
import os

from pathlib import Path

from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

# this file lives in src/replay/src/ -> bags are in src/replay/bags
DEFAULT_BAG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'bags')

COLUMNS = ['stamp',
           'gyro_x', 'gyro_y', 'gyro_z',
           'accel_x', 'accel_y', 'accel_z',
           'qx', 'qy', 'qz', 'qw']


def newest_bag(bags_root=DEFAULT_BAG_DIR):
    # names start with the date, so the last one alphabetically is the newest
    bags = sorted(d for d in os.listdir(bags_root)
                  if os.path.isdir(os.path.join(bags_root, d))) if os.path.isdir(bags_root) else []
    if not bags:
        raise RuntimeError(f'No bags found in {bags_root}')
    return os.path.join(bags_root, bags[-1])


def export(bag_dir, topic):
    #define paths
    bag_dir = os.path.abspath(bag_dir.rstrip('/'))
    bag_name = os.path.basename(bag_dir)
    out_path = os.path.join(bag_dir, f'{bag_name}_{topic.strip("/").replace("/", "_")}.csv')

    # open the reader (typestore = Humble message definitions, needed for .db3 bags)
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    with AnyReader([Path(bag_dir)], default_typestore=typestore) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        # an empty list means "no filter" to rosbags (reads every topic), so stop here
        if not connections:
            raise RuntimeError(f'Topic {topic} not in {bag_dir}. Check `ros2 bag info`.')

        #parse the data
        count = 0
        with open(out_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(COLUMNS)
            for connection, _, rawdata in reader.messages(connections=connections):
                msg = reader.deserialize(rawdata, connection.msgtype)
                # use the sensor's own timestamp, not the bag receive time
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                w, a, q = msg.angular_velocity, msg.linear_acceleration, msg.orientation
                writer.writerow([f'{stamp:.9f}', w.x, w.y, w.z, a.x, a.y, a.z, q.x, q.y, q.z, q.w])
                count += 1

    if count == 0:
        os.remove(out_path)
        raise RuntimeError(f'No messages on {topic} in {bag_dir}. Check `ros2 bag info`.')
    return out_path, count


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag', nargs='?', default=None,
                   help='bag folder (default: newest in src/replay/bags)')
    p.add_argument('--topic', default='/imu', help='Imu topic to export (default /imu)')
    args = p.parse_args()
    try:
        bag = args.bag or newest_bag()
        print(f'Using bag: {bag}')
        path, n = export(bag, args.topic)
    except RuntimeError as e:
        raise SystemExit(str(e))
    print(f'Wrote {n} messages -> {path}')
