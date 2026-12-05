import os
import re
import shutil
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

#How to run:
#I've included a parameter called 'config'
#when you do 'ros2 run replay replay.launch.py', add the flag 'config:=XX', where XX = 'sim', 'real', 'imu', etc. 
#Bags are saved to the out_dir
#A second launch file will run foxglove studio and the actual replay
#I've made it autodelete and keep only the latest 5 bags. Use 'keep:=X' to keep X number of latest bags

# Standard launch file to get ros bagger to work with multiple config files
# Bag naming convention: <out_dir>/<YYYY-MM-DD>_<HH-MM-SS>_<config> e.g. src/replay/bags/2026-12-05_14-30-00_imu
# Bags are recorded as MCAP so Foxglove can open them directly.
BAG_TIME_FORMAT = '%Y-%m-%d_%H-%M-%S'

# Default bag dir is src/replay/bags. realpath follows the --symlink-install link back to src/,
# so the package MUST be built with --symlink-install or bags land in install/ instead.
PKG_SRC_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_BAG_DIR = os.path.join(PKG_SRC_DIR, 'bags')


def bag_name(config):
    return f'{datetime.now().strftime(BAG_TIME_FORMAT)}_{config}'


# Only folders matching the naming convention are ever deleted, e.g. 2026-12-05_14-30-00_sim
BAG_NAME_RE = re.compile(r'^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_\w+$')


def prune_old_bags(out_dir, keep):
    bags = sorted(
        d for d in os.listdir(out_dir)
        if BAG_NAME_RE.match(d) and os.path.isdir(os.path.join(out_dir, d))
    )
    # keep-1 old ones, because the new recording will make it `keep` total
    for old in bags[:max(0, len(bags) - (keep - 1))]:
        shutil.rmtree(os.path.join(out_dir, old))
        print(f'[replay] deleted old bag: {old}')

def launch_setup(context):
    #define the config file to use and the dir to save bags to
    config = LaunchConfiguration('config').perform(context)
    out_dir = os.path.expanduser(LaunchConfiguration('out_dir').perform(context))

    #Find the yaml file 
    path = os.path.join(
        get_package_share_directory('replay'), 'config', f'{config}.yaml'
    )

    #load all params under the 'topics' list in the yaml file
    with open(path) as f:
        topics = yaml.safe_load(f)['topics']

    # make saving and loading path    
    os.makedirs(out_dir, exist_ok=True)

    # delete oldest bags so only the `keep` most recent remain (0 = never delete)
    keep = int(LaunchConfiguration('keep').perform(context))
    if keep > 0:
        prune_old_bags(out_dir, keep)

    bag_path = os.path.join(out_dir, bag_name(config))

    #run the cli bagging tool with ExecuteProcess
    return [
        ExecuteProcess(
            # MCAP compresses chunks internally; don't add --compression-mode file,
            # it wraps the bag as .mcap.zstd which Foxglove can't open.
            cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag_path, *topics],
            output='screen',
        )
    ]


def generate_launch_description():
    return LaunchDescription([

        DeclareLaunchArgument(
            'config',
            default_value='default',
            choices=['default', 'sim', 'real', 'imu', 'test'],
            description='Which config/<name>.yaml topic list to record',
        ),
        DeclareLaunchArgument(
            'out_dir',
            default_value=DEFAULT_BAG_DIR,
            description='Directory to save bags in',
        ),
        DeclareLaunchArgument(
            'keep',
            default_value='5',
            description='Keep this many most recent bags (including the new one). 0 = never delete',
        ),
        OpaqueFunction(function=launch_setup),
    ])
