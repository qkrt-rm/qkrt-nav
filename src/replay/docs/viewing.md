# Viewing bags in Foxglove

## open_bag

```bash
ros2 run replay open_bag                                        # newest bag
ros2 run replay open_bag --ros-args -p bag:=2026-12-05_10-43-45_sim
```

| Parameter | Default | Meaning |
|---|---|---|
| `bag` | *(empty)* | Bag folder name. Empty = newest |
| `bag_dir` | `src/replay/bags` | Where to look (set at build time via `REPLAY_BAG_DIR` in `CMakeLists.txt`) |
| `app` | `foxglove-studio` | Command used to open the file |

It finds `<bag_dir>/<bag>/<bag>_0.mcap` and starts Foxglove with that file in the background. It exits with an error if there are no bags, the named bag doesn't exist, or the folder has no `.mcap` (e.g. old `.db3` bags).

No ROS nodes need to be running. Foxglove reads the file directly and gives you a timeline to play, pause, scrub and step through.

## Layout

The shared layout is `config/foxglove_default.json` (import it once, see [setup.md](setup.md#4-import-the-shared-layout)). Suggested panels:

| Panel | Topics | Shows |
|---|---|---|
| **3D** (display frame `map`) | `/map`, costmaps, `/scan`, `/plan`, `/local_plan`, `/particle_cloud`, `/goal_pose`, `/slam_toolbox/graph_visualization`, robot model from `/robot_description` | What the robot saw and planned |
| **Plot** | `/cmd_vel.linear.x` vs `/odometry/filtered.twist.twist.linear.x` | Commanded vs actual speed |
| **Plot** | `/cmd_vel.angular.z` vs `/odometry/filtered.twist.twist.angular.z` | Turning |
| **Log** | `/rosout` | Every node's log output, synced to the timeline |
| **Raw Messages** | any | Exact contents of one message |

Tips:

- **Hide TF frame labels:** 3D panel → Transforms → turn off Labels. Hide individual frames with their eye icon.
- **Scan color:** 3D panel → Topics → `/scan` → Color mode → **Flat**. (The default colors by range; `inf` ranges then show as a red error and a black/magenta pattern. The points still render.)
- **Plots:** select the panel → settings. Add/remove series, set labels/colors, fix the Y range. Enable "Sync with other plots" so zooming stays aligned.
- **Pose graph:** `/slam_toolbox/graph_visualization` shows SLAM nodes (dots, one every 0.2 m / 0.2 rad) and edges (the path between them). Loop closure lines appear when SLAM recognizes a place it's been. Check that dots follow the real path; a loop closure line between two different places = a false match.
- After changing the layout, **save and re-export** it to `config/foxglove_default.json`.

`/rosout` only contains ROS logger output. Plain `print()` / `std::cout` and launch messages ("process has died") are not in it; check the terminal or `~/.ros/log/`.

## Web version

[app.foxglove.dev](https://app.foxglove.dev) works without installing anything (Chrome/Edge, free account).

A browser can't be told to open a local file, so it's manual:

1. Open app.foxglove.dev → **Open local file**.
2. In the file picker press **Ctrl+L**, paste the path to the `.mcap`, Enter.

The file is read inside your browser, not uploaded to Foxglove.

`open_bag` currently only supports the desktop app. Planned: a `mode` parameter (`desktop`/`web`/`auto`) where web mode copies the path to the clipboard and opens the browser.

## On the real robot

Foxglove always runs on your laptop. Copy the bag from the robot first (see [recording.md](recording.md#recording-on-the-real-robot-over-ssh)), then run `open_bag` on the laptop.

## Later: replaying into ROS

Opening the file covers stepping through data. To rerun nodes on recorded data (e.g. compare a new planner against the old path), the bag is played back into ROS with `ros2 bag play` (old outputs remapped, e.g. `/plan:=/plan_old`), the new nodes run on it, and Foxglove connects live through `foxglove_bridge` (`ws://localhost:8765`). Not built yet. Do this on the laptop with a separate `ROS_DOMAIN_ID` so replayed data never reaches the real robot.
