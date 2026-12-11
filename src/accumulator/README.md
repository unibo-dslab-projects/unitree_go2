# accumulator

Collects Point-LIO's output into one map and one path, and saves both to disk.

- **In:** `/cloud_registered` (each scan, already placed in the map frame `camera_init`) and
  `/aft_mapped_to_init` (the robot's pose). The launch file connects them to the node's `cloud`
  and `odom` inputs.
- **Map:** a voxel map. Space is cut into cubes of `voxel_size` (5 cm). Point-LIO sends the same
  wall again with every scan; each cube keeps the mean of all the points that land in it, and
  `num_scan_seen`, the number of scans that hit it. A wall seen from many places scores high, noise
  and people passing by score 1 or 2, so a consumer can drop them.
- **Range correction:** the lidar reads every distance about 12.8 cm too long. Each scan waits for
  the pose with its stamp, then every point moves `range_offset` metres back towards where the
  lidar was (`lidar_in_base_link` turned with the pose). On the 2026-11-03 room (600 x 790 cm by
  tape) the map goes from 627 x 810 cm to 602 x 798 cm.
- **Out, while running:**

| Name | Kind | What |
|---|---|---|
| `/accumulator/delta` | topic, `accumulator_interfaces/MapDelta` | the cubes that received a point since the last delta (new or updated), 2 times a second |
| `/accumulator/get_map` | service, `accumulator_interfaces/GetMap` | the whole map now, plus the `seq` of the last delta inside it and the `voxel_size` |

- **Out, on disk** (on Ctrl-C): one folder per run inside `output_dir`, named after the time of the
  first scan in UTC, for example `~/maps/2026-10-19T14:35:23/`. Replaying the same bag again gives
  `..._1`, `..._2`.
  - `map.pcd`: one point per cube (the mean), fields `x y z intensity` (float) and `num_scan_seen`
    (uint32), metres, frame `camera_init`.
  - `trajectory.tum`: one line per pose, `stamp x y z qx qy qz qw` (TUM format, stamp in seconds).

Settings are in `stack_bringup/config/accumulator.yaml`. That file is copied at build time:
after editing it, run `colcon build --packages-select stack_bringup`.

## Testing on a recorded bag

This replays the 2026-10-19 straight walk (`2026-10-19_line_01`, taped 5.40 m) through the whole
chain: preprocessor, Point-LIO, accumulator. Everything runs on the laptop, in the `foxy`
container. It takes about 5 minutes.

### 1. Build

From fish, outside the container, at the repository root:

```bash
podman exec --user nick --workdir "$PWD" foxy bash -c 'source /opt/ros/foxy/setup.bash && source ~/Documents/Uni/thesis/unitree_ros2/cyclonedds_ws/install/local_setup.bash && colcon build --packages-up-to stack_bringup'
```

The `** WARNING ** io features related to openni ...` lines come from PCL and are normal.

### 2. Open three terminals

In each one:

```bash
distrobox enter foxy -- bash
cd ~/Documents/Uni/thesis/unitree_go2
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

`ROS_LOCALHOST_ONLY=1` and domain 77 keep the test away from the robot if it is on the same network.

Before starting, check that nothing from an earlier run is still alive (a closed terminal can leave
nodes running in the container):

```bash
pgrep -af "pointlio_mapping|accumulator|preprocessor"
```

It must print nothing. If it prints something, stop it with `pkill -f <name>`.

### 3. Terminal 1: start the chain

```bash
ros2 launch stack_bringup stack.launch.py \
    calibration_file:=$HOME/Documents/Uni/thesis/calibration/2026-10-19_calibration_03.yaml \
    output_dir:=$HOME/Documents/Uni/thesis/maps
```

The calibration file must hold `body_imu`, or the preprocessor runs with gyro bias 0 and scale 1.
Make it once from the calibration bag of the same day:

```bash
ros2 run calibration calibration --ros-args \
    -p bag:=$HOME/Documents/Uni/thesis/bags/2026-10-19_calibration_03 \
    -p output:=$HOME/Documents/Uni/thesis/calibration/2026-10-19_calibration_03.yaml
```

Wait for this line from accumulator:

```
[accumulator]: voxel size 0.050 m, delta 2.0 Hz, range offset 0.128 m, run_id ..., output_dir .../maps
```

### 4. Terminal 2: watch the deltas

```bash
PYTHONUNBUFFERED=1 ros2 topic echo --no-arr /accumulator/delta | grep '^seq:'
```

`--no-arr` hides the point data, and `grep '^seq:'` keeps only the counter (a plain `grep seq`
also matches the `<sequence ...>` lines). `PYTHONUNBUFFERED=1` is needed because `ros2 topic echo`
is a Python program: when its output goes into a pipe instead of the screen, Python holds the lines
back and prints them in bursts about every 20 s. Nothing appears until the bag starts.

### 5. Terminal 3: play the bag

```bash
ros2 bag play -r 0.25 ~/Documents/Uni/thesis/bags/2026-10-19_line_01 --topics /utlidar/cloud /sportmodestate
```

`-r 0.25` plays at a quarter of the speed, so the laptop always keeps up and the result is the same
every time. It returns to the prompt after about 85 s.

While it plays:

- Terminal 1 prints `First scan: frame_id=camera_init, ...` once, then every 2 s
  `Voxels <total>, added <n> points from cloud`. The total only grows.
- Terminal 2 prints `seq: 1`, `seq: 2`, `seq: 3`, ... with no number skipped.

### 6. Stop and save

When the bag has finished, press Ctrl-C in terminal 2, then in terminal 1. accumulator saves on the
way out and terminal 1 prints:

```
[accumulator]: saved 41224 points and 297 poses to /home/nick/Documents/Uni/thesis/maps/2026-10-19T14:35:23
```

If that folder already exists from an earlier replay, the new one is `..._1`. Point-LIO ends with
`terminate called without an active exception` and launch reports `process has died`: that is
Point-LIO's known exit flaw (see [docs/mapping_stack.md](../../docs/mapping_stack.md), step 5), not
accumulator.

### 7. Check the result

In terminal 3, with the folder from step 6:

```bash
RUN=~/Documents/Uni/thesis/maps/2026-10-19T14:35:23
grep POINTS $RUN/map.pcd
wc -l < $RUN/trajectory.tum
tail -1 $RUN/trajectory.tum
```

What a correct run gives (measured on 2026-12-11, body IMU, calibration from
`2026-10-19_calibration_03`, `range_offset` 0.128):

| Check | Expected | Why it matters |
|---|---|---|
| `POINTS` in `map.pcd` | about 41,200 | one point per 5 cm cube of the walk |
| lines in `trajectory.tum` | 297 | one pose per scan Point-LIO processed |
| last line, 2nd column (x) | about 5.33 | Point-LIO's end of the walk; the tape says 5.40 m |
| last `seq` in terminal 2 | about 150 | depends on timing; only the gaps matter |

If `POINTS` is about 18,700 and x is about 7.36, Point-LIO ran with the old 0.5 filter size: check
`filter_size_surf` and `filter_size_map` in `stack_bringup/config/point_lio.yaml` (must be 0.1),
rebuild, and run again.

### 8. Optional: look at the map

Open `$RUN/map.pcd` in a PCD viewer, for example CloudCompare. Walls must be thin and straight, not
doubled.

## When something goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| Ctrl-C logs `map is empty, nothing saved` | no scan arrived | is Point-LIO running? `ros2 topic hz /cloud_registered` while the bag plays |
| terminal 2 prints nothing | the bag is not playing, or the terminals use different `ROS_DOMAIN_ID` / RMW | check the exports in all terminals |
| `Frame ID mismatch: expected camera_init, got ...` | something else publishes on `/cloud_registered` | find it with `ros2 topic info -v /cloud_registered` |
| `cloud dropped: no pose with its stamp` | a pose never came, or poses lag more than 10 scans | `ros2 topic hz /aft_mapped_to_init` must match `/cloud_registered` |
| `ros2 node list` shows nodes that you stopped | the ROS 2 daemon remembers old nodes | `ros2 node list --no-daemon`, or `ros2 daemon stop` |
