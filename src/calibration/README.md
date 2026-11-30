# calibration

Measures how the L1 lidar sits on a Unitree Go2, how far off the body IMU reads and how much too long
the lidar measures, and writes the result as a ROS 2 parameter file for `go2_preprocessor`. The
robot stands still for 30 s; nothing moves. Run it before every mapping session, at the spot where
the map starts: `tools/mapping/map.sh` refuses a calibration older than 15 minutes.

Nothing about the frames is written in the code: every rotation is measured from data and every
result is checked. That is the difference from CMU's `calibrate_imu`, which keeps its robot's lidar
rotation in the code and only measures bias and leak inside it; on our firmware that rotation is
wrong by about 25 deg and CMU's method cannot see it.

## What it measures

All from the still robot.

| Result | From | Check (default limit) |
|---|---|---|
| `lidar_to_body` (rotation, translation) | `/utlidar/cloud` against its copy `/utlidar/cloud_base` | matched points (at least 1000), fit error rms (at most 1 mm) |
| floor tilt | the floor in the raw cloud, turned by `lidar_to_body` | at most 2 deg |
| `range_offset` | how the flat floor bends into a bowl (every range a constant too long) | reported, no limit |
| `body_imu.gyro_bias` | body gyroscope of `/sportmodestate` | stillness: gyroscope std (at most 0.02 rad/s) |
| `body_imu.accel_scale` | 9.81 over the length of the still body accelerometer reading | at most 0.1 away from 1 |
| body gravity direction | still body accelerometer against +z | at most 5 deg |

The lidar's own IMU (`/utlidar/imu`) is not read: `go2_preprocessor` feeds Point-LIO the body IMU
only, and the lidar accelerometer is synthetic.

If a check fails, the report shows FAIL and **no file is written**.

## How it works

```
       live: records the still robot          bag: replays a recorded bag
                 run_live()                        read_bag()
                      \                              /
                       set_phase / add_body_imu / add_scan
                                     |
                              CalibrationBuffer   (keeps the samples of the still phase)
                                     |
                               calibrate()  ->  checks  ->  calibration.yaml
```

`main` is one linear flow: read the settings, fill the buffer from one of the two sources,
calibrate, print the report, write the file if every check passed. The two sources make the same
calls on the buffer, so the calibration never knows where its data came from.

The live run waits up to 5 s for every sensor topic (phase `waiting`), records `still_s` seconds
(phase `still`), then ends (phase `stopping`). It publishes the phase name on `/calibration/phase`
at 50 Hz, so a bag recorded alongside can be replayed later with `bag:=`. It sends no command to the
robot.

## Run

`tools/mapping/calibration.sh` does all of this section in one command: it records the bag, runs
the calibration and points `~/calibration/current.yaml` at the result for `map.sh`
([tools/mapping](../../tools/mapping/README.md)). By hand:

On the robot, standing on a flat floor (stand it up with the remote first):

```bash
source ~/unitree_ros2/setup.sh
source ~/unitree_go2/install/setup.bash
ros2 run calibration calibration
```

It prints the report and writes `calibration.yaml` in the current folder. To keep the raw data as
well, record alongside in a second terminal and stop it after the run:

```bash
ros2 bag record -o ~/bags/$(date +%F)_calibration_01 \
    /utlidar/cloud /utlidar/cloud_base /sportmodestate /calibration/phase
```

From such a bag, on the robot or the laptop:

```bash
ros2 run calibration calibration --ros-args -p bag:=<bag folder> -p output:=<file>
```

Load the result in `go2_preprocessor` with `--ros-args --params-file calibration.yaml` (or
`parameters=[...]` in a launch file).

## Parameters

All are ROS parameters (`-p name:=value`, or `--params-file`); the defaults suit any Go2 with the L1.

| Parameter | Default | Meaning |
|---|---|---|
| `bag` | empty | empty: live run; a bag folder: calibrate from it |
| `output` | `calibration.yaml` | the file written |
| `node_name` | `go2_preprocessor` | the node the parameter file is for |
| `max_scans` | 100 | matched scans kept for the lidar mount |
| `still_s` | 30 | live only: seconds of the still phase (10 to 300) |
| `topics.cloud`, `topics.cloud_base` | `/utlidar/...` | lidar cloud, its body-frame copy |
| `topics.body_state`, `topics.phase` | `/sportmodestate`, `/calibration/phase` | body IMU, phase name |
| `limits.*` | see the table above | `min_matched_points`, `max_mount_error_mm`, `max_floor_tilt_deg`, `max_still_noise`, `max_accel_scale_error`, `max_body_tilt_deg` |

## Output

```yaml
# Go2 calibration for go2_preprocessor, written by calibration on <date>
# from <bag or "a live run">.
# ... the report and the checks, as comments ...
go2_preprocessor:
  ros__parameters:
    lidar_to_body:
      rotation: [9 values, row-major]
      translation: [x, y, z]
    body_imu:
      gyro_bias: {x, y, z}
      accel_scale: <about 1.04>
    range_offset: <metres>
```

Convention: `p_body = R * p_sensor + t`, body frame x forward, y left, z up. `body_imu` needs no
rotation: the `/sportmodestate` IMU already uses the body axes. `accel_scale` is a scale and not a
bias because standing still shows only the reading along gravity, where the two look the same.
`go2_preprocessor` moves every lidar point that far back towards the lidar, before `lidar_to_body`;
a point closer than the offset is dropped.

## Build

The package needs Unitree's `unitree_go` messages. On the robot they come with `~/unitree_ros2`:

```bash
cd ~/unitree_go2
source ~/unitree_ros2/setup.sh
colcon build --packages-select calibration
```

Laptop (foxy container), once: `sudo apt install ros-foxy-rosidl-generator-dds-idl`, clone
`https://github.com/unitreerobotics/unitree_ros2` and build only the messages
(`cd unitree_ros2/cyclonedds_ws && colcon build --packages-select unitree_api unitree_go`), then
source `cyclonedds_ws/install/local_setup.bash` after `/opt/ros/foxy/setup.bash`. The public
`SportModeState` lacks the `PathPoint[10]` tail of the robot's, which does not matter: the gyroscope
comes before it.

## Tests

```bash
colcon build --packages-select calibration
colcon test --packages-select calibration && colcon test-result --verbose
```

Unit tests cover every ROS-free part (buffer, fits, floor and range offset, checks, report), the
message conversions, and the bag source on bags written by the test. The live source has no unit
test.

## Results on our Go2

2026-10-13, the `calib` and `standstill` bags merged into one bag with phase messages, in bag mode
(all checks PASS):

- `lidar_to_body` = R_y(165 deg) R_z(-123 deg), t = (0.282, 0, 0), error rms 0.000 mm;
  floor tilt 0.82 deg.
- `range_offset` 0.110 m with the lidar 0.330 m above the floor.

The body IMU, measured on the three 2026-10-19 calibration bags: `accel_scale` 1.0385 to 1.0420
(the still accelerometer reads 9.41 to 9.45 m/s^2), gravity 1.2 to 2.2 deg from +z, gyro bias about
(-0.010, 0.011, -0.004) rad/s. Only `calibration_03` passes every check; the other two fail the
floor tilt (2.05 and 2.83 deg), and `calibration_02` also the stillness.

## Limits

- `range_offset` assumes one constant offset for every range. Over all floor points it gives 0.110 m;
  over the floor within 1.6 m only, an earlier analysis gave 0.128 m, so the offset may change with
  range. Check it against a wall at several taped distances before relying on it.
- The bag source needs `/calibration/phase`; bags recorded without it (the old calib and standstill
  bags) must be merged with phase messages first.
- The lidar mount comes from the firmware's own `/utlidar/cloud_base`, so it is the firmware's value
  rather than an independent measurement; the floor tilt is the independent check.
- The floor tilt is measured against +z of the body, so it changes with how the robot stands (0.26
  and 1.68 deg on the same robot).

## Code

| File | Does | ROS |
|---|---|---|
| `buffer` | `CalibrationBuffer`: samples of the still phase, scans matched with their copy | no |
| `fitting` | Kabsch rigid fit (points) | no |
| `floor` | RANSAC floor plane with a least-squares refit, tilt from +z, range offset | no |
| `imu_fit` | mean and std of 3D samples | no |
| `calibrate` | the whole calibration and its checks | no |
| `report` | the report lines and the parameter file | no |
| `messages` | topic names, message conversions | yes |
| `bag_source` | `read_bag()`: a bag into the buffer | yes |
| `live_source` | `run_live()`: records the still robot into the buffer | yes |
| `main` | settings, the linear flow | yes |

The ROS-free files form `calibration_core`, the others `calibration_ros`; the executable and
the tests link them.
