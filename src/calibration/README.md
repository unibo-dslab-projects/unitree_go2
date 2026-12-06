# calibration

A robot with a lidar and an IMU stands still for about 30 s. This package listens to both sensors in
that time. It measures where the lidar sits on the robot, how far off the IMU reads, and how much too
long the lidar measures every distance. It writes the result as a ROS 2 parameter file for the node
that prepares the lidar and the IMU for mapping (`preprocessor`). If one result fails its check,
it writes nothing, so a bad calibration never reaches a map.

It only listens: it never sends a command to the robot.

How each value is measured is in the documentation: [docs/calibration.qd](../../docs/calibration.qd).

## What it gives

Written to the file:

| Value | Meaning | Unit |
|---|---|---|
| `lidar_to_base_link.rotation`, `.translation` | Where the lidar sits on the robot: `p_base_link = R * p_lidar + t` | 3x3 row-major, metres |
| `body_imu.gyro_bias` | What the body gyroscope reads while still; subtract it | rad/s |
| `body_imu.accel_scale` | Multiply the body accelerometer by it, so the still reading is 9.81 | none |
| `range_offset` | How much too long the lidar measures every distance; shorten every ray by it | metres |

Only in the report, to accept or refuse the file:

| Check | Passes when | Guards |
|---|---|---|
| Stillness | largest std of the body gyroscope at most 0.02 rad/s | `gyro_bias` |
| Accelerometer scale | `accel_scale` at most 0.1 away from 1 | `accel_scale` |
| Matched lidar points | at least 1000 | `lidar_to_base_link` |
| Mount fit error | rms at most 1 mm | `lidar_to_base_link` |
| Floor against gravity | the floor the lidar sees and the gravity the IMU feels at most 1.1 deg apart | `lidar_to_base_link` |

The report also shows the **stance tilt**, how the body leans on the floor. It changes every time
the robot stands up and is never a check.

## When to run it

- Before every mapping session, at the spot where the map starts: the range offset belongs to the
  floor there, and the gyroscope bias drifts. `tools/mapping/map.sh` refuses a calibration older
  than 15 minutes.
- The robot stands on a flat floor and does not move. Stand it up yourself first.

## Input data

Four topics. The names are parameters; the defaults are below.

| Topic | Type | Frame | What it gives |
|---|---|---|---|
| `/utlidar/cloud` | `sensor_msgs/PointCloud2` | lidar | the raw scans, with the floor under the robot |
| `/utlidar/cloud_base` | `sensor_msgs/PointCloud2` | `base_link` | the same scans, copied into the `base_link` frame by the lidar driver, same stamp |
| `/sportmodestate` | `unitree_go/msg/SportModeState` | `base_link` | `imu_state`: gyroscope and accelerometer in `base_link` axes |
| `/calibration/phase` | `std_msgs/String` | - | published by the live run (`waiting`, `still`, `stopping`); needed in a bag |

- Both clouds need the point fields `x y z intensity time` (float) and `ring` (uint16). A point
  of one cloud is paired with its copy in the other by `time`, `intensity` and `ring`.
- The floor must lie 0.2 to 0.7 m below the lidar.
- Only data from the `still` phase is used, and at most `max_scans` (100) matched scans.

## Run

**Easiest, on the robot:** `tools/mapping/calibration.sh`. It records a bag, runs the calibration
and points `~/calibration/current.yaml` at the result for `map.sh`
([tools/mapping](../../tools/mapping/README.md)).

**By hand, live:**

```bash
source ~/unitree_ros2/setup.sh
source ~/unitree_go2/install/setup.bash
ros2 run calibration calibration
```

It prints the report and writes `calibration.yaml` in the current folder. To keep the raw data,
record in a second terminal and stop it after the run:

```bash
ros2 bag record -o ~/bags/$(date +%F)_calibration_01 \
    /utlidar/cloud /utlidar/cloud_base /sportmodestate /calibration/phase
```

**From a bag**, on the robot or a laptop:

```bash
ros2 run calibration calibration --ros-args -p bag:=<bag folder> -p output:=<file>
```

**Use the result:** `--ros-args --params-file calibration.yaml` on `preprocessor`, or
`parameters=[...]` in a launch file.

Exit code 0 when the file was written, 1 otherwise (a check failed, data missing, a topic silent).

## Parameters

All are ROS parameters (`-p name:=value`, or `--params-file`).

| Parameter | Default | Meaning |
|---|---|---|
| `bag` | empty | empty: live run; a bag folder: calibrate from it |
| `output` | `calibration.yaml` | the file written |
| `node_name` | `preprocessor` | the node the file is for (its top-level key) |
| `max_scans` | 100 | matched scans kept |
| `still_s` | 30 | live only: seconds of the still phase (10 to 300) |
| `topics.cloud`, `topics.cloud_base` | `/utlidar/cloud`, `/utlidar/cloud_base` | lidar cloud, its `base_link`-frame copy |
| `topics.body_state`, `topics.phase` | `/sportmodestate`, `/calibration/phase` | body IMU, phase name |
| `limits.min_matched_points` | 1000 | see the checks above |
| `limits.max_mount_error_mm` | 1.0 | |
| `limits.max_floor_gravity_tilt_deg` | 1.1 | |
| `limits.max_still_noise` | 0.02 | |
| `limits.max_accel_scale_error` | 0.1 | |

## Output

A real file, from a 30 s recording. The report sits on top as comments, then the parameters:

```yaml
# Calibration for preprocessor, written by calibration on 2026-11-30 17:49:16 CET
# from bags/2026-10-19_calibration_03.
# Convention: p_base_link = R * p_sensor + t, R row-major. Body frame: x forward, y left, z up.
# body_imu is the IMU of /sportmodestate, already in `base_link` axes.
#
# lidar_to_base_link: 100 scans, 155623 matched points, error rms 0.000 mm, max 0.002 mm
# floor: stance tilt 1.02 deg, against gravity 0.53 deg, lidar 0.324 m above it
# range_offset: 0.101 m (every lidar range reads this much too long), fit residual 24.1 mm over 317867 floor points
# body_imu gyro_bias: 8920 samples, mean [-0.009673, 0.010801, -0.004089] rad/s, noise std [0.010414, 0.008681, 0.006510] rad/s
# body_imu accel: mean [-0.146, -0.133, 9.444] m/s^2, |a| 9.447, accel_scale 1.0385
# checks:
#   PASS stillness (body gyroscope std), rad/s: 0.0104144 (at most 0.02)
#   PASS body accel_scale error: 0.0384726 (at most 0.1)
#   PASS matched lidar points: 155623 (at least 1000)
#   PASS lidar_to_base_link error rms, mm: 0.000165 (at most 1)
#   PASS floor against gravity, deg: 0.526255 (at most 1.1)
preprocessor:
  ros__parameters:
    lidar_to_base_link:
      rotation: [0.526113914, -0.810135808, 0.258619648, -0.838668165, -0.544642735, 0.000001580, 0.140854032, -0.216896897, -0.965979233]
      translation: [0.282160, 0.000000, -0.000000]
    body_imu:
      gyro_bias:
        x: -0.009672648
        y: 0.010800968
        z: -0.004088728
      accel_scale: 1.038473
    range_offset: 0.1007
```

Body frame: x forward, y left, z up. Numbers always carry a decimal point and never an exponent, so
the ROS parameter reader takes them all as doubles.

## Build and test

Needs the `unitree_go` messages (on the robot: `source ~/unitree_ros2/setup.sh` first).

```bash
colcon build --packages-select calibration
colcon test --packages-select calibration && colcon test-result --verbose
```

On a laptop without `~/unitree_ros2`: `sudo apt install ros-foxy-rosidl-generator-dds-idl`, clone
`https://github.com/unitreerobotics/unitree_ros2`, build only `unitree_api unitree_go` in
`cyclonedds_ws`, and source its `install/local_setup.bash` after `/opt/ros/foxy/setup.bash`.
