# calibration

Before every mapping session the Go2 stands still for 30 s at the spot where the map starts. This
program listens to the lidar and the body IMU while it stands there. It measures how the lidar sits
on the body, how far off the body IMU reads and how much too long the lidar measures every distance.
It writes the result as a ROS 2 parameter file for `go2_preprocessor`. If one check fails it writes
nothing, so a bad calibration cannot reach the map. It never sends a command to the robot.

`tools/mapping/map.sh` refuses a calibration older than 15 minutes: the range offset belongs to the
floor under the robot, and the gyroscope bias drifts.

Nothing about the frames is typed into the code: every rotation is measured from data and every
result is checked. That is the difference from CMU's `calibrate_imu`, which keeps its robot's lidar
rotation in the code and only measures bias and leak inside it; on our firmware that rotation is
wrong by about 25 deg and CMU's method cannot see it.

## What it measures

All from the still robot.

| Result | From | In the file | Check (default limit) |
|---|---|---|---|
| `lidar_to_body` (rotation, translation) | `/utlidar/cloud` against its copy `/utlidar/cloud_base` | yes | matched points (at least 1000), fit error rms (at most 1 mm) |
| `range_offset` | how the flat floor bends into a bowl (every range a constant too long) | yes | none yet |
| `body_imu.gyro_bias` | body gyroscope of `/sportmodestate` | yes | stillness: gyroscope std (at most 0.02 rad/s) |
| `body_imu.accel_scale` | 9.81 over the length of the still body accelerometer reading | yes | at most 0.1 away from 1 |
| floor against gravity | the floor normal after `lidar_to_body`, against the still body accelerometer | no | at most 1.1 deg |
| stance tilt | the floor normal after `lidar_to_body`, against body +z | no | none, report only |

The lidar's own IMU (`/utlidar/imu`) is not read: `go2_preprocessor` feeds Point-LIO the body IMU
only, and the lidar accelerometer is synthetic.

If a check fails, the report shows FAIL and **no file is written**.

## Floor against gravity

The one check that `lidar_to_body` is right.

- `lidar_to_body` is the firmware's own transform: the fit copies it from `/utlidar/cloud_base`, so
  its 0.000 mm error only says the copy is exact. A wrong firmware transform would be copied too.
- The independent check: the floor the lidar sees, against the gravity the body IMU feels. Both
  arrows point up (the floor normal towards the lidar, the still accelerometer reads the floor
  pushing back), so on a flat floor with a right mount they are parallel.
- Point-LIO treats the cloud and the IMU as one frame and levels the map by this gravity. So the
  angle is also the tilt the map floor starts with.

```mermaid
flowchart TB
  floor_points["floor points, lidar frame"] -->|find_floor| normal["floor normal"]
  normal -->|"lidar_to_body.rotation"| floor_up["floor up, body frame"]
  imu["/sportmodestate, still"] -->|mean| gravity["gravity, body frame"]
  floor_up --> angle["angle between them"]
  gravity --> angle
  angle -->|"at most 1.1 deg"| check["check: floor against gravity"]
  floor_up -->|"against +z"| stance["stance tilt: report only"]
```

**Why not against +z.** Body +z moves with the robot. Every time it stands up it leans a little
differently, and the floor seen from the body leans with it. Point-LIO never sees that lean: it
turns the whole map so gravity points down. Real numbers, `2026-10-19_calibration_03`:

| Angle | Value |
|---|---|
| stance tilt (floor against +z) | 1.02 deg |
| gravity against +z (accelerometer mean (-0.146, -0.133, 9.444)) | 1.20 deg |
| floor against gravity | **0.53 deg** |

The last one is the angle between the two arrows, not 1.20 - 1.02: the two leans point in different
directions.

The number goes to no other program. vCortex finds the floor of the finished map on its own, which
also holds what happens during the walk.

### How the floor is found

Two things make a plain fit unreliable on the L1, and each has its own fix.

| Trouble | What it does | Fix |
|---|---|---|
| The floor noise (26 mm) is close to the RANSAC tolerance (30 mm) | A refit inside the tolerance keeps whatever tilt the random first guess had | Refit 10 times with a wider band, 80 mm: the whole floor comes in even from a tilted guess |
| `range_offset` bends the flat floor into a bowl, and the lidar sees only the front of it | The plane through a lopsided bowl tilts, and the offset measured along that tilt is short | Take the offset out of the points, find the floor again, measure the offset again; 10 rounds |

```mermaid
flowchart TB
  raw["floor points, raw"] -->|"RANSAC, then 10 refits in 80 mm"| bowl["bowl plane"]
  bowl -->|fit_range_offset| offset["range_offset"]
  offset -->|"shorten every point by it"| flat_points["flat floor points"]
  flat_points -->|"RANSAC, then 10 refits in 80 mm"| flat["flat floor"]
  flat -->|"next round, 10 in all"| offset
  flat --> up["floor up: its normal after lidar_to_body"]
```

What each fix bought, real, on `2026-11-30_calibration_02`:

| Floor found | Floor against gravity |
|---|---|
| one refit inside 30 mm, six random seeds | 0.65 to 1.54 deg |
| refits in 80 mm, bowl left in, six seeds | 0.27 to 0.57 deg |
| refits in 80 mm, bowl taken out, six seeds | 0.50 to 0.61 deg |

The robot computed 1.21 deg live on that bag and refused it; with both fixes it gives 0.50 deg, the
same as the run before it on the same spot.

The synthetic test of the bowl: offset 0.12 m, floor seen only ahead. Without the rounds the plane
tilts 0.99 deg and the offset reads 0.074 m; with them, under 0.01 deg and 0.1200 m.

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
at 50 Hz, so a bag recorded alongside can be replayed later with `bag:=`.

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
| `limits.min_matched_points` | 1000 | lidar points paired with their copy |
| `limits.max_mount_error_mm` | 1.0 | `lidar_to_body` fit error rms |
| `limits.max_floor_gravity_tilt_deg` | 1.1 | floor against gravity |
| `limits.max_still_noise` | 0.02 | stillness: largest std of the body gyroscope, rad/s |
| `limits.max_accel_scale_error` | 0.1 | how far `accel_scale` may be from 1 |

## Output

The report, real, from `2026-10-19_calibration_03`:

```
lidar_to_body: 100 scans, 155623 matched points, error rms 0.000 mm, max 0.002 mm
floor: stance tilt 1.02 deg, against gravity 0.53 deg, lidar 0.324 m above it
range_offset: 0.101 m (every lidar range reads this much too long), fit residual 24.1 mm over 317867 floor points
body_imu gyro_bias: 8920 samples, mean [-0.009673, 0.010801, -0.004089] rad/s, noise std [0.010414, 0.008681, 0.006510] rad/s
body_imu accel: mean [-0.146, -0.133, 9.444] m/s^2, |a| 9.447, accel_scale 1.0385
checks:
  PASS stillness (body gyroscope std), rad/s: 0.0104144 (at most 0.02)
  PASS body accel_scale error: 0.0384726 (at most 0.1)
  PASS matched lidar points: 155623 (at least 1000)
  PASS lidar_to_body error rms, mm: 0.000165 (at most 1)
  PASS floor against gravity, deg: 0.526255 (at most 1.1)
```

The file holds the same lines as comments, then:

```yaml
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
`go2_preprocessor` moves every lidar point `range_offset` back towards the lidar, before
`lidar_to_body`; a point closer than the offset is dropped.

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
`SportModeState` lacks the `PathPoint[10]` tail of the robot's, which does not matter: the IMU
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

2026-10-13, the `calib` and `standstill` bags merged into one bag with phase messages:
`lidar_to_body` = R_y(165 deg) R_z(-123 deg), t = (0.282, 0, 0), error rms 0.000 mm;
`range_offset` 0.110 m with the lidar 0.330 m above the floor.

Six calibration bags, all run on 2026-11-30 with the code above. The 2026-11-30 ones: 01 and 02 on
one spot (A), the robot sat down and stood up in between; 03 on another spot (B) of the same room.

| Bag | Stance tilt | Floor against gravity | `range_offset` | Stillness, rad/s | `accel_scale` | Result |
|---|---|---|---|---|---|---|
| `2026-10-19_calibration_01` | 1.78 deg | 0.58 deg | 0.091 m | 0.008 | 1.0420 | PASS |
| `2026-10-19_calibration_02` | 2.09 deg | 0.34 deg | 0.090 m | 0.077 | 1.0394 | FAIL: stillness |
| `2026-10-19_calibration_03` | 1.02 deg | 0.53 deg | 0.101 m | 0.010 | 1.0385 | PASS |
| `2026-11-30_calibration_01`, A | 1.15 deg | 0.50 deg | 0.082 m | 0.009 | 1.0411 | PASS |
| `2026-11-30_calibration_02`, A | 1.14 deg | 0.50 deg | 0.085 m | 0.009 | 1.0402 | PASS |
| `2026-11-30_calibration_03`, B | 1.20 deg | 0.69 deg | 0.093 m | 0.008 | 1.0398 | PASS |

- Floor against gravity stays at 0.34 to 0.69 deg whatever the stance tilt: the mount is fine, and
  the 1.1 deg limit has about 0.4 deg of margin.
- Spot A gives 0.50 deg twice; spot B 0.69 deg. The 0.19 deg between them is the floor itself.
- Gyro bias about (-0.010, 0.011, -0.004) rad/s in all six.

## Limits

- The floor comes from a random sample of 40000 points. Different seeds on one bag agree within
  about 0.1 deg, and a live run can differ from its bag by as much, since the two keep slightly
  different scans.
- `range_offset` assumes one constant offset for every range. It reads 0.082 to 0.101 m on the bags
  above; over the floor within 1.6 m only, an earlier analysis gave 0.128 m, so the offset may
  change with range. Check it against a wall at several taped distances before relying on it.
- The bag source needs `/calibration/phase`. Bags recorded without it (the old calib and standstill
  bags, the mapping bags) cannot be calibrated as they are; mapping bags also lack
  `/utlidar/cloud_base`.

## Code

| File | Does | ROS |
|---|---|---|
| `buffer` | `CalibrationBuffer`: samples of the still phase, scans matched with their copy | no |
| `fitting` | Kabsch rigid fit (points), angle between two rotations | no |
| `floor` | RANSAC floor plane with repeated least-squares refits, range offset, angle between two directions | no |
| `imu_fit` | mean and std of 3D samples | no |
| `calibrate` | the whole calibration: floor and range offset in rounds, then the checks | no |
| `report` | the report lines and the parameter file | no |
| `messages` | topic names, message conversions | yes |
| `bag_source` | `read_bag()`: a bag into the buffer | yes |
| `live_source` | `run_live()`: records the still robot into the buffer | yes |
| `main` | settings, the linear flow | yes |

The ROS-free files form `calibration_core`, the others `calibration_ros`; the executable and
the tests link them.
