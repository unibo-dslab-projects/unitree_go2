# Mapping session scripts

The two commands of a mapping session on the robot. Both run on the robot computer, from the
repository clone, inside tmux so a Wi-Fi drop does not kill them:

```bash
ssh go2
tmux new -s map
~/unitree_go2/tools/mapping/calibration.sh     # 1. the robot stands still for about 30 s
~/unitree_go2/tools/mapping/map.sh             # 2. walk; Ctrl-C stops and saves the map
```

| Script | Does | Writes |
|---|---|---|
| `calibration.sh` | runs [calibration](../../src/calibration/README.md) live, records its raw data | `~/calibration/<date>_calibration_NN.yaml`, the link `~/calibration/current.yaml`, the bag `~/bags/<date>_calibration_NN` |
| `map.sh [--bag]` | runs `stack.launch.py` (preprocessor, Point-LIO, accumulator, and vcortex_bridge when `BACKEND_HOST` is set) with `current.yaml` until Ctrl-C | `~/maps/<time of the first scan, UTC>/map.pcd` and `trajectory.tum`; with `--bag` also `~/bags/<date>_map_NN` |
| `common.sh` | (sourced) the shared checks | |

The two run one after the other and share one file: `current.yaml`. Calibrate at the spot where the
map starts, right before mapping: the body gyroscope bias drifts. `map.sh` refuses a calibration more than 15 minutes old.

Example: calibrated at 10:00, `map.sh` at 10:10 starts (10 min old); at 11:00 it refuses (60 min
old). After a reboot the robot clock falls back to late September, so a calibration made before the
reboot looks like it is from the future: `map.sh` refuses that too.

## Before the first session

The workspace must be built on the robot, with Point-LIO:

```bash
cd ~/unitree_go2
source ~/unitree_ros2/setup.sh
vcs import src < go2.repos
colcon build --packages-up-to stack_bringup calibration
```

The scripts source `~/unitree_ros2/setup.sh` and `install/setup.bash` themselves.

Our packages build as `Release` (`-O3`) when no build type is given: at CMake's default `-O0`
the preprocessor needs 3.3 ms per cloud instead of 0.05 ms. For a debug build, pass
`--cmake-args -DCMAKE_BUILD_TYPE=Debug`.

## calibration.sh

1. Checks the lidar and body topics, that no calibration or mapping runs already, the clock (the
   date names the files) and the free disk.
2. Waits for Enter, then records the bag and runs the calibration. Stand the robot up with the
   remote first and step away: it must stand still for about 30 s. Nothing moves; Ctrl-C cancels.
3. Every check passes: the new file is written and `current.yaml` points to it. A check fails, or
   Ctrl-C: no file, `current.yaml` keeps pointing to the old one, and the bag is kept to run the
   calibration again offline (`-p bag:=<bag folder>` on the laptop).
4. Prints the commands to copy the file and the bag to the laptop.

It takes no arguments.

## map.sh

1. Checks that `current.yaml` exists and is at most 15 minutes old, that nothing runs already, the topics, the `/utlidar/cloud`
   rate (about 15.4 Hz) and the free disk.
2. Waits for Enter with the robot standing still, starts the stack, and prints KEEP THE ROBOT STILL
   for the first 10 s: launch takes about 3 s, then Point-LIO measures gravity and builds its first
   map from the next seconds.
3. Prints GO. Walk. To stop: keep still 2 s, then press Ctrl-C once and wait for the summary.
4. accumulator saves the map on the way out. The script prints the folder, the number of points,
   how far from the start the path ends (the drift, for a walk that ends on its start mark) and the
   command to copy the folder to the laptop.

`--bag` also records `/utlidar/cloud` and `/sportmodestate` (about 110 MiB a minute), so the same
walk can be replayed on the laptop with other settings.

Point-LIO ends with `terminate called without an active exception` and `process has died`. That is
a known flaw of its exit, after the map is saved.

### Live view in vCortex

Set `BACKEND_HOST` to the laptop running vCortex, and `map.sh` also starts `vcortex_bridge`. It
sends the map to vCortex while you walk, with the cube size that `accumulator` uses:

```bash
export VCORTEX_INGEST_TOKEN=...   # the value in vCortex's .env
BACKEND_HOST=192.168.5.112 ~/unitree_go2/tools/mapping/map.sh
```

The token is required: 32 or more letters and digits, the same on both sides. Make one with
`openssl rand -hex 16`. Without it `map.sh` stops before mapping. Look for
`sent map: N voxels of 0.050 m` in the output. Empty `BACKEND_HOST`: no bridge, no token needed.

The bridge remembers the laptop's certificate at the first connection. If the log says `REFUSED` after
you made a new certificate or changed laptop, delete `~/.vcortex/backend.sha256` on the robot.

## Overrides

| Variable | Default |
|---|---|
| `ROS_SETUP` | `~/unitree_ros2/setup.sh` |
| `WS_SETUP` | `install/setup.bash` at the repository root |
| `CALIBRATION_DIR` | `~/calibration` |
| `BAG_DIR` | `~/bags` |
| `MAP_DIR` | `~/maps` |
| `BACKEND_HOST` | empty: no `vcortex_bridge` |
| `VCORTEX_INGEST_TOKEN` | none, required with `BACKEND_HOST` |

## Tested

On the laptop, 2026-10-28, in the `foxy` container with `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77`,
bags played in place of the robot:

- `calibration.sh` with `2026-10-19_calibration_03`: every check passed, `current.yaml` moved to the
  new file, the bag has `metadata.yaml`. Stopped with Ctrl-C after 20 s: no file, `current.yaml`
  unchanged, the bag kept.
- `map.sh --bag` with `2026-10-19_line_01` at `-r 0.25`: Ctrl-C saved 44729 points and 297 poses,
  path end 5.34 m from the start (tape 5.40 m), the bag has `metadata.yaml`.

Not yet run on the robot.
