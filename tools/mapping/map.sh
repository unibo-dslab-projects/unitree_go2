#!/usr/bin/env bash
# Maps live with the calibration from calibration.sh, made at most 15 minutes earlier at the same
# start spot: preprocessor, Point-LIO and accumulator run until Ctrl-C, then accumulator writes
# the map. Run on the robot computer, inside tmux.
#
#   tools/mapping/map.sh          map until Ctrl-C
#   tools/mapping/map.sh --bag    also record the raw input to ~/bags/<date>_map_NN, to replay it later
#
# Writes ~/maps/<time of the first scan, UTC>/map.pcd and trajectory.tum.

source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

TOPICS=(/utlidar/cloud /sportmodestate)
# Launch needs about 3 s before Point-LIO reads; it then takes gravity and its first map from the
# next seconds, which must be still.
STILL_SECONDS=10
NEED_MIB=300
# 110 MiB per walking minute measured with cloud and IMU; this leaves room for about 15 minutes
NEED_MIB_WITH_BAG=2000

record_bag=0
case "${1:-}" in
    "") ;;
    --bag) record_bag=1 ;;
    -h | --help)
        sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'
        exit 0
        ;;
    *) die "usage: $(basename "$0") [--bag]" ;;
esac

# Shows when to start walking. Plain lines rather than a status line: the launch output scrolls
# in between.
ticker() {
    info ">>> KEEP THE ROBOT STILL"
    sleep "$STILL_SECONDS"
    info ">>> GO: walk. To stop: keep still 2 s, then press Ctrl-C once and wait"
}

# Points, poses and end position of a saved run. The path starts at 0 0 0, so for a walk that ends
# on its start mark the end distance is the drift. No walked length: the gait sway inflates it
# (6.81 m for the 5.4 m of 2026-10-19_line_01).
summarize() {
    local folder="$1"
    info "map:   $folder/map.pcd, $(awk '/^POINTS/ { print $2; exit }' "$folder/map.pcd") points"
    awk '
        { x = $2; y = $3; z = $4 }
        END { printf "path:  %d poses, ends %.2f m from the start (x %.2f y %.2f z %.2f m)\n", NR, sqrt(x ^ 2 + y ^ 2 + z ^ 2), x, y, z }
    ' "$folder/trajectory.tum"
}

# Without this the robot walks and vCortex stays empty: the refusal is one line lost in the launch output.
[[ -z "${BACKEND_HOST:-}" || "${VCORTEX_INGEST_TOKEN:-}" =~ ^[A-Za-z0-9]{32,}$ ]] ||
    die "set VCORTEX_INGEST_TOKEN to the laptop's value (32 or more letters and digits), or unset BACKEND_HOST"
load_ros
[ -e "$CURRENT_CALIBRATION" ] || die "no $CURRENT_CALIBRATION: run calibration.sh first"
calibration="$(readlink -f "$CURRENT_CALIBRATION")"
# same clock for both times; a negative age means the clock fell back after a reboot.
calibration_age_s=$(($(date +%s) - $(stat -c %Y "$calibration")))
((calibration_age_s >= 0 && calibration_age_s <= MAX_CALIBRATION_AGE_S)) ||
    die "the calibration is $((calibration_age_s / 60)) min old (allowed 0 to $((MAX_CALIBRATION_AGE_S / 60))): run calibration.sh at this start spot"
check_nothing_running
check_topics "${TOPICS[@]}"
check_cloud_rate
if ((record_bag)); then
    check_disk "$BAG_DIR" "$NEED_MIB_WITH_BAG"
    bag="$BAG_DIR/$(next_name map)" || exit 1
fi
check_disk "$MAP_DIR" "$NEED_MIB"

info ""
info "=== mapping ==="
info "Calibration: $calibration ($((calibration_age_s / 60)) min old)"
info "Maps:        $MAP_DIR"
((record_bag)) && info "Bag:         $bag"
read -r -p "Press Enter to start, with the robot standing still (Ctrl-C cancels) " _

# Marks the start, to find the folder accumulator writes on the way out.
started="$(mktemp)"
# Ctrl-C reaches every node; accumulator saves on it. The script survives it to report.
trap ':' INT
((record_bag)) && start_recorder "$bag" "${TOPICS[@]}"
ticker &
ticker_pid=$!
ros2 launch stack_bringup stack.launch.py \
    calibration_file:="$calibration" output_dir:="$MAP_DIR" backend_host:="${BACKEND_HOST:-}"
kill "$ticker_pid" 2>/dev/null
stop_recorder
trap - INT

info ""
folder="$(find "$MAP_DIR" -mindepth 1 -maxdepth 1 -type d -newer "$started" | sort | tail -n 1)"
rm -f "$started"
if [ -z "$folder" ] || [ ! -f "$folder/map.pcd" ]; then
    warn "no map was saved: did Point-LIO send any scan? Look for accumulator's lines in the output above."
    exit 1
fi
summarize "$folder"
info ""
info "Copy to the laptop, outside the container:"
info "  rsync -avP go2:$(from_home "$folder") ~/Documents/Uni/thesis/maps/"
((record_bag)) && info "  tools/bags/fetch.sh $(basename "$bag")"
exit 0
