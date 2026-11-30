#!/usr/bin/env bash
# Calibrates the robot and makes the result the calibration map.sh uses.
# Run on the robot computer, inside tmux, at the spot where the map will start. Stand the robot up
# with the remote, then step away: it stands still for about 30 s. Nothing moves.
#
# Writes   ~/calibration/<date>_calibration_NN.yaml   only when every check passes
# Links    ~/calibration/current.yaml to it           only then too; a failed run keeps the old link
# Records  ~/bags/<date>_calibration_NN               always, to run the calibration again offline

source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

TOPICS=(/utlidar/cloud /utlidar/cloud_base /sportmodestate)
# calibration publishes /calibration/phase itself; running it from a bag needs that topic.
BAG_TOPICS=("${TOPICS[@]}" /calibration/phase)
# cloud and cloud_base for about 30 s, about 4 MiB/s, plus margin
NEED_MIB=300

(($# == 0)) || die "usage: $(basename "$0")   (no arguments, see the top of the script)"

load_ros
check_nothing_running
check_topics "${TOPICS[@]}"
check_clock
check_disk "$BAG_DIR" "$NEED_MIB"
mkdir -p "$CALIBRATION_DIR" || die "cannot create $CALIBRATION_DIR"

name="$(next_name calibration)" || exit 1
bag="$BAG_DIR/$name"
output="$CALIBRATION_DIR/$name.yaml"

info ""
info "=== calibration $name ==="
info "Stand the robot up with the remote on a flat floor, at the spot where the map will start."
info "Then step away: it must stand still for about 30 s. Nothing moves. Ctrl-C cancels."
info ""
info "Result: $output"
info "Bag:    $bag"
read -r -p "Press Enter to start (Ctrl-C cancels) " _

# the script survives Ctrl-C to stop the recorder and report.
trap ':' INT
start_recorder "$bag" "${BAG_TOPICS[@]}"
ros2 run calibration calibration --ros-args -p output:="$output"
status=$?
stop_recorder
trap - INT

info ""
if ((status != 0)) || [ ! -f "$output" ]; then
    warn "calibration failed (exit $status): no new file, current.yaml unchanged"
    info "The bag is kept: on the laptop, run calibration on it with -p bag:=<bag folder>."
    exit 1
fi

# Relative target: the folder can be copied elsewhere and the link still works.
ln -sfn "$name.yaml" "$CURRENT_CALIBRATION"
info "current.yaml -> $name.yaml"
info ""
info "Copy to the laptop, outside the container:"
info "  rsync -avP go2:$(from_home "$output") ~/Documents/Uni/thesis/calibration/"
info "  tools/bags/fetch.sh $name"
info "Next, from this spot and within $((MAX_CALIBRATION_AGE_S / 60)) minutes: tools/mapping/map.sh"
