#!/usr/bin/env bash
# calibrate_offset: range offset against distance. The robot lies still, square to a flat wall, at a taped
# distance; one bag per distance, the distance goes into the bag name and notes.txt.
# Run on the robot computer, inside tmux.
#
# Loop: type the distance, the bag starts at once, Ctrl-C stops it. Ctrl-C at the distance
# prompt ends the session.

TYPE=calibrate_offset
TOPICS=(/utlidar/cloud /utlidar/imu /sportmodestate)
OPTIONAL_TOPICS=()
DURATION=manual
MAX_MINUTES=10
INSTRUCTIONS="keep the robot lying still, nobody in front of the lidar; after about 15 s"
MIN_SECONDS=10

source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

write_offset_notes() {
    {
        printf 'bag: %s\n' "$(basename "$BAG_PATH")"
        printf 'type: calibrate_offset\n'
        printf 'started: %s on %s\n' "$START_TIME" "$(hostname)"
        printf 'duration_s: %s\n' "$BAG_SECONDS"
        printf 'topics: %s\n' "${RECORD_TOPICS[*]}"
        printf 'distance_m: %s\n' "$1"
    } >"$BAG_PATH/notes.txt"
}

load_ros
check_not_recording
resolve_topics
check_clock
check_cloud_rate
check_disk
trap 'printf "\nCopy them on the laptop:  tools/bags/fetch.sh '\''%s'\''\n" "$(date +%F)_calibrate_offset_*"' EXIT

while :; do
    info ""
    read -r -p "Taped distance to the wall in metres (Ctrl-C ends the session): " distance_m || break
    if [[ ! "$distance_m" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        warn "not a distance: '$distance_m'"
        continue
    fi
    TYPE="calibrate_offset_${distance_m}m"
    BAG_PATH="$(next_bag_path)" || exit 1
    info "Bag: $BAG_PATH"
    run_recorder
    check_bag
    write_offset_notes "$distance_m"
    if awk -v s="$BAG_SECONDS" -v m="$MIN_SECONDS" 'BEGIN { exit !(s < m) }'; then
        warn "only $BAG_SECONDS s: record this distance again"
    fi
done
