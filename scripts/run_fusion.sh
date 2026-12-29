#!/usr/bin/env bash
set -eo pipefail
out=$1
bag=$2
run=$3
start=$4
duration=$5
shift 5
root=$(cd "$(dirname "$0")/.." && pwd)
if [[ ! -f /.dockerenv ]]; then
    exec docker run --rm --init --shm-size=1g --name "slam-ndt-${out##*/}" \
        -v "$root:/repo:ro" -v "$run:$run:ro" -v "$bag:$bag:ro" -v "$out:$out:rw" \
        -v localization-cpp-humble:/ws:ro -e TEST_OUTAGE -e PLAY_RATE \
        --entrypoint bash "${FUSION_IMAGE:-adtoolbox/autoware-humble:local}" \
        /repo/scripts/run_fusion.sh "$out" "$bag" "$run" "$start" "$duration" "$@"
fi
[[ ! -e "$out/ready" ]] || { echo "请使用新的输出目录"; exit 1; }
ws=/ws
bin=$ws/install/ndt_localization/lib/ndt_localization
source /opt/ros/humble/setup.bash
source "$ws/install/setup.bash"
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT OMP_NUM_THREADS=4
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$root/config/localization_dds.xml"
exec 9>"/tmp/adtoolbox-ndt-$UID.lock"
flock -n 9 || { echo '已有定位任务正在运行'; exit 1; }
topics=("$@")
imu=${topics[${#topics[@]}-2]}
gnss=${topics[${#topics[@]}-1]}
/ws/fusion/prepare /repo/config "$out" "$bag"
if [[ -s "$out/wheel_topic" ]]; then topics+=("$(cat "$out/wheel_topic")"); fi
pids=()
launch() {
    local name=$1
    shift
    "$@" >"$out/$name.log" 2>&1 &
    pids+=("$!")
}
cleanup() {
    if [[ -n ${player:-} ]]; then kill "$player" 2>/dev/null || true; fi
    for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
    local rc=0 result
    for pid in "${pids[@]}"; do
        result=0
        wait "$pid" || result=$?
        if (( result != 0 && result != 143 && result != 130 )); then
            echo "节点 $pid 退出异常 ($result)" >&2
            rc=1
        fi
    done
    if (( rc )); then exit "$rc"; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ros=(--ros-args -r __ns:=/localization -p use_sim_time:=true)
launch frontend "$bin/localization_frontend" "${ros[@]}" --params-file "$out/frontend.yaml" -r "/imu/data:=$imu" -r "/gnss/fix_fixed:=$gnss"
lio=/ws/install/fast_lio/lib/fast_lio/fastlio_mapping
launch fastlio "$lio" "${ros[@]}" --params-file "$out/fastlio.yaml" --params-file "$out/lio_wheel.yaml" -p "common.imu_topic:=$imu" -r /Odometry:=/localization/lio
launch laser /ws/fusion/adapter "$out" "${ros[@]}"
global_args=(--params-file "$out/global.yaml" -p publish_tf:=false)
launch ekf "$(ros2 pkg prefix robot_localization)/lib/robot_localization/ekf_node" "${ros[@]}" "${global_args[@]}" -p disabled_at_startup:=true -r /localization/ndt:=/localization/ndt_fusion -r odometry/filtered:=/localization/ekf -r set_pose:=/localization/reset_pose -r toggle:=/localization/toggle_filter -r enable:=/localization/enable_filter
launch ndt "$bin/ndt_localizer" "${ros[@]}" --params-file "$root/config/ndt_initial_search.yaml" --params-file "$out/ndt.yaml" -p predict_turn_from_ekf:=true -p "map_file:=$run/map/SurfMap.pcd"
fault=()
if [[ -n ${TEST_OUTAGE:-} ]]; then
    read -r begin length <<< "$TEST_OUTAGE"
    launch observer /ws/fusion/receive "$out" "${ros[@]}"
    fault=(--test-outage "$begin" "$length")
fi
launch recorder /ws/fusion/fusion_node "$out" "${fault[@]}" "${ros[@]}"
check_nodes() {
    for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null || { echo "定位节点退出，请查看 $out 中的日志"; exit 1; }; done
}
for ((i=0;i<120;i++)); do
    check_nodes
    [[ -f "$out/stop" ]] && exit 0
    [[ -f "$out/ready" ]] && break
    sleep .5
done
[[ -f "$out/ready" ]] || { echo '定位节点启动超时'; exit 1; }
phase() { echo "$1" >"$out/phase.tmp"; mv "$out/phase.tmp" "$out/phase"; }
if [[ "$duration" == interactive ]]; then
    phase ready
    until [[ -f "$out/play" ]]; do
        [[ -f "$out/stop" ]] && exit 0
        check_nodes
        sleep .2
    done
    [[ ! -f "$out/offset" ]] || start=$(cat "$out/offset")
    rm "$out/play"
fi
phase playing
ros2 bag play "$bag" --remap __ns:=/localization /clock:=/clock --disable-keyboard-controls --delay 1 --start-offset "$start" --rate "${PLAY_RATE:-0.5}" --clock 50 --qos-profile-overrides-path "$out/qos.yaml" --topics "${topics[@]}" >"$out/bag.log" 2>&1 &
player=$!
last_clock=
last_tick=$SECONDS
while kill -0 "$player" 2>/dev/null; do
    [[ -f "$out/stop" ]] && exit 0
    if [[ -f "$out/pause" ]]; then
        timeout 12 ros2 service call /localization/rosbag2_player/pause rosbag2_interfaces/srv/Pause '{}' >/dev/null
        rm "$out/pause"
        phase paused
    elif [[ -f "$out/play" ]]; then
        timeout 12 ros2 service call /localization/rosbag2_player/resume rosbag2_interfaces/srv/Resume '{}' >/dev/null
        rm "$out/play"
        phase playing
    fi
    if [[ $(cat "$out/phase") == paused ]]; then
        last_tick=$SECONDS
    else
        clock=$(cat "$out/clock" 2>/dev/null || true)
        if [[ $duration != interactive && -n $clock ]] &&
            awk -v t="$clock" -v s="$start" -v d="$duration" 'BEGIN {exit !(t >= s+d)}'; then
            kill -INT "$player" || true
            break
        fi
        if [[ "$clock" != "$last_clock" ]]; then
            last_tick=$SECONDS
            last_clock=$clock
        elif (( SECONDS - last_tick > 30 )); then
            echo "bag 播放器运行中，但定位记录器已超过 30 秒未收到 /clock" >&2
            exit 1
        fi
    fi
    for pid in "${pids[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then kill "$player" || true; check_nodes; fi
    done
    sleep .5
done
wait "$player"
sleep 2
check_nodes
