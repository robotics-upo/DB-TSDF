#!/usr/bin/env bash
# Map a dataset with db_tsdf_node, export the mesh, score it as in the paper.
# Usage: run_demo.sh [mai] [college]     (settings: see docker/Dockerfile.demo)
set -eo pipefail

DATA_DIR="${DATA_DIR:-/data}"
RATE="${RATE:-0.2}"
FRAMES="${FRAMES:-0}"
VARIANT="${VARIANT:-main}"
OUT_ROOT="${OUT_DIR:-$(mktemp -d)}"

source /opt/ros/humble/setup.bash
case "${VARIANT}" in
    main)    WS="${HOME}/ros2_ws";    BIN=db_tsdf_node ;;
    paper32) WS="${HOME}/ws_paper32"; BIN=db_tsdf_node ;;
    legacy)  WS="${HOME}/ws_legacy";  BIN=db_tsdf_mapper ;;
    *) echo "unknown VARIANT ${VARIANT}" >&2; exit 2 ;;
esac
source "${WS}/install/setup.bash"
NODE="$(ros2 pkg prefix db_tsdf)/lib/db_tsdf/${BIN}"
if [[ "${VARIANT}" == legacy ]]; then PRESETS=/opt/demo; else PRESETS="$(ros2 pkg prefix --share db_tsdf)/config"; fi

# The presets name the node, so an override has to name it too.
EXTRA=()
for item in ${CONFIG:-}; do EXTRA+=(-p "${BIN}:${item}"); done

NODE_PID=""
stop_node() { [[ -n "${NODE_PID}" ]] && kill -INT "${NODE_PID}" 2>/dev/null && wait "${NODE_PID}" || true; NODE_PID=""; }
trap stop_node EXIT

# wait_log <pattern> <file> <seconds>
wait_log() {
    local i
    for ((i = 0; i < $3; i++)); do
        grep -q "$1" "$2" && return 0
        kill -0 "${NODE_PID}" 2>/dev/null || { echo "[demo] node died"; tail -5 "$2"; return 1; }
        sleep 1
    done
    echo "[demo] timeout waiting for: $1"
    return 1
}

run_one() {
    local ds="$1" out="${OUT_ROOT}/$1" params="${PRESETS}/$1.yaml" frames before now mesh gt
    [[ "${VARIANT}" == legacy ]] && params="${PRESETS}/legacy_${ds}.yaml"
    mkdir -p "${out}"
    echo "[demo] === ${ds} (variant ${VARIANT}) ==="
    # mapper_launch.py always opens RViz, so the node is started directly with
    # the same parameters. It writes mesh.stl to its working directory.
    (cd "${out}" && exec "${NODE}" --ros-args -r "__node:=${BIN}" -p use_sim_time:=true \
        --params-file "${params}" "${EXTRA[@]}") > "${out}/node.log" 2>&1 &
    NODE_PID=$!
    # The grid takes seconds to allocate; a scan queued before its pose is
    # handled then would be discarded.
    wait_log "ready" "${out}/node.log" 180 || return 1
    if [[ "${ds}" == mai ]]; then
        gt="${DATA_DIR}/mai_city/gt_map_pc_mai.ply"
        frames=100
    else
        gt="$(find "${DATA_DIR}/ncd" -name 'ncd_quad_gt_pc.ply' | head -n1)"
        frames=1300
    fi
    [[ "${FRAMES}" -gt 0 ]] && frames="${FRAMES}"

    if [[ "${ds}" == mai && "${VARIANT}" != legacy ]]; then
        # README route: ros2 bag play with poses on /tf. Started paused, so that
        # the first scan is not sent before the node is connected to the player.
        ros2 bag play "${DATA_DIR}/mai_city/01" --rate "${RATE}" --start-paused \
            --disable-keyboard-controls > "${out}/bag.log" 2>&1 &
        local bag_pid=$!
        sleep 8
        ros2 service call /rosbag2_player/resume rosbag2_interfaces/srv/Resume "{}" > /dev/null
        wait "${bag_pid}"
    elif [[ "${ds}" == mai ]]; then
        player.py --dataset mai --data "${DATA_DIR}/mai_city/01" --frames "${FRAMES}" \
            --cloud-topic /velodyne_points --tf-topic /gt/transform || return 1
    else
        player.py --dataset college --data "$(dirname "${gt}")" --frames "${FRAMES}" \
            --cloud-topic /os_cloud_node/points --tf-topic /gt_icp/transform || return 1
    fi

    # Let the queue drain: stop when the frame count is stable for 5 s.
    before=-1
    while now="$(grep -c 'Received frame' "${out}/node.log" || true)"; [[ "${now}" != "${before}" ]]; do
        before="${now}"; sleep 5
    done
    echo "[demo] scans integrated: ${now} of ${frames}"
    grep -oP 'time = \K[0-9.]+' "${out}/node.log" | sort -n | awk \
        '{a[NR]=$1; s+=$1} END {printf "[demo] time per scan: mean %.1f ms, median %.1f ms, max %.1f ms (indicative, shared CPU)\n", s/NR, a[int((NR+1)/2)], a[NR]}'

    if [[ "${SAVE_POINTS:-0}" == 1 ]]; then
        # Occupied surface voxels as points (grid_data.ply), for inspection.
        ros2 service call /save_grid_ply std_srvs/srv/Trigger "{}" > /dev/null
        wait_log "PLY export f\|PLY saved" "${out}/node.log" 600
    fi
    ros2 service call /save_grid_mesh std_srvs/srv/Trigger "{}" > /dev/null
    wait_log "Mesh export f\|Mesh saved\|Failed to extract mesh" "${out}/node.log" 900
    stop_node
    mesh="${out}/mesh.stl"
    [[ -s "${mesh}" ]] || { echo "[demo] no mesh"; return 1; }
    echo "[demo] mesh: $(stat -c %s "${mesh}") bytes, sha256 $(sha256sum "${mesh}" | cut -c1-16)"
    evaluate.py --dataset "${ds}" --mesh "${mesh}" --gt "${gt}" --json "${out}/metrics.json" || return 1
    [[ "${now}" == "${frames}" ]] || { echo "[demo] MISS scans were dropped"; return 1; }
}

STATUS=0
for ds in "${@:-mai}"; do
    if run_one "${ds}"; then echo "[demo] ${ds}: PASS"; else echo "[demo] ${ds}: FAIL"; STATUS=1; fi
    stop_node
done
echo "[demo] outputs in ${OUT_ROOT}"
if [[ "${STATUS}" == 0 ]]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "${STATUS}"
