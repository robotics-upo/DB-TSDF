#!/usr/bin/env bash
# Download the paper's two public datasets into /data (or $DATA_DIR).
#   fetch_data.sh mai      MaiCity sequence 01 as a ROS 2 bag + ground truth
#   fetch_data.sh college  Newer College "quad" subset + ground truth
# Same MaiCity archive as scripts/download_test.sh (3.7 GB, the only file the
# dataset site offers); the other links come from SHINE-Mapping's scripts.
set -euo pipefail

DATA_DIR="${DATA_DIR:-/data}"
MAI_URL="https://www.ipb.uni-bonn.de/html/projects/mai_city/mai_city.tar.gz"
MAI_GT_URL="https://uni-bonn.sciebo.de/s/DAMWVCC1Kxkfkyz/download"
NCD_URL="https://uni-bonn.sciebo.de/s/ZKTMubNY9mqbfwN/download"

fetch() { [[ -s "$2" ]] || { curl -fSL -C - -o "$2.part" "$1" && mv "$2.part" "$2"; }; }

fetch_mai() {
    local out="${DATA_DIR}/mai_city" bag
    mkdir -p "${out}"
    fetch "${MAI_GT_URL}" "${out}/gt_map_pc_mai.ply"
    [[ -f "${out}/01/metadata.yaml" ]] && return
    fetch "${MAI_URL}" "${out}/mai_city.tar.gz"
    tar -xzf "${out}/mai_city.tar.gz" -C "${out}" --wildcards "*/bags/*01*.bag"
    bag="$(find "${out}" -name '*01*.bag' | head -n1)"
    rm -rf "${out:?}/01"
    rosbags-convert --src "${bag}" --dst "${out}/01"
    rm -f "${bag}"
}

fetch_college() {
    mkdir -p "${DATA_DIR}/ncd"
    [[ -f "${DATA_DIR}/ncd/.done" ]] && return
    fetch "${NCD_URL}" "${DATA_DIR}/ncd/ncd_example.tar.xz"
    tar -xf "${DATA_DIR}/ncd/ncd_example.tar.xz" -C "${DATA_DIR}/ncd"
    touch "${DATA_DIR}/ncd/.done"
}

for name in "${@:-mai}"; do
    case "${name}" in
        mai) fetch_mai ;;
        college) fetch_college ;;
        *) echo "unknown dataset: ${name}" >&2; exit 2 ;;
    esac
done
