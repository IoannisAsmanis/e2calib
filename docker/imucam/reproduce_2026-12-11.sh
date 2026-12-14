#!/bin/bash
# Re-run the 2026-12-11 recalibration of the SilkyEvCam 00001095 + VN-100 rig from its two flight-recorder bags:
#
#   docker/imucam/reproduce_2026-12-11.sh DATA_DIR OUT_DIR
#
# DATA_DIR holds the bags nf1_2026-12-11-18-38-53 (checkerboard, intrinsics) and nf1_2026-12-11-18-41-59 (AprilGrid,
# camera-IMU); on the lab SSD that is ".../SANDISK SSD/ubuntu/dso". Nothing in DATA_DIR is written.
#
#   1. intrinsics: extract_ros2_bag.py -> e2calib (E2VID + kalibr_calibrate_cameras, pinhole-radtan)
#                  -> OUT_DIR/intrinsics/e2calib/calibration/reconstruction-camchain.yaml
#   2. camera-IMU: run_imucam.sh with the intrinsics from step 1
#                  -> OUT_DIR/imucam/kalibr/imucam-camchain-imucam.yaml (+ results txt, report pdf)
#
# Reference results (2026-12-11, README "Recalibration, 2026-12-11"): fx 559.5, fy 559.8, cx 316.7, cy 234.4;
# camera at (30.4, 1.6, -22.7) mm in IMU axes, time shift -2.23 ms. E2VID on GPU vs CPU and Kalibr's random
# initialisation make reruns differ slightly; expect agreement well inside the reported 1-sigma bounds.
#
# Env: ROS2_IMAGE (default ov_msckf:silky_2026-11-06), E2CALIB_IMAGE (default e2calib:latest), as in run_imucam.sh.
set -eo pipefail
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROS2_IMAGE=${ROS2_IMAGE:-ov_msckf:silky_2026-11-06}
export E2CALIB_IMAGE=${E2CALIB_IMAGE:-e2calib:latest}
[[ $# -eq 2 ]] || { sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
DATA=$(realpath -e "$1"); mkdir -p "$2"; OUT=$(realpath "$2")
CB="$DATA/nf1_2026-12-11-18-38-53" AG="$DATA/nf1_2026-12-11-18-41-59"
[[ -d "$CB" && -d "$AG" ]] || { echo "error: $DATA must contain $(basename "$CB") and $(basename "$AG")" >&2; exit 1; }
U="$(id -u):$(id -g)"

I="$OUT/intrinsics"; mkdir -p "$I"
if [[ ! -f "$I/events.raw" ]]; then
    echo "[reproduce] 1/2 intrinsics: extracting $CB"
    docker run --rm -v "$CB:/bag:ro" -v "$HERE:/scripts:ro" -v "$I:/out" --entrypoint bash "$ROS2_IMAGE" -c \
        "source /opt/ros/humble/setup.bash && source /root/mv_ws/install/setup.bash &&
         python3 /scripts/extract_ros2_bag.py /bag /out; rc=\$?; chown -R $U /out 2>/dev/null; exit \$rc"
fi
CAM="$I/e2calib/calibration/reconstruction-camchain.yaml"
if [[ ! -f "$CAM" ]]; then
    echo "[reproduce] 1/2 intrinsics: e2calib (log: $I/e2calib.log)"
    "$HERE/../e2calib_docker.sh" "$I/events.raw" "$I/e2calib" --target "$HERE/checkerboard_10x7_36mm.yaml" \
        > "$I/e2calib.log" 2>&1 || { echo "error: e2calib failed; see $I/e2calib.log" >&2; exit 1; }
fi
echo "[reproduce] intrinsics: $CAM"

echo "[reproduce] 2/2 camera-IMU (log: $OUT/imucam/run_imucam.log)"
mkdir -p "$OUT/imucam"
ROS2_IMAGE=$ROS2_IMAGE "$HERE/run_imucam.sh" "$AG" "$OUT/imucam" --cam "$CAM" --imu "$HERE/vn100_imu.yaml" \
    --target "$HERE/aprilgrid_5x7_40mm.yaml" > "$OUT/imucam/run_imucam.log" 2>&1 \
    || { echo "error: run_imucam.sh failed; see $OUT/imucam/run_imucam.log" >&2; exit 1; }
echo "[reproduce] done: $OUT/imucam/kalibr/imucam-camchain-imucam.yaml"
