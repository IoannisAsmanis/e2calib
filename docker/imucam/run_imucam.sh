#!/bin/bash
# IMU-camera calibration of the silky rig (SilkyEvCam + VN-100) from one ROS 2 bag, with Kalibr:
#
#   docker/imucam/run_imucam.sh BAG_DIR OUT_DIR --cam CAMCHAIN.yaml --imu IMU.yaml --target TARGET.yaml \
#       [--freq-hz 20] [--edge onset|end|rising|falling] [--cpu] [--kalibr-args "..."]
#
# BAG_DIR: a ROS 2 bag with the EVT3 event packets and the VN common + time groups, in any namespace (run_silky_live.sh
# RECORD=1, or the drone's calib recorder). The bag is only read.
# CAMCHAIN.yaml: the camera's intrinsics (e2calib/Kalibr camchain); its rostopic is rewritten to the bag's image topic.
#
#   1. extract_ros2_bag.py (ROS 2 image)  -> OUT_DIR/events.raw, vn.npz
#   2. e2calib reconstruction             -> OUT_DIR/e2c/frames/e2calib/*.png at --freq-hz
#   3. make_kalibr_bag.py (e2calib image) -> OUT_DIR/kalibr/imucam.bag: frames and IMU on the VN clock (hardware sync)
#   4. kalibr_calibrate_imu_camera        -> OUT_DIR/kalibr/imucam-{camchain-imucam,imu,results-imucam}.yaml/txt, report
# Each step is skipped when its output exists (delete it to redo).
#
# Env: ROS2_IMAGE (default ov_msckf:silky_2026-11-06; only read), E2CALIB_IMAGE (default e2calib:latest)
set -eo pipefail
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
ROS2_IMAGE=${ROS2_IMAGE:-ov_msckf:silky_2026-11-06}
E2CALIB_IMAGE=${E2CALIB_IMAGE:-e2calib:latest}
die() { echo "error: $*" >&2; exit 1; }

[[ $# -ge 2 ]] || { sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
BAG=$(realpath -e "$1") || die "bag not found: $1"
mkdir -p "$2"; OUT=$(realpath "$2"); shift 2
CAM="" IMU="" TARGET="" FREQ=20 EDGE=onset CPU=() KARGS=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --cam) CAM=$(realpath -e "$2"); shift 2 ;;
        --imu) IMU=$(realpath -e "$2"); shift 2 ;;
        --target) TARGET=$(realpath -e "$2"); shift 2 ;;
        --freq-hz) FREQ=$2; shift 2 ;;
        --edge) EDGE=$2; shift 2 ;;
        --cpu) CPU=(--cpu); shift ;;
        --kalibr-args) KARGS=$2; shift 2 ;;
        *) die "unknown option $1" ;;
    esac
done
[[ -n "$CAM" && -n "$IMU" && -n "$TARGET" ]] || die "--cam, --imu and --target are required"
U="$(id -u):$(id -g)"

if [[ ! -f "$OUT/vn.npz" ]]; then
    echo "[imucam] 1/4 extracting $BAG"
    docker run --rm -v "$BAG:/bag:ro" -v "$HERE:/scripts:ro" -v "$OUT:/out" --entrypoint bash "$ROS2_IMAGE" -c \
        "source /opt/ros/humble/setup.bash && source /root/mv_ws/install/setup.bash &&
         python3 /scripts/extract_ros2_bag.py /bag /out; rc=\$?; chown -R $U /out 2>/dev/null; exit \$rc"
         # (chown fails harmlessly on exFAT, which has no owners)
fi

if [[ ! -d "$OUT/e2c/frames" ]]; then
    echo "[imucam] 2/4 reconstructing frames at $FREQ Hz"
    [[ ${#CPU[@]} -gt 0 ]] && export E2CALIB_GPU=off
    E2CALIB_IMAGE=$E2CALIB_IMAGE "$HERE/../e2calib_docker.sh" "$OUT/events.raw" "$OUT/e2c" --freq-hz "$FREQ" "${CPU[@]}"
fi

K="$OUT/kalibr"; mkdir -p "$K"
sed 's|^\( *rostopic:\).*|\1 /cam0/image_raw|' "$CAM" > "$K/camchain.yaml"
sed 's|^\( *rostopic:\).*|\1 /imu0|' "$IMU" > "$K/imu.yaml"
cp "$TARGET" "$K/target.yaml"

if [[ ! -f "$K/imucam.bag" ]]; then
    echo "[imucam] 3/4 writing the Kalibr bag (hardware sync, $EDGE edge)"
    docker run --rm --user "$U" -v "$HERE:/scripts:ro" -v "$OUT:/d" --entrypoint bash "$E2CALIB_IMAGE" -c \
        "source /opt/ros/noetic/setup.bash && python3 /scripts/make_kalibr_bag.py /d /d/e2c/frames/e2calib /d/kalibr/imucam.bag --edge $EDGE"
fi

echo "[imucam] 4/4 Kalibr IMU-camera calibration"
# shellcheck disable=SC2086
docker run --rm --user "$U" -e MPLBACKEND=Agg -v "$K:/k" -w /k --entrypoint bash "$E2CALIB_IMAGE" -c \
    "source /opt/kalibr_ws/devel/setup.bash && rosrun kalibr kalibr_calibrate_imu_camera --bag /k/imucam.bag \
     --cams /k/camchain.yaml --imu /k/imu.yaml --target /k/target.yaml --dont-show-report $KARGS" 2>&1 | tee "$K/kalibr.log"
ls "$K"/imucam-results-imucam.txt >/dev/null 2>&1 || die "Kalibr produced no results; see $K/kalibr.log"
echo "[imucam] done: $K/imucam-results-imucam.txt"
