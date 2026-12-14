# IMU-camera calibration: SilkyEvCam + VN-100

Kalibr's `kalibr_calibrate_imu_camera` on E2VID frames, with the camera and IMU on the VN-100's own clock through the
hardware sync (VN SyncOut → camera trigger input). One command from a recorded bag:

```bash
docker/imucam/run_imucam.sh BAG_DIR OUT_DIR --cam CAMCHAIN.yaml --imu IMU.yaml --target TARGET.yaml [--freq-hz 20]
```

| step | where | what |
|---|---|---|
| 1 `extract_ros2_bag.py` | `ov_msckf:silky_2026-11-06` (read only) | ROS 2 bag → `events.raw` (the EVT3 stream behind a Prophesee header) + `vn.npz` (VN samples, `timestartup`, `syncoutcnt`) |
| 2 e2calib | `e2calib:latest` | E2VID frames at `--freq-hz` |
| 3 `make_kalibr_bag.py` | `e2calib:latest` | pairs every trigger pulse with its VN sample, fits camera → VN time, writes a ROS 1 bag: `/cam0/image_raw` + `/imu0` (800 Hz), both stamped on the VN clock |
| 4 Kalibr | `e2calib:latest` | `imucam-camchain-imucam.yaml` (T_cam_imu, timeshift), `-imu.yaml`, `-results-imucam.txt`, `-report-imucam.pdf` |

The bag needs the EVT3 event packets (`event_camera_msgs/EventPacket`) and the VN common and time groups
(`vectornav_msgs/CommonGroup`, `TimeGroup` with `syncoutcnt`). Stage 1 finds each by type, so any namespace works:
- `run_silky_live.sh` with `RECORD=1 SYNC=1`: `/event_camera/events`, `/vectornav/raw/common`, `/vectornav/raw/time`.
- The drone's calib recorder: `/neurofly1/events`, `/neurofly1/vectornav/raw/common`, `/neurofly1/imu_sync`.
- The drone's flight recorder has no common group. Stage 1 then reads the `sensor_msgs/Imu` topic instead
  (`/neurofly1/imu`, or `--imu-topic`). Its values are the common group's unchanged, and each message has the same
  header stamp as the `imu_sync` message from the same VN packet, which supplies the VN time.

**Tested on the 2026-10-30 handheld bag** (`~/svh_1/silky_vn_2026-10-30-18-36-21`):
- **Extraction:** 0 lost event packets; VN at 800.0 Hz with sample spacing 1.246–1.254 ms.
- **Sync:** 2177/2177 pulses paired; fit residual 0.45 µs RMS (1.4 µs max) over 109 s; camera vs VN drift 1.2 ppm.
- **Kalibr plumbing:** checked end to end with frames from another recording, so the numbers are meaningless: bag →
  corner detection → optimisation → result YAMLs and report.

**Tested on the 2026-12-06 drone bag** (`calib_imu/test-1`): 0 lost packets, VN 800.0 Hz, 635/635 pulses paired,
0.30 µs RMS (0.99 µs max), 3.3 ppm. A single 32 s take, AprilGrid seen in 397/632 frames. Kalibr: reprojection
0.48 px mean (std 0.28), time shift −2.49 ms, camera 3.2 cm from the IMU. Output in
`calib_imu/processed/test-1_01_first/kalibr`.

**Full run, 2026-12-06** (`calib_imu/test-1` takes 02_second and 03_third, 62 s each, foam mount):
- **Data:** 0 lost packets; all pulses paired at about 0.30 µs RMS; board seen in 71% and 48% of frames.
- **Fit quality:** reprojection 0.52 and 0.49 px mean; normalized gyro residual median 1.0–1.2.
- **Biases:** smooth; gyro z −0.013 rad/s (the sensor's turn-on bias, matching the static start); accel < 0.06 m/s².
- **Repeatability across all 3 takes:** rotation ≤ 0.28°, translation ≤ 4.1 mm, time shift ≤ 0.35 ms.
- **Result** (mean of the two full takes): `calib_imu/processed/test-1_combined/imucam-camchain-imucam.yaml`.
  - Camera at (25.5, 1.6, −24.2) mm in IMU axes.
  - 3.3° from the nominal axis permutation (camera z = IMU x, x = −IMU y, y = −IMU z).
  - Time shift −2.35 ms.

**Recalibration, 2026-12-11** (flight-recorder bags, no common group; copies in `ubuntu/dso/`):
- **Intrinsics** from a checkerboard bag (`nf1_2026-12-11-18-38-53`, 112 s): fx 559.5, fy 559.8, cx 316.7, cy 234.4
  (±2–3 px); reprojection 0.27/0.25 px over 46 views. Within 1.6σ of run 6, but cy is 5 px lower. Board corners sit
  mostly in the image centre, so the edges are extrapolated.
  Output: `calib_imu/processed/nf1_2026-12-11-18-38-53_intrinsics/e2calib/calibration/reconstruction-camchain.yaml`.
- **Camera–IMU** from an AprilGrid bag (`nf1_2026-12-11-18-41-59`, 121 s), with those intrinsics:
  - **Data:** 2440/2440 pulses paired at 0.38 µs RMS; one 11 ms IMU gap; board seen in 51% of frames.
  - **Fit quality:** reprojection 0.44 px mean (std 0.25); normalized gyro/accel residual median 0.69/0.41.
  - **Result:** camera at (30.4, 1.6, −22.7) mm in IMU axes; time shift −2.23 ms.
  - **Compared with Dec 6:** rotation 0.8–1.0°, translation 5–6 mm, time shift ≤ 0.3 ms. About 0.5° of the rotation
    is likely the principal-point change rather than the mount.
  - Output: `calib_imu/processed/nf1_2026-12-11-18-41-59_imucam/kalibr/imucam-camchain-imucam.yaml`.
- **Reproduce** from the two bags, end to end (about 15 min on a GPU, 14 GB of output):
  `docker/imucam/reproduce_2026-12-11.sh "/media/jackfrost/SANDISK SSD/ubuntu/dso" OUT_DIR`. It needs
  `e2calib:latest` (`docker pull ioannisasmanis/e2calib:2026-12-14`, then tag it) and the ROS 2 image
  `ov_msckf:silky_2026-11-06` for reading the bags. The checkerboard is `checkerboard_10x7_36mm.yaml`.
- **Kalibr focal-length init** fails when no frame shows the whole board. Fix: `KALIBR_MANUAL_FOCAL_LENGTH_INIT=1`,
  with the guess (about 560) on stdin through `docker run -i`.

**Trigger edge.** The VN sends a 1 ms pulse every 50 ms. Which trigger polarity starts it depends on the VN's
`syncOutPolarity`. With negative polarity (Oct 30 handheld bag), the 1 ms segment runs `p=1` → `p=0`. With positive
polarity (Dec 6 drone bag), it runs `p=0` → `p=1`. `--edge onset` (the default) detects the edge that starts the short
segment. `--edge end` pairs the other edge, 1 ms later. `rising`/`falling` force `p=1`/`p=0`. `ov_evsync` always pairs
`p=0`: that is the pulse end with negative polarity and the onset with positive polarity.

## This rig (2026-12)

| | |
|---|---|
| camera | SilkyEvCam 00001095, new lens; intrinsics from the 2026-12-11 checkerboard bag (below); run 6 (`docker/_out_6`) before that |
| IMU | VN-100 on the drone's foam mount (not fully rigid, same as in flight); board size re-measured and correct |
| target | `aprilgrid_5x7_40mm.yaml`: tag36h11, 5 rows × 7 columns (IDs 0–6 along the long side), 40 mm tags, 10 mm gaps |
| recording | the drone's calib recorder (neurofly), bags in `/media/jackfrost/SANDISK SSD/ubuntu/dso/calib_imu/<session>/<take>` |
| processing | `.../calib_imu/processed/<session>_<take>` (exFAT: the final chown fails harmlessly; Kalibr's bag link becomes a copy) |
| result | 2026-12-11: `.../calib_imu/processed/nf1_2026-12-11-18-41-59_imucam/kalibr/`; 2026-12-06: `.../silky1095_vn100_imucam_2026-12-06{,.zip}` |

```bash
# calibrate one take (paths with spaces are fine; quote them)
R="/media/jackfrost/SANDISK SSD/ubuntu/dso/calib_imu"
cd ~/Documents/business/demos_etc/dso/e2calib
docker/imucam/run_imucam.sh "$R/test-1/02_second_2026-12-06-20-47-04" "$R/processed/test-1_02_second" \
  --cam docker/_out_6/calibration/reconstruction-camchain.yaml --imu docker/imucam/vn100_imu.yaml \
  --target docker/imucam/aprilgrid_5x7_40mm.yaml
```

A handheld bench rig can also be recorded with `run_silky_live.sh` (`RECORD=1 SYNC=1`, with a `CONFIG_DIR` like
`catkin_ws_rfport/imucam_configs/silky_vn_imucam`); stage 1 accepts either bag layout.

**Foam mount.** Kalibr assumes a rigid camera–IMU link. The foam lets the IMU lag and tilt slightly under load, so
the result is the foam's rest pose plus a small error. To keep it small:
- **Motion:** smooth and slow (≲ 2 Hz, no jerks or taps). Fast or jerky motion makes the foam flex, and that flex
  turns into IMU residual and time-shift error.
- **Handling:** hold the rig by the part the camera is fixed to, and never touch the IMU or the foam.
- **Expect** somewhat larger gyro residuals and a looser repeatability, up to about 1° in rotation.
- **In flight:** keep OpenVINS's online extrinsic refinement on, with the Kalibr result as its starting point.

## Before recording

1. **Rig.** Camera and VN-100 rigidly mounted to each other: no rubber mount, and nothing that can flex or shift
   between recordings. Lens focus locked (tape it). Write down the camera serial, the lens, and the VN serial.
2. **Intrinsics for this exact camera + lens + focus.** Kalibr keeps them fixed. Re-run e2calib whenever the lens or
   focus changes. Run 6 for camera 00001095 with the new lens is good: ±0.24 px, fx ±8 px.
3. **IMU noise model.** `imu.yaml` with the VN-100T values from
   `open_vins/docs/IMU_NOISE_VN100_VS_BMI160.md` section 7.4. Inflate them if the residual check below fails.
4. **Same VN settings as in use.** Same output rate (800 Hz) and the same on-sensor filter window. The factory
   4-sample boxcar adds 1.9 ms of delay, and that delay ends up in the estimated time shift.
5. **Target.** A flat, rigid board with its size measured, not taken from the print settings.
   - Checkerboard (current): 10×7 inner corners, 36 mm squares. Detected only when the whole board is in view.
   - AprilGrid (better for IMU-camera): partial views still count and fast motion is handled better.
6. **Recording config.** A `CONFIG_DIR` whose `metavision_driver_params.yaml` has this camera's bias file and
   `trigger_in_mode: external`, and whose `vectornav_params.yaml` matches the deployed one.
7. **Preflight (10 s).**
   - Record with `RECORD=1 SYNC=1`, then run step 1 and the sync fit.
   - Sync pulses must arrive at 20 Hz × duration, with 0 lost packets and 800 Hz VN data.
8. **GPU.** E2VID takes about 1.2 s per frame on the CPU, so 60 s at 20 Hz is roughly 25 min.

## The recording (60–90 s)

- **Board.** Static, well lit, with no flickering lights (flicker produces events).
- **Distance.** The board fills roughly ⅓ to ⅔ of the image and stays in view throughout.
- **Start.** Hold still for ~2 s.
- **Rotation.** Rotate about each axis in turn (roll, pitch, yaw), then translate along each axis.
  - Amplitude about ±30°; peaks of 1–3 rad/s.
- **Translation.** About ±15 cm, with accelerations of a few m/s².
- **Finish.** End with mixed motion, then hold still again.
- **Pace.** Keep motion smooth rather than jerky: E2VID smears under very fast motion, and Kalibr fits a smooth
  trajectory.
- **Repeat.** Record 3 separate sequences for the repeatability check.

## What counts as a good calibration

| check | pass | why |
|---|---|---|
| data: sync | all pulses paired, residual RMS < 2 µs, max < 10 µs; 0 lost packets; VN 800 Hz with no gaps | otherwise image stamps are wrong before Kalibr starts |
| data: views | board detected in ≥ 60% of frames, ≥ 40 s of views | too few views leave the extrinsics unconstrained |
| reprojection error | std ≤ 0.5 px, zero mean, no structure in the residual plot | E2VID frames gave 0.24–0.4 px in camera-only calibration |
| IMU residuals | gyro and accel errors inside the report's 3σ bounds; normalized residual std ≈ 1–3 | far outside: noise model too optimistic, or bad sync |
| time shift | a few ms (onset edge: filter delay + E2VID latency + up to one 1.25 ms sample) | tens of ms means something is broken |
| biases | gyro < 0.01 rad/s; accel < 0.1 m/s²; both smooth over time | large or jumping biases are absorbing an error elsewhere |
| plausibility | rotation within ~5° of the nominal mount (hand-eye fit); lever arm within ~2 cm of a tape measure | catches axis flips and wrong board size |
| repeatability (3 sequences) | rotation spread ≤ 0.5°, translation ≤ 1 cm (2 cm acceptable), time shift ≤ 0.5 ms | the real test of whether the numbers can be trusted |
| downstream | OpenVINS with online extrinsic calibration moves < 1° / < 2 cm from Kalibr's values on a held-out sequence; drift no worse | the calibration is for VIO; this is where it counts |
