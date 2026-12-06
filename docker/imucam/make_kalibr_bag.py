#!/usr/bin/env python3
"""Stage 2 of the IMU-camera calibration path: put reconstructed frames and VN-100 samples on ONE clock, in a ROS 1 bag
for kalibr_calibrate_imu_camera. Runs in the e2calib image (ROS Noetic python + OpenEB).

    make_kalibr_bag.py EXTRACT_DIR FRAMES_DIR OUT.bag [--edge onset|end|rising|falling] [--image-topic T] [--imu-topic T]

EXTRACT_DIR is stage 1's output (events.raw, vn.npz); FRAMES_DIR holds e2calib's reconstructed PNGs, named by their
time [ns] on the camera clock as e2calib reads events.raw (OpenEB time shifting on, like e2calib's converter).

Clock: the VN-100's own sample clock (timestartup). IMU messages get their timestartup. Frames get their camera time
mapped through the hardware sync: the VN's SyncOut pulses the camera's trigger input (one pulse every 40 samples) and
/vectornav/raw/time's syncoutcnt steps on the sample that starts each pulse. Each pulse onset (trigger edge) is paired
with that sample and a line t_vn = a * t_cam + b is fitted over the whole recording. The event packets' host stamps
only resolve which 50 ms pulse is which. The host clock never enters the result.

Pulse edge: the VN drives a 1 ms pulse every 50 ms. Which trigger polarity starts it depends on the VN's
syncOutPolarity (negative on the 2026-10-30 handheld bag: 1 ms segment p=1 -> p=0; positive on the 2026-12-06 drone
bag: p=0 -> p=1). "onset" (default) finds the edge that starts the short segment; "end" pairs the other one, 1 ms
later. "rising"/"falling" force p=1/p=0.

Writes OUT.bag and OUT.sync.txt (fit report). Constant offsets that remain (which sample starts the pulse, E2VID's
reconstruction latency) are left to Kalibr's time-offset estimate.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import rosbag
import rospy
from sensor_msgs.msg import Image, Imu


def ros_time(ns):
    ns = int(ns)
    return rospy.Time(ns // 1_000_000_000, ns % 1_000_000_000)


def load_triggers(extract_dir):
    cache = os.path.join(extract_dir, 'triggers.npz')
    if os.path.exists(cache):
        d = np.load(cache)
        return d['p'], d['t'], int(d['first_ev'])
    from metavision_core.event_io import EventsIterator
    it = EventsIterator(os.path.join(extract_dir, 'events.raw'), delta_t=1_000_000)
    first_ev = None
    for ev in it:
        if first_ev is None and ev.size:
            first_ev = int(ev['t'][0])
    tr = it.get_ext_trigger_events()
    if tr is None or not tr.size:
        sys.exit('no trigger events in events.raw: is the VN SyncOut wired and trigger_in_mode external?')
    np.savez(cache, p=tr['p'], t=tr['t'], first_ev=first_ev)
    return tr['p'], tr['t'], first_ev


def edge_polarity(p, t_us, edge):
    """Trigger polarity to pair, and each polarity's median time to the next opposite edge [us]."""
    gap = {}
    for pol in (0, 1):
        i = np.flatnonzero(p[:-1] == pol)
        i = i[p[i + 1] != pol]
        gap[pol] = float(np.median(t_us[i + 1] - t_us[i])) if len(i) else float('inf')
    if edge in ('rising', 'falling'):
        return (1 if edge == 'rising' else 0), gap
    start = min(gap, key=gap.get)        # the pulse (short segment) starts here
    return (start if edge == 'onset' else 1 - start), gap


def fit_sync(p, t_trig_us, first_ev_us, vn, edge, tol_ms=20.0, max_resid_us=50.0):
    pol, gap = edge_polarity(p, t_trig_us, edge)
    onset = t_trig_us[p == pol].astype(np.int64) * 1000  # camera ns
    cnt = vn['syncoutcnt']
    step = np.flatnonzero(np.diff(cnt) > 0) + 1
    pulse_vn = vn['sync_t_vn'][step]                                                  # VN ns

    # Coarse camera -> VN: camera -> host from the first event packet, host -> VN from the driver's stamps.
    host_minus_vn = np.median(vn['t_host'] - vn['t_vn'])
    coarse = onset + (vn['pkt_host'][0] - first_ev_us * 1000) - host_minus_vn
    j = np.clip(np.searchsorted(pulse_vn, coarse), 1, len(pulse_vn) - 1)
    j = np.where(np.abs(pulse_vn[j - 1] - coarse) < np.abs(pulse_vn[j] - coarse), j - 1, j)
    ok = np.abs(pulse_vn[j] - coarse) < tol_ms * 1e6
    x, y = onset[ok].astype(np.float64), pulse_vn[j[ok]].astype(np.float64)
    if len(x) < 10:
        sys.exit(f'only {len(x)} trigger/VN pulse pairs within {tol_ms} ms: check the wiring and the bag')
    x0, y0 = x[0], y[0]
    keep = np.ones(len(x), bool)
    for _ in range(3):
        a, b = np.polyfit(x[keep] - x0, y[keep] - y0, 1)
        r = (y - y0) - (a * (x - x0) + b)
        keep = np.abs(r) < max_resid_us * 1e3
    coarse_err = np.median(pulse_vn[j[ok]] - coarse[ok]) * 1e-6
    report = {
        'edge': edge, 'polarity_paired': pol,
        'pulse_width_us': min(gap.values()), 'pulse_gap_us': max(gap.values()),
        'onsets': len(onset), 'vn_pulses': len(pulse_vn), 'pairs': int(ok.sum()), 'pairs_fit': int(keep.sum()),
        'rate_ppm': (a - 1) * 1e6,
        'resid_rms_us': float(np.sqrt(np.mean(r[keep] ** 2)) * 1e-3),
        'resid_max_us': float(np.abs(r[keep]).max() * 1e-3),
        'coarse_vs_fine_ms': float(coarse_err),
        'span_s': float((x[keep][-1] - x[keep][0]) * 1e-9),
    }
    return (lambda t_cam_ns: y0 + b + a * (np.asarray(t_cam_ns, np.float64) - x0)), report


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('extract_dir')
    ap.add_argument('frames_dir')
    ap.add_argument('out_bag')
    ap.add_argument('--edge', choices=('onset', 'end', 'rising', 'falling'), default='onset')
    ap.add_argument('--image-topic', default='/cam0/image_raw')
    ap.add_argument('--imu-topic', default='/imu0')
    a = ap.parse_args()

    vn = dict(np.load(os.path.join(a.extract_dir, 'vn.npz')))
    p, t, first_ev = load_triggers(a.extract_dir)
    to_vn, rep = fit_sync(p, t, first_ev, vn, a.edge)

    frames = sorted(f for f in os.listdir(a.frames_dir) if f.endswith('.png'))
    t_cam = np.array([int(os.path.splitext(f)[0]) for f in frames], np.int64)
    t_frame = to_vn(t_cam)
    lo, hi = vn['t_vn'][0] + 0.1e9, vn['t_vn'][-1] - 0.1e9     # frames inside the IMU span, 0.1 s margin
    use = (t_frame > lo) & (t_frame < hi)

    with rosbag.Bag(a.out_bag, 'w') as bag:
        for i in range(len(vn['t_vn'])):
            m = Imu()
            m.header.stamp = ros_time(vn['t_vn'][i])
            m.header.frame_id = 'imu0'
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = vn['gyro'][i]
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = vn['accel'][i]
            m.orientation_covariance[0] = -1.0
            bag.write(a.imu_topic, m, m.header.stamp)
        for f, tf in zip(np.array(frames)[use], t_frame[use]):
            img = cv2.imread(os.path.join(a.frames_dir, f), cv2.IMREAD_GRAYSCALE)
            m = Image()
            m.header.stamp = ros_time(tf)
            m.header.frame_id = 'cam0'
            m.height, m.width = img.shape
            m.encoding = 'mono8'
            m.step = img.shape[1]
            m.data = img.tobytes()
            bag.write(a.image_topic, m, m.header.stamp)

    rep.update(frames=len(frames), frames_written=int(use.sum()), imu_samples=len(vn['t_vn']),
               imu_rate_hz=float(1e9 / np.median(np.diff(vn['t_vn']))))
    lines = [f'{k}: {v:.4f}' if isinstance(v, float) else f'{k}: {v}' for k, v in rep.items()]
    open(os.path.splitext(a.out_bag)[0] + '.sync.txt', 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
