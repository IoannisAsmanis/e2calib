#!/usr/bin/env python3
"""Stage 1 of the IMU-camera calibration path: split a silky + VN-100 ROS 2 bag into files the ROS 1 side can use.

Runs in a ROS 2 Humble image that has event_camera_msgs and vectornav_msgs (ov_msckf:silky_*). Reads the bag only.

    extract_ros2_bag.py BAG_DIR OUT_DIR [--serial 00001095] [--events-topic T] [--common-topic T] [--time-topic T]
                        [--imu-topic T]

Topics: by default each is the bag's only topic of its type (event_camera_msgs/EventPacket, vectornav_msgs/CommonGroup,
vectornav_msgs/TimeGroup), so any namespace works (/event_camera/events + /vectornav/raw/{common,time} from
run_silky_live.sh, /neurofly1/{events,vectornav/raw/common,imu_sync} from the drone).

Bags without the common group (the drone's flight recorder) fall back to the vn_sensor_msgs sensor_msgs/Imu topic
(default: the only Imu topic named .../imu). Its values are the common group's imu_rate / imu_accel unchanged, and its
header stamp equals that of the TimeGroup message from the same VN packet, which supplies timestartup.

Writes to OUT_DIR:
  events.raw  the camera's EVT3 byte stream (EventPacket payloads concatenated in sequence order) behind a Prophesee
              .raw header, so OpenEB / e2calib read it like a recording made with the SDK. EVT3 is a stateful stream
              that the driver only cuts into packets, so the concatenation is the original stream as long as no
              packet was lost (sequence gaps are reported).
  vn.npz      VN-100 samples from /vectornav/raw/common: timestartup [ns, VN clock], imu_rate [rad/s], imu_accel
              [m/s^2] (calibrated, not bias-compensated), header stamp [ns, host]; and /vectornav/raw/time:
              timestartup + syncoutcnt for the hardware sync; pkt_host: each event packet's header stamp [ns, host],
              which only resolves the 50 ms ambiguity when pairing trigger pulses.
  extract.txt summary.
"""
import argparse
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

TYPES = {'events': 'event_camera_msgs/msg/EventPacket',
         'imu': 'sensor_msgs/msg/Imu',
         'common': 'vectornav_msgs/msg/CommonGroup',
         'time': 'vectornav_msgs/msg/TimeGroup'}


def pick_topic(types, kind, given):
    if given:
        if given not in types:
            sys.exit(f'topic {given} not in bag (has: {", ".join(sorted(types))})')
        return given
    cands = sorted(t for t, ty in types.items() if ty == TYPES[kind])
    if len(cands) != 1:
        sys.exit(f'{len(cands)} topics of type {TYPES[kind]} ({", ".join(cands) or "none"}): pass --{kind}-topic')
    return cands[0]


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--serial', default='', help='camera serial for the .raw header (default: the bag frame_id)')
    ap.add_argument('--events-topic', default='')
    ap.add_argument('--common-topic', default='')
    ap.add_argument('--time-topic', default='')
    ap.add_argument('--imu-topic', default='', help='sensor_msgs/Imu fallback when the bag has no CommonGroup topic')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    EVENTS = pick_topic(types, 'events', a.events_topic)
    TIME = pick_topic(types, 'time', a.time_topic)
    use_imu = not a.common_topic and not any(ty == TYPES['common'] for ty in types.values())
    if use_imu:
        if a.imu_topic:
            COMMON = pick_topic(types, 'imu', a.imu_topic)
        else:
            cands = sorted(t for t, ty in types.items() if ty == 'sensor_msgs/msg/Imu' and t.endswith('/imu'))
            if len(cands) != 1:
                sys.exit(f'no CommonGroup topic and {len(cands)} sensor_msgs/Imu topics named .../imu: pass --imu-topic')
            COMMON = cands[0]
    else:
        COMMON = pick_topic(types, 'common', a.common_topic)
    print(f'topics: events {EVENTS}, {"imu" if use_imu else "common"} {COMMON}, time {TIME}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[EVENTS, COMMON, TIME]))
    cls = {t: get_message(types[t]) for t in (EVENTS, COMMON, TIME)}

    raw_path = os.path.join(a.out, 'events.raw')
    body_path = raw_path + '.body'
    body = open(body_path, 'wb')
    n_pkt = n_bytes = gaps = lost = 0
    last_seq = None
    geom = None
    frame_id = ''
    first_time_base = None
    pkt_host = []
    common = {k: [] for k in ('t_vn', 't_host', 'gyro', 'accel')}
    timeg = {k: [] for k in ('t_vn', 't_host', 'syncoutcnt')}

    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, cls[topic])
        if topic == EVENTS:
            if msg.encoding != 'evt3':
                sys.exit(f'unsupported event encoding {msg.encoding!r} (need evt3)')
            if last_seq is not None and msg.seq != last_seq + 1:
                gaps += 1
                lost += max(0, msg.seq - last_seq - 1)
            last_seq = msg.seq
            geom = geom or (msg.width, msg.height)
            frame_id = frame_id or msg.header.frame_id
            first_time_base = first_time_base if first_time_base is not None else msg.time_base
            buf = bytes(msg.events)
            pkt_host.append(stamp_ns(msg.header))
            body.write(buf)
            n_pkt += 1
            n_bytes += len(buf)
        elif topic == COMMON and use_imu:
            common['t_vn'].append(None)        # filled from the TimeGroup with the same header stamp
            common['t_host'].append(stamp_ns(msg.header))
            common['gyro'].append((msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z))
            common['accel'].append((msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z))
        elif topic == COMMON:
            common['t_vn'].append(msg.timestartup)
            common['t_host'].append(stamp_ns(msg.header))
            common['gyro'].append((msg.imu_rate.x, msg.imu_rate.y, msg.imu_rate.z))
            common['accel'].append((msg.imu_accel.x, msg.imu_accel.y, msg.imu_accel.z))
        else:
            timeg['t_vn'].append(msg.timestartup)
            timeg['t_host'].append(stamp_ns(msg.header))
            timeg['syncoutcnt'].append(msg.syncoutcnt)
    body.close()
    if not n_pkt:
        sys.exit('no event packets')

    w, h = geom
    serial = a.serial or (frame_id.zfill(8) if frame_id.isdigit() else frame_id)
    header = (
        '% camera_integrator_name CenturyArks\n'
        '% evt 3.0\n'
        f'% format EVT3;height={h};width={w}\n'
        f'% geometry {w}x{h}\n'
        '% plugin_integrator_name CenturyArks\n'
        '% plugin_name silky_common_plugin\n'
        '% sensor_generation 3.1\n'
        '% sensor_name Gen3.1\n'
        f'% serial_number {serial}\n'
        '% system_ID 40\n'
        '% end\n').encode()
    with open(raw_path, 'wb') as out, open(body_path, 'rb') as src:
        out.write(header)
        while True:
            chunk = src.read(1 << 24)
            if not chunk:
                break
            out.write(chunk)
    os.remove(body_path)

    unmatched = 0
    if use_imu:
        vn_of_host = dict(zip(timeg['t_host'], timeg['t_vn']))
        common['t_vn'] = [vn_of_host.get(h) for h in common['t_host']]
        keep = [i for i, v in enumerate(common['t_vn']) if v is not None]
        unmatched = len(common['t_vn']) - len(keep)
        common = {k: [v[i] for i in keep] for k, v in common.items()}
        if not keep:
            sys.exit('no IMU message has a TimeGroup message with the same header stamp')
    c = {k: np.asarray(v) for k, v in common.items()}
    t = {k: np.asarray(v) for k, v in timeg.items()}
    np.savez(os.path.join(a.out, 'vn.npz'),
             t_vn=c['t_vn'].astype(np.int64), t_host=c['t_host'].astype(np.int64),
             gyro=c['gyro'].astype(np.float64), accel=c['accel'].astype(np.float64),
             sync_t_vn=t['t_vn'].astype(np.int64), sync_t_host=t['t_host'].astype(np.int64),
             syncoutcnt=t['syncoutcnt'].astype(np.int64),
             pkt_host=np.asarray(pkt_host, dtype=np.int64))

    dt = np.diff(c['t_vn']) * 1e-9
    lines = [
        f'bag: {a.bag}',
        f'topics: events {EVENTS}, {"imu" if use_imu else "common"} {COMMON}, time {TIME}'
        + (f' (IMU paired with time by header stamp; {unmatched} unmatched, dropped)' if use_imu else ''),
        f'events: {n_pkt} packets, {n_bytes / 1e6:.1f} MB EVT3, {w}x{h}, frame_id {frame_id!r}, serial {serial}',
        f'  sequence gaps: {gaps} ({lost} packets lost)',
        f'  first time_base: {first_time_base}',
        f'vn common: {len(dt) + 1} samples, rate {1 / np.median(dt):.1f} Hz, dt min/max {dt.min() * 1e3:.3f}/{dt.max() * 1e3:.3f} ms,'
        f' gaps >2x: {int((dt > 2 * np.median(dt)).sum())}',
        f'  |accel| median {np.median(np.linalg.norm(c["accel"], axis=1)):.3f} m/s^2,'
        f' |gyro| median {np.median(np.linalg.norm(c["gyro"], axis=1)):.4f} rad/s',
        f'vn time: {len(t["t_vn"])} samples, syncoutcnt {t["syncoutcnt"].min()}..{t["syncoutcnt"].max()}'
        f' ({int((np.diff(t["syncoutcnt"]) > 0).sum())} increments)',
    ]
    open(os.path.join(a.out, 'extract.txt'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
