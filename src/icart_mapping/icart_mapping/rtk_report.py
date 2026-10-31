"""記録済みSQLite bagの走行・停止別RTK集計。ROSノードを起動しない。"""
import csv
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
import yaml


def summarize(status, odometry, start=None, end=None, speed_threshold=.1, max_age=1.):
    """受信時刻で時間重み付き集計する。途絶と移動不明を分母から隠さない。

    status: [受信秒, RTK状態, 衛星数, HDOP, 補正齢, 方位標準偏差, 基線長]
    odometry: [受信秒, 並進速度の絶対値m/s]。速度0.1m/s以上を走行とする。
    """
    s = np.asarray(status, dtype=float).reshape(-1, 7)
    o = np.asarray(odometry, dtype=float).reshape(-1, 2)
    if len(s) == 0 or len(o) == 0:
        raise ValueError('RTK状態と車輪odomの両方の記録が必要です')
    if not np.isfinite(s[:, 0]).all() or not np.isfinite(o).all():
        raise ValueError('時刻または車輪速度が不正です')
    s = s[np.argsort(s[:, 0], kind='stable')]
    o = o[np.argsort(o[:, 0], kind='stable')]
    start = min(s[0, 0], o[0, 0]) if start is None else start
    end = max(s[-1, 0], o[-1, 0]) if end is None else end
    if not math.isfinite(end-start) or end <= start:
        raise ValueError('集計可能な時間幅がありません')
    boundaries = np.unique(np.r_[start, end, s[:, 0], o[:, 0], s[:, 0]+max_age, o[:, 0]+max_age])
    boundaries = boundaries[(boundaries >= start) & (boundaries <= end)]
    totals = {key: dict(duration_s=0., fix_s=0., nonfix_s=0., unknown_s=0., correction_stale_s=0.)
              for key in ('moving', 'stopped', 'motion_unknown')}
    timeline = []
    losses, loss_start, had_fix = [], None, False
    for t, next_t in zip(boundaries[:-1], boundaries[1:]):
        mid = (t+next_t)/2
        si = np.searchsorted(s[:, 0], mid, side='right')-1
        oi = np.searchsorted(o[:, 0], mid, side='right')-1
        row = s[si] if si >= 0 and mid-s[si, 0] < max_age else None
        speed = o[oi, 1] if oi >= 0 and mid-o[oi, 0] < max_age else None
        mode = 'motion_unknown' if speed is None else ('moving' if speed >= speed_threshold else 'stopped')
        state = int(row[1]) if row is not None and np.isfinite(row[1]) else 0
        known = state in (1, 2, 3, 4)
        dt = next_t-t
        group = totals[mode]
        group['duration_s'] += dt
        group['fix_s' if state == 4 else ('nonfix_s' if known else 'unknown_s')] += dt
        if row is not None and np.isfinite(row[4]) and row[4] > 1.5:
            group['correction_stale_s'] += dt
        if state == 4:
            if loss_start is not None:
                losses.append(dict(start_s=loss_start-start, end_s=t-start, duration_s=t-loss_start, recovered=True))
                loss_start = None
            had_fix = True
        elif had_fix and loss_start is None:
            loss_start = t
        timeline.append([t-start, dt, mode, state, speed, *(row[2:].tolist() if row is not None else [None]*5)])
    if loss_start is not None:
        losses.append(dict(start_s=loss_start-start, end_s=end-start, duration_s=end-loss_start, recovered=False))
    for group in totals.values():
        duration = group['duration_s']
        known = group['fix_s']+group['nonfix_s']
        group['fix_percent'] = 100*group['fix_s']/duration if duration else None
        group['status_coverage_percent'] = 100*known/duration if duration else None
    fix_times = s[s[:, 1] == 4, 0]
    return dict(schema=1, first_fix_s=float(fix_times[0]-start) if len(fix_times) else None, duration_s=end-start, speed_threshold_mps=speed_threshold,
                freshness_limit_s=max_age, groups=totals, fix_losses=losses,
                max_fix_loss_s=max((v['duration_s'] for v in losses), default=0.),
                status_messages=len(s), odometry_messages=len(o),
                note='FIX率の分母は各区分の全時間。RTK情報途絶も含む。FIX離脱は途絶を含み、再FIX未確認を区別する。'), timeline


def read_bag(directory):
    from rclpy.serialization import deserialize_message
    from rtk_gps_um982_msgs.msg import RtkStatus
    from nav_msgs.msg import Odometry
    bag = Path(directory).expanduser().resolve()
    info = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if info['storage_identifier'] != 'sqlite3':
        raise ValueError('SQLite3形式の保存完了bagを指定してください')
    status, odometry = [], []
    for name in info['relative_file_paths']:
        path = (bag/name).resolve()
        if not path.is_relative_to(bag) or not path.is_file():
            raise ValueError('bag内の分割ファイルが不足または不正です')
        with sqlite3.connect(path.as_uri()+'?mode=ro', uri=True) as db:
            for topic, cls, expected in [('/rtk_gps/rtk_status', RtkStatus, 'rtk_gps_um982_msgs/msg/RtkStatus'),
                                          ('/ypspur_ros/odom', Odometry, 'nav_msgs/msg/Odometry')]:
                entry = db.execute('select id,type from topics where name=?', (topic,)).fetchone()
                if entry is None:
                    continue
                if entry[1] != expected:
                    raise ValueError('bagの型が不一致: '+topic)
                for ns, blob in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (entry[0],)):
                    m = deserialize_message(blob, cls)
                    t = ns*1e-9
                    if cls is RtkStatus:
                        status.append([t, m.rtk_state, m.num_satellites, m.hdop, m.correction_age_s,
                                       m.heading_stddev_deg, m.baseline_length_m])
                    else:
                        v = m.twist.twist.linear
                        odometry.append([t, math.hypot(v.x, v.y)])
    start = info.get('starting_time', {}).get('nanoseconds_since_epoch')
    start = start*1e-9 if start is not None else None
    end = start+info['duration']['nanoseconds']*1e-9 if start is not None else None
    return summarize(status, odometry, start, end)


def export_report(bag, output):
    summary, timeline = read_bag(bag)
    summary['source_bag'] = str(Path(bag).expanduser().resolve())
    context = Path(summary['source_bag']+'.context.json')
    if context.is_file():
        try:
            session = Path(json.loads(context.read_text())['session'])
            hardware = yaml.safe_load((session/'hardware.yaml').read_text())
            summary['master_height_ground_m'] = hardware['gnss'].get('master_height_ground_m')
        except (OSError, ValueError, KeyError, TypeError):
            summary['metadata_warning'] = '採取時の取付設定を読めません。高さは未確認です。'
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output/'rtk_summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    with (output/'rtk_timeline.csv').open('w') as f:
        writer = csv.writer(f)
        writer.writerow(['elapsed_s', 'duration_s', 'motion', 'rtk_state', 'speed_mps', 'satellites',
                         'hdop', 'correction_age_s', 'heading_stddev_deg', 'baseline_m'])
        writer.writerows(timeline)
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    t = np.array([v[0] for v in timeline])
    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, layout='constrained')
    axes[0].step(t, [v[3] for v in timeline], where='post', color='#087f8c')
    axes[0].set(yticks=[0, 1, 2, 3, 4], yticklabels=['Unknown', 'Single', 'DGPS', 'Float', 'FIX'], ylabel='RTK')
    axes[1].plot(t, [v[4] if v[4] is not None else np.nan for v in timeline])
    axes[1].axhline(summary['speed_threshold_mps'], color='orange', ls='--')
    axes[1].set(ylabel='Speed [m/s]')
    axes[2].plot(t, [v[7] if v[7] is not None else np.nan for v in timeline])
    axes[2].axhline(1.5, color='orange', ls='--')
    axes[2].set(ylabel='Correction age [s]', xlabel='Elapsed [s]')
    for ax in axes:
        ax.grid(alpha=.2)
    fig.savefig(output/'rtk_overview.png', dpi=140)
    plt.close(fig)
    return summary
