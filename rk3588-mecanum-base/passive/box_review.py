"""Read-only inspection of a stationary target. Never supplies a motion permit."""
from collections import Counter
import math
from statistics import median

import numpy as np

# Axis in vehicle coordinates, target range from the laser origin, label.
TARGETS = {'front': (0., .25, '正前'), 'right': (-math.pi/2, .30, '正右')}


def coverage_details(msg, mount):
    """Diagnose exactly the 5-degree coverage checks used by geometry.visible."""
    r = np.asarray(msg.ranges, dtype=float)
    valid = np.isfinite(r) & (r >= .20) & (r <= 12.)
    angles = msg.angle_min + np.arange(len(r))*msg.angle_increment + mount[2]
    a = np.sort(angles[valid] % math.tau)
    bins = np.bincount((a*72/math.tau).astype(int) % 72, minlength=72)
    thin = [int(i*5) for i in np.flatnonzero(bins < 2)]
    if not len(a):
        return dict(points=0, thin_starts_deg=thin, largest_gap_deg=360., center_deg=None)
    gaps = np.diff(np.r_[a, a[0]+math.tau])
    i = int(np.argmax(gaps))
    center = math.degrees(a[i]+gaps[i]/2) % 360
    return dict(points=len(a), thin_starts_deg=thin,
                largest_gap_deg=round(math.degrees(gaps[i]), 3),
                center_deg=round(center, 2) % 360)


def gap_text(detail):
    if not detail['points']:
        return '全周无有效点'
    text = f'最大间隔 {detail["largest_gap_deg"]:.1f}°，中心 {detail["center_deg"]:.1f}°'
    thin = detail['thin_starts_deg']
    if thin:
        text += '，点数不足的 5° 区间起点 ' + '、'.join(str(a)+'°' for a in thin[:6])
    return text


def face(msg, mount, axis):
    """Projected distances in three narrow beams. Gaps never become free space."""
    r = np.asarray(msg.ranges, dtype=float)
    theta = msg.angle_min + np.arange(len(r))*msg.angle_increment + mount[2] - axis
    deg = (np.degrees(theta)+180.) % 360. - 180.
    valid = np.isfinite(r) & (r >= .20) & (r <= 12.)
    samples = []
    for lo, hi in ((-14., -8.), (-4., 4.), (8., 14.)):
        keep = valid & (lo <= deg) & (deg <= hi)
        points = r[keep]*np.cos(theta[keep])
        samples.append(float(np.median(points)) if len(points) >= 3 else None)
    return samples


class BoxReview:
    """Diagnostic only. A failed parked review always overrides local target matches."""
    def __init__(self, direction):
        self.direction = direction
        self.axis, self.target, self.label = TARGETS[direction]
        self.timed = self.hits = 0
        self.distances = []
        self.states = Counter()
        self.since = self.previous = None
        self.stable = 0.

    def observe(self, msg, mount, stamp_ns, check, timing):
        samples = face(msg, mount, self.axis)
        distance = samples[1]
        probe = check.get('probes', {}).get(self.direction, {}).get('state')
        if None in samples:
            geometry = 'missing'
        elif max(samples)-min(samples) > .035:
            geometry = 'unaligned'
        elif abs(distance-self.target) > .02:
            geometry = 'range'
        else:
            geometry = 'match'
        hit = (timing and geometry == 'match' and check['status'] == 'observed'
               and not check['run_flagged'] and probe == 'near')
        if timing:
            self.timed += 1
            self.hits += int(hit)
            self.states[geometry] += 1
            if distance is not None:
                self.distances.append(distance)
        if not hit:
            self.since = None
        elif self.since is None or not 40_000_000 <= stamp_ns-self.previous <= 160_000_000:
            self.since = stamp_ns
        self.previous = stamp_ns
        self.stable = 0. if self.since is None else (stamp_ns-self.since)*1e-9
        return dict(direction=self.direction, center_m=distance, beams_m=samples,
                    geometry=geometry, probe=probe, matched=hit, stable_s=round(self.stable, 3))

    def describe(self, reading):
        distance = reading['center_m']
        cm = '未知' if distance is None else f'{distance*100:.1f} cm'
        label = {'missing':'回波不足', 'unaligned':'检查箱面朝向和居中',
                 'range':'距离超出目标范围', 'match':'距离与朝向符合'}[reading['geometry']]
        return (f'{self.label}轴线距雷达 {cm}，{label}，'
                f'连续匹配 {reading["stable_s"]:.1f} 秒')

    def finish(self, result):
        passed = bool(result.get('parked_ok') and result.get('completed') and
                      self.timed and self.hits >= self.timed*.8 and self.stable >= 2.)
        result['box_ok'] = passed
        result['box'] = dict(direction=self.direction, target_m=self.target,
                             timed_scans=self.timed, matched_scans=self.hits,
                             final_streak_s=round(self.stable, 3), placement=dict(self.states),
                             median_center_m=median(self.distances) if self.distances else None)
        print(f'{self.label}纸箱核对', '通过' if passed else '待复核',
              f'匹配 {self.hits}/{self.timed} 圈，结束前连续匹配 {self.stable:.1f} 秒。', flush=True)
        if not result.get('parked_ok'):
            print('静止核对未通过，距离读数仅供定位问题。', flush=True)
        elif not passed:
            print(f'先把箱面中心放在雷达{self.label}方约 {self.target*100:.0f} cm，'
                  '摆好退开后再运行。', flush=True)
