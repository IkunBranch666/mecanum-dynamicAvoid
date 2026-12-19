"""Read-only commissioning report for the original C26 and the N10P.

The vectors below are local geometric queries. No commands or packets.
"""
from collections import Counter

from direction_permit.motion_review import MotionReview, ZERO
from hardware.rf4_uart import FEEDBACK_BATTERY_VALID

PROBES = {'front': (.14, 0., 0.), 'back': (-.12, 0., 0.),
          'left': (0., .12, 0.), 'right': (0., -.12, 0.),
          'turn': (0., 0., .28), 'curve': (.10, .08, .20)}


class ParkedReview:
    def __init__(self):
        self.review = MotionReview()
        self.problems = set()
        self.count = self.frames = 0
        self.states = {name: Counter() for name in PROBES}

    def feedback(self, frames):
        for f in frames:
            self.frames += 1
            if not (f.estop_latched and f.serial_inhibited and f.has_serial_watchdog):
                self.problems.add('急停、串口禁止或看门狗标志异常')
            if not f.flags & FEEDBACK_BATTERY_VALID or not 0 < f.battery_percent <= 100:
                self.problems.add('电池反馈无效或为零')
            if any(f[:3]):
                self.problems.add('发现非零编码器反馈，请检查静止条件')

    def observe(self, msg, mount, stamp, now, age, rx, manual_mask, sources):
        self.review.update(msg, mount, stamp, now, age, pose=ZERO, sources=sources)
        ready = self.review.ready(now)
        if self.review.streak == 0 or self.review.needs_reset:
            self.problems.add('雷达数据异常，恢复后重新做完整检查')
        if ready and self.review.mask != manual_mask:
            self.problems.add('方向检查与扫描几何不一致')
        if rx is None:
            if self.frames:
                self.problems.add('串口反馈中断')
            return {'status': 'no_feedback'}
        if self.problems or rx['state'] != 'LOCKED':
            return {'status': 'inhibited'}
        if not ready:
            return {'status': 'warmup'}
        self.count += 1
        results = {}
        for key, vector in PROBES.items():
            status, margin = self.review.assess(now, vector)
            self.states[key][status] += 1
            results[key] = {'state': status, 'margin_m': margin}
        return {'status': 'observed', 'probes': results}

    def finish(self, result, now):
        data = result['shadow']
        if not result.get('joint_ok') or not self.review.ready(now) or self.review.needs_reset:
            self.problems.add('扫描与锁定反馈未持续同时有效')
        if (not self.frames or self.frames != data['feedback_frames'] or data['rejected']
                or data['discarded_bytes'] or not 35 <= data['feedback_hz'] <= 65):
            self.problems.add('反馈频率或帧完整性异常')
        if self.count < 10 or self.count < .8*data['scans']:
            self.problems.add('有效联合采样不足')
        if (result.get('uart_access') != 'O_RDONLY' or result.get('uart_tx_enabled') is not False
                or result.get('motion_output') is not False):
            self.problems.add('未确认只读状态')
        result['parked_ok'] = not self.problems
        result['parked'] = dict(problems=sorted(self.problems), evaluated_scans=self.count,
                                frames=self.frames, probes=PROBES, counts=self.states,
                                faults=self.review.faults)
        print('静止核对', '通过' if result['parked_ok'] else '待复核',
              f'锁定反馈 {data["locked_frames"]}/{self.frames} 帧，有效扫描 {self.count} 圈。'
              '未进行实车制动测试。', flush=True)
        for message in sorted(self.problems):
            print('  '+message, flush=True)
