"""Stationary C26 telemetry and geometry review. No command transport."""
from collections import Counter
import csv

from direction_permit.motion_review import MotionReview, ZERO
from hardware.rf4_uart import FEEDBACK_BATTERY_VALID

PROBES = {'front': (.14, 0., 0.), 'back': (-.12, 0., 0.),
          'left': (0., .12, 0.), 'right': (0., -.12, 0.),
          'turn': (0., 0., .28), 'curve': (.10, .08, .20)}


class ParkedReview:
    def __init__(self):
        self.review = MotionReview()
        self.problems = set()  # Whole-run verdict. Never cleared by later good samples.
        self.count = self.frames = self.scans = self.ready_scans = 0
        self.states = {name: Counter() for name in PROBES}
        self.status = Counter()
        self.started = self.first_fault = self.last = None
        self.partial_first = False
        self.writer = self.first_rx = self.first_nonzero = self.last_nonzero = None
        self.nonzero = self.run = self.longest = 0
        self.bad_since_scan = False

    def record(self, stack, out):
        stream = stack.enter_context((out/'feedback.csv').open('x', newline='', encoding='utf8'))
        self.writer = csv.writer(stream)
        self.writer.writerow(('frame', 'batch_rx_ms', 'vx_mm_s', 'vy_mm_s', 'wz_mrad_s',
                              'flags', 'battery_percent'))

    def feedback(self, frames, now):
        if self.first_rx is None:
            self.first_rx = now
        ms = round((now-self.first_rx)*1000, 2)
        for f in frames:
            self.frames += 1
            if self.writer:
                self.writer.writerow((self.frames, ms, *f[:3], f.flags, f.battery_percent))
            if not (f.estop_latched and f.serial_inhibited and f.has_serial_watchdog):
                self.problems.add('急停、串口禁止或看门狗标志异常')
                self.bad_since_scan = True
            if not f.flags & FEEDBACK_BATTERY_VALID or not 0 < f.battery_percent <= 100:
                self.problems.add('电池反馈无效或为零')
                self.bad_since_scan = True
            if any(f[:3]):
                self.bad_since_scan = True
                self.problems.add('发现非零编码器反馈，请检查静止条件')
                self.nonzero += 1
                self.run += 1
                self.longest = max(self.longest, self.run)
                event = dict(frame=self.frames, batch_rx_ms=ms, velocity=list(f[:3]))
                self.first_nonzero = self.first_nonzero or event
                self.last_nonzero = event
            else:
                self.run = 0

    def observe(self, msg, mount, stamp, now, age, rx, manual_mask, sources):
        self.scans += 1
        bad_rx = self.bad_since_scan
        self.bad_since_scan = False
        if bad_rx or not rx or any(rx['velocity']):
            # Do not compare scans across possible movement with a fixed pose.
            self.review.history.clear()
        last_stamp = self.review.last_stamp
        self.review.update(msg, mount, stamp, now, age, pose=ZERO, sources=sources)
        ready = self.review.ready(now)
        info = dict(reason=self.review.reason, sources=sources, age_ms=round(age*1000, 2),
                    feedback_frame=self.frames, nonzero_frames=self.nonzero)
        if self.scans == 1 and self.review.reason == 'coverage':
            # Only the very first incomplete revolution is eligible for pre-roll.
            # No assessment, no ready flag and no credit towards the timed check.
            self.partial_first = True
            print('首圈覆盖不足，单独记录。等连续三圈完整扫描后再计时。', flush=True)
        elif self.review.streak == 0 or self.review.needs_reset:
            self.problems.add('雷达检查异常，请核对首个异常圈')
            if self.first_fault is None:
                delta = None if last_stamp is None else round((stamp-last_stamp)*1e-6, 2)
                self.first_fault = dict(scan=self.scans, interval_ms=delta, **info)
        if ready:
            self.ready_scans += 1
            if self.started is None:
                self.started = now
                print('已连续收到三圈有效扫描，正在核对静止状态。请等待自动结束。', flush=True)
            if self.review.mask != manual_mask:
                self.problems.add('方向检查与扫描几何不一致')
        if rx is None:
            if self.frames:
                self.problems.add('串口反馈中断')
            status = 'no_feedback'
        elif self.review.needs_reset or (ready and self.review.mask != manual_mask):
            status = 'invalidated'
        elif not ready:
            status = 'warmup' if self.review.streak or self.scans == 1 and self.partial_first else 'invalid'
        elif bad_rx or rx['state'] != 'LOCKED' or any(rx['velocity']):
            status = 'inhibited'
        else:
            # A previous anomaly still fails the run. Keep diagnostic counts for
            # subsequent stationary intervals independent of the run verdict.
            self.count += 1
            status = 'observed'
            results = {}
            for key, vector in PROBES.items():
                state, margin = self.review.assess(now, vector)
                self.states[key][state] += 1
                results[key] = {'state': state, 'margin_m': margin}
            info['probes'] = results
        self.status[status] += 1
        self.last = dict(status=status, run_flagged=bool(self.problems), **info)
        return self.last

    def finish(self, result, now):
        data = result['shadow']
        complete = result.get('completed', True)
        if not complete:
            self.problems.add(result.get('error') or '未完成规定时长')
        if complete and (not result.get('joint_ok') or not self.review.ready(now)
                         or self.review.needs_reset):
            self.problems.add('联合检查未通过，请核对扫描、串口和锁定状态')
        if (self.frames != data['feedback_frames'] or data['rejected'] or data['discarded_bytes']
                or (complete and (not self.frames or not 35 <= data['feedback_hz'] <= 65))):
            self.problems.add('反馈频率或帧完整性异常')
        if complete and (self.count < 10 or self.count < .8*data['scans']):
            self.problems.add('低速模型可核对的圈数不足')
        if (result.get('uart_access') != 'O_RDONLY' or result.get('uart_tx_enabled') is not False
                or result.get('motion_output') is not False):
            self.problems.add('未确认只读状态')
        result['parked_ok'] = not self.problems
        result['parked'] = dict(problems=sorted(self.problems), evaluated_scans=self.count,
                                ready_scans=self.ready_scans, partial_first=self.partial_first,
                                first_scan_fault=self.first_fault, scan_status=dict(self.status),
                                frames=self.frames, probes=PROBES, counts=self.states,
                                nonzero_frames=self.nonzero, longest_nonzero_run=self.longest,
                                first_nonzero=self.first_nonzero, last_nonzero=self.last_nonzero,
                                faults=self.review.faults)
        verdict = '未完成' if not complete else ('通过' if result['parked_ok'] else '待复核')
        print('静止核对', verdict, f'锁定反馈 {data["locked_frames"]}/{self.frames} 帧，'
              f'雷达就绪 {self.ready_scans}/{data["scans"]} 圈，低速模型核对 {self.count} 圈。'
              '未进行实车制动测试。', flush=True)
        vx, vy, wz = data['max_abs_velocity']
        print(f'  非零反馈 {self.nonzero} 帧，最长连续 {self.longest} 帧，'
              f'各轴绝对峰值 vx={vx} vy={vy} mm/s，wz={wz} mrad/s。', flush=True)
        if self.first_fault:
            print('  首个异常圈', self.first_fault, flush=True)
        for message in sorted(self.problems):
            print('  '+message, flush=True)
