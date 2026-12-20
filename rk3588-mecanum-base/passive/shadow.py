"""Stationary preview. Measured wheel rates and local preview keys are independent."""
from collections import Counter
from pathlib import Path
import fcntl
import math
import os
import select
import sys
import termios
import time
import tty

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from direction_permit.geometry import HATS, LABELS, scan_mask
from hardware.rf4_uart import (DEFAULT_PORT, FEEDBACK_BATTERY_VALID, FeedbackParser,
                              read_feedback, serial_port)

NAMES = ('前', '右前', '右', '右后', '后', '左后', '左', '左前', '原地转动', '混合')
KEYS = {key: i for i, key in enumerate('wedcszaq')}
KEYS.update(j=8, l=8, m=9)
WORDS = {'NO_SCAN': '测距未知', 'WARMUP': '等连续三圈', 'CENTER': '回中',
         'BLOCK': '模拟拦截', 'RECENTER': '需先按空格回中', 'FOLLOW': '模拟放行'}
TTL = .240
RX_TIMEOUT = .20


def measured_direction(x, y, yaw):
    """An approximate measured trend only. Never reconstruct a button from odometry."""
    x = x if abs(x) >= 30 else 0
    y = y if abs(y) >= 30 else 0
    if abs(yaw) >= 150:
        return 9 if x or y else 8
    if not (x or y):
        return None
    if x and y and abs(x) != abs(y):
        return 9
    return HATS.index(((x > 0)-(x < 0), (y > 0)-(y < 0)))


class DirectionView:
    def __init__(self):
        self.stamp = None
        self.key = None
        self.invalidate('startup')

    def invalidate(self, reason):
        self.mask = None
        self.since = None
        self.good = 0
        self.held = True
        self.reason = reason

    def expire(self, now):
        if self.since is not None and now-self.since >= TTL:
            self.invalidate('timeout')
            return True
        return False

    def press(self, key):
        if key == ' ':
            self.key = None
            if self.mask is not None:
                self.held = False
        elif key in KEYS:
            self.key = KEYS[key]
            if self.mask is None or not self.mask & (1 << self.key):
                self.held = True

    def scan(self, msg, mount, stamp, now, age):
        self.expire(now)
        if not math.isfinite(age) or not 0 <= age < .180:
            self.invalidate('scan_age')
            return
        if self.stamp is not None and stamp <= self.stamp:
            self.invalidate('repeated_stamp')
            return
        period = None if self.stamp is None else (stamp-self.stamp)*1.e-9
        self.stamp = stamp
        if period is not None and not .04 <= period <= .16:
            self.invalidate('scan_interval')
        if msg.header.frame_id != 'laser' or not 0 < msg.range_min <= .201 or not msg.range_max >= 12.:
            self.invalidate('scan_metadata')
            return
        mask, reason = scan_mask(stamp, msg.ranges, msg.angle_min, msg.angle_increment, mount)
        if reason != 'ok':
            self.invalidate(reason)
            return
        self.accept_mask(mask, now-age)

    def accept_mask(self, mask, since):
        """Apply one valid sample to the local preview, including its neutral latch."""
        self.since = since
        self.good = min(3, self.good + 1)
        self.reason = 'warmup' if self.good < 3 else 'ok'
        if self.good == 3:
            self.mask = mask
            if self.key is None:
                self.held = False
            elif not mask & (1 << self.key):
                self.held = True

    def status(self, now):
        self.expire(now)
        if self.mask is None:
            result = 'WARMUP' if self.good else 'NO_SCAN'
        elif self.key is None:
            result = 'CENTER'
        elif not self.mask & (1 << self.key):
            result = 'BLOCK'
        elif self.held:
            result = 'RECENTER'
        else:
            result = 'FOLLOW'
        return dict(mask=self.mask, key=self.key, result=result, reason=self.reason,
                    valid_scans=self.good)


class Shadow:
    """Read-only feedback plus a local, latched direction selector. No transport TX."""
    def __init__(self, keys=False, virtual_pad=False, parked=False):
        self.parked = None
        if parked:
            if keys or virtual_pad:
                raise ValueError('静止核对不能与模拟按键混用')
            from parked import ParkedReview
            self.parked = ParkedReview()
        self.virtual_pad = virtual_pad
        self.keys = keys or virtual_pad
        self.key_results = {}
        self.usable = 0
        self.gate = DirectionView()
        self.parser = FeedbackParser()
        self.fd = self.console = self.last = self.received = None
        self.first_rx = None
        self.first_batch = 0
        self.count = self.locked = self.inhibited = self.joint = self.scans = 0
        self.max_gap = 0.
        self.max_abs = [0, 0, 0]
        self.key_counts, self.veto_counts = Counter(), Counter()
        self.problem = ''
        self.last_print = None

    def start(self, stack, result, out=None):
        if self.keys:
            if not sys.stdin.isatty() or not os.ttyname(sys.stdin.fileno()).startswith('/dev/pts/'):
                raise RuntimeError('模拟按键需要交互式终端，可在板端桌面或 SSH 终端运行')
            self.console = sys.stdin.fileno()
            original = termios.tcgetattr(self.console)
            stack.callback(termios.tcsetattr, self.console, termios.TCSANOW, original)
            tty.setcbreak(self.console, termios.TCSANOW)
            print('本地模拟键：W 前 / S 后 / A 左 / D 右，Q E Z C 斜向，J L 转动，M 混合。'
                  '按一次保持，空格回中。键盘不控制车辆。', flush=True)
        result.update(mode='stationary_shadow', keyboard_preview=self.keys, uart_tx_enabled=False,
                      motion_output=False, hand_buttons_available=False)
        if self.parked:
            result['mode'] = 'parked_review'
            if out is not None:
                self.parked.record(stack, out)
            print('静止核对，保持急停锁定，勿推摇杆或转动车轮。只读串口。', flush=True)
        if self.virtual_pad:
            # Stop before even looking up the UART. Only the controlling
            # terminal is read, irrespective of the attached MCU firmware.
            result.update(mode='laser_virtual_pad', uart_opened=False, uart_access='disabled')
            stack.callback(self.finish, result)
            print('真实 N10P + 模拟手柄。底盘串口关闭，预览不控制车辆。',flush=True)
            return
        try:
            if not Path(DEFAULT_PORT).is_char_device():
                raise FileNotFoundError('未发现 STM32 串口')
            fd = stack.enter_context(serial_port(DEFAULT_PORT, writable=False))
            if fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE != os.O_RDONLY:
                raise RuntimeError('串口必须只读')
            self.fd = fd
            result.update(uart_opened=True, uart_access='O_RDONLY')
        except (OSError, termios.error) as exc:
            self.problem = str(exc)
            print('仅显示雷达，串口不可用', self.problem, flush=True)
        stack.callback(self.finish, result)
        print('只读联调。轮速是编码器实测，非手柄按键。方向判断仅供观察，实车无自动制动。', flush=True)

    def receive(self, frames, now):
        if not frames:
            return
        if self.received is None:
            self.first_rx = now
            self.first_batch = len(frames)
        else:
            self.max_gap = max(self.max_gap, now-self.received)
        self.received, self.last = now, frames[-1]
        if self.parked:
            self.parked.feedback(frames, now)
        self.count += len(frames)
        for f in frames:
            self.locked += int(f.estop_latched)
            self.inhibited += int(f.serial_inhibited)
            self.max_abs = [max(m, abs(n)) for m,n in zip(self.max_abs, f[:3])]

    def poll(self, now):
        self.gate.expire(now)
        if self.fd is not None:
            try:
                self.receive(read_feedback(self.fd, self.parser, 0), now)
            except (ConnectionError, OSError, termios.error) as exc:
                self.fd = self.last = None
                self.problem = str(exc)
        if self.console is not None and select.select([self.console], [], [], 0)[0]:
            data = os.read(self.console, 64)
            if not data:
                self.console = None
                self.gate.press(' ')
            # Ignore escape sequences (function keys and cursor arrows).
            elif b'\x1b' not in data:
                for key in data.decode('ascii', 'ignore').lower():
                    self.gate.press(key)

    def snapshot(self, now):
        data = self.gate.status(now)
        f = self.last
        age = None if self.received is None else now-self.received
        if f is None or age is None or not 0 <= age < RX_TIMEOUT:
            rx = None
        else:
            direction = measured_direction(*f[:3])
            if f.estop_latched:
                state = 'LOCKED'
            elif not f.has_serial_watchdog:
                state = 'UNKNOWN'
            else:
                state = 'HAND' if f.serial_inhibited else 'UNLOCKED'
            rx = dict(state=state, flags=f.flags, velocity=list(f[:3]),
                      battery=f.battery_percent if f.flags & FEEDBACK_BATTERY_VALID else None,
                      age_ms=round(age*1000,1), direction=direction, imu_valid=f.imu_axes is not None)
        if self.parked:
            last = self.parked.last
            if not rx:
                last = {'status': 'no_feedback'}
            elif rx['state'] != 'LOCKED' or any(rx['velocity']) or self.parked.bad_since_scan:
                last = {'status': 'inhibited'}
            elif data['mask'] is None or last is None:
                last = {'status': 'warmup' if self.gate.reason in ('startup', 'warmup')
                        else 'invalid'}
            data['parked'] = last
        return dict(**data, rx=rx, keyboard=self.keys, virtual_pad=self.virtual_pad)

    def scan(self, msg, mount, stamp, now, age, sources=1):
        self.gate.scan(msg, mount, stamp, now, age)
        view = self.snapshot(now)
        if self.parked:
            view['parked'] = self.parked.observe(msg,mount,stamp,now,age,view['rx'],view['mask'],sources)
        self.scans += 1
        self.key_counts[view['result']] += 1
        if view['key'] is not None:
            target = LABELS[view['key']]
            self.key_results.setdefault(target, Counter())[view['result']] += 1
        if view['mask'] is not None:
            self.usable += 1
            for i, name in enumerate(LABELS):
                self.veto_counts[name] += int(not view['mask'] & (1 << i))
            if view['rx'] is not None:
                self.joint += 1
        return view

    def finish(self, result):
        now=time.monotonic()
        current=self.snapshot(now)
        if self.virtual_pad:
            result['virtual_pad'] = dict(scans=self.scans, usable=self.usable, last=current,
                choices={k:dict(v) for k,v in self.key_results.items()},
                blocked_scans={k:self.veto_counts[k] for k in LABELS},
                preview_counts=dict(self.key_counts))
            # An observer with no button presses can still have a healthy
            # scan stream. Report exercised inputs separately from health.
            result['preview_ok'] = bool(result.get('check_ok') and current['mask'] is not None
                and self.usable >= 10 and self.usable >= self.scans*.8
                and not result['uart_opened'] and not result['uart_tx_enabled'])
            print(f'模拟预览  有效 {self.usable}/{self.scans} 圈，'
                  f'已选过 {len(self.key_results)} 种输入，未打开底盘串口。', flush=True)
            return
        rx_ok=bool(current['rx'] and self.count and self.locked == self.count == self.inhibited
                   and self.max_gap < RX_TIMEOUT and not self.parser.rejected and not self.problem)
        rx_hz=((self.count-self.first_batch)/(self.received-self.first_rx)
               if self.received is not None and self.received > self.first_rx else 0.)
        result['shadow']=dict(feedback_frames=self.count, feedback_hz=round(rx_hz,2),
            locked_frames=self.locked,
            serial_inhibited_frames=self.inhibited, max_abs_velocity=self.max_abs,
            rejected=self.parser.rejected, discarded_bytes=self.parser.discarded_bytes,
            max_rx_gap_ms=round(1000*self.max_gap,1), scans=self.scans, joint_scans=self.joint,
            preview_counts=dict(self.key_counts), blocked_scans=dict(self.veto_counts),
            uart_error=self.problem, last=current, feedback_locked_ok=rx_ok)
        result['joint_ok']=bool(result.get('check_ok') and rx_ok and current['mask'] is not None
                                and self.joint >= 10 and self.joint >= .8*self.scans)
        if self.parked:
            self.parked.finish(result, now)
        label = '联合观察通过' if result['joint_ok'] else '联合观察待核对'
        if self.parked and not result.get('completed', True):
            label = '联合观察未完成'
        print(f'只读汇总 串口 {self.count} 帧，急停锁定 {self.locked} 帧，'
              f'有效联合观察 {self.joint}/{self.scans} 圈，'
              + label, flush=True)


def describe(view):
    mask, rx, key = view['mask'], view['rx'], view['key']
    if view.get('virtual_pad'):
        text = '模拟手柄，底盘串口关闭'
    elif rx is None:
        text = '串口无新反馈'
    else:
        vx, vy, wz = rx['velocity']
        battery = '--' if rx['battery'] is None else str(rx['battery'])+'%'
        text = f"实测 vx={vx} vy={vy} mm/s，wz={wz} mrad/s，{rx['state']}，电量 {battery}"
        if rx['direction'] is not None and mask is not None:
            i = rx['direction']
            text += '  轮速趋势 ' + NAMES[i] + (' 预计拦截' if not mask & (1 << i) else ' 本圈未见阻挡')
    if mask is None:
        risk = '无有效判断 ' + view['reason']
    else:
        blocked = [name for i,name in enumerate(NAMES) if not mask & (1 << i)]
        risk = '预计拦截 ' + ('、'.join(blocked) or '本圈未见')
    if view['keyboard']:
        risk += '  模拟键 ' + (NAMES[key] if key is not None else '无') + ' ' + WORDS[view['result']]
    if view.get('parked'):
        check = view['parked']
        if check['status']=='observed':
            words = {'clear':'未见阻挡','near':'近物','yield':'动态暂缓'}
            risk = '低速模型  '+'  '.join(label+' '+words.get(
                check['probes'][k]['state'],'未知') for k,label in
                [('front','前'),('back','后'),('left','左'),('right','右')])
        else:
            risk = '静止核对  '+{'no_feedback':'等串口','inhibited':'请保持锁定并复查',
                              'invalid':'扫描无效', 'invalidated':'本轮失效，需重新核对',
                              'warmup':'等待连续三圈'}.get(check['status'],'未知')
        if check.get('run_flagged'):
            risk += '  本轮已有异常，后续仅供诊断'
    return text+'  '+risk
