"""Bench link for a locked C26. No serial imports, velocity or arm messages."""
from binascii import crc_hqx
from dataclasses import dataclass
import math
from .permit import Decision, PermitEncoder, SYNC

TRAILER = b'NP\x0c\x01'
NO_PAD, CENTER, CONFLICT = 255, 254, 253
# This N10P driver stamps at publication. Reserve a sweep before that time.
# This is a nominal bench estimate, not a measured upper bound on sensor delay.
SWEEP_MS = 105
RX_FRESH_MS = 65


@dataclass(frozen=True)
class Sample:
    token: int
    at: float
    code: int
    channel: int
    ready: bool
    mask: int
    seq: int
    battery: int
    moving: bool = False


def decode(data, now):
    """Check the 36-byte prefix AND the locked, no-PWM extension as one record."""
    if (len(data) != 48 or data[:2] != SYNC or data[35] != 0x7d
            or data[34] != sum(data[:34]) & 255 or data[36:40] != TRAILER
            or crc_hqx(data[:46], 0xffff) != int.from_bytes(data[46:], 'big')
            or data[33] not in (0xfc, 0xfd) or data[32] > 100
            or data[29] & 0x70 != 0x40):
        return None
    code, channel = data[40:42]
    if code in (NO_PAD, CONFLICT):
        if channel:
            return None
    elif (code != CENTER and code > 9) or channel not in (1, 2):
        return None
    ready = bool(data[29] & 0x80)
    mask = int.from_bytes(data[42:44], 'big')
    if mask > 0x3ff or (not ready and mask):
        return None
    return Sample(int.from_bytes(data[29:32], 'big') & 0xfffff, now, code, channel,
                  ready, mask, int.from_bytes(data[44:46], 'big'), data[32], any(data[14:20]))


class BenchLink:
    """Require live, ordered, locked records. An incompatible prefix cancels TX."""
    def __init__(self):
        self.buffer = bytearray()
        self.encoder = PermitEncoder()
        self.last_stamp = None
        self.check_gap = False
        self.valid = self.invalid = self.breaks = 0
        self.reset()

    def reset(self):
        self.last = self.expected = None
        self.since = None
        self.streak = 0
        self.check_gap = False
        self.encoder.recent.clear()
        self.encoder.parser.raw.clear()

    def feed(self, data, now):
        self.buffer.extend(data)
        while self.buffer:
            p = self.buffer.find(SYNC)
            if p != 0:
                self.reset()
                if p < 0:
                    self.buffer[:] = self.buffer[-1:] if self.buffer[-1] == 0xaa else b''
                    return
                del self.buffer[:p]
            if len(self.buffer) < 36:
                return
            if self.buffer[33] not in (0xfc, 0xfd) or self.buffer[35] != 0x7d:
                self.invalid += 1
                self.reset()
                del self.buffer[0]
                continue
            if len(self.buffer) < 48:
                return
            b = bytes(self.buffer[:48])
            f = decode(b, now)
            if f is None:
                self.invalid += 1
                self.reset()
                del self.buffer[0]
                continue
            del self.buffer[:48]
            if self.last is not None and (f.token != (self.last.token+1) & 0xfffff
                    or not 5 <= now-self.last.at < RX_FRESH_MS):
                # A burst of buffered records does not establish a live clock.
                self.breaks += 1
                self.reset()
            if self.last is None:
                self.since = now
            self.last = f
            self.valid += 1
            self.streak += 1
            self.encoder.feed_feedback(b[:36], now)

    def fresh(self, now):
        if self.last is not None and not 0 <= now-self.last.at < RX_FRESH_MS:
            self.reset()
        return self.last

    def confirmed(self, now):
        f = self.fresh(now)
        return bool(f and f.ready and self.expected and self.expected[0:2] == (f.seq, f.mask)
                    and 0 <= now-self.expected[2] < 240)

    def scan(self, msg, now, ros_ns, sources):
        """now is monotonic milliseconds. ros_ns is an adjacent clock reading."""
        f = self.fresh(now)
        if (not f or self.buffer or self.streak < 3 or now-self.since < 130):
            return Decision(b'', 'waiting_for_locked_bench', 0, self.encoder.seq)
        stamp = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
        delay = (ros_ns-stamp)*1.e-6
        period = None if self.last_stamp is None else (stamp-self.last_stamp)*1.e-6
        if self.last_stamp is None or stamp > self.last_stamp:
            self.last_stamp = stamp
        reason = None
        if sources != 1 or msg.header.frame_id != 'laser':
            reason = 'source'
        elif stamp <= 0 or not 0 <= delay < 55 or (period is not None and (period < 40 or (self.check_gap and period > 160))):
            reason = 'timestamp'
        elif (not 0 < msg.range_min <= .201 or not 12 <= msg.range_max < math.inf
              or not 0 <= msg.scan_time <= .16):
            reason = 'metadata'
        acquisition = now-delay-max(SWEEP_MS, msg.scan_time*1000.)
        result = self.encoder.scan(acquisition if not reason else math.nan, now,
                                   msg.ranges, msg.angle_min, msg.angle_increment)
        if reason:
            result = Decision(result.packet, reason, 0, result.sequence)
        self.check_gap = result.reason == 'ok'
        if result.reason != 'ok':
            self.expected = None
            # Require a new full sweep's worth of feedback after a veto.
            self.since = now
        return result

    def record_send(self, decision, now):
        """Remember only complete successful transmissions, never a local preview."""
        self.expected = ((decision.sequence, decision.mask, now)
                         if decision.packet and decision.reason == 'ok' else None)


class LinkCheck:
    """Two locked, stationary exchanges separated by an observed MCU expiry.

    Each valid reply comes from *new feedback*. Silence never counts as expiry.
    Only the outer preview can perform I/O. This object cannot create a packet.
    """
    REQUIRED = 8
    HOLD_MS = 360
    MAX_EXPIRY_MS = 300  # host observation window, not a braking deadline

    def __init__(self):
        self.phase = 'initial'
        self.pending = None
        self.last_tx = None
        self.last_seq = None
        self.last_mask = 0
        self.warmup = [0, 0]
        self.matches = [0, 0]
        self.expiry = []
        self.delays = []
        self.center_seen = False

    @property
    def done(self):
        return self.phase == 'done'

    @property
    def paused(self):
        return self.phase in ('pause', 'finish', 'done')

    def before_scan(self, decision):
        if decision.reason != 'ok':
            if self.last_tx is not None:
                raise RuntimeError('联调期间扫描无效，停止回传。原因 '+decision.reason)
            return False
        if self.paused:
            return False
        if self.pending is not None:
            raise RuntimeError('下一圈已到，上一个序号仍未收到回执')
        return True

    def sent(self, decision, now):
        self.last_tx = now
        self.pending = (decision.sequence, decision.mask)

    def feedback(self, f):
        if f.moving or not f.battery or f.code not in (CENTER, NO_PAD):
            raise RuntimeError('轮速非零、电量为零或手柄未回中，停止联调')
        self.center_seen |= f.code == CENTER
        if self.done:
            return
        if self.last_tx is None:
            if f.ready:
                raise RuntimeError('开始前已有有效位图，请检查是否有其他发送程序')
            self.last_seq = f.seq
            return

        age = f.at-self.last_tx
        if f.ready and f.seq == self.last_seq and f.mask != self.last_mask:
            raise RuntimeError('同一序号的方向位图发生变化')
        if self.paused:
            index = 0 if self.phase == 'pause' else 1
            if f.seq != self.last_seq:
                raise RuntimeError('停发期间出现其他序号')
            if f.ready:
                if len(self.expiry) > index or age >= self.MAX_EXPIRY_MS:
                    raise RuntimeError('停发后许可没有按期持续失效')
                return
            if len(self.expiry) == index:
                if age > self.MAX_EXPIRY_MS:
                    raise RuntimeError('未在观察窗口内确认许可失效')
                self.expiry.append(round(age, 1))
            if age >= self.HOLD_MS:
                self.phase = 'resume' if not index else 'done'
            return

        index = int(self.phase == 'resume')
        if self.pending is None:
            if f.seq != self.last_seq or f.ready != bool(self.matches[index]):
                raise RuntimeError('位图确认状态意外变化')
            return
        seq, mask = self.pending
        if f.seq != seq:
            if f.seq != self.last_seq:
                raise RuntimeError('收到意外的位图序号')
            return  # feedback was already in flight
        if not 0 <= age < 160:
            raise RuntimeError('位图回执超时')
        if self.warmup[index] < 2:
            if f.ready:
                raise RuntimeError('连续三圈之前就出现了有效许可')
            self.warmup[index] += 1
        else:
            if not f.ready or f.mask != mask:
                raise RuntimeError('STM32 未就绪或回执方向与发送内容不一致')
            self.matches[index] += 1
            self.delays.append(round(age, 1))
        self.pending = None
        self.last_seq = seq
        self.last_mask = f.mask
        if self.matches[index] == self.REQUIRED:
            self.phase = 'finish' if index else 'pause'

    def status(self):
        name = {'initial':'首次连续确认', 'pause':'暂停发送，等待许可失效',
                'resume':'恢复后连续确认', 'finish':'停止发送，等待最终失效',
                'done':'已确认最终失效'}[self.phase]
        return f'{name}  首轮 {self.matches[0]}/{self.REQUIRED}  恢复 {self.matches[1]}/{self.REQUIRED}'

    def report(self):
        return dict(passed=self.done, phase=self.phase, warmup=self.warmup,
                    matched=self.matches, center_seen=self.center_seen,
                    tx_to_ack_ms=self.delays, last_tx_to_not_ready_ms=self.expiry)
