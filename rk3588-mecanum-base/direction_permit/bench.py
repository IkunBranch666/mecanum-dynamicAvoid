"""Feedback profiles for locked NP and hand-only HA. No serial imports, velocity or arm messages."""
from binascii import crc_hqx
from collections import Counter
from dataclasses import dataclass
import math
from .permit import Decision, PermitEncoder, SYNC

TRAILER = b'NP\x0c\x01'
HAND_TRAILER = b'HA\x0c\x02'
LOCKED_STATUS = (0xfc, 0xfd)
HAND_STATUS = LOCKED_STATUS + (0xf4, 0xf5)
NO_PAD, CENTER, CONFLICT = 255, 254, 253
# This N10P driver stamps at publication. Reserve a sweep before that time.
# This is a nominal bench estimate, not a measured upper bound on sensor delay.
SWEEP_MS = 105
RX_FRESH_MS = 65
MIN_OBSERVATION_MS = 5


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
    locked: bool = True
    gate: int = 0x40


def decode(data, now, *, assisted=False):
    """Require an explicit profile. Never infer permissions from a prefix."""
    trailer = HAND_TRAILER if assisted else TRAILER
    statuses = HAND_STATUS if assisted else LOCKED_STATUS
    if (len(data) != 48 or data[:2] != SYNC or data[35] != 0x7d
            or data[34] != sum(data[:34]) & 255 or data[36:40] != trailer
            or crc_hqx(data[:46], 0xffff) != int.from_bytes(data[46:], 'big')
            or data[33] not in statuses or data[32] > 100
            or data[29] & 0x70 != 0x40 and not assisted):
        return None
    gate = data[29] & 0xf0
    locked = bool(data[33] & 8)
    if assisted and (gate not in (0x40, 0xc0, 0x80, 0xe0, 0x90)
                     or locked and gate not in (0x40, 0xc0)):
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
                  ready, mask, int.from_bytes(data[44:46], 'big'), data[32], any(data[14:20]), locked, gate)


class BenchLink:
    """Require live, ordered records of a fixed profile. An incompatible prefix cancels TX."""
    def __init__(self, *, group_pairs=False, assisted=False):
        self.assisted = assisted
        self.statuses = HAND_STATUS if assisted else LOCKED_STATUS
        self.group_pairs = group_pairs
        self.batch = []
        self.reasons = Counter()
        self.epoch = self.pairs = self.partial_reads = 0
        self.longest_ms = 0.
        self.last_reset = None
        self.buffer = bytearray()
        self.encoder = PermitEncoder()
        self.last_stamp = None
        self.check_gap = False
        self.valid = self.invalid = self.breaks = 0
        self.reset()

    def reset(self, reason=None):
        self.epoch += 1
        if reason:
            self.last_reset = reason
            self.reasons[reason] += 1
        self.observed_at = None
        self.paired = False
        self.last = self.expected = None
        self.since = None
        self.streak = 0
        self.check_gap = False
        self.encoder.recent.clear()
        self.encoder.parser.raw.clear()

    def feed(self, data, now):
        self.batch.clear()
        self.buffer.extend(data)
        while self.buffer:
            if len(self.buffer) == 1 and self.buffer[0] == SYNC[0]:
                self.partial_reads += 1
                return
            p = self.buffer.find(SYNC)
            if p != 0:
                self.reset('sync' if not self.last_reset or self.last is not None else None)
                if p < 0:
                    self.buffer[:] = self.buffer[-1:] if self.buffer[-1] == 0xaa else b''
                    return
                del self.buffer[:p]
            if len(self.buffer) < 36:
                self.partial_reads += 1
                return
            if self.buffer[33] not in self.statuses or self.buffer[35] != 0x7d:
                self.invalid += 1
                self.reset('status_or_trailer')
                del self.buffer[0]
                continue
            if len(self.buffer) < 48:
                self.partial_reads += 1
                return
            b = bytes(self.buffer[:48])
            f = decode(b, now, assisted=self.assisted)
            if f is None:
                self.invalid += 1
                self.reset('record_check')
                del self.buffer[0]
                continue
            del self.buffer[:48]
            # A USB read can end halfway through a record or deliver a pair.
            # Check both tokens and states. A pair earns ONE observation only:
            # no invented timestamps, extra streak credit or timeout extension.
            joined = False
            if self.last is not None:
                dt = now-self.observed_at
                self.longest_ms = max(self.longest_ms, dt)
                reason = None
                if f.token != (self.last.token+1) & 0xfffff:
                    reason = 'token_jump'
                elif dt < 0 or dt >= RX_FRESH_MS:
                    reason = 'rx_interval'
                elif dt < MIN_OBSERVATION_MS:
                    if self.group_pairs and not self.paired:
                        joined = True
                    else:
                        reason = 'burst'
                if reason:
                    self.breaks += 1
                    self.reset(reason)
            if joined:
                self.pairs += 1
                self.paired = True
                # Retain only the latest fully checked token from this group.
                if self.encoder.recent and self.encoder.recent[-1].token == self.last.token:
                    self.encoder.recent.pop()
            else:
                if self.last is None:
                    self.since = now
                self.observed_at = now
                self.paired = False
                self.streak += 1
            self.batch.append(f)
            self.last = f
            self.valid += 1
            self.encoder.feed_feedback(b[:36], now)

    def fresh(self, now):
        if self.last is not None and not 0 <= now-self.observed_at < RX_FRESH_MS:
            self.reset('stale_feedback')
        return self.last

    def diagnostics(self):
        return dict(partial_reads=self.partial_reads, grouped_pairs=self.pairs,
                    buffered_bytes=len(self.buffer), longest_interval_ms=round(self.longest_ms, 2),
                    resets=dict(self.reasons), last_reset=self.last_reset, streak=self.streak)

    def confirmed(self, now):
        f = self.fresh(now)
        return bool(f and f.ready and self.expected and self.expected[0:2] == (f.seq, f.mask)
                    and 0 <= now-self.expected[2] < 240)

    def scan(self, msg, now, ros_ns, sources):
        """now is monotonic milliseconds. ros_ns is an adjacent clock reading."""
        f = self.fresh(now)
        if not f:
            return Decision(b'', 'no_fresh_feedback', 0, self.encoder.seq)
        if self.buffer:
            return Decision(b'', 'partial_feedback', 0, self.encoder.seq)
        if self.streak < 3 or now-self.since < 130:
            return Decision(b'', 'feedback_warmup', 0, self.encoder.seq)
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
