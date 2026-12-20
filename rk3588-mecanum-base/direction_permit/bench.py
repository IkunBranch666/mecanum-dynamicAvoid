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
