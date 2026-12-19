"""Pure bytes/arrays only. The lab has no UART driver or motion interface."""
from collections import deque
from dataclasses import dataclass
from binascii import crc_hqx
import math
import struct
from .geometry import scan_mask

CAPABILITY = 0x20
VALID = 0x8000
ALL = 0x03ff
MOUNT = (0.076211, 0.00030059, 0.0)
SYNC = b'\xaa\x55'


@dataclass(frozen=True)
class Feedback:
    token: int
    state: int
    flags: int
    battery: int
    received_ms: int

    @property
    def compatible(self):
        # Lab descriptor + diagnostics + supervised serial-inhibit flag.
        return (self.flags & 0xf0) == 0xf0


class FeedbackParser:
    def __init__(self):
        self.raw = bytearray()
        self.rejected = 0

    def feed(self, chunk, received_ms):
        self.raw.extend(chunk)
        result = []
        while self.raw:
            i = self.raw.find(SYNC)
            if i < 0:
                self.raw[:] = self.raw[-1:] if self.raw[-1] == 0xaa else b''
                break
            del self.raw[:i]
            if len(self.raw) < 36:
                break
            f = self.raw[:36]
            if f[35] != 0x7d or (sum(f[:34]) & 255) != f[34]:
                self.rejected += 1
                del self.raw[0]
                continue
            del self.raw[:36]
            result.append(Feedback(int.from_bytes(f[29:32], 'big') & 0xfffff,
                                   f[29] & 0xf0, f[33], f[32], received_ms))
        return result


def _encode(token, sequence, mask, valid):
    if not (0 <= token <= 0xfffff and 0 <= sequence <= 65535 and 0 <= mask <= ALL):
        raise ValueError('invalid gate field')
    payload = b'\xaa\x55\x0f\x52\x01' + token.to_bytes(3, 'big')
    payload += struct.pack('>HH', sequence, (VALID | mask) if valid else 0)
    payload += struct.pack('>H', crc_hqx(payload, 0xffff))
    return payload + bytes([sum(payload) & 255])


@dataclass(frozen=True)
class Decision:
    packet: bytes
    reason: str
    mask: int
    sequence: int


class PermitEncoder:
    """One message per distinct scan. All times are in one local monotonic domain.

    Anchor the scan to a feedback received *before* acquisition. Even delayed
    responses therefore cannot reset the MCU's age at the time of receipt.
    """
    def __init__(self):
        self.parser = FeedbackParser()
        self.recent = deque(maxlen=16)
        self.high_water = -1
        self.rebuilding = False
        self.seq = 0

    def feed_feedback(self, chunk, received_ms):
        frames = self.parser.feed(chunk, received_ms)
        for f in frames:
            if not f.compatible:
                self.recent.clear()
                self.rebuilding = False
            elif not self.recent or f.received_ms >= self.recent[-1].received_ms:
                self.recent.append(f)
        return frames

    def scan(self, stamp_ms, now_ms, ranges, angle_min, angle_step, mount=MOUNT):
        if not self.recent:
            return Decision(b'', 'no_compatible_feedback', 0, self.seq)
        # A veto consumes the entire MCU challenge history. The next sweep can
        # start before the first new feedback (e.g. 105 ms age, 100 ms period).
        # Repeatedly revoking in that window would discard every new anchor.
        # Stay silent and keep only post-veto frames until a full sweep fits.
        if (self.rebuilding and math.isfinite(stamp_ms) and math.isfinite(now_ms)
                and 0 <= now_ms-stamp_ms < 180
                and self.high_water < stamp_ms < self.recent[0].received_ms):
            self.high_water = stamp_ms
            return Decision(b'', 'awaiting_fresh_anchor', 0, self.seq)
        self.seq = (self.seq + 1) & 65535
        def veto(reason):
            token = self.recent[-1].token
            self.recent.clear()
            self.rebuilding = True
            return Decision(_encode(token, self.seq, 0, False), reason, 0, self.seq)
        if not math.isfinite(stamp_ms) or not math.isfinite(now_ms) or not 0 <= now_ms-stamp_ms < 180:
            return veto('scan_age')
        if stamp_ms <= self.high_water:
            return veto('frozen_or_reordered_scan')
        self.high_water = stamp_ms
        ref = next((f for f in reversed(self.recent) if f.received_ms <= stamp_ms), None)
        if ref is None or stamp_ms - ref.received_ms > 50 or now_ms-ref.received_ms >= 220:
            return veto('missing_anchor')
        mask, reason = scan_mask(stamp_ms, ranges, angle_min, angle_step, mount)
        if mask is None:
            return veto(reason)
        self.rebuilding = False
        while self.recent and self.recent[0].received_ms <= ref.received_ms:
            self.recent.popleft()
        return Decision(_encode(ref.token, self.seq, mask, True), 'ok', mask, self.seq)
