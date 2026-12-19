"""Non-actuating low-speed scan review. No ROS, UART or motion publisher.

Distances are horizontal metres in base_footprint. Times are seconds in a
single monotonic domain. This experimental model is not a braking guarantee.
"""
from collections import deque
import math

import numpy as np

from .geometry import RADIUS, scan_details

STALE_S = .24
BRAKE = .45             # Assumption in m/s^2, not measured on the C26
REACTION_S = .45        # Sweep + expiry + simulated transport and scheduler
MARGIN_M = .03
LIMITS = (.15, .15, .30)
ZERO = (0., 0., 0.)


def _finite3(triple):
    return len(triple) == 3 and all(math.isfinite(n) for n in triple)


class MotionReview:
    """Assess a proposed planar velocity and residual motion against laser points.

    Motion estimates (when available) are used only to register consecutive
    point sets. Unknown coverage and stale data invalidate the entire review.
    A fault after readiness latches until three new scans and explicit reset.
    """
    def __init__(self):
        self.history = deque(maxlen=6)
        self.last_stamp = self.acquired = self.cloud = self.mask = None
        self.streak = self.faults = 0
        self.reason = 'startup'
        self.until = -math.inf
        self.needs_reset = False

    def lose(self, reason):
        if self.streak == 3:
            self.needs_reset = True
            self.faults += 1
        self.reason, self.streak = reason, 0
        self.acquired = self.mask = self.cloud = None
        self.history.clear()

    def ready(self, now):
        if (not math.isfinite(now) or
                self.acquired is not None and not 0 <= now-self.acquired < STALE_S):
            self.lose('timeout')
        return self.streak == 3

    def acknowledge(self, now, generation, stopped):
        if (self.ready(now) and self.needs_reset and self.faults == generation
                and stopped is True and now >= self.until):
            self.needs_reset = False
            return True
        return False

    def update(self, msg, mount, stamp_ns, now, age, *, pose=None, sources=1):
        self.ready(now)
        if (sources != 1 or msg.header.frame_id != 'laser' or
                not 0 < msg.range_min <= .201 or not 12 <= msg.range_max < math.inf
                or not 0 <= msg.scan_time <= .16 or not math.isfinite(now)
                or not 0 <= age < .18 or stamp_ns <= 0 or not math.isfinite(stamp_ns)
                or pose is not None and not _finite3(pose)):
            self.lose('invalid_input')
            return
        if self.last_stamp is not None:
            delta = stamp_ns - self.last_stamp
            if delta <= 0:
                self.lose('repeated_stamp')
                return
            if not 40000000 <= delta <= 160000000:
                self.lose('scan_interval')
        self.last_stamp = stamp_ns
        mask, reason, xy = scan_details(stamp_ns, msg.ranges, msg.angle_min, msg.angle_increment, mount)
        if mask is None:
            self.lose(reason)
            return
        self.cloud, self.mask = xy, mask
        self.acquired = now-age
        self.streak = min(self.streak+1, 3)
        self.reason = 'ok' if self.streak == 3 else 'warmup'
        if pose is None:
            self.history.clear()
        else:
            self._changes(pose, self.acquired)

    def _changes(self, pose, t):
        # Register in odometry space. A new near cluster causes a temporary
        # yield even during lateral motion or rotation. No map or object IDs.
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        pts = self.cloud @ np.array([[c, s], [-s, c]]) + (x, y)
        near = pts[np.einsum('ij,ij->i', self.cloud, self.cloud) < .73**2]
        ref = next((p for ts,p in reversed(self.history) if .24 <= t-ts <= .41), None)
        if ref is not None and len(near) >= 3:
            diff = near[:, None, :] - ref[None, :, :]
            new = np.min(np.einsum('ijk,ijk->ij', diff, diff), axis=1) > .052**2
            if np.count_nonzero(new) >= 3:
                self.until = t+1.45
        self.history.append((t, pts))

    def _margin(self, vector):
        vx, vy, wz = vector
        speed = math.hypot(vx, vy)
        dt = REACTION_S + speed/(2*BRAKE)
        x, y = self.cloud.T
        # Nearest return to a swept bounding disc. Inflate for a curved
        # centre path using an upper bound on displacement from the tangent.
        u = 0. if speed == 0 else np.clip((vx*x+vy*y)/(speed*speed), 0., dt)
        bend = min(speed*dt, .5*speed*abs(wz)*dt**2)
        return float(np.min(np.hypot(x-vx*u, y-vy*u))) - RADIUS - MARGIN_M - bend

    def assess(self, now, request, measured=ZERO):
        if not self.ready(now):
            return 'scan', None
        if self.needs_reset:
            return 'reconfirm', None
        if not _finite3(request) or not _finite3(measured):
            return 'invalid', None
        if any(abs(v)>limit+1e-8 for v,limit in zip(request, LIMITS)):
            return 'limit', None
        if now < self.until:
            return 'yield', None
        if max(map(abs, measured)) < 1e-6 and max(map(abs, request)) < 1e-6:
            return 'idle', None
        margin = min(self._margin(request), self._margin(measured))
        return ('near' if margin <= 0 else 'clear'), round(margin, 5)
