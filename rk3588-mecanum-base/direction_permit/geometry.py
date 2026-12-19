"""Scan-only veto geometry shared with the C26 VMware gamepad trials."""
from dataclasses import dataclass
import math
import numpy as np

HX,HY=.185,.145             # padded body
RADIUS=math.hypot(HX,HY)
BRAKE=.8                    # assumed, not measured
# In the HAL project the HID hat advances clockwise, with +Y to the left.
HATS=((1,0),(1,-1),(0,-1),(-1,-1),(-1,0),(-1,1),(0,1),(1,1))
LABELS=('FWD','FWD-R','RIGHT','BACK-R','BACK','BACK-L','LEFT','FWD-L','TURN','MIXED')


def horizon(speed):
    return max(.30,.15+.30*speed+speed**2/(2*BRAKE))


@dataclass(frozen=True)
class Permit:
    tick:int
    mask:int
    valid:bool


def visible(tick,ranges,angles,mount):
    """Virtual RK side. Inputs limited to the scan, its stamp and the mount."""
    r=np.asarray(ranges)
    valid=np.isfinite(r) & (r>=.20) & (r<=12.)
    a=(angles[valid]+mount[2]) % math.tau
    bins=np.bincount((a*72/math.tau).astype(int)%72,minlength=72)
    if min(bins)<2 or np.max(np.diff(np.r_[np.sort(a),min(a)+math.tau]))>math.radians(5)+1.e-8:
        return Permit(tick,0,False),np.empty((0,2))
    x=mount[0]+r[valid]*np.cos(a)
    y=mount[1]+r[valid]*np.sin(a)
    xy=np.column_stack((x,y))
    mask=0
    # Test the entire rectangular body along each ray of translation using
    # the intersection of X and Y entry/exit intervals. No ground truth here.
    for i,(a,b) in enumerate(HATS):
        enter=np.zeros_like(x)
        leave=np.full_like(x,horizon(.35*math.hypot(a,b))/math.hypot(a,b))
        for pos,sign,extent in ((x,a,HX+.02),(y,b,HY+.02)):
            if sign:
                enter=np.maximum(enter,sign*pos-extent)
                leave=np.minimum(leave,sign*pos+extent)
            else:
                leave[np.abs(pos)>extent]=-1.
        if not np.any(enter<=leave):
            mask |= (1<<i)
    # Swept circle for spinning. Combined stick motion uses a conservative
    # all-round bound on displacement; local angular paths can curve.
    nearest=np.min(np.hypot(x,y))
    if nearest>RADIUS+.08:
        mask |= 1<<8
    if nearest>RADIUS+horizon(.256*math.sqrt(2)):
        mask |= 1<<9
    return Permit(tick,mask,True),xy

def scan_details(stamp, ranges, angle_min, angle_step, mount):
    """Shared validation and geometry. This routine never creates a UART frame."""
    try:
        r = np.asarray(ranges, dtype=float)
        if (r.ndim != 1 or not 144 <= len(r) <= 4096 or not math.isfinite(angle_min)
                or not math.isfinite(angle_step) or abs(abs(angle_step)*len(r)-math.tau) > .06
                or len(mount) != 3 or not all(math.isfinite(m) for m in mount)
                or np.any((r > 0) & (r < .20))):
            return None, 'bad_geometry_or_near_return', None
        angles = angle_min + np.arange(len(r))*angle_step
        p, xy = visible(stamp, r, angles, mount)
    except (ValueError, TypeError, OverflowError, FloatingPointError):
        return None, 'bad_scan', None
    if not p.valid:
        return None, 'coverage', None
    return int(p.mask), 'ok', xy


def scan_mask(stamp, ranges, angle_min, angle_step, mount):
    return scan_details(stamp, ranges, angle_min, angle_step, mount)[:2]
