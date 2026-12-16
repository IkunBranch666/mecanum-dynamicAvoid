"""Geometric preview from one parked horizontal scan. No ROS or device I/O."""
import math

from proximity import HALF_X, HALF_Y, WATCH, band, evaluate, expired

DIRECTIONS = ('前', '后', '左', '右')
STATUS = {'near': '近距停止', 'watch': '暂缓', 'outside': '未见近物', 'unknown': '未知'}
ENGLISH = {'near': 'STOP', 'watch': 'HOLD', 'outside': 'NO HIT', 'unknown': '?'}
SIDE_LABELS = {'left': '左侧', 'right': '右侧', 'both': '左右均可复核',
               'none': '无合适侧向', 'off': '无', 'unknown': '未知'}
SIDE_ENGLISH = {'left': 'LEFT', 'right': 'RIGHT', 'both': 'BOTH',
                'none': 'NONE', 'off': '-', 'unknown': '?'}
# Short geometric checks on the current scan only. No path or velocity output.
SIDE_CHECK_M = .40
SIDE_MARGIN_M = .05
MAX_GAP_DEG = 5.
RECOVERY_SCANS = 3
EPS = 1e-8


def unknown(reason):
    return dict(status={k:'unknown' for k in DIRECTIONS}, side='unknown',
                reason=reason, axis_m={k:None for k in DIRECTIONS})


def _side_room(xy, sign):
    """Min distance to the union of two swept rectangles, at fixed yaw."""
    best = math.inf
    for x, y in xy:
        y *= sign
        # Sweep sideways from y=0 to y=SIDE_CHECK_M, then forward by WATCH.
        a = math.hypot(max(0.,abs(x)-HALF_X),max(0.,-HALF_Y-y,y-SIDE_CHECK_M-HALF_Y))
        b = math.hypot(max(0.,-HALF_X-x,x-HALF_X-WATCH),max(0.,abs(y-SIDE_CHECK_M)-HALF_Y))
        best = min(best, a, b)
        if best <= EPS:
            return 0.
    return best


def preview(points):
    """Cardinal translations use the entire padded footprint, not beam sectors."""
    if not points:
        return unknown('无有效回波')
    angles = sorted(a % math.tau for _,_,a in points)
    max_gap = max(b-a for a,b in zip(angles, angles[1:]+[angles[0]+math.tau]))
    cells = [0]*72
    for a in angles:
        cells[int(a * 72 / math.tau) % 72] += 1
    incomplete = min(cells) < 2 or math.degrees(max_gap) > MAX_GAP_DEG+EPS
    dist = dict.fromkeys(DIRECTIONS, math.inf)
    xy = []
    for x,y,_ in points:
        xy.append((x,y))
        if abs(y) <= HALF_Y + EPS:
            if abs(x) <= HALF_X + EPS:
                dist = dict.fromkeys(DIRECTIONS, 0.)
                break
            key = '前' if x>0 else '后'
            dist[key] = min(dist[key], abs(x)-HALF_X)
        if abs(x) <= HALF_X + EPS:
            key = '左' if y>0 else '右'
            dist[key] = min(dist[key], abs(y)-HALF_Y)
    status = {k:band(v-EPS) for k,v in dist.items()}
    axis_m = {k:round(v,4) if math.isfinite(v) else None for k,v in dist.items()}
    report = dict(status=status, axis_m=axis_m, side='off', reason='',
                  max_gap_deg=round(math.degrees(max_gap),2))
    if incomplete:
        # Positive evidence of a hit is still useful. Never infer open space
        # or a side preference from missing returns.
        report.update(side='unknown', reason='回波覆盖不足')
        for k in DIRECTIONS:
            if status[k]=='outside':
                status[k]='unknown'
                axis_m[k]=None
    elif status['前'] in ('near','watch'):
        room = {k:_side_room(xy,sign) for k,sign in [('左',1),('右',-1)]}
        report['side_room_m'] = {k:round(v,4) for k,v in room.items()}
        left,right = (room[k] >= SIDE_MARGIN_M for k in ('左','右'))
        if left and right and abs(room['左']-room['右']) < .03:
            report['side']='both'
        elif left or right:
            report['side']='left' if room['左']>room['右'] else 'right'
        else:
            report['side']='none'
    return report


def inspect_scan(msg,mount):
    points=[]
    reading=evaluate(msg,mount,projected=points)
    reading['decision']=preview(points)
    return reading


class DisplayGuard:
    """Invalidate stale data and withdraw a side hint without waiting for a new scan."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.source_time=None
        self.good=0
        self.last_side=None
        self.streak=0
        self.free=dict.fromkeys(DIRECTIONS,0)

    def stale(self,now):
        return self.source_time is None or expired(now-self.source_time)

    def update(self,reading,now,age=0.):
        if reading is None or expired(age):
            self.reset()
            return unknown('扫描中断或过期')
        if self.stale(now):
            self.reset()
        self.source_time=now-max(age,0.)
        current=reading['decision']
        d=dict(current,status=current['status'].copy())
        if current['reason']:
            self.good=self.streak=0
            self.last_side=None
            self.free=dict.fromkeys(DIRECTIONS,0)
            return d
        self.good+=1
        side=d['side']
        self.streak=self.streak+1 if self.last_side==side else 1
        self.last_side=side
        for k in DIRECTIONS:
            self.free[k]=self.free[k]+1 if d['status'][k]=='outside' else 0
            if 0<self.free[k]<RECOVERY_SCANS:
                d['status'][k]='unknown'
                d['axis_m']=dict(d['axis_m'],**{k:None})
        if self.good<RECOVERY_SCANS:
            d['reason']='等待连续有效扫描'
            d['side']='unknown'
        elif side in ('left','right','both') and self.streak<RECOVERY_SCANS:
            d['side']='unknown'
        return d


def describe(d):
    states='  '.join(k+STATUS[d['status'][k]] for k in DIRECTIONS)
    return '  '.join(s for s in [states, '侧向复核 '+SIDE_LABELS[d['side']],d['reason']] if s)
