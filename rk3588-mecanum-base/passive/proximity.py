"""Static N10P proximity display. No actuator interfaces or command messages."""
import math

# Nav2 body envelope (+15 mm padding on each edge), metres.
HALF_X, HALF_Y = .170 + .015, .130 + .015
NEAR, WATCH = .15, .30     # visual bands only, not stopping distances
TIMEOUT = .30
NAMES = ('前', '左前', '左', '左后', '后', '右后', '右', '右前')
LEVELS = {'near':'近距', 'watch':'留意', 'outside':'范围外', 'unknown':'未知'}


def gap(x, y):
    """Euclidean gap from return to the padded footprint. Inside is zero."""
    return math.hypot(max(abs(x)-HALF_X, 0.), max(abs(y)-HALF_Y, 0.))


def outline(offset):
    """Samples of the constant-distance contour around the padded rectangle."""
    corners = [(HALF_X,HALF_Y),(-HALF_X,HALF_Y),(-HALF_X,-HALF_Y),(HALF_X,-HALF_Y)]
    result = []
    for i, (x, y) in enumerate(corners):
        for j in range(13):
            a = math.radians(90*i + 7.5*j)
            result.append((x+offset*math.cos(a), y+offset*math.sin(a)))
    return result + result[:1]


def band(distance):
    if distance is None:
        return 'unknown'
    return 'near' if distance <= NEAR else ('watch' if distance <= WATCH else 'outside')


def expired(age):
    return not math.isfinite(age) or age < -.05 or age > TIMEOUT


def evaluate(msg, mount, *, projected=None):
    if (msg.header.frame_id != 'laser' or not msg.ranges or
            not all(math.isfinite(v) for v in (msg.angle_min, msg.angle_increment,
                                               msg.range_min, msg.range_max, *mount)) or
            not msg.angle_increment or msg.range_max <= msg.range_min):
        raise ValueError('无效扫描或坐标系')
    dx, dy, yaw = mount
    dist_min = [None]*8
    occupancy = [set() for _ in NAMES]
    points = []
    rear = 0
    for i,r in enumerate(msg.ranges):
        if not math.isfinite(r) or not max(.2, msg.range_min) <= r <= msg.range_max:
            continue
        laser_angle = msg.angle_min + i * msg.angle_increment
        angle = laser_angle + yaw
        x = dx + r*math.cos(angle)
        y = dy + r*math.sin(angle)
        if projected is not None:
            projected.append((x, y, angle))
        clearance = gap(x, y)
        # Directions describe beams, measured from the laser in body-aligned axes.
        # Split each 45 degree sector into five cells to flag gaps.
        cell = int(((math.degrees(angle)+22.5) % 360) / 9) % 40
        sector = cell // 5
        occupancy[sector].add(cell)
        if dist_min[sector] is None or clearance < dist_min[sector]:
            dist_min[sector] = clearance
        rear += int(120 < math.degrees(laser_angle)%360 < 230)
        points.append((clearance,x,y,r,math.degrees(laser_angle)%360,sector))
    levels = []
    for cells,d in zip(occupancy,dist_min):
        level = band(d)
        # Do not present an incomplete view as unobstructed. Keep any near alerts.
        if len(cells)<5 and level=='outside':
            level='unknown'
        levels.append(level)
    closest = None
    if points:
        d,x,y,r,deg,sector = min(points)
        closest = dict(gap_m=round(d,4),x_m=round(x,4),y_m=round(y,4),
                       range_m=round(r,4),deg=round(deg,2),sector=NAMES[sector])
    return dict(valid=len(points),former_mask=rear,coverage_cells=sum(map(len,occupancy)),
                nearest=closest,levels=dict(zip(NAMES,levels)),
                gaps_m={name:round(d,4) if d is not None else None for name,d in zip(NAMES,dist_min)})
