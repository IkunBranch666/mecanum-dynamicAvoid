"""Recorded N10P scenes. The optional input is locked STM32 feedback only."""
from collections import deque
import json
import math
import os
from pathlib import Path
import select
import tempfile
import time
from types import SimpleNamespace

from passive.lidar_runtime import ROOT, thermal
from passive.shadow import DirectionView
from .bench import BenchLink, CENTER, NO_PAD, CONFLICT
from .permit import MOUNT

COUNT = 30
KEY = {CENTER: ' ', 0: 'w', 2: 'd'}
LABEL = {0: '前', 2: '右'}


def recordings(root):
    """Choose by acquisition quality, never by whether our computed verdict agrees."""
    selected = {}
    for path in sorted(root.glob('observe_*/summary.json')):
        if path.is_symlink() or path.parent.is_symlink():
            continue
        try:
            meta = json.loads(path.read_bytes())
            box = meta.get('box') or {}
            side = {'front': 0, 'right': 2}.get(box.get('direction'))
            if (side is None or meta.get('mode') != 'parked_review'
                    or meta.get('completed') is not True or meta.get('parked_ok') is not True
                    or meta.get('motion_output') is not False or meta.get('uart_tx_enabled') is not False
                    or meta['shadow']['max_abs_velocity'] != [0, 0, 0]
                    or meta['laser_xyz_yaw'] != [MOUNT[0], MOUNT[1], .19, MOUNT[2]]):
                continue
            duration = float(box['final_streak_s'])
            if math.isfinite(duration) and duration >= 3 and (
                    side not in selected or duration > selected[side][0]):
                selected[side] = duration, path.parent
        except (ValueError, KeyError, AttributeError, TypeError, OSError):
            continue
    if len(selected) != 2:
        raise ValueError('没有找到前方和右侧的静止扫描记录，结束回放。')
    return {side: item[1] for side, item in selected.items()}


def load_scene(folder):
    path = folder/'scan_samples.jsonl'
    if path.is_symlink():
        raise ValueError('不读取链接的扫描记录')
    with path.open(encoding='utf8') as stream:
        rows = deque(stream, maxlen=COUNT)
    if len(rows) != COUNT:
        raise ValueError('扫描记录不足')
    scene, last = [], None
    for line in rows:
        r = json.loads(line)
        stamp = r['stamp_ns']
        dt = stamp-last if last is not None else 100_000_000
        if (r['reason'] != 'ok' or not isinstance(stamp, int) or stamp <= 0
                or not 40_000_000 <= dt <= 160_000_000):
            raise ValueError('扫描记录中断或无效')
        msg = SimpleNamespace(header=SimpleNamespace(frame_id='laser'),
                              ranges=[math.inf if v is None else v for v in r['ranges']],
                              range_min=r['range_min'], range_max=r['range_max'],
                              angle_min=r['angle_min'], angle_increment=r['angle_increment'])
        scene.append((dt, msg))
        last = stamp
    return scene


def scene_masks(scene):
    # Recompute every scan through the same geometry and warmup as the live preview.
    view = DirectionView()
    stamp = 0
    masks = []
    for dt, msg in scene:
        stamp += dt
        view.scan(msg, MOUNT, stamp, stamp*1e-9, 0.)
        if view.reason not in ('warmup', 'ok'):
            raise ValueError('回放扫描不可用 '+view.reason)
        if view.mask is not None:
            masks.append(view.mask)
    if len(masks) != COUNT-2 or len({m & 5 for m in masks}) != 1:
        raise ValueError('记录中的前方或右侧判断不稳定，停止回放。')
    return masks


class Replay:
    """Freeze recorded scenes between inputs. Never use them for a live permit."""
    def __init__(self, masks):
        self.masks = masks
        self.events = []
        self.side = 0
        self.stage = 'center'
        self.view = DirectionView()
        self.clock = 0.
        self.switch(self.side)

    def switch(self, scene):
        for mask in self.masks[scene]:
            self.clock += .1
            self.view.accept_mask(mask, self.clock)

    def expect(self, code, expected):
        self.view.press(KEY[code])
        actual = self.view.status(self.clock)['result']
        self.events.append(dict(direction=LABEL[self.side], stage=self.stage, result=actual))
        if actual != expected:
            raise ValueError(f'回放与预期不一致，得到 {actual}，预期 {expected}')

    def advance(self, code):
        d = self.side
        arrow = '↑' if d == 0 else '→'
        if self.stage == 'center' and code == CENTER:
            self.expect(CENTER, 'CENTER')
            self.stage = 'block'
            return f'已确认回中。请按住十字键 {arrow}，等提示再松开。'
        if self.stage == 'block' and code == d:
            self.expect(d, 'BLOCK')
            self.switch(2-d)
            self.stage = 'hold'
            return f'{LABEL[d]}方受阻 BLOCK，切换记录，继续保持 {arrow}。'
        if self.stage == 'hold' and code == d:
            self.expect(d, 'RECENTER')
            self.stage = 'release'
            return '障碍移开后仍需回中 RECENTER。现在松开。'
        if self.stage == 'release' and code == CENTER:
            self.expect(CENTER, 'CENTER')
            self.stage = 'press'
            return f'已回中。请再按一次 {arrow}。'
        if self.stage == 'press' and code == d:
            self.expect(d, 'FOLLOW')
            self.stage = 'finish'
            return '重新输入后模拟放行 FOLLOW，请松开。'
        if self.stage == 'finish' and code == CENTER:
            self.expect(CENTER, 'CENTER')
            if d == 2:
                self.stage = 'done'
                return '两组方向回放已完成。'
            self.side = 2
            self.stage = 'center'
            return '前方完成，继续保持回中。'
        if (self.stage == 'hold' or code not in (CENTER, d)
                or self.stage == 'center' and code != CENTER):
            raise ValueError('方向或松开时机与提示不符，保持回中，结束本轮。')


def simulate(replay):
    for d in (0, 2):
        for code in (CENTER, d, d, CENTER, d, CENTER):
            replay.advance(code)
        print(LABEL[d]+'方  '+' → '.join(e['result'] for e in replay.events[-6:]), flush=True)


def read_pad(fd, replay, seconds, stats):
    link = BenchLink()
    start = check = time.monotonic()
    old = channel = None
    count = 0
    ready = False
    while replay.stage != 'done':
        now = time.monotonic()
        if now-check >= .5:
            stats['temperatures_c'].append(thermal()[0])
            check = now
        if not ready and now-start > 6:
            raise ValueError('未确认 48 字节专用锁定反馈和手柄回中。保持回中，勿按键。')
        if now-start >= seconds:
            raise ValueError('本轮超时，请保持回中。')
        if not select.select([fd], [], [], .005)[0]:
            if ready and not link.fresh(time.monotonic()*1000):
                raise ValueError('专用反馈超时，请保持回中。')
            continue
        data = os.read(fd, 4096)
        if not data:
            raise ConnectionError('串口断开，请保持回中。')
        streak = link.streak
        link.feed(data, time.monotonic()*1000)
        if ready and (link.streak < streak or link.streak > streak+1):
            raise ValueError('反馈不连续，请保持回中。')
        if not link.last or streak == link.streak:
            continue
        f = link.last
        if f.moving or not f.battery or f.ready or f.code == CONFLICT:
            raise ValueError('轮速、电量、许可状态或手柄通道异常，请保持回中。')
        if f.code == NO_PAD and not ready:
            count = 0
            continue
        if f.code not in KEY or (not ready and f.code != CENTER):
            raise ValueError('输入未回中、手柄断开或方向异常，请保持回中。')
        if f.code != CENTER:
            if channel is not None and f.channel != channel:
                raise ValueError('手柄通道变化，请保持回中。')
            channel = f.channel
        if ready and replay.stage == 'hold' and f.code != replay.side:
            raise ValueError('尚未验证持续按住，结束本轮。')
        count = count+1 if old == f.code else 1
        old = f.code
        stats.update(locked_frames=link.valid, channel=channel)
        required = 15 if not ready or replay.stage == 'hold' else 5
        if count >= required and link.streak >= required:
            if not ready:
                print('已连续收到专用锁定反馈，仅在电机已物理断开时继续。', flush=True)
                ready = True
            text = replay.advance(f.code)
            count = 0
            if text:
                print(text, flush=True)


def run(seconds, stm32):
    start_temp = thermal()[0]
    folders = recordings(ROOT/'.run')
    stats = dict(input='locked_stm32' if stm32 else 'simulated', live_lidar=False,
                 uart_tx_enabled=False, motion_output=False, completed=False,
                 sources={LABEL[d]: f.name for d, f in folders.items()},
                 scans_per_scene=COUNT, temperatures_c=[start_temp])
    print('仅限电机已物理断开的台架。雷达历史回放，串口只读。核验期间保持回中，勿按键。' if stm32 else
          '雷达历史回放，模拟按键。不开串口，不启动雷达。', flush=True)
    for d in (0, 2):
        print(f'{LABEL[d]}方记录 {folders[d].name}，末尾 {COUNT} 圈', flush=True)
    replay = Replay({d: scene_masks(load_scene(f)) for d, f in folders.items()})
    out = Path(tempfile.mkdtemp(dir=ROOT/'.run', prefix='pad_replay_'))
    try:
        stats['temperatures_c'].append(thermal()[0])
        if stm32:
            from hardware.rf4_uart import DEFAULT_PORT, serial_port
            with serial_port(DEFAULT_PORT, writable=False) as fd:
                read_pad(fd, replay, seconds, stats)
        else:
            simulate(replay)
        stats['temperatures_c'].append(thermal()[0])
        stats['completed'] = replay.stage == 'done'
        print('本地回放完成，未测试实车制动。', flush=True)
    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as exc:
        stats['error'] = str(exc) or 'interrupted'
        raise
    finally:
        stats.update(events=replay.events, stage=replay.stage)
        (out/'summary.json').write_text(json.dumps(stats, ensure_ascii=False, indent=2)+'\n', encoding='utf8')
        print(f"最高板温 {max(stats['temperatures_c']):.1f} °C", out/'summary.json', flush=True)
