"""Explicit HA v2 profile. No velocity, unlock or ROS command channel."""
import argparse
from binascii import crc_hqx
from collections import deque
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import tempfile
import time

from .bench import BenchLink, CENTER, CONFLICT, NO_PAD
from .hand_preview import Preview, DIRECTIONS, SPECIAL, monotonic_ms, subscribe


class HandAssist(Preview):
    def __init__(self, fd):
        super().__init__(fd)
        self.link = BenchLink(group_pairs=True, assisted=True)
        self.live = False
        self.session_epoch = None
        self.confirmed_seq = None
        self.pending = None
        self.last_tx_ms = None
        self.arm_seen = False
        self.blocked_reports = 0
        self.feedback_tail = deque(maxlen=64)
        self.feedback_stop = None

    def preflight(self, now):
        f = self.link.fresh(now)
        if not f or self.link.streak < 8:
            raise RuntimeError('未收到连续的 HA v2 反馈，请核实固件及供电')
        if not f.locked or f.moving or not f.battery or f.ready or f.code != CENTER:
            raise RuntimeError('启动要求急停锁定、静止、电池有效、手柄在线且回中、无既有许可')
        return f

    def start(self, now):
        f = self.preflight(now)
        self.link.encoder.seq = self.confirmed_seq = f.seq
        self.exchange = True

    def _stop(self, reason, message):
        self.feedback_stop = reason
        raise RuntimeError(message)

    def validate_feedback(self, f):
        # HA v2 clears the pad snapshot when the MCU latches. FF alone
        # cannot identify a USB disconnect, a Y press or an encoder stall.
        self.feedback_tail.append(f)
        if f.locked and self.arm_seen:
            detail = '，该帧无有效手柄输入' if f.code == NO_PAD else ''
            if f.moving:
                detail += '，锁定帧仍有非零速度反馈'
            self._stop('relocked', f'STM32 已重新锁定，电量 {f.battery}%{detail}。HA v2 未上报锁定原因')
        if not f.battery:
            self._stop('zero_battery', 'STM32 回传电量为 0%，停止本轮')
        if f.code == NO_PAD:
            self._stop('no_pad', '本帧无有效手柄输入，停止本轮')
        if f.code == CONFLICT:
            self._stop('pad_conflict', '两个手柄通道同时有方向输入，停止本轮')
        if f.locked and f.moving:
            self._stop('locked_motion', '急停锁定时收到非零速度反馈，停止本轮')
        if not self.exchange:
            if not f.locked or f.ready:
                raise RuntimeError('只读检查期间出现解锁或其他许可源')
            return
        if not f.locked:
            if not self.live or not f.ready or not self.acks:
                raise RuntimeError('未确认本次握手或许可已失效')
            self.arm_seen = True
        elif f.code != CENTER:
            raise RuntimeError('锁定期间请保持回中')
        self.blocked_reports += int(bool(f.gate & 0x20))
        if self.pending is not None and f.seq == self.pending[0]:
            seq, mask, issued = self.pending
            if (not 0 <= f.at-issued < 160 or f.ready != (self.sent >= 3)
                    or f.mask != (mask if f.ready else 0)):
                raise RuntimeError('位图确认异常或超时')
            self.confirmed_seq = seq
            self.live = f.ready
            self.accepted_mask = f.mask
            self.pending = None
        elif (f.seq != self.confirmed_seq or f.ready != self.live
              or f.mask != (self.accepted_mask if self.live else 0)):
            raise RuntimeError('许可失效或出现未知方向位图')

    def poll(self, clock=monotonic_ms):
        super().poll(clock)
        if self.sent:
            now = clock()
            if not self.link.fresh(now) or self.session_epoch != self.link.epoch:
                raise RuntimeError('串口连续性中断，停止发放许可')
            if now-self.last_tx_ms >= 160:
                raise RuntimeError('新扫描或回执超时，停止发放许可')

    def _cancel(self, reason):
        super()._cancel(reason)
        if self.sent:
            raise RuntimeError('停止发放许可，原因 '+reason)

    def wire_packet(self, packet):
        # Called only after full length, checksum, sequence and bit validation.
        if self.last_reason != 'ok' or self.pending is not None:
            raise RuntimeError('没有有效扫描或上一帧缺少回执')
        payload = b'\xaa\x55\x0f\x53\x02' + packet[5:12]
        payload += crc_hqx(payload, 0xffff).to_bytes(2, 'big')
        return payload + bytes([sum(payload) & 255])

    def scan(self, msg, now, ros_ns, sources, clock=monotonic_ms):
        before = self.sent
        super().scan(msg, now, ros_ns, sources, clock)
        if self.sent != before:
            if not before:
                self.session_epoch = self.link.epoch
            self.pending = self.link.expected
            self.last_tx_ms = self.pending[2]
        elif self.sent:
            raise RuntimeError('未能连续更新方向许可，结束本轮')

    def feedback_report(self):
        """Render only after exchange has stopped. Times are host observations."""
        if not self.feedback_tail:
            return dict(feedback_stop=self.feedback_stop, last_feedback=None, feedback_tail=[])
        last = self.feedback_tail[-1]
        rows = [dict(ms_before_last=round(last.at-f.at, 2), token=f.token,
                     code=f.code, pad=SPECIAL[f.code] if f.code in SPECIAL else DIRECTIONS[f.code],
                     channel=f.channel, locked=f.locked, gate=f.gate, ready=f.ready,
                     mask=f.mask, seq=f.seq, battery=f.battery, moving=f.moving)
                for f in self.feedback_tail]
        return dict(feedback_stop=self.feedback_stop, last_feedback=rows[-1], feedback_tail=rows)

    def describe(self, now):
        f = self.link.fresh(now)
        if not f:
            return '等待 HA v2 反馈'
        key = SPECIAL[f.code] if f.code in SPECIAL else DIRECTIONS[f.code]
        mode = '急停锁定' if f.locked else '手柄控制'
        state = {0x40: '无许可', 0xc0: '需回中', 0xe0: '受阻，需回中',
                 0x80: '等待输入', 0x90: '跟随手柄'}[f.gate]
        areas = '等待扫描' if self.local is None else '受限方向 ' + (
            '、'.join(k for n, k in enumerate(DIRECTIONS) if not self.local & (1 << n)) or '无')
        return f'HA v2  {mode}  电量 {f.battery}%  手柄 {key}  {state}  {areas}  确认 {self.acks}'


def main():
    ap = argparse.ArgumentParser(description='C26 HA v2，默认只读。启用许可后本地手柄可驱动电机。', allow_abbrev=False)
    ap.add_argument('--seconds', type=int, default=20, choices=range(5, 121), metavar='5..120')
    ap.add_argument('--enable-permits', action='store_true', help='显式允许回传方向位图，需人工监护')
    opt = ap.parse_args()
    if os.environ.get('C26_ASSIST_DOMAIN') != '97' or os.environ.get('ROS_DOMAIN_ID') != '97':
        ap.error('请使用 bash hand_assist.sh')
    import rclpy
    from hardware.rf4_uart import DEFAULT_PORT, serial_port
    from passive.lidar_runtime import ROOT, start_lidar, thermal, on_stop

    out = Path(tempfile.mkdtemp(dir=ROOT/'.run', prefix='assist_'))
    stats = dict(permits=opt.enable_permits, temperatures_c=[thermal()[0]], completed=False)
    print('手柄可驱动电机，人工监护' if opt.enable_permits else '串口只读，不发许可', out, flush=True)
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        signal.signal(signal.SIGTERM, on_stop)
        signal.signal(signal.SIGINT, on_stop)
        node = rclpy.create_node('c26_hand_assist')
        stack.callback(node.destroy_node)

        def check_nodes(allowed):
            if node.count_publishers('/cmd_vel') or node.count_subscribers('/cmd_vel'):
                raise RuntimeError('发现运动节点')
            if node.count_publishers('/scan') > allowed:
                raise RuntimeError('发现其他扫描源')

        def identify(p, seconds):
            until = time.monotonic()+seconds
            while time.monotonic() < until:
                p.poll()
                rclpy.spin_once(node, timeout_sec=.003)
            check_nodes(0)
            stats['temperatures_c'].append(thermal()[0])
            p.preflight(monotonic_ms())

        initial = stack.enter_context(ExitStack())
        preview = HandAssist(initial.enter_context(serial_port(DEFAULT_PORT, writable=False)))
        try:
            identify(preview, 1.2)
            if opt.enable_permits:
                initial.close()
                preview = HandAssist(stack.enter_context(serial_port(DEFAULT_PORT, writable=True)))
                identify(preview, .6)
                preview.start(monotonic_ms())
            subscribe(node, preview)
            driver = start_lidar(stack, out)
            begin = next_check = next_print = time.monotonic()
            while time.monotonic()-begin < opt.seconds:
                preview.poll()
                rclpy.spin_once(node, timeout_sec=.001)
                now = time.monotonic()
                if driver.poll() is not None:
                    raise RuntimeError('雷达驱动退出')
                if now >= next_check:
                    check_nodes(1)
                    temp = thermal()[0]
                    stats['temperatures_c'].append(temp)
                    next_check = now+.5
                if now >= next_print:
                    print(f'{temp:.1f} °C  '+preview.describe(monotonic_ms()), flush=True)
                    next_print = now+.4
            now_ms = monotonic_ms()
            if (preview.usable < 8 or preview.local is None or not preview.link.fresh(now_ms)
                    or now_ms-preview.last_scan >= 160 or opt.enable_permits and preview.acks < 8):
                raise RuntimeError('有效扫描、串口反馈或确认不足')
            stats['completed'] = True
        except (Exception, KeyboardInterrupt) as exc:
            stats['error'] = str(exc) or '用户中断'
            raise
        finally:
            preview.exchange = False
            stats.update(preview.feedback_report())
            stats.update(uart=preview.diagnostics(), valid=preview.link.valid,
                         invalid=preview.link.invalid, scans=preview.scans, usable=preview.usable,
                         bitmap_tx=preview.sent, acknowledgements=preview.acks,
                         arm_seen=preview.arm_seen, blocked_reports=preview.blocked_reports,
                         last_reason=preview.last_reason)
            (out/'summary.json').write_text(json.dumps(stats, ensure_ascii=False, indent=2)+'\n', encoding='utf8')
            if stats['last_feedback'] and not stats['completed']:
                f = stats['last_feedback']
                print('末次有效反馈', '锁定' if f['locked'] else '未锁定',
                      '电量', str(f['battery'])+'%', '手柄', f['pad'],
                      '车体速度', '非零' if f['moving'] else '零', flush=True)
            print('已结束，发送位图', preview.sent, '有效扫描', preview.usable, '确认', preview.acks,
                  '曾解锁', preview.arm_seen, out/'summary.json', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        raise SystemExit(str(exc))
