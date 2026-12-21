"""Stationary hand diagnostics for the dedicated, locked NO_PWM firmware only."""
import argparse
from binascii import crc_hqx
from contextlib import ExitStack
import json
import os
from pathlib import Path
import select
import signal
import tempfile
import time

from .bench import BenchLink, LinkCheck, NO_PAD, CONFLICT, CENTER

DIRECTIONS = ('前', '右前', '右', '右后', '后', '左后', '左', '左前', '原地旋转', '混合方向')
SEND_BUDGET_MS = 15
PARTIAL_WAIT_MS = 8
SPECIAL = {NO_PAD: '未收到有效手柄输入', CONFLICT: '双通道冲突', CENTER: '回中'}


def monotonic_ms():
    return time.monotonic_ns() / 1.e6


class Preview:
    """The only writable path accepts a freshly encoded direction bitmap."""
    def __init__(self, fd, exchange=False):
        self.fd = fd
        self.exchange = exchange
        self.check = None
        self.link = BenchLink(group_pairs=True)
        self.partial_waits = self.completed_waits = self.compute_arrivals = 0
        self.max_prepare_ms = 0.
        self.sent = self.acks = self.scans = self.vetoes = self.usable = 0
        self.last_ack = None
        self.last_reason = 'waiting'
        self.local = None
        self.last_scan = None

    def validate_feedback(self, f):
        if self.exchange and (f.moving or not f.battery):
            raise RuntimeError('检测到非零轮速或电量为零，停止回传')

    def wire_packet(self, packet):
        return packet

    def poll(self, clock=monotonic_ms):
        if select.select([self.fd], [], [], 0)[0]:
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise ConnectionError('串口已断开')
            now = clock()
            epoch = self.link.epoch
            self.link.feed(chunk, now)
            if self.check and self.check.last_tx is not None and self.link.epoch != epoch:
                raise RuntimeError('锁定反馈连续性中断，停止回传。原因 '+str(self.link.last_reset))
            for f in self.link.batch:
                self.validate_feedback(f)
                if self.check:
                    self.check.feedback(f)
            if self.link.confirmed(now) and self.link.last.seq != self.last_ack:
                self.last_ack = self.link.last.seq
                self.acks += 1
        if self.check and self.check.last_tx is not None and not self.link.fresh(clock()):
            raise RuntimeError('串口反馈超时，不能据此确认许可失效')

    def _drain(self, start, clock):
        """Finish an in-flight record without extending the scan deadline."""
        waiting = False
        end = min(start+SEND_BUDGET_MS, clock()+PARTIAL_WAIT_MS)
        while True:
            remaining = end-clock()
            if self.link.buffer and not waiting:
                waiting = True
                self.partial_waits += 1
            timeout = max(0., remaining*.001) if self.link.buffer else 0.
            if not select.select([self.fd], [], [], timeout)[0]:
                if self.link.buffer:
                    return 'partial_feedback_timeout'
                if waiting:
                    self.completed_waits += 1
                return None
            if remaining <= 0:
                return 'rx_backlog'
            self.poll(clock)

    def _cancel(self, reason):
        self.local = None
        self.last_reason = reason
        pending = len(self.link.buffer)
        self.link.reset(reason)
        if self.check and self.check.last_tx is not None:
            raise RuntimeError(f'停止回传。原因 {reason}，待拼接 {pending}/48 字节')

    def diagnostics(self):
        return dict(**self.link.diagnostics(), partial_waits=self.partial_waits,
                    completed_waits=self.completed_waits, arrivals_during_compute=self.compute_arrivals,
                    max_prepare_ms=round(self.max_prepare_ms, 2))

    def scan(self, msg, now, ros_ns, sources, clock=monotonic_ms):
        self.scans += 1
        self.last_scan = now
        # poll() may have returned just the prefix. A partial record is never
        # permission to use an older lock state, even during a healthy run.
        if self.exchange:
            reason = self._drain(now, clock)
            if reason:
                return self._cancel(reason)
        at = clock() if self.exchange else now
        if not 0 <= at-now < SEND_BUDGET_MS:
            return self._cancel('prepare_deadline')
        epoch = self.link.epoch
        d = self.link.scan(msg, at, ros_ns+round((at-now)*1e6), sources)
        self.last_reason = d.reason
        self.local = d.mask if d.reason == 'ok' else None
        self.usable += int(self.local is not None)
        if self.check and not self.check.before_scan(d):
            return
        if not self.exchange or not d.packet:
            return
        b = d.packet
        # No arbitrary serial command API. Never retry a partial/delayed packet.
        if (len(b) != 15 or b[:5] != b'\xaa\x55\x0f\x52\x01'
                or b[5] > 15 or int.from_bytes(b[8:10], 'big') != d.sequence
                or int.from_bytes(b[10:12], 'big') != ((0x8000 | d.mask) if d.reason == 'ok' else 0)
                or d.mask & ~0x03ff or crc_hqx(b[:12], 0xffff) != int.from_bytes(b[12:14], 'big')
                or sum(b[:14]) & 255 != b[14]):
            raise ValueError('方向许可包校验失败')
        # Geometry can overlap the next 48-byte feedback. Consume and validate
        # it now, including any unsafe state, before writing the original decision.
        b = self.wire_packet(b)
        count = self.link.valid
        reason = self._drain(now, clock)
        self.compute_arrivals += self.link.valid-count
        current = clock()
        elapsed = current-now
        self.max_prepare_ms = max(self.max_prepare_ms, elapsed)
        if reason:
            return self._cancel(reason)
        if not 0 <= elapsed < SEND_BUDGET_MS:
            return self._cancel('prepare_deadline')
        if self.link.epoch != epoch or not self.link.fresh(current) or self.link.buffer:
            return self._cancel('feedback_changed')
        if d.reason == 'ok':
            stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
            if (ros_ns-stamp)*1.e-6+elapsed >= 55:
                return self._cancel('scan_too_old_before_send')
        if select.select([self.fd], [], [], 0)[0]:
            return self._cancel('new_feedback_before_send')
        if os.write(self.fd, b) != len(b):
            raise ConnectionError('许可包未完整写出，结束本轮')
        self.link.record_send(d, current)
        if self.check:
            self.check.sent(d, current)
        self.sent += 1
        self.vetoes += int(d.reason != 'ok')

    def describe(self, now):
        f = self.link.fresh(now)
        if not f:
            return '等专用锁定反馈，未识别到 NO_PWM 固件或反馈中断'
        label = SPECIAL[f.code] if f.code in SPECIAL else DIRECTIONS[f.code]
        text = f'急停锁定  电量 {f.battery}%  手柄 {label}'
        if self.check:
            return text+'  '+self.check.status()
        if f.channel and f.code != CENTER:
            text += f' (ID {f.channel})'
        if self.last_scan is None or now-self.last_scan >= 160 or self.local is None:
            return text+'  暂无有效扫描'
        if self.exchange:
            if not self.link.confirmed(now):
                return text+'  等 STM32 确认'
            text += f'  STM32 已确认 #{f.seq}'
            mask = f.mask
        else:
            text += '  本地预览'
            mask = self.local
        if f.code < 10:
            text += '  本方向未见阻挡' if mask & (1 << f.code) else '  本方向受阻'
        return text


def subscribe(node, preview, topic='/scan'):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    def accept(msg):
        preview.poll()
        count = node.count_publishers(topic)
        now = monotonic_ms()
        preview.scan(msg, now, node.get_clock().now().nanoseconds, count)

    return node.create_subscription(LaserScan, topic, accept, qos_profile_sensor_data)


def main():
    ap = argparse.ArgumentParser(description='N10P 历史回放或 NO_PWM 台架静止联调，默认只读', allow_abbrev=False)
    ap.add_argument('--seconds', type=int, default=20, choices=range(5, 121), metavar='5..120')
    ap.add_argument('--exchange-locked', action='store_true',
                    help='仅向持续急停锁定的 NP 实验固件返回方向位图，禁止真车运动')
    modes = ap.add_mutually_exclusive_group()
    modes.add_argument('--verify-link', action='store_true',
                       help='配合 --exchange-locked 验证连续回执、停发失效及恢复，仅限电机已断开的独立台架')
    modes.add_argument('--replay', action='store_true',
                       help='回放已存前方和右侧扫描，模拟按键，不开串口、不启动雷达')
    modes.add_argument('--replay-stm32', action='store_true',
                       help='仅限物理断开电机的 NO_PWM 台架。只读 STM32 真实按键并回放已存扫描')
    opt = ap.parse_args()
    if opt.verify_link and not opt.exchange_locked:
        ap.error('仅对已断开全部电机的 NO_PWM 台架显式使用 --exchange-locked --verify-link')
    if opt.exchange_locked and (opt.replay or opt.replay_stm32):
        ap.error('历史回放禁止回传方向位图')
    if os.environ.get('C26_PREVIEW_DOMAIN') != '96' or os.environ.get('ROS_DOMAIN_ID') != '96':
        ap.error('请使用 bash hand_preview.sh')
    if opt.replay or opt.replay_stm32:
        from .pad_replay import run
        return run(opt.seconds, opt.replay_stm32)
    import rclpy
    from hardware.rf4_uart import serial_port, DEFAULT_PORT
    from passive.lidar_runtime import ROOT, start_lidar, thermal, on_stop
    out = Path(tempfile.mkdtemp(dir=ROOT/'.run', prefix='hand_'))
    stats = dict(exchange=opt.exchange_locked, temperatures_c=[], completed=False,
                 motion_output=False, verify_link=opt.verify_link)
    print('请确认电机已物理断开，保持回中。正在核验专用锁定反馈。', '仅回传方向位图' if opt.exchange_locked else '串口只读', out, flush=True)
    with ExitStack() as stack:
        stats['temperatures_c'].append(thermal()[0])
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        signal.signal(signal.SIGTERM, on_stop)
        signal.signal(signal.SIGINT, on_stop)
        node = rclpy.create_node('c26_locked_preview')
        stack.callback(node.destroy_node)
        # Check the device read-only first, then recheck after reopening.
        initial = stack.enter_context(ExitStack())
        preview = Preview(initial.enter_context(serial_port(DEFAULT_PORT, writable=False)))
        def check_nodes():
            if node.count_publishers('/cmd_vel') or node.count_subscribers('/cmd_vel'):
                raise RuntimeError('发现运动节点，停止联调')
        try:
            def identify(seconds):
                start = time.monotonic()
                while time.monotonic()-start < seconds:
                    preview.poll()
                    rclpy.spin_once(node, timeout_sec=.005)
                check_nodes()
                if node.count_publishers('/scan'):
                    raise RuntimeError('发现已有扫描源，请勿重复启动')
                f = preview.link.fresh(monotonic_ms())
                if not f or preview.link.streak < 8:
                    raise RuntimeError('未识别连续 48 字节 NO_PWM 锁定反馈，保持回中。原固件仅支持被动观察')
                if opt.exchange_locked and (f.moving or not f.battery or f.ready):
                    raise RuntimeError('请确认轮速为零、电池有效且无其他程序回传位图')
                if opt.verify_link and f.code not in (CENTER, NO_PAD):
                    raise RuntimeError('请保持手柄回中')
                stats['temperatures_c'].append(thermal()[0])
                return f

            identify(1.2)
            if opt.exchange_locked:
                initial.close()
                preview = Preview(stack.enter_context(serial_port(DEFAULT_PORT, writable=True)))
                f = identify(.6)
                preview.link.encoder.seq = f.seq
                if opt.verify_link:
                    preview.check = LinkCheck()
                    preview.check.feedback(f)
            subscribe(node, preview)
            driver = start_lidar(stack, out)
            preview.exchange = opt.exchange_locked
            begin = next_check = next_print = time.monotonic()
            while time.monotonic()-begin < opt.seconds:
                preview.poll()
                rclpy.spin_once(node, timeout_sec=.001 if preview.exchange else .005)
                now = time.monotonic()
                if driver.poll() is not None:
                    raise RuntimeError('雷达驱动退出')
                if now >= next_check:
                    check_nodes()
                    if node.count_publishers('/scan') > 1:
                        raise RuntimeError('扫描源不唯一')
                    temp, _ = thermal()
                    stats['temperatures_c'].append(temp)
                    next_check = now+.5
                if preview.check and preview.check.done:
                    break
                if now >= next_print:
                    print(f'{temp:.1f} °C  '+preview.describe(monotonic_ms()), flush=True)
                    next_print = now+.22
            if preview.check and not preview.check.done:
                raise RuntimeError('未完成双向确认，当前阶段 '+preview.check.status())
            if (not preview.usable or not preview.link.fresh(monotonic_ms())
                    or opt.exchange_locked and not preview.acks):
                raise RuntimeError('本轮没有可核对的扫描或确认')
            stats['temperatures_c'].append(thermal()[0])
            stats['completed'] = True
        except (Exception, KeyboardInterrupt) as exc:
            stats['error'] = str(exc) or '用户中断'
            raise
        finally:
            preview.exchange = False
            if preview.check:
                stats['link'] = preview.check.report()
                stats['link']['passed'] = stats['completed'] and preview.check.done
            stats.update(uart=preview.diagnostics(), valid=preview.link.valid, invalid=preview.link.invalid, gaps=preview.link.breaks,
                         scans=preview.scans, usable=preview.usable, bitmap_tx=preview.sent, invalidations=preview.vetoes,
                         acknowledgements=preview.acks, last_reason=preview.last_reason)
            (out/'summary.json').write_text(json.dumps(stats, ensure_ascii=False, indent=2)+'\n', encoding='utf8')
            print('有效反馈', preview.link.valid, '发送位图', preview.sent, '确认', preview.acks, flush=True)
            if opt.verify_link:
                if preview.check:
                    print('预热', preview.check.warmup, '连续确认', preview.check.matches,
                          '分包收齐', preview.completed_waits, '/', preview.partial_waits,
                          '合并双帧', preview.link.pairs, '异常', dict(preview.link.reasons), flush=True)
                print('静止通信核对', '通过' if stats['completed'] else '未通过', '未进行实车制动测试。', flush=True)
                print(out/'summary.json', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        raise SystemExit(str(exc))
