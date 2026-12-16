"""Linux UART transport and feedback protocol for RF4/F4C26."""

from contextlib import contextmanager
import fcntl
import os
import select
import struct
import termios
import time
from typing import NamedTuple


DEFAULT_PORT = "/dev/ttyCH341USB0"
FRAME_HEADER = b"\xaa\x55"
FEEDBACK_LENGTH = 36
FEEDBACK_IMU_VALID = 0x01
FEEDBACK_SERIAL_TIMED_OUT = 0x02
FEEDBACK_BATTERY_VALID = 0x04
FEEDBACK_ESTOP_LATCHED = 0x08
FEEDBACK_SERIAL_INHIBITED = 0x10
FEEDBACK_HAS_DIAGNOSTICS = 0x40
FEEDBACK_HAS_SERIAL_WATCHDOG = 0x80
VELOCITY_HEADER = FRAME_HEADER + b"\x0b\x50"
ESTOP_HEADER = FRAME_HEADER + b"\x05\x51"
ESTOP_FRAME = ESTOP_HEADER + bytes([sum(ESTOP_HEADER) & 0xFF])
COMMAND_PERIOD = 0.05
MAX_LINEAR_MM_S = 150
MAX_YAW_MRAD_S = 300


class BoardDiagnostics(NamedTuple):
    adc_pc2: int
    adc_vrefint: int
    battery_mv: int
    imu_status: int
    imu_id_68: int
    imu_id_69: int


class Feedback(NamedTuple):
    vx_mm_s: int
    vy_mm_s: int
    wz_mrad_s: int
    battery_percent: int
    flags: int = 0
    imu_axes: tuple[int, ...] | None = None
    diagnostics: BoardDiagnostics | None = None

    @property
    def has_serial_watchdog(self):
        return bool(self.flags & FEEDBACK_HAS_SERIAL_WATCHDOG)

    @property
    def estop_latched(self):
        return bool(self.flags & FEEDBACK_ESTOP_LATCHED)

    @property
    def serial_inhibited(self):
        return bool(self.flags & FEEDBACK_SERIAL_INHIBITED)


def velocity_frame(vx, vy, wz):
    payload = VELOCITY_HEADER + struct.pack(">hhh", vx, vy, wz)
    return payload + bytes([sum(payload) & 0xFF])


class FeedbackParser:
    """Find complete feedback frames across arbitrary serial read boundaries."""

    def __init__(self):
        self.buffer = bytearray()
        self.rejected = 0
        self.discarded_bytes = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            header = self.buffer.find(FRAME_HEADER)
            if header < 0:
                # Keep a possible first byte of the next header.
                keep = int(self.buffer[-1] == FRAME_HEADER[0])
                discard = len(self.buffer) - keep
                self.discarded_bytes += discard
                del self.buffer[:discard]
                break
            self.discarded_bytes += header
            del self.buffer[:header]
            if len(self.buffer) < FEEDBACK_LENGTH:
                break
            frame = self.buffer[:FEEDBACK_LENGTH]
            if frame[35] != 0x7D or frame[34] != (sum(frame[:34]) & 0xFF):
                self.rejected += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            flags = frame[33]
            imu_axes = None
            if flags & FEEDBACK_HAS_SERIAL_WATCHDOG and flags & FEEDBACK_IMU_VALID:
                imu_axes = struct.unpack_from(">hhhhhh", frame, 2)
            diagnostics = None
            if flags & FEEDBACK_HAS_SERIAL_WATCHDOG and flags & FEEDBACK_HAS_DIAGNOSTICS:
                diagnostics = BoardDiagnostics(*struct.unpack_from(">HHHBBB", frame, 20))
            frames.append(Feedback(*struct.unpack_from(">hhh", frame, 14), frame[32], flags, imu_axes, diagnostics))
            del self.buffer[:FEEDBACK_LENGTH]
        return frames


@contextmanager
def serial_port(path, writable):
    access = os.O_RDWR if writable else os.O_RDONLY
    fd = os.open(path, access | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError(f"串口 {path} 正被另一个实例占用") from error

        original = termios.tcgetattr(fd)
        settings = termios.tcgetattr(fd)
        settings[0] = settings[1] = settings[3] = 0
        settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        settings[4] = settings[5] = termios.B115200
        settings[6][termios.VMIN] = 1
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        try:
            termios.tcflush(fd, termios.TCIFLUSH)
            yield fd
        finally:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, original)
            except termios.error:
                # A USB disconnect can make restoring the device settings impossible.
                pass
    finally:
        os.close(fd)


def read_feedback(fd, parser, timeout):
    if not select.select([fd], [], [], max(0.0, timeout))[0]:
        return []
    try:
        data = os.read(fd, 4096)
    except BlockingIOError:
        return []
    if not data:
        raise ConnectionError("串口已断开")
    return parser.feed(data)


def write_frame(fd, frame, timeout=0.12):
    deadline = time.monotonic() + timeout
    remaining = memoryview(frame)
    while remaining:
        wait = deadline - time.monotonic()
        if wait <= 0 or not select.select([], [fd], [], wait)[1]:
            raise TimeoutError("串口写入超时")
        try:
            count = os.write(fd, remaining)
        except BlockingIOError:
            continue
        if count == 0:
            raise ConnectionError("串口未能写入")
        remaining = remaining[count:]


def send_stop(fd):
    frame = velocity_frame(0, 0, 0)
    written = 0
    last_error = None
    for _ in range(3):
        try:
            write_frame(fd, frame)
        except OSError as error:
            last_error = error
        else:
            written += 1
        time.sleep(0.04)
    if not written:
        raise RuntimeError("停车帧写入失败，请立即切断电机电源") from last_error
    print(f"已写入 {written} 帧零速度命令。", flush=True)


def request_emergency_stop(fd):
    # A burst gives the receiver a chance to resync past an incomplete previous frame.
    write_frame(fd, ESTOP_FRAME * 8)
    parser = FeedbackParser()
    sent_at = time.monotonic()
    deadline = sent_at + 0.5
    while (left := deadline - time.monotonic()) > 0:
        frames = read_feedback(fd, parser, left)
        if frames and frames[-1].estop_latched and time.monotonic() - sent_at >= 0.04:
            return
    raise RuntimeError("未收到 STM32 急停锁定反馈，请使用实体急停")
