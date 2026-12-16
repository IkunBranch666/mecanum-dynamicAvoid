"""Lifecycle of the N10P driver and board temperature supervision."""
from pathlib import Path
import signal
import socket
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def thermal():
    c = int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) / 1000
    fan = {}
    for path in Path('/sys/class/hwmon').glob('hwmon*'):
        if (path/'name').read_text().strip() == 'pwmfan':
            fan['pwm'] = int((path/'pwm1').read_text())
            rpm = next(path.glob('fan*_input'), None)
            if rpm:
                fan['rpm'] = int(rpm.read_text())
            break
    if c >= 75 or c <= 0:
        raise RuntimeError(f'温度保护，结束检查 {c:.1f} °C')
    return c,fan

def driver_stop(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()

def on_stop(*_):
    raise KeyboardInterrupt

def start_lidar(stack, out):
    # Bind test prevents a second copy competing for the same data.
    for port in (2368,2369):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('',port))
    from ament_index_python.packages import get_package_prefix
    # A private build fixes the N10P zero-angle seam without replacing lidar_ws.
    exe = ROOT/'.runtime/n10p/lslidar_driver_node'
    if not exe.is_file():
        exe = Path(get_package_prefix('lslidar_driver'))/'lib/lslidar_driver/lslidar_driver_node'
    print('雷达驱动', exe, flush=True)
    config = ROOT/'config/lsn10p_net.yaml'
    log = stack.enter_context((out/'lidar.log').open('w'))
    proc = subprocess.Popen([str(exe),'--ros-args','-r','__node:=lslidar_driver_node',
                             '--params-file',str(config)],stdout=log,stderr=subprocess.STDOUT,
                            stdin=subprocess.DEVNULL, start_new_session=True)
    stack.callback(driver_stop, proc)
    return proc
