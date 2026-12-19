"""Run as an ordinary user inside the image via static qemu-aarch64."""
import ctypes
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import tomllib

os.chdir('/home/orangepi/robot')
sys.path[:0] = ['/usr/local/lib/duck-gateway', '/home/orangepi/duckweb']
import agent
import gateway_bus
import robot_control
import duckconsole

assert ctypes.sizeof(gateway_bus.Motion) == 96
assert os.access('/run/duck-gateway/transaction', os.W_OK)
assert not os.stat('/run/duck-gateway/transaction').st_size
assert os.access('duck.toml', os.W_OK)
assert agent.load_config('active.toml')[0]['bus']['port'] == '/dev/pdb-uart7'
for name in ['robotd', 'robotctl', 'padd', 'tofd', 'sounds-gen']:
    subprocess.run(['/qemu', '/lib/ld-linux-aarch64.so.1', '--list', './'+name], check=True,
                   stdout=subprocess.PIPE)
for path in [Path('/usr/local/lib/duck-gateway'), Path('/home/orangepi/duckweb')]:
    for f in path.glob('*.py'):
        compile(f.read_bytes(), f, 'exec')
os.environ['ORT_DYLIB_PATH'] = str(next(Path.cwd().glob('onnxruntime-*/lib/libonnxruntime.so')))
sock = '/tmp/robotd.sock'


def rpc(method, params=None):
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(4)
        s.connect(sock)
        s.sendall(json.dumps(dict(jsonrpc="2.0", id=1, method=method, params=params or {})).encode()+b'\n')
        r = json.loads(s.makefile().readline())
        assert 'result' in r, (method, r)
        return r['result']


for policies in (False, True):
    cfg = Path('duck.toml').read_text()
    if policies:
        cfg += Path('walk.toml').read_text()
        assert tomllib.loads(cfg)['control']['hz'] == 50
    Path('/tmp/test.toml').write_text(cfg)
    p = subprocess.Popen(['/qemu', './robotd', '--params', '/tmp/test.toml', '--fake', '--socket', sock])
    try:
        for _ in range(150):
            assert p.poll() is None
            if os.path.exists(sock):
                h = rpc('robot.health')
                if (h.get('control_loop') or {}).get('ticks', 0) > 15:
                    break
            time.sleep(.1)
        else:
            raise AssertionError('no control ticks')
        print('health', h, flush=True)
        if policies:
            assert len(duckconsole.live_robot('robot.state')['joints']) == 15
            console = robot_control.RobotControl(duckconsole.live_robot, Path('/tmp/test.toml')).status()
            print("console", console["models"])
            assert len(console["servos"]) == 15
            assert len([m for m in console["models"] if m["state"] == "loaded"]) == 5
            assert h['healthy'] and h['control_loop']['target_hz'] == 50
            time.sleep(3.2)
            for method, args in [('robot.mode', {}), ('robot.head', {'head_yaw': .1}),
                                 ('robot.mouth', {'open': .25}), ('robot.move', {'vx': 0.,'vy': 0.,'vyaw': 0.}),
                                 *[robot_control.COMMANDS[x] for x in ['stand','walk','sit','sit','pick','roulade','walk_off']],
                                 ('robot.relax', {})]:
                result = rpc(method, args)
                if method in ('robot.enable','robot.relax','robot.init','robot.do'):
                    print(method, args, result, flush=True)
                    assert result['accepted']
                    delay = {'robot.init':2.6, 'robot.enable':2.5, 'robot.do':4.5}.get(method, .25)
                    labels = set()
                    end = time.monotonic() + delay
                    while time.monotonic() < end:
                        labels.add(duckconsole.live_robot('robot.state')['policy'])
                        time.sleep(.1)
                    print('active', labels, flush=True)
                    if method == 'robot.enable' and args['on']:
                        moving = set()
                        for _ in range(14):
                            rpc("robot.move", dict(vx=.15, vy=0., vyaw=0.))
                            moving.add(duckconsole.live_robot("robot.state")["policy"])
                        rpc("robot.stop")
                        print("moving", moving, flush=True)
                        time.sleep(.5)
                    if method == "robot.do":
                        assert labels.intersection({"sit","rise"} if args['skill']=="sit_toggle" else {args['skill']})
    finally:
        if p.poll() is None:
            p.send_signal(signal.SIGTERM)
        assert p.wait(timeout=8) == 0
        Path(sock).unlink(missing_ok=True)
Path('/tmp/test.toml').unlink()
