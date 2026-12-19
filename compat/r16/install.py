#!/usr/bin/python3
"""HD-1910 r16 only. Run from the extracted package as root."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import tarfile
import tomllib

KERNEL = '6.6.98-sun60iw2'
ROBOT = 'home/orangepi/robot/'
CONF = ROBOT + 'duck.toml'
BOOT = 'boot/orangepiEnv.txt'
BIN = ROBOT + 'robotd-runtime/hd1910/robotd'
UNITS = 'home/orangepi/.config/systemd/user/'
ENABLE = 'etc/systemd/system/multi-user.target.wants/pdb-uart7.service'
MASK = 'etc/systemd/system/serial-getty@ttyS7.service'
STOCK = '806cf83e2345cfeedfd17db786bfd4d99b330a6b33bede8b1ec05c4f5f69f376'


def require(ok, msg):
    if not ok:
        raise SystemExit(msg)


def overlay(text, key, name):
    match = re.search(rf'^{key}=(.*)$', text, re.M)
    if not match:
        return text.rstrip() + f'\n{key}={name}\n'
    if name in match[1].split():
        return text
    return text[:match.end()] + ' ' + name + text[match.end():]


def prepare(root):
    require('DUCKBUDDY_IMAGE_REVISION=r16' in (root/'etc/duckbuddy-image-release').read_text(),
            '仅支持原版 r16')
    require((root/'usr/lib/modules'/KERNEL).is_dir() and (root/'boot'/('config-'+KERNEL)).is_file(),
            '内核不匹配')
    require(os.readlink(root/(ROBOT+'active.toml')) == 'duck.toml'
            and os.readlink(root/(ROBOT+'robotd')) == 'robotd-runtime/hd1910/robotd'
            and os.readlink(root/(ROBOT+'walk.toml')) == 'walk-hd1910.toml'
            and hashlib.sha256((root/BIN).read_bytes()).hexdigest() == STOCK,
            '需要原版 r16 HD-1910 运行时和默认软链接')
    text = (root/CONF).read_text()
    cfg = tomllib.loads(text)
    bus = cfg['bus']
    require(cfg['battery']['cells'] == [2] and bus['hd1910_servo_profile'] and bus['hd1910_local_goal']
            and bus['imu'] and bus['port'] == '/dev/ttyS7' and bus['servo'] == 'feetech_hls',
            '仅支持 r16 HD-1910 2S，先检查原版配置')
    walk = tomllib.loads((root/(ROBOT+'walk.toml')).read_text())
    for key in ('walk', 'stand', 'sitstand', 'ground_pick', 'roulade'):
        path = walk['policy'][key]
        require((root/path.lstrip('/')).is_file() and cfg.get('policy', walk['policy']).get(key) == path,
                f'策略缺失或不是 r16 HD-1910 组合 {key}')
    updated = text.replace('/dev/ttyS7', '/dev/pdb-uart7')
    require(tomllib.loads(updated)['bus']['port'] == '/dev/pdb-uart7', '端口替换失败')
    env = overlay((root/BOOT).read_text(), 'overlays', 'uart7')
    return {CONF: updated, BOOT: overlay(env, 'user_overlays', 'pdb-uart7')}


def quiet():
    require(os.uname().release == KERNEL, '请核对运行内核')
    require(not Path('/run/duck-gateway/transaction').exists() or
            Path('/run/duck-gateway/transaction').stat().st_size == 0, '交接未知，请先整机断电检查')
    for cmd in (['pgrep', '-x', 'robotd'], ['fuser', '/dev/ttyS7', '/dev/pdb-uart7']):
        require(subprocess.run(cmd, stderr=subprocess.DEVNULL).returncode == 1,
                '请先托稳、卸力、断舵机电，停止 robotd 和装机工具')


def main():
    ap = argparse.ArgumentParser(description='Gateway 实验版，未经实机验证。操作前断舵机电。')
    ap.add_argument('action', choices=['install', 'restore', 'image'])
    ap.add_argument('--root', type=Path, default=Path('/'))
    args = ap.parse_args()
    root = args.root.resolve()
    require(os.geteuid() == 0, '请用 sudo')
    if root == Path('/'):
        require(args.action != 'image', 'image 仅供离线制镜像')
        quiet()
    files = Path(__file__).resolve().parent/'files'
    backup = root/'var/backups/duck-gateway-r16'
    if args.action == 'restore':
        require((backup/'manifest').is_file(), '没有原版备份')
        shutil.copy2(root/CONF, backup/'before-restore.toml')
        for path in (backup/'manifest').read_text().splitlines():
            (root/path).unlink(missing_ok=True)
        subprocess.run(['tar', '-C', root, '-xpf', backup/'stock.tar'], check=True)
        backup.rename(backup.with_name(backup.name+'-restored-'+str(os.stat(backup/'stock.tar').st_mtime_ns)))
        print('系统已恢复。先关机并恢复原版 PDB、舵机速率及对应标定再启动。')
        return
    changes = prepare(root)
    payload = {str(f.relative_to(files)): f for f in files.rglob('*') if f.is_file()}
    links = {ENABLE: '../pdb-uart7.service', MASK: '/dev/null'}
    paths = sorted([*changes, *payload, *links])
    if args.action == 'install':
        require(not backup.exists(), f'已有备份 {backup}，请先核对状态')
        backup.mkdir(mode=0o700, parents=True)
        with tarfile.open(backup/'stock.tar', 'w') as archive:
            for path in paths:
                if os.path.lexists(root/path):
                    archive.add(root/path, arcname=path, recursive=False)
        (backup/'manifest').write_text('\n'.join(paths)+'\n')
        os.sync()
    for path, source in payload.items():
        dest = root/path
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.unlink(missing_ok=True)
        shutil.copy2(source, dest)
        if path.startswith('home/orangepi/'):
            os.chown(dest, 1000, 1000)
    for path, value in changes.items():
        (root/path).write_text(value)
    for path, value in links.items():
        (root/path).unlink(missing_ok=True)
        (root/path).symlink_to(value)
    print('Gateway 实验版安装完成，未经实机验证。保持舵机断电，重启后核对驱动和配置。')


if __name__ == '__main__':
    main()
