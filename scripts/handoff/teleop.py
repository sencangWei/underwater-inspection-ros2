#!/usr/bin/env python3
"""Terminal keyboard teleop for the B0 manual Stonefish demo (turtlesim style).

Sends axes to the local demo bridge (127.0.0.1:18753/drive), which stamps them
with the simulator container's clock.  The Stonefish window and both RViz
windows stay open; this script is only the keyboard.
"""
import json
import os
import select
import sys
import termios
import time
import tty
import urllib.error
import urllib.request
from pathlib import Path

ENDPOINT = 'http://127.0.0.1:18753/drive'
HEADERS = {
    'Host': '127.0.0.1:18753',
    'Origin': 'http://127.0.0.1:18753',
    'Content-Type': 'application/json',
}
ARROWS = {'[A': 'up', '[B': 'down', '[C': 'right', '[D': 'left'}
HELP = ('W/S 前进/后退   A/D 左/右横移   ↑/↓ 上浮/下潜   ←/→ 转向\n'
        '+ / - 调速   同一键再按一次或空格停车   Q/Ctrl-C 退出\n')


def speed_file():
    run = (Path.home() / 'b0-logs' / 'current-manual').read_text().strip()
    return Path.home() / 'b0-logs' / ('manual-' + run) / 'speed'


def read_speed(path):
    try:
        return float(path.read_text())
    except (OSError, ValueError):
        return 8.0


def write_speed(path, value):
    try:
        path.write_text(f'{value:.1f}')
    except OSError:
        pass


def send(axes):
    body = json.dumps(axes).encode()
    req = urllib.request.Request(ENDPOINT, data=body, headers=HEADERS, method='POST')
    try:
        with urllib.request.urlopen(req, timeout=0.3) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code
    except OSError:
        return 0


def getch(timeout):
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return ''
    return os.read(sys.stdin.fileno(), 1).decode('utf-8', 'ignore')


def read_keys():
    keys = []
    while True:
        ch = getch(0 if keys else 0.05)
        if not ch:
            return keys
        if ch == '\x1b':
            seq = getch(0.01) + getch(0.01)
            if seq in ARROWS:
                keys.append(ARROWS[seq])
        elif ch in 'wasd':
            keys.append(ch)
        elif ch == ' ':
            keys.append('space')
        elif ch in '+=':
            keys.append('faster')
        elif ch == '-':
            keys.append('slower')
        elif ch in 'qQ':
            keys.append('quit')


def axes_from(pressed):
    return [int('w' in pressed) - int('s' in pressed),
            int('d' in pressed) - int('a' in pressed),
            int('down' in pressed) - int('up' in pressed),
            int('right' in pressed) - int('left' in pressed)]


def main():
    if not sys.stdin.isatty():
        print('需要交互式终端（不要重定向输入）。', file=sys.stderr)
        return 2
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    pressed = set()
    last_axes = [0, 0, 0, 0]
    last_send = 0.0
    status = 200
    sf = speed_file()
    speed = read_speed(sf)
    if not sf.exists():
        write_speed(sf, speed)
    print(HELP, end='', flush=True)
    print(f'当前速度倍率 {speed:.1f}（+/- 调整）', flush=True)
    try:
        tty.setcbreak(fd)
        while True:
            for k in read_keys():
                if k == 'quit':
                    return 0
                if k == 'space':
                    pressed.clear()
                elif k == 'faster' or k == 'slower':
                    speed = max(0.5, min(20.0, speed + (0.5 if k == 'faster' else -0.5)))
                    write_speed(sf, speed)
                    print(f'\r速度倍率 {speed:.1f}          ', end='', flush=True)
                elif k in pressed:
                    pressed.discard(k)
                else:
                    pressed.add(k)
            now = time.monotonic()
            axes = axes_from(pressed)
            if now - last_send >= 0.1 or axes != last_axes:
                code = send(axes)
                last_send = now
                if code != 200 and code != status:
                    status = code
                    print('\r桥接暂不可用 (%s)，检查仿真/定位是否就绪      ' % code,
                          end='', flush=True)
                elif code == 200 and axes != last_axes:
                    print('\r' + '  '.join(f'{n}={v:+.0f}' for n, v in
                                           zip(('前后', '横移', '升降', '转向'), axes))
                          + '          ', end='', flush=True)
                last_axes = axes
    except KeyboardInterrupt:
        return 0
    finally:
        send([0, 0, 0, 0])
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('\n已停车')


if __name__ == '__main__':
    sys.exit(main())