#!/usr/bin/env python3
"""Terminal keyboard teleop for the live clear-water manual run (no web page).

Writes the manual bus file ``<repo>/.local/manual-live/command`` directly in
the format expected by ``stage3/live_opti_acoustic_manual.py``:
``[monotonic_s, forward, right, down, yaw]``.  The simulator container shares
the same ``/manual`` directory.

Keys (press again to release; space stops):
  W/S 前后   A/D 横向右/左   ↑/↓ 上浮/下潜   ←/→ 转向
  +/= 加速   -/_ 减速（写入 <bus>/speed，范围 0.2~20，默认 8）
  G 切换到自动巡检（默认盲设目标）   Q / Ctrl-C 退出
"""
import argparse
import os
import select
import sys
import termios
import time
import tty
from pathlib import Path

ARROWS = {'[A': 'up', '[B': 'down', '[C': 'right', '[D': 'left'}
HELP = ('按住键运动，松开自动停（0.7 s 无按键事件自动释放，防终端重复键卡住）\n'
        'W/S 前进/后退   A/D 右/左横移   ↑/↓ 上浮/下潜   ←/→ 转向\n'
        '+/- 加速/减速（当前速度 {speed:.1f}）   空格全停   G 切自动巡检   Q/Ctrl-C 退出\n')
HOLD_RELEASE_S = 0.7
SPEED_MIN, SPEED_MAX, SPEED_DEFAULT = 0.2, 20.0, 8.0


def read_keys():
    keys = []
    while True:
        ready, _, _ = select.select([sys.stdin], [], [], 0 if keys else 0.05)
        if not ready:
            return keys
        ch = os.read(sys.stdin.fileno(), 1).decode('utf-8', 'ignore')
        if ch == '\x1b':
            seq = ''
            for _ in range(2):
                if select.select([sys.stdin], [], [], 0.02)[0]:
                    seq += os.read(sys.stdin.fileno(), 1).decode('utf-8', 'ignore')
            if seq in ARROWS:
                keys.append(ARROWS[seq])
        elif ch in 'wasd':
            keys.append(ch)
        elif ch == ' ':
            keys.append('space')
        elif ch in '+=' or ch == ']':
            keys.append('faster')
        elif ch in '-_' or ch == '[':
            keys.append('slower')
        elif ch in 'gG':
            keys.append('auto')
        elif ch in 'qQ':
            keys.append('quit')


def axes_from(pressed):
    return [int('w' in pressed) - int('s' in pressed),
            int('d' in pressed) - int('a' in pressed),
            int('down' in pressed) - int('up' in pressed),
            int('right' in pressed) - int('left' in pressed)]


def write_bus(bus, name, payload):
    tmp = bus / (name + '.tmp')
    tmp.write_text(payload)
    tmp.replace(bus / name)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bus', type=Path, default=None,
                    help='manual bus dir (default <repo>/.local/manual-live)')
    args = ap.parse_args()
    if not sys.stdin.isatty():
        print('需要交互式终端（不要重定向输入）。', file=sys.stderr)
        return 2
    bus = args.bus
    if bus is None:
        bus = Path(__file__).resolve().parents[2] / '.local' / 'manual-live'
    if not bus.is_dir():
        print(f'缺少 /manual 总线目录: {bus}', file=sys.stderr)
        return 2
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    pressed = {}
    last_axes = [0, 0, 0, 0]
    last_send = 0.0
    try:
        speed = float((bus / 'speed').read_text())
    except (OSError, ValueError):
        speed = SPEED_DEFAULT
    speed = min(SPEED_MAX, max(SPEED_MIN, speed))
    write_bus(bus, 'speed', f'{speed:.2f}')
    print(HELP.format(speed=speed), end='', flush=True)
    try:
        tty.setcbreak(fd)
        while True:
            now = time.monotonic()
            for k in read_keys():
                if k == 'quit':
                    return 0
                if k == 'space':
                    pressed.clear()
                elif k == 'auto':
                    write_bus(bus, 'auto', '{}')
                    print('\r已请求切换到自动巡检（Nav2 盲设目标）      ', end='', flush=True)
                elif k in ('faster', 'slower'):
                    step = 1.25 if k == 'faster' else 1 / 1.25
                    speed = min(SPEED_MAX, max(SPEED_MIN, speed * step))
                    write_bus(bus, 'speed', f'{speed:.2f}')
                    print(f'\r速度 = {speed:.1f}          ', end='', flush=True)
                else:
                    pressed[k] = now
            # Terminals deliver key repeat (keydown only, no keyup); treat a key
            # as held only while its repeat events keep arriving, and auto-release
            # if events stop (also clears stuck keys when the window loses focus).
            for k in [k for k, t in pressed.items() if now - t > HOLD_RELEASE_S]:
                pressed.pop(k, None)
            now = time.monotonic()
            axes = axes_from(set(pressed))
            if now - last_send >= 0.1 or axes != last_axes:
                write_bus(bus, 'command', '[%r,%d,%d,%d,%d]' % (now, *axes))
                last_send = now
                if axes != last_axes:
                    print('\r' + '  '.join(f'{n}={v:+.0f}' for n, v in
                                           zip(('前后', '横移', '升降', '转向'), axes))
                          + f'  速度={speed:.1f}          ', end='', flush=True)
                last_axes = axes
    except KeyboardInterrupt:
        return 0
    finally:
        try:
            write_bus(bus, 'command', '[%r,0,0,0,0]' % time.monotonic())
        except OSError:
            pass
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print('\n已停车')


if __name__ == '__main__':
    sys.exit(main())
