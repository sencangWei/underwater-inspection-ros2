#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
desktop="$(xdg-user-dir DESKTOP)"
shortcut="$desktop/海底环境展示.desktop"
test -d "$desktop"
python3 - "$here/start.sh" "$shortcut" <<'PY'
from pathlib import Path
import sys

script, shortcut = map(Path, sys.argv[1:])
# Exec has Desktop Entry quoting, separate from shell argument parsing.
command = str(script).replace('%', '%%').replace('\\', '\\\\\\\\')
for char in ('"', '`', '$'):
    command = command.replace(char, '\\\\' + char)
content = f"""[Desktop Entry]
Version=1.0
Type=Application
Name=海底环境展示
Comment=打开 Stonefish 近海地形三维预览
Exec="{command}"
Icon=applications-engineering
Terminal=false
StartupWMClass=stonefish_simulator
Categories=Education;
"""
if shortcut.exists() and shortcut.read_text() != content:
    raise SystemExit(f"同名快捷方式已存在，未覆盖：{shortcut}")
shortcut.write_text(content)
shortcut.chmod(0o755)
PY
if command -v desktop-file-validate >/dev/null; then
    desktop-file-validate "$shortcut"
fi
gio set "$shortcut" metadata::trusted true
gio info -a access::can-execute,metadata::trusted "$shortcut"
