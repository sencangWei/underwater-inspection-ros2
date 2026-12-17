"""Prepare the private 1x demo runner without editing the benchmark."""
from pathlib import Path
import sys

path = Path(sys.argv[1])
source = path.read_text()
hz = int(sys.argv[2]) if len(sys.argv) > 2 else 10
if hz not in (10, 15, 20):
    raise ValueError('manual stereo test supports 10, 15 or 20 Hz')
changes = [
    ("                cmd=fls_profile.native_command(cmd,out/'config_snapshot')", """                cmd=fls_profile.native_command(cmd,out/'config_snapshot')
                spawn_original(log, processes, 'manual_stereo', placed_command('manual_stereo',
                    [sys.executable, 'scripts/handoff/latest_stereo.py']), env)
                for i, side in enumerate(('left', 'right')):
                    idx = cmd.index(f'camera{i}:=/bluerov2/stereo/{side}/image_color')
                    cmd[idx] = f'camera{i}:=/manual/stereo/{side}'"""),
    ("'LD_PRELOAD':str(corner_lib)", "'LD_PRELOAD':'/manual/pace.so:' + str(corner_lib)"),
    ("    if mask:\n        argv = ['taskset'", """    if mask and set(range(20)) <= os.sched_getaffinity(0):
        mask = {'svin2': range(2,12), 'router': (0,1,12,13), 'pilot': (0,1,12,13),
                'bag': range(16,20)}.get(label, (0,1,*range(12,20)))
    if mask:
        argv = ['taskset'"""),
]
if hz != 10:
    anchor = '        return scene, assets, conf\n'
    changes.append((anchor, f'        fls_profile.configure_stereo(conf, {hz})\n' + anchor))
for old, new in changes:
    if source.count(old) != 1:
        raise ValueError(f'Unexpected runner layout at {old}')
    source = source.replace(old, new)
for name in ('detour_map', 'pillar_cloud'):
    start = source.index("'" + name + "',", source.index("if label == 'stonefish' and args.guarded_sweep"))
    pos = source.index('[sys.executable', start)
    source = source[:pos] + "[*(['taskset','-c','14-19'] if set(range(20)) <= os.sched_getaffinity(0) else []), " + source[pos+1:]
compile(source, str(path), 'exec')
path.write_text(source)
