"""Relink a same-compiler control, validate the GP3P callsite and emit paired proofs."""
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

from build_seed import BUILD, ROOT, LIB, CERES, EXPECTED, PROOF, members, sha


def callsite(binary, fixed):
    symbols = subprocess.check_output(['nm',binary],text=True).splitlines()
    symbol, = [s.split()[-1] for s in symbols if ' T ' in s and 'runRansac3d2d' in s]
    lines = subprocess.check_output(['objdump','-d','--disassemble='+symbol,binary],text=True).splitlines()
    call, = [i for i,s in enumerate(lines) if re.search(r'call.*SampleConsensusProblem.*C[12]Eb>',s)]
    marker = r'xor\s+%esi,%esi' if fixed else r'mov\s+\$0x1,%esi'
    if not re.search(marker,lines[call-3]):
        raise ValueError('unexpected GP3P constructor random-seed argument')
    return lines[call-3:call+1]


def pair(out):
    if out.parent != ROOT/'.local' or not out.name.startswith('seed24-'):
        raise ValueError('expected seed24 build folder')
    proof = json.loads((out/'build_provenance.json').read_text())
    if not proof['passed'] or any(sha(Path(p)) != h for p,h in proof['unchanged_inputs'].items()):
        raise ValueError('input drift')
    if sha(out/'commands.json') != proof['commands_sha256']:
        raise ValueError('commands drift')
    seed = out/'okvis_node'
    if sha(seed) != proof['candidate_sha256'] or sha(out/'unmodified.o') != proof['recompiled_frontend_object_sha256']:
        raise ValueError('candidate or reference object changed')
    control = out/'control'
    control.mkdir()
    binary = control/'okvis_node'
    archive = control/LIB.name
    obj = control/'Frontend.cpp.o'
    shutil.copy2(out/'unmodified.o',obj)
    shutil.copy2(BUILD/LIB,archive)
    plan = json.loads((out/'commands.json').read_text())[4]
    link = [str(archive) if arg==str(out/LIB.name) else str(binary) if arg==str(seed) else arg for arg in plan]
    if link.count(str(archive)) != 2 or link.count(str(binary)) != 1:
        raise ValueError('control link layout changed')
    commands = [['ar','r',str(archive),str(obj)], ['ranlib',str(archive)],link]
    (control/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (control/'build.log').open('x') as log:
        for cmd in commands:
            subprocess.run(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,check=True)
    baseline = Path(json.loads(PROOF.read_text())['candidate'])
    compare = control/'normalized.compare'
    subprocess.run(['objcopy','--remove-section=.comment','--remove-section=.note.gnu.build-id',
                    binary, compare],check=True)
    if sha(compare) != proof['normalized_hashes']['trial17.compare'] or sha(baseline) != EXPECTED:
        raise ValueError('control differs from #17 beyond metadata')
    left, right = members(archive), members(out/LIB.name)
    if left.keys()!=right.keys() or [k for k in left if left[k]!=right[k]] != [obj.name]:
        raise ValueError('unexpected archive differences')
    qr = baseline.parent / CERES.name
    if link.count(str(qr))!=2 or sha(qr)!=proof['qr_archive_sha256']:
        raise ValueError('QR archive drift')
    for executable,fixed in ((binary,False),(seed,True)):
        result = dict(passed=True, candidate=str(executable),candidate_sha256=sha(executable),
                      trial17=str(baseline),trial17_sha256=EXPECTED,
                      control=str(binary),control_sha256=sha(binary),
                      control_comparison_excludes=proof['comparison_excludes'],
                      trial17_and_control_normalized_sha256=sha(compare),
                      fixed_seed=12345 if fixed else None,
                      qr_object_sha256=proof['qr_object_sha256'],qr_archive_sha256=sha(qr),
                      environment=proof['environment'],callsite=callsite(executable,fixed),
                      pair_changed_members=[obj.name],scope='build and static verification only')
        dst = out/'fixed.json' if fixed else control/'build_provenance.json'
        dst.write_text(json.dumps(result,indent=2)+'\n')
        print(dst, sha(executable))


if __name__ == '__main__':
    pair(Path(sys.argv[1]).resolve())
