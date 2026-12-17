"""Build an isolated optional weak-GP3P gate from the pinned entry30 candidate."""
import difflib
import json
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'seed24'))
from build_seed import ROOT, BUILD, sha, members

PARENT = ROOT / '.local/entry30-direct'
OUT = ROOT / '.local/visual53'
BASE_SHA = 'a19950bc8d016f963a3ae6df625928ac25a26bb63b1c180ca79b5f0059c6c88c'
SOURCE_SHA = '90f155818f4a3db2fe762dd6731e7377a373e72d4422a4fc753dd3b912023254'
PLAN_SHA = 'e4d5e98a558bab842e93bfafeb560e37c9ec94a7221c81e0265edbfc7bb161ea'


def patch(source):
    for marker, extra in [
        ('namespace okvis {', '\nnamespace { thread_local weak_prior::Support support53; }'),
        ('  k3end30=begin30; abs30=0;', '\n  support53 = {};'),
        ('  if (numCorrespondences < 5 && !finalTemporalGate) {',
         '\n    support53 = {numCorrespondences, 0, false, true};'),
        ('  numInliers = ransac.inliers_.size();',
         '\n  support53 = {numCorrespondences, static_cast<size_t>(numInliers), modelValid, true};'),
        ('    runRansac3d2d(estimator, params.nCameraSystem, framesInOut, true, true);\n  }',
         '\n' + (HERE / 'gate.inc').read_text()),
    ]:
        if source.count(marker) != 1:
            raise ValueError(marker)
        source = source.replace(marker, marker+extra)
    return '#include "weak_prior.hpp"\n' + source


def build():
    plan = HERE.parent / 'entry30/direct-commands.json'
    if (sha(PARENT/'okvis_node'),sha(PARENT/'Frontend.cpp'),sha(plan)) != (BASE_SHA,SOURCE_SHA,PLAN_SHA):
        raise ValueError('entry30 base changed')
    OUT.mkdir()
    shutil.copytree(PARENT/'include',OUT/'include')
    shutil.copy2(HERE/'weak_prior.hpp',OUT/'weak_prior.hpp')
    lib = 'libokvis_frontend.a'
    shutil.copy2(PARENT/lib, OUT/lib)
    source = (PARENT/'Frontend.cpp').read_text()
    result = patch(source)
    (OUT/'Frontend.cpp').write_text(result)
    (HERE/'frontend.patch').write_text(''.join(difflib.unified_diff(
        source.splitlines(True),result.splitlines(True),'a/Frontend.cpp','b/Frontend.cpp')))
    recipe = json.loads(plan.read_text())
    commands = [[s.replace(str(PARENT),str(OUT)) for s in c] for c in recipe[:4]]
    commands.append([str(OUT/'control') if s==str(PARENT/'okvis_node') else s for s in recipe[3]])
    (OUT/'commands.json').write_text(json.dumps(commands,indent=2))
    with (OUT/'build.log').open('w') as log:
        for cmd in commands:
            subprocess.run(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,check=True)
    before,after = members(PARENT/lib),members(OUT/lib)
    if (sha(OUT/'control') != BASE_SHA or before.keys()!=after.keys() or
            [k for k in before if before[k]!=after[k]]!=['Frontend.cpp.o']):
        raise ValueError('unexpected inputs or link')
    node=OUT/'okvis_node'
    if b'STAGE2_VIO_WEAK_PRIOR_GATE' not in node.read_bytes():
        raise ValueError('missing visual gate')
    manifest=dict(candidate=str(node),candidate_sha256=sha(node),parent_sha256=BASE_SHA,
                  source_sha256=sha(OUT/'Frontend.cpp'),header_sha256=sha(OUT/'weak_prior.hpp'),
                  commands_sha256=sha(OUT/'commands.json'),passed=True)
    (HERE/'candidate.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(manifest)


if __name__=='__main__':
    build()
