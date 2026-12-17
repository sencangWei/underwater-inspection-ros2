"""Add only the two 2D–2D fixed-seed overrides on top of fixed.json."""
import difflib
import json
from pathlib import Path
import shutil
import subprocess
import sys

from build_seed import BUILD, HERE, SOURCE, ROOT, HEADER, LIB, CERES, members, sha
from pair_seed import callsite

REL = Path("include/opengv/sac_problems/relative_pose")
ADAPTERS = (
    ("FrameRotationOnlySacProblem.hpp","RotationOnlySacProblem.hpp","adapter"),
    ("FrameRelativePoseSacProblem.hpp","CentralRelativePoseSacProblem.hpp","adapter, algorithm"),
)


def build(out):
    if out.parent != ROOT/'.local' or not out.name.startswith('seed24-'):
        raise ValueError('expected fresh seed24 build folder')
    fixed = json.loads((HERE/'fixed.json').read_text())
    proof = json.loads((HERE/'build_provenance.json').read_text())
    parent = Path(fixed['candidate']).parent
    commands = json.loads((parent/'commands.json').read_text())
    before = dict(proof['unchanged_inputs'])
    before.update({str(p):sha(p) for p in (parent/'okvis_node',parent/'commands.json',
        parent/HEADER,parent/LIB.name, HERE/'fixed.json',HERE/'build_provenance.json')})
    if (not fixed['passed'] or fixed['fixed_seed']!=12345 or
            sha(parent/'commands.json')!=proof['commands_sha256'] or
            sha(parent/'okvis_node')!=fixed['candidate_sha256'] or
            members(parent/LIB.name)['Frontend.cpp.o']!=proof['frontend_object_sha256'] or
            any(sha(Path(p))!=h for p,h in before.items())):
        raise ValueError('fixed GP3P parent verification failed')
    out.mkdir()
    (out/HEADER.parent).mkdir(parents=True)
    (out/REL).mkdir(parents=True)
    shutil.copy2(parent/HEADER,out/HEADER)
    changes = []
    for name, base, args in ADAPTERS:
        src = SOURCE/REL/name
        upstream = BUILD/REL/base
        before.update({str(p):sha(p) for p in (src,upstream)})
        text = src.read_text()
        anchor = f': base_t({args}),'
        if text.count(anchor)!=1 or 'bool randomSeed = true' not in upstream.read_text():
            raise ValueError('unexpected OpenGV seed binding')
        patched = text.replace(anchor,f': base_t({args}, false),')
        (out/REL/name).write_text(patched)
        changes.extend(difflib.unified_diff(text.splitlines(True),patched.splitlines(True),
                                           'a/'+str(REL/name),'b/'+str(REL/name)))
    (out/'relative-seeds.patch').write_text(''.join(changes))
    archive = out/LIB.name
    shutil.copy2(parent/LIB.name,archive)
    plan = [[arg.replace(str(parent)+'/',str(out)+'/') for arg in cmd] for cmd in commands[1:5]]
    qr = Path(fixed['trial17']).parent / CERES.name
    if (plan[-1].count(str(qr))!=2 or sha(qr)!=fixed['qr_archive_sha256']
            or plan[-1].count(str(archive))!=2 or plan[-1].count(str(out/'okvis_node'))!=1):
        raise ValueError('unexpected isolated link plan')
    (out/'commands.json').write_text(json.dumps(plan,indent=2)+'\n')
    with (out/'build.log').open('x') as log:
        for cmd in plan:
            subprocess.run(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,check=True)
    deps = (out/'dependencies.d').read_text()
    for file in (HEADER,*(REL/a[0] for a in ADAPTERS)):
        if str(out/file) not in deps:
            raise ValueError('compiler did not use '+str(file))
    left,right = members(parent/LIB.name), members(archive)
    changed = [k for k in left if left[k]!=right[k]]
    binary = out/'okvis_node'
    if (left.keys()!=right.keys() or changed!=['Frontend.cpp.o'] or
            sha(out/'Frontend.cpp.o')!=right['Frontend.cpp.o'] or
            sha(binary)==fixed['candidate_sha256'] or sha(parent/HEADER)!=sha(out/HEADER) or
            any(sha(Path(p))!=h for p,h in before.items())):
        raise ValueError('unexpected archive difference or source drift')
    result = dict(passed=True, candidate=str(binary), candidate_sha256=sha(binary),
                  parent=fixed['candidate'],parent_sha256=fixed['candidate_sha256'],
                  trial17=fixed['trial17'],trial17_sha256=fixed['trial17_sha256'],
                  qr_archive_sha256=sha(qr),qr_object_sha256=fixed['qr_object_sha256'],
                  pair_changed_members=changed, fixed_seed=12345,
                  environment=fixed['environment'], gp3p_callsite=callsite(binary,True),
                  frontend_object_sha256=sha(out/'Frontend.cpp.o'),
                  unchanged_inputs=before, commands_sha256=sha(out/'commands.json'),
                  patch_sha256=sha(out/'relative-seeds.patch'),
                  scope='Frontend GP3P plus rotation-only and STEWENIUS 2D-2D seed. Build only.')
    (out/'build_provenance.json').write_text(json.dumps(result,indent=2)+'\n')
    print(binary,sha(binary))


if __name__ == '__main__':
    build(Path(sys.argv[1]).resolve())
