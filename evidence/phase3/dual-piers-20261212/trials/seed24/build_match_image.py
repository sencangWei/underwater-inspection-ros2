"""Serial, isolated single matcher and BRISK image orientation probes."""
import difflib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

from build_seed import HERE, ROOT, BUILD, SOURCE, LIB, CERES, members, sha
from build_solve1 import ARCH, PRIORITY, thread_site
from check_all_ransac import inspect

HISTORIC = ROOT/'evidence/phase3/b0-late-visual-20261211/absolute-trace.patch'
FRONT = SOURCE/'src/Frontend.cpp'


def patch(source, mode):
    if mode=='match1':
        old, new = 'new okvis::DenseMatcher(4)', 'new okvis::DenseMatcher(1)'
    elif mode=='image1':
        old = """  // ExtractionDirection == gravity direction in camera frame
  Eigen::Vector3d g_in_W(0, 0, -1);
  Eigen::Vector3d extractionDirection = T_WC.inverse().C() * g_in_W;
  frameOut->describe(cameraIndex, extractionDirection);"""
        lines = HISTORIC.read_text().splitlines()
        start = lines.index('+  if (b0ImageOrientation) {')
        end = lines.index('+  } else {', start)
        if lines[start-1] != '+  const auto& extractor=descriptorExtractors_[cameraIndex];':
            raise ValueError('image orientation patch changed')
        new = '\n'.join([lines[start-1][1:]] + [s[3:] if s.startswith('+    ') else s[1:]
                                               for s in lines[start+1:end]])
        if ('keypoint.angle=-1.0f;' not in new or 'resetDescriptors' not in new or
                'LOG(' in new or 'getenv' in new or 'new okvis::DenseMatcher(1)' not in source):
            raise ValueError('unexpected orientation branch')
    else:
        raise ValueError('unknown mode')
    if source.count(old)!=1:
        raise ValueError('unexpected frontend')
    return source.replace(old,new)


def matcher_site(binary, threads):
    lines = subprocess.check_output(['objdump','-d','--disassemble=_ZN5okvis8FrontendC1Em',binary],
                                    text=True).splitlines()
    call, = [i for i,s in enumerate(lines) if 'call' in s and 'DenseMatcherC1Ehhb>' in s]
    register = next(s for s in reversed(lines[:call]) if s.endswith(',%esi'))
    if not re.search(r'mov\s+\$0x'+str(threads)+',%esi',register):
        raise ValueError('unexpected matcher argument')
    return [register,lines[call]]


def build(mode, out):
    if out.parent != ROOT/'.local' or not out.name.startswith('seed24-'+mode[:-1]+'-'):
        raise ValueError('expected fresh isolated output folder')
    inputs = [HERE/f for f in ('solve1.json','solve1-commands.json','all-ransac.json','all-ransac-commands.json')]
    if mode=='image1':
        inputs.extend([HERE/'match1.json',HISTORIC])
    solve, link_plan, ransac, compile_plan = [json.loads(p.read_text()) for p in inputs[:4]]
    proof = solve if mode=='match1' else json.loads((HERE/'match1.json').read_text())
    parent = Path(proof['candidate'])
    frontend = Path(ransac['candidate']).parent
    src = FRONT if mode=='match1' else parent.parent/FRONT.name
    archive_in = (frontend if mode=='match1' else parent.parent)/LIB.name
    qr = Path(solve['trial17']).parent/CERES.name
    multisensor = Path(solve['candidate']).parent/ARCH.name
    inputs.extend([parent,src,archive_in,qr,multisensor,*sorted((frontend/'include').rglob('*.hpp'))])
    before = dict(proof['unchanged_inputs'])
    before.update({str(p):sha(p) for p in inputs})
    if (not proof['passed'] or sha(parent)!=proof['candidate_sha256']
            or sha(archive_in)!=proof['frontend_archive_sha256']
            or sha(qr)!=solve['qr_archive_sha256']
            or members(multisensor)['ThreadedKFVio.cpp.o']!=solve['solve1_object_sha256']
            or sha(inputs[1])!=solve['commands_sha256'] or sha(inputs[3])!=ransac['commands_sha256']
            or any(sha(Path(p))!=h for p,h in proof['unchanged_inputs'].items())):
        raise ValueError('parent or dependencies changed')
    link=link_plan[3][len(PRIORITY):]
    if (link.count(str(frontend/LIB.name))!=2 or link.count(str(qr))!=2
            or link.count(str(multisensor))!=1 or link.count(solve['candidate'])!=1):
        raise ValueError('unexpected link plan')
    out.mkdir()
    os.environ['TMPDIR']=str(out)
    cpp, obj, archive, binary = (out/k for k in ('Frontend.cpp','Frontend.cpp.o',LIB.name,'okvis_node'))
    old=src.read_text()
    new=patch(old,mode)
    cpp.write_text(new)
    (out/'candidate.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),
                                                                       'a/Frontend.cpp','b/Frontend.cpp')))
    shutil.copy2(archive_in,archive)
    def linker(arch,target):
        return [str(arch) if k==str(frontend/LIB.name) else str(target)
                if k==solve['candidate'] else k for k in link]
    compiler=compile_plan[0].copy()
    for a,b in ((FRONT,cpp),(frontend/'Frontend.cpp.o',obj),(frontend/'dependencies.d',out/'deps.d')):
        compiler[compiler.index(str(a))]=str(b)
    compiler.insert(1,'-ffile-prefix-map='+str(out)+'='+str(FRONT.parent))
    plan=[compiler,['ar','r',str(archive),str(obj)],['ranlib',str(archive)],
          linker(archive,binary),linker(archive_in,out/'baseline_relink')]
    (out/'commands.json').write_text(json.dumps(plan,indent=2)+'\n')
    with (out/'build.log').open('x') as log:
        for cmd in plan:
            subprocess.run(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,check=True)
    deps=(out/'deps.d').read_text()
    if not all(str(p) in deps for p in (frontend/'include').rglob('*.hpp')):
        raise ValueError('fixed RANSAC include missing')
    left,right=members(archive_in),members(archive)
    changed=[k for k in left if left[k]!=right[k]]
    if (left.keys()!=right.keys() or changed!=[obj.name] or right[obj.name]!=sha(obj)
            or sha(out/'baseline_relink')!=sha(parent) or sha(binary)==sha(parent)
            or any(sha(Path(p))!=h for p,h in before.items())):
        raise ValueError('input or relink mismatch')
    result=dict(passed=True,candidate=str(binary),candidate_sha256=sha(binary),
                parent=str(parent),parent_sha256=sha(parent),parent_relink_sha256=sha(out/'baseline_relink'),
                trial17=proof['trial17'],trial17_sha256=proof['trial17_sha256'],
                qr_archive_sha256=sha(qr),qr_object_sha256=proof['qr_object_sha256'],
                fixed_seed=proof['fixed_seed'],solve_threads=1,matcher_threads=1,
                image_orientation=mode=='image1',environment=proof['environment'],
                frontend_object_sha256=sha(obj),frontend_archive_sha256=sha(archive),
                solve1_archive_sha256=sha(multisensor),pair_changed_members=changed,
                parent_matcher_call=matcher_site(parent,4 if mode=='match1' else 1),
                candidate_matcher_call=matcher_site(binary,1),candidate_thread_call=thread_site(binary,1),
                ransac_checks=inspect(binary,True),unchanged_inputs=before,
                patch_sha256=sha(out/'candidate.patch'),commands_sha256=sha(out/'commands.json'),
                scope=mode+' build and static verification only')
    (out/'build_provenance.json').write_text(json.dumps(result,indent=2)+'\n')
    print(binary,sha(binary))


if __name__=='__main__':
    build(sys.argv[1],Path(sys.argv[2]).resolve())
