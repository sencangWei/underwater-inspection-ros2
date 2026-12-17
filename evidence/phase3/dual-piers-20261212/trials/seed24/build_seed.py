"""Reproduce the #17 QR estimator and fix only the frontend GP3P seed."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[4]
BASE = ROOT / '.local/stage2-svin2-acceptance'
BUILD = BASE / 'build'
FRONT = Path('okvis/okvis_frontend')
SOURCE = BASE / 'src/okvis_ros' / FRONT
HEADER = Path('include/opengv/sac_problems/absolute_pose/FrameAbsolutePoseSacProblem.hpp')
LIB = FRONT / 'libokvis_frontend.a'
CERES = Path('okvis/okvis_ceres/libokvis_ceres.a')
PROOF = HERE.parent / 'B0_svin2_rear_pillar_survey_17/config_snapshot/native-build.json'
EXPECTED = '401a87cadadf82b3320e45469aa708fcfb1c188c7ed02d89507785aacac7959d'


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def members(archive):
    names = subprocess.check_output(['ar', 't', archive], text=True).splitlines()
    if len(set(names)) != len(names):
        raise ValueError('duplicate archive member')
    return {name: hashlib.sha256(subprocess.check_output(['ar', 'p', archive, name])).hexdigest()
            for name in names}


def patch(text):
    needle = ': base_t(adapter, algorithm),'
    if text.count(needle) != 1:
        raise ValueError('GP3P adapter constructor changed')
    return text.replace(needle, ': base_t(adapter, algorithm, algorithm != algorithm_t::GP3P),')


def build(out):
    out = out.resolve()
    if out.parent != ROOT / '.local' or not out.name.startswith('seed24-'):
        raise ValueError('choose a new .local/seed24-* location')
    proof = json.loads(PROOF.read_text())
    baseline = Path(proof['candidate'])
    qr = baseline.parent / CERES.name
    qr_obj = baseline.parent / 'Map.cpp.o'
    flags = BUILD / FRONT / 'CMakeFiles/okvis_frontend.dir/flags.make'
    link_file = BUILD / 'CMakeFiles/okvis_node.dir/link.txt'
    cpp = SOURCE / 'src/Frontend.cpp'
    abs_sac = BUILD / HEADER.parent / 'AbsolutePoseSacProblem.hpp'
    sac = BUILD / 'include/opengv/sac/implementation/SampleConsensusProblem.hpp'
    if (not proof['passed'] or proof['candidate_sha256'] != EXPECTED or sha(baseline) != EXPECTED
            or any(sha(Path(p)) != h for p,h in proof['base_paths'].items())
            or sha(qr_obj) != members(qr)['Map.cpp.o']):
        raise ValueError('trial 17 source or QR provenance mismatch')
    if ('rng_alg_.seed(12345u);' not in sac.read_text() or 'bool randomSeed = true' not in abs_sac.read_text()
            or cpp.read_text().count('FrameAbsolutePoseSacProblem::Algorithm::GP3P))') != 1):
        raise ValueError('OpenGV callsite changed')
    original = members(BUILD / LIB)
    immutable = [PROOF, baseline, qr, qr_obj, flags, link_file, cpp, SOURCE / HEADER,
                 BUILD / LIB, sac, abs_sac, *map(Path,proof['base_paths'])]
    hashes = {str(p):sha(p) for p in immutable}
    src = (SOURCE / HEADER).read_text()
    candidate = patch(src)
    link = shlex.split(link_file.read_text())
    if link.count(str(CERES)) != 2 or link.count(str(LIB)) != 2 or link[link.index('-o')+1] != 'okvis_node':
        raise ValueError('link plan changed')
    cflags = [token for line in flags.read_text().splitlines()
              if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = '))
              for token in shlex.split(line.split(' = ', 1)[1])]
    out.mkdir()
    (out / HEADER.parent).mkdir(parents=True)
    (out / HEADER).write_text(candidate)
    (out / 'seed.patch').write_text(''.join(difflib.unified_diff(
        src.splitlines(True),candidate.splitlines(True),'a/'+str(HEADER),'b/'+str(HEADER))))
    obj = out / 'Frontend.cpp.o'
    archive = out / LIB.name
    binary = out / 'okvis_node'
    relink = out / 'baseline_relink'
    reference = out / 'unmodified.o'
    shutil.copy2(BUILD / LIB, archive)

    def linker(front, name):
        plan = [str(qr) if item == str(CERES) else str(front) if item == str(LIB) else item for item in link]
        plan[plan.index('-o')+1] = str(name)
        return plan

    commands = [linker(LIB,relink),
                [link[0], '-I'+str(out/'include'), *cflags, '-MD', '-MF', str(out/'dependencies.d'),
                 '-c', str(cpp), '-o', str(obj)],
                ['ar', 'r', str(archive), str(obj)], ['ranlib', str(archive)], linker(archive,binary),
                [link[0], *cflags, '-c', str(cpp), '-o', str(reference)]]
    (out / 'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    # Current compiler carries Ubuntu revision .4, #17 carried .3. Verify all
    # other bytes on separate comparison copies, never alter the tested files.
    def normalized(path, label):
        dst = out / (label+'.compare')
        subprocess.run(['objcopy','--remove-section=.comment','--remove-section=.note.gnu.build-id',
                        str(path),str(dst)],check=True)
        return sha(dst)

    original_obj = out / 'original.o'
    original_obj.write_bytes(subprocess.check_output(['ar','p',BUILD/LIB,obj.name]))
    with (out / 'build.log').open('x') as stream:
        for i, command in enumerate(commands):
            print(shlex.join(command),file=stream,flush=True)
            subprocess.run(command,cwd=BUILD,stdout=stream,stderr=subprocess.STDOUT,check=True)
            if i == 0 and normalized(relink,'relink') != normalized(baseline,'trial17'):
                raise ValueError('baseline relink did not match')
            if i == 1 and str(out / HEADER) not in (out/'dependencies.d').read_text():
                raise ValueError('compiler did not use isolated GP3P header')
    updated = members(archive)
    changed = [k for k,v in updated.items() if original.get(k) != v]
    if (original.keys() != updated.keys() or changed != [obj.name] or sha(obj) != updated[obj.name]
            or sha(binary) == EXPECTED or any(sha(Path(p)) != h for p,h in hashes.items())
            or normalized(reference,'recompiled') != normalized(original_obj,'original')):
        raise ValueError('isolation or original object check failed')
    result = dict(passed=True, candidate=str(binary), candidate_sha256=sha(binary),
                  baseline_sha256=EXPECTED, baseline_relink_sha256=sha(relink),
                  qr_archive_sha256=sha(qr), qr_object_sha256=sha(qr_obj),
                  original_frontend_object_sha256=sha(original_obj), frontend_object_sha256=sha(obj),
                  recompiled_frontend_object_sha256=sha(reference),
                  comparison_excludes=['.comment', '.note.gnu.build-id'],
                  normalized_hashes={x.name:sha(x) for x in sorted(out.glob('*.compare'))},
                  gcc_comments={x.name:subprocess.check_output(['readelf','-p','.comment',x],text=True)
                                for x in (original_obj, reference, baseline, relink)},
                  only_replaced_archive_members=changed, fixed_seed=12345,
                  unchanged_inputs=hashes, environment=proof['environment'],
                  patch_sha256=sha(out/'seed.patch'), commands_sha256=sha(out/'commands.json'),
                  scope='GP3P seed only. No sensor replay or pose validation.')
    (out/'build_provenance.json').write_text(json.dumps(result,indent=2)+'\n')
    print(binary,sha(binary))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out',type=Path)
    build(cli.parse_args().out)
