"""Relink one estimator object for a same-binary B0 Schur solver A/B."""

import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_b0_full_qr_latency_probe import FULL_QR_ARCHIVE_SHA, FULL_QR_SHA, member_hashes
from build_t2_acoustic_attribution_probe import CERES, LIBRARY as CERES_LIB
from build_t2_latency_probe import MP_LIB, NATIVE_SHA, OVERLAY, digest
from build_t2_reprojection_consistency_probe import exactly_replace


UNIT = 'Estimator.cpp'
SOURCE_SHA = 'dbdd2579468ce9507714069391ce433a0905002917b3b8b070e3a66d33b62705'
TIMING_SHA = '2e60b37fa0cc6bb22f6c9cb97d317a2da47dc0fc2eebfb2f766cfe02d9723792'
TIMING_MP_SHA = 'bfb10ac192c780637c0abb88e510425c1960b1ab1ba003b99330e45025c2ea92'
MODE = 'STAGE2_B0_DENSE_SCHUR'
TRACE = '[STAGE2_VIO_SOLVE]'
SOURCE = 'https://ceres-solver.readthedocs.io/latest/nnls_solving.html#dense-schur-sparse-schur'


def patch_source(source):
    source = exactly_replace(
        source, '  mapPtr_->options.linear_solver_type = ::ceres::SPARSE_SCHUR;',
        r'''  static const bool stage2B0DenseSchur = [] {
    const char* value = std::getenv("STAGE2_B0_DENSE_SCHUR");
    return value && value[0] == '1' && value[1] == '\0';
  }();
  mapPtr_->options.linear_solver_type = stage2B0DenseSchur
      ? ::ceres::DENSE_SCHUR : ::ceres::SPARSE_SCHUR;''')
    return exactly_replace(
        source, '              << " residuals=" << summary.num_residuals_reduced << " message=" << summary.message;',
        '''              << " residuals=" << summary.num_residuals_reduced
              << " solver_given=" << ::ceres::LinearSolverTypeToString(summary.linear_solver_type_given)
              << " solver_used=" << ::ceres::LinearSolverTypeToString(summary.linear_solver_type_used)
              << " linear_solves=" << summary.num_linear_solves
              << " linear_solver_ms=" << summary.linear_solver_time_in_seconds*1000.0
              << " jacobian_ms=" << summary.jacobian_evaluation_time_in_seconds*1000.0
              << " ceres_total_ms=" << summary.total_time_in_seconds*1000.0
              << " message=" << summary.message;''')


def qr_archive_path(timing_manifest):
    matches = [Path(p).resolve() for p,h in timing_manifest['base_paths'].items()
               if h == FULL_QR_ARCHIVE_SHA and Path(p).name == CERES_LIB.name]
    if len(matches) != 1:
        raise ValueError('expected exactly one pinned QR Ceres archive')
    return matches[0]


def build(timing_manifest, out, evidence):
    if (out == evidence or out.is_relative_to(evidence) or evidence.is_relative_to(out) or
            any(p.exists() or p.is_relative_to(OVERLAY) for p in (out,evidence))):
        raise ValueError('use fresh separate paths outside the active native overlay')
    base = OVERLAY/'build'
    original = OVERLAY/'src/okvis_ros'/CERES/'src'/UNIT
    info = json.loads(timing_manifest.read_text())
    timing_binary = Path(info['candidate']).resolve()
    qr_archive = qr_archive_path(info)
    timing_archive = timing_binary.with_name(MP_LIB.name)
    flags_file = base/CERES/'CMakeFiles/okvis_ceres.dir/flags.make'
    link_file = base/'CMakeFiles/okvis_node.dir/link.txt'
    protected = {p:digest(p) for p in (timing_manifest,timing_binary,qr_archive,timing_archive,
                                       original,original.with_name('stage2_joint_sonar_range.hpp'),
                                       flags_file,link_file,base/'okvis_node',base/CERES_LIB)}
    if (info.get('passed') is not True or info.get('candidate_sha256') != TIMING_SHA
            or info.get('full_qr_parent_sha256') != FULL_QR_SHA or protected[timing_binary] != TIMING_SHA
            or protected[qr_archive] != FULL_QR_ARCHIVE_SHA or protected[timing_archive] != TIMING_MP_SHA
            or protected[base/'okvis_node'] != NATIVE_SHA or protected[original] != SOURCE_SHA):
        raise ValueError('expected the pinned full-QR B0 timing build and source')
    original_archive = member_hashes(qr_archive)
    flags = [arg for row in flags_file.read_text().splitlines()
             if row.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = '))
             for arg in shlex.split(row.split(' = ',1)[1])]
    link = shlex.split(link_file.read_text())
    if not all(str(a) in link for a in (CERES_LIB,MP_LIB)) or link[link.index('-o')+1] != 'okvis_node':
        raise ValueError('unexpected native CMake link layout')
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp,obj,archive,binary,baseline = (out/p for p in (UNIT,UNIT+'.o',CERES_LIB.name,'okvis_node','timing_relink'))
    before = original.read_text()
    after = patch_source(before)
    cpp.write_text(after)
    (evidence/'candidate.patch').write_text(''.join(difflib.unified_diff(
        before.splitlines(keepends=True),after.splitlines(keepends=True),f'a/{UNIT}',f'b/{UNIT}')))
    baseline_link = [{str(CERES_LIB):str(qr_archive),str(MP_LIB):str(timing_archive)}.get(a,a) for a in link]
    baseline_link[link.index('-o')+1] = str(baseline)
    candidate_link = [str(archive) if a==str(qr_archive) else a for a in baseline_link]
    candidate_link[link.index('-o')+1] = str(binary)
    commands = [baseline_link,[link[0],*flags,'-iquote',str(original.parent),'-c',str(cpp),'-o',str(obj)],
                ['ar','r',str(archive),str(obj)],['ranlib',str(archive)],candidate_link]
    shutil.copy2(qr_archive,archive)
    (evidence/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (evidence/'build.log').open('x') as log:
        for i,cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if i==0 and digest(baseline)!=TIMING_SHA:
                raise ValueError('link inputs do not reproduce the B0 timing executable')
    new_archive = member_hashes(archive)
    if (original_archive.keys()!=new_archive.keys() or
            {m for m in original_archive if original_archive[m]!=new_archive[m]}!={UNIT+'.o'} or
            any(digest(p)!=h for p,h in protected.items())):
        raise ValueError('unexpected archive change or inputs were modified')
    content = binary.read_bytes()
    if not all(tag.encode() in content for tag in (MODE,TRACE,'solver_used=','linear_solver_ms=')):
        raise ValueError('solver selection or trace unavailable')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=digest(binary),
                  baseline_preserved_sha256=NATIVE_SHA,full_qr_parent_sha256=FULL_QR_SHA,
                  timing_parent_sha256=TIMING_SHA,timing_relink_sha256=digest(baseline),
                  only_replaced_archive_members=['Map.cpp.o','ThreadedKFVio.cpp.o',UNIT+'.o'],
                  environment={**info['environment'],'STAGE2_VIO_SOLVER_TRACE':'1'},
                  solver_arm_environment={'SPARSE_SCHUR':{MODE:'0'},'DENSE_SCHUR':{MODE:'1'}},
                  base_paths={str(p):h for p,h in protected.items()}, reference=SOURCE,
                  note='B0 isolated solver probe only; no calibration or measured latency conclusion')
    (evidence/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('timing_manifest',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('evidence',type=Path)
    args = parser.parse_args()
    print(json.dumps(build(args.timing_manifest.resolve(),args.out.resolve(),args.evidence.resolve()),indent=2))
