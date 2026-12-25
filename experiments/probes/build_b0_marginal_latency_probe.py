"""Build a disposable detailed marginalization trace on the pinned B0 timing parent."""
import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor

from build_b0_full_qr_latency_probe import (
    CERES_LIB, F_LIB, FULL_QR_ARCHIVE_SHA, FULL_QR_SHA, MP_LIB, NATIVE_SHA,
    OVERLAY, digest, member_hashes,
)
from build_t2_reprojection_consistency_probe import exactly_replace

MODE = 'STAGE2_B0_MARGINAL_LATENCY_TRACE'
MARKER = '[B0_MARGINAL_LATENCY]'
PARENT_SHA = '2e60b37fa0cc6bb22f6c9cb97d317a2da47dc0fc2eebfb2f766cfe02d9723792'
PARENT_MP_SHA = 'bfb10ac192c780637c0abb88e510425c1960b1ab1ba003b99330e45025c2ea92'
SOURCE_SHA = {
    'Estimator.cpp': 'dbdd2579468ce9507714069391ce433a0905002917b3b8b070e3a66d33b62705',
    'MarginalizationError.cpp': 'eccb91a2bacb60eebf0bc321e583a32a16c1ecc433c6accef71ea4f570398eac',
}
COUNTS = ('states_before', 'landmarks_before', 'frames_out', 'blocks_out', 'add_residual_count',
          'resize_count', 'landmark_dim_out', 'dense_dim_out', 'hessian_dim_in', 'prior_dim', 'success')
TIMINGS = ('setup_ns', 'state_scan_ns', 'pose_scan_ns', 'landmark_scan_ns', 'frame_erase_ns',
           'add_residual_ns', 'residual_setup_ns', 'residual_resize_ns', 'residual_linearize_ns',
           'residual_accumulate_ns', 'eliminate_ns', 'eliminate_setup_ns', 'landmark_schur_ns',
           'dense_schur_ns', 'eliminate_cleanup_ns', 'rebuild_ns', 'rebuild_setup_ns',
           'prior_eigen_ns', 'prior_reconstruct_ns', 'reattach_ns')
HEADER_NAME = 'b0_marginal_latency_trace.hpp'


def header():
    fields = COUNTS + TIMINGS
    declarations = '\n'.join(f'  std::int64_t {key} = 0;' for key in fields)
    output = '\n'.join(f'      << " {key}=" << {key}' for key in fields)
    return f'''#pragma once
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <glog/logging.h>

namespace okvis::b0_marginal_trace {{
inline std::int64_t clockNs() {{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}}

inline bool enabled() {{
  static const bool trace = [] {{
    const char* arg = std::getenv("{MODE}");
    return arg && std::strcmp(arg, "1") == 0;
  }}();
  return trace;
}}

struct TraceFrame;
inline thread_local TraceFrame* active = nullptr;

struct TraceFrame {{
  std::uint64_t frame_ns;
  std::int64_t start;
  TraceFrame* parent;
{declarations}
  explicit TraceFrame(std::uint64_t source_ns)
      : frame_ns(source_ns), start(enabled() && source_ns ? clockNs() : 0), parent(active) {{
    if (start) active = this;
  }}
  ~TraceFrame() {{
    if (!start) return;
    const auto total = clockNs() - start;
    active = parent;
    LOG(INFO) << "{MARKER} frame_ns=" << frame_ns << " total_ns=" << total
{output};
  }}
}};

struct Span {{
  TraceFrame* const frame = active;
  std::int64_t TraceFrame::* const field;
  const std::int64_t start = frame ? clockNs() : 0;
  explicit Span(std::int64_t TraceFrame::* member) : field(member) {{}}
  ~Span() {{ if (frame) frame->*field += clockNs() - start; }}
}};

inline std::int64_t tick() {{ return active ? clockNs() : 0; }}
inline void elapsed(std::int64_t TraceFrame::* field, std::int64_t start) {{
  if (active) active->*field += clockNs() - start;
}}
inline void store(std::int64_t TraceFrame::* field, std::int64_t value) {{
  if (active) active->*field = value;
}}
inline void increment(std::int64_t TraceFrame::* field) {{
  if (active) ++(active->*field);
}}
}}
'''


def patch_section(source, begin, end, edits):
    lo = source.index(begin)
    hi = source.index(end, lo+len(begin))
    section = source[lo:hi]
    for old,new in edits:
        section = exactly_replace(section,old,new)
    return source[:lo]+section+source[hi:]


def instrument_estimator(source):
    source = exactly_replace(source,'#include <glog/logging.h>\n',
                             '#include <glog/logging.h>\n#include "'+HEADER_NAME+'"\n')
    return patch_section(source,'bool Estimator::applyMarginalizationStrategy(', '// Prints state information', (
        ('  // keep the newest numImuFrames',
         '''  using namespace b0_marginal_trace;
  TraceFrame trace(statesMap_.empty() ? 0 : statesMap_.rbegin()->second.timestamp.toNSec());
  store(&TraceFrame::states_before, statesMap_.size());
  store(&TraceFrame::landmarks_before, landmarksMap_.size());
  const auto setupStart = tick();
  // keep the newest numImuFrames'''),
        ('      // nothing to do.\n      return true;',
         '      // nothing to do.\n      elapsed(&TraceFrame::setup_ns, setupStart);\n      store(&TraceFrame::success, 1);\n      return true;'),
        ('  // marginalize everything but pose:',
         '''  store(&TraceFrame::frames_out, removeFrames.size());
  elapsed(&TraceFrame::setup_ns, setupStart);
  const auto stateStart = tick();
  // marginalize everything but pose:'''),
        ('  // marginalize ONLY pose now:', '  elapsed(&TraceFrame::state_scan_ns, stateStart);\n  // marginalize ONLY pose now:'),
        ('  for (size_t k = 0; k < removeFrames.size(); ++k) {',
         '  for (size_t k = 0; k < removeFrames.size(); ++k) {\n    const auto poseStart = tick();'),
        ('    // now finally we treat all the observations.',
         '    elapsed(&TraceFrame::pose_scan_ns, poseStart);\n    // now finally we treat all the observations.'),
        ('    {\n      for (PointMap::iterator pit',
         '    {\n      Span landmarks(&TraceFrame::landmark_scan_ns);\n      for (PointMap::iterator pit'),
        ('    // update book-keeping and go to the next frame',
         '    Span erase(&TraceFrame::frame_erase_ns);\n    // update book-keeping and go to the next frame'),
        ('  // now apply the actual marginalization',
         '  store(&TraceFrame::blocks_out, paremeterBlocksToBeMarginalized.size());\n  // now apply the actual marginalization'),
        ('    marginalizationErrorPtr_->marginalizeOut(paremeterBlocksToBeMarginalized, keepParameterBlocks);',
         '    Span eliminate(&TraceFrame::eliminate_ns);\n    marginalizationErrorPtr_->marginalizeOut(paremeterBlocksToBeMarginalized, keepParameterBlocks);'),
        ('    marginalizationErrorPtr_->updateErrorComputation();',
         '    Span rebuild(&TraceFrame::rebuild_ns);\n    marginalizationErrorPtr_->updateErrorComputation();'),
        ('  // add the marginalization term again',
         '  Span reattach(&TraceFrame::reattach_ns);\n  // add the marginalization term again'),
        ('  return true;\n}\n\n', '  store(&TraceFrame::success, 1);\n  return true;\n}\n\n'),
    ))


def instrument_marginal(source):
    source = exactly_replace(source,'#include <algorithm>\n',
                             '#include <algorithm>\n#include "'+HEADER_NAME+'"\n')
    source = patch_section(source,'bool MarginalizationError::addResidualBlock(', '// Info: is this parameter block',(
        ('  // get the residual block & check',
         '''  using namespace b0_marginal_trace;
  Span contribution(&TraceFrame::add_residual_ns);
  increment(&TraceFrame::add_residual_count);
  const auto setupStart = tick();
  // get the residual block & check'''),
        ('      if (additionalSize > 0) {',
         '''      if (additionalSize > 0) {
        Span resize(&TraceFrame::residual_resize_ns);
        increment(&TraceFrame::resize_count);'''),
        ('  // evaluate residual block',
         '''  elapsed(&TraceFrame::residual_setup_ns, setupStart);
  const auto linearizeStart = tick();
  // evaluate residual block'''),
        ('  // add blocks to lhs and rhs',
         '''  elapsed(&TraceFrame::residual_linearize_ns, linearizeStart);
  const auto accumulateStart = tick();
  // add blocks to lhs and rhs'''),
        ('  // finally, we also have to delete the nonlinear residual block',
         '  elapsed(&TraceFrame::residual_accumulate_ns, accumulateStart);\n  // finally, we also have to delete the nonlinear residual block'),
    ))
    source = patch_section(source,'bool MarginalizationError::marginalizeOut(', '// This must be called before optimization',(
        ('  // copy so we can manipulate',
         '''  using namespace b0_marginal_trace;
  const auto setupStart = tick();
  store(&TraceFrame::hessian_dim_in, H_.rows());
  // copy so we can manipulate'''),
        ('  /* landmark part (if existing) */',
         '''  store(&TraceFrame::landmark_dim_out, marginalizationParametersLandmarks);
  store(&TraceFrame::dense_dim_out, marginalizationParametersDense);
  elapsed(&TraceFrame::eliminate_setup_ns, setupStart);
  /* landmark part (if existing) */'''),
        ('  if (marginalizationStartIdxAndLengthPairslandmarks.size() > 0) {',
         '  if (marginalizationStartIdxAndLengthPairslandmarks.size() > 0) {\n    Span landmarkSchur(&TraceFrame::landmark_schur_ns);'),
        ('  if (marginalizationStartIdxAndLengthPairsDense.size() > 0) {',
         '  if (marginalizationStartIdxAndLengthPairsDense.size() > 0) {\n    Span denseSchur(&TraceFrame::dense_schur_ns);'),
        ('  // also adapt the ceres-internal size information',
         '  Span cleanup(&TraceFrame::eliminate_cleanup_ns);\n  // also adapt the ceres-internal size information'),
    ))
    return patch_section(source,'void MarginalizationError::updateErrorComputation()', '// Computes the linearized deviation',(
        ('  // now we also know the error dimension:',
         '''  using namespace b0_marginal_trace;
  const auto setupStart = tick();
  store(&TraceFrame::prior_dim, H_.rows());
  // now we also know the error dimension:'''),
        ('  // lhs SVD:', '  elapsed(&TraceFrame::rebuild_setup_ns, setupStart);\n  const auto eigenStart = tick();\n  // lhs SVD:'),
        ('  static const double epsilon',
         '  elapsed(&TraceFrame::prior_eigen_ns, eigenStart);\n  Span reconstruct(&TraceFrame::prior_reconstruct_ns);\n  static const double epsilon'),
    ))


def build(parent_manifest, out, evidence):
    if (out==evidence or out.is_relative_to(evidence) or evidence.is_relative_to(out)
            or any(p.exists() or p.is_relative_to(OVERLAY) for p in (out,evidence))):
        raise ValueError('use fresh separate paths outside the active native overlay')
    base = OVERLAY/'build'
    src = OVERLAY/'src/okvis_ros'/CERES_LIB.parent/'src'
    installed = OVERLAY/'install/lib/okvis_ros/okvis_node'
    parent = json.loads(parent_manifest.read_text())
    parent_binary = Path(parent['candidate']).resolve()
    parent_mp = parent_binary.parent/MP_LIB.name
    qr_archive = Path(next(p for p in parent['base_paths']
                          if Path(p).name==CERES_LIB.name and parent['base_paths'][p]==FULL_QR_ARCHIVE_SHA))
    flags_file = base/CERES_LIB.parent/'CMakeFiles/okvis_ceres.dir/flags.make'
    link_file = base/'CMakeFiles/okvis_node.dir/link.txt'
    sources = {name:src/name for name in SOURCE_SHA}
    protected = {p:digest(p) for p in
                 (installed,base/'okvis_node',base/CERES_LIB,base/MP_LIB,base/F_LIB,
                  parent_manifest,parent_binary,parent_mp,qr_archive,flags_file,link_file,
                  *sources.values(),src/'stage2_joint_sonar_range.hpp')}
    if (protected[installed]!=NATIVE_SHA or protected[base/'okvis_node']!=NATIVE_SHA
            or protected[parent_binary]!=PARENT_SHA or protected[parent_mp]!=PARENT_MP_SHA
            or protected[qr_archive]!=FULL_QR_ARCHIVE_SHA or parent.get('passed') is not True
            or parent.get('candidate_sha256')!=PARENT_SHA
            or parent.get('full_qr_parent_sha256')!=FULL_QR_SHA
            or any(protected[p]!=SOURCE_SHA[n] for n,p in sources.items())):
        raise ValueError('pinned marginal instrumentation parent/source mismatch')
    base_ceres,parent_ceres = (member_hashes(p) for p in (base/CERES_LIB,qr_archive))
    base_mp,timing_mp = (member_hashes(p) for p in (base/MP_LIB,parent_mp))
    if changed(base_ceres,parent_ceres)!={'Map.cpp.o'} or changed(base_mp,timing_mp)!={'ThreadedKFVio.cpp.o'}:
        raise ValueError('parent archive member provenance mismatch')
    flags = [arg for line in flags_file.read_text().splitlines() if
             line.startswith(('CXX_DEFINES = ','CXX_INCLUDES = ','CXX_FLAGS = '))
             for arg in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split(link_file.read_text())
    if not all(str(p) in link for p in (MP_LIB,CERES_LIB,F_LIB)) or link[link.index('-o')+1]!='okvis_node':
        raise ValueError('unexpected native CMake link layout')
    raw = {name:path.read_text() for name,path in sources.items()}
    patched = {
        'Estimator.cpp':instrument_estimator(raw['Estimator.cpp']),
        'MarginalizationError.cpp':instrument_marginal(raw['MarginalizationError.cpp']),
    }

    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    header_file = out/HEADER_NAME
    header_file.write_text(header())
    shutil.copy2(header_file,evidence/HEADER_NAME)
    for name,source in patched.items():
        (out/name).write_text(source)
        (evidence/(name+'.patch')).write_text(''.join(difflib.unified_diff(
            raw[name].splitlines(keepends=True),source.splitlines(keepends=True),f'a/{name}',f'b/{name}')))

    relinked,archive,binary = (out/p for p in ('timing_parent_relink',CERES_LIB.name,'okvis_node'))
    parent_link = [str(qr_archive) if a==str(CERES_LIB) else str(parent_mp) if a==str(MP_LIB) else a for a in link]
    parent_link[link.index('-o')+1] = str(relinked)
    candidate_link = [str(archive) if a==str(qr_archive) else a for a in parent_link]
    candidate_link[link.index('-o')+1] = str(binary)
    objects = [str(out/(name+'.o')) for name in sources]
    compile_cmds = [[link[0],*flags,'-iquote',str(src),'-c',str(out/name),'-o',obj]
                    for name,obj in zip(sources,objects)]
    finish = [['ar','r',str(archive),*objects],['ranlib',str(archive)],candidate_link]
    shutil.copy2(qr_archive,archive)
    (evidence/'commands.json').write_text(json.dumps(dict(parent_link=parent_link,compile=compile_cmds,finish=finish),indent=2)+'\n')
    with (evidence/'build.log').open('x') as log:
        subprocess.run(parent_link,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
        if digest(relinked)!=PARENT_SHA:
            raise ValueError('parent link does not reproduce the verified timing executable')
        with ThreadPoolExecutor(max_workers=2) as pool:
            def compile_unit(job):
                name,cmd=job
                with (evidence/(name+'.log')).open('x') as target:
                    subprocess.run(cmd,cwd=base,stdout=target,stderr=subprocess.STDOUT,check=True)
            list(pool.map(compile_unit,zip(sources,compile_cmds)))
        for cmd in finish:
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
    after_archive = member_hashes(archive)
    new_members = {n+'.o' for n in sources}
    if changed(parent_ceres,after_archive)!=new_members or any(digest(p)!=h for p,h in protected.items()):
        raise ValueError('unexpected archive changes or active parent mutation')
    if digest(binary)==PARENT_SHA or MARKER.encode() not in binary.read_bytes():
        raise ValueError('candidate marker missing or unmodified candidate')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=digest(binary),
                  baseline_preserved_sha256=NATIVE_SHA,timing_parent_sha256=PARENT_SHA,
                  timing_parent_relink_sha256=digest(relinked),
                  replaced_vs_timing_parent=sorted(new_members),
                  only_replaced_archive_members=sorted(changed(base_ceres,after_archive) |
                                                      changed(base_mp,timing_mp)),
                  base_paths={str(p):h for p,h in protected.items()},
                  marker=MARKER,environment={**parent['environment'],MODE:'1'},
                  note='isolated timing only; residual and elimination subspans are nested')
    (evidence/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def changed(before,after):
    if before.keys()!=after.keys():
        raise ValueError('archive members added or removed')
    return {name for name in before if before[name]!=after[name]}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('parent_manifest','out','evidence'):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    print(json.dumps(build(args.parent_manifest.resolve(),args.out.resolve(),args.evidence.resolve()),indent=2))
