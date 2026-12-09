"""Build the opt-in Ceres fast-removal experiment on the detailed timing parent."""

import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_b0_full_qr_latency_probe import CERES_LIB, F_LIB, MP_LIB, NATIVE_SHA, OVERLAY, digest, member_hashes
from build_b0_marginal_latency_probe import HEADER_NAME, changed
from build_t2_reprojection_consistency_probe import exactly_replace


MODE = 'STAGE2_B0_MARGINAL_FAST_REMOVAL'
OPTION_MARKER = '[B0_MARGINAL_FAST_REMOVAL]'
TIMING_MARKER = '[B0_MARGINAL_REMOVE]'
PARENT_SHA = '6a16236320f8c881657c884a42eceb52772d18c854027d11dde0d553ef5451ee'
ARCHIVE_SHA = '6a8b49ee495b8b49873be880b8f8441816695ab72ad3f88e35bf28774bdd4b52'
HEADER_SHA = '2611893b9dedaefe287988da19ca9a07d10aba671c2984c2ab0c1bc060ed08ec'
QR_SOURCE = {
    'Map.cpp': '9c4104d9e7090742db6ba06b3332ee34affca36f5d81bdee9ef705ffc891131c',
    'Map.cpp.o': 'add778af94525993478efccb6e6c9f2f8940823138b50da4168abf886e50d631',
    'stage2_marginal_covariance.hpp': '21df31be16b17d2d581d4003eea60c74e1327128b038e7e95a0cc597284b9d4b',
    'stage2_square_root_covariance.hpp': 'd23b48ba10fc79141fb0425b0e879d675e3758e0e139b08f2161aa0ca58ec994',
}
CERES_HEADER_SHA = 'c862def503bf921efb455671a209037a7c6ada93e31ddc7db8b87cb7fb30841a'


def candidate_source(source):
    def rep(old,new):
        nonlocal source
        source = exactly_replace(source,old,new)

    rep('#include <okvis/ceres/MarginalizationError.hpp>\n',
        '#include <okvis/ceres/MarginalizationError.hpp>\n#include "'+HEADER_NAME+'"\n')
    rep('namespace ceres {\n\n// Constructor.', '''namespace ceres {
namespace {

// Same existing thread-local detailed trace frame, with a separate Map-only
// bucket so the timing header and both of its other users remain layout exact.
struct RemovalBucket {
  std::uint64_t frame_ns = 0;
  std::int64_t residual_calls = 0, ceres_residual_ns = 0, bookkeep_residual_ns = 0;
  std::int64_t parameter_calls = 0, ceres_parameter_ns = 0, bookkeep_parameter_ns = 0;
};
thread_local RemovalBucket removalBucket;

void flushRemovalBucket() {
  if (removalBucket.frame_ns && (removalBucket.residual_calls || removalBucket.parameter_calls)) {
    LOG(INFO) << "[B0_MARGINAL_REMOVE] frame_ns=" << removalBucket.frame_ns
      << " residual_calls=" << removalBucket.residual_calls
      << " ceres_residual_ns=" << removalBucket.ceres_residual_ns
      << " bookkeep_residual_ns=" << removalBucket.bookkeep_residual_ns
      << " parameter_calls=" << removalBucket.parameter_calls
      << " ceres_parameter_ns=" << removalBucket.ceres_parameter_ns
      << " bookkeep_parameter_ns=" << removalBucket.bookkeep_parameter_ns;
  }
  removalBucket = RemovalBucket{};
}

struct RemovalSpan {
  const bool parameter;
  std::int64_t begin = 0, afterCeres = 0;
  explicit RemovalSpan(bool parameter) : parameter(parameter) {
    const auto* trace = b0_marginal_trace::active;
    if (!trace) return;
    if (removalBucket.frame_ns != trace->frame_ns) {
      flushRemovalBucket();
      removalBucket.frame_ns = trace->frame_ns;
    }
    begin = b0_marginal_trace::clockNs();
  }
  void ceresDone() {
    if (begin) afterCeres = b0_marginal_trace::clockNs();
  }
  ~RemovalSpan() {
    if (!afterCeres) return;
    const auto end = b0_marginal_trace::clockNs();
    if (parameter) {
      ++removalBucket.parameter_calls;
      removalBucket.ceres_parameter_ns += afterCeres-begin;
      removalBucket.bookkeep_parameter_ns += end-afterCeres;
    } else {
      ++removalBucket.residual_calls;
      removalBucket.ceres_residual_ns += afterCeres-begin;
      removalBucket.bookkeep_residual_ns += end-afterCeres;
    }
  }
};
}  // namespace

// Constructor.''')
    rep('  // problemOptions.enable_fast_parameter_block_removal = true;', '''  const char* fast = std::getenv("STAGE2_B0_MARGINAL_FAST_REMOVAL");
  problemOptions.enable_fast_removal = fast && std::strcmp(fast, "1") == 0;
  LOG(INFO) << "[B0_MARGINAL_FAST_REMOVAL] enabled=" << problemOptions.enable_fast_removal;''')
    rep('  problem_->RemoveResidualBlock(residualBlockId);  // remove in ceres\n',
        '  RemovalSpan removal(false);\n  problem_->RemoveResidualBlock(residualBlockId);  // remove in ceres\n  removal.ceresDone();\n')
    rep('  problem_->RemoveParameterBlock(parameterBlockPtr(parameterBlockId)->parameters());  // remove parameter block',
        '  RemovalSpan removal(true);\n'
        '  problem_->RemoveParameterBlock(parameterBlockPtr(parameterBlockId)->parameters());  // remove parameter block\n'
        '  removal.ceresDone();')
    rep('    std::vector<std::shared_ptr<okvis::ceres::ParameterBlock> >& parameterBlockPtrs) {\n  ::ceres::ResidualBlockId return_id;',
        '''    std::vector<std::shared_ptr<okvis::ceres::ParameterBlock> >& parameterBlockPtrs) {
  // Normal marginalization reattaches the prior after all tracked removals.
  // If it has no prior to reattach, the next frame flushes that bucket.
  if (b0_marginal_trace::active && removalBucket.frame_ns &&
      dynamic_cast<const MarginalizationError*>(cost_function.get())) {
    flushRemovalBucket();
  }
  ::ceres::ResidualBlockId return_id;''')
    return source


def build(manifest, out, evidence):
    if (out==evidence or out.is_relative_to(evidence) or evidence.is_relative_to(out)
            or any(p.exists() or p.is_relative_to(OVERLAY) for p in (out,evidence))):
        raise ValueError('use fresh isolated output and evidence paths')
    base = OVERLAY/'build'
    qr = OVERLAY.parent/'t2-full-target-qr-probe-01'
    parent = json.loads(manifest.read_text())
    parent_bin = Path(parent['candidate']).resolve()
    parent_lib = parent_bin.parent/CERES_LIB.name
    trace_header = parent_bin.parent/HEADER_NAME
    flags_file = base/CERES_LIB.parent/'CMakeFiles/okvis_ceres.dir/flags.make'
    link_file = base/'CMakeFiles/okvis_node.dir/link.txt'
    installed = OVERLAY/'install/lib/okvis_ros/okvis_node'
    mp = [Path(p) for p,h in parent['base_paths'].items()
          if Path(p).name==MP_LIB.name and h!=digest(base/MP_LIB)]
    if len(mp)!=1:
        raise ValueError('unique timing-parent MP archive required')
    mp = mp[0]
    pinned = {parent_bin:PARENT_SHA,parent_lib:ARCHIVE_SHA,trace_header:HEADER_SHA,
              installed:NATIVE_SHA,base/'okvis_node':NATIVE_SHA,
              Path('/usr/include/ceres/problem.h'):CERES_HEADER_SHA,
              **{qr/name:h for name,h in QR_SOURCE.items()},
              **{p:parent['base_paths'][str(p)] for p in (mp,flags_file,link_file,base/F_LIB)}}
    if (parent.get('passed') is not True or parent.get('candidate_sha256')!=PARENT_SHA
            or set(parent['replaced_vs_timing_parent'])!={'Estimator.cpp.o','MarginalizationError.cpp.o'}
            or any(digest(p)!=h for p,h in pinned.items())):
        raise ValueError('pinned detailed parent or QR Map source does not match')
    before = member_hashes(parent_lib)
    if before['Map.cpp.o']!=QR_SOURCE['Map.cpp.o']:
        raise ValueError('detailed parent archive does not contain the pinned QR Map object')
    flags = [a for line in flags_file.read_text().splitlines()
             if line.startswith(('CXX_DEFINES = ','CXX_INCLUDES = ','CXX_FLAGS = '))
             for a in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split(link_file.read_text())
    if not all(str(p) in link for p in (CERES_LIB,MP_LIB,F_LIB)) or link[link.index('-o')+1]!='okvis_node':
        raise ValueError('unexpected native CMake link layout')
    raw = (qr/'Map.cpp').read_text()
    patched = candidate_source(raw)

    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp, obj, archive = (out/p for p in ('Map.cpp','Map.cpp.o',CERES_LIB.name))
    binary, relinked = (out/p for p in ('okvis_node','detailed_parent_relink'))
    cpp.write_text(patched)
    shutil.copy2(trace_header,out)
    for path in ('stage2_marginal_covariance.hpp','stage2_square_root_covariance.hpp'):
        shutil.copy2(qr/path,out)
    (evidence/'candidate.patch').write_text(''.join(difflib.unified_diff(
        raw.splitlines(keepends=True),patched.splitlines(keepends=True),'a/Map.cpp','b/Map.cpp')))
    parent_link = [str(parent_lib) if a==str(CERES_LIB) else str(mp) if a==str(MP_LIB) else a for a in link]
    parent_link[link.index('-o')+1] = str(relinked)
    candidate_link = [str(archive) if a==str(parent_lib) else a for a in parent_link]
    candidate_link[link.index('-o')+1] = str(binary)
    commands = [parent_link,[link[0],*flags,'-c',str(cpp),'-o',str(obj)],
                ['ar','r',str(archive),str(obj)],['ranlib',str(archive)],candidate_link]
    shutil.copy2(parent_lib,archive)
    (evidence/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (evidence/'build.log').open('x') as log:
        for i,cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if i==0 and digest(relinked)!=PARENT_SHA:
                raise ValueError('exact detailed parent relink mismatch')
    markers = binary.read_bytes()
    if (changed(before,member_hashes(archive))!={'Map.cpp.o'}
            or any(digest(p)!=h for p,h in pinned.items())
            or digest(binary)==PARENT_SHA or not all(m.encode() in markers for m in (OPTION_MARKER,TIMING_MARKER))):
        raise ValueError('unexpected native changes or missing candidate marker')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=digest(binary),
                  baseline_preserved_sha256=NATIVE_SHA,detailed_parent_sha256=PARENT_SHA,
                  detailed_parent_relink_sha256=digest(relinked),replaced_vs_detailed_parent=['Map.cpp.o'],
                  only_replaced_archive_members=parent['only_replaced_archive_members'],
                  pinned_paths={str(p):h for p,h in pinned.items()},marker=OPTION_MARKER,timing_marker=TIMING_MARKER,
                  environment=parent['environment'],experiment_switch=MODE,
                  note='Removal totals overlap detailed marginal phases, not extra time. A final frame without prior reattach may not flush.')
    (evidence/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ('manifest','out','evidence'):
        cli.add_argument(key,type=Path)
    args = cli.parse_args()
    print(json.dumps(build(args.manifest.resolve(),args.out.resolve(),args.evidence.resolve()),indent=2))
