"""Build an opt-in adjacency skip for the exact instrumented B0 estimator."""

import argparse
import difflib
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_b0_full_qr_latency_probe import CERES_LIB, MP_LIB, F_LIB, NATIVE_SHA, OVERLAY, digest, member_hashes
from build_b0_marginal_latency_probe import HEADER_NAME, changed, patch_section
from build_t2_reprojection_consistency_probe import exactly_replace


PARENT_SHA = '6a16236320f8c881657c884a42eceb52772d18c854027d11dde0d553ef5451ee'
ARCHIVE_SHA = '6a8b49ee495b8b49873be880b8f8441816695ab72ad3f88e35bf28774bdd4b52'
CPP_SHA = 'f208dd82e169f20bb32fcbfe395d910c96f0bda61eddd181bb48a77d963476fe'
HEADER_SHA = '2611893b9dedaefe287988da19ca9a07d10aba671c2984c2ab0c1bc060ed08ec'
OBJECT_SHA = '3b7773034a9863212b7d24c010fe9d9d53894b0a0b35b4ca9d4cd02c7785e508'
MODE = 'STAGE2_B0_MARGINAL_AFFECTED_CACHE'
MARKER = '[B0_MARGINAL_AFFECTED_CACHE]'


def candidate_source(source):
    source = exactly_replace(source, '#include <string_view>\n', '#include <string_view>\n#include <unordered_set>\n')
    source = exactly_replace(source, '#include <okvis/ceres/ImuError.hpp>\n',
                             '#include <okvis/ceres/ImuError.hpp>\n#include <okvis/ceres/HomogeneousPointParameterBlock.hpp>\n')
    return patch_section(source, 'bool Estimator::applyMarginalizationStrategy(', '// Prints state information', (
        ('  bool reDoFixation = false;\n', '''  static const bool useAffectedCache = [] {
    const char* value = std::getenv("STAGE2_B0_MARGINAL_AFFECTED_CACHE");
    return value && std::string_view(value) == "1";
  }();
  bool cacheValid = useAffectedCache;
  size_t skippedScans = 0;
  std::unordered_set<uint64_t> affectedLandmarks;
  if (cacheValid) {
    // Build a superset before any frame retires. Retirement never adds a
    // nonlinear reprojection factor, so removal cannot invalidate this list.
    for (const auto retiringId : removeFrames) {
      const auto retiring = statesMap_.find(retiringId);
      if (retiring == statesMap_.end() ||
          retiring->second.global[GlobalStates::T_WS].id != retiringId) {
        cacheValid = false;
        break;
      }
      for (const auto& residual : mapPtr_->residuals(retiringId)) {
        if (!dynamic_cast<const ceres::ReprojectionErrorBase*>(residual.errorInterfacePtr.get())) {
          continue;
        }
        const auto connected = mapPtr_->parameters(residual.residualBlockId);
        if (connected.size() < 2 || connected[0].first != retiringId ||
            !dynamic_cast<const ceres::PoseParameterBlock*>(connected[0].second.get()) ||
            !dynamic_cast<const ceres::HomogeneousPointParameterBlock*>(connected[1].second.get()) ||
            landmarksMap_.find(connected[1].first) == landmarksMap_.end()) {
          cacheValid = false;
          break;
        }
        affectedLandmarks.insert(connected[1].first);
      }
      if (!cacheValid) break;
    }
  }
  bool reDoFixation = false;
'''),
        ('''        // first check if we can skip''', '''        // A landmark with no residuals must still be erased by the original path.
        // Keep all original scans and mutation order for possibly affected landmarks.
        if (cacheValid && !residuals.empty() && !affectedLandmarks.count(pit->first)) {
          ++skippedScans;
          ++pit;
          continue;
        }

        // first check if we can skip'''),
        ('  // now apply the actual marginalization', '''  if (useAffectedCache) {
    LOG(INFO) << "[B0_MARGINAL_AFFECTED_CACHE] frame_ns=" << trace.frame_ns
              << " used=" << cacheValid << " retiring=" << removeFrames.size()
              << " affected=" << affectedLandmarks.size() << " skipped=" << skippedScans;
  }
  // now apply the actual marginalization'''),
    ))


def build(manifest, out, evidence):
    if (out==evidence or out.is_relative_to(evidence) or evidence.is_relative_to(out)
            or any(p.exists() or p.is_relative_to(OVERLAY) for p in (out,evidence))):
        raise ValueError('use separate fresh paths outside the active overlay')
    base = OVERLAY/'build'
    parent = json.loads(manifest.read_text())
    parent_bin = Path(parent['candidate']).resolve()
    parent_dir = parent_bin.parent
    parent_lib = parent_dir/CERES_LIB.name
    original = parent_dir/'Estimator.cpp'
    trace_header = parent_dir/HEADER_NAME
    flags_file = base/CERES_LIB.parent/'CMakeFiles/okvis_ceres.dir/flags.make'
    link_file = base/'CMakeFiles/okvis_node.dir/link.txt'
    installed = OVERLAY/'install/lib/okvis_ros/okvis_node'
    mp = [Path(p) for p,h in parent['base_paths'].items()
          if Path(p).name==MP_LIB.name and h!=digest(base/MP_LIB)]
    if len(mp)!=1:
        raise ValueError('unique timing-parent MP archive required')
    mp = mp[0]
    pinned = {parent_bin:PARENT_SHA,parent_lib:ARCHIVE_SHA,original:CPP_SHA,trace_header:HEADER_SHA,
              parent_dir/'Estimator.cpp.o':OBJECT_SHA,installed:NATIVE_SHA,base/'okvis_node':NATIVE_SHA,
              **{p:parent['base_paths'][str(p)] for p in (mp,flags_file,link_file,base/F_LIB)}}
    if (parent.get('passed') is not True or parent.get('candidate_sha256')!=PARENT_SHA
            or set(parent['replaced_vs_timing_parent'])!={'Estimator.cpp.o','MarginalizationError.cpp.o'}
            or any(digest(p)!=h for p,h in pinned.items())):
        raise ValueError('pinned detailed marginalization parent does not match')
    before = member_hashes(parent_lib)
    if before['Estimator.cpp.o']!=OBJECT_SHA:
        raise ValueError('pinned estimator source object is not in the parent archive')
    flags = [a for line in flags_file.read_text().splitlines()
             if line.startswith(('CXX_DEFINES = ','CXX_INCLUDES = ','CXX_FLAGS = '))
             for a in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split(link_file.read_text())
    if not all(str(p) in link for p in (CERES_LIB,MP_LIB,F_LIB)) or link[link.index('-o')+1]!='okvis_node':
        raise ValueError('unexpected original CMake link layout')
    raw = original.read_text()
    patched = candidate_source(raw)
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    cpp, obj, archive = (out/p for p in ('Estimator.cpp','Estimator.cpp.o',CERES_LIB.name))
    binary, relinked = (out/p for p in ('okvis_node','detailed_parent_relink'))
    cpp.write_text(patched)
    shutil.copy2(trace_header,out)
    (evidence/'candidate.patch').write_text(''.join(difflib.unified_diff(
        raw.splitlines(keepends=True),patched.splitlines(keepends=True),'a/Estimator.cpp','b/Estimator.cpp')))
    parent_link = [str(parent_lib) if a==str(CERES_LIB) else str(mp) if a==str(MP_LIB) else a for a in link]
    parent_link[link.index('-o')+1] = str(relinked)
    candidate_link = [str(archive) if a==str(parent_lib) else a for a in parent_link]
    candidate_link[link.index('-o')+1] = str(binary)
    original_include = OVERLAY/'src/okvis_ros'/CERES_LIB.parent/'src'
    commands = [parent_link,[link[0],*flags,'-iquote',str(original_include),'-c',str(cpp),'-o',str(obj)],
                ['ar','r',str(archive),str(obj)],['ranlib',str(archive)],candidate_link]
    shutil.copy2(parent_lib,archive)
    (evidence/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (evidence/'build.log').open('x') as log:
        for i,cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if i==0 and digest(relinked)!=PARENT_SHA:
                raise ValueError('exact parent relink mismatch')
    if (changed(before,member_hashes(archive))!={'Estimator.cpp.o'}
            or any(digest(p)!=h for p,h in pinned.items())
            or digest(binary)==PARENT_SHA or MARKER.encode() not in binary.read_bytes()):
        raise ValueError('unexpected native archive changes or missing candidate marker')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=digest(binary),
                  baseline_preserved_sha256=NATIVE_SHA,detailed_parent_sha256=PARENT_SHA,
                  detailed_parent_relink_sha256=digest(relinked),replaced_vs_detailed_parent=['Estimator.cpp.o'],
                  only_replaced_archive_members=parent['only_replaced_archive_members'],
                  pinned_paths={str(p):h for p,h in pinned.items()},marker=MARKER,
                  environment=parent['environment'],experiment_switch=MODE,
                  note='anchor/type mismatch falls back to original scan; no graph operations changed')
    (evidence/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ('manifest','out','evidence'):
        cli.add_argument(key,type=Path)
    args = cli.parse_args()
    print(json.dumps(build(args.manifest.resolve(),args.out.resolve(),args.evidence.resolve()),indent=2))
