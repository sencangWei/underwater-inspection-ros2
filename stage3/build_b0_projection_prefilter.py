"""Build a conservative 3D–2D projection screen on the pinned B0 native tracer."""

import argparse
import json
from pathlib import Path
import shlex
import shutil
import subprocess

from build_b0_dense_schur_probe import TIMING_SHA, qr_archive_path
from build_b0_full_qr_latency_probe import member_hashes
from build_t2_acoustic_attribution_probe import LIBRARY as CERES_LIB
from build_t2_latency_probe import F_LIB, MP_LIB, OVERLAY, digest
from build_t2_reprojection_consistency_probe import exactly_replace


F = Path('okvis/okvis_frontend')
STEM = 'VioKeyframeWindowMatchingAlgorithm'
MODE = 'STAGE2_B0_PROJECTION_PREFILTER'
MEMBERS = ('Frontend.cpp.o', f'{STEM}.cpp.o')
PIN = {'Frontend.cpp':'ae1247b706c0e3365e1cba09010e639b5b4cac62c91bbb23c04463a6661b11f7',
       f'{STEM}.cpp':'6d154b3b1a0da2b3bb7ffc7d767daca28539d46b8b7a34fd67f439fdc20d61cf',
       f'{STEM}.hpp':'5680e251f9270178685150653349e7710d81fc4a201711a00d76a4f6654df58b'}


def patch_header(text):
    text = exactly_replace(text,'#include <limits>','#include <array>\n#include <limits>')
    text = exactly_replace(text,'    const float dist = static_cast<float>(specificDescriptorDistance(',
        '''    if (!projectionBox_.empty()) {
      const auto& box = projectionBox_[indexA];
      const auto& xy = keypointBXY_[indexB];
      if (xy[0] < box[0] || xy[0] > box[1] || xy[1] < box[2] || xy[1] > box[3])
        return std::numeric_limits<float>::max();
    }
    const float dist = static_cast<float>(specificDescriptorDistance(''')
    return exactly_replace(text,'  /// temporarily store all projections',
        '''  // Conservative superset of the immutable Match3D2D Mahalanobis gate.
  std::vector<std::array<double, 4>> projectionBox_;
  std::vector<std::array<double, 2>> keypointBXY_;

  /// temporarily store all projections''')


def patch_source(text):
    return exactly_replace(text,'\n}\n\n// What is the size of list A?',r'''
  projectionBox_.clear();
  static const bool stage2BoxEnabled = [] {
    const char* value = std::getenv("STAGE2_B0_PROJECTION_PREFILTER");
    const bool enable = value && value[0]=='1' && value[1]=='\0';
    if (enable) LOG(INFO) << "[STAGE2_B0_PROJECTION_PREFILTER] enabled=1";
    return enable;
  }();
  if (stage2BoxEnabled && matchingType_==Match3D2D && numB>0) {
    double maxVariance=0.0;
    keypointBXY_.resize(numB);
    for (size_t b=0; b<numB; ++b) {
      Eigen::Vector2d xy;
      double size;
      frameB_->getKeypoint(camIdB_,b,xy);
      frameB_->getKeypointSize(camIdB_,b,size);
      const double sigma=0.8*size/12.0;
      if (!xy.allFinite() || !std::isfinite(sigma*sigma)) return;
      maxVariance=std::max(maxVariance,sigma*sigma);
      keypointBXY_[b]={xy.x(),xy.y()};
    }
    const double inf=std::numeric_limits<double>::infinity();
    projectionBox_.assign(numA,{-inf,inf,-inf,inf});
    for (size_t a=0; a<numA; ++a) {
      if (skipA_[a]) continue;
      const Eigen::Matrix2d U=projectionsIntoBUncertainties_.block<2,2>(2*a,0);
      const Eigen::Vector2d mid=projectionsIntoB_.row(a);
      const double width=U.trace();
      const double determinant=U.determinant();
      // Reject only for well-conditioned symmetric positive definite U.
      // All singular, indefinite, nearly singular or asymmetric cases
      // retain the previous verification behavior without a prefilter.
      if (!U.allFinite() || !mid.allFinite() || !std::isfinite(width) || !std::isfinite(determinant) ||
          U(0,0)<=0.0 || U(1,1)<=0.0 || std::abs(U(0,1)-U(1,0))>1.e-12*width ||
          determinant<=1.e-4*width*width)
        continue;
      // If e^T U^-1 e < 4 then (e_i)^2 < 4 U_ii. Use the largest B
      // variance and a margin, so the old integer chi-square check is
      // always decisive near its cutoff. Gate neither 2D–2D nor scoring.
      const double dx=std::sqrt(4.01*(U(0,0)+maxVariance))+1.e-6;
      const double dy=std::sqrt(4.01*(U(1,1)+maxVariance))+1.e-6;
      if (std::isfinite(dx) && std::isfinite(dy))
        projectionBox_[a]={mid.x()-dx,mid.x()+dx,mid.y()-dy,mid.y()+dy};
    }
  }
}

// What is the size of list A?''')


def build(parent, out):
    out = out.resolve()
    if out.exists() or out.is_relative_to(OVERLAY):
        raise ValueError('use a fresh candidate path outside the native installation')
    base = OVERLAY/'build'
    source = OVERLAY/'src/okvis_ros'/F
    inputs = [source/'src/Frontend.cpp',source/'src'/f'{STEM}.cpp',source/'include/okvis'/f'{STEM}.hpp']
    if any(digest(p)!=PIN[p.name] for p in inputs):
        raise ValueError('native matching inputs changed')
    proof = json.loads(parent.read_text())
    old = Path(proof['candidate']).resolve()
    if proof.get('passed') is not True or digest(old)!=TIMING_SHA:
        raise ValueError('expected the verified native B0 timing parent')
    archives = {str(CERES_LIB):str(qr_archive_path(proof)), str(MP_LIB):str(old.with_name(MP_LIB.name))}
    for path in archives.values():
        if digest(Path(path)) not in proof['base_paths'].values() and Path(path).name!=MP_LIB.name:
            raise ValueError('QR archive not covered by native provenance')
    flags_path = base/F/'CMakeFiles/okvis_frontend.dir/flags.make'
    flags = [arg for line in flags_path.read_text().splitlines()
             if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = '))
             for arg in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split((base/'CMakeFiles/okvis_node.dir/link.txt').read_text())
    if not all(p in link for p in (*archives,str(F_LIB))) or link[link.index('-o')+1]!='okvis_node':
        raise ValueError('unexpected native link layout')
    (out/'okvis').mkdir(parents=True)
    patched_source = out/inputs[1].name
    patched_source.write_text(patch_source(inputs[1].read_text()))
    (out/'okvis'/inputs[2].name).write_text(patch_header(inputs[2].read_text()))
    candidate_archive = out/F_LIB.name
    shutil.copy2(base/F_LIB,candidate_archive)
    before = member_hashes(candidate_archive)
    previous = [archives.get(x,x) for x in link]
    previous[link.index('-o')+1] = str(out/'parent-relink')
    binary = out/'okvis_node'
    updated = [str(candidate_archive) if x==str(F_LIB) else x for x in previous]
    updated[link.index('-o')+1] = str(binary)
    objects = [out/m for m in MEMBERS]
    commands = [previous,*([link[0],'-I',str(out),*flags,'-c',str(src),'-o',str(obj)]
                           for src,obj in zip((inputs[0],patched_source),objects)),
                ['ar','r',str(candidate_archive),*map(str,objects)],['ranlib',str(candidate_archive)],updated]
    (out/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (out/'build.log').open('x') as log:
        for i, cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if i==0 and digest(out/'parent-relink')!=TIMING_SHA:
                raise ValueError('did not reproduce exact parent binary')
    after = member_hashes(candidate_archive)
    if before.keys()!=after.keys() or {k for k in before if before[k]!=after[k]}!=set(MEMBERS):
        raise ValueError('unexpected frontend archive mutations')
    manifest = {**proof,'candidate':str(binary),'candidate_sha256':digest(binary),
                'timing_parent_sha256':TIMING_SHA,'comparison':MODE,
                'only_replaced_archive_members':[*proof['only_replaced_archive_members'],*MEMBERS]}
    (out/'summary.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('parent',type=Path)
    cli.add_argument('out',type=Path)
    args = cli.parse_args()
    build(args.parent,args.out)
