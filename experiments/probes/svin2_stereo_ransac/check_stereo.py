"""Compile the candidate's actual seed and per-eye selection fragments."""
from pathlib import Path
import subprocess

body = Path('/out/Frontend.cpp').read_text().split('int Frontend::runRansac2d2d(', 1)[1]
loop = body.split('// run relative RANSAC', 1)[1]
flags = loop[loop.index('bool rotation_only_success'):loop.index('// relative pose adapter')]
seed = loop[loop.index('auto seedProblem'):loop.index('// try both')]
choice = loop[loop.index('std::vector<bool> inliers'):loop.index('// otherwise: kick out outliers!')]
assert loop.count('seedProblem(*') == 2

test = r'''
#include <cassert>
#include <numeric>
#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/RotationOnlySacProblem.hpp>
using namespace opengv;
using namespace opengv::sac_problems::relative_pose;

template<class Model>
std::vector<int> draw(Model& p, uint64_t currentNs, uint64_t referenceNs, size_t im) {
  @SEED@
  seedProblem(p);
  std::vector<int> samples;
  int iteration = 0;
  p.getSamples(iteration, samples);
  return samples;
}

int main() {
  bearingVectors_t rays(140, bearingVector_t::UnitZ());
  relative_pose::CentralRelativeAdapter adapter(rays, rays);
  RotationOnlySacProblem a(adapter), b(adapter), c(adapter), d(adapter), e(adapter);
  CentralRelativePoseSacProblem rel(adapter, CentralRelativePoseSacProblem::STEWENIUS);
  // Force different preexisting generator states before binding the new seed.
  (void)a.rnd();
  auto x = draw(a, 149970152000, 149870152000, 0);
  assert(x == draw(b, 149970152000, 149870152000, 0));
  assert(x != draw(c, 149970152000, 149870152000, 1));
  assert(x != draw(d, 149970152000, 149870152001, 0));
  assert(x != draw(e, 149970152001, 149870152000, 0));
  auto y = draw(rel, 149970152000, 149870152000, 0);
  assert(x.size()==2 && y.size()==8 && !std::equal(x.begin(),x.end(),y.begin()));

  // D06 K: left selects relative, right selects rotation. Also test the reverse
  // and a failed eye immediately after a successful one.
  struct Case { int count, rot, full, expected; };
  bool anyEyeSucceeded=false, rotationOnly=false;
  size_t totalInlierNumber=0, accepted=0;
  for (Case sample : {Case{140,97,132,1}, {131,109,126,0}, {140,97,132,1}, {10,10,10,-1}}) {
    @FLAGS@
    int numCorrespondences=sample.count;
    int rotation_only_inliers=sample.rot, rel_pose_inliers=sample.full;
    float rotation_only_ratio=float(sample.rot)/sample.count;
    float rel_pose_ratio=float(sample.full)/sample.count;
    struct Model { std::vector<int> inliers_; } rotation_only_ransac, rel_pose_ransac;
    rotation_only_ransac.inliers_.resize(sample.rot);
    rel_pose_ransac.inliers_.resize(sample.full);
    @CHOICE@
    ++accepted;
    assert(sample.expected>=0 && rel_pose_success==sample.expected);
    assert(rotation_only_success!=rel_pose_success);
  }
  assert(anyEyeSucceeded && accepted==3);
}
'''
source = test.replace('@SEED@', seed).replace('@FLAGS@', flags).replace('@CHOICE@', choice)
path = Path('/out/check_stereo.cpp')
path.write_text(source)
subprocess.run(['g++', '-std=c++20', '-O3', '-march=native',
                '-I.local/stage2-svin2-acceptance/build/include', '-I/usr/include/eigen3',
                path, '.local/okvis-optimized/build/lib/libopengv.a', '-o', '/out/check_stereo'],
               check=True)
subprocess.run(['/out/check_stereo'], check=True)
print('Stereo sampling and model selection passed')
