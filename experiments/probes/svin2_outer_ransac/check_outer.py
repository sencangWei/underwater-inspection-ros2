"""Exercise the built 3D-2D seed block through OpenGV's real getSamples."""
from pathlib import Path
import subprocess

body = Path('/out/Frontend.cpp').read_text().split('int Frontend::runRansac3d2d(', 1)[1]
block = body.split('  ransac.sac_model_ = absposeproblem_ptr;', 1)[0].rsplit('\n  }\n', 1)[1]
test = r'''
#include <cassert>
#include <opengv/absolute_pose/NoncentralAbsoluteAdapter.hpp>
#include <opengv/sac_problems/absolute_pose/AbsolutePoseSacProblem.hpp>
using namespace opengv;
using Abs = sac_problems::absolute_pose::AbsolutePoseSacProblem;

int main() {
  bearingVectors_t rays(379, bearingVector_t::UnitZ());
  points_t points(379, point_t::Zero());
  std::vector<int> cams(379, 0);
  translations_t offsets(1, translation_t::Zero());
  rotations_t rotations(1, rotation_t::Identity());
  absolute_pose::NoncentralAbsoluteAdapter adapter(rays, cams, points, offsets, rotations);

  auto draw = [&](uint64_t stamp, bool finalTemporalGate, unsigned previous) {
    auto absposeproblem_ptr = std::make_shared<Abs>(adapter, Abs::GP3P);
    auto& p = *absposeproblem_ptr;
    p.rng_alg_.seed(previous);
    *p.rng_gen_ = std::bind(*p.rng_dist_, p.rng_alg_);
    @BLOCK@
    std::vector<int> result, sample;
    for (int i = 0; i < 50; ++i) {
      p.getSamples(i, sample);
      assert(sample.size() == 4);
      result.insert(result.end(), sample.begin(), sample.end());
    }
    return result;
  };
  const uint64_t ns = 150255152000ULL;
  auto x = draw(ns, false, 1798771775);
  assert(x == draw(ns, false, 1798771914));
  assert(x != draw(ns + 1, false, 1798771775));
  assert(x != draw(ns + (1ULL << 32), false, 1798771775));
  assert(x != draw(ns, true, 1798771775));
  assert(draw(ns, true, 1) == draw(ns, true, 2));
}
'''
path = Path('/out/check_outer.cpp')
path.write_text(test.replace('@BLOCK@', block.replace('currentFrame->timestamp().toNSec()', 'stamp')))
subprocess.run(['g++', '-std=c++20', '-O3', '-march=native',
                '-I.local/stage2-svin2-acceptance/build/include', '-I/usr/include/eigen3',
                path, '.local/okvis-optimized/build/lib/libopengv.a', '-o', '/out/check_outer'],
               check=True)
subprocess.run(['/out/check_outer'], check=True)
print('Outer 3D-2D sampling passed')
