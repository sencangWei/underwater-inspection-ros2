// Exercise the deployed OpenGV sampler; no pose fitting, estimator or ROS graph.
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <functional>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>
#include <opengv/absolute_pose/NoncentralAbsoluteAdapter.hpp>
#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/sac_problems/absolute_pose/AbsolutePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/RotationOnlySacProblem.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
#include "seed.inc"

struct Key {
  uint64_t current, reference;
  uint32_t kind, camera, phase;
};
using Draws = std::vector<std::vector<int>>;
constexpr int count = 64;
constexpr int trials = 50;

template<class Factory>
Draws draw(Factory make, const Key* key) {
  auto problem = make();
  if (key) seedFrame(problem, key->current, key->reference, key->kind, key->camera, key->phase);
  Draws draws(trials);
  int iteration = 0;
  for (auto& sample : draws) {
    problem.getSamples(iteration, sample);
    const std::set<int> indices(sample.begin(), sample.end());
    if (indices.empty() || indices.size() != sample.size() ||
        *indices.begin() < 0 || *indices.rbegin() >= count)
      throw std::runtime_error("invalid sample");
  }
  return draws;
}

template<class Factory>
void check(const char* name, Factory make, Key key) {
  // Real constructor seeds come from time(0). Verify that the controls changed.
  auto original = draw(make, nullptr);
  auto expected = draw(make, &key);
  const auto at = std::time(nullptr);
  while (std::time(nullptr) == at)
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  auto control = draw(make, nullptr);
  if (control == original) throw std::runtime_error("wall clock control did not change");
  if (draw(make, &key) != expected) throw std::runtime_error("cross-second repeat failed");

  auto [t, r, k, c, p] = key;
  const Key cases[] = {
    key, {t^1, r,k,c,p}, {t^(1ULL<<32), r,k,c,p},
    {t,r^1,k,c,p}, {t,r^(1ULL<<32),k,c,p},
    {t,r,k==2?3u:2u,c,p}, {t,r,k,c^1,p}, {t,r,k,c,p^1}, {t,r,k,c,2}
  };
  std::set<Draws> unique;
  std::vector<Draws> stored;
  for (const auto& test : cases) {
    auto seq = draw(make, &test);
    stored.push_back(seq);
    if (!unique.insert(seq).second) throw std::runtime_error("duplicate seed variant");
  }
  for (int i = int(stored.size())-1; i >= 0; --i)
    if (draw(make, &cases[i]) != stored[i]) throw std::runtime_error("repeat failed");
  if (draw(make, &key) != expected) throw std::runtime_error("order dependence");
  std::cout << name << " PASS draws=" << trials << " size=" << expected.front().size()
            << " across_seconds=" << at << "->" << std::time(nullptr)
            << " wall_control_changed=1 variants=" << unique.size()
            << " first_sample=";
  for (int i : expected.front()) std::cout << ' ' << i;
  std::cout << std::endl;
}

// Use the actual patched selection code with controlled visual and prior scores.
struct Pair {
  unsigned landmark;
  bool initialized, modelInlier;
  double prior;
};
struct Frame {
  std::vector<Pair> obs;
  std::vector<size_t> cleared;
  size_t id() const { return 1; }
  unsigned landmarkId(size_t, size_t k) const { return obs.at(k).landmark; }
  void setLandmarkId(size_t, size_t k, unsigned id) {
    assert(id == 0);
    cleared.push_back(k);
  }
};
namespace okvis::kinematics {
struct Transformation {
  auto C() const { return Eigen::Matrix3d::Identity(); }
  auto r() const { return Eigen::Vector3d::Zero(); }
};
}
struct Fixture {
  Frame& frame;
  bool havePrior = true;
  bool canRemove = true;
  bool get_T_WS(size_t, okvis::kinematics::Transformation&) const { return havePrior; }
  bool isLandmarkInitialized(unsigned id) const {
    for (const auto& v : frame.obs)
      if (id == v.landmark) return v.initialized;
    throw std::runtime_error("unknown landmark");
  }
  bool removeObservation(unsigned, size_t, size_t, size_t) const { return canRemove; }
  size_t camIndex(size_t k) const { return k % 2; }
  size_t keypointIndex(size_t k) const { return k; }
  void getSelectedDistancesToModel(const opengv::transformation_t&, const std::vector<int>& ids,
                                   std::vector<double>& scores) const {
    for (int i : ids) scores.push_back(frame.obs.at(i).prior);
  }
  size_t getSampleSize() const { return 4; }
  int run(bool modelValid = true, bool removeOutliers = true) {
    frame.cleared.clear();
    auto* currentFrame = &frame;
    auto* absposeproblem_ptr = this;
    auto& estimator = *this;
    auto& adapter = *this;
    struct { std::vector<int> inliers_; double threshold_ = 9; } ransac;
    const auto numCorrespondences = frame.obs.size();
    for (size_t k=0; k<numCorrespondences; ++k)
      if (frame.obs[k].modelInlier) ransac.inliers_.push_back(k);
    const int numInliers = ransac.inliers_.size();
#include "gate.inc"
    return numInliers;
  }
};

void checkGate() {
  Frame frame;
  Fixture f{frame};
  for (unsigned n : {9,10,11}) {
    frame.obs.clear();
    for (unsigned i=0; i<274; ++i)
      frame.obs.push_back({i+1, i>=195, i<n, 50.0});
    assert(f.run()==int(n) && frame.cleared.empty());
  }
  // Two views of each of four points are still just a minimal sample.
  frame.obs = {{1,true,false,20}, {2,true,false,30}, {3,false,false,40},
               {4,true,false,8}, {5,true,true,80}, {6,true,false,NAN}};
  for (unsigned i=7; i<=10; ++i)
    for (int eye=0; eye<2; ++eye) frame.obs.push_back({i,true,true,1});
  assert(f.run()==9 && frame.cleared.empty());
  frame.obs.push_back({11,true,true,2});
  assert(f.run()==10 && frame.cleared==std::vector<size_t>{1});
  frame.obs.push_back({12,true,true,2});
  assert(f.run()==11 && (frame.cleared==std::vector<size_t>{1,0}));
  f.run(false);
  assert(frame.cleared.empty());
  f.havePrior = false;
  f.run();
  assert(frame.cleared.empty());
  f.havePrior = true;
  f.canRemove = false;
  f.run();
  assert(frame.cleared.empty());
  // Reliable support can justify a small rejection below the old ten-vote floor.
  frame.obs = {{1,true,false,9}, {2,true,false,9}, {3,true,false,9}};
  f.canRemove = true;
  for (unsigned i=4; i<9; ++i) frame.obs.push_back({i,true,true,1});
  assert(f.run()==5 && frame.cleared==std::vector<size_t>{0});
  std::cout << "GP3P observation selection PASS\n";
}

int main() {
  checkGate();
  using namespace opengv;
  using GP = sac_problems::absolute_pose::AbsolutePoseSacProblem;
  using ROT = sac_problems::relative_pose::RotationOnlySacProblem;
  using REL = sac_problems::relative_pose::CentralRelativePoseSacProblem;
  using Camera = absolute_pose::NoncentralAbsoluteAdapter;
  bearingVectors_t rays(count, bearingVector_t::UnitZ());
  Camera::camCorrespondences_t ids(count, 0);
  points_t points(count, point_t::UnitZ());
  translations_t centers(1, translation_t::Zero());
  rotations_t rotations(1, rotation_t::Identity());
  Camera cam(rays, ids, points, centers, rotations);
  relative_pose::CentralRelativeAdapter pair(rays, rays);
  constexpr uint64_t t = 80565528000ULL, r = 80460528000ULL;
  check("GP3P", [&] { return GP(cam, GP::GP3P); }, {t,0,1,0,0});
  check("rotation", [&] { return ROT(pair); }, {t,r,2,0,1});
  check("STEWENIUS", [&] { return REL(pair, REL::STEWENIUS); }, {t,r,3,0,1});
}
