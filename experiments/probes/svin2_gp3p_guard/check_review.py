"""Exercise the second-pass decision in the built frontend, including negative cases."""
from pathlib import Path
import subprocess

source = Path('/out/Frontend.cpp').read_text()
start = source.index('    if (pass == PosePass::Keyframe && modelValid) {')
fragment = source[start:source.index('      if (!inliers[k]) {', start)].rsplit('    for (', 1)[0]
gate = source.split('static const bool traceSupport = ', 1)[1].split('  if (', 1)[1].split(') {', 1)[0]
test = r'''
#include <Eigen/Core>
#include <okvis/Stage2VisualConsensus.hpp>
using namespace okvis;
#include <cassert>
#include <cstdint>
#include <vector>
using std::size_t;
namespace opengv { using transformation_t = Eigen::Matrix<double,3,4>; }
enum class PosePass { Keyframe, Previous };
struct Frame {
  uint64_t id[2][4] = {{10,11,12,13},{20,21,22,23}};
  size_t numFrames() {return 2;}
  size_t numKeypoints(int) {return 4;}
  uint64_t landmarkId(int c,int i) {return id[c][i];}
  int camIndex(int k) {return k/4;}
  int keypointIndex(int k) {return k%4;}
  bool isLandmarkInitialized(uint64_t id) {return id!=12;}
  Eigen::Vector3d r() {return Eigen::Vector3d::Zero();}
  Eigen::Matrix3d C() {return Eigen::Matrix3d::Identity();}
  std::vector<int> inliers_{0,1,2,3,5,6,7};
  double threshold_=9;
  bool skipped=false;
  bool rejectedHypothesis() {return skipped;}
  void getSelectedDistancesToModel(const opengv::transformation_t&, const std::vector<int>& idx,
                                   std::vector<double>& scores) {
    for (int k:idx) scores.push_back(k==5?9.0:k==6?NAN:8.99);
  }
};
int main(){
  for (size_t numCorrespondences=0; numCorrespondences<=12; ++numCorrespondences)
    for (bool finalTemporalGate : {false,true})
      assert((@GATE@) == (numCorrespondences<10 && !finalTemporalGate));
  Frame frame;
  auto *currentFrame=&frame,*stable=&frame;
  auto &adapter=frame,&estimator=frame,&ransac=frame,&predicted=frame;
  std::vector<std::vector<uint64_t>> support;
  size_t numCorrespondences=8;
  auto apply=[&](PosePass pass,bool modelValid=true){
    std::vector<bool> inliers(8,false);
    for (int i:frame.inliers_) inliers.at(i)=true;
    @CODE@
    return inliers;
  };
  apply(PosePass::Keyframe);
  frame.id[0][1]=100;  // reassigned ID
  frame.id[1][0]=10;   // same ID and pixel index, other camera
  frame.inliers_={7};
  std::vector<bool> unchanged(8,false); unchanged[7]=true;
  assert(apply(PosePass::Previous)==unchanged);
  frame.skipped=true;
  assert(apply(PosePass::Previous,false)==unchanged);
  auto expected=unchanged; expected[0]=expected[3]=true;
  assert(apply(PosePass::Previous)==expected);
  support.clear();
  assert(apply(PosePass::Previous)==unchanged);
}
'''
path = Path('/out/check_review.cpp')
path.write_text(test.replace('@CODE@', fragment).replace('@GATE@', gate))
subprocess.run(['g++', '-std=c++20', '-I/usr/include/eigen3',
                '-I.local/stage2-svin2-acceptance/src/okvis_ros/okvis/okvis_frontend/include',
                path, '-o', '/out/check_review'], check=True)
subprocess.run(['/out/check_review'], check=True)
print('Keyframe review passed')
