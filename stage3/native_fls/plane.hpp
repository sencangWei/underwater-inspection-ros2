#pragma once
#include "factor.hpp"
#include <algorithm>
#include <array>
#include <vector>

namespace b0fls {
// Freeze a locally observed plane during the supported, stationary B0 start.
// The reference is in the native coordinate gauge, never the simulator frame.
struct Sample {
  std::array<double,7> pose;
  Match ping;
  uint64_t ns;
  double projection;
};

class Plane {
  std::vector<Sample> samples;
  uint64_t start=0, last=0, emitted=0;
  double range=0;
  bool lost=false;
 public:
  const Sample* observe(uint64_t t,Match ping,const double* pose,
                        const Eigen::Vector3d& normal,bool facing) {
    if (!start) start=t;
    if (lost || !facing || (last && (t<=last || t-last>800000000))) {
      lost=true;
      return nullptr;
    }
    if (!ping.distance) return nullptr;
    if (last && std::abs(ping.distance-range)>.012+.08*((t-last)*1.e-9)) {
      lost=true;
      return nullptr;
    }
    last=t;
    range=ping.distance;
    if(samples.size()<11) {
      if(t-start>2500000000ULL) {lost=true; return nullptr;}
      const Eigen::Map<const Eigen::Quaterniond> q(pose+3);
      const Eigen::Vector3d endpoint=Eigen::Map<const Eigen::Vector3d>(pose)
          +q*Eigen::Vector3d(.24+range,0,.04);
      Sample s{{},ping,t,normal.dot(endpoint)};
      std::copy_n(pose,7,s.pose.begin());
      samples.push_back(s);
      if(samples.size()==11) {
        std::sort(samples.begin(),samples.end(),[](const Sample& a,const Sample& b){
          return a.projection<b.projection;
        });
        if(samples.back().projection-samples.front().projection>.012) lost=true;
      }
      return nullptr;
    }
    if(t-start<4000000000ULL || t-emitted<450000000ULL) return nullptr;
    emitted=t;
    return &samples[5];
  }
};

// Same range endpoint model, with only the new pose active in the solver.
class FrontPlane final : public ::ceres::SizedCostFunction<1,7>,
                         public okvis::ceres::ErrorInterface {
  FrontDelta delta;
  std::array<double,7> reference;
 public:
  FrontPlane(Eigen::Vector3d n,const Sample& s,double d)
      :delta(n,s.ping.distance,d),reference(s.pose) {}
  size_t residualDim() const override {return 1;}
  size_t parameterBlocks() const override {return 1;}
  size_t parameterBlockDim(size_t i) const override {return i==0 ? 7 : 0;}
  std::string typeInfo() const override {return "B0FrontPlane";}
  bool Evaluate(double const* const* p,double* r,double** j) const override {
    return EvaluateWithMinimalJacobians(p,r,j,nullptr);
  }
  bool EvaluateWithMinimalJacobians(double const* const* p,double* r,double** j,double** jm) const override {
    const double* blocks[]={reference.data(),p[0]};
    double* full[]={nullptr,j?j[0]:nullptr};
    double* small[]={nullptr,jm?jm[0]:nullptr};
    return delta.EvaluateWithMinimalJacobians(blocks,r,full,small);
  }
};
}
