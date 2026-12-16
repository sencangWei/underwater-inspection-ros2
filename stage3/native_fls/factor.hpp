#pragma once
#include "queue.hpp"
#include <Eigen/Geometry>
#include <ceres/sized_cost_function.h>
#include <okvis/ceres/ErrorInterface.hpp>
#include <okvis/ceres/PoseManifold.hpp>

namespace b0fls {
// OKVIS uses a left rotation increment in world coordinates.
inline void endpointJacobian(int i,const Eigen::Vector3d& t,const Eigen::Quaterniond& q,
                             const Eigen::Vector3d& arm,const Eigen::Vector3d& w,
                             double** j,double** jm) {
  Eigen::Matrix<double,1,6> m;
  m << w.transpose(),arm.cross(w).transpose();
  if(jm && jm[i]) {
    Eigen::Map<Eigen::Matrix<double,1,6>> dest(jm[i]);
    dest=m;
  }
  if(j && j[i]) {
    Eigen::Matrix<double,6,7,Eigen::RowMajor> lift;
    Eigen::Matrix<double,7,1> pose;
    pose << t,q.normalized().coeffs();
    okvis::ceres::PoseManifold::liftJacobian(pose.data(),lift.data());
    Eigen::Map<Eigen::Matrix<double,1,7>> dest(j[i]);
    dest=m*lift;
    dest.tail<4>()/=q.norm();
  }
}

// B0 only. Two measured endpoints on a stationary frontal surface have
// equal projection on its normal. No absolute position or ground truth.
class FrontDelta final : public ::ceres::SizedCostFunction<1,7,7>,
                         public okvis::ceres::ErrorInterface {
  Eigen::Vector3d normal;
  double ranges[2];
 public:
  static constexpr double sigma=.006; // trial combined noise incl. time skew
  FrontDelta(Eigen::Vector3d n,double a,double b):normal(n),ranges{a,b} {}
  size_t residualDim() const override {return 1;}
  size_t parameterBlocks() const override {return 2;}
  size_t parameterBlockDim(size_t i) const override {return i<2 ? 7 : 0;}
  std::string typeInfo() const override {return "B0FrontDelta";}
  bool Evaluate(double const* const* p,double* r,double** j) const override {
    return EvaluateWithMinimalJacobians(p,r,j,nullptr);
  }
  bool EvaluateWithMinimalJacobians(double const* const* p,double* r,double** j,double** jm) const override {
    r[0]=0;
    for(int i=0;i<2;++i) {
      Eigen::Map<const Eigen::Vector3d> t(p[i]);
      Eigen::Map<const Eigen::Quaterniond> q(p[i]+3);
      if(!t.allFinite() || !(q.norm()>1.e-9)) return false;
      const Eigen::Vector3d arm=q.normalized()*Eigen::Vector3d(.24+ranges[i],0,.04);
      const Eigen::Vector3d w=normal*((i?1.:-1.)/sigma);
      r[0]+=w.dot(t+arm);
      endpointJacobian(i,t,q,arm,w,j,jm);
    }
    return std::isfinite(r[0]);
  }
};
}
