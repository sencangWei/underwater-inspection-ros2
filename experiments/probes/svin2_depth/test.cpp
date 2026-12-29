#include <okvis/ceres/PoseError.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
#ifdef LEGACY
using Gauge = okvis::ceres::PoseError;
#else
#include "depth.hpp"
using Gauge = b0depth::Gauge;
#endif

static void check(bool ok, const char* what) {
  if (!ok) throw std::runtime_error(what);
}

int main() {
  using M = Eigen::Matrix<double, 6, 6>;
  okvis::kinematics::Transformation origin;
  double pose[7] = {0,0,0,0,0,0,1}, r[6], j[42], s[36];
  const double* ps[] = {pose};
  double* js[] = {j};
  double* ms[] = {s};
  for (double w : {1e8, 1e14}) {
    for (bool z : {false, true}) {
      M W = M::Zero();
      W(0,0) = W(1,1) = W(5,5) = w;
      if (z) W(2,2) = w;
      Gauge a(origin, W);
      check(a.EvaluateWithMinimalJacobians(ps, r, js, ms), "gauge evaluation");
      Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> J(s);
      check((J.transpose() * J).isApprox(W), "incorrect gauge information");
      check(a.covariance().allFinite(), "nonfinite gauge");
    }
  }
#ifndef LEGACY
  double right[7] = {0,0,-0.2,0,0,0,1};
  const double* pair[] = {pose, right};
  double j2[7], m2[6];
  double* full[] = {j,j2};
  double* local[] = {s,m2};
  b0depth::DepthAtTime depth(0.25, 0.05, 5.);
  check(depth.EvaluateWithMinimalJacobians(pair, r, full, local), "depth evaluation");
  check(std::abs(r[0]) < 1e-12, "incorrect depth sign or time");
  for (int i=0; i<2; ++i) {
    for (int k=0; k<7; ++k) {
      double& x = (i ? right : pose)[k];
      x += 1e-6;
      depth.Evaluate(pair, r, nullptr);
      x -= 1e-6;
      check(std::abs(r[0] / 1e-6 - full[i][k]) < 1e-8, "depth derivative");
      if (k < 6) check(full[i][k] == local[i][k], "minimal derivative");
    }
  }
  std::array<double,11> values;
  values.fill(2.5);
  values[0] = 2.47;
  check(b0depth::reference(values) == 2.5, "first sample spike");
  for (int i=0; i<11; ++i) values[i] = 2.5 + .01*i;
  check(!b0depth::reference(values), "moving initialization");
#endif
  std::cout << "ok\n";
}
