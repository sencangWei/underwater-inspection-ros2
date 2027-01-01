#pragma once

#include <opengv/sac_problems/absolute_pose/AbsolutePoseSacProblem.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace b0 {
namespace gp3p {

using Adapter = opengv::absolute_pose::AbsoluteAdapterBase;
using Solver = opengv::sac_problems::absolute_pose::AbsolutePoseSacProblem;
using Rotation = opengv::rotation_t;

// Change only the axes of the world points inside the minimal solver.
// The camera rays and lever arms are already expressed in sensor coordinates.
class View final : public Adapter {
 public:
  View(const Adapter& input, const Rotation& axes) : input_(input), axes_(axes) {}
  opengv::point_t getPoint(size_t i) const override { return axes_ * input_.getPoint(i); }
  opengv::bearingVector_t getBearingVector(size_t i) const override { return input_.getBearingVector(i); }
  opengv::translation_t getCamOffset(size_t i) const override { return input_.getCamOffset(i); }
  Rotation getCamRotation(size_t i) const override { return input_.getCamRotation(i); }
  double getWeight(size_t i) const override { return input_.getWeight(i); }
  size_t getNumberCorrespondences() const override { return input_.getNumberCorrespondences(); }
  const Rotation& axes() const { return axes_; }

 private:
  const Adapter& input_;
  Rotation axes_;
};

// The outer problem still owns sampling, thresholds and inlier selection.
// The two inner OpenGV instances only evaluate the same four indices.
template <class Problem>
class Stable final : public Problem {
 public:
  using Pose = opengv::transformation_t;
  Stable(Adapter& input, const Rotation& predicted)
      : Problem(input, Solver::GP3P), input_(input),
        primary_(input, predicted.transpose()),
        alternate_(input, quarterTurn() * predicted.transpose()),
        first_(primary_, Solver::GP3P, false), second_(alternate_, Solver::GP3P, false) {}
  Stable(const Stable&) = delete;
  Stable& operator=(const Stable&) = delete;

  bool computeModelCoefficients(const std::vector<int>& indices, Pose& pose) const override {
    const bool valid = solve(first_, primary_, indices, pose);
    const double error = valid ? residual(indices, pose) : std::numeric_limits<double>::infinity();
    // A true GP3P root must reproduce its three generating rays. A unit-ray
    // discrepancy above 1e-6 triggers a numerical retry, never a track veto.
    if (error <= 1e-12) return true;
    Pose retry;
    if (solve(second_, alternate_, indices, retry) &&
        (!valid || residual(indices, retry) < error)) {
      pose = retry;
      return true;
    }
    return valid;
  }

 private:
  static Rotation quarterTurn() {
    Rotation q;
    q << 1,0,0, 0,0,-1, 0,1,0;
    return q;
  }

  static bool solve(const Solver& solver, const View& view, const std::vector<int>& indices,
                    Pose& pose) {
    Pose local;
    if (!solver.computeModelCoefficients(indices, local) || !local.allFinite()) return false;
    pose = view.axes().transpose() * local;
    return pose.allFinite();
  }

  double residual(const std::vector<int>& indices, const Pose& pose) const {
    double worst = 0;
    for (size_t k = 0; k < 3; ++k) {
      const int i = indices[k];
      const opengv::point_t v = pose.leftCols<3>().transpose() *
          (input_.getPoint(i) - pose.col(3)) - input_.getCamOffset(i);
      const opengv::point_t ray = input_.getCamRotation(i) * input_.getBearingVector(i);
      const double error = (v.normalized() - ray).squaredNorm();
      if (!std::isfinite(error)) return std::numeric_limits<double>::infinity();
      worst = std::max(worst, error);
    }
    return worst;
  }

  const Adapter& input_;
  View primary_, alternate_;
  Solver first_, second_;
};

}  // namespace gp3p
}  // namespace b0
