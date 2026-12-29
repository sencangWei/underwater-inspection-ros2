#include "projection_cost.hpp"
#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/cameras/RadialTangentialDistortion.hpp>
#include <okvis/ceres/ReprojectionError.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using Camera = okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion>;
void require(bool ok) {
  if (!ok) throw std::runtime_error("reprojection objective regression");
}
struct Result {
  std::array<double, 2> r{};
  std::array<double, 36> j{};
  Result(const ::ceres::CostFunction& cost, const double* const* p) {
    j.fill(12345.);
    double* J[]{j.data(), j.data() + 14, j.data() + 22};
    require(cost.Evaluate(p, r.data(), J));
    for (const double x : r) require(std::isfinite(x));
    for (const double x : j) require(std::isfinite(x));
    double trial[2];
    require(cost.Evaluate(p, trial, nullptr));
    require(std::abs(trial[0] - r[0]) < 1e-10 && std::abs(trial[1] - r[1]) < 1e-10);
  }
};
}  // namespace

int main() {
  auto camera = std::dynamic_pointer_cast<const Camera>(Camera::createTestObject());
  require(camera != nullptr);
  auto source = std::make_shared<okvis::ceres::ReprojectionError<Camera>>(
      camera, 0, Eigen::Vector2d(235., 281.), Eigen::Matrix2d::Identity());
  double body[7]{0., 0., 0., 0., 0., 0., 1.};
  double point[4]{.01, -.005, .1, 1.};
  double cameraPose[7]{0., 0., 0., 0., 0., 0., 1.};
  std::vector<double*> blocks{body, point, cameraPose};
  b0::ProjectionCost objective(source, blocks);
  double shifted[7]{.004, -.004, 0., 0., 0., 0., 1.};
  const double* trial[]{shifted, point, cameraPose};
  // Same observation retained across a switch from degenerate to valid and back.
  for (double z : {.1, .001, -.1, .19999, .2, .201, 2., 3., .03, 10.}) {
    point[2] = z;
    const Result atStart(*source, blocks.data());
    const Result moved(*source, trial);
    require(objective.freezeIfDegenerate() == (z < .2));
    body[0] += .2;  // Simulate a solver updating the original user buffer.
    const Result result(objective, trial);
    body[0] = 0.;
    objective.release();
    require(Result(objective, trial).r == moved.r);
    if (z < .2) {
      require(result.r == atStart.r && result.r != moved.r);
      for (double v : atStart.j) require(v == 0.);
      for (double v : result.j) require(v == 0.);
    } else {
      require(result.r == moved.r && result.j == moved.j);
      require(result.r != atStart.r);
    }
  }
  point[2] = 0.;
  require(objective.freezeIfDegenerate());
  const Result singular(objective, trial);
  objective.release();
  require(singular.r[0] == 0. && singular.r[1] == 0.);
  point[2] = 1.;
  point[3] = 0.;
  for (double w : {0., 1.e-10, 1.e-8, .0001, .5}) {
    point[3] = w;
    require(!objective.freezeIfDegenerate());
    const Result a(objective, trial), b(*source, trial);
    require(a.r == b.r && a.j == b.j);
  }
  point[3] = 1.;
  for (double a : {-.65, .1, 1.4, 2.9}) {
    const Eigen::Quaterniond qws(Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond qsc(Eigen::AngleAxisd(1.4, Eigen::Vector3d::UnitY()));
    Eigen::Map<Eigen::Quaterniond>(body + 3) = qws;
    Eigen::Map<Eigen::Quaterniond>(shifted + 3) = qws;
    Eigen::Map<Eigen::Quaterniond>(cameraPose + 3) = qsc;
    const Eigen::Vector3d offset(.3, -.06, .4);
    std::copy_n(offset.data(), 3, cameraPose);
    for (double z : {.15, .35}) {
      const Eigen::Vector3d landmark = qws * (offset + qsc * Eigen::Vector3d(.01, -.02, z));
      std::copy_n(landmark.data(), 3, point);
      require(objective.freezeIfDegenerate() == (z < .2));
      const Result expected(*source, z < .2 ? blocks.data() : trial), actual(objective, trial);
      objective.release();
      require(expected.r == actual.r && expected.j == actual.j);
    }
  }
  std::cout << "Projection trial costs, active Jacobians, singular depth and re-activation passed\n";
}
