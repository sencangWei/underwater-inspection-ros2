#include "RelativeHorizontalError.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <Eigen/Geometry>
#include <ceres/ceres.h>
#include <okvis/ceres/MarginalizationError.hpp>
#include <okvis/ceres/PoseParameterBlock.hpp>

namespace {
using Factor = okvis::ceres::RelativeHorizontalError;
using Pose = std::array<double, 7>;
using Poses = std::array<Pose, 4>;
using Vec = Eigen::Vector2d;

void require(bool success, const char* message) {
  if (!success) throw std::runtime_error(message);
}

Pose pose(const Eigen::Vector3d& position, const Eigen::Quaterniond& q = Eigen::Quaterniond::Identity()) {
  return {position.x(), position.y(), position.z(), q.x(), q.y(), q.z(), q.w()};
}

std::array<const double*, 4> pointers(const Poses& poses) {
  return {poses[0].data(), poses[1].data(), poses[2].data(), poses[3].data()};
}

Vec evaluate(const Factor& factor, const Poses& poses) {
  Vec residual;
  require(factor.Evaluate(pointers(poses).data(), residual.data(), nullptr), "evaluation failed");
  return residual;
}

void convention_and_gauge() {
  const Poses flat = {pose({1, 2, 7}), pose({3, 4, -4}), pose({2, 1, 100}), pose({6, -1, 56})};
  const Factor expected(.25, .5, 2.5, 2.5, 10.);
  require(evaluate(expected, flat).norm() < 1e-12, "wrong interpolation or leveled FRD signs");
  const Factor innovation(.25, .5, 2., 2.25, 4.);
  require((evaluate(innovation, flat) - Vec(2., 1.)).norm() < 1e-12, "wrong whitening or residual sign");

  Poses changed = flat;
  const Eigen::Quaterniond world_yaw(Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitZ()));
  for (size_t i = 0; i < changed.size(); ++i) {
    const Eigen::Vector3d shift(7., -3., 9.);
    changed[i] = pose(world_yaw * Eigen::Map<const Eigen::Vector3d>(flat[i].data()) + shift, world_yaw);
  }
  require((evaluate(innovation, changed) - Vec(2., 1.)).norm() < 1e-12, "world yaw or translation changed the error");

  for (size_t j = 3; j < 7; ++j) changed[1][j] = -changed[1][j];
  require(evaluate(expected, changed).norm() < 1e-12, "quaternion hemisphere sign changed the history interpolation");
  changed[2] = pose(Eigen::Map<const Eigen::Vector3d>(changed[2].data()),
                    Eigen::Quaterniond(Eigen::AngleAxisd(.6, Eigen::Vector3d::UnitY())));
  changed[3][2] += 123.;
  require(evaluate(expected, changed).norm() < 1e-12, "vertical position or moving yaw added an unwanted observation");

  const Factor endpoint(1., 0., -1., 3., 1.);
  require(evaluate(endpoint, flat).norm() < 1e-12, "exact source anchor fractions must not shift timestamps");
  require(expected.residualDim() == 2 && expected.parameterBlocks() == 4 && expected.parameterBlockDim(3) == 7,
          "dimensions incorrect for Map or marginalization");
}

void jacobians() {
  using Ambient = Eigen::Matrix<double, 2, 7, Eigen::RowMajor>;
  using Minimal = Eigen::Matrix<double, 2, 6, Eigen::RowMajor>;
  const Eigen::Quaterniond q_a(Eigen::AngleAxisd(.7, Eigen::Vector3d(.6,.08,1).normalized()));
  Eigen::Quaterniond q_b(Eigen::AngleAxisd(.44, Eigen::Vector3d(.4,.6,1).normalized()));
  q_b.coeffs() *= -1.;
  const Poses states = {pose({1, 2, -1}, q_a), pose({1.8, 2.5, .6}, q_b),
                        pose({2, 0.9, 7}, q_a), pose({3, 1.9, 7.2}, q_b)};
  const Factor factor(.38, .75, .2, -.4, 13.);
  const auto raw = pointers(states);
  std::array<Ambient, 4> ambient;
  std::array<Minimal, 4> tangent;
  double* ja[4] = {ambient[0].data(), ambient[1].data(), ambient[2].data(), ambient[3].data()};
  double* jt[4] = {tangent[0].data(), tangent[1].data(), tangent[2].data(), tangent[3].data()};
  Vec residual;
  require(factor.EvaluateWithMinimalJacobians(raw.data(), residual.data(), ja, jt), "joint Jacobian evaluation failed");
  const double eps = 1e-6;
  for (size_t i = 0; i < 4; ++i) {
    for (size_t j = 0; j < 6; ++j) {
      std::array<double, 6> delta{};
      Poses plus = states, minus = states;
      delta[j] = eps;
      okvis::ceres::PoseManifold::plus(raw[i], delta.data(), plus[i].data());
      delta[j] = -eps;
      okvis::ceres::PoseManifold::plus(raw[i], delta.data(), minus[i].data());
      const Vec diff = (evaluate(factor, plus) - evaluate(factor, minus)) / (2 * eps);
      require((diff - tangent[i].col(j)).norm() < 2e-7, "minimal Jacobian disagrees with OKVIS pose plus");
    }
    for (size_t j = 0; j < 7; ++j) {
      Poses plus = states, minus = states;
      plus[i][j] += eps;
      minus[i][j] -= eps;
      const Vec diff = (evaluate(factor, plus) - evaluate(factor, minus)) / (2 * eps);
      require((diff - ambient[i].col(j)).norm() < 2e-7, "ambient Jacobian disagrees with finite difference");
    }
    require(tangent[i].col(2).norm() == 0., "added information to vertical translation");
  }
  require(tangent[2].rightCols<3>().norm() == 0. && tangent[3].rightCols<3>().norm() == 0.,
          "added information to moving attitude");
  Minimal partial;
  double* minimal_only[4] = {nullptr, partial.data(), nullptr, nullptr};
  require(factor.EvaluateWithMinimalJacobians(raw.data(), residual.data(), nullptr, minimal_only),
          "marginalization-only Jacobian request failed");
  require(partial.isApprox(tangent[1]), "selective Jacobian result diverged");
}

void solver_and_degeneracy() {
  Factor safe(.5, .7, .4, -.8, 5.);
  const Eigen::Quaterniond vertical(Eigen::AngleAxisd(std::acos(0.), Eigen::Vector3d::UnitY()));
  Poses states = {pose({0, 0, 0}, vertical), pose({0, 0, 0}, vertical), pose({0, 0, 0}), pose({0, 0, 0})};
  Vec residual(123., 456.);
  std::array<double,12> tangent;
  tangent.fill(9.);
  double* minimal[4] = {tangent.data(), nullptr, nullptr, nullptr};
  require(!safe.EvaluateWithMinimalJacobians(pointers(states).data(), residual.data(), nullptr, minimal),
          "unobservable reference heading accepted");
  require(residual.squaredNorm() == 0. && std::all_of(tangent.begin(), tangent.end(), [](double x) { return x == 0.; }),
          "failed linearization must not leave uninitialized marginalization input");
  const Eigen::Quaterniond half_turn(0., 0., 0., 1.);
  states[0] = pose({0, 0, 0});
  states[1] = pose({0, 0, 0}, half_turn);
  require(!safe.Evaluate(pointers(states).data(), residual.data(), nullptr), "ambiguous 180 degree interpolation accepted");
  bool rejected = false;
  try {
    Factor invalid(1.01, .3, 0., 0., 1.);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  require(rejected, "out of interval interpolation fraction accepted");

  states[1] = pose({0,0,0});
  ::ceres::Problem problem;
  problem.AddResidualBlock(new Factor(.5, 1., .4, -.8, 5.), nullptr,
                           states[0].data(), states[1].data(), states[2].data(), states[3].data());
  for (size_t i = 0; i < 3; ++i) problem.SetParameterBlockConstant(states[i].data());
  problem.SetManifold(states[3].data(), new ::ceres::SubsetManifold(7, {2, 3, 4, 5, 6}));
  ::ceres::Solver::Options options;
  options.linear_solver_type = ::ceres::DENSE_QR;
  ::ceres::Solver::Summary summary;
  ::ceres::Solve(options, &problem, &summary);
  require(summary.IsSolutionUsable() && std::abs(states[3][0] - .4) < 1e-8 &&
          std::abs(states[3][1] - .8) < 1e-8, "Ceres did not converge to horizontal observation");
}

void native_map_linearization() {
  okvis::ceres::Map map;
  using Block = okvis::ceres::PoseParameterBlock;
  std::array<std::shared_ptr<Block>,4> blocks;
  for (size_t i = 0; i < blocks.size(); ++i) {
    const Eigen::Vector3d point = i == 3 ? Eigen::Vector3d(.4,.8,2.) : Eigen::Vector3d::Zero();
    const okvis::kinematics::Transformation t(point,Eigen::Quaterniond::Identity());
    blocks[i] = std::make_shared<Block>(t,i+1,okvis::Time(static_cast<uint32_t>(i+1),0));
    require(map.addParameterBlock(blocks[i],okvis::ceres::Map::Pose6d), "could not add native pose block");
    if (i != 3) require(map.setParameterBlockConstant(blocks[i]), "could not pin reference pose block");
  }
  auto error = std::make_shared<Factor>(.5,1.,.4,-.8,5.);
  auto id = map.addResidualBlock(error,nullptr,blocks[0],blocks[1],blocks[2],blocks[3]);
  require(id && map.errorInterfacePtr(id)->typeInfo() == "RelativeHorizontalError", "Map did not register interface");
  okvis::ceres::MarginalizationError marginal(map);
  require(marginal.addResidualBlock(id), "native marginalization did not accept horizontal residual");
  marginal.updateErrorComputation();
  std::vector<std::shared_ptr<okvis::ceres::ParameterBlock>> marginal_blocks;
  marginal.getParameterBlockPtrs(marginal_blocks);
  std::vector<const double*> pointers;
  for (const auto& block : marginal_blocks) pointers.push_back(block->parameters());
  Eigen::VectorXd residual(marginal.residualDim());
  require(marginal.Evaluate(pointers.data(),residual.data(),nullptr) && residual.norm() < 1e-12,
          "marginalization changed zero innovation");
  blocks[3]->parameters()[0] += .1;
  blocks[3]->parameters()[2] += 100.;
  require(marginal.Evaluate(pointers.data(),residual.data(),nullptr) && std::abs(residual.norm()-.5) < 1e-12,
          "native marginalization lost horizontal innovation or constrained depth");
}
}  // namespace

int main() {
  try {
    convention_and_gauge();
    jacobians();
    solver_and_degeneracy();
    native_map_linearization();
  } catch (const std::exception& failure) {
    std::cerr << failure.what() << '\n';
    return 1;
  }
  std::cout << "PASS FRD, timing, gauge, Jacobians, degeneracy, Ceres solve and native Map marginalization\n";
}
