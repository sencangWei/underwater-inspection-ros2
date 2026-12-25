// Standalone fixture linked against the exact candidate Map archive.
#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/cameras/RadialTangentialDistortion.hpp>
#include <okvis/ceres/HomogeneousPointError.hpp>
#include <okvis/ceres/HomogeneousPointParameterBlock.hpp>
#include <okvis/ceres/Map.hpp>
#include <okvis/ceres/PoseParameterBlock.hpp>
#include <okvis/ceres/ReprojectionError.hpp>

#include <array>
#include <iostream>
#include <memory>
#include <stdexcept>

using Camera = okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion>;
using Reprojection = okvis::ceres::ReprojectionError<Camera>;

int main() {
  okvis::ceres::Map map;
  const auto camera = std::static_pointer_cast<const Camera>(Camera::createTestObject());
  const okvis::kinematics::Transformation identity;
  const okvis::kinematics::Transformation offset(Eigen::Vector3d(0.17, 0.01, -0.03),
                                                 Eigen::Quaterniond::Identity());
  const auto pose = std::make_shared<okvis::ceres::PoseParameterBlock>(identity, 1, okvis::Time(0));
  const auto pose2 = std::make_shared<okvis::ceres::PoseParameterBlock>(offset, 2, okvis::Time(0));
  const auto camera_extrinsics =
      std::make_shared<okvis::ceres::PoseParameterBlock>(identity, 3, okvis::Time(0));
  for (const auto& block : {pose, pose2, camera_extrinsics})
    map.addParameterBlock(block, okvis::ceres::Map::Pose6d);
  ::ceres::CauchyLoss loss(1.);
  Eigen::Matrix2d weight;
  weight << 2., 0.4, 0.4, 1.3;
  const std::array<Eigen::Vector4d, 4> points{
      Eigen::Vector4d(.12, .27, 1.8, 1.), Eigen::Vector4d(.04, .03, .1, 1.),
      Eigen::Vector4d(.08, -.22, 3.6, 1.), Eigen::Vector4d(.12, .27, 1.8, 0.)};
  for (size_t i = 0; i < points.size(); ++i) {
    const auto id = i + 10;
    const auto point =
        std::make_shared<okvis::ceres::HomogeneousPointParameterBlock>(points[i], id);
    map.addParameterBlock(point, okvis::ceres::Map::HomogeneousPoint);
    for (const auto& body : {pose, pose2}) {
      const auto obs = std::make_shared<Reprojection>(camera, 0, Eigen::Vector2d(327., 239.), weight);
      if (!map.addResidualBlock(obs, &loss, body, point, camera_extrinsics))
        throw std::runtime_error("could not add reprojection");
    }
    if (i == 2) {
      auto prior = std::make_shared<okvis::ceres::HomogeneousPointError>(
          points[i], Eigen::Matrix3d::Identity());
      if (!map.addResidualBlock(prior, nullptr, point))
        throw std::runtime_error("could not add generic fallback residual");
    }
    Eigen::MatrixXd H(3, 3);
    map.getLhs(id, H);
    if (!H.allFinite() || (i == 1 ? !H.isZero(0.) : H.norm() == 0.))
      throw std::runtime_error("invalid landmark-quality Hessian");
    std::cout << id << '\n' << std::hexfloat << H << '\n';
  }
  Eigen::MatrixXd H(6, 6);
  map.getLhs(1, H);
  if (!H.allFinite() || H.norm() == 0.)
    throw std::runtime_error("invalid pose fallback Hessian");
  std::cout << "pose fallback\n" << std::hexfloat << H << '\n';
}
