"""Generate the opt-in, source-stamped marginal covariance SVIn2 overlay."""
from pathlib import Path
import argparse
import difflib


def main(base, lane, patch):
    files = {}

    def change(name, old, new):
        raw = files.get(name, (base/name).read_text())
        if raw.count(old) != 1:
            raise ValueError(f'{name}: expected one insertion boundary: {old!r}')
        files[name] = raw.replace(old,new,1)

    ceres='okvis/okvis_ceres/'
    threaded='okvis/okvis_multisensor_processing/'
    frontend='okvis/okvis_frontend/src/Frontend.cpp'
    change(frontend, '  if (numCorrespondences < 5) return numCorrespondences;', """  static const bool traceSupport = std::getenv("STAGE2_VISUAL_ASSOCIATION_TRACE") != nullptr;
  if (numCorrespondences < 5) {
    if (traceSupport)
      LOG(INFO) << "[STAGE2_VISUAL_ABS] frame_ns=" << currentFrame->timestamp().toNSec()
                << " count=" << numCorrespondences << " model_inliers=0 model_valid=0";
    return numCorrespondences;
  }""")
    change(frontend, """  ransac.computeModel(0);

  // assign transformation
  numInliers = ransac.inliers_.size();""", """  const bool modelValid = ransac.computeModel(0);

  // assign transformation
  numInliers = ransac.inliers_.size();
  if (traceSupport) {
    LOG(INFO) << "[STAGE2_VISUAL_ABS] frame_ns=" << currentFrame->timestamp().toNSec()
              << " count=" << numCorrespondences << " model_inliers=" << numInliers
              << " model_valid=" << static_cast<int>(modelValid);
  }""")
    change(ceres+'include/okvis/ceres/Map.hpp', '  // @Sharmin\n  // For Covariance computation', '''  // Marginalize only the independent landmark nuisance states of the original graph.
  bool stage2Marginals(const double* pose, const double* speed, double* p, double* v,
                      const Eigen::Vector3d& forward);

  // @Sharmin
  // For Covariance computation''')
    change(ceres+'src/Map.cpp', '#include <okvis/ceres/Map.hpp>', '''#include <okvis/ceres/Map.hpp>
#include "stage2_marginal_covariance.hpp"
#include "stage2_square_root_covariance.hpp"

bool okvis::ceres::Map::stage2Marginals(const double* pose, const double* speed, double* p, double* v,
                                      const Eigen::Vector3d& forward) {
  if (!summary.IsSolutionUsable()) return false;
  static const bool horizontal = std::getenv("STAGE2_HORIZONTAL_MARGINALS") != nullptr;
  if (horizontal) {
    const double norm = forward.head<2>().squaredNorm();
    if (norm <= 1e-8) return false;
    const Eigen::Vector3d heading(-forward.z()*forward.x()/norm, -forward.z()*forward.y()/norm, 1.);
    return ::stage2HorizontalMarginalsSquareRoot(*problem_,pose,speed,p,v,heading);
  }
  static const bool squareRoot = std::getenv("STAGE2_SQUARE_ROOT_COVARIANCE") != nullptr;
  auto mode = Stage2VelocityCovarianceMode::velocity_and_gyro_bias;
  return squareRoot ? ::stage2ObservableMarginalsSquareRoot(*problem_,pose,speed,p,v,mode)
                    : ::stage2ObservableMarginals(*problem_,pose,speed,p,v,mode);
}''')
    change(ceres+'src/Estimator.cpp', '''  mapPtr_->options.trust_region_strategy_type = ::ceres::DOGLEG;
  // mapPtr_->options.trust_region_strategy_type = ::ceres::LEVENBERG_MARQUARDT;''','''  static const bool stage2LevenbergMarquardt = std::getenv("STAGE2_VIO_LM") != nullptr;
  mapPtr_->options.trust_region_strategy_type = stage2LevenbergMarquardt
      ? ::ceres::LEVENBERG_MARQUARDT : ::ceres::DOGLEG;''')
    change(ceres+'src/Estimator.cpp', """  // call solver
  mapPtr_->solve();

  // update landmarks""", """  // call solver
  mapPtr_->solve();
  static const bool stage2TraceSolve = std::getenv("STAGE2_VIO_SOLVER_TRACE") != nullptr;
  if (stage2TraceSolve && !multiFramePtrMap_.empty()) {
    const auto& summary = mapPtr_->summary;
    const auto frame = multiFramePtrMap_.rbegin()->second;
    LOG(INFO) << "[STAGE2_VIO_SOLVE] frame_ns=" << frame->timestamp().toNSec()
              << " termination=" << static_cast<int>(summary.termination_type)
              << " good=" << summary.num_successful_steps << " bad=" << summary.num_unsuccessful_steps
              << " initial=" << summary.initial_cost << " final=" << summary.final_cost
              << " minimizer_ms=" << summary.minimizer_time_in_seconds*1000.0
              << " residuals=" << summary.num_residuals_reduced << " message=" << summary.message;
  }

  // update landmarks""")
    change(ceres+'include/okvis/Estimator.hpp', ' public:\n', ''' public:
  bool stage2StateMarginals(uint64_t id, double* pose, double* speed);
''')
    change(ceres+'src/Estimator.cpp', '// Get pose for a given pose ID.', '''bool Estimator::stage2StateMarginals(uint64_t id, double* pose, double* speed) {
  std::shared_ptr<ceres::ParameterBlock> p, v;
  okvis::kinematics::Transformation T_WS;
  return getGlobalStateParameterBlockPtr(id, GlobalStates::T_WS, p) &&
    getSensorStateParameterBlockPtr(id, 0, SensorStates::Imu, ImuSensorStates::SpeedAndBias, v) &&
    get_T_WS(id,T_WS) && mapPtr_->stage2Marginals(p->parameters(),v->parameters(),pose,speed,T_WS.C().col(0));
}

// Get pose for a given pose ID.''')
    change(ceres+'src/Estimator.cpp','#include <okvis/ceres/SonarError.hpp>', '''#include <okvis/ceres/SonarError.hpp>
#include "stage2_joint_sonar_range.hpp"''')
    change(ceres+'src/Estimator.cpp','''    auto sonarError = std::make_shared<ceres::SonarError>(
        T_S_SoBeam, range, heading, informationSonar, std::vector<Eigen::Vector3d>{bestPoint});
    const auto factor = mapPtr_->addResidualBlock(sonarError, nullptr, poseParameterBlock);''','''    static const bool stage2JointSonar = std::getenv("STAGE2_JOINT_SONAR_RANGE") != nullptr;
    ::ceres::ResidualBlockId factor = nullptr;
    if (stage2JointSonar) {
      // The jointly estimated landmark is not an independent absolute anchor.
      auto error = std::make_shared<ceres::Stage2JointSonarRange>(T_S_SoBeam,range,informationSonar);
      factor = mapPtr_->addResidualBlock(error,nullptr,poseParameterBlock,mapPtr_->parameterBlockPtr(bestId));
    } else {
      auto error = std::make_shared<ceres::SonarError>(
          T_S_SoBeam, range, heading, informationSonar, std::vector<Eigen::Vector3d>{bestPoint});
      factor = mapPtr_->addResidualBlock(error,nullptr,poseParameterBlock);
    }''')
    change(ceres+'src/Estimator.cpp','''      if (std::dynamic_pointer_cast<ceres::PoseError>(
              residuals[r].errorInterfacePtr)) {  // avoids linearising initial pose error''','''      if (std::dynamic_pointer_cast<ceres::Stage2JointSonarRange>(residuals[r].errorInterfacePtr)) {
        // Experimental joint factor is window-only. Do not freeze its landmark
        // into the prior when the owner pose or landmark retires.
        mapPtr_->removeResidualBlock(residuals[r].residualBlockId);
        continue;
      }
      if (std::dynamic_pointer_cast<ceres::PoseError>(
              residuals[r].errorInterfacePtr)) {  // avoids linearising initial pose error''')
    change(ceres+'src/Estimator.cpp','''        if (marginalize && errorTermAdded) {
          paremeterBlocksToBeMarginalized.push_back(pit->first);''','''        if (marginalize && errorTermAdded) {
          for (const auto& residual : mapPtr_->residuals(pit->first)) {
            if (std::dynamic_pointer_cast<ceres::Stage2JointSonarRange>(residual.errorInterfacePtr))
              mapPtr_->removeResidualBlock(residual.residualBlockId);
          }
          paremeterBlocksToBeMarginalized.push_back(pit->first);''')
    change(threaded+'include/okvis/ThreadedKFVio.hpp',' public:\n', ''' public:
  using Stage2PoseCov = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  using Stage2SpeedCov = Eigen::Matrix<double, 9, 9, Eigen::RowMajor>;
  using Stage2Quality = std::function<void(const okvis::Time&, const okvis::kinematics::Transformation&,
      const Stage2PoseCov&, const Stage2SpeedCov&, bool, double)>;
  void setStage2QualityCallback(const Stage2Quality& callback) { stage2Quality_ = callback; }
''')
    change(threaded+'include/okvis/ThreadedKFVio.hpp','    EIGEN_MAKE_ALIGNED_OPERATOR_NEW\n    okvis::Time stamp;', '''    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Stage2PoseCov stage2PoseCov = Stage2PoseCov::Zero();
    Stage2SpeedCov stage2SpeedCov = Stage2SpeedCov::Zero();
    bool stage2CovValid = false;
    double stage2CovMs = 0.;
    okvis::Time stamp;''')
    change(threaded+'include/okvis/ThreadedKFVio.hpp','  // lock lastState_mutex_ when accessing these','''  Stage2Quality stage2Quality_;

  // lock lastState_mutex_ when accessing these''')
    change(threaded+'src/ThreadedKFVio.cpp','      // saving optimized state and saving it in OptimizationResults struct','''      if (stage2Quality_ && !parameters_.publishing.publishImuPropagatedState) {
        const auto started = std::chrono::steady_clock::now();
        result.stage2CovValid = estimator_.stage2StateMarginals(frame_pairs->id(), result.stage2PoseCov.data(),
                                                              result.stage2SpeedCov.data());
        result.stage2CovMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-started).count();
      }

      // saving optimized state and saving it in OptimizationResults struct''')
    change(threaded+'src/ThreadedKFVio.cpp','    if (fullStateCallback_ && !result.onlyPublishLandmarks)', '''    if (stage2Quality_ && !result.onlyPublishLandmarks)
      stage2Quality_(result.stamp, result.T_WS, result.stage2PoseCov, result.stage2SpeedCov,
                    result.stage2CovValid, result.stage2CovMs);
    if (fullStateCallback_ && !result.onlyPublishLandmarks)''')
    change('src/okvis_node.cpp','#include <string>','''#include <string>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <limits>
#include <std_msgs/msg/string.hpp>''')
    change('src/Publisher.cpp','''  if ((_t.seconds() - lastOdometryTime_.seconds()) < 1.0 / parameters_.publishing.publishRate)
    return;  // control the publish rate''','''  static const bool sourceCadence = std::getenv("STAGE2_PUBLISH_COVARIANCE") != nullptr;
  if (sourceCadence) {
    // One odometry message for each optimized stereo state, paired with that
    // state's covariance. Do not double-throttle ~10 Hz camera samples by a
    // floating point 10 Hz check that discarded close to half the originals.
    if (_t.nanoseconds() <= lastOdometryTime_.nanoseconds()) return;
  } else if ((_t.seconds() - lastOdometryTime_.seconds()) < 1.0 / parameters_.publishing.publishRate) {
    return;
  }''')
    change('src/okvis_node.cpp','  okvis_estimator.setFullStateCallback','''  if (std::getenv("STAGE2_PUBLISH_COVARIANCE")) {
    // Preserve the native world/world frame ABI. A different publication
    // transform or body lever arm needs its own covariance Jacobian.
    if (!parameters.publishing.T_Wc_W.T().isApprox(Eigen::Matrix4d::Identity()) ||
        !parameters.imu.T_BS.T().isApprox(Eigen::Matrix4d::Identity()) ||
        parameters.publishing.velocitiesFrame != okvis::FrameName::Wc ||
        parameters.publishing.publishImuPropagatedState) {
      LOG(ERROR) << "Stage 2 marginal ABI requires fixed-frame world velocity, colocated IMU, optimized states";
      return 3;
    }
    const auto pub = node->create_publisher<std_msgs::msg::String>("stage2_state_quality", 16);
    const double gyroVar = parameters.imu.sigma_g_c * parameters.imu.sigma_g_c * parameters.imu.rate;
    const bool planar = std::getenv("STAGE2_HORIZONTAL_MARGINALS") != nullptr;
    const std::string method = planar ? "ceres_square_root_world_xy_heading+world_vxy_body_gyro_z" :
      std::getenv("STAGE2_SQUARE_ROOT_COVARIANCE")
      ? "ceres_square_root_pose_speed_bias+imu_gyro_density"
      : "ceres_observable_schur_pose_speed_bias+imu_gyro_density";
    okvis_estimator.setStage2QualityCallback([pub,gyroVar,method,planar](const auto& stamp, const auto& pose,
        const auto& pc, const auto& vc, bool valid, double ms) {
      okvis::ThreadedKFVio::Stage2PoseCov twist = okvis::ThreadedKFVio::Stage2PoseCov::Zero();
      if (planar) {
        twist.setConstant(std::numeric_limits<double>::quiet_NaN());
        twist.topLeftCorner<2,2>() = vc.template topLeftCorner<2,2>();
        // Two native world linear components plus measured body z gyro.
        for (int i=0; i<2; ++i) {
          twist(i,5) = -vc(i,5); twist(5,i) = -vc(5,i);
        }
        twist(5,5) = vc(5,5) + gyroVar;
        for (int i : {0,1,5}) for (int j : {0,1,5}) {
          valid = valid && std::isfinite(pc(i,j)) && std::isfinite(twist(i,j));
          if (i==j) valid = valid && pc(i,i)>0. && twist(i,i)>0.;
        }
      } else {
        const Eigen::Matrix3d worldFromImu = pose.C();
        twist.topLeftCorner<3,3>() = vc.template topLeftCorner<3,3>();
        twist.topRightCorner<3,3>() = -vc.template block<3,3>(0,3)*worldFromImu.transpose();
        twist.bottomLeftCorner<3,3>() = twist.topRightCorner<3,3>().transpose();
        twist.bottomRightCorner<3,3>() = worldFromImu *
          (vc.template block<3,3>(3,3) + Eigen::Matrix3d::Identity()*gyroVar) * worldFromImu.transpose();
        valid = valid && pc.allFinite() && twist.allFinite() && pc.diagonal().minCoeff() > 0. &&
          twist.diagonal().minCoeff() > 0.;
      }
      std::ostringstream out;
      out << std::setprecision(17) << "{\\\"source_ns\\\":" << stamp.toNSec()
          << ",\\\"horizontal_valid\\\":" << (valid ? "true" : "false") << ",\\\"covariance_ms\\\":" << ms
          << ",\\\"horizontal_axes_only\\\":" << (planar ? "true" : "false")
          << ",\\\"covariance_source\\\":\\\"" << method << "\\\"";
      if (valid) {
        auto emit = [&out](const char* name, const auto& data) {
          out << ",\\\"" << name << "\\\":[";
          for (int i=0; i<36; ++i) {
            if (i) out << ',';
            if (std::isfinite(data.data()[i])) out << data.data()[i]; else out << "null";
          }
          out << ']';
        };
        emit("pose_covariance", pc);
        emit("twist_covariance", twist);
      }
      out << '}';
      std_msgs::msg::String msg;
      msg.data = out.str();
      pub->publish(msg);
    });
  }

  okvis_estimator.setFullStateCallback''')
    patch.write_text(''.join(line for name, new in files.items() for line in difflib.unified_diff(
        (base/name).read_text().splitlines(keepends=True),new.splitlines(keepends=True),
        fromfile=f'a/{name}',tofile=f'b/{name}')))
    for name, new in files.items():
        target=lane/name
        if target.read_text()!=new:
            target.write_text(new)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('base', type=Path)
    cli.add_argument('lane', type=Path)
    cli.add_argument('patch', type=Path)
    a=cli.parse_args()
    main(a.base,a.lane,a.patch)
