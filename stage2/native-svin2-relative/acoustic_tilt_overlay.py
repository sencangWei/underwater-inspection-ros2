"""Isolate the startup tilt-row marginalization experiment from all normal builds."""

from pathlib import Path
import shutil


def apply_acoustic_tilt_retention(put, method, ros_node, include_dir):
    name = "AcousticTiltRows.hpp"
    shutil.copyfile(Path(__file__).with_name(name), include_dir / name)

    header = include_dir / "AcousticNativeMode.hpp"
    put(header, 'inline constexpr std::uint64_t acousticStateStepNs',
        '''inline bool keepAcousticTiltPriorRequested() {
  static const bool enabled = [] {
    const char* value = std::getenv("STAGE2_KEEP_ACOUSTIC_TILT_PRIOR");
    if (!value || !*value || std::string(value) == "0") return false;
    if (std::string(value) != "1" || !acousticNativeRequested())
      throw std::runtime_error("tilt retention requires acoustic native replay and a 0/1 switch");
    return true;
  }();
  return enabled;
}

inline constexpr std::uint64_t acousticStateStepNs''')
    put(ros_node, '    if (okvis::stage2_relative::acousticNativeRequested()) {',
        '''    const bool keepTilt = okvis::stage2_relative::keepAcousticTiltPriorRequested();
    if (okvis::stage2_relative::acousticNativeRequested()) {
      LOG(INFO) << "[STAGE2_ACOUSTIC_TILT_PRIOR] status=" << (keepTilt ? "enabled" : "disabled")
                << " sigma_deg=5";''')
    put(method, '#include <okvis/ceres/RelativeHorizontalError.hpp>',
        '''#include <okvis/ceres/RelativeHorizontalError.hpp>
#include <okvis/ceres/AcousticNativeMode.hpp>
#include <okvis/ceres/AcousticTiltRows.hpp>''')
    put(method, '''      if (std::dynamic_pointer_cast<ceres::PoseError>(
              residuals[r].errorInterfacePtr)) {  // avoids linearising initial pose error
        mapPtr_->removeResidualBlock(residuals[r].residualBlockId);
        reDoFixation = true;
        continue;
      }''',
        '''      if (const auto posePrior = std::dynamic_pointer_cast<ceres::PoseError>(
              residuals[r].errorInterfacePtr)) {  // only tilt may be linearised in the trial
        mapPtr_->removeResidualBlock(residuals[r].residualBlockId);
        reDoFixation = true;
        if (stage2_relative::keepAcousticTiltPriorRequested() && stage2LiveSeed_
            && it->second.timestamp.toNSec() == stage2LiveSeed_->frameNs
            && posePrior->information()(3, 3) > 0.0 && posePrior->information()(4, 4) > 0.0) {
          auto tilt = std::make_shared<ceres::AcousticTiltRows>(posePrior);
          const auto id = mapPtr_->addResidualBlock(tilt, nullptr,
                       mapPtr_->parameterBlockPtr(it->second.global[GlobalStates::T_WS].id));
          if (!id || !marginalizationErrorPtr_->addResidualBlock(id))
            throw std::runtime_error("failed to retain acoustic startup tilt rows");
          LOG(INFO) << "[STAGE2_ACOUSTIC_TILT_PRIOR] status=retained"
                    << " source_ns=" << it->second.timestamp.toNSec()
                    << " frame_ns=" << statesMap_.rbegin()->second.timestamp.toNSec()
                    << " sigma_deg=5";
        }
        continue;
      }''')
