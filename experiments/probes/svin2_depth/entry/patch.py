"""Produce an isolated OKVIS overlay from the pinned B0 image-enhanced build."""
from pathlib import Path
import os, shutil, hashlib

src = Path(os.environ['ref'])
dst = Path(os.environ['it']) / 'dyn'
here = Path(__file__).parent
assert dst.resolve() != src.resolve()
def check(name, expected):
    assert hashlib.sha256((src/name).read_bytes()).hexdigest() == expected, name

check('okvis_node','21767749b47fc13090c974a7d21844ad3818987fd61395fc25f690a03b32f91b')
check('ThreadedKFVio.cpp','9a06d501ecffc06e2cc90af697701a176a6f77e32ed62e35348eb940c7cc3e0e')
check('Estimator.cpp','ae3d5196218ff5c31463799ca56ffa6b9b82f8f5b54510461fcff4d9da07231d')
if not dst.exists():
    shutil.copytree(src, dst)

def save(name, code):
    p = dst/name
    if not p.exists() or p.read_text() != code:
        p.write_text(code)

def edit(s, before, after):
    assert s.count(before) == 1, before
    return s.replace(before, after)

s = (src/'ThreadedKFVio.cpp').read_text()
s = edit(s, 'void ThreadedKFVio::matchingLoop() {', '''void ThreadedKFVio::matchingLoop() {
  auto& launch = entry::window();
  launch = entry::Window{};''')
start = s.index('      if (firstSupportedState) {')
end = s.index('      const auto firstImu =', start)
s = s[:start] + '''      if (estimator_.numFrames() == 0) {
        if (!firstSupportedState || benchFixtureOptIn) {
          LOG(ERROR) << "[B0_ENTRY] need a confirmed level dry support";
          addStateTimer.stop();
          continue;
        }
        const auto ns = frameTimestamp.toNSec();
        const char* reason = nullptr;
        if (!launch.last.t) {
          reason = startup::selectStationaryPrefix(mode, firstStartupImuStampNs_.load(),
              ns, imu_params_.rate, imu_params_.g, imuData);
          if (!reason && imuData.back().timeStamp.toNSec() - imuData.front().timeStamp.toNSec()
                          < 2500000000ULL) reason = "collecting_dry_imu";
          if (!reason && (depthData.empty() || depthData.back().measurement.depth > 0.03 ||
              ns - depthData.back().timeStamp.toNSec() > 750000000ULL)) reason = "dry_check";
          if (!reason) {
            b0::SupportedStart dry(imuData, imu_params_, std::getenv("SVIN2_PRECAMERA_IMU"));
            // Known level FRD cradle only. A single unknown attitude cannot
            // distinguish accelerometer bias from tilt.
            const entry::V ba = dry.acceleration + entry::V(0,0,imu_params_.g);
            if (ba.norm() > 0.025) {
              reason = "cradle_not_level";
            } else {
              launch.bg = dry.bias;
              launch.ba = ba;
              launch.gyroVariance = dry.gyroVariance;
              launch.last.t = ns;
              launch.last.R.diagonal() << 1,-1,-1;
              LOG(INFO) << "[B0_ENTRY_DRY] frame_ns=" << ns << " samples=" << imuData.size()
                        << " warm=" << dry.warmSamples << " bg=" << launch.bg.transpose()
                        << " ba=" << ba.transpose();
              reason = "await_submersion";
            }
          }
        } else {
          std::vector<entry::Imu> motion;
          for (const auto& d : imuData)
            motion.push_back({d.timeStamp.toNSec(), d.measurement.gyroscopes,
                              d.measurement.accelerometers});
          std::vector<entry::Pressure> pressure;
          for (const auto& d : depthData)
            pressure.push_back({d.timeStamp.toNSec(), d.measurement.depth});
          reason = launch.observe(ns, frame->image(0), frame->image(1), motion, pressure);
          if (!reason && frame->numKeypoints() < 15) reason = "few_native_keypoints";
        }
        if (reason) {
          if (lastStartupWait != reason) {
            lastStartupWait = reason;
            LOG(WARNING) << "[B0_ENTRY_WAIT] frame_ns=" << ns << " reason=" << reason;
          }
          addStateTimer.stop();
          continue;
        }
        const auto& r = launch.result;
        firstDepth_ = r.depth;
        isFirstDepth_ = false;
        depthData.clear();
        LOG(INFO) << "[B0_ENTRY_READY] frame_ns=" << ns << " first_ns=" << launch.frames.front().t
                  << " n=" << launch.frames.size() << " tracks=" << launch.pixels.size()
                  << " s1=" << r.s1 << " s2=" << r.s2 << " depth=" << r.depth
                  << " depth_rms=" << r.depthRms << " pos_rms=" << r.posRms
                  << " g=" << r.g.transpose() << " v=" << r.v.transpose()
                  << " q=" << r.q.coeffs().transpose();
      }
''' + s[end:]
s = edit(s,'initialized_from_supported_stationary','initialized_from_water_entry')
start = s.index('  if (isFirstDepth_) {')
end = s.index('  if (!std::isfinite(firstDepth_))',start)
s = s[:start] + '  if (isFirstDepth_) return okvis::DepthMeasurementDeque(first, last);\n' + s[end:]
save('ThreadedKFVio.cpp', '#include "entry.hpp"\n#include "supported_start.hpp"\n' + s)

s = (src/'Estimator.cpp').read_text()
start = s.index('    bool success0 = initPoseFromImu')
end = s.index('    // Sharmin', start)
s = s[:start] + '''    const auto& boot = entry::window();
    if (!boot.result.stamp || boot.result.stamp != multiFrame->timestamp().toNSec()) return false;
    T_WS = okvis::kinematics::Transformation(Eigen::Vector3d::Zero(), boot.result.q);

''' + s[end:]
s = edit(s, '    speedAndBias.segment<3>(6) = imuParametersVec_.at(0).a0;',
         '''    speedAndBias.head<3>() = boot.result.v;
    speedAndBias.segment<3>(3) = boot.bg;
    speedAndBias.segment<3>(6) = boot.ba;''')
start = s.index('  std::optional<b0::SupportedStart> start;')
end = s.index('  if (fixturePinned) {',start)
s = s[:start] + s[end:]  # no static-acceleration observation at the moving wet frame
start = s.index('    if (start) {')
end = s.index('    if (fixturePinned && havePreviousState) {',start)
s = s[:start] + s[end:]
s = edit(s,'      const double sigma_bg = imuParametersVec_.at(0).sigma_bg;\n','')
start = s.index('      const double speedVariance =')
end = s.index('      std::shared_ptr<ceres::SpeedAndBiasError>',start)
s = s[:start] + '''      const double speedVariance = 0.04 * 0.04;
      const double gyroVariance = entry::window().gyroVariance;
''' + s[end:]
save('Estimator.cpp', '#include "entry.hpp"\n' + s)
for name in ('entry.hpp', 'entry.cpp', 'solve.cpp', 'test.cpp'):
    if (here/name).is_file():
        save(name, (here/name).read_text())
