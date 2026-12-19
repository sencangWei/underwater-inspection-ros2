#pragma once
#include "sonar_factor.hpp"
#include "sonar_queue.hpp"
#include <Eigen/Eigenvalues>
#include <glog/logging.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <unordered_map>
#include <vector>

namespace b0sonar {

struct MapPoint {
  Eigen::Vector3d position;
  uint64_t ns;
};

struct VoxelKey {
  int64_t x, y, z;
  bool operator==(const VoxelKey& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKeyHash {
  size_t operator()(const VoxelKey& k) const {
    uint64_t h = 1469598103934665603ULL;
    for (int64_t v : {k.x, k.y, k.z}) {
      h ^= static_cast<uint64_t>(v);
      h *= 1099511628211ULL;
      h ^= h >> 32;
    }
    return static_cast<size_t>(h);
  }
};

class SonarMap {
 public:
  SonarMap() {
    voxel_ = env_double("B0_NATIVE_SONAR_VOXEL", 0.12, 0.05, 0.40);
    sigma_ = env_double("B0_NATIVE_SONAR_SIGMA", 5.0, 0.02, 5.0);
    omni_sigma_ = env_double("B0_NATIVE_SONAR_OMNI_SIGMA", 10.0, 0.02, 10.0);
    gate_ = env_double("B0_NATIVE_SONAR_GATE", 0.25, 0.05, 1.0);
    max_age_ns_ = static_cast<uint64_t>(env_double("B0_NATIVE_SONAR_MAX_AGE", 2.0, 0.2, 60.0) * 1e9);
    max_range_ = env_double("B0_NATIVE_SONAR_MAX_RANGE", 12.0, 1.0, 30.0);
    trace_ = env_flag("B0_NATIVE_SONAR_TRACE");
    mask_ = static_cast<int>(env_double("B0_NATIVE_SONAR_MASK", 7.0, 0.0, 7.0));
  }

  template <class PoseBlock, class Map>
  void process(const PoseBlock& poseBlock, Map* mapPtr, uint64_t now_ns) {
    // Insert the previous frame's endpoints using its now-optimized pose.
    if (pending_pose_id_ != 0 && !pending_pings_.empty()) {
      auto old_block = mapPtr->parameterBlockPtr(pending_pose_id_);
      if (old_block) {
        const double* op = old_block->parameters();
        const Eigen::Vector3d ot(op[0], op[1], op[2]);
        Eigen::Quaterniond oq(op[6], op[3], op[4], op[5]);
        if (ot.allFinite() && oq.norm() > 1.e-9) {
          oq.normalize();
          const Eigen::Matrix3d oR = oq.toRotationMatrix();
          for (const auto& ping : pending_pings_)
            for (const Eigen::Vector3d& body : ping.points) {
              const Eigen::Vector3d world = ot + oR * body;
              if (!world.allFinite() || world.norm() > 1000.0) continue;
              const VoxelKey key = cell(world);
              auto it = map_.find(key);
              if (it == map_.end()) {
                if (map_.size() < 400000) map_.emplace(key, MapPoint{world, ping.ns});
              } else if (ping.ns > it->second.ns && ping.ns - it->second.ns > max_age_ns_) {
                it->second = MapPoint{world, ping.ns};
              }
            }
        }
      }
      pending_pings_.clear();
      pending_pose_id_ = 0;
    }
    auto pings = take_latest_after(last_ns_);
    last_ns_ = now_ns;
    ++frames_;
    if (pings.empty()) {
      maybe_log(0, 0, 0);
      return;
    }
    const double* params = poseBlock->parameters();
    const Eigen::Vector3d t(params[0], params[1], params[2]);
    Eigen::Quaterniond q(params[6], params[3], params[4], params[5]);
    if (!t.allFinite() || !(q.norm() > 1.e-9)) {
      maybe_log(0, 0, 0);
      return;
    }
    q.normalize();
    const Eigen::Matrix3d R = q.toRotationMatrix();
    static ::ceres::HuberLoss loss(1.5);
    int added = 0, tested = 0, points_seen = 0;
    double res_abs_sum = 0.0, res_abs_max = 0.0;
    std::vector<Ping> consumed;
    consumed.reserve(pings.size());

    // Associate against the map as it was before this frame, then insert the
    // current frame's endpoints. This prevents self-matching within a frame.
    for (const auto& ping : pings) {
      if (!(mask_ & (1 << ping.sensor))) continue;
      const size_t n = ping.points.size();
      if (!n) continue;
      const size_t cap = ping.sensor == 0 ? 24u : 12u;
      const size_t stride = std::max<size_t>(1, (n + cap - 1) / cap);
      const double sqrt_info = 1.0 / (ping.sensor == 0 ? sigma_ : omni_sigma_);
      for (size_t k = 0; k < n; k += stride) {
        const Eigen::Vector3d& body = ping.points[k];
        const Eigen::Vector3d world = t + R * body;
        if (world.norm() > 1000.0) continue;
        ++tested;
        Eigen::Vector3d normal, centroid;
        if (!fit_plane(world, ping.sensor, now_ns, normal, centroid)) continue;
        const double residual = normal.dot(world - centroid);
        res_abs_max = std::max(res_abs_max, std::abs(residual));
        res_abs_sum += std::abs(residual);
        if (std::abs(residual) > gate_) continue;
        auto cost = std::make_shared<MapPlaneError>(body, normal, centroid, sqrt_info);
        const auto factor = mapPtr->addResidualBlock(cost, &loss, poseBlock);
        if (factor) ++added;
      }
    }
    for (const auto& ping : pings) points_seen += static_cast<int>(ping.points.size());
    pending_pose_id_ = poseBlock->id();
    pending_pings_ = pings;
    factors_ += static_cast<size_t>(added);
    mean_res_ = tested ? res_abs_sum / tested : 0.0;
    max_res_ = res_abs_max;
    maybe_log(added, tested, points_seen);
  }

 private:
  static bool env_flag(const char* name) {
    const char* v = std::getenv(name);
    return v && std::string(v) == "1";
  }
  static double env_double(const char* name, double fallback, double lo, double hi) {
    const char* v = std::getenv(name);
    if (!v) return fallback;
    const double x = std::atof(v);
    return (std::isfinite(x) && x >= lo && x <= hi) ? x : fallback;
  }
  VoxelKey cell(const Eigen::Vector3d& p) const {
    return {static_cast<int64_t>(std::floor(p.x() / voxel_)),
            static_cast<int64_t>(std::floor(p.y() / voxel_)),
            static_cast<int64_t>(std::floor(p.z() / voxel_))};
  }

  bool fit_plane(const Eigen::Vector3d& world, int sensor, uint64_t now_ns,
                 Eigen::Vector3d& normal, Eigen::Vector3d& centroid) const {
    if (map_.empty()) return false;
    const VoxelKey c = cell(world);
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(48);
    const int64_t r = 2;
    for (int64_t dx = -r; dx <= r; ++dx)
      for (int64_t dy = -r; dy <= r; ++dy)
        for (int64_t dz = -r; dz <= r; ++dz) {
          const auto it = map_.find({c.x + dx, c.y + dy, c.z + dz});
          if (it == map_.end()) continue;
          if (now_ns > it->second.ns + max_age_ns_) continue;
          const double dist = (it->second.position - world).norm();
          if (dist <= 0.42) pts.push_back(it->second.position);
        }
    if (pts.size() < (sensor == 0 ? 7 : 10)) return false;
    centroid.setZero();
    for (const auto& p : pts) centroid += p;
    centroid /= static_cast<double>(pts.size());
    if (sensor == 0) {
      // Echo is a horizontal fan: its points lie on a horizontal slice and
      // form 1-D curves in XY. Fit a 2-D line, not a degenerate 3-D plane.
      if (pts.size() < 7) return false;
      Eigen::Vector2d mean = centroid.head<2>();
      Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
      for (const auto& p : pts) {
        const Eigen::Vector2d d = p.head<2>() - mean;
        cov += d * d.transpose();
      }
      cov /= static_cast<double>(pts.size());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
      if (eig.info() != Eigen::Success) return false;
      const Eigen::Vector2d eval = eig.eigenvalues();
      if (!(eval[1] > 2.0e-4) || !(eval[0] < 0.20 * eval[1])) return false;
      const Eigen::Vector2d n2 = eig.eigenvectors().col(0).normalized();
      normal = Eigen::Vector3d(n2.x(), n2.y(), 0.0);
      return normal.allFinite();
    }
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& p : pts) {
      const Eigen::Vector3d d = p - centroid;
      cov += d * d.transpose();
    }
    cov /= static_cast<double>(pts.size());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    if (eig.info() != Eigen::Success) return false;
    const Eigen::Vector3d eval = eig.eigenvalues();  // ascending
    // Reject line-like patches: a plane needs real 2-D spread.
    if (!(eval[1] > 2.0e-4) || !(eval[1] > 0.20 * eval[2]) ||
        !(eval[0] < 0.12 * eval[1])) return false;
    normal = eig.eigenvectors().col(0).normalized();
    return normal.allFinite();
  }

  void maybe_log(int added, int tested, int points) {
    if (trace_ || frames_ % 100 == 0) {
      LOG(INFO) << "[B0_SONAR_FACTOR] frame_ns=" << last_ns_ << " frames=" << frames_
                << " map_voxels=" << map_.size() << " added=" << added
                << " tested=" << tested << " points=" << points
                << " mean_res_m=" << mean_res_ << " max_res_m=" << max_res_
                << " total_factors=" << factors_ << " sigma_m=" << sigma_ << " omni_sigma_m=" << omni_sigma_;
    }
  }

  std::unordered_map<VoxelKey, MapPoint, VoxelKeyHash> map_;
  double voxel_ = 0.12;
  double sigma_ = 0.12;
  double gate_ = 0.25;
  double max_range_ = 12.0;
  double mean_res_ = 0.0;
  double max_res_ = 0.0;
  uint64_t max_age_ns_ = 2000000000ULL;
  double omni_sigma_ = 0.60;
  bool trace_ = false;
  int mask_ = 7;
  uint64_t last_ns_ = 0;
  uint64_t pending_pose_id_ = 0;
  std::vector<Ping> pending_pings_;
  size_t frames_ = 0;
  size_t factors_ = 0;
};

}  // namespace b0sonar
