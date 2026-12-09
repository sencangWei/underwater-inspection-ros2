#pragma once

#include <ceres/ceres.h>
#include <ceres/crs_matrix.h>
#include <ceres/version.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

namespace stage2_covariance_detail {

inline int tangentSize(const ::ceres::Problem& problem, const double* block) {
#if CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR < 2
  return problem.ParameterBlockLocalSize(block);
#else
  return problem.ParameterBlockTangentSize(block);
#endif
}

struct Landmark {
  explicit Landmark(int state_size)
      : cross(Eigen::Matrix<double, Eigen::Dynamic, 3>::Zero(state_size, 3)),
        active(state_size, false) {}

  Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
  Eigen::Matrix<double, Eigen::Dynamic, 3> cross;
  std::vector<bool> active;
  std::vector<int> used;
};

struct Entry {
  int index;
  double jacobian;
};

enum class Rejection {
  target_block,
  tangent_dimensions,
  jacobian_eval,
  jacobian_shape,
  jacobian_value,
  coupled_nuisance,
  state_information,
  nuisance_information,
  nuisance_cross_null,
  state_eigensolver,
  schur_negative,
  target_null,
  covariance_output,
  count,
};

inline bool reject(Rejection r, double value1=0., double value2=0., double value3=0., bool* logged=nullptr) {
  static const bool trace = [] {
    const char* enabled = std::getenv("STAGE2_COVARIANCE_TRACE");
    return enabled && enabled[0] == '1' && enabled[1] == '\0';
  }();
  if (trace) {
    static constexpr const char* labels[] = {
      "target_block", "tangent_dimensions", "jacobian_eval", "jacobian_shape", "jacobian_value",
      "coupled_nuisance", "state_information", "nuisance_information", "nuisance_cross_null",
      "state_eigensolver", "schur_negative", "target_null", "covariance_output",
    };
    static std::atomic<unsigned> counts[static_cast<unsigned>(Rejection::count)]{};
    const auto kind = static_cast<unsigned>(r);
    const auto n = counts[kind].fetch_add(1, std::memory_order_relaxed) + 1;
    if (n <= 5 || n % 64 == 0) {
      if (logged) *logged = true;
      std::fprintf(stderr, "STAGE2_COVARIANCE_REJECT reason=%s count=%u a=%.9g b=%.9g c=%.9g\n",
                   labels[kind], n, value1, value2, value3);
    }
  }
  return false;
}

template <class Derived>
inline void logNullAxes(const Eigen::MatrixBase<Derived>& normalized, const Eigen::VectorXd& scale,
                        int pose, int speed, int requested_speed_axes) {
  const Eigen::VectorXd raw = normalized.array()/scale.array();
  std::ostringstream output;
  output << "STAGE2_COVARIANCE_NULL_AXES requested_speed_axes=" << requested_speed_axes;
  const auto append = [&](const char* label, auto axes) {
    output << ' ' << label << "=[";
    for (int i=0; i<axes.size(); ++i) output << (i ? "," : "") << axes[i];
    output << ']';
  };
  append("normalized_pose", normalized.template segment<6>(pose));
  append("normalized_velocity", normalized.template segment<3>(speed));
  append("normalized_gyro_bias", normalized.template segment<3>(speed+3));
  append("normalized_accel_bias", normalized.template segment<3>(speed+6));
  // Actual tangent-coordinate amplitudes of the unit normalized direction,
  // not comparable norms across metres, radians and bias units.
  append("unscaled_pose", raw.segment<6>(pose));
  append("unscaled_velocity", raw.segment<3>(speed));
  append("unscaled_gyro_bias", raw.segment<3>(speed+3));
  append("unscaled_accel_bias", raw.segment<3>(speed+6));
  std::fprintf(stderr, "%s\n", output.str().c_str());
}

template <int Size>
inline Eigen::Matrix<double, Size, Size, Eigen::RowMajor> select(
    int offset, const Eigen::MatrixXd& modes, const Eigen::VectorXd& inverse_roots,
    const Eigen::VectorXd& state_scale) {
  Eigen::Matrix<double, Size, Eigen::Dynamic> weighted = modes.middleRows<Size>(offset);
  weighted.array().rowwise() *= inverse_roots.transpose().array();
  weighted.array().colwise() /= state_scale.segment<Size>(offset).array();
  return weighted * weighted.transpose();
}

}  // namespace stage2_covariance_detail

enum class Stage2VelocityCovarianceMode { full_speed_and_bias, velocity_and_gyro_bias };

// Schur complement of the original robustified tangent Jacobian. A range-null
// landmark direction may be eliminated only if it has no state cross term.
// No damping, gauge fixing, external truth, or guessed covariance is added.
// This is meant for OKVIS homogeneous (4-dimensional ambient, 3-dimensional
// tangent) landmark blocks, independent row by row. Other variable blocks
// remain to be marginalized jointly in the complete retained state system.
// On failure, output buffers are left unchanged. In explicit velocity/gyro
// mode, v still has 9x9 row-major storage but only its leading 6x6 is an
// output. Rows/columns for accelerometer bias receive NaN sentinels.
inline bool stage2ObservableMarginals(::ceres::Problem& problem, const double* pose,
                                      const double* speed, double* p, double* v,
                                      Stage2VelocityCovarianceMode mode=Stage2VelocityCovarianceMode::full_speed_and_bias) {
  using namespace stage2_covariance_detail;
  if (!pose || !speed || pose == speed || !p || !v || !problem.HasParameterBlock(pose) ||
      !problem.HasParameterBlock(speed) || problem.IsParameterBlockConstant(pose) ||
      problem.IsParameterBlockConstant(speed) || tangentSize(problem, pose) != 6 ||
      tangentSize(problem, speed) != 9) {
    return reject(Rejection::target_block);
  }

  ::ceres::Problem::EvaluateOptions options;
  options.apply_loss_function = true;
  options.num_threads = 1;
  std::vector<double*> blocks, nuisance;
  problem.GetParameterBlocks(&blocks);
  int size = 0, pose_offset = -1, speed_offset = -1;
  for (double* block : blocks) {
    if (problem.IsParameterBlockConstant(block)) continue;
    const int dim = tangentSize(problem, block);
    if (dim <= 0) return reject(Rejection::tangent_dimensions, dim);
    if (problem.ParameterBlockSize(block) == 4 && dim == 3) {
      nuisance.push_back(block);
      continue;
    }
    if (block == pose) pose_offset = size;
    if (block == speed) speed_offset = size;
    size += dim;
    options.parameter_blocks.push_back(block);
  }
  if (pose_offset < 0 || speed_offset < 0) return reject(Rejection::tangent_dimensions, pose_offset, speed_offset, size);
  options.parameter_blocks.insert(options.parameter_blocks.end(), nuisance.begin(), nuisance.end());

  ::ceres::CRSMatrix jacobian;
  double cost = 0.;
  if (!problem.Evaluate(options, &cost, nullptr, nullptr, &jacobian) || !std::isfinite(cost)) {
    return reject(Rejection::jacobian_eval, cost, size, nuisance.size());
  }
  if (jacobian.num_cols != size + 3 * static_cast<int>(nuisance.size()) ||
      jacobian.rows.size() != static_cast<std::size_t>(jacobian.num_rows + 1)) {
    return reject(Rejection::jacobian_shape, jacobian.num_cols, size, nuisance.size());
  }

  Eigen::MatrixXd state_information = Eigen::MatrixXd::Zero(size, size);
  std::vector<Landmark> landmarks;
  landmarks.reserve(nuisance.size());
  for (std::size_t j = 0; j < nuisance.size(); ++j) landmarks.emplace_back(size);
  std::vector<Entry> state;
  for (int row = 0; row < jacobian.num_rows; ++row) {
    state.clear();
    Eigen::Vector3d feature = Eigen::Vector3d::Zero();
    int landmark = -1;
    for (int k = jacobian.rows[row]; k < jacobian.rows[row + 1]; ++k) {
      const double x = jacobian.values[k];
      const int col = jacobian.cols[k];
      if (!std::isfinite(x) || col < 0 || col >= jacobian.num_cols) return reject(Rejection::jacobian_value, row, col, x);
      if (x == 0.) continue;
      if (col < size) {
        state.push_back({col, x});
      } else {
        const int feature_column = col - size;
        if (landmark >= 0 && feature_column / 3 != landmark) {
          return reject(Rejection::coupled_nuisance, row, landmark, feature_column / 3);
        }
        landmark = feature_column / 3;
        feature[feature_column % 3] = x;
      }
    }
    for (std::size_t i = 0; i < state.size(); ++i) {
      const auto a = state[i];
      for (std::size_t j = 0; j <= i; ++j) {
        const auto b = state[j];
        const double contribution = a.jacobian * b.jacobian;
        state_information(a.index, b.index) += contribution;
        if (a.index != b.index) state_information(b.index, a.index) += contribution;
      }
    }
    if (landmark >= 0) {
      auto& item = landmarks[landmark];
      item.information.noalias() += feature * feature.transpose();
      for (const auto entry : state) {
        item.cross.row(entry.index) += entry.jacobian * feature.transpose();
        if (!item.active[entry.index]) {
          item.active[entry.index] = true;
          item.used.push_back(entry.index);
        }
      }
    }
  }
  if (!state_information.allFinite() || !(state_information.diagonal().array() >= 0.).all()) {
    return reject(Rejection::state_information, state_information.diagonal().minCoeff(), size, 0);
  }
  const Eigen::VectorXd original_scale = state_information.diagonal().cwiseSqrt();
  constexpr double feature_relative_zero = 64 * std::numeric_limits<double>::epsilon();

  for (const auto& item : landmarks) {
    if (item.used.empty()) continue;
    if (!item.information.allFinite() || !item.cross.allFinite()) return reject(Rejection::nuisance_information);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> sub(item.information);
    if (sub.info() != Eigen::Success) return reject(Rejection::nuisance_information, sub.info());
    const double maximum = sub.eigenvalues().maxCoeff(), epsilon = maximum * feature_relative_zero;
    if (!(maximum > 0.) || sub.eigenvalues().minCoeff() < -epsilon) {
      return reject(Rejection::nuisance_information, sub.eigenvalues().minCoeff(), maximum, epsilon);
    }
    Eigen::Matrix<double, Eigen::Dynamic, 3> whitened(item.used.size(), 3);
    for (std::size_t j = 0; j < item.used.size(); ++j) {
      whitened.row(j) = item.cross.row(item.used[j]) * sub.eigenvectors();
      for (int k = 0; k < 3; ++k) {
        if (sub.eigenvalues()[k] <= epsilon) {
          const double tolerance = std::sqrt(epsilon) * original_scale[item.used[j]];
          if (std::abs(whitened(j, k)) > tolerance) {
            return reject(Rejection::nuisance_cross_null, whitened(j, k), tolerance, sub.eigenvalues()[k]);
          }
          whitened(j, k) = 0.;
        } else {
          whitened(j, k) /= std::sqrt(sub.eigenvalues()[k]);
        }
      }
    }
    for (std::size_t i = 0; i < item.used.size(); ++i) {
      const int a = item.used[i];
      for (std::size_t j = 0; j <= i; ++j) {
        const int b = item.used[j];
        const double correction = whitened.row(i).dot(whitened.row(j));
        state_information(a, b) -= correction;
        if (a != b) state_information(b, a) -= correction;
      }
    }
  }

  // Normalize by pre-Schur scales so cancellation cannot hide null state
  // directions. A completely unused variable gets a unit coordinate scale,
  // but no added information, and remains in the null-space check below.
  const double state_relative_zero = 64 * size * std::numeric_limits<double>::epsilon();
  if (!state_information.allFinite()) return reject(Rejection::state_information, size, nuisance.size(), 1);
  const Eigen::VectorXd scale = (original_scale.array() > 0.).select(original_scale, 1.);
  const Eigen::VectorXd unscale = scale.cwiseInverse();
  const Eigen::MatrixXd normalized = unscale.asDiagonal() * state_information * unscale.asDiagonal();
  if (!normalized.allFinite()) return reject(Rejection::state_information, size, nuisance.size(), 2);
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> state_eigen(normalized);
  if (state_eigen.info() != Eigen::Success || !(state_eigen.eigenvalues().maxCoeff() > 0.)) {
    return reject(Rejection::state_eigensolver, state_eigen.info(), size, nuisance.size());
  }
  const double state_zero = state_relative_zero * state_eigen.eigenvalues().maxCoeff();
  if (state_eigen.eigenvalues().minCoeff() < -state_zero) {
    return reject(Rejection::schur_negative, state_eigen.eigenvalues().minCoeff(), state_zero, size);
  }
  Eigen::VectorXd inverse_roots = Eigen::VectorXd::Zero(size);
  const int speed_axes = mode==Stage2VelocityCovarianceMode::velocity_and_gyro_bias ? 6 : 9;
  for (int i = 0; i < size; ++i) {
    if (state_eigen.eigenvalues()[i] > state_zero) {
      inverse_roots[i] = 1. / std::sqrt(state_eigen.eigenvalues()[i]);
      continue;
    }
    // A null mode in an unrelated state is harmless, but not if any requested
    // pose (including yaw), velocity, or bias axis sees the mode.
    const auto null_axis = state_eigen.eigenvectors().col(i);
    const double projection_tolerance = 64 * std::sqrt(std::numeric_limits<double>::epsilon());
    const double pose_projection = null_axis.segment<6>(pose_offset).norm();
    const double speed_projection = null_axis.segment(speed_offset, speed_axes).norm();
    if (pose_projection > projection_tolerance || speed_projection > projection_tolerance) {
      bool logged = false;
      reject(Rejection::target_null, pose_projection, speed_projection, state_eigen.eigenvalues()[i], &logged);
      if (logged) logNullAxes(null_axis, scale, pose_offset, speed_offset, speed_axes);
      return false;
    }
  }
  const auto pp = select<6>(pose_offset, state_eigen.eigenvectors(), inverse_roots, scale);
  if (!pp.allFinite() || !(pp.diagonal().array() > 0.).all()) return reject(Rejection::covariance_output);
  Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> pose_result(p);
  Eigen::Map<Eigen::Matrix<double, 9, 9, Eigen::RowMajor>> speed_result(v);
  if (speed_axes == 6) {
    const auto vv = select<6>(speed_offset, state_eigen.eigenvectors(), inverse_roots, scale);
    if (!vv.allFinite() || !(vv.diagonal().array() > 0.).all()) return reject(Rejection::covariance_output);
    speed_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    speed_result.topLeftCorner<6,6>() = vv;
  } else {
    const auto vv = select<9>(speed_offset, state_eigen.eigenvectors(), inverse_roots, scale);
    if (!vv.allFinite() || !(vv.diagonal().array() > 0.).all()) return reject(Rejection::covariance_output);
    speed_result = vv;
  }
  pose_result = pp;
  return true;
}
