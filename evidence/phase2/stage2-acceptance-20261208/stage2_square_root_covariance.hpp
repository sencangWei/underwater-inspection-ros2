#pragma once

#include "stage2_marginal_covariance.hpp"

#include <array>
#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <Eigen/SparseQR>

namespace stage2_square_root_detail {

struct FeatureRow {
  Eigen::Vector3d nuisance;
  std::vector<stage2_covariance_detail::Entry> state;
};

inline bool backwardRankEnabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("STAGE2_SQRT_BACKWARD_RANK");
    const bool on = value && value[0]=='1' && value[1]=='\0';
    if (on) {
      std::fprintf(stderr,"STAGE2_COVARIANCE_SQRT_RANK_MODE direct_backward_singular_error=1\n");
    }
    return on;
  }();
  return enabled;
}

inline double backwardRankTolerance(int rows, int columns, double maximum_singular) {
  return 64.*std::max(rows,columns)*std::numeric_limits<double>::epsilon()*maximum_singular;
}

inline bool targetQrEnabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("STAGE2_SQRT_TARGET_QR");
    const bool on = value && value[0]=='1' && value[1]=='\0';
    if (on) std::fprintf(stderr,"STAGE2_COVARIANCE_SQRT_TARGET_QR enabled=1\n");
    return on;
  }();
  return enabled;
}

// A is already feature-projected and equilibrated. For A P = Q [R11 R12;
// 0 0], C = requested physical functional, and D = C P, solve
// R11^T U = D1^T. A solution exists only when R12^T U = D2^T. This also
// produces the minimum-norm observation-space solve Q*[U;0], so its Gram
// matrix is exactly C (A^T A)^+ C^T on the estimable subspace.
inline bool targetQrCovariance(const Eigen::SparseMatrix<double>& a,
                               const Eigen::Ref<const Eigen::MatrixXd>& c,
                               bool backward_rank, Eigen::MatrixXd& covariance) {
  using namespace stage2_covariance_detail;
  const int m=a.rows(), n=a.cols();
  if (m<=0 || n<=0 || c.cols()!=n || c.rows()!=6 || !c.allFinite()) {
    return reject(Rejection::covariance_output,m,n,c.rows());
  }
  // Frobenius bounds ||A||_2 from above. Use it as a conservative absolute
  // rank cutoff rather than using only |R_ii| on a normalized matrix without
  // a scale. This may reject a borderline weak axis the SVD route accepts.
  const double info_scale=a.norm();
  if (!(info_scale>0.) || !std::isfinite(info_scale)) {
    return reject(Rejection::state_eigensolver,m,n,info_scale);
  }
  const double eps=std::numeric_limits<double>::epsilon();
  const double tau=backward_rank ? backwardRankTolerance(m,n,info_scale) :
      std::sqrt(64.*n*eps)*info_scale;
  Eigen::SparseQR<Eigen::SparseMatrix<double>,Eigen::COLAMDOrdering<int>> qr;
  qr.setPivotThreshold(tau);
  qr.compute(a);
  const int rank=qr.rank(), nullity=n-rank;
  if (qr.info()!=Eigen::Success || rank<=0 || rank>n) {
    return reject(Rejection::state_eigensolver,qr.info(),m,n);
  }
  const Eigen::MatrixXd d=c*qr.colsPermutation();
  const Eigen::MatrixXd r11=qr.matrixR().topLeftCorner(rank,rank);
  if (!r11.allFinite() || !(r11.diagonal().array().abs()>tau).all()) {
    return reject(Rejection::state_eigensolver,m,n,rank);
  }
  const Eigen::MatrixXd d1t=d.leftCols(rank).transpose();
  const Eigen::MatrixXd u=r11.transpose().triangularView<Eigen::Lower>().solve(d1t);
  if (!u.allFinite()) return reject(Rejection::covariance_output,m,n,rank);
  // Check the physical target rows individually. A very large value of U may
  // describe weak information, but does not excuse a failed triangular solve.
  const Eigen::MatrixXd solve_residual=r11.transpose()*u-d1t;
  const double solve_tolerance=128.*rank*eps;
  for (int i=0;i<d.rows();++i) {
    const double scale=d.row(i).stableNorm();
    if (!(scale>0.) || !std::isfinite(scale) ||
        !(solve_residual.col(i).stableNorm()<=solve_tolerance*scale)) {
      return reject(Rejection::covariance_output,i,scale,rank);
    }
  }
  if (nullity) {
    const Eigen::MatrixXd r12=qr.matrixR().topRightCorner(rank,nullity);
    const Eigen::MatrixXd x=r11.triangularView<Eigen::Upper>().solve(r12);
    const Eigen::MatrixXd compatibility=d.rightCols(nullity).transpose()-r12.transpose()*u;
    if (!x.allFinite() || !compatibility.allFinite()) {
      return reject(Rejection::state_eigensolver,m,n,rank);
    }
    // The null basis [ -X; I ] is not orthonormal. Factor its Gram matrix
    // to test the target's projection onto the unit null subspace, independent
    // of pivot ordering. For physical units divide each target row by its
    // own norm before applying the unchanged square-root projection tolerance.
    Eigen::MatrixXd gram=x.transpose()*x;
    gram.diagonal().array()+=1.;
    if (!gram.allFinite()) return reject(Rejection::state_eigensolver,m,n,rank);
    const Eigen::LLT<Eigen::MatrixXd> null_norm(gram);
    if (null_norm.info()!=Eigen::Success) return reject(Rejection::state_eigensolver,m,n,rank);
    Eigen::MatrixXd projection=null_norm.matrixL().solve(compatibility);
    for (int i=0;i<d.rows();++i) projection.col(i)/=d.row(i).stableNorm();
    const double pose=projection.leftCols(3).stableNorm();
    const double speed=projection.rightCols(3).stableNorm();
    const double tolerance=64.*std::sqrt(eps);
    // Frobenius over the whole subspace is at least any tested single-mode
    // projection, and also catches target components spread between modes.
    if (!(pose<=tolerance) || !(speed<=tolerance)) {
      return reject(Rejection::target_null,pose,speed,rank);
    }
  }
  const Eigen::MatrixXd result=u.transpose()*u;
  if (!result.allFinite() || !(result.diagonal().array()>0.).all()) {
    return reject(Rejection::covariance_output,m,n,rank);
  }
  covariance=result;
  return true;
}

// Every retained row must be nonzero. Eigen SparseQR deliberately rejects
// input with structurally empty rows; dropping zero rows does not change JᵀJ.
inline void appendRow(const std::vector<stage2_covariance_detail::Entry>& row,
                      const Eigen::VectorXd& scale, std::vector<Eigen::Triplet<double>>& entries,
                      int& next_row) {
  if (row.empty()) return;
  for (const auto item : row) entries.emplace_back(next_row, item.index, item.jacobian/scale[item.index]);
  ++next_row;
}

}  // namespace stage2_square_root_detail

// Same covariance and observability semantics as stage2ObservableMarginals,
// but never forms JᵀJ or subtracts two Hessians. Orthogonally project the rows
// for each independent landmark, factor the sparse retained Jacobian, and
// recover target tangent-axis covariance from the singular vectors of R.
// Default uses the original information-rank thresholds in square-root units.
// The isolated direct-backward-error A/B opts into numerical rank of J rather
// than JᵀJ, without altering the fixed target-null projection gate or supplying
// any extra weak-direction damping. Finite covariance can still be too large
// for use as control feedback, and this function adds no uncertainty policy.
inline bool stage2ObservableMarginalsSquareRoot(
    ::ceres::Problem& problem, const double* pose, const double* speed, double* p, double* v,
    Stage2VelocityCovarianceMode mode=Stage2VelocityCovarianceMode::full_speed_and_bias,
    const Eigen::Vector3d* horizontal_heading_gradient=nullptr) {
  using namespace stage2_covariance_detail;
  using namespace stage2_square_root_detail;
  if (!pose || !speed || pose == speed || !p || !v || !problem.HasParameterBlock(pose) ||
      !problem.HasParameterBlock(speed) || problem.IsParameterBlockConstant(pose) ||
      problem.IsParameterBlockConstant(speed) || tangentSize(problem, pose) != 6 ||
      tangentSize(problem, speed) != 9 || (horizontal_heading_gradient &&
      (!horizontal_heading_gradient->allFinite() || std::abs((*horizontal_heading_gradient)[2]-1.)>1.e-12))) {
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

  std::vector<std::vector<Entry>> pure_state;
  std::vector<std::vector<FeatureRow>> feature_rows(nuisance.size());
  Eigen::VectorXd pre_schur_diagonal = Eigen::VectorXd::Zero(size);
  for (int row = 0; row < jacobian.num_rows; ++row) {
    std::vector<Entry> state;
    Eigen::Vector3d feature = Eigen::Vector3d::Zero();
    int landmark = -1;
    for (int k = jacobian.rows[row]; k < jacobian.rows[row + 1]; ++k) {
      const double x = jacobian.values[k];
      const int col = jacobian.cols[k];
      if (!std::isfinite(x) || col < 0 || col >= jacobian.num_cols) return reject(Rejection::jacobian_value, row, col, x);
      if (x == 0.) continue;
      if (col < size) {
        state.push_back({col,x});
        pre_schur_diagonal[col] += x*x;
      } else {
        const int feature_column = col-size;
        if (landmark >= 0 && feature_column/3 != landmark) {
          return reject(Rejection::coupled_nuisance, row, landmark, feature_column/3);
        }
        landmark = feature_column/3;
        feature[feature_column % 3] = x;
      }
    }
    if (landmark >= 0) feature_rows[landmark].push_back({feature,std::move(state)});
    else if (!state.empty()) pure_state.push_back(std::move(state));
  }
  if (!pre_schur_diagonal.allFinite()) return reject(Rejection::state_information, size, nuisance.size(), 3);
  const Eigen::VectorXd original_scale = pre_schur_diagonal.cwiseSqrt();
  const Eigen::VectorXd scale = (original_scale.array() > 0.).select(original_scale, 1.);

  std::vector<Eigen::Triplet<double>> entries;
  entries.reserve(jacobian.values.size());
  int row_count = 0;
  for (const auto& row : pure_state) appendRow(row,scale,entries,row_count);
  const double feature_relative_zero = std::sqrt(64 * std::numeric_limits<double>::epsilon());
  const bool backward_rank = backwardRankEnabled();
  std::vector<int> active_column(size, -1), active;
  std::vector<Entry> sparse_row;
  for (const auto& feature : feature_rows) {
    if (feature.empty()) continue;
    active.clear();
    for (const auto& row : feature) {
      for (const auto item : row.state) {
        if (active_column[item.index] != -1) continue;
        active_column[item.index] = static_cast<int>(active.size());
        active.push_back(item.index);
      }
    }
    if (active.empty()) continue;
    const int m = static_cast<int>(feature.size());
    Eigen::MatrixXd feature_jac(m,3);
    Eigen::MatrixXd state_jac = Eigen::MatrixXd::Zero(m,active.size());
    for (int row=0; row<m; ++row) {
      feature_jac.row(row) = feature[row].nuisance.transpose();
      for (const auto item : feature[row].state) state_jac(row,active_column[item.index]) = item.jacobian;
    }
    for (const int col : active) active_column[col] = -1;
    const Eigen::JacobiSVD<Eigen::MatrixXd> decomposition(feature_jac, Eigen::ComputeFullU);
    if (decomposition.info()!=Eigen::Success || !decomposition.singularValues().allFinite()) {
      return reject(Rejection::nuisance_information,m,active.size());
    }
    const double feature_max = decomposition.singularValues()[0];
    const double epsilon = backward_rank ? backwardRankTolerance(m,3,feature_max) : feature_max*feature_relative_zero;
    const int rank = static_cast<int>((decomposition.singularValues().array()>epsilon).count());
    if (rank == m) continue;
    const Eigen::MatrixXd reduced = decomposition.matrixU().rightCols(m-rank).transpose()*state_jac;
    if (!reduced.allFinite()) return reject(Rejection::nuisance_information,m,active.size(),rank);
    for (int row=0; row<reduced.rows(); ++row) {
      sparse_row.clear();
      for (std::size_t j=0; j<active.size(); ++j) {
        if (reduced(row,j)!=0.) sparse_row.push_back({active[j],reduced(row,j)});
      }
      appendRow(sparse_row,scale,entries,row_count);
    }
  }
  if (row_count<=0) return reject(Rejection::state_eigensolver,row_count,size,0);
  Eigen::SparseMatrix<double> reduced_jac(row_count,size);
  reduced_jac.setFromTriplets(entries.begin(),entries.end());
  if (horizontal_heading_gradient && targetQrEnabled()) {
    constexpr std::array<int,3> xy_z{0,1,5};
    Eigen::MatrixXd target=Eigen::MatrixXd::Zero(6,size);
    target(0,pose_offset)=1./scale[pose_offset];
    target(1,pose_offset+1)=1./scale[pose_offset+1];
    target.block<1,3>(2,pose_offset+3)=
        (horizontal_heading_gradient->array()/scale.segment<3>(pose_offset+3).array()).matrix().transpose();
    for (int i=0;i<3;++i) {
      const int col=speed_offset+xy_z[i];
      target(i+3,col)=1./scale[col];
    }
    Eigen::MatrixXd cov;
    if (!targetQrCovariance(reduced_jac,target,backward_rank,cov)) return false;
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);
    Eigen::Map<Eigen::Matrix<double,9,9,Eigen::RowMajor>> speed_result(v);
    pose_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    speed_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) {
      pose_result(xy_z[i],xy_z[j])=cov(i,j);
      speed_result(xy_z[i],xy_z[j])=cov(i+3,j+3);
    }
    return true;
  }
  Eigen::SparseQR<Eigen::SparseMatrix<double>,Eigen::COLAMDOrdering<int>> qr;
  // QR merely compresses rows. Its pivot cutoff is below the decision cutoff
  // so the small R-SVD, not QR, owns observable-state classification.
  if (backward_rank) {
    // Keep QR compression below the final direct rank threshold, even if most
    // information was removed by feature marginalization and ||J|| is tiny.
    double column_norm_max = 0.;
    for (int i=0;i<size;++i) column_norm_max=std::max(column_norm_max,reduced_jac.col(i).norm());
    if (!(column_norm_max>0.) || !std::isfinite(column_norm_max)) return reject(Rejection::state_eigensolver,row_count,size,1);
    qr.setPivotThreshold(backwardRankTolerance(row_count,size,column_norm_max)/8.);
  } else {
    qr.setPivotThreshold(8*(row_count+size)*std::numeric_limits<double>::epsilon());
  }
  qr.compute(reduced_jac);
  if (qr.info()!=Eigen::Success || qr.rank()==0) return reject(Rejection::state_eigensolver,qr.info(),row_count,size);
  Eigen::MatrixXd small = Eigen::MatrixXd::Zero(size,size);
  small.topRows(qr.rank()) = qr.matrixR().topRows(qr.rank());
  const Eigen::JacobiSVD<Eigen::MatrixXd> state_svd(small,Eigen::ComputeFullV);
  if (state_svd.info()!=Eigen::Success || !state_svd.singularValues().allFinite() ||
      !(state_svd.singularValues()[0]>0.)) return reject(Rejection::state_eigensolver,size,qr.rank(),row_count);
  const Eigen::MatrixXd modes = qr.colsPermutation()*state_svd.matrixV();
  const double state_max = state_svd.singularValues()[0];
  const double singular_zero = backward_rank ? backwardRankTolerance(row_count,size,state_max) :
      std::sqrt(64*size*std::numeric_limits<double>::epsilon())*state_max;
  const double projection_tolerance = 64*std::sqrt(std::numeric_limits<double>::epsilon());
  const bool horizontal = horizontal_heading_gradient!=nullptr;
  const int speed_axes = horizontal ? 3 : (mode==Stage2VelocityCovarianceMode::velocity_and_gyro_bias ? 6 : 9);
  constexpr std::array<int,3> xy_z{0,1,5};
  Eigen::RowVector3d scaled_heading = Eigen::RowVector3d::Zero();
  if (horizontal) {
    scaled_heading = (horizontal_heading_gradient->array()/scale.segment<3>(pose_offset+3).array()).matrix().transpose();
    if (!scaled_heading.allFinite() || !(scaled_heading.norm()>0.)) return reject(Rejection::covariance_output);
  }
  Eigen::VectorXd inverse = Eigen::VectorXd::Zero(size);
  for (int i=0; i<size; ++i) {
    const double singular = state_svd.singularValues()[i];
    if (singular > singular_zero) {
      inverse[i] = 1./singular;
      continue;
    }
    const auto direction = modes.col(i);
    const double pose_projection = horizontal ? Eigen::Vector3d(
        direction[pose_offset],direction[pose_offset+1],
        scaled_heading.normalized().dot(direction.segment<3>(pose_offset+3))).norm()
        : direction.segment<6>(pose_offset).norm();
    const double speed_projection = horizontal ? Eigen::Vector3d(
        direction[speed_offset],direction[speed_offset+1],direction[speed_offset+5]).norm()
        : direction.segment(speed_offset,speed_axes).norm();
    if (pose_projection > projection_tolerance || speed_projection > projection_tolerance) {
      bool logged = false;
      reject(Rejection::target_null,pose_projection,speed_projection,singular*singular,&logged);
      if (logged) logNullAxes(direction,scale,pose_offset,speed_offset,speed_axes);
      return false;
    }
  }

  if (horizontal) {
    // Rows of the selected physical quantities in normalized tangent
    // coordinates: X, Y, exact first-order azimuth; vx, vy, body gyro Z bias.
    Eigen::Matrix<double,3,Eigen::Dynamic> pose_w(3,size),speed_w(3,size);
    pose_w.row(0) = modes.row(pose_offset)/scale[pose_offset];
    pose_w.row(1) = modes.row(pose_offset+1)/scale[pose_offset+1];
    pose_w.row(2) = scaled_heading*modes.middleRows<3>(pose_offset+3);
    for (int i=0;i<3;++i) {
      const int col=speed_offset+xy_z[i];
      speed_w.row(i) = modes.row(col)/scale[col];
    }
    pose_w.array().rowwise() *= inverse.transpose().array();
    speed_w.array().rowwise() *= inverse.transpose().array();
    const Eigen::Matrix3d pp = pose_w*pose_w.transpose(), vv = speed_w*speed_w.transpose();
    if (!pp.allFinite() || !vv.allFinite() || !(pp.diagonal().array()>0.).all() ||
        !(vv.diagonal().array()>0.).all()) return reject(Rejection::covariance_output);
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);
    Eigen::Map<Eigen::Matrix<double,9,9,Eigen::RowMajor>> speed_result(v);
    pose_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    speed_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    for (int i=0;i<3;++i) for (int j=0;j<3;++j) {
      pose_result(xy_z[i],xy_z[j]) = pp(i,j);
      speed_result(xy_z[i],xy_z[j]) = vv(i,j);
    }
    return true;
  }

  const auto pp = select<6>(pose_offset,modes,inverse,scale);
  if (!pp.allFinite() || !(pp.diagonal().array()>0.).all()) return reject(Rejection::covariance_output);
  Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);
  Eigen::Map<Eigen::Matrix<double,9,9,Eigen::RowMajor>> speed_result(v);
  if (speed_axes == 6) {
    const auto vv = select<6>(speed_offset,modes,inverse,scale);
    if (!vv.allFinite() || !(vv.diagonal().array()>0.).all()) return reject(Rejection::covariance_output);
    speed_result.setConstant(std::numeric_limits<double>::quiet_NaN());
    speed_result.topLeftCorner<6,6>() = vv;
  } else {
    const auto vv = select<9>(speed_offset,modes,inverse,scale);
    if (!vv.allFinite() || !(vv.diagonal().array()>0.).all()) return reject(Rejection::covariance_output);
    speed_result = vv;
  }
  pose_result = pp;
  return true;
}

// heading_gradient is d atan2(F_y,F_x) / d theta_W for the native left
// rotational perturbation and F=R_WS e_x. Its exact value is
// [-F_z*F_x/h², -F_z*F_y/h², 1] with h²=F_x²+F_y²>0. The caller must reject
// poorly conditioned vertical headings before passing the gradient. Values
// outside the [0,1,5] principal blocks in p/v are unclaimed and become NaN.
inline bool stage2HorizontalMarginalsSquareRoot(
    ::ceres::Problem& problem, const double* pose, const double* speed, double* p, double* v,
    const Eigen::Vector3d& heading_gradient) {
  return stage2ObservableMarginalsSquareRoot(problem,pose,speed,p,v,
      Stage2VelocityCovarianceMode::velocity_and_gyro_bias,&heading_gradient);
}
