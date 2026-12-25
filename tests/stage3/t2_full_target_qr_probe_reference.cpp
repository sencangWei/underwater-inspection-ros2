// Standalone reference for the isolated full-state covariance candidate.
#include "stage2_square_root_covariance.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using Mat = Eigen::MatrixXd;
using RowMat = Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;

class LinearCost final : public ::ceres::CostFunction {
 public:
  explicit LinearCost(const Mat& j) : j_(j) {
    set_num_residuals(j.rows());
    *mutable_parameter_block_sizes() = {6,9};
  }

  bool Evaluate(double const* const* blocks, double* residuals, double** jacobians) const override {
    Eigen::Map<Eigen::VectorXd>(residuals,j_.rows()) =
        j_.leftCols(6)*Eigen::Map<const Eigen::VectorXd>(blocks[0],6)
        + j_.rightCols(9)*Eigen::Map<const Eigen::VectorXd>(blocks[1],9);
    if (jacobians && jacobians[0])
      Eigen::Map<RowMat>(jacobians[0],j_.rows(),6) = j_.leftCols(6);
    if (jacobians && jacobians[1])
      Eigen::Map<RowMat>(jacobians[1],j_.rows(),9) = j_.rightCols(9);
    return true;
  }

 private:
  Mat j_;
};

void require(bool present, const char* message) {
  if (!present) throw std::runtime_error(message);
}

Mat covarianceReference(const Mat& j) {
  Eigen::JacobiSVD<Mat> svd(j,Eigen::ComputeFullV);
  Eigen::VectorXd inv = svd.singularValues().array().unaryExpr([](double s) {
    return s > 1e-10 ? 1./s : 0.;
  });
  return svd.matrixV()*inv.array().square().matrix().asDiagonal()*svd.matrixV().transpose();
}

void compare(const Mat& j, bool should_admit, bool horizontal) {
  ::ceres::Problem problem;
  double pose[6]{}, speed[9]{};
  // Multiple independent residual blocks sharing the same input state also
  // exercise Ceres' parallel Jacobian evaluation in the opt-in build.
  constexpr Eigen::Index block_size = 5;
  for (Eigen::Index start=0;start<j.rows();start+=block_size) {
    problem.AddResidualBlock(new LinearCost(j.middleRows(start,std::min(block_size,j.rows()-start))),
                             nullptr,pose,speed);
  }
  RowMat pc(6,6), vc(9,9);
  const Eigen::Vector3d heading(.17,-.22,1.);
  const bool admitted = horizontal
      ? stage2HorizontalMarginalsSquareRoot(problem,pose,speed,pc.data(),vc.data(),heading)
      : stage2ObservableMarginalsSquareRoot(problem,pose,speed,pc.data(),vc.data(),
            Stage2VelocityCovarianceMode::velocity_and_gyro_bias);
  require(admitted==should_admit,"unexpected native observability decision");
  if (!should_admit) return;
  const Mat cov = covarianceReference(j);
  double pose_error, speed_error;
  if (!horizontal) {
    pose_error = (pc-cov.topLeftCorner<6,6>()).norm();
    speed_error = (vc.topLeftCorner<6,6>()-cov.block<6,6>(6,6)).norm();
    require(vc.block(0,6,9,3).array().isNaN().all() && vc.block(6,0,3,9).array().isNaN().all(),
            "unselected bias ABI slots must be NaN");
  } else {
    Mat p_select = Mat::Zero(3,15), v_select = Mat::Zero(3,15);
    p_select(0,0)=p_select(1,1)=v_select(0,6)=v_select(1,7)=v_select(2,11)=1.;
    p_select.block<1,3>(2,3)=heading.transpose();
    Eigen::Matrix3d p_active, v_active;
    constexpr std::array<int,3> axes{0,1,5};
    for (int i=0;i<3;++i) for (int k=0;k<3;++k) {
      p_active(i,k)=pc(axes[i],axes[k]);
      v_active(i,k)=vc(axes[i],axes[k]);
    }
    require(std::isnan(pc(2,2)) && std::isnan(vc(2,2)),"horizontal unsupported axes must be NaN");
    pose_error = (p_active-p_select*cov*p_select.transpose()).norm();
    speed_error = (v_active-v_select*cov*v_select.transpose()).norm();
  }
  require(pose_error<1.e-10 && speed_error<1.e-10,"selected covariance differs from direct SVD reference");
  std::cout << "selected pose/speed error " << pose_error << ' ' << speed_error << '\n';
}

int main(int argc, char** argv) {
  const bool horizontal = argc==2 && std::string(argv[1])=="horizontal";
  Mat j(50,15);
  for (int i=0;i<j.rows();++i) for (int k=0;k<j.cols();++k)
    j(i,k) = .1 * std::cos((2*i+1)*(k+1)*.071) + (i==k ? 1.+k*.19 : 0.);
  compare(j,true,horizontal);
  j.rightCols(3).setZero();
  compare(j,true,horizontal);       // Null modes irrelevant to the selected axes.
  j.col(1) = 2.*j.col(0);          // Mixed pose null, each diagonal individually nonzero.
  compare(j,false,horizontal);
  if (!horizontal) {
    for (int i=0;i<j.rows();++i) j(i,1) = .1 * std::cos((2*i+1)*2*.071) + (i==1 ? 1.19 : 0.);
    j.col(10) = -1.5*j.col(7);      // Velocity/gyro-bias share a null direction.
    compare(j,false,false);
  }
  std::cout << "native covariance/reference and null-mode checks passed\n";
}
