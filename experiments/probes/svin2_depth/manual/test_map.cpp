#include <okvis/ceres/Map.hpp>
#include <okvis/ceres/MarginalizationError.hpp>
#include <okvis/ceres/HomogeneousPointParameterBlock.hpp>
#include <okvis/ceres/PoseParameterBlock.hpp>
#include <okvis/ceres/PoseError.hpp>
#include <ceres/ceres.h>
#include <iostream>
#include <stdexcept>
#include <okvis/ceres/SpeedAndBiasParameterBlock.hpp>
#include <okvis/ceres/SpeedAndBiasError.hpp>
#include <cmath>
#include <iomanip>
#include <vector>
#include <array>
#include <thread>

using namespace okvis::ceres;
static void require(bool ok) {
  if (!ok) throw std::runtime_error("map consistency check failed");
}

// A linear three-axis observation of point minus body position, with known Jacobians.
struct Observation final : ::ceres::SizedCostFunction<3,7,4>, ErrorInterface {
  explicit Observation(double shift) : shift(shift) {}
  double shift;
  size_t residualDim() const override { return 3; }
  size_t parameterBlocks() const override { return 2; }
  size_t parameterBlockDim(size_t i) const override { return i ? 4 : 7; }
  std::string typeInfo() const override { return "Observation"; }
  bool Evaluate(double const* const* p,double* r,double** j) const override {
    return EvaluateWithMinimalJacobians(p,r,j,nullptr);
  }
  bool EvaluateWithMinimalJacobians(double const* const* p,double* r,double** j,double** m) const override {
    for (int k=0;k<3;++k) r[k]=p[1][k]-p[0][k]-(k+1)*shift;
    auto fill=[](double* block,int cols,int sign) {
      if (!block) return;
      std::fill_n(block,3*cols,0.);
      for (int k=0;k<3;++k) block[k*(cols+1)]=sign;
    };
    if (j) { fill(j[0],7,-1); fill(j[1],4,1); }
    if (m) { fill(m[0],6,-1); fill(m[1],3,1); }
    return true;
  }
};

using Id = ::ceres::ResidualBlockId;
static auto pose(Map& map, uint64_t i) {
  okvis::kinematics::Transformation T;
  T.setIdentity();
  auto p=std::make_shared<PoseParameterBlock>(T,i,okvis::Time(0.));
  require(map.addParameterBlock(p,Map::Pose6d));
  return p;
}

static void order() {
  Map map;
  auto p=pose(map,10);
  std::vector<Id> ids;
  auto check=[&] {
    auto records=map.residuals(10);
    require(records.size()==ids.size());
    for(size_t i=0;i<ids.size();++i) require(records[i].residualBlockId==ids[ids.size()-1-i]);
  };
  for(int i=0;i<4096;++i) {
    auto id=map.addResidualBlock(std::make_shared<PoseError>(p->estimate(),1.,1.),nullptr,p);
    require(id!=nullptr);
    ids.push_back(id);
    if (i%179==0) check();
  }
  check();
  for (size_t i=0;i<2048;++i) {
    size_t j=(419*i+3)%ids.size();
    auto id=ids[j];
    ids.erase(ids.begin()+j);
    if(i%3) require(map.removeResidualBlock(id));
    else {
      std::vector<std::shared_ptr<ParameterBlock>> params{p};
      map.resetResidualBlock(id,params);
      ids.push_back(id);
    }
    if (i%47==0) check();
  }
  check();
  require(map.removeParameterBlock(10));
  require(map.residuals(10).empty());
}

static void run(int count,int reduce) {
  Map map;
  auto a=pose(map,1), b=pose(map,2), c=pose(map,3);
  MarginalizationError prior(map);
  auto initial=map.addResidualBlock(std::make_shared<PoseError>(a->estimate(),.01,.04),nullptr,a);
  require(prior.addResidualBlock(initial));
  std::vector<uint64_t> points;
  for (int i=0;i<count;++i) {
    auto x=std::make_shared<HomogeneousPointParameterBlock>(Eigen::Vector4d(.12*i,.17*i,1.,1.),4+i);
    require(map.addParameterBlock(x,Map::HomogeneousPoint));
    points.push_back(x->id());
    auto r=map.addResidualBlock(std::make_shared<Observation>(.001*i),nullptr,a,x);
    auto t=map.addResidualBlock(std::make_shared<Observation>(.002*i+.01),nullptr,i<count/2?b:c,x);
    require(prior.addResidualBlock(r));
    require(prior.addResidualBlock(t));
  }
  if (reduce == 2) {
    std::vector<uint64_t> subset;
    for (size_t k=0;k<points.size();k+=2) subset.push_back(points[k]);
    require(prior.marginalizeOut(subset));
  } else if (reduce == 3) {
    points.push_back(a->id());
    require(prior.marginalizeOut(points));
  } else if (reduce == 4) {
    require(prior.marginalizeOut({a->id()}));
  } else if (reduce == 1) {
    require(prior.marginalizeOut(points));
  }
  prior.updateErrorComputation();
  std::vector<std::shared_ptr<ParameterBlock>> params;
  prior.getParameterBlockPtrs(params);
  std::vector<const double*> p;
  std::vector<double*> jac;
  std::vector<std::vector<double>> J;
  for (const auto& v:params) {
    p.push_back(v->parameters());
    J.emplace_back(prior.residualDim()*v->minimalDimension());
    jac.push_back(J.back().data());
  }
  std::vector<double> residuals(prior.residualDim());
  require(prior.EvaluateWithMinimalJacobians(p.data(),residuals.data(),nullptr,jac.data()));
  auto dump=[](const std::vector<double>& v) {
    for(double x:v) {require(std::isfinite(x));std::cout<<std::hexfloat<<x<<" ";}
    std::cout<<"\n";
  };
  dump(residuals);
  for (auto& j:J) dump(j);
}

#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/cameras/EquidistantDistortion.hpp>
#include <okvis/ceres/ReprojectionError.hpp>
static void quality() {
  std::array<Eigen::Matrix3d, 60> serial;
  using Camera=okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion>;
  auto cam=std::dynamic_pointer_cast<const Camera>(Camera::createTestObject());
  require(cam!=nullptr);
  Map map;
  auto body=pose(map,1), ext=pose(map,2);
  for (int i=0;i<60;++i) {
    Eigen::Vector4d point(.25+i*.01,.017*i,(i%7==0)?-.3:1.2+.005*i,1.);
    auto x=std::make_shared<HomogeneousPointParameterBlock>(point,i+3);
    require(map.addParameterBlock(x,Map::HomogeneousPoint));
    for (int j=0;j<2+i%16;++j) {
      auto err=std::make_shared<ReprojectionError<Camera>>(cam,0,Eigen::Vector2d(70+i,j+.2),
                    Eigen::Matrix2d::Identity()*(.2+.17*j));
      require(map.addResidualBlock(err,nullptr,body,x,ext)!=nullptr);
    }
    Eigen::MatrixXd H(3,3);
    map.getLhs(i+3,H);
    serial[i] = H;
    require(H.allFinite());
    for (int k=0;k<9;++k) std::cout<<std::hexfloat<<H.data()[k]<<" ";
    std::cout<<"\n";
  }
  // Multiple landmarks share body, extrinsics and camera calibration.
  // Each worker owns its Hessian and result slot. Compare to the serial pass.
  std::array<Eigen::Matrix3d, 60> concurrent;
  for (int repeat = 0; repeat < 16; ++repeat) {
    {
      std::vector<std::jthread> threads;
      for (int k = 0; k < 4; ++k) {
        threads.emplace_back([&, k] {
          Eigen::MatrixXd H(3, 3);
          for (int i = 15 * k; i < 15 * (k + 1); ++i) {
            map.getLhs(i + 3, H);
            concurrent[i] = H;
          }
        });
      }
    }
    for (size_t i = 0; i < serial.size(); ++i) require(concurrent[i] == serial[i]);
  }
}


// Compare complete published covariance blocks at the exact same linearization
// point in the reference (one Jacobian worker) and the candidate (two workers).
template<class Graph>
static void covariance(int count) {
  ::ceres::HuberLoss loss(.05);
  Graph map;
  auto a=pose(map,1), b=pose(map,2);
  const okvis::SpeedAndBias zero=okvis::SpeedAndBias::Zero();
  auto speed=std::make_shared<SpeedAndBiasParameterBlock>(zero,3,okvis::Time(0.));
  require(map.addParameterBlock(speed));
  for (const auto& p:{a,b}) {
    require(map.addResidualBlock(std::make_shared<PoseError>(p->estimate(),.01,.04),nullptr,p));
  }
  require(map.addResidualBlock(std::make_shared<SpeedAndBiasError>(zero,.003,.0001,.01),nullptr,speed));
  for (int i=0;i<count;++i) {
    auto x=std::make_shared<HomogeneousPointParameterBlock>(Eigen::Vector4d(.01*i,-.02*i,1.,1.),4+i);
    require(map.addParameterBlock(x,Map::HomogeneousPoint));
    for (int k=0;k<2+i%9;++k) {
      require(map.addResidualBlock(std::make_shared<Observation>(.001*i+.002*k),&loss,k%2?b:a,x));
    }
  }
  map.summary.termination_type=::ceres::CONVERGENCE;
  for (int i=0;i<3;++i) {
    double p[36],v[81];
    // On the last evaluation change the live graph as soon as it is
    // released. The result must still match the first two evaluations.
    bool released = false;
    auto onLinearized = [&] {
      require(!released);
      released = true;
      if (i == 2) for (int k=0; k<count; ++k) require(map.removeParameterBlock(4+k));
    };
    const Eigen::Vector3d forward = Eigen::Vector3d::UnitX();
    auto x = a->parameters(), y = speed->parameters();
    if constexpr (requires { map.stage2Marginals(x,y,p,v,forward,onLinearized); }) {
      require(map.stage2Marginals(x,y,p,v,forward,onLinearized));
      require(released);
    } else {
      require(map.stage2Marginals(x,y,p,v,forward));
    }
    for (int j=0;j<36;++j) {
      const double entry=v[j/6*9+j%6];
      require(std::isfinite(p[j]) && std::isfinite(entry));
      std::cout<<std::hexfloat<<p[j]<<" "<<entry<<"\n";
    }
  }
}

int main() {
  setenv("STAGE2_SQUARE_ROOT_COVARIANCE","1",1);
  setenv("STAGE2_SQRT_BACKWARD_RANK","1",1);
  for(int count:{2,24,120,400}) covariance<Map>(count);
  quality();
  order();
  for(int count:{1,3,11,24,65,159,402}) run(count,true);
  for(int count:{1,5,17}) run(count,false);
  for(int kind:{2,3,4}) for(int count:{3,9,16}) run(count,kind);
}
