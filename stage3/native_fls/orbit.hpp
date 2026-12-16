#pragma once
#include "factor.hpp"
#include <array>
#include <algorithm>

namespace b0fls {
struct Cylinder {
  Eigen::Vector2d center=Eigen::Vector2d::Zero();
  double radius=0;
};

// One scalar residual per observed vertical profile. The unknown along-surface
// direction has zero first-order information. Cylinder is frozen before use.
class RadialError final : public ::ceres::SizedCostFunction<1,7>,
                          public okvis::ceres::ErrorInterface {
  Cylinder model;
  double distance, sigma;
 public:
  RadialError(Cylinder c,double d,double noise=.012):model(c),distance(d),sigma(noise) {}
  size_t residualDim() const override {return 1;}
  size_t parameterBlocks() const override {return 1;}
  size_t parameterBlockDim(size_t i) const override {return i==0 ? 7 : 0;}
  std::string typeInfo() const override {return "B0RadialError";}
  bool Evaluate(double const* const* p,double* r,double** j) const override {
    return EvaluateWithMinimalJacobians(p,r,j,nullptr);
  }
  bool EvaluateWithMinimalJacobians(double const* const* p,double* r,double** j,double** jm) const override {
    Eigen::Map<const Eigen::Vector3d> t(p[0]);
    Eigen::Map<const Eigen::Quaterniond> q(p[0]+3);
    if(!t.allFinite() || !(q.norm()>1e-9)) return false;
    const Eigen::Vector3d arm=q.normalized()*Eigen::Vector3d(.24+distance,0,.04);
    const Eigen::Vector2d v=(t+arm).head<2>()-model.center;
    double length=v.norm();
    if(!std::isfinite(length) || length<1e-6) return false;
    r[0]=(length-model.radius)/sigma;
    endpointJacobian(0,t,q,arm,Eigen::Vector3d(v.x(),v.y(),0)/(length*sigma),j,jm);
    return std::isfinite(r[0]);
  }
};

class Orbit {
  static constexpr int sectors=36;
  struct Point {
    Eigen::Vector2d xy,forward;
    bool seen=false;
  };
  std::array<Point,sectors> points;
  int count=0, support=0;
  uint64_t last=0, emitted=0;
  double previous=0;
  // Consecutive differences reject a steady offset as a noise estimate.
  // Adaptive weights are frozen before inserting the factor.
  double variance=.006*.006, incidence=0;

  Cylinder model;

  // Equal heading weighting avoids fitting the many stationary approach pings.
  // Fit centered coordinates and require broad spatial as well as yaw coverage.
  bool fit() {
    Eigen::Vector2d mean=Eigen::Vector2d::Zero();
    for (const auto& p:points) if(p.seen) mean+=p.xy;
    mean/=count;
    Eigen::Matrix2d cov=Eigen::Matrix2d::Zero();
    Eigen::Vector2d rhs=Eigen::Vector2d::Zero();
    for (const auto& p:points) if(p.seen) {
      Eigen::Vector2d d=p.xy-mean;
      cov+=d*d.transpose();
      rhs+=d.squaredNorm()*d;
    }
    if(cov.trace()<1.e-6 || cov.determinant()<.10*cov.trace()*cov.trace()) return false;
    const Eigen::Vector2d c=mean+.5*cov.inverse()*rhs;
    if(!c.allFinite()) return false;
    std::array<double,sectors> radii{};
    int n=0;
    for (const auto& p:points) if(p.seen) radii[n++]=(p.xy-c).norm();
    std::sort(radii.begin(),radii.begin()+n);
    const double radius=radii[n/2];
    if(!(radius>.2 && radius<2.)) return false;
    int good=0;
    for (const auto& p:points) if(p.seen) {
      const Eigen::Vector2d toward=c-p.xy;
      if(std::abs(toward.norm()-radius)<.025 &&
         toward.dot(p.forward)>.80*toward.norm()) ++good;
    }
    if(good*10<9*n) return false;
    model={c,radius};
    return true;
  }

 public:
  const Cylinder& cylinder() const {return model;}
  int coverage() const {return count;}
  double noise() const {
    // Trial model for this simulated fan. Include a shared-model floor,
    // estimated per-profile variance, and oblique incidence uncertainty.
    const double oblique=.032*(1.-incidence*incidence);
    return std::min(.024,std::sqrt(.004*.004+variance+oblique*oblique));
  }
  bool observe(uint64_t t,double distance,const double* pose) {
    Eigen::Map<const Eigen::Vector3d> translation(pose);
    Eigen::Map<const Eigen::Quaterniond> q(pose+3);
    if(!(distance>.3 && distance<6) || !translation.allFinite() || !(q.norm()>1e-9)) return false;
    const auto R=q.normalized().toRotationMatrix();
    if(R(2,2)>-.999) {support=0; return false;}
    const Eigen::Vector2d beam=R.col(0).head<2>().normalized();
    const Eigen::Vector2d xy=(translation+R*Eigen::Vector3d(.24+distance,0,.04)).head<2>();
    if(model.radius==0) {
      constexpr double pi=3.141592653589793;
      int bin=int((std::atan2(beam.y(),beam.x())+pi)*sectors/(2*pi))%sectors;
      if(!points[bin].seen) ++count;
      points[bin]={xy,beam,true};
      if(count>=28) fit();
      return false; // training pings cannot also contribute residuals
    }
    const Eigen::Vector2d toward=model.center-xy;
    const double residual=toward.norm()-model.radius;
    if(std::abs(residual)>.055 || toward.dot(beam)<.80*toward.norm()) {
      support=0;
      return false;
    }
    if(t<=last || t-last>600000000ULL || std::abs(residual-previous)>.018) support=0;
    if(support==0) variance=.006*.006;
    else {
      const double change=residual-previous;
      variance=.85*variance+.15*.5*change*change;
    }
    incidence=std::clamp(toward.dot(beam)/toward.norm(),0.,1.);
    previous=residual;
    last=t;
    if(++support<3 || t-emitted<400000000ULL) return false;
    emitted=t;
    return true;
  }
};
}
