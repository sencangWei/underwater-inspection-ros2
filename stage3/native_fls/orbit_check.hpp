#pragma once
#include "orbit.hpp"
#include <cassert>

inline void checkOrbit() {
  using namespace b0fls;
  Orbit orbit,straight;
  double a[7]={0,0,0,1,0,0,0};
  const Eigen::Vector2d c(1.2,-.53);
  uint64_t tick=1000000000;
  int accepted=0;
  for(int i=0;i<180;++i) {
    double theta=i*.05;
    Eigen::Vector2d normal(std::cos(theta),std::sin(theta));
    Eigen::Map<Eigen::Vector2d> position(a);
    position=c-1.8*normal;
    a[3]=std::cos(.5*theta);
    a[4]=std::sin(.5*theta);
    bool added=orbit.observe(tick,.76,a);
    if(i<86) assert(!added);
    accepted+=added;
    double line[7]={0,.01*i,0,1,0,0,0};
    assert(!straight.observe(tick,.76,line));
    tick+=100000000;
  }
  assert(accepted>10 && straight.cylinder().radius==0);
  assert((orbit.cylinder().center-c).norm()<1e-9);
  assert(std::abs(orbit.cylinder().radius-.8)<1e-9);
  const double stable=orbit.noise();
  assert(stable>=.004 && stable<.0041);
  Orbit noisy=orbit;
  noisy.observe(tick,.775,a);
  assert(noisy.noise()>stable);
  Orbit slanted=orbit;
  double oblique[]={c.x()-1.8,c.y()+.4,0,1,0,0,0};
  slanted.observe(tick,1.8-.24-std::sqrt(.8*.8-.4*.4),oblique);
  assert(slanted.noise()>.008 && slanted.noise()<=.024);
  assert(!orbit.observe(tick,1.15,a));
  assert(!orbit.observe(tick+100000000,.76,a)); // regain support first
  RadialError cost(orbit.cylinder(),.76,stable);
  const double* p[]={a};
  double j[7],m[6],res;
  double *jac[]={j}, *minimal[]={m};
  assert(cost.EvaluateWithMinimalJacobians(p,&res,jac,minimal));
  assert(std::abs(res)<1e-9 && m[2]==0.);
  Eigen::Vector2d v=Eigen::Map<Eigen::Vector2d>(a)-c;
  assert(std::abs(m[0]*v.y()-m[1]*v.x())<1e-8);
  a[0]+=.1; // off-normal return must have correct yaw derivative too
  assert(cost.EvaluateWithMinimalJacobians(p,&res,jac,minimal));
  Eigen::Matrix<double,7,6,Eigen::RowMajor> plus;
  okvis::ceres::PoseManifold::plusJacobian(a,plus.data());
  for(int i=0;i<6;++i) {
    double d[6]={},x[7],rp,rm;
    const double* trial[]={x};
    d[i]=1e-6;
    okvis::ceres::PoseManifold::plus(a,d,x);
    assert(cost.Evaluate(trial,&rp,nullptr));
    d[i]=-1e-6;
    okvis::ceres::PoseManifold::plus(a,d,x);
    assert(cost.Evaluate(trial,&rm,nullptr));
    assert(std::abs((rp-rm)/2e-6-m[i])<1e-5);
    assert(std::abs(Eigen::Map<Eigen::VectorXd>(j,7).dot(plus.col(i))-m[i])<1.e-8);
  }
}
