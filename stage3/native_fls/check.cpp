#include "orbit_check.hpp"
#include "plane.hpp"
#include "history.hpp"
#include <cassert>
#include <iostream>

int main() {
  checkOrbit();
  using namespace b0fls;
  push({10000000,2.4});
  push({60000000,2.404});
  assert(!take(35000000,50000000).distance);
  push({110000000,2.408});
  assert(std::abs(take(85000000,120000000).distance-2.406)<1e-10);
  assert(!take(85000000,120000000).distance);
  push({160000000,2.5});
  push({210000000,2.55});
  assert(!take(190000000,230000000).distance);
  push({260000000,2.5});
  push({460000000,2.5});
  assert(!take(290000000,490000000).distance);

  auto anchor=[](uint64_t i) {
    return Anchor{i,i*100000000ULL,{{},{},2.5}};
  };
  for (int mode=0;mode<5;++mode) {
    History history;
    for (uint64_t i=1;i<=41;++i) {
      auto current=anchor(i);
      if (mode==3 && i>=30 && i<=36) current.ping.distance=0;
      if (mode==4 && i==20) history.clear();
      auto ref=history.match(current,mode!=2 || i!=16,
          [&](uint64_t id){return (id==1 && mode!=1) || i-id<5;});
      assert(ref.id==((mode==0 && i==41) ? 1u : 0u));
    }
    assert(!history.match(anchor(42),true,[](uint64_t){return true;}).id);
  }
  using Pose=okvis::ceres::PoseManifold;
  double a[]={0,0,0,1,0,0,0}, b[]={.02,.2,.4,1,0,0,0};
  const double* p[]={a,b};
  FrontDelta cost(Eigen::Vector3d::UnitX(),2.5,2.48);
  double r=0;
  assert(cost.Evaluate(p,&r,nullptr) && std::abs(r)<1e-10);
  Plane plane;
  const Sample* chosen=nullptr;
  for(uint64_t i=1;i<=41;++i) {
    auto sample=anchor(i);
    chosen=plane.observe(sample.ns,sample.ping,a,Eigen::Vector3d::UnitX(),true);
    assert(bool(chosen)==(i==41));
  }
  FrontPlane fixed(Eigen::Vector3d::UnitX(),*chosen,2.48);
  const double* active[]={b};
  double minimal[6];
  double* output[]={minimal};
  assert(fixed.EvaluateWithMinimalJacobians(active,&r,nullptr,output));
  assert(std::abs(r)<1.e-10 && std::abs(minimal[0]*.006-1)<1.e-10);
  assert(!plane.observe(anchor(42).ns,anchor(42).ping,a,Eigen::Vector3d::UnitX(),false));
  assert(!plane.observe(anchor(48).ns,anchor(48).ping,a,Eigen::Vector3d::UnitX(),true));
  b[0]+=.006;
  assert(cost.Evaluate(p,&r,nullptr) && std::abs(r-1.)<1e-10);
  a[3]=.8; a[4]=.6;
  b[3]=.6; b[5]=.8;
  double m[2][6], j[2][7];
  double *jm[]={m[0],m[1]}, *jac[]={j[0],j[1]};
  assert(cost.EvaluateWithMinimalJacobians(p,&r,jac,jm));
  for(int i=0;i<2;++i) {
    Eigen::Matrix<double,7,6,Eigen::RowMajor> plus;
    Pose::plusJacobian(p[i],plus.data());
    for(int k=0;k<6;k++) {
      double d[6]={},x[7],rp,rm;
      const double* trial[]={a,b};
      trial[i]=x;
      d[k]=1e-6;
      Pose::plus(p[i],d,x);
      assert(cost.Evaluate(trial,&rp,nullptr));
      d[k]=-1e-6;
      Pose::plus(p[i],d,x);
      assert(cost.Evaluate(trial,&rm,nullptr));
      assert(std::abs((rp-rm)/2e-6-m[i][k])<1e-5);
      assert(std::abs(Eigen::Map<Eigen::VectorXd>(j[i],7).dot(plus.col(k))-m[i][k])<1e-8);
    }
  }
  std::cout<<"orbit acquisition, rejection, time gates, translation sign and 18 pose derivatives passed\n";
}
