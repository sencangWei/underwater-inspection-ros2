#include "entry.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace entry;
static void require(bool b) {
  if (!b) throw std::runtime_error("entry test failed");
}
int main() {
  // Controlled nonzero velocity, independently known alpha & beta, lever
  // rotation, pressure between frames. s2 is deliberately not one.
  const V g(0,0,9.81), v(.14,-.08,-.45), a(.12,.05,.23);
  const double s1=1.08, s2=.95;
  std::vector<Frame> f;
  std::vector<Pressure> p;
  for (int i=0; i<=12; ++i) {
    const double t=.1*i;
    Frame b;
    b.t = 1000000000ULL+i*100000000ULL;
    b.R = Eigen::AngleAxisd(.16*t,V::UnitY()).toRotationMatrix();
    b.lever = b.R*V(.3,-.06,0);
    b.c = (v*t + .5*t*t*a + b.lever-V(.3,-.06,0))/(s1*s2);
    b.alpha = .005*(a+g);
    b.beta = .1*(a+g);
    if (i) p.push_back({b.t-50000000,.6 + .5*(b.lever.z()+f.back().lever.z()
                                      -s1*(b.c.z()+f.back().c.z()))});
    f.push_back(b);
  }
  Result out;
  require(!solve(f,p,out));
  require(std::abs(out.s1-s1)<1e-8 && std::abs(out.s2-s2)<1e-8);
  require((out.g-g).norm()<1e-8 && (out.v-v-1.2*a).norm()<1e-8);
  require(out.stamp==f.back().t);
  const auto valid = f;
  f[4].t=f[3].t;
  require(solve(f,p,out) && !out.stamp);
  f=valid;
  for (size_t i=0; i<f.size(); ++i) {
    f[i].c=V(0.,0.,-.02*i);
    f[i].lever.setZero();
    if (i) p[i-1].depth=.6+s1*.02*(i-.5);
  }
  require(solve(f,p,out) && !out.stamp);  // exactly constant velocity
  f=valid;
  for (auto& d : p) d.depth=.7;
  require(solve(f,p,out) && !out.stamp);
  Frame b, c;
  b.t=1500000; c.t=8500000;
  std::vector<Imu> imu;
  for (NS t : {0,5000000,10000000}) imu.push_back({t,V::Zero(),g});
  require(integrate(imu,V::Zero(),V::Zero(),b,c));
  require((c.alpha-.5*.007*.007*g).norm()<1e-12 && (c.beta-.007*g).norm()<1e-12);
  imu[1].t=20000000;
  require(!integrate(imu,V::Zero(),V::Zero(),b,c));
  std::cout << "PASS two scales, gravity, drifting velocity, rotating lever, "
            << "pressure interpolation, camera gap, weak motion, flat-depth veto, clipped IMU, IMU gap\n";
}
