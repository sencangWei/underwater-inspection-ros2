#include "supported_start.hpp"
#include <okvis/StationaryStartup.hpp>
#include <okvis/Measurements.hpp>
#include <iostream>
#include <stdexcept>

static void check(bool ok) {
  if (!ok) throw std::runtime_error("supported startup regression");
}

int main() {
  constexpr double g = 9.81;
  const Eigen::Vector3d b(.0008, -.00042, .0017);
  const Eigen::Vector3d bg(.00018, -.00012, .000021);
  const Eigen::Quaterniond q(Eigen::AngleAxisd(-.8,Eigen::Vector3d::UnitZ()) *
                            Eigen::AngleAxisd(.32,Eigen::Vector3d::UnitY()) *
                            Eigen::AngleAxisd(-.21,Eigen::Vector3d::UnitX()));
  const Eigen::Vector3d acc=q.conjugate()*Eigen::Vector3d(0.,0.,g)+b;
  okvis::ImuMeasurementDeque samples;
  for (int i=0;i<211;++i) {
    okvis::ImuMeasurement m;
    m.timeStamp = okvis::Time(1+i/200, (i%200)*5000000);
    m.measurement.accelerometers=acc;
    m.measurement.gyroscopes=bg;
    samples.push_back(m);
  }
  samples.back().measurement.gyroscopes.setConstant(100);
  using namespace okvis::startup;
  auto test=[&](Mode mode) {
    return selectStationaryPrefix(mode,1000000000,2000000000,200.,g,samples);
  };
  check(test(Mode::unconfirmed)!=nullptr && test(Mode::legacyReplay)!=nullptr);
  check(test(Mode::supported)==nullptr && samples.size()==201);
  samples[23].measurement.gyroscopes[0]=.04;
  check(test(Mode::supported)!=nullptr);
  samples[23].measurement.gyroscopes=bg;
  check(test(Mode::supported)==nullptr);
  okvis::ImuParameters imu{};
  imu.g=g;
  imu.rate=200;
  imu.sigma_bg=.0002;
  imu.sigma_g_c=3.84e-5;
  imu.sigma_a_c=4.e-5;
  const b0::SupportedStart stat(samples,imu);
  const double prior=imu.sigma_bg*imu.sigma_bg, white=imu.sigma_g_c*imu.sigma_g_c*200/201;
  check(std::abs(stat.gyroVariance-1./(1./prior+1./white))<1e-20);
  check((stat.bias-bg*prior/(prior+white)).norm()<1e-14);
  check((stat.acceleration-acc).norm()<1e-12);
  check(stat.accelSigma>0 && std::abs(stat.accelSigma-4e-5*std::sqrt(200./201))<1e-15);
  // Waiting for rendering and the VIO itself measure disjoint stationary
  // intervals. Only the gyro statistics cross the gap. Do not propagate
  // through it or reweight the later gravity measurement.
  auto newer = samples;
  for (size_t i=0; i<newer.size(); ++i)
    newer[i].timeStamp = okvis::Time(3+i/200,(i%200)*5000000);
  auto packet = [](int count, int bad) {
    std::ostringstream out;
    out << "2000000000 " << count;
    for (int i=0; i<count; ++i) {
      const uint64_t delay = (i==4 && bad==1) ? 5000000 :
                             (i==4 && bad==2) ? 15000000 : 0;
      out << " " << (1000000000ULL+i*5000000ULL-delay)
          << " 0.0001 -0.0002 " << ((i==4 && bad==3) ? .06 : .0003)
          << " 0 0 " << ((i==4 && bad==4) ? -9. : -9.81);
    }
    return out.str();
  };
  const auto text = packet(201,0);
  const b0::SupportedStart paired(newer,imu,text.c_str());
  check(paired.warmSamples==201 && paired.accelSigma==stat.accelSigma);
  check(paired.acceleration==stat.acceleration);
  check(std::abs(paired.gyroVariance-1./(1./prior+2./white))<1e-20);
  const Eigen::Vector3d target = (bg+Eigen::Vector3d(.0001,-.0002,.0003))*prior/(2*prior+white);
  check((paired.bias-target).norm()<1e-14);
  auto rejected = [&](const std::string& input) {
    const b0::SupportedStart unchanged(newer,imu,input.c_str());
    check(unchanged.warmSamples==0 && unchanged.gyroVariance==stat.gyroVariance);
    check(unchanged.bias==stat.bias);
  };
  rejected(packet(200,0));
  rejected(packet(202,0));
  for (int bad=1; bad<=4; ++bad) rejected(packet(201,bad));
  rejected(text.substr(0,text.size()-10));
  rejected(text+" 1");
  rejected("2000000000 602");
  check(b0::SupportedStart(samples,imu,text.c_str()).warmSamples==0);
  Eigen::Vector3d unused=Eigen::Vector3d::Zero();
  check(b0::SupportedStart::warmup(text.c_str(),5000000001ULL,imu,unused)==0);
  std::cout << "Disjoint gyro prefix, clock bounds, motion veto and fallback passed\n";
  b0::StaticAcceleration factor(stat,g);
  double pose[]={4.,-8.,90.,q.x(),q.y(),q.z(),q.w()};
  double state[]={.3,-.2,.1,0.,0.,0.,b.x(),b.y(),b.z()};
  double const* p[]={pose,state};
  double r[3], pm[18], sm[27], pf[21], sf[27];
  double* j[]={pf,sf};
  double* jm[]={pm,sm};
  check(factor.EvaluateWithMinimalJacobians(p,r,j,jm));
  check(Eigen::Map<Eigen::Vector3d>(r).norm()<1e-6);
  for (int i=0;i<15;i++) {
    double dr[3],dp[7],ds[9],delta[6]={};
    std::copy(state,state+9,ds);
    constexpr double step=1e-6;
    if (i<6) delta[i]=step; else ds[i-6]+=step;
    okvis::ceres::PoseManifold::plus(pose,delta,dp);
    double const* perturbed[]={dp,ds};
    check(factor.Evaluate(perturbed,dr,nullptr));
    if (i<6) delta[i]=-step; else ds[i-6]-=2*step;
    okvis::ceres::PoseManifold::plus(pose,delta,dp);
    double other[3];
    check(factor.Evaluate(perturbed,other,nullptr));
    for (int k=0;k<3;k++) {
      const double exact=i<6 ? pm[k*6+i] : sm[k*9+i-6];
      const double fd=(dr[k]-other[k])/(2*step);
      check(std::abs(fd-exact)<.0003);
      if (i<3 || (i>=5 && i<12)) check(std::abs(exact)<1e-9);
    }
  }
  Eigen::Matrix<double,7,6,Eigen::RowMajor> lift;
  okvis::ceres::PoseManifold::plusJacobian(pose,lift.data());
  using Full=Eigen::Matrix<double,3,7,Eigen::RowMajor>;
  using Minimal=Eigen::Matrix<double,3,6,Eigen::RowMajor>;
  check((Eigen::Map<Full>(pf)*lift-Eigen::Map<Minimal>(pm)).norm()<1e-8);
  check(std::equal(sm,sm+27,sf));
  for (int i=-8;i<=8;i++) {
    const Eigen::Quaterniond shifted(Eigen::AngleAxisd(.63*i,Eigen::Vector3d::UnitZ())*q);
    Eigen::Map<Eigen::Quaterniond>(pose+3)=shifted;
    check(factor.Evaluate(p,r,nullptr));
    check(Eigen::Map<Eigen::Vector3d>(r).norm()<1e-6);
  }
  std::cout<<"Stationary support, prefix, gyro/accel, 15 derivatives, yaw invariance passed\n";
}
