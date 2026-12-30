#include "entry.hpp"
#include <Eigen/QR>
#include <algorithm>
#include <cmath>

namespace entry {
Window& window() {
  static thread_local Window local;
  return local;
}

static M expMap(const V& w) {
  const double angle = w.norm();
  if (angle < 1e-14) return M::Identity();
  return Eigen::AngleAxisd(angle, w/angle).toRotationMatrix();
}

// Only the part of each IMU interval inside the camera exposure timestamps
// contributes. Interpolate the rates at the clipped midpoint, including
// the partial intervals at the beginning and end.
bool integrate(const std::vector<Imu>& samples, const V& bg, const V& ba,
               const Frame& prev, Frame& f) {
  if (samples.empty() || samples.front().t > prev.t || samples.back().t < f.t ||
      f.t <= prev.t) return false;
  f.R = prev.R;
  NS cursor = prev.t;
  for (size_t k=1; k<samples.size() && cursor<f.t; ++k) {
    const auto& a = samples[k-1];
    const auto& b = samples[k];
    if (b.t <= prev.t) continue;
    if (b.t <= a.t || a.t > cursor || b.t-a.t > 12500000) return false;
    const NS end = std::min(b.t, f.t);
    const double dt = (end-cursor)*1e-9;
    const double u = ((cursor-a.t) + (end-a.t)) * 0.5 / (b.t-a.t);
    const V w = (a.w + u*(b.w-a.w) - bg)*dt;
    const V acc = f.R*expMap(w*0.5)*(a.a + u*(b.a-a.a) - ba);
    f.alpha += f.beta*dt + acc*(0.5*dt*dt);
    f.beta += acc*dt;
    f.R *= expMap(w);
    cursor = end;
  }
  return cursor == f.t && f.R.allFinite() && f.alpha.allFinite() && f.beta.allFinite();
}

// SVIn2 section 5, (26)-(27). Unknown world origin is a fitted intercept.
// The pressure diaphragm and IMU coincide on this rig. Depth is down,
// W is up. Evaluate the visual and lever terms at actual pressure stamps.
static const char* scale(const std::vector<Frame>& f, const std::vector<Pressure>& p,
                         Result& r) {
  std::vector<Eigen::Vector2d> xy;
  size_t j = 1;
  double lo = 1e9, hi = -1e9;
  NS last = 0;
  for (const auto& sample : p) {
    if (sample.t < f.front().t || sample.t > f.back().t) continue;
    if (!std::isfinite(sample.depth) || sample.depth < .20 || sample.t <= last)
      return "bad_pressure";
    last = sample.t;
    while (f[j].t < sample.t) ++j;
    const auto& a = f[j-1];
    const auto& b = f[j];
    const double u = double(sample.t-a.t)/(b.t-a.t);
    const double z = (1-u)*a.c.z() + u*b.c.z();
    const double lever = (1-u)*a.lever.z() + u*b.lever.z();
    xy.emplace_back(z, lever-sample.depth);
    lo = std::min(lo, sample.depth);
    hi = std::max(hi, sample.depth);
  }
  if (xy.size()<7 || hi-lo<.08 || f.back().t-last>120000000) return "pressure_span";
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto& a : xy) mean += a;
  mean /= xy.size();
  double xx = 0., xz = 0.;
  for (const auto& a : xy) {
    xx += std::pow(a.x()-mean.x(),2);
    xz += (a.x()-mean.x())*(a.y()-mean.y());
  }
  if (!(xx>1e-3)) return "visual_z_span";
  r.s1 = xz/xx;
  const double intercept = mean.y()-r.s1*mean.x();
  double err = 0.;
  for (const auto& a : xy) err += std::pow(a.y()-intercept-r.s1*a.x(),2);
  r.depthRms = std::sqrt(err/xy.size());
  if (!(r.s1>.55 && r.s1<1.6 && r.depthRms<.014)) return "pressure_fit";
  r.depth = f.back().lever.z()-intercept-r.s1*f.back().c.z();
  return nullptr;
}

const char* solve(const std::vector<Frame>& f, const std::vector<Pressure>& p, Result& r) {
  r = Result{};
  const int n = int(f.size());
  if (n<11) return "collect_window";
  for (int k=1; k<n; ++k)
    if (f[k].t<=f[k-1].t || f[k].t-f[k-1].t>250000000) return "camera_gap";
  if (const char* reason=scale(f,p,r)) return reason;
  // (28)-(31) in a common world frame. Unknowns: every velocity, g, s2.
  // Direct least squares with no extra prior or relative weighting.
  const int row = 6*(n-1), col = 3*n;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(row,col+4);
  Eigen::VectorXd z = Eigen::VectorXd::Zero(row);
  const M I = M::Identity();
  double excitation = 0.;
  for (int i=0; i<n-1; ++i) {
    const Frame& a=f[i];
    const Frame& b=f[i+1];
    const double dt = (b.t-a.t)*1e-9;
    const int j = 6*i;
    H.block<3,3>(j,3*i) = -dt*I;
    H.block<3,3>(j,col) = .5*dt*dt*I;
    H.block<3,1>(j,col+3) = r.s1*(b.c-a.c);
    z.segment<3>(j) = b.alpha + b.lever - a.lever;
    H.block<3,3>(j+3,3*i) = -I;
    H.block<3,3>(j+3,3*i+3) = I;
    H.block<3,3>(j+3,col) = dt*I;
    z.segment<3>(j+3) = b.beta;
    const double u = double(a.t-f.front().t)/(f.back().t-f.front().t);
    excitation = std::max(excitation, (a.c-(1-u)*f.front().c-u*f.back().c).norm()*r.s1);
  }
  if (excitation < .008) return "weak_motion";
  auto qr = H.colPivHouseholderQr();
  if (qr.rank()!=col+4) return "singular";
  const Eigen::VectorXd x = qr.solve(z);
  r.s2 = x[col+3];
  r.g = x.segment<3>(col);
  const Eigen::VectorXd residual = H*x-z;
  double e2 = 0;
  for (int i=0; i<n-1; ++i) e2 += residual.segment<3>(6*i).squaredNorm();
  r.posRms = std::sqrt(e2/(n-1));
  if (!x.allFinite() || r.s2<.75 || r.s2>1.25 || r.posRms>.015 ||
      std::abs(r.g.norm()-9.81)>.05) return "inertial_fit";
  const auto align = Eigen::Quaterniond::FromTwoVectors(r.g,V::UnitZ());
  r.v = align*x.segment<3>(col-3);
  r.q = (align*Eigen::Quaterniond(f.back().R)).normalized();
  r.stamp = f.back().t;
  return nullptr;
}
}  // namespace entry
