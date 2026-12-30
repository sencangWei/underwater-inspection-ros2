#include "entry.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <Eigen/Cholesky>
#include <iostream>

namespace entry {
// Rectified, fixed B0 720p stereo pair, from svin2-application.yaml.
static constexpr double fx = 834.0642386183716, baseline = .120;
static const V offset(.30,-.06,0.);
static const M Rsc = (M() << 0,0,1, 1,0,0, 0,1,0).finished();
using Pixel = cv::Point2f;
using Points = std::vector<Pixel>;

static V ray(Pixel p) {
  return V((p.x-640)/fx,(p.y-360)/fx,1);
}

static std::vector<uchar> track(const cv::Mat& from, const cv::Mat& to,
                                const Points& a, Points& b) {
  Points reverse;
  std::vector<uchar> ok, back;
  std::vector<float> err;
  const cv::TermCriteria term(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,24,.015);
  cv::calcOpticalFlowPyrLK(from,to,a,b,ok,err,{21,21},3,term,
                           b.empty()?0:cv::OPTFLOW_USE_INITIAL_FLOW);
  cv::calcOpticalFlowPyrLK(to,from,b,reverse,back,err,{21,21},3,term);
  for (size_t i=0; i<a.size(); ++i)
    ok[i] = ok[i] && back[i] && cv::norm(a[i]-reverse[i])<1.0 &&
            b[i].x>5 && b[i].x<1275 && b[i].y>5 && b[i].y<715;
  return ok;
}

static bool anchor(Window& w, const Frame& f, const cv::Mat& l, const cv::Mat& r) {
  Points p;
  cv::goodFeaturesToTrack(l,p,480,.005,11.);
  if (p.size()<15) return false;
  Points right=p;
  for (auto& q : right) q.x-=24;
  auto ok=track(l,r,p,right);
  w.landmarks.clear();
  w.pixels.clear();
  for (size_t i=0; i<p.size(); ++i) {
    double d = p[i].x-right[i].x;
    if (!ok[i] || std::abs(p[i].y-right[i].y)>1.0 || d<9 || d>120) continue;
    w.landmarks.push_back(f.R*Rsc*ray(p[i])*(fx*baseline/d));
    w.pixels.push_back(p[i]);
  }
  return w.pixels.size()>=15;
}

// Stereo landmarks stay relative to the first camera. Solve current
// translation given the continuous bias-corrected gyro rotation. Weight
// reprojection errors in pixels, with no pressure input to this solve.
static bool translation(Window& w, Frame& f, const cv::Mat& l) {
  Points current;
  auto ok = track(w.left,l,w.pixels,current);
  const M R = f.R*Rsc;
  V t = R.transpose()*w.frames.back().c;
  for (int it=0; it<7; ++it) {
    M H = M::Zero();
    V b = V::Zero();
    int count=0;
    for (size_t i=0; i<current.size(); ++i) {
      if (!ok[i]) continue;
      const V X = R.transpose()*w.landmarks[i];
      const V u = ray(current[i]);
      Eigen::Matrix<double,2,3> J;
      J << 1,0,-u.x(),0,1,-u.y();
      const double z = X.z()-t.z();
      if (z<=.3) {ok[i]=false; continue;}
      J *= fx/z;
      const double e = (J*(X-t)).norm();
      if (it>=4 && e>2.5) {ok[i]=false; continue;}
      const double weight = 1./std::max(1.,e);
      H += weight*J.transpose()*J;
      b += weight*J.transpose()*(J*X);
      ++count;
    }
    if (count<15) return false;
    const auto ldlt = H.ldlt();
    if (ldlt.info()!=Eigen::Success || ldlt.rcond()<1e-5) return false;
    t = ldlt.solve(b);
    if (!t.allFinite()) return false;
  }
  f.c = R*t;
  size_t keep=0;
  for (size_t i=0; i<current.size(); ++i) if (ok[i]) {
    w.pixels[keep] = current[i];
    w.landmarks[keep++] = w.landmarks[i];
  }
  w.pixels.resize(keep);
  w.landmarks.resize(keep);
  return true;
}

const char* Window::observe(NS t, const cv::Mat& l, const cv::Mat& r,
                            const std::vector<Imu>& imu, const std::vector<Pressure>& p) {
  Frame f;
  f.t=t;
  if (invalid || !integrate(imu,bg,ba,last,f)) {
    invalid = true;
    return "imu_discontinuity";
  }
  last=f;
  if (p.size()<2 || p.back().t>t || t-p.back().t>150000000 ||
      p.back().depth<.30 || p[p.size()-2].depth<.25) {
    frames.clear();
    return "await_submersion";
  }
  if (l.size()!=cv::Size(1280,720) || r.size()!=l.size() ||
      l.type()!=CV_8UC1 || r.type()!=CV_8UC1) {
    frames.clear();
    return "stereo_format";
  }
  f.lever = f.R*offset;
  if (!frames.empty() && (t-frames.back().t>250000000 || frames.size()>=18))
    frames.clear();
  if (frames.empty()) {
    if (!anchor(*this,f,l,r)) return "few_stereo_points";
  } else if (!translation(*this,f,l)) {
    std::cerr << "[B0_ENTRY_TRACK_LOSS] frames=" << frames.size()
              << " previous=" << pixels.size() << '\n';
    frames.clear();
    return "few_tracks";
  }
  left=l.clone();
  frames.push_back(f);
  const char* reason = solve(frames,p,result);
  if (reason && frames.size()>=11)
    std::cerr << "[B0_ENTRY_RETRY] " << reason << " n=" << frames.size()
              << " s1=" << result.s1 << " s2=" << result.s2
              << " rms=" << result.depthRms << " p=" << result.posRms << '\n';
  return reason;
}
}  // namespace entry
