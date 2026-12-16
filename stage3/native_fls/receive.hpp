#pragma once
#include "queue.hpp"
#include "rays.hpp"
#include <algorithm>
#include <cmath>
#include <vector>
namespace b0fls {
// Same central profile and percentile checks as dwb_shadow.face_track.
inline double measure(const uint8_t* data) {
  std::vector<double> x;
  for(int j=0;j<128;++j) {
    int best=0;
    for(int i=1;i<256;++i)
      if(data[i*128+j]>data[best*128+j]) best=i;
    if(data[best*128+j]<18) continue;
    double r=.3+(255.5-best)*5.7/256;
    if(r*rays[j][0]>.3 && std::abs(r*rays[j][1])<.5 && std::abs(r*rays[j][2])<.6)
      x.push_back(r*rays[j][0]);
  }
  if(x.size()<15) return 0;
  std::sort(x.begin(),x.end());
  auto q=[&](double f){
    double a=(x.size()-1)*f;
    size_t i=a;
    return x[i]+(a-i)*(x[i+1]-x[i]);
  };
  return q(.9)-q(.1)>.06 ? 0 : q(.5);
}
inline void receive(sensor_msgs::msg::Image::ConstSharedPtr m) {
  if(m->encoding!="8UC1" || m->height!=256 || m->width!=128 ||
     m->step!=128 || m->data.size()!=32768 || m->header.stamp.sec<0) return;
  push({uint64_t(m->header.stamp.sec)*1000000000ULL+m->header.stamp.nanosec,measure(m->data.data())});
}
}
