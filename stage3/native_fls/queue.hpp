#pragma once
#include <cstdint>
#include <deque>
#include <cmath>
#include <mutex>
#include <cstdlib>
#include <string>
namespace b0fls {
inline bool enabled() {
  static const bool on = []{auto s = std::getenv("B0_FLS_FRONT"); return s && std::string(s)=="1";}();
  return on;
}
struct Ping { uint64_t ns; double distance; };
inline std::mutex mutex;
inline std::deque<Ping> queue;
inline void push(Ping p) {
  std::lock_guard<std::mutex> lock(mutex);
  if (!queue.empty() && p.ns<=queue.back().ns) return;
  queue.push_back(p);
  if(queue.size()>64) queue.pop_front();
}
struct Match {
  Ping before, after;
  double distance;
};
// Wait one camera frame for bracketing pings. Only accept pings already
// observed by the current image time. Never extrapolate or reuse a pair.
inline Match take(uint64_t target, uint64_t now) {
  std::lock_guard<std::mutex> lock(mutex);
  Ping left{};
  while(!queue.empty() && queue.front().ns<=target) {
    left=queue.front();
    queue.pop_front();
  }
  if (!left.distance || queue.empty()) return {};
  const Ping right=queue.front();
  if (!right.distance || right.ns>now || right.ns-left.ns>115000000 ||
      std::abs(right.distance-left.distance)>.012) return {};
  queue.pop_front();
  const double f=double(target-left.ns)/(right.ns-left.ns);
  return {left,right,left.distance+f*(right.distance-left.distance)};
}
}
