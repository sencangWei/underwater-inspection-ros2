#pragma once
#include "queue.hpp"
namespace b0fls {
struct Anchor {
  uint64_t id, ns;
  Match ping;
};

// Retain only unconsumed observations whose pose still participates in the
// solver. Keyframes survive marginalization of the five recent IMU frames.
class History {
  std::deque<Anchor> pool;
 public:
  void clear() { pool.clear(); }

  template<class Active>
  Anchor match(Anchor cur, bool facing, const Active& active) {
    if (!facing || (!pool.empty() && cur.ns<=pool.back().ns)) {
      clear();
      return {};
    }
    for (auto it=pool.begin(); it!=pool.end();) {
      if (!active(it->id) || cur.ns-it->ns>8000000000ULL)
        it=pool.erase(it);
      else
        ++it;
    }
    if (!cur.ping.distance) return {};
    if (!pool.empty() && cur.ns-pool.back().ns>500000000ULL)
      clear();
    if (!pool.empty() && cur.ns-pool.front().ns>=4000000000ULL) {
      const auto first=pool.front();
      pool.pop_front();
      return first;
    }
    pool.push_back(cur);
    return {};
  }
};
}
