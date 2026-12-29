#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

namespace b0 {
// One monotonic source per eye. The default ROS callback group serializes pushes.
// Never pair across a missing frame, reuse an image or hold the other eye forever.
template<class Image>
class ExactStereo {
 public:
  std::vector<Image> push(unsigned eye, std::int64_t stamp, Image image) {
    if (stamp <= latest_[eye]) {
      ++dropped;
      return {};
    }
    latest_[eye] = stamp;
    auto& queue = pending_[eye];
    auto& other = pending_[1 - eye];
    while (!other.empty() && other.front().first < stamp) {
      other.pop_front();
      ++dropped;
    }
    if (!other.empty()) {
      if (other.front().first == stamp) {
        std::vector<Image> pair(2);
        pair[eye] = std::move(image);
        pair[1 - eye] = std::move(other.front().second);
        other.pop_front();
        return pair;
      }
      ++dropped;
      return {};
    }
    if (queue.size() == 15) {
      queue.pop_front();
      ++dropped;
    }
    queue.emplace_back(stamp, std::move(image));
    return {};
  }
  std::uint64_t dropped = 0;

 private:
  std::array<std::deque<std::pair<std::int64_t, Image>>, 2> pending_;
  std::int64_t latest_[2] = {std::numeric_limits<std::int64_t>::min(), std::numeric_limits<std::int64_t>::min()};
};
}  // namespace b0
