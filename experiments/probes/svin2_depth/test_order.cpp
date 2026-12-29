#include <okvis/DenseMatcher.hpp>
#include <algorithm>
#include <array>
#include <iostream>
#include <mutex>
#include <vector>

// Replay both arrival orders from frame 80565528000, including a fallback.
int main() {
  using Matcher = okvis::DenseMatcher;
  Matcher matcher(4);
  for (const int cost : {28, 27, 29}) {
    for (const int first : {83, 105}) {
      std::vector<Matcher::pairing_list_t> best(106, Matcher::pairing_list_t(4));
      best[83][0] = Matcher::Pairing(139, 28);
      best[105][0] = Matcher::Pairing(139, cost);
      best[83][1] = Matcher::Pairing(140, 40);
      best[105][1] = Matcher::Pairing(141, 42);
      Matcher::pairing_list_t winners(142);
      std::array<std::mutex, 142> locks;
      for (int a : {first, 188-first})
        matcher.assignbest(a, winners, best, locks.data(), 0);
      const int winner = (cost < 28 ? 105 : 83);
      const int fallback = (winner == 83 ? 141 : 140);
      std::cout << "cost105=" << cost << " first=" << first << " result=" << winners[139].indexA << '\n';
      if (winners[139].indexA != winner || winners[fallback].indexA != 188-winner ||
          winners[281-fallback].indexA != -1) return 1;
    }
  }
}
