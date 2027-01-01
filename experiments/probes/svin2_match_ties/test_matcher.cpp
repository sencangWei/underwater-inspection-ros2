// Exercise the linked OKVIS arbitration with fixed, ordered candidate lists.
#include <okvis/DenseMatcher.hpp>
#include <algorithm>
#include <cassert>
#include <numeric>

using Matcher = okvis::DenseMatcher;
using List = Matcher::pairing_list_t;

static void check(Matcher& matcher, std::vector<List> choices, const std::vector<int>& want) {
  std::vector<int> order(choices.size());
  std::iota(order.begin(), order.end(), 0);
  for (auto& row : choices) row.resize(4);
  do {
    std::vector<std::mutex> locks(want.size());
    List pairs(want.size());
    for (int a : order) matcher.assignbest(a, pairs, choices, locks.data(), 0);
    for (size_t b = 0; b < want.size(); ++b) assert(pairs[b].indexA == want[b]);
  } while (std::next_permutation(order.begin(), order.end()));
}

int main() {
  Matcher matcher(4);
  // D06 frame 2, left. Reindex target features 4 and 5 as 0 and 1.
  check(matcher, {{{1, 17}, {0, 17}}, {{1, 17}, {0, 17}}}, {1, 0});
  // Frames 3 and 9. Two sources compete for one target with the same score.
  check(matcher, {{{0, 18}}, {{0, 18}}}, {0});
  check(matcher, {{{0, 59}}, {{0, 59}}}, {0});
  // A better distance still beats an earlier index. The displaced source
  // retries its second candidate and competes there on equal distance.
  check(matcher, {{{0, 22}, {1, 25}}, {{1, 25}, {2, 29}}, {{0, 21}}, {}}, {2, 0, 1, -1});
}
