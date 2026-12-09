#include "DynamicLiveSeed.hpp"
#include <cassert>

using okvis::stage2_relative::DynamicLiveMailbox;
using okvis::stage2_relative::DynamicReplaySeed;

int main() {
  DynamicLiveMailbox box;
  DynamicReplaySeed parsed;
  const std::string wire = "1000000000 1200000000 1210000000 .2 0 0 0 0 9.81";
  assert(!box.ready(1210000000));
  assert(std::string(box.push(wire, 0, parsed)) == "invalid_clock");
  assert(std::string(box.push(wire, 1000000000, parsed)) == "ahead_of_clock");
  assert(std::string(box.push(wire, 2100000000, parsed)) == "stale");
  assert(std::string(box.push(wire + " junk", 1220000000, parsed)) == "malformed");
  assert(std::string(box.push("100 90 120 .2 0 0 0 0 9.81", 1220000000, parsed)) == "malformed");
  assert(std::string(box.push("100 110 120 .2 0 0 0 0 0", 1220000000, parsed)) == "malformed");
  assert(std::string(box.push(wire, 1220000000, parsed)) == "queued");
  assert(!box.ready(1219999999));
  assert(box.ready(1220000000)->seed.referenceNs == 1000000000);
  assert(box.ready(2000000000) && !box.ready(2000000001));
  assert(std::string(box.push(wire, 1230000000, parsed)) == "duplicate_or_regressed");
  DynamicLiveMailbox laggedClock;
  assert(std::string(laggedClock.push(wire, 1180000000, parsed)) == "queued");
  assert(!laggedClock.ready(1209999999) && laggedClock.ready(1210000000));
}
