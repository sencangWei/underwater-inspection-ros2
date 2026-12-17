#include "weak_prior.hpp"
#include <cassert>
#include <limits>

int main() {
  using weak_prior::Support;
  using weak_prior::keep;
  assert(!Support{}.needsCheck(10));
  assert((Support{4,0,false,true}.needsCheck(10)));
  assert((Support{372,6,true,true}.needsCheck(10)));
  assert((Support{372,9,true,true}.needsCheck(10)));
  assert((Support{372,12,false,true}.needsCheck(10)));
  assert((!Support{372,10,true,true}.needsCheck(10)));
  assert(keep(0.,9.));
  assert(keep(8.99,9.));
  assert(!keep(9.,9.));
  assert(!keep(-.1,9.));
  assert(!keep(std::numeric_limits<double>::quiet_NaN(),9.));
  assert(!keep(std::numeric_limits<double>::infinity(),9.));
}
