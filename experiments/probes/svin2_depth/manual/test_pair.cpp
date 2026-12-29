#include "exact_stereo.hpp"
#include <cassert>
#include <random>
#include <set>
#include <algorithm>
#include <iostream>
int main() {
  using Rig = b0::ExactStereo<int>;
  Rig rig;
  assert(rig.push(0,0,20).empty());
  assert(rig.push(0,0,21).empty());
  assert(rig.push(0,1,30).empty());
  assert(rig.push(1,0,22)==std::vector<int>({20,22}));
  assert(rig.push(1,2,32).empty());
  assert(rig.push(1,1,23).empty());
  assert(rig.push(0,2,31)==std::vector<int>({31,32}));
  assert(rig.dropped==3);
  for(int i=3;i<23;++i) assert(rig.push(1,i,i).empty());
  for(int i=3;i<23;++i) {
    auto p=rig.push(0,i,-i);
    if(i<8) assert(p.empty());else assert(p==std::vector<int>({-i,i}));
  }
  assert(rig.dropped==13);
  std::mt19937 g(42);
  for(int k=0;k<200;++k) {
    Rig r;
    std::set<int> seen[2],matched;
    int next[2]={0,0};
    for(int t=0;t<2000;++t) {
      int eye=g()%2;
      if(next[eye]-next[1-eye]>=10)eye=1-eye;
      int i=++next[eye];
      if(g()%20==0)continue;
      seen[eye].insert(i);
      auto p=r.push(eye,i,eye?i:-i);
      if(!p.empty()) {
        assert(p==std::vector<int>({-i,i}));
        assert(matched.insert(i).second);
      }
    }
    std::set<int> expected;
    std::set_intersection(seen[0].begin(),seen[0].end(),seen[1].begin(),seen[1].end(),
                          std::inserter(expected,expected.end()));
    assert(expected==matched);
  }
  std::cout<<"Exact stereo pair and bounded overflow tests passed\n";
}
