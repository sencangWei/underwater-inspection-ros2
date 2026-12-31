#include "history.h"
#include <cassert>
using namespace rtabmap;

int main() {
    LocalGridCache grids;
    for(int id=1;id<=7;++id) {
        cv::Mat pt(1,1,CV_32FC4,cv::Scalar(0.12f*id,0.24f,0.06f,0));
        grids.add(id,cv::Mat(),pt,cv::Mat(),.06f);
    }
    OctoMap map(&grids,{{"Grid/CellSize","0.06"},{"Grid/RangeMax","4.0"},
                         {"Grid/RayTracing","true"},{"GridGlobal/UpdateError","0.05"}});
    auto init=Transform::getIdentity();
    auto &h=b0history::history;
    map.update({{1,init},{2,init}});
    b0history::attach(&map);
    OctoMap unrelated(&grids,{{"Grid/CellSize","0.06"}});
    unrelated.update({{7,init}});
    assert(h.owner==&map && h.target.size()==2);
    map.update({{1,init},{2,Transform(.04f,0,0,0,0,0)}});
    assert(!h.recovering && h.target.size()==2);
    auto corrected=Transform(.07f,0,0,0,0,0);
    map.update({{2,corrected},{3,init}});
    assert(h.recovering && h.target.size()==3 && map.addedNodes().size()==2);
    // The next view overlaps the retained graph, not the temporary window.
    map.update({{1,init},{4,init}});
    assert(h.recovering && h.target.size()==4);
    for(int n=0;n<4 && h.recovering;++n) {
        if(h.work.valid()) h.work.wait();
        map.update({{1,init},{4,init}});
    }
    assert(h.recovering); // no new observation, do not re-stamp the old map
    map.update({{4,init},{5,init}});
    assert(!h.recovering && map.addedNodes().size()==5);
    assert(map.addedNodes().at(2).getDistanceSquared(corrected)==0.0f);
    map.update({{6,init},{7,init}});
    assert(!h.recovering && map.addedNodes().size()==2 && h.target.size()==2);
    assert(!h.target.count(1));
    std::puts("PASS threshold, return through older node, correction, disconnected map");
}
