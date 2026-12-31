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

    // Repeat a revision on the update that would otherwise consume the ready tree.
    map.clear();
    for(int id=8;id<=180;++id) {
        cv::Mat pt(1,1,CV_32FC4,cv::Scalar(.06f*(id%31),.18f,.12f,0));
        grids.add(id,cv::Mat(),pt,cv::Mat(),.06f);
    }
    auto settle=[&] {
        if(h.work.valid()) h.work.wait();
        h.collect();
    };
    for(int id=1;id<=160;++id) {
        std::map<int,Transform> seen{{id,init}};
        if(id>1) seen[id-1]=init;
        map.update(seen);
        settle();
    }
    assert(h.staged && h.staged->tree.addedNodes().size()==32);
    map.update({{160,corrected},{161,init}});
    for(int k=0;k<16 && (!h.staged || h.staged->tree.addedNodes().size()!=161);++k) {
        map.update({{160,corrected},{161,init}});
        settle();
    }
    assert(h.recovering && h.staged->tree.addedNodes().size()==161);
    b0history::Poses next{{161,corrected},{162,init}};
    assert(!h.ready(map,next,grids.localGrids()));
    map.update(next);
    assert(h.recovering && h.target.size()==162);
    assert(h.prefix && h.prefix->tree.addedNodes().size()==32);
    // Corrected tail can be replayed a second time from the independent prefix.
    for(int k=0;k<2;++k) { map.update(next);settle(); }
    assert(h.staged && h.staged->tree.addedNodes().size()==162);
    assert(h.prefix->tree.addedNodes().size()==32);
    map.update({{162,init},{163,init}});
    assert(!h.recovering && map.addedNodes().size()==163);
    assert(map.addedNodes().at(161).getDistanceSquared(corrected)==0.0f);
    // Earlier correction supersedes the entire saved prefix, even during a job.
    map.update({{163,corrected},{164,init}});
    for(int k=0;k<2;++k) map.update({{163,corrected},{164,init}});
    map.update({{12,corrected},{164,init},{165,init}});
    settle();
    assert(h.recovering && !h.prefix && !h.staged);
    for(int k=0;k<2;++k) { map.update({{164,init},{165,init}});settle(); }
    map.update({{165,init},{166,init}});
    assert(!h.recovering && map.addedNodes().size()==166);
    assert(map.addedNodes().at(12).getDistanceSquared(corrected)==0.0f);
    std::puts("PASS recheck, reuse, older correction and superseded work");
}
