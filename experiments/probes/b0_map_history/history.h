#pragma once
#include <rtabmap/core/global_map/OctoMap.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <future>
#include <memory>
#include <sys/resource.h>

namespace b0history {
using namespace rtabmap;
using Poses = std::map<int,Transform>;

// This probe is scoped to the single B0 MapsManager and its pinned parameters.
// The worker never reads the live cache. LocalGrid copies retain the immutable
// cv::Mat buffers, and the worker owns its map, index and cache.
struct Staging {
    LocalGridCache grids;
    struct Tree : OctoMap {
        explicit Tree(LocalGridCache *g):OctoMap(g,{{"Grid/CellSize","0.06"},
            {"Grid/RangeMax","4.0"},{"Grid/RayTracing","true"},{"GridGlobal/UpdateError","0.05"}}){}
        using OctoMap::assemble;
    } tree{&grids};
};

struct History {
    const OctoMap *owner=nullptr;
    Poses target;
    std::unique_ptr<Staging> staged;
    std::future<std::unique_ptr<Staging>> work;
    bool recovering=false;
    int stable=0, inFlightLast=0;
    unsigned epoch=0, running=0;

    void reset(const OctoMap *map) {
        ++epoch;
        owner=map;
        recovering=false;
        target.clear();
        staged.reset();
    }
    void collect() {
        if(work.valid() && work.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
            auto ready=work.get();
            if(running==epoch) staged=std::move(ready);
        }
    }
    // Keep a prefix two active windows behind. Only replay the revised tail.
    // An older correction invalidates the prefix, so restart off the callback.
    void advance(const std::map<int,LocalGrid> &grids) {
        if(work.valid() || target.empty()) return;
        auto stop=target.end();
        if(!recovering) {
            if(target.size()<136) return;
            std::advance(stop,-120);
        } else if(stable<2) return; // coalesce consecutive optimizer revisions
        if(!staged) staged=std::make_unique<Staging>();
        const auto &done=staged->tree.addedNodes();
        auto begin=done.empty()?target.begin():target.upper_bound(done.rbegin()->first);
        if(begin==target.end() || (stop!=target.end() && begin->first>=stop->first)) return;
        std::list<std::pair<int,Transform>> batch;
        for(auto it=begin; it!=stop; ++it) {
            auto g=grids.find(it->first);
            if(g==grids.end()) {
                std::fprintf(stderr,"B0_HISTORY_MISSING %d\n",it->first);
                return;
            }
            staged->grids.add(it->first,g->second);
            batch.push_back(*it);
            if(batch.size()==16) break;
        }
        if(!recovering && batch.size()<16) return;
        running=epoch;
        inFlightLast=batch.back().first;
        work=std::async(std::launch::async,[out=std::move(staged),nodes=std::move(batch)]() mutable {
            setpriority(PRIO_PROCESS,0,10);
            out->tree.assemble(nodes);
            return std::move(out);
        });
    }
    // Called before the normal live update. A disjoint graph starts a new map.
    bool ready(OctoMap &map, const Poses &poses, const std::map<int,LocalGrid> &grids) {
        collect();
        if(owner!=&map || map.addedNodes().empty()) reset(&map);
        bool overlap=false, fresh=false;
        for(const auto &p:poses) if(p.first>0) {
            if(map.addedNodes().count(p.first) || (recovering && target.count(p.first))) overlap=true;
            auto g=grids.find(p.first);
            if(!target.count(p.first) && g!=grids.end() && g->second.is3D()) fresh=true;
        }
        if(!overlap && !target.empty()) reset(&map);
        // A worker completion alone is not a fresh sensor observation.
        if(!fresh || !recovering || !staged || target.empty() ||
           staged->tree.addedNodes().size()!=target.size()) return false;
        return true;
    }
    void observe(OctoMap &map, const Poses &poses, bool corrected,
                 const std::map<int,LocalGrid> &grids) {
        if(recovering && !corrected) {
            // Revisited nodes can fall outside the temporary live window.
            for(const auto &p:poses) {
                auto prior=target.find(p.first);
                if(prior!=target.end() && prior->second.getDistanceSquared(p.second)>
                   map.getUpdateError()*map.getUpdateError()) corrected=true;
            }
        }
        if(corrected && !target.empty()) {
            // Never install a prefix with an older version of a revised node.
            int first=poses.lower_bound(1)->first;
            if((staged && !staged->tree.addedNodes().empty() &&
                staged->tree.addedNodes().rbegin()->first>=first) ||
                (work.valid() && running==epoch && first<=inFlightLast)) {
                ++epoch;
                staged.reset();
            }
            std::fprintf(stderr,"B0_HISTORY_REVISE %d %zu %zu %d\n",
                poses.rbegin()->first,target.size(),poses.size(),first);
            recovering=true;
            stable=0;
        } else if(recovering) ++stable;
        for(const auto &p:poses) if(p.first>0 && map.addedNodes().count(p.first)) {
            if(!target.count(p.first) && ((work.valid() && p.first<=inFlightLast) ||
               (staged && !staged->tree.addedNodes().empty() && p.first<=staged->tree.addedNodes().rbegin()->first))) {
                ++epoch;
                staged.reset();
            }
            if(corrected) target[p.first]=p.second;
            else target.insert(p);
        }
        advance(grids);
    }
};
inline History history;
inline std::atomic<OctoMap*> published{nullptr};

// RTAB also constructs temporary OctoMaps for local grid generation.
// Bind once the actual MapsManager publishes, including its first update.
inline void attach(OctoMap *map) {
    if(published.load()==map) return;
    history.reset(map);
    if(map) history.target=map->addedNodes();
    published.store(map);
}
}
