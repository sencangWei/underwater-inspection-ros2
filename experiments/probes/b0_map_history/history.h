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
// The stock octree copy constructor slices children. A ROS message also
// omits the source node, occupancy type and original point used by RTAB.
struct PrefixCopy : RtabmapColorOcTree {
    using Node=RtabmapColorOcTreeNode;
    explicit PrefixCopy(const RtabmapColorOcTree &src):RtabmapColorOcTree(src.getResolution()) {
        if(src.getRoot()) {
            root=new Node;
            tree_size=1;
            copy(src,src.getRoot(),root);
        }
    }
    void copy(const RtabmapColorOcTree &src,const Node *from,Node *to) {
        to->copyData(*from);
        to->setNodeRefId(from->getNodeRefId());
        to->setOccupancyType(from->getOccupancyType());
        to->setPointRef(from->getPointRef());
        for(unsigned i=0;i<8;++i)
            if(src.nodeChildExists(from,i)) copy(src,src.getNodeChild(from,i),createNodeChild(to,i));
    }
};

struct Staging {
    LocalGridCache grids;
    struct Tree : OctoMap {
        explicit Tree(LocalGridCache *g):OctoMap(g,{{"Grid/CellSize","0.06"},
            {"Grid/RangeMax","4.0"},{"Grid/RayTracing","true"},{"GridGlobal/UpdateError","0.05"}}){}
        using OctoMap::assemble;
        // Only the worker assembles onto this tree. It never exports a cloud.
        void seed(const Tree &base) {
            PrefixCopy copy(*base.octree());
            const_cast<RtabmapColorOcTree*>(octree())->swapContent(copy);
            for(const auto &p:base.addedNodes()) addAssembledNode(p.first,p.second);
            base.getGridMin(minValues_[0],minValues_[1],minValues_[2]);
            base.getGridMax(maxValues_[0],maxValues_[1],maxValues_[2]);
        }
    } tree{&grids};
};

struct History {
    const OctoMap *owner=nullptr;
    Poses target;
    // Freeze the warm prefix while a separate tree consumes the corrected tail.
    std::shared_ptr<Staging> staged, prefix;
    std::atomic<unsigned> epoch{0};
    std::future<std::shared_ptr<Staging>> work;
    bool recovering=false, extending=false;
    int stable=0, inFlightLast=0;
    unsigned running=0;

    void reset(const OctoMap *map) {
        ++epoch;
        owner=map;
        recovering=extending=false;
        target.clear();
        prefix.reset();
        staged.reset();
    }
    void invalidate(int first) {
        if(prefix && prefix->tree.addedNodes().rbegin()->first>=first) prefix.reset();
        if((staged && !staged->tree.addedNodes().empty() &&
            staged->tree.addedNodes().rbegin()->first>=first) ||
           (work.valid() && running==epoch && first<=inFlightLast)) {
            ++epoch;
            staged.reset();
        }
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
        if(!extending && recovering && staged && !staged->tree.addedNodes().empty())
            prefix=std::move(staged);
        extending=recovering;
        if(!staged && !prefix) staged=std::make_shared<Staging>();
        const auto &done=(staged?staged:prefix)->tree.addedNodes();
        auto begin=done.empty()?target.begin():target.upper_bound(done.rbegin()->first);
        if(begin==target.end() || (stop!=target.end() && begin->first>=stop->first)) return;
        std::shared_ptr<const Staging> seed;
        if(!staged) {
            seed=prefix;
            staged=std::make_shared<Staging>();
        }
        std::list<std::pair<int,Transform>> batch;
        for(auto it=begin; it!=stop; ++it) {
            auto g=grids.find(it->first);
            if(g==grids.end()) {
                if(seed) staged.reset();
                std::fprintf(stderr,"B0_HISTORY_MISSING %d\n",it->first);
                return;
            }
            staged->grids.add(it->first,g->second);
            batch.push_back(*it);
            if(!recovering && batch.size()==16) break;
        }
        if(!recovering && batch.size()<16) return;
        running=epoch;
        inFlightLast=batch.back().first;
        work=std::async(std::launch::async,[this,version=running,seed,out=std::move(staged),nodes=std::move(batch)]() mutable {
            setpriority(PRIO_PROCESS,0,10);
            if(seed) {
                std::fprintf(stderr,"B0_CACHE_SEED %zu %zu\n",seed->tree.addedNodes().size(),nodes.size());
                out->tree.seed(seed->tree);
            }
            // Drain the frozen tail without waiting for a new sensor callback
            // per batch. A revision cancels outstanding work between batches.
            while(!nodes.empty() && epoch==version) {
                auto stop=nodes.begin();
                std::advance(stop,std::min<size_t>(16,nodes.size()));
                decltype(nodes) part;
                part.splice(part.end(),nodes,nodes.begin(),stop);
                out->tree.assemble(part);
            }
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
        // Check this very observation before consuming the prepared tree.
        return !staged->tree.fullUpdateNeeded(poses);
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
            auto pos=poses.lower_bound(1);
            if(pos==poses.end()) return;
            int first=pos->first;
            invalidate(first);
            std::fprintf(stderr,"B0_HISTORY_REVISE %d %zu %zu %d\n",
                poses.rbegin()->first,target.size(),poses.size(),first);
            recovering=true;
            stable=0;
        } else if(recovering) ++stable;
        for(const auto &p:poses) if(p.first>0 && map.addedNodes().count(p.first)) {
            if(!target.count(p.first)) invalidate(p.first);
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
