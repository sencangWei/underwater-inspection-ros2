#pragma once
#include <rtabmap/core/Link.h>
#include <iterator>
#include <map>
#include <mutex>
#include <vector>

// Only the raw poses and measured neighbour links, never images or signatures.
// Rejected RTAB frames can leave holes in the ID sequence.
class B0OdomHistory {
    struct Step {
        rtabmap::Transform pose;
        rtabmap::Link incoming;
    };
    mutable std::mutex mutex_;
    std::map<int,Step> steps_;
    const void *owner_ = nullptr;
    int map_ = -1;
    double stamp_ = 0;

public:
    void record(const void *owner, int map, int id, double stamp,
                const rtabmap::Transform &pose, const rtabmap::Link *link)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        using rtabmap::Link;
        if (owner != owner_ || map != map_ || stamp <= stamp_ ||
            (!steps_.empty() && id <= steps_.rbegin()->first))
            steps_.clear();
        owner_ = owner;
        map_ = map;
        stamp_ = stamp;
        if (id <= 0 || pose.isNull()) return;
        const bool valid = link && link->type() == Link::kNeighbor && link->isValid() &&
            link->to() == id && link->from() < id && steps_.count(link->from());
        steps_.emplace(id, Step{pose,valid ? *link : Link()});
        if (steps_.size() > 256) steps_.erase(steps_.begin());
    }

    bool complete(const void *owner, std::map<int,rtabmap::Transform> &poses,
                  std::multimap<int,rtabmap::Link> &edges) const
    {
        std::lock_guard<std::mutex> guard(mutex_);
        if (owner != owner_ || poses.size() < 2 || poses.begin()->first <= 0) return false;
        std::vector<const rtabmap::Link *> extra;
        for (auto left = poses.begin(), right = std::next(left); right != poses.end(); ++left, ++right) {
            int id = right->first;
            if (id == left->first+1) continue;
            // An existing merged neighbour already represents this interval.
            bool linked = false;
            for (int endpoint : {left->first, id}) {
                auto range = edges.equal_range(endpoint);
                for (auto it=range.first; it!=range.second; ++it) {
                    const auto &edge = it->second;
                    if (edge.to() == (endpoint == id ? left->first : id) &&
                        (edge.type() == rtabmap::Link::kNeighbor ||
                         edge.type() == rtabmap::Link::kNeighborMerged)) linked = true;
                }
            }
            if (linked) continue;
            // Follow the actual predecessor, never interpolate through a discarded frame.
            const auto start = extra.size();
            while (id > left->first) {
                auto it = steps_.find(id);
                if (it == steps_.end() || !it->second.incoming.isValid()) return false;
                const auto &edge = it->second.incoming;
                id = edge.from();
                if (id < left->first || !steps_.count(id)) return false;
                if (id != left->first || extra.size() != start) extra.push_back(&edge);
            }
        }
        if (extra.empty()) return false;
        for (const auto *edge : extra) {
            poses.emplace(edge->to(), steps_.at(edge->to()).pose);
            edges.emplace(edge->from(), *edge);
        }
        return true;
    }
};

// One cache per preloaded RTAB process. The ROS executor can change workers between frames.
static B0OdomHistory b0History;
