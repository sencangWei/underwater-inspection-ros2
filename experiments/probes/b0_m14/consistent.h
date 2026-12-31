#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <rtabmap/core/Link.h>
#include <rtabmap/core/Signature.h>

// The near point in either view can constrain translation. Repeated word
// IDs have ambiguous correspondences, so count only unique shared words.
inline bool b0Distant(const rtabmap::Signature *a, const rtabmap::Signature *b)
{
    if(!a || !b || a->mapId() != b->mapId()) return false;
    int total = 0, far = 0;
    const auto &u = a->getWords(), &v = b->getWords();
    for(const auto &kv : u) {
        if(kv.first <= 0 || u.count(kv.first) != 1 || v.count(kv.first) != 1) continue;
        const size_t i = kv.second, j = v.find(kv.first)->second;
        if(i >= a->getWords3().size() || j >= b->getWords3().size()) continue;
        const double x = cv::norm(a->getWords3()[i]), y = cv::norm(b->getWords3()[j]);
        if(!std::isfinite(x) || !std::isfinite(y) || x <= 0 || y <= 0) continue;
        ++total;
        if(x > 4. && y > 4.) ++far;
    }
    return total >= 12 && 10*far >= 9*total;
}

// Run only on the private, completed M10 graph. Never modify stored links.
template<typename Supported>
inline void b0WeightLoops(std::multimap<int,rtabmap::Link> &links, Supported distant)
{
    using namespace rtabmap;
    std::map<int,std::pair<int,Transform>> next;
    for(const auto &entry : links) {
        const auto &e = entry.second;
        if(e.type() != Link::kNeighbor || !e.isValid()) continue;
        const auto f = e.from() < e.to() ? e : e.inverse();
        next.emplace(f.from(), std::make_pair(f.to(), f.transform()));
    }
    for(auto &entry : links) {
        auto &e = entry.second;
        if(e.type() != Link::kGlobalClosure || !e.isValid()) continue;
        const auto f = e.from() < e.to() ? e : e.inverse();
        Transform chain = Transform::getIdentity();
        double length = 0;
        int id = f.from();
        while(id < f.to()) {
            const auto it = next.find(id);
            if(it == next.end() || it->second.first <= id) break;
            chain *= it->second.second;
            length += it->second.second.getNorm();
            id = it->second.first;
        }
        if(id != f.to()) continue;
        const Transform delta = chain.inverse() * f.transform();
        const double angle = std::acos(std::clamp(
            .5 * (delta.r11()+delta.r22()+delta.r33()-1.), -1., 1.));
        // Trial drift allowances grow with distance. Bound influence only
        // when translation AND rotation disagree. Leave the edge connected.
        const double ratio = std::min(delta.getNorm() / (.05 + .005*length),
                                      angle / ((.5 + .05*length)*std::acos(-1.)/180.));
        if(ratio > 1. && distant(f.from(), f.to())) {
            const cv::Mat scaled = e.infMatrix() * (1. / (ratio*ratio));
            e.setInfMatrix(scaled);
        }
    }
}
