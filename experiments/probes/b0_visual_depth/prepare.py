"""Build the process and local optimization overloads used in the isolated RTAB-Map 0.23.14 run."""
from hashlib import sha256
from pathlib import Path


source = Path("upstream-Rtabmap.cpp")
expected = "eacc68becada82ddd441e9db0ddc69d0557abe6f9da0ac63efc77f5e278b0d2b"
if sha256(source.read_bytes()).hexdigest() != expected:
    raise ValueError("Expected ROS Humble rtabmap 0.23.14-1 release source")

# Keep headers, namespace, helpers and the process overload and the two local graph methods.
lines = source.read_text().splitlines(keepends=True)
s = ''.join(lines[:92] + lines[1154:1186] + lines[1217:5015] + lines[5418:5588]) + '}\n'


def after(key, addition):
    global s
    if s.count(key) != 1:
        raise ValueError(key)
    s = s.replace(key, key + addition)


after('#include <set>', '\n#include "guard.h"\n#include "continuity.h"\n#include <cstdio>')
after('namespace rtabmap\n{',r"""

static bool pressureConsistent(const Memory *memory, const Signature *now, int previous,
                               const Transform &previousToCurrent, const char *path)
{
    if(previousToCurrent.isNull()) return true; // Existing registration failure path.
    const Signature *past = memory->getSignature(previous);
    if(!past || past->mapId()!=now->mapId() || now->getPose().isNull() || past->getPose().isNull())
    {
        std::fprintf(stderr,"B0_VDEPTH_MISSING %s %d %d\n",path,now->id(),previous);
        return false;
    }
    const Transform &a=now->getPose(), &b=past->getPose();
    const Transform ab=previousToCurrent.inverse();
    const bool ok=b0DepthAccept(a,b,ab);
    std::fprintf(stderr,"B0_VDEPTH %s %d %d %.9f %.9f %d\n",path,now->id(),previous,
                 b0LinkDz(a,ab),double(b.z())-a.z(),int(ok));
    return ok;
}
""")
after('Transform transform = _memory->computeTransform(nearestId, signature->id(), guess, &info);',
      '\n\t\t\t\t\t\t\tif(!pressureConsistent(_memory, signature, nearestId, transform, "near")) transform = Transform();')
after('rejectedLoopClosure = transform.isNull();', """
                if(!pressureConsistent(_memory, signature, _loopClosureHypothesis.first, transform, "global"))
                {
                    info.rejectedMsg = "Visual displacement conflicts with pressure depth";
                    rejectedLoopClosure = true;
                }""")
after('signature = _memory->getLastWorkingSignature(false);', r"""
    static bool firstPressureFrame = true;
    if(firstPressureFrame)
    {
        std::fprintf(stderr,"B0_VDEPTH_READY 0.30\n");
        firstPressureFrame=false;
    }""")
# Capture after any neighbour refinement and before retrieval can evict the frame.
after('int odomCacheProximityLinksCleared = 0;', r"""
    if(_rgbdSlamMode && _memory->isIncremental() && signature->getWeight() >= 0)
    {
        const Link *incoming = nullptr;
        for(const auto &pair : signature->getLinks())
        {
            if(pair.first >= signature->id() || pair.second.type() != Link::kNeighbor) continue;
            const Signature *prev = _memory->getSignature(pair.first);
            if(!prev || prev->mapId() != signature->mapId()) continue;
            auto range = prev->getLinks().equal_range(signature->id());
            for(auto it = range.first; it != range.second; ++it)
                if(it->second.type() == Link::kNeighbor) incoming = &it->second;
            break;
        }
        b0History.record(_memory, signature->mapId(), signature->id(), signature->getStamp(),
                         signature->getPose(), incoming);
    }""")

# Extend only the private solve. Do not publish recovered nodes or synthetic edges.
after('bool hasLandmarks = !edgeConstraints.empty() && edgeConstraints.begin()->first < 0;',r"""
        auto solveLocal = [&](const std::map<int,Transform> &active,
                              const std::multimap<int,Link> &edges) {
            if(!lookInDatabase && constraints && _memory->isIncremental() && !hasLandmarks &&
               active.size() > 1 && fromId == active.begin()->first)
            {
                auto extended = active;
                auto links = edges;
                if(b0History.complete(_memory, extended, links))
                {
                    cv::Mat trialCovariance;
                    double cost = 0;
                    int iterations = 0;
                    UTimer clock;
                    auto trial = _graphOptimizer->optimize(fromId, extended, links, trialCovariance,
                                                          0, &cost, &iterations);
                    bool ok = trial.size() == extended.size() && std::isfinite(cost) && cv::checkRange(trialCovariance);
                    for(const auto &pose : trial)
                        if(!extended.count(pose.first) || pose.second.isNull() ||
                           !cv::checkRange(pose.second.dataMatrix()) || !pose.second.isInvertible()) ok = false;
                    std::fprintf(stderr, "B0_ODOM_CHAIN %d %d %zu %zu %zu %.4f %d\n",
                        fromId,active.rbegin()->first,active.size(),extended.size()-active.size(),
                        links.size()-edges.size(),1000.0*clock.ticks(),int(ok));
                    if(ok)
                    {
                        covariance = trialCovariance;
                        if(error) *error = cost;
                        if(iterationsDone) *iterationsDone = iterations;
                        for(auto it = trial.begin(); it != trial.end(); )
                            if(!active.count(it->first)) it = trial.erase(it);
                            else ++it;
                        return trial;
                    }
                }
            }
            return _graphOptimizer->optimize(fromId, active, edges, covariance, 0, error, iterationsDone);
        };""")
for args in ('posesOut, edgeConstraintsOut', 'poses, edgeConstraints'):
    call = '_graphOptimizer->optimize(fromId, ' + args + ', covariance, 0, error, iterationsDone)'
    if s.count(call) != 1:
        raise ValueError(call)
    s = s.replace(call, 'solveLocal(' + args + ')')
Path("guarded.cpp").write_text(s)
