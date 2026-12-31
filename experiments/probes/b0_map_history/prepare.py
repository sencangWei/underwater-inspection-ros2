"""Build an isolated override from the installed RTAB release and M11 publisher."""
from pathlib import Path
from hashlib import sha256

def change(s, old, new):
    assert s.count(old)==1,old
    return s.replace(old,new)

s=Path('GlobalMap.cpp').read_text()
assert sha256(s.encode()).hexdigest()=='3b88381c945737e4e2555c21a6b10662b53c3d9a616eacadfbe13081827ade06'
update=s[s.index('bool GlobalMap::update('):s.index('void GlobalMap::addAssembledNode')]
update=change(update, '\tif(fullUpdateNeeded(poses))', '''
    auto *live=b0history::published.load();
    if(live!=this) live=nullptr;
    auto &h=b0history::history;
    if(live && h.ready(*live,poses,cache())) {
        auto &rebuilt=h.staged->tree;
        const_cast<RtabmapColorOcTree*>(live->octree())->swapContent(
            *const_cast<RtabmapColorOcTree*>(rebuilt.octree()));
        addedNodes_=rebuilt.addedNodes();
        rebuilt.getGridMin(minValues_[0],minValues_[1],minValues_[2]);
        rebuilt.getGridMax(maxValues_[0],maxValues_[1],maxValues_[2]);
        h.recovering=h.extending=false;
        std::fprintf(stderr,"B0_HISTORY_RESTORED %d %zu\\n",addedNodes_.rbegin()->first,addedNodes_.size());
        h.staged=std::move(h.prefix);
    }
    bool rebuild=fullUpdateNeeded(poses);
    if(rebuild)''')
update=change(update,'return !orderedPoses.empty();','''if(live) h.observe(*live,poses,rebuild,cache());
    return !orderedPoses.empty();''')
Path('update.cpp').write_text('#include "history.h"\n'+s[:s.index('GlobalMap::GlobalMap(')]+update+'\n}\n')
if Path('m11.cpp').exists():
    from cloud import patch
    m11=Path('m11.cpp').read_bytes()
    assert sha256(m11).hexdigest()=='79789e5cad929d7eb8fc58b8a41878018bd17d1d71f95ff3934ed9ef063d930c'
    code=patch(m11.decode())
    code=change(code,'    static SnapshotSchedule cloudSchedule, treeSchedule;',
        '    b0history::attach(octomap_);\n    static SnapshotSchedule cloudSchedule, treeSchedule;')
    code=change(code,'    std::fprintf(stderr, "B0_MAP_PUBLISH ',r"""    const auto &history=b0history::history;
    if(history.owner && (history.recovering || sentBinary))
        std::fprintf(stderr,"B0_HISTORY_STATE %lld %zu %zu %d\n",static_cast<long long>(now),
            history.target.size(),history.owner->addedNodes().size(),history.recovering);
    std::fprintf(stderr, "B0_MAP_PUBLISH """)
    code=change(code,'if(octoMapPubFull_->get_subscription_count() && treeSchedule.due',
                'if(!b0history::history.recovering && octoMapPubFull_->get_subscription_count() && treeSchedule.due')
    Path('publish.cpp').write_text('#include "history.h"\n'+code)
