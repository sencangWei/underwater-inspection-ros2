"""Retain off-window cloud layers during a same-graph M11 pose correction."""


def patch(text: str) -> str:
    """Patch only the two cloud rebuilds in M11's generated publish.cpp."""
    def replace_once(source, old, new):
        if source.count(old) != 1:
            raise ValueError(f"Unexpected M11 cloud rebuild: {old!r}")
        return source.replace(old, new)

    anchor = "\t\tif(graphGroundOptimized || graphGroundChanged)\n"
    helper = r"""        // The live window is rebuilt below, at its corrected poses. Recreate
        // the rest from the positive-ID grids that survive clear(true).
        const auto restoreCloudHistory = [&](bool corrected, bool ground,
                auto & assembled, auto & cloud, int & count)
        {
            if(!corrected || cloudSubtractFiltering_)
            {
                assembled.clear();
                return;
            }
            int missing = 0;
            for(auto it = assembled.begin(); it != assembled.end(); )
            {
                if(it->first <= 0 || poses.count(it->first))
                {
                    it = assembled.erase(it);
                    continue;
                }
                const auto grid = localMaps_.find(it->first);
                if(grid == localMaps_.end())
                {
                    ++missing;
                    it = assembled.erase(it);
                    continue;
                }
                const auto & cells = ground ? grid->second.groundCells : grid->second.obstacleCells;
                if(cells.cols)
                {
                    const auto points = util3d::laserScanToPointCloudRGB(
                        LaserScan::backwardCompatibility(cells), it->second,
                        ground ? 0 : 255, ground ? 255 : 0, 0);
                    *cloud += *points;
                    ++count;
                }
                ++it;
            }
            std::fprintf(stderr, "B0_CLOUD_HISTORY %lld %s poses=%zu clouds=%d missing=%d\n",
                static_cast<long long>(now), ground ? "ground" : "obstacles",
                assembled.size(), count, missing);
        };
"""
    text = replace_once(text, anchor, helper + anchor)
    for layer, ground, cloud, count in (
        ("Ground", "true", "assembledGround_", "countGrounds"),
        ("Obstacle", "false", "assembledObstacles_", "countObstacles"),
    ):
        reserve = f"\t\t\t{cloud}->reserve(previousSize);\n"
        poses = f"assembled{layer}Poses_"
        text = replace_once(
            text, reserve + f"\t\t\t{poses}.clear();",
            reserve + f"\t\t\trestoreCloudHistory(graph{layer}Optimized, {ground}, {poses}, {cloud}, {count});",
        )
    return text
