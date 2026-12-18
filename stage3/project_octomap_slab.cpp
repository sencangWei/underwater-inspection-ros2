// Project native ColorOcTree occupied leaves intersecting a Z slab.
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <octomap/ColorOcTree.h>

int main(int argc, char** argv) {
    if (argc != 5) {
        std::cerr << "usage: project_octomap_slab RESOLUTION PAYLOAD MIN_Z MAX_Z\n";
        return 2;
    }
    try {
        const double resolution = std::stod(argv[1]);
        const double min_z = std::stod(argv[3]);
        const double max_z = std::stod(argv[4]);
        if (!std::isfinite(resolution) || resolution <= 0.0 || !(min_z < max_z))
            throw std::runtime_error("invalid resolution or z slab");
        octomap::ColorOcTree tree(resolution);
        std::ifstream payload(argv[2], std::ios::binary);
        payload.exceptions(std::ios::failbit | std::ios::badbit);
        tree.readData(payload);
        if (payload.peek() != std::char_traits<char>::eof() || !tree.size())
            throw std::runtime_error("native octree data is empty or has trailing bytes");
        std::size_t count = 0;
        for (auto it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
            if (!tree.isNodeOccupied(*it))
                continue;
            const double z = it.getZ();
            const double half = it.getSize() * 0.5;
            if (z + half < min_z || z - half > max_z)
                continue;
            std::cout << it.getX() << ' ' << it.getY() << ' ' << z << ' ' << it.getSize() << '\n';
            ++count;
        }
        std::cerr << "{\"occupied_leaves\":" << count << "}\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
