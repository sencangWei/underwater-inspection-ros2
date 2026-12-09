// Convert the raw full ColorOcTree message data using the native OctoMap library.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include <octomap/ColorOcTree.h>

int main(int argc, char** argv) {
    if (argc != 5) {
        std::cerr << "usage: export_octomap_leaves RESOLUTION PAYLOAD OUTPUT_OT OUTPUT_CSV\n";
        return 2;
    }
    try {
        const double resolution = std::stod(argv[1]);
        if (!std::isfinite(resolution) || resolution <= 0.0)
            throw std::runtime_error("OctoMap resolution must be finite and positive");
        octomap::ColorOcTree tree(resolution);
        std::ifstream payload(argv[2], std::ios::binary);
        payload.exceptions(std::ios::failbit | std::ios::badbit);
        tree.readData(payload);
        if (payload.peek() != std::char_traits<char>::eof() || !tree.size())
            throw std::runtime_error("native octree data is empty or has trailing bytes");
        if (!tree.write(argv[3]))
            throw std::runtime_error("could not write native OctoMap .ot");

        std::ofstream csv(argv[4]);
        csv.exceptions(std::ios::failbit | std::ios::badbit);
        csv << "x_m,y_m,z_m,size_m,occupied\n" << std::setprecision(9);
        std::size_t occupied = 0, free = 0;
        for (auto it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
            const bool is_occupied = tree.isNodeOccupied(*it);
            if (is_occupied)
                ++occupied;
            else
                ++free;
            csv << it.getX() << ',' << it.getY() << ',' << it.getZ() << ','
                << it.getSize() << ',' << is_occupied << '\n';
        }
        csv.flush();
        double lo_x, lo_y, lo_z, hi_x, hi_y, hi_z;
        tree.getMetricMin(lo_x, lo_y, lo_z);
        tree.getMetricMax(hi_x, hi_y, hi_z);
        std::cout << std::setprecision(12)
                  << "{\"total_nodes\":" << tree.size()
                  << ",\"observed_free_leaves\":" << free
                  << ",\"observed_occupied_leaves\":" << occupied
                  << ",\"occupancy_threshold\":" << tree.getOccupancyThres()
                  << ",\"observed_bounds_min_m\":[" << lo_x << ',' << lo_y << ',' << lo_z
                  << "],\"observed_bounds_max_m\":[" << hi_x << ',' << hi_y << ',' << hi_z << "]}\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
