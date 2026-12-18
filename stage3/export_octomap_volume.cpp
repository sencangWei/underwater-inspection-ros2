// Export an explicit three-state voxel volume as native OctoMap .ot/.bt and occupied PLY.
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <octomap/AbstractOcTree.h>
#include <octomap/ColorOcTree.h>

namespace {
using Cells = std::unordered_map<octomap::OcTreeKey, bool, octomap::OcTreeKey::KeyHash>;
using Row = std::tuple<double, double, double, bool>;

Cells read_cells(const octomap::ColorOcTree& tree, const std::string& path) {
    std::ifstream rows(path);
    if (!rows)
        throw std::runtime_error("could not open voxel input file");
    Cells cells;
    const double resolution = tree.getResolution();
    std::string line;
    std::size_t row_number = 0;
    while (std::getline(rows, line)) {
        ++row_number;
        std::istringstream row(line);
        double x, y, z;
        int occupied;
        std::string extra;
        if (!(row >> x >> y >> z >> occupied) || (row >> extra) || (occupied != 0 && occupied != 1))
            throw std::runtime_error("input row " + std::to_string(row_number) + ": expected x y z state(0/1)");
        const double inverse = 1.0 / resolution;
        for (double coordinate : {x, y, z}) {
            const double scaled = coordinate * inverse;
            if (!std::isfinite(scaled) ||
                std::abs(scaled) >= std::numeric_limits<int>::max() / 2.0)
                throw std::runtime_error("coordinate is not finite or is outside the key range");
        }
        octomap::OcTreeKey key;
        if (!tree.coordToKeyChecked(x, y, z, key))
            throw std::runtime_error("coordinate is outside the key range");
        const double tolerance = 1e-6 * resolution;
        if (std::abs(x - tree.keyToCoord(key[0])) > tolerance ||
            std::abs(y - tree.keyToCoord(key[1])) > tolerance ||
            std::abs(z - tree.keyToCoord(key[2])) > tolerance)
            throw std::runtime_error("coordinate is not a voxel center");
        if (!cells.emplace(key, occupied == 1).second)
            throw std::runtime_error("duplicate voxel key");
    }
    if (cells.empty())
        throw std::runtime_error("no observed voxels");
    return cells;
}

void write_ply(const std::filesystem::path& path, const std::vector<Row>& occupied) {
    std::ofstream ply(path, std::ios::binary);
    ply.exceptions(std::ios::failbit | std::ios::badbit);
    ply << "ply\nformat ascii 1.0\n"
        << "comment B0 FLS-fused conservative map occupied voxel centers in stage3_map (Z up)\n"
        << "element vertex " << occupied.size() << "\n"
        << "property float x\nproperty float y\nproperty float z\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        << "end_header\n";
    ply << std::setprecision(9);
    for (const auto& [x, y, z, state] : occupied) {
        (void)state;
        ply << x << ' ' << y << ' ' << z << " 210 145 70\n";
    }
    ply.flush();
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 4) {
        std::cerr << "usage: export_octomap_volume RESOLUTION OUTPUT_PREFIX VOXELS_TXT\n";
        return 2;
    }
    try {
        const std::string raw = argv[1];
        std::size_t parsed = 0;
        const double resolution = std::stod(raw, &parsed);
        if (parsed != raw.size() || !std::isfinite(resolution) || resolution <= 0.0)
            throw std::runtime_error("resolution must be finite and positive");
        const std::filesystem::path prefix(argv[2]);
        const auto ot_path = std::filesystem::path(prefix.string() + ".ot");
        const auto bt_path = std::filesystem::path(prefix.string() + ".bt");
        const auto ply_path = std::filesystem::path(prefix.string() + "_occupied.ply");
        for (const auto& p : {ot_path, bt_path, ply_path})
            if (std::filesystem::exists(p))
                throw std::runtime_error("refusing to overwrite existing export: " + p.string());

        octomap::ColorOcTree tree(resolution);
        const Cells cells = read_cells(tree, argv[3]);
        std::size_t occupied = 0;
        std::vector<Row> occupied_rows;
        occupied_rows.reserve(cells.size() / 8 + 1);
        for (const auto& [key, state] : cells) {
            if (!tree.updateNode(key, state, true))
                throw std::runtime_error("could not write native voxel");
            occupied += state;
            if (state)
                occupied_rows.emplace_back(tree.keyToCoord(key[0]), tree.keyToCoord(key[1]),
                                           tree.keyToCoord(key[2]), true);
        }
        tree.updateInnerOccupancy();
        {
            std::ofstream stream(ot_path, std::ios::binary);
            stream.exceptions(std::ios::failbit | std::ios::badbit);
            stream << std::setprecision(std::numeric_limits<double>::max_digits10);
            if (!tree.write(stream))
                throw std::runtime_error("could not write native .ot");
        }
        if (!tree.writeBinary(bt_path.string()))
            throw std::runtime_error("could not write binary .bt");
        std::unique_ptr<octomap::AbstractOcTree> readback(octomap::AbstractOcTree::read(ot_path.string()));
        auto* check = dynamic_cast<octomap::ColorOcTree*>(readback.get());
        if (!check)
            throw std::runtime_error("native .ot readback type mismatch");
        std::size_t leaves = 0, occupied_leaves = 0;
        for (auto it = check->begin_leafs(), end = check->end_leafs(); it != end; ++it) {
            ++leaves;
            if (check->isNodeOccupied(*it)) ++occupied_leaves;
        }
        if (leaves != cells.size() || occupied_leaves != occupied)
            throw std::runtime_error("native .ot readback voxel counts mismatch");
        octomap::ColorOcTree bt_check(resolution);
        if (!bt_check.readBinary(bt_path.string()))
            throw std::runtime_error("could not read back binary .bt");
        std::size_t bt_leaves = 0, bt_free_voxels = 0, bt_occupied_voxels = 0;
        for (auto it = bt_check.begin_leafs(), end = bt_check.end_leafs(); it != end; ++it) {
            ++bt_leaves;
            const long edge = std::lround(it.getSize() / resolution);
            if (edge <= 0) throw std::runtime_error("invalid binary leaf size");
            const std::size_t volume = std::size_t(edge) * std::size_t(edge) * std::size_t(edge);
            if (bt_check.isNodeOccupied(*it)) bt_occupied_voxels += volume;
            else bt_free_voxels += volume;
        }
        if (bt_occupied_voxels != occupied || bt_free_voxels != cells.size() - occupied)
            throw std::runtime_error("binary .bt readback voxel volume mismatch: free " +
                                     std::to_string(bt_free_voxels) + " vs " + std::to_string(cells.size() - occupied) +
                                     ", occupied " + std::to_string(bt_occupied_voxels) + " vs " + std::to_string(occupied));
        write_ply(ply_path, occupied_rows);
        double lo_x, lo_y, lo_z, hi_x, hi_y, hi_z;
        tree.getMetricMin(lo_x, lo_y, lo_z);
        tree.getMetricMax(hi_x, hi_y, hi_z);
        std::cout << std::setprecision(12)
                  << "{\"resolution_m\":" << resolution
                  << ",\"observed_leaves\":" << leaves
                  << ",\"occupied_leaves\":" << occupied_leaves
                  << ",\"free_leaves\":" << (leaves - occupied_leaves)
                  << ",\"tree_nodes\":" << tree.size()
                  << ",\"bt_compressed_leaves\":" << bt_leaves
                  << ",\"bounds_min_m\":[" << lo_x << ',' << lo_y << ',' << lo_z << "]"
                  << ",\"bounds_max_m\":[" << hi_x << ',' << hi_y << ',' << hi_z << "]"
                  << ",\"ot_readback_exact_counts\":true,\"bt_readback_voxel_volume_exact\":true}\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
