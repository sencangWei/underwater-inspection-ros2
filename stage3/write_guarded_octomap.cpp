// Encode explicitly admitted stereo voxels as a native full ColorOcTree.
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
#include <unordered_map>

#include <octomap/ColorOcTree.h>

namespace {
using Cells = std::unordered_map<octomap::OcTreeKey, bool, octomap::OcTreeKey::KeyHash>;

Cells read_cells(const octomap::ColorOcTree& tree) {
    Cells cells;
    const double resolution = tree.getResolution();
    std::string line;
    std::size_t row_number = 0;
    while (std::getline(std::cin, line)) {
        ++row_number;
        const auto reject = [row_number](const char* reason) {
            throw std::runtime_error("input row " + std::to_string(row_number) + ": " + reason);
        };
        std::istringstream row(line);
        double x, y, z;
        std::string occupied, extra;
        if (!(row >> x >> y >> z >> occupied) || (row >> extra) ||
            (occupied != "0" && occupied != "1"))
            reject("expected x y z and occupied state 0 or 1");
        // OctoMap's checked coordinate conversion casts the scaled value to
        // an int before checking the key range. Guard that cast first.
        const double inverse = 1.0 / resolution;
        for (double coordinate : {x, y, z}) {
            const double scaled = coordinate * inverse;
            if (!std::isfinite(scaled) ||
                std::abs(scaled) >= std::numeric_limits<int>::max() / 2.0)
                reject("coordinate is not finite or is outside the key range");
        }
        octomap::OcTreeKey key;
        if (!tree.coordToKeyChecked(x, y, z, key))
            reject("coordinate is outside the key range");
        const double tolerance = 1e-6 * resolution;
        if (std::abs(x - tree.keyToCoord(key[0])) > tolerance ||
            std::abs(y - tree.keyToCoord(key[1])) > tolerance ||
            std::abs(z - tree.keyToCoord(key[2])) > tolerance)
            reject("coordinate is not a voxel center");
        if (!cells.emplace(key, occupied == "1").second)
            reject("duplicate voxel key");
    }
    if (!std::cin.eof())
        throw std::runtime_error("could not read voxel input");
    if (cells.empty())
        throw std::runtime_error("no admitted voxels");
    return cells;
}

void verify_tree(const std::filesystem::path& path, double resolution, const Cells& cells) {
    std::unique_ptr<octomap::AbstractOcTree> native(octomap::AbstractOcTree::read(path.string()));
    auto* tree = dynamic_cast<octomap::ColorOcTree*>(native.get());
    if (!tree || tree->getResolution() != resolution)
        throw std::runtime_error("native OctoMap readback type or resolution mismatch");
    std::size_t leaves = 0;
    for (auto it = tree->begin_leafs(), end = tree->end_leafs(); it != end; ++it) {
        const auto expected = cells.find(it.getKey());
        if (it.getDepth() != tree->getTreeDepth() || expected == cells.end() ||
            tree->isNodeOccupied(*it) != expected->second)
            throw std::runtime_error("native OctoMap readback voxel state or key mismatch");
        ++leaves;
    }
    if (leaves != cells.size())
        throw std::runtime_error("native OctoMap readback leaf count mismatch");
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: write_guarded_octomap RESOLUTION OUTPUT_OT < ADMITTED_VOXELS\n";
        return 2;
    }
    try {
        const std::string raw_resolution = argv[1];
        std::size_t parsed = 0;
        const double resolution = std::stod(raw_resolution, &parsed);
        if (parsed != raw_resolution.size() || !std::isfinite(resolution) ||
            resolution <= 0.0 || !std::isfinite(1.0 / resolution))
            throw std::runtime_error("OctoMap resolution must be finite and positive");
        const std::filesystem::path path(argv[2]);
        if (path.extension() != ".ot" || std::filesystem::exists(path))
            throw std::runtime_error("expected a fresh .ot output file");
        octomap::ColorOcTree tree(resolution);
        const auto cells = read_cells(tree);
        std::size_t occupied = 0;
        // Write explicit states only. Never reconstruct ray prefixes from hits.
        // Lazy insertion keeps base-resolution leaves rather than pruning.
        for (const auto& [key, state] : cells) {
            if (!tree.updateNode(key, state, true))
                throw std::runtime_error("could not write native voxel");
            occupied += state;
        }
        tree.updateInnerOccupancy();
        {
            std::ofstream stream(path, std::ios::binary);
            stream.exceptions(std::ios::failbit | std::ios::badbit);
            stream << std::setprecision(std::numeric_limits<double>::max_digits10);
            if (!tree.write(stream))
                throw std::runtime_error("could not write native OctoMap .ot");
            stream.close();
        }
        verify_tree(path, resolution, cells);
        std::cout << "{\"observed_free_leaves\":" << cells.size() - occupied
                  << ",\"observed_occupied_leaves\":" << occupied << "}\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
