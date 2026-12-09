// Process-isolated diagnostic adapter for Constructor University's FS2D.
#include "softDescriptorRegistration.h"
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <numbers>
#include <stdexcept>
#include <vector>

static cv::Mat read_scan(const char* path) {
    auto image = cv::imread(path, cv::IMREAD_UNCHANGED);
    const int n = image.rows;
    if (image.type() != CV_8UC1 || n != image.cols || n < 32 || n > 256 || (n & (n - 1)))
        throw std::runtime_error("expected square 8-bit grayscale scan, power of two in [32, 256]");
    double min_pixel, max_pixel;
    cv::minMaxLoc(image, &min_pixel, &max_pixel);
    if (min_pixel == max_pixel)
        throw std::runtime_error("constant scan has no registration signal");
    image.convertTo(image, CV_64F);
    return image;
}

struct Candidate {
    double angle, col, row, peak;
};

int main(int argc, char **argv) {
    if (argc != 4) {
        std::cerr << "usage: fs2d_upstream_cli REFERENCE.png MOVING.png RESULT.json\n";
        return 2;
    }
    try {
        cv::setNumThreads(1);
        auto first = read_scan(argv[1]);
        auto second = read_scan(argv[2]);
        if (first.size() != second.size())
            throw std::runtime_error("scan dimensions differ; no resizing is allowed");
        const auto begin = std::chrono::steady_clock::now();
        const int n = first.rows;
        // One upstream instance per process. Its scratch buffers are process-
        // lifetime in the pinned version and not released by its destructors.
        auto* fs = new softDescriptorRegistration(n, n / 2, n / 2, n / 2 - 1);
        const auto angles = fs->softRegistrationVoxel2DListOfPossibleRotations(
            first.ptr<double>(), second.ptr<double>(), "", false);
        std::vector<Candidate> candidates;
        for (const double angle : angles) {
            if (!std::isfinite(angle)) continue;
            cv::Mat rotated;
            auto warp = cv::getRotationMatrix2D(cv::Point2f(n / 2.f, n / 2.f), angle * 180. / std::numbers::pi, 1.);
            cv::warpAffine(first, rotated, warp, first.size());
            // Upstream translation expects nonzero correlation support.
            if (cv::countNonZero(rotated) == 0) continue;
            double peak = 0.;
            const auto shift = fs->softRegistrationVoxel2DTranslation(
                rotated.ptr<double>(), second.ptr<double>(), 1., Eigen::Vector3d::Zero(), false, peak, false);
            if (std::isfinite(peak) && peak > 0. && shift.allFinite())
                candidates.push_back({std::atan2(std::sin(angle), std::cos(angle)), shift[1], shift[0], peak});
        }
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        const auto best = std::max_element(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.peak < b.peak; });
        std::ofstream out(argv[3]);
        if (!out)
            throw std::runtime_error("cannot open result path");
        out << std::setprecision(17);
        out << "{\"dimensions\":" << n << ",\"elapsed_s\":" << elapsed << ",\"best_index\":";
        if (best == candidates.end()) out << "null";
        else out << std::distance(candidates.begin(), best);
        out << ",\"candidates\":[";
        for (auto it = candidates.begin(); it != candidates.end(); ++it) {
            if (it != candidates.begin()) out << ',';
            out << "{\"angle_ref_to_moving_rad\":" << it->angle
                << ",\"translation_ref_to_moving_col_row_px\":[" << it->col << ',' << it->row
                << "],\"translation_correlation_peak\":" << it->peak << '}';
        }
        out << "]}\n";
        out.flush();
        if (!out) throw std::runtime_error("unable to write result");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
