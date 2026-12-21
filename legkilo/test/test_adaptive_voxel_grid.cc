// SPDX-License-Identifier: MIT
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "core/slam/frontend/adaptive_voxel_grid.h"

namespace {
using namespace legkilo;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

bool near(double a, double b) { return std::abs(a - b) < 1e-10; }

PointCloudType scan(std::initializer_list<float> xs) {
    PointCloudType input;
    for (float x : xs) {
        PointType p{};
        p.x = x;
        p.intensity = static_cast<float>(input.size() + 1);
        p.curvature = 0.01f * p.intensity;
        input.push_back(p);
    }
    return input;
}

void testSampling() {
    AdaptiveVoxelConfig c;
    c.min_points = c.max_points = 8;
    c.p_gain_min = c.p_gain_max = 0.01;
    c.d_gain_min = c.d_gain_max = 0;
    AdaptiveVoxelGrid grid(c, 0.1, Mat3D::Identity(), Vec3D::Zero());
    const auto input = scan({0.02f, 0.07f, 0.12f, 0.17f, 0.22f, 0.27f});
    PointCloudType out;
    auto s = grid.filter(input, 1, out);
    require(s.probe_points == 3 && near(s.leaf, 0.05) && out.size() == 6,
            "A smaller leaf must recover points from the complete scan in the same frame");
    require(out.width == 6 && out.height == 1 && input.size() == 6, "Bad output metadata or input mutation");
    for (const auto& point : out) {
        const auto& source = input.at(static_cast<size_t>(point.intensity) - 1);
        require(point.x == source.x && point.curvature == source.curvature, "Original point fields lost");
    }
    s = grid.filter(input, 1.2, out);
    require(near(s.probe_leaf, 0.05) && near(s.error_rate, 15.0), "Feedback must retain the probe error");

    // Translation puts the first two points in [-1,0) and the others in [0,1).
    c.min_leaf_size = c.max_leaf_size = 1.0;
    AdaptiveVoxelGrid centered(c, 0.25, Mat3D::Identity(), Vec3D(-1, 0, 0));
    auto shifted = scan({0.5f, 0.99f, 1.125f, 1.25f, std::numeric_limits<float>::infinity(), 3.f});
    shifted.back().curvature = std::numeric_limits<float>::quiet_NaN();
    s = centered.filter(shifted, 0, out);
    require(out.size() == 2 && near(s.median_range, 0.5), "Body-frame floor, upper median or finite check failed");
    for (const auto& p : out)
        require(p.x == 0.5f || p.x == 1.25f, "Did not return the original point nearest its voxel center");
}

void testFeedback() {
    AdaptiveVoxelConfig c;
    c.window_size = 2;
    c.scale_threshold = 10.0;
    c.min_points = 1;
    c.max_points = 5;
    AdaptiveVoxelGrid grid(c, 0.25, Mat3D::Identity(), Vec3D::Zero());
    PointCloudType out;
    auto first = grid.filter(scan({2.5f}), 1.0, out);
    require(near(first.target, 2.75) && near(first.kp, 2.75e-5) && near(first.kd, 2.75e-7),
            "Unexpected scale-dependent setpoint or gains");
    require(near(first.leaf, 0.25 - 1.75 * 2.75e-5 - 17.5 * 2.75e-7), "First PD update incorrect");
    grid.filter({}, 1.1, out);
    require(out.empty(), "Empty frame retained stale output");
    auto next = grid.filter(scan({7.5f}), 1.25, out);
    require(near(next.scale, 5) && near(next.target, 4) && near(next.error_rate, -5),
            "Window, scan time or empty-frame handling incorrect");
    auto third = grid.filter(scan({20.f}), 1.5, out);
    require(near(third.scale, 13.75) && near(third.target, 5), "Stale median or unbounded target");
    for (double time : {1.5, 0.0}) {
        auto reset = grid.filter(scan({2.5f}), time, out);
        require(near(reset.leaf, first.leaf) && near(reset.scale, 2.5), "Time reversal did not reset PD history");
    }

    c.p_gain_min = c.p_gain_max = 1.0;
    c.min_points = c.max_points = 2;
    AdaptiveVoxelGrid limits(c, 0.25, Mat3D::Identity(), Vec3D::Zero());
    require(near(limits.filter(scan({1.f, 2.f, 3.f}), 1, out).leaf, c.max_leaf_size), "Upper bound ignored");
    require(near(limits.filter(scan({1.f}), 2, out).leaf, c.min_leaf_size), "Lower bound ignored");
    limits.filter(scan({1.f}), std::numeric_limits<double>::quiet_NaN(), out);
    require(out.empty(), "Invalid timestamp accepted");

    c.d_gain_max = -1;
    try {
        AdaptiveVoxelGrid invalid(c, 0.25, Mat3D::Identity(), Vec3D::Zero());
        throw std::runtime_error("Negative gain accepted");
    } catch (const std::invalid_argument&) {
    }
}
}  // namespace

int main() {
    try {
        testSampling();
        testFeedback();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
