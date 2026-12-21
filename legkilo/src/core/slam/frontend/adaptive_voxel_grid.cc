// SPDX-License-Identifier: MIT
#include "core/slam/frontend/adaptive_voxel_grid.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include "common/yaml_helper.hpp"

namespace legkilo {
namespace {

struct Representative {
    size_t index;
    double squared_distance;
};

// Compare distances in units of one cell. Ties keep the earliest input point.
auto selectCenters(const std::vector<Vec3D>& body, double leaf) {
    std::unordered_map<int64_t, Representative> cells;
    cells.reserve(body.size());
    for (size_t i = 0; i < body.size(); ++i) {
        const Vec3D scaled = body[i] / leaf;
        // Bound each coordinate before conversion to the project's signed 21-bit grid key.
        if (!(scaled.array() >= -VOXEL_BIAS).all() || !(scaled.array() < VOXEL_BIAS).all()) continue;
        const auto key = voxelKeyFastFloor(scaled, 1.0);
        const double d2 = ((scaled - key.cast<double>()).array() - 0.5).square().sum();
        auto [it, inserted] = cells.try_emplace(encodeKey(key), Representative{i, d2});
        if (!inserted && d2 < it->second.squared_distance) it->second = {i, d2};
    }
    return cells;
}

bool positive(double x) { return std::isfinite(x) && x > 0.0; }
bool validGains(double low, double high) {
    return std::isfinite(low) && std::isfinite(high) && 0.0 <= low && low <= high;
}

}  // namespace

std::optional<AdaptiveVoxelConfig> AdaptiveVoxelConfig::read(const YamlHelper& yaml) {
    if (!yaml.hasKey("adaptive_voxelization")) return std::nullopt;
    const auto node = yaml.get<YAML::Node>("adaptive_voxelization");
    if (!node.IsMap()) throw std::invalid_argument("adaptive_voxelization must be a YAML mapping");
    if (!node["enable"] || !node["enable"].as<bool>()) return std::nullopt;

    AdaptiveVoxelConfig c;
    auto readValue = [&](const char* key, auto& value) {
        if (node[key]) value = node[key].as<std::decay_t<decltype(value)>>();
    };
    readValue("window_size", c.window_size);
    readValue("scale_threshold", c.scale_threshold);
    readValue("setpoint_exponent", c.setpoint_exponent);
    readValue("min_points", c.min_points);
    readValue("max_points", c.max_points);
    readValue("min_leaf_size", c.min_leaf_size);
    readValue("max_leaf_size", c.max_leaf_size);
    readValue("error_sensitivity", c.error_sensitivity);
    readValue("error_rate_sensitivity", c.error_rate_sensitivity);
    readValue("p_gain_min", c.p_gain_min);
    readValue("p_gain_max", c.p_gain_max);
    readValue("d_gain_min", c.d_gain_min);
    readValue("d_gain_max", c.d_gain_max);
    return c;
}

AdaptiveVoxelGrid::AdaptiveVoxelGrid(const AdaptiveVoxelConfig& c, double initial_leaf, const Mat3D& rotation,
                                     const Vec3D& translation)
    : config_(c), rotation_(rotation), translation_(translation) {
    if (!positive(initial_leaf) || !positive(c.min_leaf_size) || !positive(c.max_leaf_size) ||
        c.min_leaf_size > c.max_leaf_size)
        throw std::invalid_argument("Invalid voxel_grid_resolution or adaptive_voxelization leaf bounds");
    if (c.window_size < 1 || !positive(c.scale_threshold) || c.setpoint_exponent < 2 ||
        c.min_points < 1 || c.min_points > c.max_points)
        throw std::invalid_argument("Invalid adaptive_voxelization scale window or point targets");
    if (!positive(c.error_sensitivity) || !positive(c.error_rate_sensitivity) ||
        !validGains(c.p_gain_min, c.p_gain_max) || !validGains(c.d_gain_min, c.d_gain_max))
        throw std::invalid_argument("Invalid adaptive_voxelization PD gains or sensitivities");
    if (!rotation.allFinite() || !translation.allFinite())
        throw std::invalid_argument("Non-finite LiDAR to IMU transform");

    initial_leaf_ = std::clamp(initial_leaf, c.min_leaf_size, c.max_leaf_size);
    reset();
}

void AdaptiveVoxelGrid::reset() {
    leaf_ = initial_leaf_;
    medians_.clear();
    last_time_.reset();
    last_error_ = 0.0;
}

// Scale-dependent PD law from the SE(3)-LIO adaptive voxelization handbook.
// The feedback signal is the probe count, never the output of the second pass.
void AdaptiveVoxelGrid::updateLeaf(AdaptiveVoxelStats& s, double scan_end) {
    const auto& c = config_;
    medians_.push_back(s.median_range);
    if (medians_.size() > static_cast<size_t>(c.window_size)) medians_.pop_front();
    s.scale = std::accumulate(medians_.begin(), medians_.end(), 0.0) / medians_.size();
    const double fraction = std::min(1.0, s.scale / c.scale_threshold);
    s.target = c.max_points - (c.max_points - c.min_points) * std::pow(1.0 - fraction, c.setpoint_exponent);

    const double dt = last_time_ ? std::max(1e-6, scan_end - *last_time_) : 0.1;
    const double error = static_cast<double>(s.probe_points) - s.target;
    const double delta = error - last_error_;
    // dt cancels in the normalized D gain, but not in the signed derivative.
    auto gain = [&](double change, double sensitivity, double low, double high) {
        const double ratio = std::min(1.0, std::abs(change) / (s.target * sensitivity));
        return low + (high - low) * std::sqrt(fraction * ratio);
    };
    s.kp = gain(error, c.error_sensitivity, c.p_gain_min, c.p_gain_max);
    s.kd = gain(delta, c.error_rate_sensitivity, c.d_gain_min, c.d_gain_max);
    s.error_rate = delta / dt;
    const double next = leaf_ + s.kp * error + s.kd * s.error_rate;
    leaf_ = std::clamp(next, c.min_leaf_size, c.max_leaf_size);
    s.leaf = leaf_;
    last_error_ = error;
    last_time_ = scan_end;
}

AdaptiveVoxelStats AdaptiveVoxelGrid::filter(const PointCloudType& input, double scan_end, PointCloudType& output) {
    output.clear();
    AdaptiveVoxelStats stats;
    if (!std::isfinite(scan_end)) {
        reset();
        return stats;
    }
    if (input.empty()) return stats;
    if (last_time_ && scan_end <= *last_time_) reset();

    // KILO compensates motion later, in timestamp order. Use the rigid extrinsic only
    // for voxel assignment and ranges. The input scan remains intact for both passes.
    std::vector<Vec3D> body;
    body.reserve(input.size());
    for (const auto& point : input) {
        body.push_back(rotation_ * point.getVector3fMap().cast<double>() + translation_);
        if (!std::isfinite(point.curvature)) body.back().setConstant(AdaptiveVoxelStats::kUnavailable);
    }

    stats.probe_leaf = leaf_;
    auto cells = selectCenters(body, leaf_);
    stats.probe_points = cells.size();
    if (cells.empty()) return stats;

    std::vector<double> ranges;
    ranges.reserve(cells.size());
    for (const auto& cell : cells) ranges.push_back(body[cell.second.index].norm());
    const auto middle = ranges.begin() + ranges.size() / 2;
    std::nth_element(ranges.begin(), middle, ranges.end());
    stats.median_range = *middle;
    updateLeaf(stats, scan_end);

    if (leaf_ != stats.probe_leaf) cells = selectCenters(body, leaf_);
    output.reserve(cells.size());
    for (const auto& cell : cells) output.push_back(input[cell.second.index]);
    output.is_dense = input.is_dense;
    return stats;
}

}  // namespace legkilo
