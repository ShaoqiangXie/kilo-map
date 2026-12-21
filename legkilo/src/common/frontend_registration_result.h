// SPDX-License-Identifier: MIT
// Lightweight per-frame frontend output. No point clouds or filter ownership.
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

namespace legkilo {

struct AdaptiveVoxelStats {
    static constexpr double kUnavailable = std::numeric_limits<double>::quiet_NaN();

    size_t probe_points = 0;
    double probe_leaf = kUnavailable;
    double leaf = kUnavailable;
    double median_range = kUnavailable;
    double scale = kUnavailable;
    double target = kUnavailable;
    double error_rate = kUnavailable;
    double kp = kUnavailable;
    double kd = kUnavailable;
};

struct FrontendRegistrationResult {
    static constexpr double kUnavailable = std::numeric_limits<double>::quiet_NaN();

    uint64_t frame_id = 0;
    bool valid = false;
    std::string status = "waiting";
    double lidar_begin_time = 0.0;
    double lidar_end_time = 0.0;
    size_t imu_input_num = 0;
    size_t imu_remaining_num = 0;
    size_t raw_points = 0;
    size_t down_points = 0;
    bool adaptive_voxelization = false;
    AdaptiveVoxelStats voxel;
    size_t p2p_first = 0;
    size_t ndt_first = 0;
    size_t p2p_second = 0;
    size_t ndt_second = 0;
    bool second_step_executed = false;
    std::string lidar_diagnostic_stage = "none";
    double p2p_residual_median = kUnavailable;
    double p2p_residual_p95 = kUnavailable;
    double p2p_weight_mean = kUnavailable;
    size_t p2p_nonfinite_count = 0;
    double ndt_residual_median = kUnavailable;
    double ndt_residual_p95 = kUnavailable;
    double ndt_weight_mean = kUnavailable;
    size_t ndt_nonfinite_count = 0;
    double information_min_eigenvalue = kUnavailable;
    size_t ieskf_iterations_used = 0;
    bool ieskf_converged = false;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d rpy_degrees = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    double frame_delta_translation = 0.0;
    double frame_delta_rotation = 0.0;
    double processing_time_ms = 0.0;

    size_t matchedPoints() const {
        return second_step_executed ? p2p_second + ndt_second : p2p_first + ndt_first;
    }

    // Initializing the map is not a registration, even though ProcessResult is valid.
    double matchRatio() const {
        return valid && status == "ok" && down_points > 0
                   ? static_cast<double>(matchedPoints()) / static_cast<double>(down_points)
                   : kUnavailable;
    }
};

}  // namespace legkilo
