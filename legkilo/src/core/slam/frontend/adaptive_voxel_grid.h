// SPDX-License-Identifier: MIT
#pragma once

#include <deque>
#include <optional>

#include "common/frontend_registration_result.h"
#include "common/math_utils.hpp"
#include "common/pcl_types.h"

namespace legkilo {
class YamlHelper;

// Optional scan sampler. The map grid is independent of this controller.
struct AdaptiveVoxelConfig {
    int window_size = 5;
    double scale_threshold = 30.0;
    int setpoint_exponent = 2;
    int min_points = 1000;
    int max_points = 4000;
    double min_leaf_size = 0.02;
    double max_leaf_size = 1.0;
    double error_sensitivity = 0.1;
    double error_rate_sensitivity = 0.2;
    double p_gain_min = 5e-6;
    double p_gain_max = 5e-5;
    double d_gain_min = 5e-8;
    double d_gain_max = 5e-7;

    static std::optional<AdaptiveVoxelConfig> read(const YamlHelper& yaml);
};

class AdaptiveVoxelGrid {
   public:
    AdaptiveVoxelGrid(const AdaptiveVoxelConfig& config, double initial_leaf, const Mat3D& rotation,
                      const Vec3D& translation);

    // Select in body coordinates but return the original timestamped LiDAR points for Stage-1.
    AdaptiveVoxelStats filter(const PointCloudType& input, double scan_end, PointCloudType& output);

   private:
    void reset();
    void updateLeaf(AdaptiveVoxelStats& stats, double scan_end);

    AdaptiveVoxelConfig config_;
    Mat3D rotation_;
    Vec3D translation_;
    double initial_leaf_;
    double leaf_;
    std::deque<double> medians_;
    std::optional<double> last_time_;
    double last_error_ = 0.0;
};

}  // namespace legkilo
