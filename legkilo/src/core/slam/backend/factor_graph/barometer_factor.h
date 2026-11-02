// SPDX-License-Identifier: MIT
#ifndef LEGKILO_BAROMETER_FACTOR_H
#define LEGKILO_BAROMETER_FACTOR_H

#include <ceres/ceres.h>
#include <Eigen/Geometry>

namespace legkilo {
namespace graph {

// Height of the sensor, whose fixed position in this submap includes both the
// frame-to-submap transform and the IMU-to-barometer lever arm. q is Eigen xyzw.
struct BarometerHeightFactor {
    Eigen::Vector3d sensor_in_submap;
    double height;
    double sigma;

    template <typename T>
    bool operator()(const T* const t, const T* const q, const T* const bias, T* residual) const {
        const Eigen::Map<const Eigen::Quaternion<T>> rotation(q);
        const Eigen::Matrix<T, 3, 1> rotated = rotation * sensor_in_submap.cast<T>();
        residual[0] = (t[2] + rotated.z() + bias[0] - T(height)) / T(sigma);
        return true;
    }
};

// Random walk density [m/sqrt(s)]; sigma = density * sqrt(elapsed time).
struct BarometerBiasFactor {
    double sigma;

    template <typename T>
    bool operator()(const T* const previous, const T* const current, T* residual) const {
        residual[0] = (current[0] - previous[0]) / T(sigma);
        return true;
    }
};

}  // namespace graph
}  // namespace legkilo
#endif
