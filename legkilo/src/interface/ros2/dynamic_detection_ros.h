// SPDX-License-Identifier: MIT
#ifndef LEG_KILO_DYNAMIC_DETECTION_ROS_H_
#define LEG_KILO_DYNAMIC_DETECTION_ROS_H_
#include <Eigen/Core>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "common/pcl_types.h"

namespace legkilo {
// Observer only; one bounded asynchronous worker owns the detector and history.
// ROS callbacks/SLAM do not wait for detection. No map/odometry mutation.
class DynamicDetectionRos {
public:
    static std::unique_ptr<DynamicDetectionRos> create(const std::shared_ptr<rclcpp::Node>& node,
                                                       const std::string& yaml_file);
    ~DynamicDetectionRos();
    DynamicDetectionRos(const DynamicDetectionRos&) = delete;
    DynamicDetectionRos& operator=(const DynamicDetectionRos&) = delete;
    void submit(double timestamp, const CloudConstPtr& cloud_world, const Eigen::Vector3d& world_gravity);
    void stop();
private:
    struct Impl;
    explicit DynamicDetectionRos(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};
}  // namespace legkilo
#endif
