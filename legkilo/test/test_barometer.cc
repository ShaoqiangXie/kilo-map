#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unistd.h>

#include "common/barometer.hpp"
#include "core/slam/backend/factor_graph/barometer_factor.h"
#include "core/slam/backend/factor_graph/factor_graph.h"

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void testBuffer() {
    legkilo::HeightBuffer buffer;
    require(!buffer.latestBefore(1.0, 0.2), "Empty sensor must not block or invent data");
    require(!buffer.push({1.0, std::numeric_limits<double>::quiet_NaN()}), "NaN height accepted");
    require(buffer.push({1.0, 50.0}) && buffer.push({1.1, 51.0}), "Valid sample rejected");
    require(!buffer.push({1.05, 99.0}) && !buffer.push({1.1, 99.0}), "Out-of-order/duplicate sample accepted");
    require(!buffer.latestBefore(0.99, 0.2), "Future data used");
    const auto previous = buffer.latestBefore(1.05, 0.2);
    require(previous && previous->height == 50.0, "Must select the latest causal measurement");
    require(!buffer.latestBefore(1.5, 0.2), "Stale data accepted");
}

void testLeverArmAndJacobian() {
    const Eigen::Vector3d local_sensor(0.4, -0.2, 0.6);
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY()));
    double t[3] = {3, 4, 5}, q[4] = {rotation.x(), rotation.y(), rotation.z(), rotation.w()}, bias[1] = {0.3};
    const double measured = t[2] + (rotation * local_sensor).z() + bias[0];
    ceres::AutoDiffCostFunction<legkilo::graph::BarometerHeightFactor, 1, 3, 4, 1> cost(
        new legkilo::graph::BarometerHeightFactor{local_sensor, measured, 0.5});
    const double* parameters[] = {t, q, bias};
    double residual, jt[3], jq[4], jb[1];
    double* jacobians[] = {jt, jq, jb};
    require(cost.Evaluate(parameters, &residual, jacobians), "AutoDiff evaluation failed");
    require(std::abs(residual) < 1e-12, "Rotated lever arm/sign/quaternion convention incorrect");
    require(jt[0] == 0 && jt[1] == 0 && std::abs(jt[2] - 2) < 1e-12, "Incorrect translation Jacobian");
    require(std::abs(jb[0] - 2) < 1e-12, "Incorrect bias sign");
    for (int k = 0; k < 4; ++k) {
        const double saved = q[k], step = 1e-6;
        double plus, minus;
        q[k] = saved + step;
        require(cost.Evaluate(parameters, &plus, nullptr), "Finite difference evaluation failed");
        q[k] = saved - step;
        require(cost.Evaluate(parameters, &minus, nullptr), "Finite difference evaluation failed");
        q[k] = saved;
        require(std::abs(jq[k] - (plus - minus) / (2 * step)) < 1e-6, "Quaternion Jacobian mismatch");
    }
}

void testGraph(const std::filesystem::path& directory) {
    const auto config = directory / "fusion.yaml";
    {
        std::ofstream out(config);
        out << "barometer_enable: true\nbarometer_height_sigma: 0.05\nbarometer_bias_random_walk: 0.001\n"
               "barometer_max_residual: 5.0\nodom_near_trans_sigma: 1.0\nodom_near_rot_sigma_deg: 0.01\n"
               "temp_result_save_folder: " << directory.filename().string() << "\n";
    }
    legkilo::FactorGraph graph(config.string());
    Eigen::Isometry3d p0 = Eigen::Isometry3d::Identity(), p1 = p0, p2 = p0;
    p1.translation() = Eigen::Vector3d(1.0, 0.0, 2.0);  // true height 1 m; LiDAR drifts upwards
    p2.translation() = Eigen::Vector3d(2.0, 0.0, 4.0);  // true height 2 m
    graph.addNode(0, p0);
    graph.addNode(1, p1);
    graph.addNode(2, p2);
    const Eigen::Vector3d lever(0, 0, 0.3);
    require(graph.addBarometerHeight(0, lever, {10.0, 100.3}, 10.0), "First datum alignment failed");
    require(!graph.addBarometerHeight(1, lever, {10.0, 101.3}, 10.0), "Same sample counted twice");
    require(!graph.addBarometerHeight(1, lever, {11.0, 101.3}, 10.9), "Future data accepted by graph");
    require(!graph.addBarometerHeight(1, lever, {11.0, 101.3}, 11.3), "Stale data accepted by graph");
    require(!graph.addBarometerHeight(1, lever, {11.0, 999.0}, 11.0), "Gross outlier accepted");
    require(graph.addBarometerHeight(1, lever, {11.0, 101.3}, 11.0), "Valid height rejected");
    require(!graph.addBarometerHeight(1, lever, {11.1, 101.3}, 11.1), "Duplicate submap factor accepted");
    require(graph.addBarometerHeight(2, lever, {12.0, 102.3}, 12.0), "Valid second height rejected");
    graph.optimize();
    Eigen::Isometry3d result;
    require(graph.getPose(2, result), "Optimized node missing");
    require(std::abs(result.translation().z() - 2.0) < 0.05, "Height factors failed to reduce vertical drift");
    graph.getPose(0, result);
    require(result.matrix().isApprox(p0.matrix(), 1e-12), "Fixed first pose moved");

    const auto disabled = directory / "disabled.yaml";
    { std::ofstream out(disabled); out << "barometer_enable: false\n"; }
    legkilo::FactorGraph baseline(disabled.string());
    baseline.addNode(0, p0);
    require(!baseline.addBarometerHeight(0, lever, {10, 100}, 10), "Disabled mode added a factor");

    const auto invalid = directory / "invalid.yaml";
    { std::ofstream out(invalid); out << "barometer_enable: true\nbarometer_height_sigma: 0.0\n"; }
    bool rejected = false;
    try { legkilo::FactorGraph invalid_graph(invalid.string()); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "Zero noise accepted");
}
}  // namespace

int main() {
    const auto directory = std::filesystem::temp_directory_path() / ("legkilo_baro_test_" + std::to_string(getpid()));
    const auto output_directory = std::filesystem::path(ROOT_DIR) / "result" / directory.filename();
    std::filesystem::create_directories(directory);
    std::filesystem::create_directories(output_directory);
    try {
        testBuffer();
        testLeverArmAndJacobian();
        testGraph(directory);
        std::filesystem::remove_all(directory);
        std::filesystem::remove_all(output_directory);
        std::cout << "Barometer synchronization, Jacobians, gating and pose graph correction passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        std::filesystem::remove_all(directory);
        std::filesystem::remove_all(output_directory);
        return 1;
    }
}
