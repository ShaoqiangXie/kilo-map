#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

#include "core/slam/backend/factor_graph/factor_graph.h"
#include "core/slam/frontend/KILO.h"

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void testSolver(const std::filesystem::path& directory) {
    const auto config = directory / "solver.yaml";
    {
        std::ofstream out(config);
        out << "sensor_type: LIO\nimu_acc_meas_noise: 0.1\nimu_gyr_meas_noise: 0.01\n"
               "dept_err: 0.04\nbeam_err: 0.1\nvoxel_size: 0.5\n"
               "extrinsic_T: [0, 0, 0]\nextrinsic_R: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n"
               "voxel_grid_resolution: 0.5\nfrontend_diagnostic_print: false\n"
               "frontend_diagnostic_csv: false\nbarometer_enable: false\n"
               "temp_result_save_folder: " << directory.filename().string() << '\n';
        require(static_cast<bool>(out), "Failed to write test configuration");
    }

    // Link and initialize the frontend together with the backend, as in the
    // node. A graph-only executable can miss the incompatible Eigen allocator
    // emitted by KILO.cc when it is compiled with -march=native.
    legkilo::KILO frontend(config.string());
    legkilo::FactorGraph graph(config.string());
    for (int i = 0; i < 16; ++i) {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.translation() = Eigen::Vector3d(i, 0.1 * i, 0.03 * i);
        pose.linear() = Eigen::AngleAxisd(0.01 * i, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        graph.addNode(i, pose);
    }
    graph.optimize();

    Eigen::Isometry3d measurement = Eigen::Isometry3d::Identity();
    measurement.translation() = Eigen::Vector3d(14.0, 1.3, 0.3);
    Eigen::Isometry3d before;
    require(graph.getPose(15, before), "Last node missing");
    const double error_before = (before.translation() - measurement.translation()).norm();
    graph.addLoopClosureEdge(0, 15, measurement);

    // Consistent odometry can terminate without factorizing a matrix. This
    // nonzero loop residual forces the sparse solve that used to invalid-free.
    for (int iteration = 0; iteration < 3; ++iteration) graph.optimize();

    Eigen::Isometry3d after, origin;
    require(graph.getPose(15, after) && after.matrix().allFinite(), "Invalid optimized pose");
    require((after.translation() - measurement.translation()).norm() < error_before - 1e-4,
            "Loop constraint did not reduce position error");
    require(std::abs(after.linear().determinant() - 1.0) < 1e-9, "Invalid optimized rotation");
    require(graph.getPose(0, origin) && origin.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12),
            "Fixed first pose moved");
}
}  // namespace

int main() {
    const auto directory = std::filesystem::temp_directory_path() /
                           ("legkilo_solver_test_" + std::to_string(getpid()));
    const auto output = std::filesystem::path(ROOT_DIR) / "result" / directory.filename();
    std::filesystem::create_directories(directory);
    std::filesystem::create_directories(output);
    int result = 0;
    try {
        testSolver(directory);
        std::cout << "Frontend and pose graph sparse solver regression passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    std::filesystem::remove_all(directory);
    std::filesystem::remove_all(output);
    return result;
}
