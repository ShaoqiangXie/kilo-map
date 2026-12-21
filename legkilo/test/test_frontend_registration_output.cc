// SPDX-License-Identifier: MIT
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cstring>
#include <stdexcept>
#include <unistd.h>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>

#include "core/slam/frontend/KILO.h"
#include "viewer/frontend_registration_panel.h"

namespace {

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

legkilo::common::MeasGroup makeFrame(double begin, float offset = 0.0f, bool empty = false) {
    legkilo::common::MeasGroup measure;
    measure.lidar_scan_.lidar_begin_time_ = begin;
    measure.lidar_scan_.lidar_end_time_ = begin + 0.1;
    auto cloud = legkilo::pcl_utils::makeCloud<legkilo::PointType>();
    if (!empty) {
        for (int i = 0; i < 40; ++i) {
            for (int j = 0; j < 40; ++j) {
                legkilo::PointType point{};
                point.x = 2.12f + 0.04f * i + offset;
                point.y = 0.12f + 0.04f * j;
                point.z = 1.2f;
                point.curvature = 0.05f;
                cloud->push_back(point);
            }
        }
    }
    measure.lidar_scan_.cloud_ = cloud;
    return measure;
}

legkilo::FrontendRegistrationResult testFrontend(const std::filesystem::path& directory, bool second_step,
                                                bool ndt_only, bool adaptive = false) {
    const auto config = directory / "frontend.yaml";
    {
        std::ofstream out(config);
        out << "sensor_type: LO\nlo_vel_process_cov: 20\nlo_imu_gyr_process_cov: 1000\n"
               "imu_acc_meas_noise: 0.1\nimu_gyr_meas_noise: 0.01\n"
               "dept_err: 0.04\nbeam_err: 0.1\nvoxel_size: 0.5\nnearby_type: 2\n"
               "extrinsic_T: [0, 0, 0]\nextrinsic_R: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n"
               "voxel_grid_resolution: 0.02\nvoxel_grid_mode: " << (adaptive ? 1 : 0) << '\n'
            << "frontend_diagnostic_print: false\nfrontend_diagnostic_csv: false\n"
               "ieskf_max_iterations: 3\ntwo_step_lidar_eskf: " << (second_step ? "true" : "false") << '\n'
            << "p2plane_enable: " << (ndt_only ? "false" : "true") << '\n'
            << "ndt_enable: " << (ndt_only ? "true" : "false") << '\n';
        if (adaptive) {
            out << "adaptive_voxelization: {enable: true, min_points: 700, max_points: 700}\n"
                   "voxel_grid_target_num: 1\n";
        }
        require(static_cast<bool>(out), "Failed to write test config");
    }
    legkilo::KILO frontend(config.string());
    legkilo::FrontendRegistrationPanel panel;

    auto missing = makeFrame(1.0, 0.0f, true);
    auto result = frontend.process(missing);
    panel.update(result.registration);
    require(!result.valid && !result.registration.valid && result.registration.status == "data_not_ready",
            "Invalid frames must produce fresh output");

    auto first = makeFrame(1.1);
    result = frontend.process(first);
    panel.update(result.registration);
    require(result.valid && result.registration.status == "initialized", "Initialization output missing");
    require(!std::isfinite(result.registration.matchRatio()), "Initialization must not report a match ratio");

    const auto first_leaf = result.registration.voxel.leaf;
    require(result.registration.adaptive_voxelization == adaptive, "Wrong voxel mode");
    if (adaptive) {
        require(first_leaf > 0.02 && result.registration.voxel.probe_points == 1600 &&
                    result.registration.voxel.target == 700 && result.down_pts_size > 1,
                "PD configuration or initialization sampling ignored");
    } else {
        require(!std::isfinite(first_leaf) && result.down_pts_size == 1600, "Legacy mode changed");
    }

    auto second = makeFrame(1.2);
    result = frontend.process(second);
    panel.update(result.registration);
    const auto& registration = result.registration;
    if (adaptive) {
        require(registration.voxel.probe_leaf == first_leaf && result.cloud_body->size() == result.down_pts_size &&
                    registration.down_points == result.cloud_world->size(),
                "Frontend did not reuse the updated leaf or share the sampled scan");
    }
    require(registration.valid && registration.status == "ok", "Registration output missing");
    require(registration.frame_id == 2 && registration.second_step_executed == second_step,
            "Frame identity or stage is incorrect");
    require(result.success_pts_size > 0 && registration.matchedPoints() == result.success_pts_size,
            "Live match counts differ from actual registration");
    const auto used_points = std::count_if(result.match_types->begin(), result.match_types->end(),
        [](legkilo::LidarMatchType type) { return type != legkilo::LidarMatchType::Unused; });
    require(static_cast<size_t>(used_points) == registration.matchedPoints(),
            "Live counts disagree with scan coloring");
    require(registration.matchRatio() > 0.0 && registration.matchRatio() <= 1.0, "Invalid match ratio");
    require(std::isfinite(ndt_only ? registration.ndt_residual_p95 : registration.p2p_residual_p95),
            "Live residuals disappeared with terminal and CSV output disabled");
    require(registration.processing_time_ms > 0.0 && registration.position.isApprox(frontend.getPosImu()),
            "Frontend time or pose output is invalid");
    require(panel.snapshot().latest.frame_id == registration.frame_id && panel.snapshot().history.size() == 3,
            "Panel did not receive every frontend result");

    auto no_overlap = makeFrame(1.3, 1000.0f);
    const auto unmatched = frontend.process(no_overlap);
    panel.update(unmatched.registration);
    require(unmatched.registration.valid && unmatched.registration.matchedPoints() == 0 &&
                unmatched.registration.matchRatio() == 0.0,
            "A frame without overlap must report zero matches");
    require(!std::isfinite(unmatched.registration.p2p_residual_p95) &&
                !std::isfinite(unmatched.registration.ndt_residual_p95),
            "A frame without matches must not retain the previous residuals");
    return registration;
}

void testPanel(const legkilo::FrontendRegistrationResult& registration) {
    legkilo::FrontendRegistrationPanel panel;
    auto frame = registration;
    for (size_t i = 0; i < 350; ++i) {
        frame.frame_id = i;
        panel.update(frame);
    }
    const auto snapshot = panel.snapshot();
    require(snapshot.history.size() == panel.kHistoryCapacity && snapshot.history.front().frame == 50 &&
                snapshot.history.back().frame == 349,
            "Live history must remain bounded and ordered");

    const auto& sample = snapshot.history.back();
    if (registration.adaptive_voxelization) {
        require(sample.voxel_leaf == registration.voxel.leaf && sample.probe_points == registration.voxel.probe_points &&
                    sample.target_points == registration.voxel.target && sample.sampled_points == registration.down_points,
                "PD history does not match the frontend");
    } else {
        require(!std::isfinite(sample.voxel_leaf), "Fixed mode reported a PD sample");
    }

    // Exercise panel rendering without requiring a GPU or a live ROS session.
    ImGui::CreateContext();
    ImPlot::CreateContext();
    auto& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(1600, 1000);
    io.DeltaTime = 1.0f / 60.0f;
    unsigned char* pixels;
    int width, height;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
    bool visible = true;
    const auto draw_frame = [&] {
        ImGui::NewFrame();
        panel.draw(&visible);
        ImGui::Render();
        const auto* data = ImGui::GetDrawData();
        require(data->TotalVtxCount > 0, "Frontend panel produced no UI");
        for (int i = 0; i < data->CmdListsCount; ++i) {
            for (const auto& vertex : data->CmdLists[i]->VtxBuffer) {
                require(std::isfinite(vertex.pos.x) && std::isfinite(vertex.pos.y),
                        "Missing plot values produced invalid UI geometry");
            }
        }
    };
    draw_frame();
    // Select tabs by their actual ImGui IDs, without screen coordinates or input timing.
    auto* window = ImGui::FindWindowByName("Frontend Registration");
    require(window != nullptr, "Frontend output window is missing");
    auto* tab_bar = ImGui::GetCurrentContext()->TabBars.GetByKey(window->GetID("Frontend output tabs"));
    require(tab_bar != nullptr && tab_bar->Tabs.Size == 3, "Frontend output tabs are missing");
    for (const char* name : {"Pose", "History"}) {
        for (const auto& tab : tab_bar->Tabs) {
            if (std::strcmp(tab_bar->GetTabName(&tab), name) == 0) tab_bar->NextSelectedTabId = tab.ID;
        }
        draw_frame();
    }
    frame.frame_id++;
    frame.valid = false;
    frame.voxel = {};
    frame.status = "data_not_ready";
    frame.p2p_residual_p95 = legkilo::FrontendRegistrationResult::kUnavailable;
    panel.update(frame);
    draw_frame();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    frame.frame_id = 0;
    panel.update(frame);
    require(panel.snapshot().history.size() == 1, "A restarted frontend retained stale history");
}

}  // namespace

int main() {
    const auto directory = std::filesystem::temp_directory_path() /
                           ("legkilo_frontend_output_test_" + std::to_string(getpid()));
    std::filesystem::create_directories(directory);
    int exit_code = 0;
    try {
        const auto registration = testFrontend(directory, true, false);
        testFrontend(directory, false, false);
        testFrontend(directory, true, true);
        testPanel(registration);
        testPanel(testFrontend(directory, true, false, true));
        std::cout << "Frontend live registration output regression passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        exit_code = 1;
    }
    std::filesystem::remove_all(directory);
    return exit_code;
}
