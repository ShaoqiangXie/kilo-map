// SPDX-License-Identifier: MIT
#include "viewer/frontend_registration_panel.h"

#include <algorithm>
#include <cmath>

#include <imgui.h>
#include <implot.h>

namespace legkilo {
namespace {

void scalar(double value, const char* format = "%.4f") {
    if (std::isfinite(value)) ImGui::Text(format, value);
    else ImGui::TextDisabled("N/A");
}

void vectorRow(const char* label, const Eigen::Vector3d& value) {
    ImGui::Text("%s: [%.4f, %.4f, %.4f]", label, value.x(), value.y(), value.z());
}

void residualRow(const char* name, double median, double p95, double weight, size_t nonfinite) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(name);
    ImGui::TableNextColumn();
    scalar(median);
    ImGui::TableNextColumn();
    scalar(p95);
    ImGui::TableNextColumn();
    scalar(weight);
    ImGui::TableNextColumn();
    ImGui::Text("%zu", nonfinite);
}

void drawHistory(const std::vector<FrontendRegistrationPanel::HistorySample>& history) {
    if (history.empty()) return;
    const auto& first = history.front();
    const int count = static_cast<int>(history.size());
    const int stride = sizeof(FrontendRegistrationPanel::HistorySample);
    const double x_min = first.frame;
    const double x_max = std::max(x_min + 1.0, history.back().frame);
    const auto setup = [&](const char* units, bool fit_y) {
        ImPlot::SetupAxes("Frame", units, ImPlotAxisFlags_NoHighlight,
                          fit_y ? ImPlotAxisFlags_AutoFit : ImPlotAxisFlags_None);
        ImPlot::SetupAxisLimits(ImAxis_X1, x_min, x_max, ImPlotCond_Always);
    };

    ImGui::TextDisabled("Latest %zu / %zu frames; missing values leave gaps.", history.size(),
                        FrontendRegistrationPanel::kHistoryCapacity);
    const bool has_voxel_data = std::any_of(history.begin(), history.end(), [](const auto& sample) {
        return std::isfinite(sample.voxel_leaf);
    });
    if (has_voxel_data && ImPlot::BeginPlot("PD scan voxel size", ImVec2(-1, 135))) {
        setup("m", true);
        ImPlot::PlotLine("Leaf", &first.frame, &first.voxel_leaf, count, 0, 0, stride);
        ImPlot::EndPlot();
    }
    if (has_voxel_data && ImPlot::BeginPlot("PD scan points", ImVec2(-1, 155))) {
        setup("Points", true);
        ImPlot::PlotLine("Probe", &first.frame, &first.probe_points, count, 0, 0, stride);
        ImPlot::PlotLine("Target", &first.frame, &first.target_points, count, 0, 0, stride);
        ImPlot::PlotLine("Sampled", &first.frame, &first.sampled_points, count, 0, 0, stride);
        ImPlot::EndPlot();
    }
    if (ImPlot::BeginPlot("Match ratio", ImVec2(-1, 135))) {
        setup("%", false);
        ImPlot::SetupAxisLimits(ImAxis_Y1, 0.0, 100.0, ImPlotCond_Always);
        ImPlot::PlotLine("Matched", &first.frame, &first.match_percent, count, 0, 0, stride);
        ImPlot::EndPlot();
    }
    if (ImPlot::BeginPlot("Residual P95", ImVec2(-1, 135))) {
        setup("Normalized", true);
        ImPlot::PlotLine("P2P", &first.frame, &first.p2p_p95, count, 0, 0, stride);
        ImPlot::PlotLine("NDT", &first.frame, &first.ndt_p95, count, 0, 0, stride);
        ImPlot::EndPlot();
    }
    if (ImPlot::BeginPlot("Frontend processing", ImVec2(-1, 135))) {
        setup("ms", true);
        ImPlot::PlotLine("Processing", &first.frame, &first.processing_ms, count, 0, 0, stride);
        ImPlot::EndPlot();
    }
}

}  // namespace

void FrontendRegistrationPanel::update(const FrontendRegistrationResult& result) {
    std::lock_guard<std::mutex> lock(mutex_);
    // Also tolerate a fresh frontend instance being connected to this panel.
    if (!history_.empty() && result.frame_id <= latest_.frame_id) history_.clear();
    latest_ = result;
    received_at_ = std::chrono::steady_clock::now();
    const auto& v = result.voxel;
    const double missing = FrontendRegistrationResult::kUnavailable;
    history_.push_back({static_cast<double>(result.frame_id), 100.0 * result.matchRatio(),
                        result.p2p_residual_p95, result.ndt_residual_p95, result.processing_time_ms,
                        v.leaf, v.probe_points ? static_cast<double>(v.probe_points) : missing,
                        v.target, v.probe_points ? static_cast<double>(result.down_points) : missing});
    if (history_.size() > kHistoryCapacity) history_.pop_front();
}

FrontendRegistrationPanel::Snapshot FrontendRegistrationPanel::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {latest_, {history_.begin(), history_.end()}, received_at_};
}

void FrontendRegistrationPanel::draw(bool* visible) {
    if (!*visible) return;
    const float screen_width = ImGui::GetIO().DisplaySize.x;
    ImGui::SetNextWindowPos(ImVec2(std::max(20.0f, screen_width - 580.0f), 40), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(560, 790), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Frontend Registration", visible)) {
        ImGui::End();
        return;
    }

    const auto state = snapshot();
    if (state.history.empty()) {
        ImGui::TextUnformatted("Waiting for frontend frames...");
        ImGui::TextDisabled("Start live sensors or play a rosbag to see registration results.");
        ImGui::End();
        return;
    }
    const auto& r = state.latest;
    const bool initialized = r.status == "initialized";
    const bool has_matches = r.valid && !initialized && r.matchedPoints() > 0;
    const bool nonfinite = r.p2p_nonfinite_count + r.ndt_nonfinite_count > 0;
    const bool unconverged = r.second_step_executed && !r.ieskf_converged;
    const bool healthy = has_matches && !nonfinite && !unconverged;
    const char* status = !r.valid ? "Data not ready"
                         : initialized ? "Map initialized (no registration yet)"
                         : !has_matches ? "No valid lidar matches"
                         : nonfinite ? "Non-finite residuals detected"
                         : unconverged ? "Iteration limit reached"
                         : "Registered";
    const ImVec4 color = healthy ? ImVec4(0.3f, 0.9f, 0.5f, 1.0f) : ImVec4(1.0f, 0.7f, 0.2f, 1.0f);
    ImGui::TextColored(color, "%s", status);
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - state.received_at).count();
    ImGui::Text("Frame: %llu   Last update: %.1f s ago", static_cast<unsigned long long>(r.frame_id), age);
    ImGui::Text("Scan end: %.6f s   Duration: %.3f ms", r.lidar_end_time,
                1000.0 * (r.lidar_end_time - r.lidar_begin_time));
    ImGui::Text("Frontend: %.3f ms   Points: %zu -> %zu", r.processing_time_ms, r.raw_points, r.down_points);
    if (r.voxel.probe_points) {
        ImGui::Text("PD voxel: %.4f -> %.4f m   Scale: %.2f m", r.voxel.probe_leaf, r.voxel.leaf, r.voxel.scale);
        ImGui::Text("Probe: %zu   Target: %.0f   Sampled: %zu", r.voxel.probe_points, r.voxel.target, r.down_points);
    }
    ImGui::Text("Matched: %zu / %zu", r.matchedPoints(), r.down_points);
    ImGui::SameLine();
    const double ratio = r.matchRatio();
    if (std::isfinite(ratio)) ImGui::Text("(%.1f%%)", 100.0 * ratio);
    else ImGui::TextDisabled("(N/A)");
    ImGui::Text("Stage: %s", r.lidar_diagnostic_stage.c_str());
    ImGui::Separator();

    if (ImGui::BeginTabBar("Frontend output tabs")) {
        if (ImGui::BeginTabItem("Registration")) {
            if (ImGui::BeginTable("Match counts", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                ImGui::TableSetupColumn("Stage");
                ImGui::TableSetupColumn("P2P points");
                ImGui::TableSetupColumn("NDT blocks");
                ImGui::TableHeadersRow();
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted("1 - Incremental");
                ImGui::TableNextColumn();
                ImGui::Text("%zu", r.p2p_first);
                ImGui::TableNextColumn();
                ImGui::Text("%zu", r.ndt_first);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted("2 - IESKF");
                ImGui::TableNextColumn();
                if (r.second_step_executed) ImGui::Text("%zu", r.p2p_second);
                else ImGui::TextDisabled("N/A");
                ImGui::TableNextColumn();
                if (r.second_step_executed) ImGui::Text("%zu", r.ndt_second);
                else ImGui::TextDisabled("N/A");
                ImGui::EndTable();
            }
            if (r.second_step_executed) {
                ImGui::Text("IESKF iterations: %zu   Converged: %s", r.ieskf_iterations_used,
                            r.ieskf_converged ? "yes" : "no");
            } else {
                ImGui::TextDisabled("IESKF: %s", initialized || !r.valid ? "not run" : "disabled");
            }
            ImGui::Spacing();
            ImGui::TextUnformatted("Final linearization residuals (normalized)");
            if (ImGui::BeginTable("Residuals", 5, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
                for (const char* title : {"Type", "Median", "P95", "Mean weight", "NaN/Inf"})
                    ImGui::TableSetupColumn(title);
                ImGui::TableHeadersRow();
                residualRow("P2P", r.p2p_residual_median, r.p2p_residual_p95, r.p2p_weight_mean,
                            r.p2p_nonfinite_count);
                residualRow("NDT", r.ndt_residual_median, r.ndt_residual_p95, r.ndt_weight_mean,
                            r.ndt_nonfinite_count);
                ImGui::EndTable();
            }
            ImGui::TextUnformatted("Information min eigenvalue:");
            ImGui::SameLine();
            scalar(r.information_min_eigenvalue, "%.6g");
            ImGui::TextDisabled("Unavailable values are N/A; residuals are not in meters.");
            ImGui::Spacing();
            ImGui::Text("IMU / KinImu input: %zu   Remaining: %zu", r.imu_input_num, r.imu_remaining_num);
            ImGui::TextWrapped("Current scan colors: P2P = orange, NDT = red, unused = white.");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Pose")) {
            ImGui::TextUnformatted("Frontend body pose in odometry/world coordinates");
            vectorRow("Position [m]", r.position);
            vectorRow("Roll / pitch / yaw [deg]", r.rpy_degrees);
            vectorRow("Velocity [m/s]", r.velocity);
            ImGui::Text("Frame motion: %.4f m   %.4f deg", r.frame_delta_translation, r.frame_delta_rotation);
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("History")) {
            drawHistory(state.history);
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
}

}  // namespace legkilo
