// This file is inspired by the design of https://github.com/koide3/glim (MIT License).
#include "viewer/viewer_slam_interface.h"

#include <glog/logging.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "glk/colormap.hpp"
#include "glk/io/image_io.hpp"
#include "glk/pointcloud_buffer.hpp"
#include "glk/primitives/primitives.hpp"
#include "glk/texture.hpp"
#include "glk/thin_lines.hpp"
#include "guik/camera/orbit_camera_control_xy.hpp"
#include "guik/progress_modal.hpp"
#include "guik/viewer/light_viewer.hpp"
#include "portable-file-dialogs.h"

#include "common/yaml_helper.hpp"
#include "viewer/viewer_modal/save_slam_result_modal.h"
#if LEGKILO_ROS_VERSION == 2
#include "viewer/rosbag_player.h"
#endif

namespace {

class AutoOrbitCameraControlXY : public guik::OrbitCameraControlXY {
   public:
    using guik::OrbitCameraControlXY::OrbitCameraControlXY;

    void advanceYaw(double delta) { theta = std::remainder(theta + delta, 2.0 * M_PI); }
};

}  // namespace

namespace legkilo {

namespace {

using CloudColors = std::vector<Eigen::Vector4f, Eigen::aligned_allocator<Eigen::Vector4f>>;

Eigen::Vector4f matchTypeColor(const LidarMatchType match_type) {
    switch (match_type) {
        case LidarMatchType::Point2Plane: return Eigen::Vector4f(1.0f, 0.5f, 0.0f, 1.0f);
        case LidarMatchType::Ndt: return Eigen::Vector4f(1.0f, 0.0f, 0.0f, 1.0f);
        case LidarMatchType::Unused:
        default: return Eigen::Vector4f(1.0f, 1.0f, 1.0f, 1.0f);
    }
}

CloudColors makeMatchColors(const ViewerSlamInterface::CloudVec& cloud, const LidarMatchTypesPtr& match_types) {
    CloudColors colors;
    colors.reserve(cloud.size());
    const bool has_match_types = match_types && match_types->size() == cloud.size();
    for (size_t i = 0; i < cloud.size(); ++i) {
        colors.emplace_back(matchTypeColor(has_match_types ? (*match_types)[i] : LidarMatchType::Unused));
    }
    return colors;
}

CloudColors makeHeightColors(const ViewerSlamInterface::CloudVec& cloud, const float alpha) {
    CloudColors colors;
    colors.reserve(cloud.size());
    if (cloud.empty()) return colors;

    static constexpr int kSkip = 10;
    static constexpr int kPctLoIdx = 5;
    static constexpr int kPctHiIdx = 95;

    std::vector<float> zs;
    zs.reserve(cloud.size() / kSkip + 1);
    for (size_t i = 0; i < cloud.size(); i += kSkip) { zs.push_back(cloud[i].z()); }

    std::sort(zs.begin(), zs.end());
    const size_t lo_idx = zs.size() * kPctLoIdx / 100;
    const size_t hi_idx = zs.size() * kPctHiIdx / 100;

    const float min_z = zs[lo_idx];
    const float max_z = zs[hi_idx];
    const float z_range = max_z - min_z;

    for (const auto& point : cloud) {
        const float ratio = z_range > 1e-3f ? (point.z() - min_z) / z_range : 0.5f;
        auto color = glk::colormapf(glk::COLORMAP::TURBO, ratio);
        color.w() = alpha;
        colors.emplace_back(color);
    }
    return colors;
}

}  // namespace

ViewerSlamInterface::ViewerSlamInterface(const std::string& config_path) {
    YamlHelper yaml_helper(config_path);
    request_slam_terminate_.store(false);

    draw_finished_submaps_ = true;
    draw_current_submap_ = true;
    draw_trajectory_ = true;
    draw_edges_ = true;
    follow_current_ = true;
    rotate_trajectory_ = false;
    max_submaps_display_ = -1;

    point_alpha_ = 0.4;
    point_size_ = 0.8;
    rotate_speed_deg_per_sec_ = 5.0f;
    result_save_path_ =
        std::string(ROOT_DIR) + "result/" + yaml_helper.get<std::string>("temp_result_save_folder", "temp") + "/";

    is_finished_drawable_update_ = false;
    is_current_keyframe_update_ = false;

    T_frontend_backend_.setIdentity();
    current_keyframe_.second = std::make_shared<CloudVec>();
    current_submap_poses_.first = -1;
}

ViewerSlamInterface::~ViewerSlamInterface() {
    this->stop();
    LOG(INFO) << "ViewerSlamInterface is destroyed";
}

void ViewerSlamInterface::workerLoop() {
    LOG(INFO) << "ViewerSlamInterface worker loop started";

    auto viewer = guik::LightViewer::instance(Eigen::Vector2i(2550, 1440));
    if (!viewer) {
        LOG(ERROR) << "Cannot create the SLAM viewer (check DISPLAY/OpenGL)";
        request_to_terminate_.store(true);
        kill_switch_.store(true);
        return;
    }
    viewer->enable_vsync();
    viewer->show_info_window();
    viewer->set_camera_control(std::make_shared<AutoOrbitCameraControlXY>());

    int bg_width = 0;
    int bg_height = 0;
    std::vector<unsigned char> bg_bytes;
    const std::string bg_path = std::string(ROOT_DIR) + "config/viewer_background.png";
    if (glk::load_image(bg_path, bg_width, bg_height, bg_bytes)) {
        viewer->set_bg_texture(std::make_shared<glk::Texture>(Eigen::Vector2i(bg_width, bg_height), GL_RGBA, GL_RGBA,
                                                              GL_UNSIGNED_BYTE, bg_bytes.data()));
    } else {
        LOG(WARNING) << "Failed to load viewer background image: " << bg_path;
    }

    viewer->shader_setting().set_point_shape_circle();

    viewer->register_ui_callback("Menu", [this]() { this->menuCallback(); });
    viewer->register_ui_callback("Display Panel", [this]() { this->displayPanelCallback(); });
    viewer->register_ui_callback("Display Layers", [this]() { this->displayLayersCallback(); });
    viewer->register_ui_callback("Rosbag Playback", [this]() { this->rosbagPanelCallback(); });
    viewer->register_ui_callback("Frontend Registration", [this]() {
        frontend_registration_panel_.draw(&show_frontend_registration_);
    });
    viewer->register_ui_callback("Run Modal", [this]() { this->runModal(); });
    viewer->register_ui_callback("Single Submap", [this]() { this->singleSubmapPanelCallback(); });

    // An offscreen canvas embedded in our own ImGui window keeps both camera
    // controls and layer filters independent from the main map.
    single_submap_view_ = std::make_shared<guik::LightViewerContext>("single_submap_canvas");
    if (!single_submap_view_->init_canvas(Eigen::Vector2i(520, 330))) {
        LOG(ERROR) << "Failed to initialize single-submap canvas";
        single_submap_view_.reset();
    } else {
        single_submap_view_->set_clear_color(Eigen::Vector4f(0.055f, 0.065f, 0.08f, 1.0f));
        single_submap_view_->set_colormap(glk::COLORMAP::TURBO);
        single_submap_view_->disable_xy_grid();
        // This bundled Iridescence version does not serialize enum-valued
        // shader parameters; use integer uniforms and a constant pixel offset.
        single_submap_view_->shader_setting().add("point_scale_mode", 0).add("point_shape_mode", 1);
        single_submap_view_->register_drawable_filter("local_layers", [this](const std::string& name) {
            if (name == "origin" && !single_submap_axes_) return false;
            if (name == "keyframes" && !single_submap_keyframes_) return false;
            return true;
        });
    }

    viewer->register_drawable_filter("filter", [this](const std::string& name) {
        const auto starts_with = [](const std::string& name, const std::string& pattern) {
            return name.size() < pattern.size() ? false : std::equal(pattern.begin(), pattern.end(), name.begin());
        };

        if (starts_with(name, "finished_submap_")) {
            if (!draw_finished_submaps_) return false;
            // Keep GPU buffers and only filter drawing: restoring 'all' works
            // immediately, including while playback is paused.
            if (max_submaps_display_ >= 0) {
                auto visible_begin = finished_submaps_.end();
                for (int n = 0; n < max_submaps_display_ && visible_begin != finished_submaps_.begin(); ++n)
                    --visible_begin;
                if (visible_begin == finished_submaps_.end()) return false;
                const auto id = std::stoll(name.substr(std::string("finished_submap_").size()));
                if (id < visible_begin->first) return false;
            }
        }

        if (!draw_current_submap_ && starts_with(name, "current_pointcloud")) { return false; }

        if (!draw_trajectory_ && starts_with(name, "current_traj")) { return false; }

        if (!draw_trajectory_ && starts_with(name, "finished_traj")) { return false; }

        if (!draw_edges_ && starts_with(name, "finished_edges")) { return false; }
        if (!draw_graph_nodes_ && name == "graph_nodes") return false;
        if (!draw_graph_axes_ && starts_with(name, "finished_coord_")) return false;
        if (!draw_current_axes_ && name == "current_coord") return false;
        if (!draw_keyframes_ && name == "keyframe_nodes") return false;
        if (!draw_keyframe_axes_ && name == "keyframe_axes") return false;
        if (!draw_odometry_edges_ && name == "odometry_edges") return false;

        return true;
    });

    save_slam_result_modal_ = std::make_unique<SaveSLAMResultModal>();

    auto last_camera_update_time = std::chrono::steady_clock::now();
    while (!kill_switch_.load()) {
#if LEGKILO_ROS_VERSION == 2
        bag_playback_paused_.store(bag_player_ && bag_player_->snapshot().state == RosbagPlayer::State::Paused);
#endif
        const auto now = std::chrono::steady_clock::now();
        const double delta_seconds = std::chrono::duration<double>(now - last_camera_update_time).count();
        last_camera_update_time = now;
        this->updateCamera(delta_seconds);

        if (!viewer->spin_once()) {
            request_to_terminate_.store(true);
            kill_switch_.store(true);
            break;
        }

        std::lock_guard<std::mutex> lock(task_mutex_);
        for (const auto& func : task_deque_) { func(); }
        task_deque_.clear();
    }

    save_slam_result_modal_.reset();
    bag_playback_paused_.store(false);
    single_submap_view_.reset();
#if LEGKILO_ROS_VERSION == 2
    if (bag_player_) bag_player_->pause();
    bag_folder_dialog_.reset();
    bag_file_dialog_.reset();
#endif

    guik::LightViewer::destroy();
}

void ViewerSlamInterface::menuCallback() {
    bool request_to_quit = false;
    bool request_stop_slam = false;
    bool request_save_result = false;

    if (ImGui::BeginMainMenuBar()) {
        if (ImGui::BeginMenu("File")) {
            if (ImGui::MenuItem("Close Viewer")) { request_to_quit = true; }

            if (ImGui::MenuItem("Stop SLAM")) { request_stop_slam = true; }

            if (ImGui::MenuItem("Save Result")) { request_save_result = true; }

            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("View")) {
            ImGui::MenuItem("Display Layers", nullptr, &show_display_layers_);
            ImGui::MenuItem("Rosbag Playback", nullptr, &show_rosbag_panel_);
            ImGui::MenuItem("Frontend Registration", nullptr, &show_frontend_registration_);
            ImGui::MenuItem("Single Submap", nullptr, &show_single_submap_);
            ImGui::EndMenu();
        }

        ImGui::EndMainMenuBar();
    }

    if (request_to_quit) {
        if (pfd::message("Close Viewer", "Are you sure you want to close the viewer?").result() == pfd::button::ok) {
            this->stop();
        }
    }

    if (request_stop_slam) {
        if (pfd::message("Stop SLAM", "Are you sure you want to stop the SLAM?").result() == pfd::button::ok) {
            this->requestSLAMTerminate();
        }
    }

    if (request_save_result) {
        if (pfd::message("Save Result", "Are you sure you want to save mapping result and stop the SLAM?").result() ==
            pfd::button::ok) {
            this->requestSLAMTerminate();
            save_slam_result_modal_->setInputPath(result_save_path_);
            save_slam_result_modal_->RequestToSave();
        }
    }
}

void ViewerSlamInterface::runModal() {
    bool save_flag = save_slam_result_modal_->run();
    if (save_flag) LOG(INFO) << "Save SLAM Result Success";
}

void ViewerSlamInterface::displayPanelCallback() {
    ImGui::SetNextWindowPos(ImVec2(20, 40), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Selection", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) { 
        ImGui::End();   // 窗口折叠时也必须调用 End()
        return; 
    }

    const auto show_note = [](const std::string& text) {
        if (ImGui::IsItemHovered()) {
            ImGui::BeginTooltip();
            ImGui::Text("%s", text.c_str());
            ImGui::EndTooltip();
        }
        return false;
    };

    ImGui::Checkbox("Follow", &follow_current_);
    show_note("Camera follows the current pose.");

    if (ImGui::Checkbox("Rotate", &rotate_trajectory_) && rotate_trajectory_) {
        auto viewer = guik::LightViewer::instance();
        if (!std::dynamic_pointer_cast<AutoOrbitCameraControlXY>(viewer->get_camera_control())) {
            viewer->set_camera_control(std::make_shared<AutoOrbitCameraControlXY>());
        }
    }
    show_note("Camera orbits around the current target.");

    ImGui::SameLine();
    ImGui::SetNextItemWidth(140.0f);
    if (ImGui::DragFloat("Rotate speed", &rotate_speed_deg_per_sec_, 5.0f, 0.0f, 45.0f, "%.1f deg/s")) {
        rotate_speed_deg_per_sec_ = std::max(0.0f, rotate_speed_deg_per_sec_);
    }
    show_note("Camera orbit speed.");

    ImGui::End();
}

void ViewerSlamInterface::displayLayersCallback() {
    if (!show_display_layers_) return;
    ImGui::SetNextWindowPos(ImVec2(20, 190), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(310, 0), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Display Layers", &show_display_layers_, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Checkbox("Submap clouds", &draw_finished_submaps_);
        ImGui::Checkbox("Current scan", &draw_current_submap_);
        ImGui::Checkbox("Trajectory", &draw_trajectory_);
        ImGui::Separator();
        ImGui::Checkbox("Graph nodes (cyan)", &draw_graph_nodes_);
        ImGui::Checkbox("Submap axes", &draw_graph_axes_);
        ImGui::Checkbox("Keyframe positions (yellow)", &draw_keyframes_);
        ImGui::Checkbox("Keyframe axes", &draw_keyframe_axes_);
        ImGui::Checkbox("Current pose axes", &draw_current_axes_);
        ImGui::Checkbox("Odometry edges (gray)", &draw_odometry_edges_);
        ImGui::Checkbox("Loop edges (red)", &draw_edges_);
        ImGui::Separator();
        ImGui::SetNextItemWidth(130.0f);
        ImGui::SliderInt("Recent submaps", &max_submaps_display_, -1, 500);
        ImGui::TextDisabled("-1: all clouds, 0: hide clouds");
        size_t keyframes = 0;
        for (const auto& [id, submap] : finished_submaps_) keyframes += std::get<1>(submap).size();
        if (finished_submaps_.count(current_submap_poses_.first) == 0) keyframes += current_keyframe_poses_.size();
        ImGui::Text("Nodes: %zu  Keyframes: %zu  Loops: %zu", finished_submaps_.size(), keyframes,
                    finished_edges_.size());
    }
    ImGui::End();
}

void ViewerSlamInterface::fitSingleSubmapCamera() {
    if (!single_submap_view_) return;
    const auto found = submap_display_info_.find(single_submap_id_);
    if (found == submap_display_info_.end() || found->second.bounds.isEmpty()) return;
    const auto& bounds = found->second.bounds;
    single_submap_view_->use_orbit_camera_control(std::max(2.0f, bounds.diagonal().norm() * 2.0f));
    single_submap_view_->lookat(bounds.center());
}

void ViewerSlamInterface::singleSubmapPanelCallback() {
    if (!show_single_submap_) return;
    const auto display_size = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos(ImVec2(std::max(350.0f, display_size.x - 1160.0f), 40), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(560, 490), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSizeConstraints(ImVec2(400, 340), ImVec2(1600, 1200));
    if (!ImGui::Begin("Single Submap", &show_single_submap_)) {
        ImGui::End();
        return;
    }
    if (!single_submap_view_) {
        ImGui::TextUnformatted("Single-submap canvas is unavailable.");
        ImGui::End();
        return;
    }
    if (finished_submaps_.empty()) {
        ImGui::TextUnformatted("Waiting for the first finished submap...");
        ImGui::TextDisabled("A completed submap will appear here automatically.");
        ImGui::End();
        return;
    }
    if (single_submap_follow_latest_) single_submap_id_ = finished_submaps_.rbegin()->first;
    if (finished_submaps_.count(single_submap_id_) == 0) single_submap_id_ = finished_submaps_.begin()->first;
    auto selected = finished_submaps_.find(single_submap_id_);
    char label[64];
    std::snprintf(label, sizeof(label), "Submap %lld", static_cast<long long>(single_submap_id_));
    ImGui::SetNextItemWidth(170);
    if (ImGui::BeginCombo("##single_submap_id", label)) {
        for (const auto& [id, submap] : finished_submaps_) {
            std::snprintf(label, sizeof(label), "Submap %lld", static_cast<long long>(id));
            if (ImGui::Selectable(label, id == single_submap_id_)) {
                single_submap_id_ = id;
                single_submap_follow_latest_ = false;
            }
        }
        ImGui::EndCombo();
        selected = finished_submaps_.find(single_submap_id_);
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(selected == finished_submaps_.begin());
    if (ImGui::Button("Previous")) {
        --selected;
        single_submap_id_ = selected->first;
        single_submap_follow_latest_ = false;
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(std::next(selected) == finished_submaps_.end());
    if (ImGui::Button("Next")) {
        ++selected;
        single_submap_id_ = selected->first;
        single_submap_follow_latest_ = false;
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Fit view")) fitSingleSubmapCamera();
    ImGui::Checkbox("Follow latest", &single_submap_follow_latest_);
    ImGui::SameLine();
    ImGui::Checkbox("Local axes", &single_submap_axes_);
    ImGui::SameLine();
    ImGui::Checkbox("Keyframes", &single_submap_keyframes_);
    ImGui::SetNextItemWidth(130);
    ImGui::SliderFloat("Point size", &single_submap_point_size_, 1.0f, 6.0f, "%.1f px");

    if (single_submap_loaded_id_ != single_submap_id_) {
        const auto drawable = guik::LightViewer::instance()->find_drawable("finished_submap_" + std::to_string(single_submap_id_));
        if (drawable.second) {
            // Share only the immutable GPU geometry. A fresh shader has identity
            // model transform: this viewport always shows submap-local points.
            single_submap_view_->update_drawable("cloud", drawable.second,
                guik::Rainbow().set_alpha(1.0f).add("point_scale_mode", 0).set_point_size(0.0f)
                               .set_point_size_offset(single_submap_point_size_));
            single_submap_view_->update_drawable("origin", glk::Primitives::coordinate_system(), guik::VertexColor());
            const auto& keyframes = std::get<1>(selected->second);
            CloudVec positions;
            if (!keyframes.empty()) {
                const Pose inverse_origin = keyframes.front().inverse();
                for (const auto& pose : keyframes)
                    positions.push_back((inverse_origin * pose).translation().cast<float>());
            }
            if (positions.empty()) single_submap_view_->remove_drawable("keyframes");
            else single_submap_view_->update_drawable("keyframes", std::make_shared<glk::PointCloudBuffer>(positions),
                        guik::FlatColor(1.0f, 0.85f, 0.1f).add("point_scale_mode", 0)
                            .set_point_size(0.0f).set_point_size_offset(6.0f));
            const auto info = submap_display_info_.find(single_submap_id_);
            if (info != submap_display_info_.end() && !info->second.bounds.isEmpty()) {
                const auto& bounds = info->second.bounds;
                single_submap_view_->set_rainbow_range(Eigen::Vector2f(bounds.min().z(), std::max(bounds.min().z() + 0.1f, bounds.max().z())));
            }
            single_submap_loaded_id_ = single_submap_id_;
            fitSingleSubmapCamera();
        }
    }
    const auto info = submap_display_info_.find(single_submap_id_);
    ImGui::Text("ID: %lld   Points: %zu   Keyframes: %zu", static_cast<long long>(single_submap_id_),
                info == submap_display_info_.end() ? 0 : info->second.point_count, std::get<1>(selected->second).size());
    ImGui::TextDisabled("Local frame | Left: orbit  Right: pan  Wheel: zoom");
    ImGui::Separator();
    if (single_submap_loaded_id_ != single_submap_id_) {
        ImGui::TextUnformatted("Waiting for submap cloud upload...");
        ImGui::End();
        return;
    }
    const auto available = ImGui::GetContentRegionAvail();
    const Eigen::Vector2i canvas_size(std::max(1, static_cast<int>(available.x)), std::max(1, static_cast<int>(available.y)));
    if (single_submap_view_->canvas_size() != canvas_size) single_submap_view_->set_size(canvas_size);
    single_submap_view_->find_drawable("cloud").first->set_point_size_offset(single_submap_point_size_);
    // Capture mouse input with an item so dragging the cloud cannot drag this
    // window or change the main map's camera.
    const ImVec2 min = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##single_submap_canvas", ImVec2(canvas_size.x(), canvas_size.y()),
                          ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonMiddle | ImGuiButtonFlags_MouseButtonRight);
    const bool active = ImGui::IsItemActive();
    if (ImGui::IsItemHovered() || active || single_submap_mouse_active_) single_submap_view_->get_canvas().mouse_control();
    single_submap_mouse_active_ = active;
    single_submap_view_->draw_gl();
    ImGui::GetWindowDrawList()->AddImage(reinterpret_cast<void*>(static_cast<intptr_t>(single_submap_view_->color_buffer().id())),
        min, ImVec2(min.x + canvas_size.x(), min.y + canvas_size.y()), ImVec2(0, 1), ImVec2(1, 0));
    ImGui::End();
}

#if LEGKILO_ROS_VERSION == 2
void ViewerSlamInterface::setBagPlayer(std::shared_ptr<RosbagPlayer> player) {
    invoke([this, player = std::move(player)] { bag_player_ = player; });
}
#endif

void ViewerSlamInterface::rosbagPanelCallback() {
    if (!show_rosbag_panel_) return;
    ImGui::SetNextWindowPos(ImVec2(350, 40), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(480, 0), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Rosbag Playback", &show_rosbag_panel_, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::End();
        return;
    }
#if LEGKILO_ROS_VERSION == 2
    if (!bag_player_) {
        ImGui::TextUnformatted("Waiting for ROS2 initialization...");
        ImGui::End();
        return;
    }
    // File dialogs are polled so opening a system chooser never blocks rendering.
    if (bag_folder_dialog_ && bag_folder_dialog_->ready(0)) {
        const auto path = bag_folder_dialog_->result();
        if (!path.empty()) std::snprintf(bag_path_.data(), bag_path_.size(), "%s", path.c_str());
        bag_folder_dialog_.reset();
    }
    if (bag_file_dialog_ && bag_file_dialog_->ready(0)) {
        const auto paths = bag_file_dialog_->result();
        if (!paths.empty()) std::snprintf(bag_path_.data(), bag_path_.size(), "%s", paths.front().c_str());
        bag_file_dialog_.reset();
    }
    const auto state = bag_player_->snapshot();
    const bool paused = state.state == RosbagPlayer::State::Paused;
    const bool active = RosbagPlayer::isActive(state.state);
    ImGui::PushItemWidth(440.0f);
    ImGui::BeginDisabled(!state.can_load);
    ImGui::InputText("##bag_path", bag_path_.data(), bag_path_.size());
    const bool choosing = bag_folder_dialog_ || bag_file_dialog_;
    ImGui::BeginDisabled(choosing);
    if (ImGui::Button("Choose folder"))
        bag_folder_dialog_ = std::make_unique<pfd::select_folder>("Select rosbag2 recording", "");
    ImGui::SameLine();
    if (ImGui::Button("Choose file"))
        bag_file_dialog_ = std::make_unique<pfd::open_file>("Select rosbag2 recording", "",
            std::vector<std::string>{"ROS2 bags", "metadata.yaml *.db3 *.mcap", "All files", "*"});
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(bag_path_[0] == '\0' || choosing);
    if (ImGui::Button("Load")) bag_player_->load(bag_path_.data());
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    ImGui::Text("Status: %s", RosbagPlayer::stateName(state.state));
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 440.0f);
    ImGui::TextWrapped("%s", state.detail.c_str());
    if (!state.can_load && state.published_messages > 0)
        ImGui::TextDisabled("Restart SLAM to load/replay another recording.");
    ImGui::PopTextWrapPos();
    const float progress = state.duration > 0 ? static_cast<float>(state.position / state.duration) : 0.0f;
    char time[96];
    std::snprintf(time, sizeof(time), "%.3f / %.3f s", state.position, state.duration);
    ImGui::ProgressBar(std::clamp(progress, 0.0f, 1.0f), ImVec2(440, 0), time);
    ImGui::BeginDisabled(!paused && !active);
    if (ImGui::Button(active ? "Pause" : "Play", ImVec2(105, 0))) {
        if (active) bag_player_->pause();
        else bag_player_->play();
    }
    ImGui::SameLine();
    if (ImGui::Button("Slower / 2")) bag_player_->setRate(state.rate / 2.0);
    ImGui::SameLine();
    if (ImGui::Button("Faster x 2")) bag_player_->setRate(state.rate * 2.0);
    ImGui::SameLine();
    if (ImGui::Button("1x")) bag_player_->setRate(1.0);
    ImGui::SetNextItemWidth(160);
    float rate = static_cast<float>(state.rate);
    if (ImGui::DragFloat("Playback rate", &rate, 0.05f, 0.05f, 16.0f, "%.2fx", ImGuiSliderFlags_AlwaysClamp))
        bag_player_->setRate(rate);
    ImGui::EndDisabled();
    ImGui::Separator();
    ImGui::BeginDisabled(!paused);
    ImGui::TextUnformatted("Play an interval, then pause (recorded time)");
    if (ImGui::Button("+1 s")) bag_player_->stepSeconds(1.0);
    ImGui::SameLine();
    if (ImGui::Button("+2 s")) bag_player_->stepSeconds(2.0);
    ImGui::SetNextItemWidth(150);
    ImGui::InputDouble("Seconds", &bag_step_seconds_, 0.1, 1.0, "%.3f");
    bag_step_seconds_ = std::clamp(std::isfinite(bag_step_seconds_) ? bag_step_seconds_ : 1.0, 0.001, 86400.0);
    ImGui::SameLine();
    if (ImGui::Button("Play interval")) bag_player_->stepSeconds(bag_step_seconds_);
    ImGui::Separator();
    if (ImGui::BeginCombo("Lidar topic", state.lidar_topic.empty() ? "No supported lidar topic" : state.lidar_topic.c_str())) {
        for (const auto& topic : state.lidar_topics) {
            if (ImGui::Selectable(topic.c_str(), topic == state.lidar_topic)) bag_player_->setLidarTopic(topic);
        }
        ImGui::EndCombo();
    }
    ImGui::BeginDisabled(state.lidar_topic.empty());
    if (ImGui::Button("Next lidar frame")) bag_player_->stepFrames(1);
    ImGui::SetNextItemWidth(150);
    ImGui::InputInt("Frames", &bag_step_frames_);
    bag_step_frames_ = std::clamp(bag_step_frames_, 1, 100000);
    ImGui::SameLine();
    if (ImGui::Button("Play frames")) bag_player_->stepFrames(static_cast<uint64_t>(bag_step_frames_));
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    ImGui::Text("Published: %llu messages / %llu lidar frames",
                static_cast<unsigned long long>(state.published_messages),
                static_cast<unsigned long long>(state.published_frames));
    ImGui::TextDisabled("Frame steps include IMU/other topics up to the next lidar.");
    if (!state.warning.empty() && ImGui::TreeNode("Skipped topics")) {
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 420.0f);
        ImGui::TextWrapped("%s", state.warning.c_str());
        ImGui::PopTextWrapPos();
        ImGui::TreePop();
    }
    ImGui::PopItemWidth();
#else
    ImGui::TextUnformatted("Integrated bag playback is available in the ROS2 build.");
#endif
    ImGui::End();
}

void ViewerSlamInterface::updateCamera(double delta_seconds) {
    if (!rotate_trajectory_) return;

    auto viewer = guik::LightViewer::instance();
    auto orbit_camera = std::dynamic_pointer_cast<AutoOrbitCameraControlXY>(viewer->get_camera_control());
    if (!orbit_camera) return;
    orbit_camera->advanceYaw(static_cast<double>(rotate_speed_deg_per_sec_) * M_PI / 180.0 * delta_seconds);
}

void ViewerSlamInterface::updateFrontendRegistration(const FrontendRegistrationResult& result) {
    if (!kill_switch_.load()) frontend_registration_panel_.update(result);
}

void ViewerSlamInterface::insertFinishedSubmap(NodeType id, SubmapPosesCloud submap_pose_cloud) {
    this->invoke([this, id, submap_pose_cloud]() {
        std::lock_guard<std::mutex> lock(mutex_full_);
        if (finished_submaps_.find(id) != finished_submaps_.end()) return;
        finished_submaps_.insert({id, submap_pose_cloud});
        this->updateTransformFrontend2Backend();

        is_finished_drawable_update_ = true;
        is_pose_drawable_update_ = true;
    });
}

void ViewerSlamInterface::insertCurrentKeyframe(NodeType id, const Pose& pose, CloudVecPtr keyframe_cloud,
                                                LidarMatchTypesPtr match_types, bool is_keyframe) {
    this->invoke([this, id, pose, keyframe_cloud, match_types, is_keyframe]() {
        std::lock_guard<std::mutex> lock(mutex_full_);
        if (current_submap_poses_.first != id) {
            current_submap_poses_ = {id, {}};
            current_keyframe_poses_.clear();
        }
        current_submap_poses_.second.emplace_back(pose);
        if (is_keyframe) {
            current_keyframe_poses_.push_back(pose);
            is_pose_drawable_update_ = true;
        }
        current_keyframe_ = {pose, keyframe_cloud};
        current_keyframe_match_types_ = match_types;
        is_current_keyframe_update_ = true;
    });
}

void ViewerSlamInterface::insertEdge(NodeType id1, NodeType id2) {
    this->invoke([this, id1, id2]() {
        std::lock_guard<std::mutex> lock(mutex_full_);
        if (finished_edges_.find(EdgePair(id1, id2)) != finished_edges_.end()) return;
        finished_edges_.insert(EdgePair(id1, id2));
        is_finished_drawable_update_ = true;
        is_pose_drawable_update_ = true;
    });
}

void ViewerSlamInterface::updateFinishedSubmapPose(IDPosesPtr submap_poses) {
    this->invoke([this, submap_poses]() {
        std::lock_guard<std::mutex> lock(mutex_full_);
        for (const auto& [id, new_pose] : *submap_poses) {
            if (finished_submaps_.find(id) == finished_submaps_.end()) continue;
            std::get<0>(finished_submaps_[id]) = new_pose;
        }
        this->updateTransformFrontend2Backend();
        is_finished_drawable_update_ = true;
        is_pose_drawable_update_ = true;
        is_current_keyframe_update_ = true;
    });
}

void ViewerSlamInterface::updateTransformFrontend2Backend() {
    if (finished_submaps_.empty()) return;
    const auto& [last_submap_id, last_submap_pose_cloud] = *finished_submaps_.rbegin();
    const auto& [last_submap_pose, last_keyframe_poses, last_cloud] = last_submap_pose_cloud;
    if (last_keyframe_poses.empty()) return;
    T_frontend_backend_ = last_submap_pose * last_keyframe_poses.front().inverse();
}

void ViewerSlamInterface::refreshDrawables() {
    this->invoke([this]() {
        std::lock_guard<std::mutex> lock(mutex_full_);
        auto viewer = guik::LightViewer::instance();

        // finished
        if (is_finished_drawable_update_) {
            traj_finished_.clear();

            for (auto& [id, submap_pose_cloud] : finished_submaps_) {
                auto& [submap_pose, keyframe_poses, cloud] = submap_pose_cloud;

                // pointcloud drawable
                auto drawable = viewer->find_drawable("finished_submap_" + std::to_string(id));
                if (drawable.first) {
                    // Update transform for existing drawable
                    drawable.first->set_model_matrix(submap_pose);
                } else if (cloud && !cloud->empty()) {
                    auto& info = submap_display_info_[id];
                    info.point_count = cloud->size();
                    for (const auto& point : *cloud) {
                        if (point.allFinite()) info.bounds.extend(point);
                    }
                    auto pointcloud_drawable = std::make_shared<glk::PointCloudBuffer>(*cloud);
                    pointcloud_drawable->add_color(makeHeightColors(*cloud, point_alpha_));
                    auto shader_setting = guik::VertexColor(submap_pose.cast<float>())
                                              .set_alpha(point_alpha_)
                                              .set_point_scale(point_size_)
                                              .add("point_scale_mode", 1).set_point_size(0.025f).set_point_size_offset(0.0f);
                    viewer->update_drawable("finished_submap_" + std::to_string(id), pointcloud_drawable,
                                            shader_setting);
                }
                // Release CPU buffer to save memory 
                if (cloud) cloud.reset();

                // origin drawable
                viewer->update_drawable(
                    "finished_coord_" + std::to_string(id), glk::Primitives::coordinate_system(),
                    guik::VertexColor(submap_pose.cast<float>() * Eigen::UniformScaling<float>(1.0f)));

                // traj
                if (keyframe_poses.empty()) continue;
                for (const auto& keyframe_pose : keyframe_poses) {
                    Eigen::Isometry3d pose = submap_pose * keyframe_poses.front().inverse() * keyframe_pose;
                    traj_finished_.emplace_back(pose.translation().cast<float>());
                }
            }
            // traj drawable
            auto traj_finished_drawable = std::make_shared<glk::ThinLines>(traj_finished_, true);
            traj_finished_drawable->set_line_width(4.0f);
            viewer->update_drawable("finished_traj", traj_finished_drawable, guik::FlatWhite());

            // edge drawable
            std::vector<Eigen::Vector3f> edge_vec;
            for (const auto& edge : finished_edges_) {
                if (finished_submaps_.find(edge.first()) == finished_submaps_.end() ||
                    finished_submaps_.find(edge.second()) == finished_submaps_.end())
                    continue;
                edge_vec.emplace_back(std::get<0>(finished_submaps_[edge.first()]).translation().cast<float>());
                edge_vec.emplace_back(std::get<0>(finished_submaps_[edge.second()]).translation().cast<float>());
            }
            auto edge_drawable = std::make_shared<glk::ThinLines>(edge_vec, false);
            edge_drawable->set_line_width(4.0f);
            viewer->update_drawable("finished_edges", edge_drawable, guik::FlatRed());

            is_finished_drawable_update_ = false;
        }

        // current
        if (is_current_keyframe_update_ && current_keyframe_.second && !current_keyframe_.second->empty()) {
            std::vector<Eigen::Vector3f> traj_current;
            for (const auto& keyframe_pose : current_submap_poses_.second) {
                auto update_pose = T_frontend_backend_ * keyframe_pose;
                traj_current.emplace_back(update_pose.translation().cast<float>());
            }

            auto traj_current_drawable = std::make_shared<glk::ThinLines>(traj_current, true);
            traj_current_drawable->set_line_width(5.0f);
            viewer->update_drawable("current_traj", traj_current_drawable, guik::FlatBlue());

            Pose current_pose = T_frontend_backend_ * current_keyframe_.first;
            viewer->update_drawable("current_coord", glk::Primitives::coordinate_system(),
                                    guik::VertexColor(current_pose.cast<float>() * Eigen::UniformScaling<float>(1.0f)));

            auto pointcloud_drawable = std::make_shared<glk::PointCloudBuffer>(*current_keyframe_.second);
            auto colors = makeMatchColors(*current_keyframe_.second, current_keyframe_match_types_);
            pointcloud_drawable->add_color(colors);
            auto shader_setting = guik::VertexColor(current_pose.cast<float>()).set_alpha(1.0).set_point_scale(2.0f)
                                      .add("point_scale_mode", 1).set_point_size(0.025f).set_point_size_offset(0.0f);

            viewer->update_drawable("current_pointcloud", pointcloud_drawable, shader_setting);

            if (follow_current_ || rotate_trajectory_) { viewer->lookat(current_pose.translation().cast<float>()); }

            is_current_keyframe_update_ = false;
        }
        if (is_pose_drawable_update_) {
            updatePoseDrawables();
            is_pose_drawable_update_ = false;
        }
    });
}

void ViewerSlamInterface::updatePoseDrawables() {
    auto viewer = guik::LightViewer::instance();
    CloudVec graph_nodes, keyframe_nodes, keyframe_axes, odometry_edges;
    CloudColors axis_colors;
    const auto add_keyframe = [&](const Pose& pose) {
        const Eigen::Vector3f origin = pose.translation().cast<float>();
        keyframe_nodes.push_back(origin);
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector4f color(0, 0, 0, 1);
            color[axis] = 1.0f;
            keyframe_axes.push_back(origin);
            keyframe_axes.push_back(origin + 0.25f * pose.linear().col(axis).cast<float>());
            axis_colors.push_back(color);
            axis_colors.push_back(color);
        }
    };
    for (const auto& [id, submap] : finished_submaps_) {
        const auto& [pose, keyframes, cloud] = submap;
        graph_nodes.push_back(pose.translation().cast<float>());
        if (keyframes.empty()) continue;
        const Pose correction = pose * keyframes.front().inverse();
        for (const auto& keyframe : keyframes) add_keyframe(correction * keyframe);
    }
    if (finished_submaps_.count(current_submap_poses_.first) == 0) {
        for (const auto& keyframe : current_keyframe_poses_) add_keyframe(T_frontend_backend_ * keyframe);
    }
    for (size_t i = 1; i < graph_nodes.size(); ++i) {
        odometry_edges.push_back(graph_nodes[i - 1]);
        odometry_edges.push_back(graph_nodes[i]);
        if (i > 1) {
            odometry_edges.push_back(graph_nodes[i - 2]);
            odometry_edges.push_back(graph_nodes[i]);
        }
    }
    const auto points = [&](const std::string& name, const CloudVec& vertices, const guik::ShaderSetting& setting) {
        if (vertices.empty()) viewer->remove_drawable(name);
        else viewer->update_drawable(name, std::make_shared<glk::PointCloudBuffer>(vertices), setting);
    };
    points("graph_nodes", graph_nodes, guik::FlatColor(0.0f, 0.9f, 1.0f).add("point_scale_mode", 0)
                                         .set_point_size(0.0f).set_point_size_offset(12.0f));
    points("keyframe_nodes", keyframe_nodes, guik::FlatColor(1.0f, 0.85f, 0.1f).add("point_scale_mode", 0)
                                             .set_point_size(0.0f).set_point_size_offset(6.0f));
    if (keyframe_axes.empty()) viewer->remove_drawable("keyframe_axes");
    else viewer->update_drawable("keyframe_axes", std::make_shared<glk::ThinLines>(keyframe_axes, axis_colors),
                                 guik::VertexColor());
    if (odometry_edges.empty()) viewer->remove_drawable("odometry_edges");
    else viewer->update_drawable("odometry_edges", std::make_shared<glk::ThinLines>(odometry_edges), guik::FlatGray());
}

}  // namespace legkilo
