// SPDX-License-Identifier: MIT
// @file viewer_slam_interface.h
// @brief SLAM viewer interface.
// @author Ou Guangjun
// @created 2026-02-07
// @maintainer ouguangjun98@gmail.com
// This file is inspired by the design of https://github.com/koide3/glim (MIT License).

#pragma once

#include "viewer/viewer_base.h"

#include <array>
#include <map>
#include <memory>
#include <unordered_set>

#include "common/math_utils.hpp"
#include "common/pcl_types.h"
#include "viewer/frontend_registration_panel.h"

namespace guik {
class ProgressModal;
class LightViewerContext;
}
namespace pfd {
class select_folder;
class open_file;
}

namespace legkilo {
class SaveSLAMResultModal;
class RosbagPlayer;
}

namespace legkilo {

class ViewerSlamInterface : public ViewerBase {
   public:
    using NodeType = int64_t;
    using Pose = Eigen::Isometry3d;
    using IDPoses = std::vector<std::pair<NodeType, Pose>>;
    using IDPosesPtr = std::shared_ptr<IDPoses>;
    using CloudVec = std::vector<Eigen::Vector3f>;
    using CloudVecPtr = std::shared_ptr<CloudVec>;
    using KeyframePoses = std::vector<Pose, Eigen::aligned_allocator<Pose>>;  // from frontend
    using SubmapPosesCloud = std::tuple<Pose, KeyframePoses, CloudVecPtr>;    // <submap pose, frontend keyframe poses,
                                                                              // cloud>, submap pose from backend
    using EdgePair = UnorderedIntPairKey;

    ViewerSlamInterface(const std::string& config_path);

    ~ViewerSlamInterface();

    void insertFinishedSubmap(NodeType id, SubmapPosesCloud submap_pose_cloud);

    void insertCurrentKeyframe(NodeType id, const Pose& pose, CloudVecPtr keyframe_cloud,
                               LidarMatchTypesPtr match_types = nullptr, bool is_keyframe = true);

#if LEGKILO_ROS_VERSION == 2
    void setBagPlayer(std::shared_ptr<RosbagPlayer> player);
#endif

    void insertEdge(NodeType id1, NodeType id2);

    void updateFinishedSubmapPose(IDPosesPtr submap_poses);

    void refreshDrawables();

    void updateFrontendRegistration(const FrontendRegistrationResult& result);

    bool consumeSLAMTerminateRequest() { return request_slam_terminate_.exchange(false); }
    virtual bool isBagPlaybackPaused() const { return bag_playback_paused_.load(); }

    std::string name() const override { return "SLAM Viewer"; };

   protected:
    void workerLoop() override;

    void menuCallback() override;

    void runModal() override;

    void displayPanelCallback() override;

    using ViewerBase::kill_switch_;
    using ViewerBase::request_to_terminate_;
    using ViewerBase::task_deque_;
    using ViewerBase::task_mutex_;

   private:
    void updateCamera(double delta_seconds);

    void updateTransformFrontend2Backend();

    void displayLayersCallback();
    void rosbagPanelCallback();
    void updatePoseDrawables();
    void singleSubmapPanelCallback();
    void fitSingleSubmapCamera();

    void requestSLAMTerminate() { request_slam_terminate_.store(true); }

   private:
    mutable std::mutex mutex_full_;  // accessing following data

    std::atomic_bool request_slam_terminate_;
    std::atomic_bool bag_playback_paused_{false};

    std::map<NodeType, SubmapPosesCloud> finished_submaps_;
    std::unordered_set<EdgePair, EdgePair::Hasher, EdgePair::Equal> finished_edges_;
    std::pair<NodeType, KeyframePoses> current_submap_poses_;
    KeyframePoses current_keyframe_poses_;
    std::pair<Pose, CloudVecPtr> current_keyframe_;
    LidarMatchTypesPtr current_keyframe_match_types_;

    // modal
    std::unique_ptr<SaveSLAMResultModal> save_slam_result_modal_;

    // visualization flags
    bool draw_finished_submaps_;
    bool draw_current_submap_;
    bool draw_trajectory_;
    bool draw_edges_;
    bool draw_graph_nodes_ = true;
    bool draw_graph_axes_ = false;
    bool draw_keyframes_ = false;
    bool draw_keyframe_axes_ = false;
    bool draw_current_axes_ = true;
    bool draw_odometry_edges_ = false;
    bool show_display_layers_ = true;
    bool show_rosbag_panel_ = true;
    bool show_frontend_registration_ = true;
    FrontendRegistrationPanel frontend_registration_panel_;
    bool show_single_submap_ = true;
    bool single_submap_follow_latest_ = true;
    bool single_submap_axes_ = true;
    bool single_submap_keyframes_ = false;
    bool single_submap_mouse_active_ = false;
    float single_submap_point_size_ = 2.0f;
    NodeType single_submap_id_ = -1;
    NodeType single_submap_loaded_id_ = -1;
    struct SubmapDisplayInfo {
        Eigen::AlignedBox3f bounds;
        size_t point_count = 0;
    };
    std::map<NodeType, SubmapDisplayInfo> submap_display_info_;
    std::shared_ptr<guik::LightViewerContext> single_submap_view_;
    bool follow_current_;
    bool rotate_trajectory_;
    int max_submaps_display_;

    double point_alpha_;
    double point_size_;
    float rotate_speed_deg_per_sec_;
    std::string result_save_path_;

#if LEGKILO_ROS_VERSION == 2
    std::shared_ptr<RosbagPlayer> bag_player_;
    std::array<char, 4096> bag_path_{};
    double bag_step_seconds_ = 1.0;
    int bag_step_frames_ = 1;
    std::unique_ptr<pfd::select_folder> bag_folder_dialog_;
    std::unique_ptr<pfd::open_file> bag_file_dialog_;
#endif

    // temporary variables
    bool is_finished_drawable_update_;
    bool is_current_keyframe_update_;
    bool is_pose_drawable_update_ = false;
    std::vector<Eigen::Vector3f> traj_finished_;
    Pose T_frontend_backend_;  // Transformation from frontend to backend
};

}  // namespace legkilo
