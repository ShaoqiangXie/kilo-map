// SPDX-License-Identifier: MIT
#include "interface/ros2/dynamic_detection_ros.h"
#include "core/slam/dynamic_detection/dynamic_detector.h"
#include "common/yaml_helper.hpp"
#include "interface/common/ros_compat.h"

#include <Eigen/Geometry>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace legkilo {
namespace dd = dynamic_detection;
namespace {
struct RuntimeConfig {
    dd::Config detector;
    int accumulate = 5;
    int queue_size = 20;
    int max_points = 250000;
    double max_gap = 2.0;
    std::string topic_prefix = "/legkilo/dynamic_detection";
};
template <class T> T optional(const YamlHelper& yaml, const std::string& key, const T& def) {
    return yaml.hasKey(key) ? yaml.get<T>(key) : def;
}
RuntimeConfig loadConfig(const YamlHelper& y) {
    RuntimeConfig r;
    auto& c = r.detector;
    c.coarse_size = optional(y,"dynamic_detection_coarse_size",c.coarse_size);
    c.fine_size = optional(y,"dynamic_detection_fine_size",c.fine_size);
    c.ground_angle_deg = optional(y,"dynamic_detection_ground_angle_deg",c.ground_angle_deg);
    c.ground_margin = optional(y,"dynamic_detection_ground_margin",c.ground_margin);
    c.planar_variance = optional(y,"dynamic_detection_planar_variance",c.planar_variance);
    c.min_plane_points = optional(y,"dynamic_detection_min_plane_points",c.min_plane_points);
    c.history_size = optional(y,"dynamic_detection_history_size",c.history_size);
    c.p_free = optional(y,"dynamic_detection_p_free",c.p_free);
    c.p_occupied = optional(y,"dynamic_detection_p_occupied",c.p_occupied);
    c.threshold = optional(y,"dynamic_detection_threshold",c.threshold);
    c.min_free_hits = optional(y,"dynamic_detection_min_free_hits",2);
    c.max_free_height = optional(y,"dynamic_detection_max_free_height",c.max_free_height);
    const auto support=optional(y,"dynamic_detection_support",std::string("observed"));
    if (support=="coarse") c.support=dd::GroundSupport::Coarse;
    else if (support=="observed") c.support=dd::GroundSupport::Observed;
    else throw std::invalid_argument("dynamic_detection_support must be coarse or observed");
    r.accumulate=optional(y,"dynamic_detection_accumulate_scans",r.accumulate);
    r.queue_size=optional(y,"dynamic_detection_queue_size",r.queue_size);
    r.max_points=optional(y,"dynamic_detection_max_points",r.max_points);
    r.max_gap=optional(y,"dynamic_detection_max_gap_sec",r.max_gap);
    r.topic_prefix=optional(y,"dynamic_detection_topic_prefix",r.topic_prefix);
    c.validate();
    if (r.accumulate<1 || r.accumulate>100 || r.queue_size<1 || r.queue_size>1000 || r.max_points<1 || r.max_points>2000000 || !(r.max_gap>0) || !std::isfinite(r.max_gap) || r.topic_prefix.empty())
        throw std::invalid_argument("invalid dynamic detection runtime parameters");
    return r;
}
}  // namespace

struct DynamicDetectionRos::Impl {
    using Msg=sensor_msgs::msg::PointCloud2;
    using Pub=rclcpp::Publisher<Msg>::SharedPtr;
    struct Packet { double time; CloudConstPtr cloud; Eigen::Vector3d gravity; bool reset=false; };
    explicit Impl(std::shared_ptr<rclcpp::Node> n,RuntimeConfig c) : node(std::move(n)),cfg(std::move(c)),detector(cfg.detector) {
        const auto qos=rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
        const auto make=[&](const char* s){return node->create_publisher<Msg>(cfg.topic_prefix+"/"+s,qos);};
        raw=make("raw"); retained=make("retained"); dynamic=make("dynamic"); ground=make("ground");
        candidate=make("candidate"); probability=make("probability"); classified=make("classified");
        stats=node->create_publisher<std_msgs::msg::String>(cfg.topic_prefix+"/stats",qos);
        worker=std::thread([this]{loop();});
    }
    ~Impl(){stop();}
    void submit(double time,const CloudConstPtr& cloud,const Eigen::Vector3d& gravity) {
        if (!cloud || cloud->empty() || !std::isfinite(time)) return;
        std::lock_guard<std::mutex> l(mutex);
        if (stopping) return;
        bool reset=false;
        if (queue.size()>=static_cast<std::size_t>(cfg.queue_size)) {
            dropped+=queue.size(); queue.clear(); reset=true;
        }
        queue.push_back(Packet{time,cloud,gravity,reset}); cv.notify_one();
    }
    void stop() {
        { std::lock_guard<std::mutex> l(mutex); stopping=true; queue.clear(); }
        cv.notify_all(); if (worker.joinable()) worker.join();
    }
    void reset() {
        detector.reset(); aligned.clear(); original.clear(); scans=0; has_time=false; has_alignment=false;
    }
    template<class P> void publish(const pcl::PointCloud<P>& cloud,const Pub& pub,double stamp) {
        Msg m; pcl::toROSMsg(cloud,m); m.header.frame_id="camera_init"; m.header.stamp=ros_compat::fromSec(stamp); pub->publish(m);
    }
    void loop() {
        while (true) {
            Packet packet;
            { std::unique_lock<std::mutex> l(mutex); cv.wait(l,[&]{return stopping || !queue.empty();});
              if(stopping) return; packet=std::move(queue.front()); queue.pop_front(); }
            try { process(packet); }
            catch(const std::exception& e) { RCLCPP_ERROR(node->get_logger(),"Dynamic detection failed; resetting history: %s", e.what()); reset(); }
        }
    }
    void process(const Packet& packet) {
        if (packet.reset || (has_time && (packet.time<=last_time || packet.time-last_time>cfg.max_gap))) {
            RCLCPP_WARN(node->get_logger(),"Dynamic detection stream discontinuity; clearing history and partial keyframe"); reset();
        }
        if (!has_alignment) {
            // Keep the first gravity-derived rotation FIXED for this history.
            // Reprojecting history with a different rotation would break voxel identity.
            if (!packet.gravity.allFinite()) throw std::runtime_error("nonfinite world gravity");
            if (packet.gravity.norm()>1e-6) rotation=Eigen::Quaterniond::FromTwoVectors(-packet.gravity.normalized(),Eigen::Vector3d::UnitZ()).toRotationMatrix();
            else { rotation=Eigen::Matrix3d::Identity(); RCLCPP_WARN(node->get_logger(),"No gravity vector (LO mode); assume camera_init is Z-up"); }
            has_alignment=true;
        }
        if (packet.cloud->size()>static_cast<std::size_t>(cfg.max_points) || aligned.size()+packet.cloud->size()>static_cast<std::size_t>(cfg.max_points)) {
            RCLCPP_WARN(node->get_logger(),"Dynamic detection point budget exceeded; reset history and skip scan. Increase dynamic_detection_max_points if needed."); ++dropped; reset(); return;
        }
        has_time=true; last_time=packet.time;
        if (scans==0) first_time=packet.time;
        aligned.reserve(aligned.size()+packet.cloud->size()); original.reserve(original.size()+packet.cloud->size());
        for (const auto& point : packet.cloud->points) {
            const Eigen::Vector3d world(point.x,point.y,point.z);
            if (!world.allFinite()) continue;
            // Detection lattice is gravity-aligned; published points stay in camera_init.
            aligned.emplace_back(rotation*world); original.emplace_back(world);
        }
        if (++scans<cfg.accumulate) return;
        const auto result=detector.process(aligned); const auto& s=result.stats;
        pcl::PointCloud<pcl::PointXYZ> a,b,d,g,c;
        pcl::PointCloud<pcl::PointXYZI> p;
        pcl::PointCloud<pcl::PointXYZL> l;
        const auto n=original.size(); a.reserve(n); b.reserve(n); p.reserve(n); l.reserve(n);
        for (std::size_t i=0;i<n;++i) {
            const auto label=result.labels[i]; if(label==dd::Label::Invalid) continue;
            const auto& v=original[i]; const pcl::PointXYZ xyz(static_cast<float>(v.x()),static_cast<float>(v.y()),static_cast<float>(v.z()));
            a.push_back(xyz);
            if(label==dd::Label::Dynamic) d.push_back(xyz); else b.push_back(xyz);
            if(label==dd::Label::Ground) g.push_back(xyz);
            if(label==dd::Label::Candidate || label==dd::Label::Dynamic) c.push_back(xyz);
            pcl::PointXYZI prob; prob.x=xyz.x; prob.y=xyz.y; prob.z=xyz.z; prob.intensity=result.probability[i]; p.push_back(prob);
            pcl::PointXYZL cls; cls.x=xyz.x; cls.y=xyz.y; cls.z=xyz.z; cls.label=static_cast<std::uint32_t>(label); l.push_back(cls);
        }
        publish(a,raw,packet.time); publish(b,retained,packet.time); publish(d,dynamic,packet.time);
        publish(g,ground,packet.time); publish(c,candidate,packet.time); publish(p,probability,packet.time); publish(l,classified,packet.time);
        std_msgs::msg::String msg; std::ostringstream os; os.precision(17);
        os<<"{\"keyframe\":"<<keyframe++<<",\"start_time\":"<<first_time<<",\"end_time\":"<<packet.time<<",\"scans\":"<<scans
          <<",\"points\":"<<s.valid<<",\"ground\":"<<s.ground<<",\"candidates\":"<<s.candidates<<",\"dynamic\":"<<s.dynamic
          <<",\"retained\":"<<s.valid-s.dynamic<<",\"free_columns\":"<<s.free_columns<<",\"prior_keyframes\":"<<s.previous_keyframes
          <<",\"processing_ms\":"<<s.processing_ms<<",\"dropped_scans\":"<<dropped.load()<<"}";
        msg.data=os.str(); stats->publish(msg);
        RCLCPP_INFO(node->get_logger(),"DOR keyframe: %zu / %zu points dynamic, %zu prior frames, %.2f ms, drops=%zu",s.dynamic,s.valid,s.previous_keyframes,s.processing_ms,dropped.load());
        aligned.clear(); original.clear(); scans=0;
    }
    std::shared_ptr<rclcpp::Node> node;
    RuntimeConfig cfg; dd::Detector detector;
    Pub raw,retained,dynamic,ground,candidate,probability,classified;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats;
    std::mutex mutex; std::condition_variable cv; std::deque<Packet> queue;
    bool stopping=false; std::thread worker; std::atomic<std::size_t> dropped{0};
    // Worker-owned state below; never accessed by the SLAM thread.
    bool has_time=false,has_alignment=false; double last_time=0,first_time=0;
    Eigen::Matrix3d rotation=Eigen::Matrix3d::Identity();
    dd::Points aligned,original; int scans=0; std::size_t keyframe=0;
};
DynamicDetectionRos::DynamicDetectionRos(std::unique_ptr<Impl> p):impl_(std::move(p)){}
DynamicDetectionRos::~DynamicDetectionRos()=default;
std::unique_ptr<DynamicDetectionRos> DynamicDetectionRos::create(const std::shared_ptr<rclcpp::Node>& node,const std::string& path) {
    const YamlHelper y(path);
    const bool def=optional(y,"dynamic_detection_enable",false);
    const bool enabled=node->has_parameter("dynamic_detection_enable") ? node->get_parameter("dynamic_detection_enable").as_bool() : node->declare_parameter<bool>("dynamic_detection_enable",def);
    if(!enabled) return nullptr;
    auto config=loadConfig(y);
    RCLCPP_INFO(node->get_logger(),"Uni-Mapper dynamic detection enabled (observer; accumulate=%d, history=%d, prefix=%s)",config.accumulate,config.detector.history_size,config.topic_prefix.c_str());
    return std::unique_ptr<DynamicDetectionRos>(new DynamicDetectionRos(std::make_unique<Impl>(node,std::move(config))));
}
void DynamicDetectionRos::submit(double timestamp,const CloudConstPtr& cloud_world,const Eigen::Vector3d& world_gravity){impl_->submit(timestamp,cloud_world,world_gravity);}
void DynamicDetectionRos::stop(){impl_->stop();}
}  // namespace legkilo
