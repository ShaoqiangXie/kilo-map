// SPDX-License-Identifier: MIT
#include "interface/ros2/dynamic_detection_ros.h"
#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

using namespace std::chrono_literals;
using namespace legkilo;
namespace {
void require(bool v,const char* s){if(!v)throw std::runtime_error(s);}
CloudPtr floorScan(const Eigen::Matrix3d& tilt,bool object){
    CloudPtr p(new PointCloudType());
    auto add=[&](const Eigen::Vector3d& x){PointType point{}; auto v=tilt*x; point.x=v.x(); point.y=v.y(); point.z=v.z(); p->push_back(point);};
    for(int x=-30;x<30;++x) for(int y=-30;y<30;++y) add({x*.1,y*.1,0.0});
    if(object){add({.41,.41,.8});add({.43,.42,.81});add({.44,.41,.82});}
    return p;
}
}
int main(int argc,char** argv){
    const auto path=std::filesystem::temp_directory_path()/("legkilo-dor-test-"+std::to_string(getpid())+".yaml");
    try{
        {std::ofstream f(path); f<<"dynamic_detection_enable: true\ndynamic_detection_support: coarse\ndynamic_detection_min_free_hits: 1\ndynamic_detection_accumulate_scans: 1\ndynamic_detection_topic_prefix: /test_dor\n"; require(bool(f),"cannot write test YAML");}
        rclcpp::init(argc,argv); auto node=std::make_shared<rclcpp::Node>("test_dynamic_detection_ros");
        using Msg=sensor_msgs::msg::PointCloud2;
        Msg::SharedPtr dyn, kept, classified; std_msgs::msg::String::SharedPtr stats;
        auto sub1=node->create_subscription<Msg>("/test_dor/dynamic",10,[&](Msg::SharedPtr m){dyn=m;});
        auto sub2=node->create_subscription<Msg>("/test_dor/retained",10,[&](Msg::SharedPtr m){kept=m;});
        auto sub3=node->create_subscription<Msg>("/test_dor/classified",10,[&](Msg::SharedPtr m){classified=m;});
        auto sub4=node->create_subscription<std_msgs::msg::String>("/test_dor/stats",10,[&](std_msgs::msg::String::SharedPtr m){stats=m;});
        auto detector=DynamicDetectionRos::create(node,path.string()); require(bool(detector),"detector not enabled");
        rclcpp::executors::SingleThreadedExecutor executor; executor.add_node(node);
        auto until=[&](auto ready){auto deadline=std::chrono::steady_clock::now()+5s; while(std::chrono::steady_clock::now()<deadline){executor.spin_some(); if(ready())return true;std::this_thread::sleep_for(10ms);} return false;};
        require(until([&]{return sub1->get_publisher_count()>0&&sub2->get_publisher_count()>0&&sub3->get_publisher_count()>0&&sub4->get_publisher_count()>0;}),"ROS discovery timeout");
        const Eigen::Matrix3d tilt=Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitX()).toRotationMatrix(); const Eigen::Vector3d gravity=tilt*Eigen::Vector3d(0,0,-9.81);
        detector->submit(10.,floorScan(tilt,false),gravity);
        require(until([&]{return dyn&&kept&&classified&&stats&&dyn->header.stamp.sec==10;}),"first keyframe timeout"); require(dyn->width==0&&kept->width==3600,"first keyframe unexpected result");
        detector->submit(11.,floorScan(tilt,true),gravity);
        require(until([&]{return dyn&&kept&&classified&&stats&&dyn->header.stamp.sec==11&&kept->header.stamp.sec==11&&classified->header.stamp.sec==11;}),"second keyframe timeout");
        require(dyn->width==3&&kept->width==3600&&classified->width==3603,"published point counts incorrect with tilted gravity");
        require(dyn->header.frame_id=="camera_init","wrong world frame");
        bool label=false; for(const auto& f:classified->fields) label|=f.name=="label"; require(label,"missing label field");
        detector->submit(5.,floorScan(tilt,true),gravity);
        require(until([&]{return dyn&&dyn->header.stamp.sec==5;}),"time rewind timeout"); require(dyn->width==0,"old history leaked after time rewind");
        detector->stop(); detector.reset(); executor.remove_node(node); rclcpp::shutdown(); std::filesystem::remove(path);
        std::cout<<"PASS: ROS2 async publish, gravity alignment, labels/counts/frame/stamp, rewind reset.\n";return 0;
    }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n'; if(rclcpp::ok())rclcpp::shutdown(); std::filesystem::remove(path);return 1;}
}
