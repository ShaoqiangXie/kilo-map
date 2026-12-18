#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "viewer/rosbag_player.h"

namespace {
using Player = legkilo::RosbagPlayer;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr int64_t kStart = 10000000000LL;
constexpr int64_t kTick = 10000000LL;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

template <class Predicate>
void waitFor(Predicate predicate, const std::string& message) {
    const auto deadline = Clock::now() + 5s;
    while (!predicate()) {
        require(Clock::now() < deadline, message);
        std::this_thread::sleep_for(2ms);
    }
}

void makeRecording(const std::filesystem::path& path, bool with_lidar = true) {
    rosbag2_cpp::Writer writer;
    writer.open(path.string());
    for (int tick = 0; tick <= 450; ++tick) {
        const auto stamp = kStart + tick * kTick;
        sensor_msgs::msg::Imu imu;
        imu.header.stamp = rclcpp::Time(stamp);
        imu.header.frame_id = "imu";
        writer.write(imu, "/legkilo_playback_test/imu", rclcpp::Time(stamp));
        if (with_lidar && tick % 10 == 0 && tick <= 440) {
            sensor_msgs::msg::PointCloud2 cloud;
            cloud.header.stamp = rclcpp::Time(stamp);
            cloud.header.frame_id = "lidar";
            writer.write(cloud, "/legkilo_playback_test/lidar", rclcpp::Time(stamp));
        }
    }
}

struct Receipts {
    std::mutex mutex;
    std::vector<int64_t> lidar, imu;
    void add(std::vector<int64_t>& destination, const builtin_interfaces::msg::Time& time) {
        std::lock_guard<std::mutex> lock(mutex);
        destination.push_back(rclcpp::Time(time).nanoseconds());
    }
};

void testPlayback(const std::filesystem::path& path, std::shared_ptr<rclcpp::Node> node) {
    Receipts receipts;
    auto cloud_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>("/legkilo_playback_test/lidar", 1000,
        [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { receipts.add(receipts.lidar, msg->header.stamp); });
    auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>("/legkilo_playback_test/imu", 1000,
        [&](sensor_msgs::msg::Imu::ConstSharedPtr msg) { receipts.add(receipts.imu, msg->header.stamp); });
    Player player(node, "/legkilo_playback_test/lidar");
    require(!player.play() && !player.stepFrames(1) && !player.stepSeconds(1), "Empty player accepted playback");
    require(player.load((path / "does-not-exist").string()), "Invalid path request not accepted");
    waitFor([&] { return player.snapshot().state == Player::State::Error; }, "Missing file did not report error");
    require(player.load((path / "metadata.yaml").string()), "Could not recover from loading error");
    waitFor([&] { return player.snapshot().state != Player::State::Loading; }, "Loading timed out");
    require(player.snapshot().state == Player::State::Paused, player.snapshot().detail);
    require(player.snapshot().published_messages == 0, "Load must start paused");
    require(player.snapshot().lidar_topic == "/legkilo_playback_test/lidar", "Configured lidar not selected");
    waitFor([&] { return cloud_sub->get_publisher_count() > 0 && imu_sub->get_publisher_count() > 0; },
            "DDS subscriber discovery timed out");
    require(!player.setLidarTopic("/missing") && !player.stepSeconds(-1), "Invalid controls accepted");
    player.setRate(8.0);
    require(player.stepFrames(1), "Frame step failed");
    waitFor([&] { return player.snapshot().state == Player::State::Paused; }, "Frame step did not pause");
    auto state = player.snapshot();
    require(state.published_frames == 1 && state.published_messages == 12,
            "Frame step must publish exactly one lidar and all IMU before the next lidar");
    require(!player.load(path.string()), "Published session allowed rewind into existing SLAM state");
    require(player.stepFrames(2), "Multi-frame step failed");
    waitFor([&] { return player.snapshot().state == Player::State::Paused; }, "Multi-frame step did not pause");
    state = player.snapshot();
    require(state.published_frames == 3 && state.published_messages == 34, "Multi-frame boundary lost messages");
    const double start_position = state.position;
    const auto wall_start = Clock::now();
    require(player.stepSeconds(1), "Time step failed");
    waitFor([&] { return player.snapshot().state == Player::State::Paused; }, "Time step did not pause");
    state = player.snapshot();
    require(std::abs(state.position - start_position - 1.0) < 1e-6, "One second must use recorded time");
    require(std::chrono::duration<double>(Clock::now() - wall_start).count() < 0.8, "Playback rate not applied");
    const auto count_after_time = state.published_messages;
    std::this_thread::sleep_for(30ms);
    require(player.snapshot().published_messages == count_after_time, "Time step continued past its boundary");
    require(player.stepSeconds(2), "Two-second step failed");
    waitFor([&] { return player.snapshot().state == Player::State::Paused; }, "Two-second step did not pause");
    require(std::abs(player.snapshot().position - start_position - 3.0) < 1e-6, "Repeated intervals skipped time");
    player.setRate(0.05);
    require(player.play(), "Resume failed");
    std::this_thread::sleep_for(30ms);
    player.pause();
    std::this_thread::sleep_for(30ms);
    const auto paused = player.snapshot().published_messages;
    std::this_thread::sleep_for(30ms);
    require(player.snapshot().published_messages == paused, "Pause did not interrupt timestamp wait");
    require(player.play(), "Second resume failed");
    player.setRate(16.0);  // change rate during a timestamp wait
    waitFor([&] { return player.snapshot().state == Player::State::Finished; }, "EOF did not finish");
    state = player.snapshot();
    require(state.published_messages == 496 && state.published_frames == 45, "Resume lost or duplicated messages");
    waitFor([&] {
        rclcpp::spin_some(node);
        std::lock_guard<std::mutex> lock(receipts.mutex);
        return receipts.lidar.size() == 45 && receipts.imu.size() == 451;
    }, "Serialized ROS messages were not delivered");
    for (size_t i = 0; i < receipts.lidar.size(); ++i)
        require(receipts.lidar[i] == kStart + static_cast<int64_t>(i) * 10 * kTick, "Lidar ordering/timestamps changed");
    for (size_t i = 0; i < receipts.imu.size(); ++i)
        require(receipts.imu[i] == kStart + static_cast<int64_t>(i) * kTick, "IMU ordering/timestamps changed");
    player.stop();
    require(player.snapshot().state == Player::State::Stopped, "Stop did not join the worker");
}

void testNoLidar(const std::filesystem::path& path, std::shared_ptr<rclcpp::Node> node) {
    Player player(node, "/missing");
    std::filesystem::path database;
    for (const auto& entry : std::filesystem::directory_iterator(path)) {
        if (entry.path().extension() == ".db3") database = entry.path();
    }
    require(!database.empty(), "Test recording database missing");
    require(player.load(database.string()), "IMU-only database load failed");
    waitFor([&] { return player.snapshot().state != Player::State::Loading; }, "IMU-only load timed out");
    require(player.snapshot().state == Player::State::Paused, player.snapshot().detail);
    require(player.snapshot().lidar_topics.empty() && !player.stepFrames(1), "IMU message counted as a cloud frame");
    player.setRate(0.05);
    require(player.play(), "IMU-only playback failed");
    std::this_thread::sleep_for(10ms);
    const auto started = Clock::now();
    player.stop();
    require(Clock::now() - started < 1s, "Stop blocked on playback timing");
}
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const auto root = std::filesystem::temp_directory_path() / ("legkilo_bag_test_" + std::to_string(getpid()));
    int result = 0;
    try {
        auto node = std::make_shared<rclcpp::Node>("legkilo_playback_test");
        makeRecording(root / "full");
        makeRecording(root / "imu", false);
        testPlayback(root / "full", node);
        testNoLidar(root / "imu", node);
        std::cout << "Rosbag loading, pause, rates, timed/frame steps and ROS delivery passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    std::filesystem::remove_all(root);
    rclcpp::shutdown();
    return result;
}
