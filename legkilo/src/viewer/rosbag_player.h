#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rclcpp {
class Node;
}

namespace legkilo {

// Forward-only playback: rewinding a recording also requires resetting SLAM.
// File IO, timing and ROS publication run on a dedicated worker, never the UI thread.
class RosbagPlayer {
   public:
    enum class State { Empty, Loading, Paused, Playing, SteppingTime, SteppingFrames, Finished, Error, Stopped };

    struct Snapshot {
        State state = State::Empty;
        std::string path;
        std::string detail;
        std::string warning;
        std::string lidar_topic;
        std::vector<std::string> lidar_topics;
        double position = 0.0;  // seconds from the recording start, not wall time
        double duration = 0.0;
        double rate = 1.0;
        uint64_t published_messages = 0;
        uint64_t published_frames = 0;
        uint64_t total_messages = 0;
        bool can_load = true;
    };

    RosbagPlayer(std::shared_ptr<rclcpp::Node> node, std::string preferred_lidar_topic);
    ~RosbagPlayer();
    RosbagPlayer(const RosbagPlayer&) = delete;
    RosbagPlayer& operator=(const RosbagPlayer&) = delete;

    bool load(const std::string& path);  // asynchronous; a successful load starts paused
    bool play();
    void pause();
    bool stepSeconds(double seconds);
    bool stepFrames(uint64_t frames);
    bool setLidarTopic(const std::string& topic);
    void setRate(double rate);
    Snapshot snapshot() const;
    void stop();

    static bool isActive(State state);
    static const char* stateName(State state);

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace legkilo
