#include "viewer/rosbag_player.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_compression/sequential_compression_reader.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <yaml-cpp/yaml.h>

namespace legkilo {
namespace {
using Clock = std::chrono::steady_clock;
using Message = std::shared_ptr<rosbag2_storage::SerializedBagMessage>;
constexpr double kNanoseconds = 1e9;

bool isLidarType(const std::string& type) {
    return type == "sensor_msgs/msg/PointCloud2" || type == "livox_ros_driver/msg/CustomMsg" ||
           type == "livox_ros_driver2/msg/CustomMsg";
}

rclcpp::QoS playbackQos(const rosbag2_storage::TopicMetadata& topic) {
    // A reliable offer also serves best-effort readers, and matches this project's
    // reliable lidar/IMU subscriptions even when the recording was best-effort.
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1000)).reliable();
    bool transient = topic.name == "/tf_static";
    if (!topic.offered_qos_profiles.empty()) {
        const auto profiles = YAML::Load(topic.offered_qos_profiles);
        if (profiles.IsSequence()) {
            for (const auto& profile : profiles) {
                if (profile["durability"] &&
                    profile["durability"].as<int>() == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
                    transient = true;
            }
        }
    }
    if (transient) qos.transient_local();
    return qos;
}
}  // namespace

struct RosbagPlayer::Impl {
    explicit Impl(std::shared_ptr<rclcpp::Node> node_in, std::string preferred)
        : node(std::move(node_in)), preferred_topic(std::move(preferred)) {}

    bool active() const { return RosbagPlayer::isActive(info.state); }

    int64_t playhead() const {
        if (!active()) return position_ns;
        const auto elapsed = std::chrono::duration<double>(Clock::now() - anchor_wall).count();
        const auto advance = static_cast<int64_t>(elapsed * info.rate * kNanoseconds);
        int64_t head = std::min(end_ns, anchor_ns + advance);
        // Never report a position beyond a message still waiting to be published.
        if (next) head = std::min(head, next->time_stamp);
        if (info.state == State::SteppingTime) head = std::min(head, time_limit_ns);
        return std::max(position_ns, head);
    }

    void anchor() {
        anchor_ns = position_ns;
        anchor_wall = Clock::now();
        ++revision;
        cv.notify_all();
    }

    void pauseLocked() {
        position_ns = playhead();
        info.state = State::Paused;
        info.detail = "Paused";
        anchor();
    }

    // Called with the lock held. Pause/rate/stop interrupt even a long timestamp gap.
    bool waitFor(int64_t timestamp, std::unique_lock<std::mutex>& lock) {
        const auto current_revision = revision;
        const auto seconds = std::max(0.0, (timestamp - anchor_ns) / kNanoseconds / info.rate);
        const auto due = anchor_wall + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
        cv.wait_until(lock, due, [&] { return stopping || revision != current_revision; });
        return !stopping && revision == current_revision;
    }

    void openRecording(const std::string& requested, std::unique_lock<std::mutex>& lock) {
        lock.unlock();
        try {
            auto path = std::filesystem::path(requested);
            if (path.filename() == "metadata.yaml") path = path.parent_path();
            if (!std::filesystem::exists(path)) throw std::runtime_error("Recording path does not exist");
            rosbag2_storage::StorageOptions options;
            options.uri = path.string();
            if (path.extension() == ".db3") options.storage_id = "sqlite3";
            if (path.extension() == ".mcap") options.storage_id = "mcap";
            // Humble's compression reader explicitly rejects uncompressed bags.
            // Select the reader from metadata instead of treating it as a
            // universal reader; raw .db3/.mcap files use the normal reader.
            bool compressed = false;
            rosbag2_storage::MetadataIo metadata_io;
            if (std::filesystem::is_directory(path) && metadata_io.metadata_file_exists(path.string())) {
                const auto mode = metadata_io.read_metadata(path.string()).compression_mode;
                compressed = !mode.empty() && mode != "none" && mode != "NONE";
            }
            std::unique_ptr<rosbag2_cpp::Reader> opened;
            if (compressed) opened = std::make_unique<rosbag2_cpp::Reader>(
                std::make_unique<rosbag2_compression::SequentialCompressionReader>());
            else opened = std::make_unique<rosbag2_cpp::Reader>();
            opened->open(options);
            const auto metadata = opened->get_metadata();
            std::unordered_map<std::string, rclcpp::GenericPublisher::SharedPtr> pubs;
            std::vector<std::string> lidar_topics;
            std::string warning;
            for (const auto& topic : opened->get_all_topics_and_types()) {
                try {
                    pubs.emplace(topic.name, node->create_generic_publisher(topic.name, topic.type, playbackQos(topic)));
                    if (isLidarType(topic.type)) lidar_topics.push_back(topic.name);
                } catch (const std::exception& e) {
                    if (!warning.empty()) warning += "\n";
                    warning += "Skipped " + topic.name + ": " + e.what();
                }
            }
            if (pubs.empty()) throw std::runtime_error("No topics with installed ROS message types can be played");
            Message first = opened->has_next() ? opened->read_next() : nullptr;
            if (!first) throw std::runtime_error("Recording contains no messages");
            lock.lock();
            next.reset();  // release plugin-owned message before closing its old reader
            reader = std::move(opened);
            publishers = std::move(pubs);
            next = std::move(first);
            start_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(metadata.starting_time.time_since_epoch()).count();
            end_ns = std::max(start_ns + metadata.duration.count(), next->time_stamp);
            position_ns = start_ns;
            info.path = path.string();
            info.duration = (end_ns - start_ns) / kNanoseconds;
            info.total_messages = metadata.message_count;
            info.published_messages = 0;
            info.published_frames = 0;
            info.lidar_topics = std::move(lidar_topics);
            info.warning = std::move(warning);
            info.lidar_topic.clear();
            if (!info.lidar_topics.empty()) {
                const auto it = std::find(info.lidar_topics.begin(), info.lidar_topics.end(), preferred_topic);
                info.lidar_topic = it == info.lidar_topics.end() ? info.lidar_topics.front() : *it;
            }
            // Allow local DDS discovery before the first short step can run.
            cv.wait_for(lock, std::chrono::milliseconds(500), [&] { return stopping; });
            info.state = State::Paused;
            info.detail = "Ready (paused)";
            anchor();
        } catch (const std::exception& e) {
            if (!lock.owns_lock()) lock.lock();
            next.reset();
            reader.reset();
            publishers.clear();
            info.state = State::Error;
            info.detail = e.what();
        }
    }

    void run() {
        std::unique_lock<std::mutex> lock(mutex);
        while (!stopping) {
            cv.wait(lock, [&] { return stopping || !load_request.empty() || active(); });
            if (stopping) break;
            if (!load_request.empty()) {
                auto path = std::move(load_request);
                load_request.clear();
                openRecording(path, lock);
                continue;
            }
            try {
                if (!next) {
                    info.state = State::Finished;
                    info.detail = "End of recording";
                    continue;
                }
                // Drain auxiliary messages after the Nth lidar message, stopping
                // BEFORE the next lidar message. This preserves IMU synchronization.
                if (info.state == State::SteppingFrames && frames_left == 0 &&
                    next->topic_name == info.lidar_topic) {
                    pauseLocked();
                    continue;
                }
                if (info.state == State::SteppingTime && next->time_stamp > time_limit_ns) {
                    if (!waitFor(time_limit_ns, lock)) continue;
                    position_ns = time_limit_ns;
                    pauseLocked();
                    continue;
                }
                if (!waitFor(next->time_stamp, lock)) continue;
                const auto message = next;
                const auto pub = publishers.find(message->topic_name);
                const auto publisher = pub == publishers.end() ? nullptr : pub->second;
                if (publisher) {
                    // Mark the session before releasing the lock: load cannot
                    // race an in-flight publication into a different recording.
                    session_started = true;
                }
                publishing = true;
                lock.unlock();
                if (publisher) publisher->publish(rclcpp::SerializedMessage(*message->serialized_data));
                // Compressed chunk IO can take time; keep snapshot()/the UI free
                // to respond to pause and stop while the next message is read.
                auto following = reader->has_next() ? reader->read_next() : nullptr;
                lock.lock();
                publishing = false;
                if (publisher) {
                    ++info.published_messages;
                    if (message->topic_name == info.lidar_topic) {
                        ++info.published_frames;
                        if (info.state == State::SteppingFrames && frames_left > 0) --frames_left;
                    }
                }
                position_ns = std::max(position_ns, message->time_stamp);
                next = std::move(following);
            } catch (const std::exception& e) {
                if (!lock.owns_lock()) lock.lock();
                publishing = false;
                info.state = State::Error;
                info.detail = e.what();
            }
        }
        // SerializedBagMessage deleters can live in the storage plugin. They
        // must run before Reader destruction unloads that plugin (mid-bag stop).
        next.reset();
        reader.reset();
        publishers.clear();
        info.state = State::Stopped;
        info.detail = "Player stopped";
    }

    std::shared_ptr<rclcpp::Node> node;
    std::string preferred_topic;
    mutable std::mutex mutex;
    std::condition_variable cv;
    std::thread worker;
    Snapshot info;
    std::string load_request;
    std::unique_ptr<rosbag2_cpp::Reader> reader;
    std::unordered_map<std::string, rclcpp::GenericPublisher::SharedPtr> publishers;
    Message next;
    bool stopping = false;
    bool session_started = false;
    bool publishing = false;
    uint64_t revision = 0;
    uint64_t frames_left = 0;
    int64_t start_ns = 0, end_ns = 0, position_ns = 0, anchor_ns = 0, time_limit_ns = 0;
    Clock::time_point anchor_wall = Clock::now();
};

RosbagPlayer::RosbagPlayer(std::shared_ptr<rclcpp::Node> node, std::string preferred_lidar_topic)
    : impl_(std::make_unique<Impl>(std::move(node), std::move(preferred_lidar_topic))) {
    impl_->worker = std::thread([this] { impl_->run(); });
}
RosbagPlayer::~RosbagPlayer() { stop(); }

bool RosbagPlayer::load(const std::string& path) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (path.empty() || impl_->stopping || impl_->session_started || impl_->info.state == State::Loading) return false;
    impl_->load_request = path;
    impl_->info = Snapshot{};
    impl_->info.path = path;
    impl_->start_ns = impl_->end_ns = impl_->position_ns = 0;
    impl_->info.state = State::Loading;
    impl_->info.detail = "Opening recording...";
    impl_->anchor();
    return true;
}

bool RosbagPlayer::play() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->info.state != State::Paused || impl_->publishing) return false;
    impl_->info.state = State::Playing;
    impl_->info.detail = "Playing";
    impl_->anchor();
    return true;
}

void RosbagPlayer::pause() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->active()) impl_->pauseLocked();
}

bool RosbagPlayer::stepSeconds(double seconds) {
    if (!std::isfinite(seconds) || seconds <= 0.0 || seconds > 86400.0) return false;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->info.state != State::Paused || impl_->publishing) return false;
    impl_->time_limit_ns = impl_->position_ns + static_cast<int64_t>(seconds * kNanoseconds);
    impl_->time_limit_ns = std::min(impl_->end_ns, impl_->time_limit_ns);
    impl_->info.state = State::SteppingTime;
    impl_->info.detail = "Playing a time interval";
    impl_->anchor();
    return true;
}

bool RosbagPlayer::stepFrames(uint64_t frames) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (frames == 0 || impl_->info.lidar_topic.empty() || impl_->info.state != State::Paused || impl_->publishing)
        return false;
    impl_->frames_left = frames;
    impl_->info.state = State::SteppingFrames;
    impl_->info.detail = "Stepping lidar frames";
    impl_->anchor();
    return true;
}

bool RosbagPlayer::setLidarTopic(const std::string& topic) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->info.state != State::Paused || impl_->publishing) return false;
    if (std::find(impl_->info.lidar_topics.begin(), impl_->info.lidar_topics.end(), topic) == impl_->info.lidar_topics.end())
        return false;
    if (topic != impl_->info.lidar_topic) impl_->info.published_frames = 0;
    impl_->info.lidar_topic = topic;
    return true;
}

void RosbagPlayer::setRate(double rate) {
    if (!std::isfinite(rate)) return;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->position_ns = impl_->playhead();
    impl_->info.rate = std::clamp(rate, 0.05, 16.0);
    impl_->anchor();
}

RosbagPlayer::Snapshot RosbagPlayer::snapshot() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    auto info = impl_->info;
    info.position = std::max(0.0, (impl_->playhead() - impl_->start_ns) / kNanoseconds);
    info.can_load = !impl_->session_started && !impl_->stopping && info.state != State::Loading;
    return info;
}

void RosbagPlayer::stop() {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->stopping = true;
        ++impl_->revision;
        impl_->cv.notify_all();
    }
    if (impl_->worker.joinable()) impl_->worker.join();
}

bool RosbagPlayer::isActive(State state) {
    return state == State::Playing || state == State::SteppingTime || state == State::SteppingFrames;
}

const char* RosbagPlayer::stateName(State state) {
    switch (state) {
        case State::Empty: return "No recording";
        case State::Loading: return "Loading";
        case State::Paused: return "Paused";
        case State::Playing: return "Playing";
        case State::SteppingTime: return "Time step";
        case State::SteppingFrames: return "Frame step";
        case State::Finished: return "Finished";
        case State::Error: return "Error";
        case State::Stopped: return "Stopped";
    }
    return "Unknown";
}
}  // namespace legkilo
