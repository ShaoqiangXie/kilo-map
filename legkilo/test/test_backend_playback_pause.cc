#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

#include "core/slam/backend/backend.h"
#include "viewer/viewer_slam_interface.h"

namespace {
using namespace std::chrono_literals;
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
class PausedViewer : public legkilo::ViewerSlamInterface {
   public:
    using ViewerSlamInterface::ViewerSlamInterface;
    bool isBagPlaybackPaused() const override { return paused.load(); }
    std::atomic_bool paused{true};
};
size_t nodeCount(const std::filesystem::path& graph) {
    std::ifstream input(graph);
    size_t nodes = 0;
    for (std::string line; std::getline(input, line);) {
        if (line.rfind("VERTEX_SE3:QUAT", 0) == 0) ++nodes;
    }
    return nodes;
}
}  // namespace

int main() {
    const std::string name = "backend_pause_test_" + std::to_string(getpid());
    const auto output = std::filesystem::path(ROOT_DIR) / "result" / name;
    // Recorder copies the config with Boost; keep both paths on the same
    // filesystem, including in containerized test environments.
    const auto directory = std::filesystem::path(ROOT_DIR) / "result" / (name + "_input");
    std::filesystem::create_directories(directory);
    const auto config = directory / "config.yaml";
    { std::ofstream file(config); file << "temp_result_save_folder: " << name
        << "\nloop_closure_enable: false\nbarometer_enable: false\nsubmap_idle_finish_timeout: 0.1\n"
           "kf_max_num_submap: 100\nkf_max_dist_submap: 100\n"; }
    int result = 0;
    try {
        // No GL context is needed: the viewer queues data but never starts its
        // rendering thread. The test controls the public playback-state signal.
        PausedViewer viewer(config.string());
        legkilo::Backend backend(config.string());
        backend.setViewerInterface(&viewer);
        auto cloud = legkilo::pcl_utils::makeCloud<legkilo::PointType>();
        legkilo::PointType point{};
        point.x = 1;
        cloud->push_back(point);
        backend.start();
        auto pose = Eigen::Isometry3d::Identity();
        backend.addFrame(cloud, pose, 10.0);
        std::this_thread::sleep_for(350ms);
        require(nodeCount(output / "factor_graph.g2o") == 0, "Playback pause prematurely finalized a submap");
        viewer.paused.store(false);  // EOF / resume restores normal idle finalization
        const auto deadline = std::chrono::steady_clock::now() + 3s;
        while (nodeCount(output / "factor_graph.g2o") == 0 && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(10ms);
        require(nodeCount(output / "factor_graph.g2o") == 1, "Unpausing did not restore idle finalization");
        viewer.paused.store(true);
        pose.translation().x() = 1.0;
        backend.addFrame(cloud, pose, 11.0);
        std::this_thread::sleep_for(250ms);
        require(nodeCount(output / "factor_graph.g2o") == 1, "Second paused submap was cut early");
        backend.stop();
        require(nodeCount(output / "factor_graph.g2o") == 2, "Stopping must finalize even during playback pause");
        std::cout << "Paused playback preserves submaps; EOF and stop finalize correctly\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    std::filesystem::remove_all(directory);
    std::filesystem::remove_all(output);
    return result;
}
