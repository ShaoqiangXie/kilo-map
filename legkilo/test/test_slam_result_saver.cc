#include <fstream>
#include <future>
#include <iostream>
#include <iterator>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>
#include <yaml-cpp/yaml.h>

#include "core/slam/tool/slam_result_saver.h"
#include "guik/progress_interface.hpp"

namespace {
namespace fs = boost::filesystem;
using namespace legkilo;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

void writeFile(const fs::path& path, const std::string& contents) {
    std::ofstream stream(path.string(), std::ios::binary);
    stream << contents;
    require(static_cast<bool>(stream), "Failed to create fixture: " + path.string());
}

std::string readFile(const fs::path& path) {
    std::ifstream stream(path.string(), std::ios::binary);
    require(static_cast<bool>(stream), "Failed to read file: " + path.string());
    return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

void makeRuntimeInput(const fs::path& input) {
    fs::create_directory(input);
    writeFile(input / "config.yaml", "extrinsic_T: [0, 0, 0]\nextrinsic_R: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n");
    writeFile(input / "frontend_frames.csv",
              "frame_id,timestamp,submap_id,is_keyframe,tx,ty,tz,qx,qy,qz,qw\n"
              "0,1.0,0,1,0,0,0,0,0,0,1\n");
    const auto cloud = input / "submap_0.pcd";
    writeFile(cloud, "VERSION .7\nFIELDS x y z intensity normal_x normal_y normal_z curvature\n"
                     "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
                     "WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 2 3 2 0 0 0 0\n4 5 6 3 0 0 0 0\n");
    writeFile(input / "submaps.csv",
              "submap_id,pcd_path,fx,fy,fz,fqx,fqy,fqz,fqw,bx,by,bz,bqx,bqy,bqz,bqw\n"
              "0," + cloud.string() + ",0,0,0,0,0,0,1,0,0,0,0,0,0,1\n");
}

bool exportMap(const fs::path& input, const fs::path& output, GlobalMapSizeType mode) {
    SLAMResultSaver saver;
    saver.setInputFolder(input.string());
    saver.setResultFolder(output.string());
    saver.setTrajectoryEnable(CoordType::IMU, TrajectoryFormat::KITTI, TrajectoryType::FRONTEND);
    saver.setGlobalMapEnable(CoordType::IMU, mode);
    saver.setSLAMRunningResultEnable();
    guik::ProgressInterface progress;
    return saver.run(progress);
}

void testConflictingExports(const fs::path& input, const fs::path& output) {
    fs::create_directory(output);
    const auto bag = output / "handheld-A-02_ros2.db3";
    writeFile(bag, "original dataset");
    writeFile(output / "README.md", "previous README");
    writeFile(output / "manifest.yaml", "previous manifest");
    writeFile(output / "configs", "existing regular file with the category name");
    fs::create_directory(output / "map_tiles");
    writeFile(output / "map_tiles" / "tile_index.csv", "old tile index");
    fs::create_symlink(output / "missing", output / "trajectories");

    auto first = std::async(std::launch::async, exportMap, input, output, GlobalMapSizeType::TILED);
    auto second = std::async(std::launch::async, exportMap, input, output, GlobalMapSizeType::TILED);
    require(first.get() && second.get(), "Parallel exports failed");
    require(exportMap(input, output, GlobalMapSizeType::SINGLE), "Single-map export failed");
    require(exportMap(input, output, GlobalMapSizeType::SUBMAP), "Submap export failed");

    require(readFile(bag) == "original dataset", "Dataset changed during export");
    require(readFile(output / "README.md") == "previous README", "Old README changed");
    require(readFile(output / "manifest.yaml") == "previous manifest", "Old manifest changed");
    require(readFile(output / "configs") == "existing regular file with the category name", "Old configs entry changed");
    require(readFile(output / "map_tiles" / "tile_index.csv") == "old tile index", "Old tile map changed");
    require(fs::is_symlink(fs::symlink_status(output / "trajectories")) && !fs::exists(output / "missing"),
            "Existing dangling symlink was followed or replaced");

    const std::regex manifest_name(R"(manifest_[0-9]{8}_[0-9]{6}(_[0-9]+)?\.yaml)");
    size_t manifest_count = 0;
    for (const auto& entry : fs::directory_iterator(output)) {
        if (!std::regex_match(entry.path().filename().string(), manifest_name)) continue;
        const auto files = YAML::LoadFile(entry.path().string())["files"].as<std::vector<std::string>>();
        require(files.size() >= 10, "Manifest is missing export entries");
        for (const auto& file : files) {
            require(fs::exists(output / file), "Manifest references a missing export: " + file);
        }
        require(files[0].find("configs_") == 0 && readFile(output / files[0]) == readFile(input / "config.yaml"),
                "Configuration was not copied into its reserved directory");
        ++manifest_count;
    }
    require(manifest_count == 4, "Each export must write its own timestamped manifest");
}

void testFailedExport(const fs::path& directory) {
    const auto input = directory / "missing_submaps";
    const auto output = directory / "failed_export";
    fs::create_directory(input);
    fs::create_directory(output);
    writeFile(output / "original.db3", "keep on error");
    require(!exportMap(input, output, GlobalMapSizeType::SINGLE), "Missing runtime data should fail");
    require(readFile(output / "original.db3") == "keep on error", "Failed export changed an existing file");
    require(fs::directory_iterator(output)->path().filename() == "original.db3" &&
                std::distance(fs::directory_iterator(output), fs::directory_iterator()) == 1,
            "Failed export left an unexpected file");
}

}  // namespace

int main() {
    const auto directory = fs::temp_directory_path() / fs::unique_path("kilo-export-%%%%-%%%%-%%%%");
    if (!fs::create_directory(directory)) return 1;
    int result = 0;
    try {
        const auto input = directory / "input";
        makeRuntimeInput(input);
        testConflictingExports(input, directory / "dataset");
        testFailedExport(directory);
        require(!exportMap(input, input, GlobalMapSizeType::SINGLE), "Using the runtime input as output should fail");
        std::cout << "SLAM export preserves existing data and resolves name collisions\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        result = 1;
    }
    fs::remove_all(directory);
    return result;
}
