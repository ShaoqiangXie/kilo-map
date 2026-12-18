// Optional GL/UI smoke test. Run with a working DISPLAY; no SLAM node or bag
// recording is started and no existing mapping result is touched.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui_internal.h>
#include <imgui_impl_opengl3.h>
#include "glk/frame_buffer.hpp"
#include "glk/io/png_io.hpp"
#include "guik/viewer/light_viewer.hpp"
#include "viewer/viewer_slam_interface.h"

namespace {
using namespace std::chrono_literals;
void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

class TestViewer : public legkilo::ViewerSlamInterface {
   public:
    using ViewerSlamInterface::ViewerSlamInterface;
    template <class Function>
    auto onUi(Function function) {
        using Result = decltype(function());
        auto task = std::make_shared<std::packaged_task<Result()>>(std::move(function));
        auto result = task->get_future();
        invoke([task] { (*task)(); });
        require(result.wait_for(10s) == std::future_status::ready, "Viewer task timed out (check DISPLAY/OpenGL)");
        return result.get();
    }
};

struct CanvasImage {
    int width = 0, height = 0;
    ImVec2 window_pos, min, max;
    std::vector<unsigned char> pixels;
    size_t colored = 0;
};

CanvasImage readSubmapCanvas() {
    CanvasImage image;
    auto window = ImGui::FindWindowByName("Single Submap");
    if (!window || !window->Active) return image;
    image.window_pos = window->Pos;
    for (const auto& command : window->DrawList->CmdBuffer) {
        if (!command.TextureId || command.TextureId == ImGui::GetIO().Fonts->TexID) continue;
        const GLuint texture = static_cast<GLuint>(reinterpret_cast<intptr_t>(command.TextureId));
        glBindTexture(GL_TEXTURE_2D, texture);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &image.width);
        glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &image.height);
        image.pixels.resize(static_cast<size_t>(image.width) * image.height * 4);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, image.pixels.data());
        glBindTexture(GL_TEXTURE_2D, 0);
        image.min = ImVec2(1e6f, 1e6f);
        image.max = ImVec2(-1e6f, -1e6f);
        for (unsigned int i = 0; i < command.ElemCount; ++i) {
            const auto& vertex = window->DrawList->VtxBuffer[command.VtxOffset + window->DrawList->IdxBuffer[command.IdxOffset + i]];
            image.min.x = std::min(image.min.x, vertex.pos.x);
            image.min.y = std::min(image.min.y, vertex.pos.y);
            image.max.x = std::max(image.max.x, vertex.pos.x);
            image.max.y = std::max(image.max.y, vertex.pos.y);
        }
        for (size_t i = 0; i + 3 < image.pixels.size(); i += 4) {
            const auto red = image.pixels[i], green = image.pixels[i + 1], blue = image.pixels[i + 2];
            if (std::max({red, green, blue}) > 100 && std::max({red, green, blue}) - std::min({red, green, blue}) > 35)
                ++image.colored;
        }
        break;
    }
    return image;
}

void click(TestViewer& viewer, const ImVec2& position) {
    viewer.onUi([&] {
        ImGui::GetIO().AddMousePosEvent(position.x, position.y);
        ImGui::GetIO().AddMouseButtonEvent(0, true);
    });
    viewer.onUi([] {});
    viewer.onUi([] { ImGui::GetIO().AddMouseButtonEvent(0, false); });
    viewer.onUi([] {});
}

void saveImage(const std::string& path, int width, int height, std::vector<unsigned char> pixels) {
    const size_t stride = static_cast<size_t>(width) * 4;
    for (int y = 0; y < height / 2; ++y)
        for (size_t x = 0; x < stride; ++x) std::swap(pixels[y * stride + x], pixels[(height - y - 1) * stride + x]);
    require(glk::save_png(path, width, height, pixels), "Could not save viewer screenshot");
}

void testViewer(TestViewer& viewer, const std::string& output) {
    viewer.start();
    viewer.onUi([] {
        glfwSetWindowTitle(glfwGetCurrentContext(), "LegKILO debug viewport test");
        glfwHideWindow(glfwGetCurrentContext());
    });
    auto cloud = std::make_shared<TestViewer::CloudVec>();
    for (int x = 0; x < 120; ++x) {
        for (int y = 0; y < 80; ++y)
            cloud->emplace_back(x * 0.04f - 2.4f, y * 0.04f - 1.6f, 0.3f * std::sin(x * 0.1f));
    }
    for (const int id : {3, 8}) {
        auto geometry = std::make_shared<TestViewer::CloudVec>(*cloud);
        if (id == 8) {
            for (auto& p : *geometry) { p.x() *= 0.4f; p.z() += p.y() * p.y(); }
        }
        TestViewer::Pose pose = TestViewer::Pose::Identity();
        pose.translation() = Eigen::Vector3d(id * 10.0, id * -3.0, 2.0);
        pose.linear() = Eigen::AngleAxisd(0.3 * id, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        TestViewer::KeyframePoses frames;
        frames.push_back(pose);
        pose.translate(Eigen::Vector3d(0.5, 0, 0));
        frames.push_back(pose);
        viewer.insertFinishedSubmap(id, {frames.front(), frames, geometry});
    }
    viewer.refreshDrawables();
    CanvasImage initial;
    for (int attempt = 0; attempt < 120; ++attempt) {
        initial = viewer.onUi(readSubmapCanvas);
        if (initial.colored > 200) break;
    }
    require(initial.colored > 200, "Single-submap viewport is blank");
    require(initial.colored < static_cast<size_t>(initial.width) * initial.height * 0.6,
            "Points cover the canvas; pixel sizes or camera fitting are incorrect");
    const auto main_model = viewer.onUi([] {
        return guik::LightViewer::instance()->find_drawable("finished_submap_8").first->cast<Eigen::Matrix4f>("model_matrix");
    });
    const auto main_camera = viewer.onUi([] { return guik::LightViewer::instance()->get_camera_control()->view_matrix(); });

    // The actual Previous button, with non-contiguous IDs (3 and 8).
    click(viewer, ImVec2(initial.window_pos.x + 215, initial.window_pos.y + 35));
    const auto previous = viewer.onUi(readSubmapCanvas);
    require(previous.colored > 200 && previous.pixels != initial.pixels, "Previous did not select another submap");
    const auto model_after_selection = viewer.onUi([] {
        return guik::LightViewer::instance()->find_drawable("finished_submap_8").first->cast<Eigen::Matrix4f>("model_matrix");
    });
    require(main_model.isApprox(model_after_selection), "Submap preview changed the main map transform");

    const ImVec2 center((previous.min.x + previous.max.x) * 0.5f, (previous.min.y + previous.max.y) * 0.5f);
    viewer.onUi([&] {
        ImGui::GetIO().AddMousePosEvent(center.x, center.y);
        ImGui::GetIO().AddMouseButtonEvent(0, true);
    });
    viewer.onUi([] {});
    viewer.onUi([&] { ImGui::GetIO().AddMousePosEvent(center.x + 70, center.y + 35); });
    viewer.onUi([] {});
    viewer.onUi([] { ImGui::GetIO().AddMouseButtonEvent(0, false); });
    viewer.onUi([] {});
    const auto rotated = viewer.onUi(readSubmapCanvas);
    require(rotated.pixels != previous.pixels, "Submap orbit control did not change the rendered cloud");
    const auto main_camera_after = viewer.onUi([] { return guik::LightViewer::instance()->get_camera_control()->view_matrix(); });
    require(main_camera.isApprox(main_camera_after), "Submap orbit changed the main camera");
    viewer.onUi([&] {
        saveImage(output + ".submap.png", rotated.width, rotated.height, rotated.pixels);
        int width, height;
        glfwGetFramebufferSize(glfwGetCurrentContext(), &width, &height);
        std::vector<unsigned char> pixels(static_cast<size_t>(width) * height * 4);
        // A hidden window's front buffer can contain unrelated desktop pixels.
        // Render this application's map and ImGui data into an owned FBO instead.
        glk::FrameBuffer capture(Eigen::Vector2i(width, height));
        capture.bind();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        guik::LightViewer::instance()->get_canvas().render_to_screen();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        capture.unbind();
        saveImage(output, width, height, pixels);
    });
    viewer.stop();
}
}  // namespace

int main(int argc, char** argv) {
    const auto directory = std::filesystem::temp_directory_path() / ("legkilo_viewer_test_" + std::to_string(getpid()));
    std::filesystem::create_directories(directory);
    const auto config = directory / "viewer.yaml";
    { std::ofstream out(config); out << "temp_result_save_folder: viewer_test\n"; }
    // ImGui saves its layout in the working directory; isolate it from the user's layout.
    std::filesystem::current_path(directory);
    int result = 0;
    try {
        TestViewer viewer(config.string());
        testViewer(viewer, argc > 1 ? argv[1] : "/tmp/legkilo_viewer_debug.png");
        std::cout << "Single-submap rendering, selection and independent camera passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    std::filesystem::current_path(std::filesystem::temp_directory_path());
    std::filesystem::remove_all(directory);
    return result;
}
