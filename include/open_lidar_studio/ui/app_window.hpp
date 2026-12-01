#pragma once

#include <open_lidar_studio/ui/ui_state.hpp>
#include <open_lidar_studio/ui/panels/viewport_panel.hpp>
#include <open_lidar_studio/ui/panels/control_panel.hpp>
#include <open_lidar_studio/ui/panels/telemetry_panel.hpp>
#include <open_lidar_studio/ui/panels/logging_panel.hpp>
#include <open_lidar_studio/ui/panels/replay_panel.hpp>
#include <open_lidar_studio/hardware/lidar_controller.hpp>
#include <deque>
#include <open_lidar_studio/pipeline/signal_filter.hpp>
#include <open_lidar_studio/pipeline/auto_ranger.hpp>
#include <open_lidar_studio/pipeline/async_logger.hpp>
#include <open_lidar_studio/pipeline/object_tracker.hpp>
#include <open_lidar_studio/pipeline/wall_mapper.hpp>
#include <open_lidar_studio/hardware/led_publisher.hpp>
#include <open_lidar_studio/hardware/scan_publisher.hpp>
#include <open_lidar_studio/rendering/gl_renderer.hpp>
#include <open_lidar_studio/core/audio_manager.hpp>
#include <open_lidar_studio/plugin/plugin_manager.hpp>

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <mutex>

namespace ols::ui {

class AppWindow {
public:
    AppWindow(int width, int height, const char* title);
    ~AppWindow();

    bool initialize();
    void run();

private:
    void renderUI();
    void setupDockspace();
    void processScanData();

    GLFWwindow* window_{nullptr};
    bool imgui_initialized_{false};
    bool glfw_initialized_{false};
    int width_;
    int height_;
    const char* title_;

    UIState state_;
    ViewportPanel viewport_panel_;
    ControlPanel control_panel_;
    TelemetryPanel telemetry_panel_;
    LoggingPanel logging_panel_;
    ReplayPanel replay_panel_;

    hardware::LidarController lidar_controller_;
    pipeline::SignalFilter signal_filter_;
    pipeline::AutoRanger auto_ranger_;
    pipeline::AsyncLogger async_logger_;
    pipeline::ObjectTracker object_tracker_;
    pipeline::WallMapper wall_mapper_;
    hardware::LedPublisher led_publisher_;
    hardware::ScanPublisher scan_publisher_;
    rendering::GLRenderer gl_renderer_;
    core::AudioManager audio_manager_;
    plugin::PluginManager plugin_manager_;
    plugin::PluginContext plugin_context_;
    
    // Concurrency between lidar thread and UI thread
    std::mutex scan_mutex_;
    std::vector<LaserPoint> latest_scan_;
    float latest_rpm_{0.0f};
    uint64_t last_scan_stamp_{0};
    bool new_scan_available_{false};
    int last_replay_frame_{-1};
    
    std::deque<std::vector<core::SerializedPoint>> history_frames_;
    std::vector<core::SerializedPoint> serialized_points_;
    std::vector<rendering::RenderVertex> render_points_;
};

} // namespace ols::ui
