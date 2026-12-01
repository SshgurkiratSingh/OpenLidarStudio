#include <open_lidar_studio/ui/app_window.hpp>
#include <open_lidar_studio/core/math_utils.hpp>
#include <imgui.h>
#include <imgui_internal.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <implot.h>
#include <chrono>
#include <filesystem>
#include <iostream>
#ifdef _WIN32
#include <windows.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#else
#include <unistd.h>
#endif

namespace ols::ui {

namespace {

void ensureAssetsWorkingDirectory() {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (fs::exists("assets/shaders/pointcloud.vert", ec)) {
        return;
    }

    fs::path exe_path;
#ifdef _WIN32
    char buf[MAX_PATH] = {0};
    DWORD len = GetModuleFileNameA(nullptr, buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
        exe_path = fs::path(buf);
    }
#elif defined(__APPLE__)
    char buf[4096] = {0};
    uint32_t size = sizeof(buf);
    if (_NSGetExecutablePath(buf, &size) == 0) {
        exe_path = fs::canonical(buf, ec);
    }
#else
    char buf[4096] = {0};
    ssize_t len = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (len > 0) {
        buf[len] = '\0';
        exe_path = fs::path(buf);
    }
#endif

    if (exe_path.empty()) return;
    fs::path exe_dir = exe_path.parent_path();
    if (fs::exists(exe_dir / "assets/shaders/pointcloud.vert", ec)) {
        fs::current_path(exe_dir, ec);
    } else if (fs::exists(exe_dir.parent_path() / "assets/shaders/pointcloud.vert", ec)) {
        fs::current_path(exe_dir.parent_path(), ec);
    }
}

} // namespace

AppWindow::AppWindow(int width, int height, const char* title)
    : width_(width), height_(height), title_(title) {
}

AppWindow::~AppWindow() {
    scan_publisher_.stop();
    led_publisher_.stop();
    lidar_controller_.disconnect();
    
    if (imgui_initialized_) {
        ImPlot::DestroyContext();
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        imgui_initialized_ = false;
    }
    
    if (window_) {
        glfwDestroyWindow(window_);
        window_ = nullptr;
    }
    if (glfw_initialized_) {
        glfwTerminate();
        glfw_initialized_ = false;
    }
}

bool AppWindow::initialize() {
    ensureAssetsWorkingDirectory();

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return false;
    }
    glfw_initialized_ = true;

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    window_ = glfwCreateWindow(width_, height_, title_, nullptr, nullptr);
    if (!window_) {
        std::cerr << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1); // Enable vsync

    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::cerr << "Failed to initialize GLAD" << std::endl;
        return false;
    }

    if (!audio_manager_.initialize()) {
        std::cerr << "Audio manager failed to initialize, sound alerts will be disabled." << std::endl;
    }

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;

    ImGui::StyleColorsDark();

    ImGui_ImplGlfw_InitForOpenGL(window_, true);
    ImGui_ImplOpenGL3_Init("#version 330");
    imgui_initialized_ = true;

    if (!gl_renderer_.initialize()) {
        std::cerr << "Failed to initialize GLRenderer" << std::endl;
        return false;
    }

    // Connect Lidar Callback
    lidar_controller_.setScanCallback([this](const LaserScan& scan) {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        latest_scan_ = scan.points;
        
        if (last_scan_stamp_ != 0 && scan.stamp > last_scan_stamp_) {
            float dt_sec = (scan.stamp - last_scan_stamp_) / 1e9f;
            if (dt_sec > 0.02f && dt_sec < 2.0f) {
                latest_rpm_ = 60.0f / dt_sec;
            }
        }
        last_scan_stamp_ = scan.stamp;
        
        new_scan_available_ = true;
    });
    
    // Start LED Publisher and Fleet Scan Publisher background threads
    led_publisher_.start();
    scan_publisher_.configure(state_.fleet_bridge);
    scan_publisher_.start();

    // Initialize Plugin System
    plugin_context_.state = &state_;
    plugin_context_.raw_points = &latest_scan_;
    plugin_context_.renderer = &gl_renderer_;
    plugin_context_.lidar = &lidar_controller_;
    plugin_context_.audio = &audio_manager_;
    plugin_manager_.loadPlugins("plugins", &plugin_context_);

    return true;
}

void AppWindow::setupDockspace() {
    ImGuiWindowFlags window_flags = ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoDocking;
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    ImGui::SetNextWindowViewport(viewport->ID);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    window_flags |= ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove;
    window_flags |= ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin("DockSpace", nullptr, window_flags);
    ImGui::PopStyleVar();
    ImGui::PopStyleVar(2);

    ImGuiID dockspace_id = ImGui::GetID("MyDockSpace");
    
    static bool first_time = true;
    if (first_time) {
        first_time = false;
        ImGui::DockBuilderRemoveNode(dockspace_id);
        ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(dockspace_id, viewport->WorkSize);

        // Split: LEFT (25%) | CENTER | RIGHT (22%)
        ImGuiID dock_center = dockspace_id;
        ImGuiID dock_left   = ImGui::DockBuilderSplitNode(dock_center, ImGuiDir_Left,  0.25f, nullptr, &dock_center);
        ImGuiID dock_right  = ImGui::DockBuilderSplitNode(dock_center, ImGuiDir_Right, 0.28f, nullptr, &dock_center);

        // Left sidebar: Control on top, Logging on bottom
        ImGuiID dock_left_bottom;
        ImGuiID dock_left_top = ImGui::DockBuilderSplitNode(dock_left, ImGuiDir_Up, 0.70f, nullptr, &dock_left_bottom);

        // Right sidebar: Telemetry
        // Center: Viewport tab + Replay tab
        ImGui::DockBuilderDockWindow("Control & Toolbar",    dock_left_top);
        ImGui::DockBuilderDockWindow("Logging & Playback",   dock_left_bottom);
        ImGui::DockBuilderDockWindow("Telemetry & Analytics",dock_right);
        ImGui::DockBuilderDockWindow("Replay",               dock_center);
        ImGui::DockBuilderDockWindow("Viewport",             dock_center); // Viewport added last makes it active
        
        ImGui::DockBuilderFinish(dockspace_id);
    }
    
    ImGui::DockSpace(dockspace_id, ImVec2(0.0f, 0.0f), ImGuiDockNodeFlags_None);
    
    ImGui::End();
}

void AppWindow::processScanData() {
    // Apply any remote control commands received via Fleet Portal bridge
    for (const auto& cmd : scan_publisher_.pollCommands()) {
        switch (cmd.type) {
        case hardware::RemoteCommand::Type::StartScan:
            if (state_.is_connected) {
                lidar_controller_.startScan();
                state_.is_scanning = lidar_controller_.isScanning();
            }
            break;
        case hardware::RemoteCommand::Type::StopScan:
            lidar_controller_.stopScan();
            state_.is_scanning = lidar_controller_.isScanning();
            break;
        case hardware::RemoteCommand::Type::SetRadiusBounds:
            state_.min_radius = cmd.param1;
            state_.max_radius = cmd.param2;
            signal_filter_.setRadiusBounds(state_.min_radius, state_.max_radius);
            break;
        case hardware::RemoteCommand::Type::SetAngularCull:
            state_.min_angle_deg = cmd.param1;
            state_.max_angle_deg = cmd.param2;
            signal_filter_.setAngularCullRegion(state_.min_angle_deg, state_.max_angle_deg);
            break;
        case hardware::RemoteCommand::Type::SetRpm:
            state_.target_rpm = cmd.param1;
            if (state_.is_connected) {
                lidar_controller_.setMotorFrequency(state_.target_rpm / 60.0f);
            }
            break;
        }
    }

    scan_publisher_.configure(state_.fleet_bridge);

    std::vector<LaserPoint> current_points;
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        if (new_scan_available_) {
            current_points = latest_scan_;
            state_.current_rpm = latest_rpm_;
            new_scan_available_ = false;
        }
    }

    if (!current_points.empty()) {
        std::vector<LaserPoint> filtered_points;
        signal_filter_.process(current_points, filtered_points);
        
        auto_ranger_.process(filtered_points);

        // Reset zone trigger statuses
        for (int zi = 0; zi < UIState::NUM_ZONES; ++zi) {
            state_.zones[zi].triggered = false;
        }

        // Check if any point triggers zone alerts
        for (const auto& pt : filtered_points) {
            float angle_deg = pt.angle * 180.0f / 3.14159265f;
            if (angle_deg < 0.0f) angle_deg += 360.0f;
            
            for (int zi = 0; zi < UIState::NUM_ZONES; ++zi) {
                auto& z = state_.zones[zi];
                if (!z.enabled) continue;
                
                // Angle wrap check (if min_angle > max_angle, it spans across 0/360 boundary)
                bool angle_match = false;
                if (z.min_angle_deg <= z.max_angle_deg) {
                    angle_match = (angle_deg >= z.min_angle_deg && angle_deg <= z.max_angle_deg);
                } else {
                    angle_match = (angle_deg >= z.min_angle_deg || angle_deg <= z.max_angle_deg);
                }
                
                if (angle_match && pt.range >= z.min_radius && pt.range <= z.max_radius) {
                    z.triggered = true;
                }
            }
        }

        // Trigger Audio Alerts
        for (int zi = 0; zi < UIState::NUM_ZONES; ++zi) {
            if (state_.zones[zi].enabled && state_.zones[zi].triggered && state_.zones[zi].play_sound) {
                audio_manager_.playAlertSound();
                break; // Only play once per frame even if multiple zones trigger
            }
        }

        // Process Person Tracking
        if (state_.enable_person_tracking) {
            float dt = 1.0f / state_.current_rpm * 60.0f; // Approximate dt from RPM, though actual frame time would be better
            if (dt <= 0 || dt > 1.0f) dt = 0.1f; // fallback
            
            object_tracker_.setClusterDistance(state_.track_cluster_dist);
            object_tracker_.setPersonSizeBounds(state_.track_min_size, state_.track_max_size);
            object_tracker_.setMinHits(state_.track_min_hits);
            object_tracker_.process(filtered_points, dt, state_.tracked_objects);
        } else {
            state_.tracked_objects.clear();
        }
        
        // Addressable LED Wall Mapping & Publishing
        float wall_dt = 1.0f / 60.0f; // Approximate for UI rate
        if (state_.current_rpm > 10.0f) {
            wall_dt = (1.0f / state_.current_rpm) * 60.0f;
        }
        wall_mapper_.process(state_, filtered_points, wall_dt);
        if (state_.led_wall.enabled) {
            led_publisher_.setRGBBuffer(wall_mapper_.getRGBBuffer());
        }
        state_.discovered_node_ip = led_publisher_.getDiscoveredIP();
        state_.udp_status_message = led_publisher_.getStatusMessage();

        state_.point_count = filtered_points.size();
        state_.r_inst = auto_ranger_.getInstRange();
        state_.r_smooth = auto_ranger_.getSmoothRange();
        state_.alpha_adaptive = auto_ranger_.getAlphaAdaptive();
        state_.r_final = auto_ranger_.getFinalRange();

        // Publish live scan + pipeline analytics to Fleet Portal bridge
        if (state_.fleet_bridge.enabled) {
            hardware::ScanSnapshot snapshot;
            snapshot.points = state_.fleet_bridge.use_filtered_points ? filtered_points : current_points;
            snapshot.current_rpm = state_.current_rpm;
            snapshot.r_final = state_.r_final;
            snapshot.point_count = snapshot.points.size();
            snapshot.tracked_objects = state_.tracked_objects;
            snapshot.zones = state_.zones;
            snapshot.filtered = state_.fleet_bridge.use_filtered_points;
            snapshot.is_replay = false;
            scan_publisher_.pushSnapshot(snapshot);
        }
        
        gl_renderer_.setMaxRange(state_.r_final);
        gl_renderer_.setColorMode(state_.color_mode);
        gl_renderer_.setHistoryDecay(state_.history_decay);

        serialized_points_.clear();
        serialized_points_.reserve(filtered_points.size());
        for (const auto& pt : filtered_points) {
            float x, y;
            core::MathUtils::polarToCartesian(pt.range, pt.angle, x, y);
            serialized_points_.push_back({x, y, pt.range, pt.angle, pt.intensity});
        }
        
        history_frames_.push_back(serialized_points_);
        size_t max_history = state_.enable_history ? static_cast<size_t>(state_.history_length) : 1;
        while (history_frames_.size() > max_history) {
            history_frames_.pop_front();
        }

        size_t total_render_pts = 0;
        for (const auto& hf : history_frames_) {
            total_render_pts += hf.size();
        }
        render_points_.clear();
        render_points_.reserve(total_render_pts);
        for (size_t i = 0; i < history_frames_.size(); ++i) {
            float age = 0.0f;
            if (history_frames_.size() > 1) {
                age = 1.0f - (static_cast<float>(i) / static_cast<float>(history_frames_.size() - 1));
            }
            
            for (const auto& pt : history_frames_[i]) {
                render_points_.push_back({pt.x, pt.y, pt.intensity, pt.range, age});
            }
        }
        
        gl_renderer_.updatePointCloud(render_points_);
        state_.time_since_last_scan = 0.0f;

        if (state_.is_logging) {
            pipeline::LogFrame frame;
            static uint64_t current_frame_index = 0;
            frame.header.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            frame.header.frame_index = current_frame_index++;
            frame.header.motor_rpm = state_.current_rpm;
            frame.header.r_inst = state_.r_inst;
            frame.header.r_smooth = state_.r_smooth;
            frame.header.delta_r = auto_ranger_.getDeltaR();
            frame.header.alpha_adaptive = state_.alpha_adaptive;
            frame.header.point_count = static_cast<uint32_t>(serialized_points_.size());
            frame.points = serialized_points_;
            
            async_logger_.enqueueFrame(frame);
        }
    } else if (state_.fleet_bridge.enabled && state_.fleet_bridge.stream_replay &&
               !state_.is_scanning && replay_panel_.hasLoadedFrame()) {
        const int frame_idx = replay_panel_.getCurrentFrameIndex();
        if (replay_panel_.isPlaying() || frame_idx != last_replay_frame_) {
            if (const auto* rf = replay_panel_.getCurrentFrame()) {
                hardware::ScanSnapshot snapshot;
                snapshot.points.reserve(rf->points.size());
                for (const auto& sp : rf->points) {
                    LaserPoint lp{};
                    lp.angle = sp.angle;
                    lp.range = sp.range;
                    lp.intensity = sp.intensity;
                    snapshot.points.push_back(lp);
                }
                snapshot.current_rpm = rf->header.motor_rpm;
                snapshot.r_final = rf->header.r_smooth > 0.0f ? rf->header.r_smooth : rf->header.r_inst;
                snapshot.point_count = snapshot.points.size();
                snapshot.filtered = true;
                snapshot.is_replay = true;
                scan_publisher_.pushSnapshot(snapshot);
                last_replay_frame_ = frame_idx;
            }
        }
    }

    state_.fleet_bridge.status_message = scan_publisher_.getStatusMessage();
    state_.fleet_bridge.active_pty_path = scan_publisher_.getActivePtyPath();
    state_.fleet_bridge.actual_hz = scan_publisher_.getActualHz();
    state_.fleet_bridge.frames_sent = scan_publisher_.getFramesSent();

    // Update time history
    float delta_time = ImGui::GetIO().DeltaTime;
    state_.current_time += delta_time;
    if (current_points.empty()) {
        if (state_.is_scanning) {
            state_.time_since_last_scan += delta_time;
            if (state_.time_since_last_scan > 2.0f) {
                state_.current_rpm = 0.0f;
                state_.point_count = 0;
            }
        } else {
            state_.time_since_last_scan = 0.0f;
            last_scan_stamp_ = 0;
        }
    }
    if (state_.is_logging) {
        state_.log_duration += delta_time;
    }
    
    plugin_manager_.updateAll(delta_time);
    
    // Decimate history updates to e.g. 10 Hz
    static float history_timer = 0.0f;
    history_timer += delta_time;
    if (history_timer >= 0.1f) {
        history_timer = 0.0f;
        state_.time_history.push_back(state_.current_time);
        state_.r_inst_history.push_back(state_.r_inst);
        state_.r_smooth_history.push_back(state_.r_smooth);
        state_.alpha_history.push_back(state_.alpha_adaptive);
        state_.point_history.push_back(static_cast<float>(state_.point_count));
        
        if (state_.time_history.size() > 500) {
            state_.time_history.erase(state_.time_history.begin());
            state_.r_inst_history.erase(state_.r_inst_history.begin());
            state_.r_smooth_history.erase(state_.r_smooth_history.begin());
            state_.alpha_history.erase(state_.alpha_history.begin());
            state_.point_history.erase(state_.point_history.begin());
        }
    }
}

void AppWindow::renderUI() {
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    setupDockspace();

    control_panel_.render(state_, lidar_controller_, signal_filter_, auto_ranger_);
    telemetry_panel_.render(state_);
    logging_panel_.render(state_, async_logger_);
    viewport_panel_.render(state_, gl_renderer_);
    replay_panel_.render(state_, gl_renderer_);

    plugin_manager_.renderUIAll();

    ImGui::Render();
}

void AppWindow::run() {
    while (!glfwWindowShouldClose(window_)) {
        glfwPollEvents();

        processScanData();

        renderUI();

        int display_w, display_h;
        glfwGetFramebufferSize(window_, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        
        ImGuiIO& io = ImGui::GetIO();
        if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable) {
            GLFWwindow* backup_current_context = glfwGetCurrentContext();
            ImGui::UpdatePlatformWindows();
            ImGui::RenderPlatformWindowsDefault();
            glfwMakeContextCurrent(backup_current_context);
        }

        glfwSwapBuffers(window_);
    }
}

} // namespace ols::ui
