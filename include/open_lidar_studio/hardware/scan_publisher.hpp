#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <CYdLidar.h>
#include <open_lidar_studio/ui/ui_state.hpp>

namespace ols::hardware {

/// Snapshot of a single LiDAR scan plus OpenLidarStudio's computed pipeline metadata.
struct ScanSnapshot {
    std::vector<LaserPoint> points;
    float current_rpm{0.0f};
    float r_final{10.0f};
    size_t point_count{0};
    std::vector<ui::TrackedObject> tracked_objects;
    std::array<ui::ZoneAlert, ui::UIState::NUM_ZONES> zones{};
    bool filtered{true};
    bool is_replay{false};
};

/// Remote control command received over UDP by the Tier 2 control listener.
struct RemoteCommand {
    enum class Type {
        StartScan,
        StopScan,
        SetRadiusBounds,
        SetAngularCull,
        SetRpm
    };
    Type type{Type::StartScan};
    float param1{0.0f};
    float param2{0.0f};
};

#pragma pack(push, 1)
/// Compact header for MTU-safe chunked binary UDP frames (Tier 2).
struct UdpBinaryHeader {
    uint32_t magic;           // 0x42534C4F ('OLSB' little-endian)
    uint32_t frame_id;        // Monotonic frame counter
    uint16_t chunk_index;     // 0 .. chunk_count - 1
    uint16_t chunk_count;     // Total chunks in frame
    uint16_t points_in_chunk; // Number of UdpBinaryPoint entries following header
    uint16_t flags;           // Bit 0: filtered, Bit 1: replay, Bit 2: analytics
    float rpm;                // Current LiDAR motor RPM
    float r_final;            // Effective auto-ranger radius (m)
    uint32_t total_points;    // Total valid points across all chunks of frame
};

/// Compact 6-byte binary point representation (angle centi-deg + distance mm + intensity).
struct UdpBinaryPoint {
    uint16_t angle_cdeg; // [0, 35999] -> angle_deg * 100
    uint16_t dist_mm;    // [0, 65535] -> clamped round(range_m * 1000)
    uint16_t intensity;  // [0, 65535] -> clamped intensity
};

/// Header for chunked JSON UDP packets when serialized scan exceeds Ethernet MTU.
struct UdpJsonChunkHeader {
    uint32_t magic;       // 0x43534C4F ('OLSC' little-endian)
    uint32_t frame_id;    // Monotonic frame counter
    uint16_t chunk_index; // 0 .. chunk_count - 1
    uint16_t chunk_count; // Total chunks
};
#pragma pack(pop)

/**
 * Publishes LiDAR scans and computed pipeline analytics to Fleet Portal.
 *
 * Tier 1: POSIX PTY virtual serial (/tmp/openlidar_serial) or custom serial/PTY path
 *         writing newline-delimited JSON with degrees [0, 360) and distance (mm).
 * Tier 2: Cross-platform UDP (compact binary or chunked JSON), TCP NDJSON, pipeline
 *         analytics (RPM, r_final, tracked_objects, zones, intensity), and a UDP
 *         remote control listener.
 */
class ScanPublisher {
public:
    ScanPublisher();
    ~ScanPublisher();

    ScanPublisher(const ScanPublisher&) = delete;
    ScanPublisher& operator=(const ScanPublisher&) = delete;

    void start();
    void stop();

    /// Updates runtime bridge settings (thread-safe).
    void configure(const ui::FleetBridgeConfig& config);

    /// Pushes raw or filtered scan points (thread-safe).
    void pushScan(const std::vector<LaserPoint>& points);

    /// Pushes scan points together with pipeline metadata (thread-safe).
    void pushSnapshot(const ScanSnapshot& snapshot);

    /// Drains any pending remote control commands received from Fleet Portal.
    std::vector<RemoteCommand> pollCommands();

    /// Status accessors for UI display.
    std::string getStatusMessage();
    std::string getActivePtyPath();
    float getActualHz() const;
    uint64_t getFramesSent() const;

    /// Converts radians to normalized degrees in [0, 360).
    static float normalizeAngleDeg(float angle_rad);

    /// Serializes a scan snapshot to newline-delimited JSON in Fleet Portal units.
    static std::string serializeScanJson(const ScanSnapshot& snapshot, bool include_analytics);

    /// Serializes Tier 2 pipeline analytics metadata to a single JSON line.
    static std::string serializeAnalyticsJson(const ScanSnapshot& snapshot, uint32_t frame_id);

    /// Parses a single JSON command payload into RemoteCommand; returns false if invalid.
    static bool parseControlCommand(const std::string& json_payload, RemoteCommand& out_cmd);

private:
    void streamLoop();
    void controlLoop();

    void resetTransports();
    bool ensurePtyOpen(const std::string& link_path);
    void closePty();
    bool ensureSerialOpen(const std::string& path);
    void closeSerial();
    bool ensureNetworkSocket(ui::FleetTransportMode mode, const std::string& host, int port);
    void closeNetworkSocket();

    bool writeLineToFd(int fd, const std::string& payload, bool is_pty);
    bool publishFrame(const ScanSnapshot& snapshot, const ui::FleetBridgeConfig& cfg, uint32_t frame_id);
    bool sendUdpBinary(const ScanSnapshot& snapshot, const ui::FleetBridgeConfig& cfg, uint32_t frame_id);
    bool sendUdpJson(const std::string& json_line, const std::string& host, int port, uint32_t frame_id);
    bool sendTcpLine(const std::string& json_line, const std::string& host, int port);

    void setStatus(const std::string& msg);

    std::atomic<bool> running_{false};
    std::thread stream_thread_;
    std::thread control_thread_;

    std::mutex config_mutex_;
    ui::FleetBridgeConfig config_;
    std::atomic<uint64_t> config_gen_{0};

    std::mutex data_mutex_;
    std::condition_variable data_cv_;
    ScanSnapshot latest_snapshot_;
    uint64_t snapshot_seq_{0};
    uint64_t last_sent_seq_{0};

    std::mutex status_mutex_;
    std::string status_message_{"Disabled"};
    std::string active_pty_path_;

    std::atomic<float> actual_hz_{0.0f};
    std::atomic<uint64_t> frames_sent_{0};

    std::mutex cmd_mutex_;
    std::vector<RemoteCommand> pending_commands_;

    // Transport handles (owned exclusively by streamLoop)
    int pty_master_fd_{-1};
    int pty_slave_fd_{-1};
    std::string pty_link_created_;
    std::string pty_slave_name_;

#ifdef _WIN32
    void* serial_handle_{nullptr};
    uintptr_t net_sock_{~uintptr_t{0}};
#else
    int serial_fd_{-1};
    int net_sock_{-1};
#endif
    std::string open_serial_path_;
    ui::FleetTransportMode open_net_mode_{ui::FleetTransportMode::UDP_Binary};
    std::string open_net_host_;
    int open_net_port_{0};
    bool tcp_connected_{false};
};

} // namespace ols::hardware
