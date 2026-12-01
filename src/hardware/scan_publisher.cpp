#include <open_lidar_studio/hardware/scan_publisher.hpp>
#include <open_lidar_studio/core/math_utils.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#pragma comment(lib, "ws2_32.lib")
using socklen_t = int;
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace ols::hardware {

namespace {

constexpr size_t kMaxUdpPayloadBytes = 1400;
constexpr uint32_t kUdpBinaryMagic = 0x42534C4Fu;    // 'OLSB' little-endian
constexpr uint32_t kUdpJsonChunkMagic = 0x43534C4Fu; // 'OLSC' little-endian

void closeSocketNative(
#ifdef _WIN32
    uintptr_t& sock
#else
    int& sock
#endif
) {
#ifdef _WIN32
    if (sock != static_cast<uintptr_t>(INVALID_SOCKET)) {
        closesocket(static_cast<SOCKET>(sock));
        sock = static_cast<uintptr_t>(INVALID_SOCKET);
    }
#else
    if (sock >= 0) {
        ::close(sock);
        sock = -1;
    }
#endif
}

bool isValidSocket(
#ifdef _WIN32
    uintptr_t sock
#else
    int sock
#endif
) {
#ifdef _WIN32
    return sock != static_cast<uintptr_t>(INVALID_SOCKET);
#else
    return sock >= 0;
#endif
}

bool resolveIpv4Endpoint(const std::string& host, int port, sockaddr_in& out_addr) {
    if (host.empty() || port <= 0 || port > 65535) {
        return false;
    }
    std::memset(&out_addr, 0, sizeof(out_addr));
    out_addr.sin_family = AF_INET;
    out_addr.sin_port = htons(static_cast<uint16_t>(port));

    if (inet_pton(AF_INET, host.c_str(), &out_addr.sin_addr) == 1) {
        return true;
    }

    struct addrinfo hints{};
    hints.ai_family = AF_INET;
    struct addrinfo* res = nullptr;
    if (getaddrinfo(host.c_str(), nullptr, &hints, &res) == 0 && res != nullptr) {
        auto* ipv4 = reinterpret_cast<sockaddr_in*>(res->ai_addr);
        out_addr.sin_addr = ipv4->sin_addr;
        freeaddrinfo(res);
        return true;
    }
    if (res != nullptr) {
        freeaddrinfo(res);
    }
    return false;
}

void appendFormatted(std::string& dst, const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int n = std::vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0) {
        size_t count = std::min(static_cast<size_t>(n), sizeof(buf) - 1);
        dst.append(buf, count);
    }
}

void appendAnalyticsFields(std::string& out, const ScanSnapshot& snapshot) {
    appendFormatted(out,
                    ",\"rpm\":%.1f,\"r_final\":%.2f,\"point_count\":%zu,"
                    "\"source\":\"%s\",\"filtered\":%s",
                    snapshot.current_rpm,
                    snapshot.r_final,
                    snapshot.point_count,
                    snapshot.is_replay ? "replay" : "live",
                    snapshot.filtered ? "true" : "false");

    out += ",\"tracked_objects\":[";
    for (size_t i = 0; i < snapshot.tracked_objects.size(); ++i) {
        const auto& obj = snapshot.tracked_objects[i];
        if (i > 0) out.push_back(',');
        appendFormatted(out,
                        "{\"id\":%d,\"center_x\":%.3f,\"center_y\":%.3f,"
                        "\"radius\":%.3f,\"velocity_x\":%.3f,\"velocity_y\":%.3f,"
                        "\"is_confirmed\":%s}",
                        obj.id,
                        obj.center_x,
                        obj.center_y,
                        obj.radius,
                        obj.velocity_x,
                        obj.velocity_y,
                        obj.is_confirmed ? "true" : "false");
    }
    out += "],\"zones\":[";
    for (size_t i = 0; i < snapshot.zones.size(); ++i) {
        const auto& z = snapshot.zones[i];
        if (i > 0) out.push_back(',');
        appendFormatted(out,
                        "{\"id\":%zu,\"enabled\":%s,\"triggered\":%s,"
                        "\"min_radius\":%.2f,\"max_radius\":%.2f,"
                        "\"min_angle_deg\":%.1f,\"max_angle_deg\":%.1f}",
                        i,
                        z.enabled ? "true" : "false",
                        z.triggered ? "true" : "false",
                        z.min_radius,
                        z.max_radius,
                        z.min_angle_deg,
                        z.max_angle_deg);
    }
    out.push_back(']');
}

bool extractJsonString(const std::string& json, const char* key, std::string& out_val) {
    std::string pattern = std::string("\"") + key + "\"";
    size_t pos = json.find(pattern);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + pattern.size());
    if (pos == std::string::npos) return false;
    size_t q1 = json.find('"', pos + 1);
    if (q1 == std::string::npos) return false;
    size_t q2 = json.find('"', q1 + 1);
    if (q2 == std::string::npos) return false;
    out_val = json.substr(q1 + 1, q2 - q1 - 1);
    return true;
}

bool extractJsonFloat(const std::string& json, const char* key, float& out_val) {
    std::string pattern = std::string("\"") + key + "\"";
    size_t pos = json.find(pattern);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + pattern.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) {
        ++pos;
    }
    if (pos >= json.size()) return false;
    char* endptr = nullptr;
    float parsed = std::strtof(json.c_str() + pos, &endptr);
    if (endptr == json.c_str() + pos || !std::isfinite(parsed)) {
        return false;
    }
    out_val = parsed;
    return true;
}

} // namespace

ScanPublisher::ScanPublisher() {
#ifdef _WIN32
    WSADATA wsaData;
    WSAStartup(MAKEWORD(2, 2), &wsaData);
#endif
}

ScanPublisher::~ScanPublisher() {
    stop();
#ifdef _WIN32
    WSACleanup();
#endif
}

void ScanPublisher::start() {
    if (running_.exchange(true)) {
        return;
    }
    stream_thread_ = std::thread(&ScanPublisher::streamLoop, this);
    control_thread_ = std::thread(&ScanPublisher::controlLoop, this);
}

void ScanPublisher::stop() {
    if (!running_.exchange(false)) {
        return;
    }
    data_cv_.notify_all();
    if (stream_thread_.joinable()) {
        stream_thread_.join();
    }
    if (control_thread_.joinable()) {
        control_thread_.join();
    }
    resetTransports();
}

void ScanPublisher::configure(const ui::FleetBridgeConfig& config) {
    bool changed = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        if (config_.enabled != config.enabled ||
            config_.transport_mode != config.transport_mode ||
            config_.pty_link_path != config.pty_link_path ||
            config_.custom_serial_path != config.custom_serial_path ||
            config_.use_filtered_points != config.use_filtered_points ||
            config_.stream_hz != config.stream_hz ||
            config_.udp_host != config.udp_host ||
            config_.udp_port != config.udp_port ||
            config_.include_analytics != config.include_analytics ||
            config_.stream_replay != config.stream_replay ||
            config_.enable_control_listener != config.enable_control_listener ||
            config_.control_port != config.control_port) {
            config_ = config;
            config_.stream_hz = std::clamp(config_.stream_hz, 1, 60);
            config_.udp_port = std::clamp(config_.udp_port, 1, 65535);
            config_.control_port = std::clamp(config_.control_port, 1, 65535);
            changed = true;
        }
    }
    if (changed) {
        config_gen_.fetch_add(1, std::memory_order_release);
        data_cv_.notify_all();
    }
}

void ScanPublisher::pushScan(const std::vector<LaserPoint>& points) {
    ScanSnapshot snapshot;
    snapshot.points = points;
    snapshot.point_count = points.size();
    pushSnapshot(snapshot);
}

void ScanPublisher::pushSnapshot(const ScanSnapshot& snapshot) {
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_snapshot_ = snapshot;
        ++snapshot_seq_;
    }
    data_cv_.notify_one();
}

std::vector<RemoteCommand> ScanPublisher::pollCommands() {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    std::vector<RemoteCommand> cmds;
    cmds.swap(pending_commands_);
    return cmds;
}

std::string ScanPublisher::getStatusMessage() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return status_message_;
}

std::string ScanPublisher::getActivePtyPath() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return active_pty_path_;
}

float ScanPublisher::getActualHz() const {
    return actual_hz_.load(std::memory_order_relaxed);
}

uint64_t ScanPublisher::getFramesSent() const {
    return frames_sent_.load(std::memory_order_relaxed);
}

void ScanPublisher::setStatus(const std::string& msg) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_message_ = msg;
}

float ScanPublisher::normalizeAngleDeg(float angle_rad) {
    float deg = std::fmod(core::MathUtils::radiansToDegrees(angle_rad), 360.0f);
    if (deg < 0.0f) {
        deg += 360.0f;
    }
    if (deg >= 360.0f || deg == -0.0f) {
        deg = 0.0f;
    }
    return deg;
}

std::string ScanPublisher::serializeScanJson(const ScanSnapshot& snapshot, bool include_analytics) {
    std::string out;
    out.reserve(snapshot.points.size() * (include_analytics ? 54 : 36) + 512);
    out += "{\"points\":[";

    bool first = true;
    for (const auto& pt : snapshot.points) {
        if (!std::isfinite(pt.range) || !std::isfinite(pt.angle) || pt.range <= 0.0f) {
            continue;
        }
        const float angle_deg = normalizeAngleDeg(pt.angle);
        const float dist_mm = pt.range * 1000.0f;
        if (!first) {
            out.push_back(',');
        }
        first = false;

        if (include_analytics) {
            const float intensity = std::isfinite(pt.intensity) ? pt.intensity : 0.0f;
            appendFormatted(out,
                            "{\"angle\":%.2f,\"distance\":%.1f,\"intensity\":%.1f}",
                            angle_deg,
                            dist_mm,
                            intensity);
        } else {
            appendFormatted(out, "{\"angle\":%.2f,\"distance\":%.1f}", angle_deg, dist_mm);
        }
    }
    out.push_back(']');

    if (include_analytics) {
        appendAnalyticsFields(out, snapshot);
    }

    out += "}\n";
    return out;
}

std::string ScanPublisher::serializeAnalyticsJson(const ScanSnapshot& snapshot, uint32_t frame_id) {
    std::string out;
    out.reserve(512);
    appendFormatted(out, "{\"type\":\"analytics\",\"frame_id\":%u", frame_id);
    appendAnalyticsFields(out, snapshot);
    out += "}\n";
    return out;
}

bool ScanPublisher::parseControlCommand(const std::string& json_payload, RemoteCommand& out_cmd) {
    std::string cmd;
    if (!extractJsonString(json_payload, "cmd", cmd)) {
        return false;
    }
    if (cmd == "start_scan") {
        out_cmd.type = RemoteCommand::Type::StartScan;
        return true;
    }
    if (cmd == "stop_scan") {
        out_cmd.type = RemoteCommand::Type::StopScan;
        return true;
    }
    if (cmd == "set_radius_bounds") {
        float min_r = 0.0f;
        float max_r = 100.0f;
        if (!extractJsonFloat(json_payload, "min", min_r) ||
            !extractJsonFloat(json_payload, "max", max_r)) {
            return false;
        }
        out_cmd.type = RemoteCommand::Type::SetRadiusBounds;
        out_cmd.param1 = std::max(0.0f, min_r);
        out_cmd.param2 = std::max(out_cmd.param1 + 0.05f, max_r);
        return true;
    }
    if (cmd == "set_angular_cull") {
        float min_a = 0.0f;
        float max_a = 360.0f;
        if (!extractJsonFloat(json_payload, "min", min_a) ||
            !extractJsonFloat(json_payload, "max", max_a)) {
            return false;
        }
        out_cmd.type = RemoteCommand::Type::SetAngularCull;
        out_cmd.param1 = std::clamp(min_a, 0.0f, 360.0f);
        out_cmd.param2 = std::clamp(max_a, 0.0f, 360.0f);
        return true;
    }
    if (cmd == "set_rpm") {
        float rpm = 600.0f;
        if (!extractJsonFloat(json_payload, "rpm", rpm)) {
            return false;
        }
        out_cmd.type = RemoteCommand::Type::SetRpm;
        out_cmd.param1 = std::clamp(rpm, 300.0f, 900.0f);
        return true;
    }
    return false;
}

void ScanPublisher::resetTransports() {
    closePty();
    closeSerial();
    closeNetworkSocket();
}

bool ScanPublisher::ensurePtyOpen(const std::string& link_path) {
#ifdef _WIN32
    (void)link_path;
    setStatus("PTY unsupported on Windows; use UDP/TCP/COM");
    return false;
#else
    if (pty_master_fd_ >= 0 && pty_link_created_ == link_path) {
        return true;
    }
    closePty();

    int master_fd = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master_fd < 0) {
        setStatus(std::string("posix_openpt failed: ") + std::strerror(errno));
        return false;
    }
    if (::grantpt(master_fd) != 0 || ::unlockpt(master_fd) != 0) {
        setStatus(std::string("PTY setup failed: ") + std::strerror(errno));
        ::close(master_fd);
        return false;
    }

    const char* slave_name = ::ptsname(master_fd);
    if (slave_name == nullptr) {
        setStatus("ptsname failed");
        ::close(master_fd);
        return false;
    }

    int slave_fd = ::open(slave_name, O_RDWR | O_NOCTTY);
    if (slave_fd < 0) {
        setStatus(std::string("Failed to open PTY slave: ") + std::strerror(errno));
        ::close(master_fd);
        return false;
    }

    struct termios tio{};
    if (::tcgetattr(slave_fd, &tio) == 0) {
        tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
        tio.c_oflag &= ~OPOST;
        tio.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
        tio.c_cflag &= ~(CSIZE | PARENB);
        tio.c_cflag |= CS8;
        ::tcsetattr(slave_fd, TCSANOW, &tio);
    }

    int flags = ::fcntl(master_fd, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(master_fd, F_SETFL, flags | O_NONBLOCK);
    }

    if (!link_path.empty()) {
        struct stat st{};
        if (::lstat(link_path.c_str(), &st) == 0) {
            if (S_ISLNK(st.st_mode)) {
                ::unlink(link_path.c_str());
            } else {
                setStatus("PTY symlink path exists and is not a symlink");
                ::close(slave_fd);
                ::close(master_fd);
                return false;
            }
        }
        if (::symlink(slave_name, link_path.c_str()) != 0) {
            setStatus(std::string("Failed to create symlink ") + link_path + ": " + std::strerror(errno));
            ::close(slave_fd);
            ::close(master_fd);
            return false;
        }
    }

    pty_master_fd_ = master_fd;
    pty_slave_fd_ = slave_fd;
    pty_slave_name_ = slave_name;
    pty_link_created_ = link_path;

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        active_pty_path_ = pty_slave_name_;
        status_message_ = "PTY active: " + (link_path.empty() ? pty_slave_name_ : link_path);
    }
    return true;
#endif
}

void ScanPublisher::closePty() {
#ifndef _WIN32
    if (!pty_link_created_.empty()) {
        struct stat st{};
        if (::lstat(pty_link_created_.c_str(), &st) == 0 && S_ISLNK(st.st_mode)) {
            char target[512];
            ssize_t len = ::readlink(pty_link_created_.c_str(), target, sizeof(target) - 1);
            if (len > 0) {
                target[len] = '\0';
                if (pty_slave_name_ == target) {
                    ::unlink(pty_link_created_.c_str());
                }
            }
        }
        pty_link_created_.clear();
    }
    pty_slave_name_.clear();

    if (pty_slave_fd_ >= 0) {
        ::close(pty_slave_fd_);
        pty_slave_fd_ = -1;
    }
    if (pty_master_fd_ >= 0) {
        ::close(pty_master_fd_);
        pty_master_fd_ = -1;
    }
#endif
    std::lock_guard<std::mutex> lock(status_mutex_);
    active_pty_path_.clear();
}

bool ScanPublisher::ensureSerialOpen(const std::string& path) {
    if (path.empty()) {
        setStatus("Custom serial path is empty");
        return false;
    }
#ifdef _WIN32
    if (serial_handle_ != nullptr && open_serial_path_ == path) {
        return true;
    }
    closeSerial();
    HANDLE h = CreateFileA(path.c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        setStatus("Failed to open serial port: " + path);
        return false;
    }
    serial_handle_ = h;
    open_serial_path_ = path;
    setStatus("Serial active: " + path);
    return true;
#else
    if (serial_fd_ >= 0 && open_serial_path_ == path) {
        return true;
    }
    closeSerial();
    int fd = ::open(path.c_str(), O_WRONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        setStatus(std::string("Failed to open ") + path + ": " + std::strerror(errno));
        return false;
    }
    if (::isatty(fd)) {
        struct termios tio{};
        if (::tcgetattr(fd, &tio) == 0) {
            tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
            tio.c_oflag &= ~OPOST;
            tio.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            tio.c_cflag &= ~(CSIZE | PARENB);
            tio.c_cflag |= CS8;
            ::tcsetattr(fd, TCSANOW, &tio);
        }
    }
    serial_fd_ = fd;
    open_serial_path_ = path;
    setStatus("Serial active: " + path);
    return true;
#endif
}

void ScanPublisher::closeSerial() {
#ifdef _WIN32
    if (serial_handle_ != nullptr) {
        CloseHandle(static_cast<HANDLE>(serial_handle_));
        serial_handle_ = nullptr;
    }
#else
    if (serial_fd_ >= 0) {
        ::close(serial_fd_);
        serial_fd_ = -1;
    }
#endif
    open_serial_path_.clear();
}

bool ScanPublisher::ensureNetworkSocket(ui::FleetTransportMode mode, const std::string& host, int port) {
    if (isValidSocket(net_sock_) && open_net_mode_ == mode &&
        open_net_host_ == host && open_net_port_ == port) {
        if (mode != ui::FleetTransportMode::TCP_NDJSON || tcp_connected_) {
            return true;
        }
    } else {
        closeNetworkSocket();
    }

    const bool is_tcp = (mode == ui::FleetTransportMode::TCP_NDJSON);
    auto raw_sock = ::socket(AF_INET, is_tcp ? SOCK_STREAM : SOCK_DGRAM, 0);
#ifdef _WIN32
    if (raw_sock == INVALID_SOCKET) {
        setStatus("Failed to create network socket");
        return false;
    }
    net_sock_ = static_cast<uintptr_t>(raw_sock);
#else
    if (raw_sock < 0) {
        setStatus(std::string("Socket error: ") + std::strerror(errno));
        return false;
    }
    net_sock_ = raw_sock;
#ifdef SO_NOSIGNAL
    int yes = 1;
    ::setsockopt(net_sock_, SOL_SOCKET, SO_NOSIGNAL, &yes, sizeof(yes));
#endif
#endif

    open_net_mode_ = mode;
    open_net_host_ = host;
    open_net_port_ = port;

    if (is_tcp) {
        sockaddr_in addr{};
        if (!resolveIpv4Endpoint(host, port, addr)) {
            setStatus("Invalid TCP host/port: " + host + ":" + std::to_string(port));
            closeNetworkSocket();
            return false;
        }
#ifdef _WIN32
        DWORD timeout_ms = 250;
        setsockopt(static_cast<SOCKET>(net_sock_), SOL_SOCKET, SO_SNDTIMEO,
                   reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
#else
        struct timeval tv{0, 250000};
        ::setsockopt(net_sock_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#endif
        if (::connect(
#ifdef _WIN32
                static_cast<SOCKET>(net_sock_),
#else
                net_sock_,
#endif
                reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
            setStatus("TCP waiting for " + host + ":" + std::to_string(port));
            closeNetworkSocket();
            return false;
        }
        tcp_connected_ = true;
        setStatus("TCP connected to " + host + ":" + std::to_string(port));
    } else {
        const char* label = (mode == ui::FleetTransportMode::UDP_Binary) ? "UDP Binary -> " : "UDP JSON -> ";
        setStatus(std::string(label) + host + ":" + std::to_string(port));
    }
    return true;
}

void ScanPublisher::closeNetworkSocket() {
    closeSocketNative(net_sock_);
    tcp_connected_ = false;
    open_net_host_.clear();
    open_net_port_ = 0;
}

bool ScanPublisher::writeLineToFd(int fd, const std::string& payload, bool is_pty) {
#ifdef _WIN32
    (void)fd;
    (void)payload;
    (void)is_pty;
    return false;
#else
    if (fd < 0 || payload.empty()) {
        return false;
    }
    size_t total_written = 0;
    while (total_written < payload.size() && running_.load(std::memory_order_relaxed)) {
        ssize_t n = ::write(fd, payload.data() + total_written, payload.size() - total_written);
        if (n > 0) {
            total_written += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLOUT;
            int pr = ::poll(&pfd, 1, 15);
            if (pr > 0 && (pfd.revents & POLLOUT)) {
                continue;
            }
            // No reader draining buffer: discard partial frame cleanly so next reader sees fresh lines.
            if (is_pty && pty_slave_fd_ >= 0) {
                ::tcflush(pty_slave_fd_, TCIFLUSH);
                setStatus("PTY waiting for reader (" +
                          (pty_link_created_.empty() ? pty_slave_name_ : pty_link_created_) + ")");
            } else {
                setStatus("Serial write buffer full (EAGAIN)");
            }
            return false;
        }
        setStatus(std::string("Write error: ") + std::strerror(errno));
        return false;
    }
    return total_written == payload.size();
#endif
}

bool ScanPublisher::sendUdpBinary(const ScanSnapshot& snapshot,
                                  const ui::FleetBridgeConfig& cfg,
                                  uint32_t frame_id) {
    if (!ensureNetworkSocket(cfg.transport_mode, cfg.udp_host, cfg.udp_port)) {
        return false;
    }
    sockaddr_in dest{};
    if (!resolveIpv4Endpoint(cfg.udp_host, cfg.udp_port, dest)) {
        setStatus("Invalid UDP target: " + cfg.udp_host);
        return false;
    }

    std::vector<UdpBinaryPoint> bin_pts;
    bin_pts.reserve(snapshot.points.size());
    for (const auto& pt : snapshot.points) {
        if (!std::isfinite(pt.range) || !std::isfinite(pt.angle) || pt.range <= 0.0f) {
            continue;
        }
        const float angle_deg = normalizeAngleDeg(pt.angle);
        const float dist_mm_f = std::clamp(pt.range * 1000.0f, 0.0f, 65535.0f);
        const float inten_f = std::isfinite(pt.intensity) ? std::clamp(pt.intensity, 0.0f, 65535.0f) : 0.0f;
        UdpBinaryPoint bp{};
        bp.angle_cdeg = static_cast<uint16_t>(std::min(35999.0f, std::round(angle_deg * 100.0f)));
        bp.dist_mm = static_cast<uint16_t>(std::round(dist_mm_f));
        bp.intensity = static_cast<uint16_t>(std::round(inten_f));
        bin_pts.push_back(bp);
    }

    constexpr size_t kMaxPtsPerPacket = (kMaxUdpPayloadBytes - sizeof(UdpBinaryHeader)) / sizeof(UdpBinaryPoint);
    const size_t total_pts = bin_pts.size();
    const uint16_t chunk_count = static_cast<uint16_t>(
        std::max<size_t>(1, (total_pts + kMaxPtsPerPacket - 1) / kMaxPtsPerPacket));

    std::vector<uint8_t> pkt;
    pkt.reserve(kMaxUdpPayloadBytes);

    for (uint16_t chunk = 0; chunk < chunk_count; ++chunk) {
        const size_t start = static_cast<size_t>(chunk) * kMaxPtsPerPacket;
        const size_t count = std::min(kMaxPtsPerPacket, total_pts > start ? (total_pts - start) : 0);

        UdpBinaryHeader hdr{};
        hdr.magic = kUdpBinaryMagic;
        hdr.frame_id = frame_id;
        hdr.chunk_index = chunk;
        hdr.chunk_count = chunk_count;
        hdr.points_in_chunk = static_cast<uint16_t>(count);
        hdr.flags = static_cast<uint16_t>(
            (snapshot.filtered ? 1u : 0u) |
            (snapshot.is_replay ? 2u : 0u) |
            (cfg.include_analytics ? 4u : 0u));
        hdr.rpm = snapshot.current_rpm;
        hdr.r_final = snapshot.r_final;
        hdr.total_points = static_cast<uint32_t>(total_pts);

        pkt.resize(sizeof(UdpBinaryHeader) + count * sizeof(UdpBinaryPoint));
        std::memcpy(pkt.data(), &hdr, sizeof(UdpBinaryHeader));
        if (count > 0) {
            std::memcpy(pkt.data() + sizeof(UdpBinaryHeader),
                        bin_pts.data() + start,
                        count * sizeof(UdpBinaryPoint));
        }

        const auto sent = ::sendto(
#ifdef _WIN32
            static_cast<SOCKET>(net_sock_),
            reinterpret_cast<const char*>(pkt.data()),
            static_cast<int>(pkt.size()),
#else
            net_sock_,
            pkt.data(),
            pkt.size(),
#endif
            0,
            reinterpret_cast<const sockaddr*>(&dest),
            sizeof(dest));
        if (sent < 0) {
            setStatus("UDP send failed");
            return false;
        }
    }

    if (cfg.include_analytics) {
        std::string analytics = serializeAnalyticsJson(snapshot, frame_id);
        if (analytics.size() <= kMaxUdpPayloadBytes) {
            ::sendto(
#ifdef _WIN32
                static_cast<SOCKET>(net_sock_),
                analytics.data(),
                static_cast<int>(analytics.size()),
#else
                net_sock_,
                analytics.data(),
                analytics.size(),
#endif
                0,
                reinterpret_cast<const sockaddr*>(&dest),
                sizeof(dest));
        }
    }

    setStatus("UDP Binary -> " + cfg.udp_host + ":" + std::to_string(cfg.udp_port));
    return true;
}

bool ScanPublisher::sendUdpJson(const std::string& json_line,
                                const std::string& host,
                                int port,
                                uint32_t frame_id) {
    if (!ensureNetworkSocket(ui::FleetTransportMode::UDP_JSON, host, port)) {
        return false;
    }
    sockaddr_in dest{};
    if (!resolveIpv4Endpoint(host, port, dest)) {
        setStatus("Invalid UDP target: " + host);
        return false;
    }

    if (json_line.size() <= kMaxUdpPayloadBytes) {
        const auto sent = ::sendto(
#ifdef _WIN32
            static_cast<SOCKET>(net_sock_),
            json_line.data(),
            static_cast<int>(json_line.size()),
#else
            net_sock_,
            json_line.data(),
            json_line.size(),
#endif
            0,
            reinterpret_cast<const sockaddr*>(&dest),
            sizeof(dest));
        if (sent < 0) {
            setStatus("UDP JSON send failed");
            return false;
        }
    } else {
        constexpr size_t kChunkBody = kMaxUdpPayloadBytes - sizeof(UdpJsonChunkHeader);
        const uint16_t chunk_count = static_cast<uint16_t>((json_line.size() + kChunkBody - 1) / kChunkBody);
        std::vector<uint8_t> pkt(kMaxUdpPayloadBytes);

        for (uint16_t chunk = 0; chunk < chunk_count; ++chunk) {
            const size_t offset = static_cast<size_t>(chunk) * kChunkBody;
            const size_t len = std::min(kChunkBody, json_line.size() - offset);

            UdpJsonChunkHeader hdr{kUdpJsonChunkMagic, frame_id, chunk, chunk_count};
            std::memcpy(pkt.data(), &hdr, sizeof(hdr));
            std::memcpy(pkt.data() + sizeof(hdr), json_line.data() + offset, len);

            const auto sent = ::sendto(
#ifdef _WIN32
                static_cast<SOCKET>(net_sock_),
                reinterpret_cast<const char*>(pkt.data()),
                static_cast<int>(sizeof(hdr) + len),
#else
                net_sock_,
                pkt.data(),
                sizeof(hdr) + len,
#endif
                0,
                reinterpret_cast<const sockaddr*>(&dest),
                sizeof(dest));
            if (sent < 0) {
                setStatus("UDP JSON chunk send failed");
                return false;
            }
        }
    }

    setStatus("UDP JSON -> " + host + ":" + std::to_string(port));
    return true;
}

bool ScanPublisher::sendTcpLine(const std::string& json_line, const std::string& host, int port) {
    if (!ensureNetworkSocket(ui::FleetTransportMode::TCP_NDJSON, host, port)) {
        return false;
    }

    size_t sent_total = 0;
    int send_flags = 0;
#ifdef MSG_NOSIGNAL
    send_flags = MSG_NOSIGNAL;
#endif

    while (sent_total < json_line.size() && running_.load(std::memory_order_relaxed)) {
        const auto n = ::send(
#ifdef _WIN32
            static_cast<SOCKET>(net_sock_),
            json_line.data() + sent_total,
            static_cast<int>(json_line.size() - sent_total),
#else
            net_sock_,
            json_line.data() + sent_total,
            json_line.size() - sent_total,
#endif
            send_flags);
        if (n > 0) {
            sent_total += static_cast<size_t>(n);
            continue;
        }
        closeNetworkSocket();
        setStatus("TCP disconnected; reconnecting to " + host + ":" + std::to_string(port));
        return false;
    }
    setStatus("TCP connected to " + host + ":" + std::to_string(port));
    return sent_total == json_line.size();
}

bool ScanPublisher::publishFrame(const ScanSnapshot& snapshot,
                                 const ui::FleetBridgeConfig& cfg,
                                 uint32_t frame_id) {
    switch (cfg.transport_mode) {
    case ui::FleetTransportMode::PTY: {
        closeSerial();
        closeNetworkSocket();
        if (!ensurePtyOpen(cfg.pty_link_path)) {
            return false;
        }
        std::string json_line = serializeScanJson(snapshot, cfg.include_analytics);
        if (writeLineToFd(pty_master_fd_, json_line, true)) {
            setStatus("PTY streaming: " +
                      (cfg.pty_link_path.empty() ? pty_slave_name_ : cfg.pty_link_path));
            return true;
        }
        return false;
    }
    case ui::FleetTransportMode::SerialPath: {
        closePty();
        closeNetworkSocket();
        if (!ensureSerialOpen(cfg.custom_serial_path)) {
            return false;
        }
        std::string json_line = serializeScanJson(snapshot, cfg.include_analytics);
#ifdef _WIN32
        DWORD written = 0;
        if (WriteFile(static_cast<HANDLE>(serial_handle_),
                      json_line.data(),
                      static_cast<DWORD>(json_line.size()),
                      &written,
                      nullptr)) {
            setStatus("Serial streaming: " + cfg.custom_serial_path);
            return written == json_line.size();
        }
        closeSerial();
        setStatus("Serial write failed: " + cfg.custom_serial_path);
        return false;
#else
        if (writeLineToFd(serial_fd_, json_line, false)) {
            setStatus("Serial streaming: " + cfg.custom_serial_path);
            return true;
        }
        return false;
#endif
    }
    case ui::FleetTransportMode::UDP_Binary:
        closePty();
        closeSerial();
        return sendUdpBinary(snapshot, cfg, frame_id);

    case ui::FleetTransportMode::UDP_JSON: {
        closePty();
        closeSerial();
        std::string json_line = serializeScanJson(snapshot, cfg.include_analytics);
        return sendUdpJson(json_line, cfg.udp_host, cfg.udp_port, frame_id);
    }
    case ui::FleetTransportMode::TCP_NDJSON: {
        closePty();
        closeSerial();
        std::string json_line = serializeScanJson(snapshot, cfg.include_analytics);
        return sendTcpLine(json_line, cfg.udp_host, cfg.udp_port);
    }
    }
    return false;
}

void ScanPublisher::streamLoop() {
    uint64_t applied_gen = 0;
    uint32_t frame_id = 0;
    auto window_start = std::chrono::steady_clock::now();
    uint64_t window_frames = 0;
    auto next_send_time = std::chrono::steady_clock::now();

    while (running_.load(std::memory_order_relaxed)) {
        ui::FleetBridgeConfig cfg;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            cfg = config_;
        }

        const uint64_t cur_gen = config_gen_.load(std::memory_order_acquire);
        if (cur_gen != applied_gen) {
            applied_gen = cur_gen;
            if (!cfg.enabled) {
                resetTransports();
                actual_hz_.store(0.0f, std::memory_order_relaxed);
                setStatus("Disabled");
            } else {
                // Pre-open PTY immediately on enable so Fleet Portal can connect before scans start.
                if (cfg.transport_mode == ui::FleetTransportMode::PTY) {
                    closeSerial();
                    closeNetworkSocket();
                    ensurePtyOpen(cfg.pty_link_path);
                } else if (cfg.transport_mode == ui::FleetTransportMode::SerialPath) {
                    closePty();
                    closeNetworkSocket();
                    ensureSerialOpen(cfg.custom_serial_path);
                } else {
                    closePty();
                    closeSerial();
                    if (cfg.transport_mode != ui::FleetTransportMode::TCP_NDJSON) {
                        ensureNetworkSocket(cfg.transport_mode, cfg.udp_host, cfg.udp_port);
                    } else {
                        setStatus("TCP ready (" + cfg.udp_host + ":" + std::to_string(cfg.udp_port) + ")");
                    }
                }
            }
        }

        if (!cfg.enabled) {
            std::unique_lock<std::mutex> lock(data_mutex_);
            data_cv_.wait_for(lock, std::chrono::milliseconds(100), [&]() {
                return !running_.load(std::memory_order_relaxed) ||
                       config_gen_.load(std::memory_order_acquire) != applied_gen;
            });
            continue;
        }

        const auto interval = std::chrono::microseconds(1000000 / std::max(1, cfg.stream_hz));
        const auto now = std::chrono::steady_clock::now();
        if (now < next_send_time) {
            std::unique_lock<std::mutex> lock(data_mutex_);
            data_cv_.wait_until(lock, next_send_time, [&]() {
                return !running_.load(std::memory_order_relaxed) ||
                       config_gen_.load(std::memory_order_acquire) != applied_gen;
            });
            continue;
        }

        ScanSnapshot snapshot;
        bool has_new_scan = false;
        {
            std::unique_lock<std::mutex> lock(data_mutex_);
            if (snapshot_seq_ == last_sent_seq_) {
                data_cv_.wait_for(lock, std::chrono::milliseconds(50), [&]() {
                    return !running_.load(std::memory_order_relaxed) ||
                           snapshot_seq_ != last_sent_seq_ ||
                           config_gen_.load(std::memory_order_acquire) != applied_gen;
                });
            }
            if (snapshot_seq_ != last_sent_seq_) {
                snapshot = latest_snapshot_;
                last_sent_seq_ = snapshot_seq_;
                has_new_scan = true;
            }
        }

        if (!running_.load(std::memory_order_relaxed)) {
            break;
        }

        if (has_new_scan) {
            next_send_time = std::chrono::steady_clock::now() + interval;
            if (publishFrame(snapshot, cfg, ++frame_id)) {
                frames_sent_.fetch_add(1, std::memory_order_relaxed);
                ++window_frames;
            }
        }

        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - window_start).count();
        if (elapsed_ms >= 1000) {
            actual_hz_.store(static_cast<float>(window_frames) * 1000.0f / static_cast<float>(elapsed_ms),
                             std::memory_order_relaxed);
            window_frames = 0;
            window_start = std::chrono::steady_clock::now();
        }
    }

    resetTransports();
}

void ScanPublisher::controlLoop() {
#ifdef _WIN32
    uintptr_t sock = static_cast<uintptr_t>(INVALID_SOCKET);
#else
    int sock = -1;
#endif
    int bound_port = 0;

    while (running_.load(std::memory_order_relaxed)) {
        bool should_listen = false;
        int desired_port = 5006;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            should_listen = config_.enabled && config_.enable_control_listener;
            desired_port = config_.control_port;
        }

        if (!should_listen) {
            closeSocketNative(sock);
            bound_port = 0;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        if (!isValidSocket(sock) || bound_port != desired_port) {
            closeSocketNative(sock);
            auto raw_sock = ::socket(AF_INET, SOCK_DGRAM, 0);
#ifdef _WIN32
            if (raw_sock == INVALID_SOCKET) {
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
                continue;
            }
            sock = static_cast<uintptr_t>(raw_sock);
            int opt = 1;
            setsockopt(raw_sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));
            DWORD timeout_ms = 500;
            setsockopt(raw_sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
#else
            if (raw_sock < 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
                continue;
            }
            sock = raw_sock;
            int opt = 1;
            ::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
            struct timeval tv{0, 500000};
            ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = INADDR_ANY;
            addr.sin_port = htons(static_cast<uint16_t>(desired_port));
            if (::bind(
#ifdef _WIN32
                    static_cast<SOCKET>(sock),
#else
                    sock,
#endif
                    reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
                std::cerr << "ScanPublisher: Failed to bind control socket on port " << desired_port << std::endl;
                closeSocketNative(sock);
                bound_port = 0;
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                continue;
            }
            bound_port = desired_port;
        }

        char buf[512];
        sockaddr_in sender{};
        socklen_t sender_len = sizeof(sender);
        const auto n = ::recvfrom(
#ifdef _WIN32
            static_cast<SOCKET>(sock),
            buf,
            static_cast<int>(sizeof(buf) - 1),
#else
            sock,
            buf,
            sizeof(buf) - 1,
#endif
            0,
            reinterpret_cast<sockaddr*>(&sender),
            &sender_len);

        if (n > 0) {
            buf[n] = '\0';
            RemoteCommand cmd;
            const char* ack = "{\"ok\":false,\"error\":\"invalid_command\"}\n";
            if (parseControlCommand(std::string(buf), cmd)) {
                {
                    std::lock_guard<std::mutex> lock(cmd_mutex_);
                    pending_commands_.push_back(cmd);
                }
                ack = "{\"ok\":true}\n";
            }
            ::sendto(
#ifdef _WIN32
                static_cast<SOCKET>(sock),
                ack,
                static_cast<int>(std::strlen(ack)),
#else
                sock,
                ack,
                std::strlen(ack),
#endif
                0,
                reinterpret_cast<const sockaddr*>(&sender),
                sender_len);
        }
    }

    closeSocketNative(sock);
}

} // namespace ols::hardware
