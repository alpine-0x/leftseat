#include "common/pilot_adapter.hpp"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/sim/scenarios.hpp"

#include <arpa/inet.h>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace fs = std::filesystem;

std::atomic<bool> g_running{true};

void handle_signal(int /*sig*/) {
    g_running.store(false);
}

// ---------------------------------------------------------------------------
// Compact RFC 3174 SHA-1 + Base64 for RFC 6455 WebSocket Handshake
// ---------------------------------------------------------------------------

inline std::uint32_t rotl32(std::uint32_t x, int n) {
    return (x << n) | (x >> (32 - n));
}

std::array<std::uint8_t, 20> sha1_digest(const std::string& input) {
    std::vector<std::uint8_t> msg(input.begin(), input.end());
    const std::uint64_t bit_len = static_cast<std::uint64_t>(msg.size()) * 8ULL;
    msg.push_back(0x80u);
    while ((msg.size() % 64u) != 56u) {
        msg.push_back(0x00u);
    }
    for (int i = 7; i >= 0; --i) {
        msg.push_back(static_cast<std::uint8_t>((bit_len >> (i * 8)) & 0xFFu));
    }

    std::uint32_t h0 = 0x67452301u;
    std::uint32_t h1 = 0xEFCDAB89u;
    std::uint32_t h2 = 0x98BADCFEu;
    std::uint32_t h3 = 0x10325476u;
    std::uint32_t h4 = 0xC3D2E1F0u;

    for (std::size_t off = 0; off < msg.size(); off += 64u) {
        std::uint32_t w[80]{};
        for (int i = 0; i < 16; ++i) {
            const std::size_t j = off + static_cast<std::size_t>(i) * 4u;
            w[i] = (static_cast<std::uint32_t>(msg[j]) << 24) |
                   (static_cast<std::uint32_t>(msg[j + 1]) << 16) |
                   (static_cast<std::uint32_t>(msg[j + 2]) << 8) |
                   static_cast<std::uint32_t>(msg[j + 3]);
        }
        for (int i = 16; i < 80; ++i) {
            w[i] = rotl32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        }

        std::uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
        for (int i = 0; i < 80; ++i) {
            std::uint32_t f = 0, k = 0;
            if (i < 20) {
                f = (b & c) | ((~b) & d);
                k = 0x5A827999u;
            } else if (i < 40) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1u;
            } else if (i < 60) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCu;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6u;
            }
            const std::uint32_t temp = rotl32(a, 5) + f + e + k + w[i];
            e = d;
            d = c;
            c = rotl32(b, 30);
            b = a;
            a = temp;
        }
        h0 += a;
        h1 += b;
        h2 += c;
        h3 += d;
        h4 += e;
    }

    std::array<std::uint8_t, 20> out{};
    const std::uint32_t hs[5] = {h0, h1, h2, h3, h4};
    for (int i = 0; i < 5; ++i) {
        out[i * 4 + 0] = static_cast<std::uint8_t>((hs[i] >> 24) & 0xFFu);
        out[i * 4 + 1] = static_cast<std::uint8_t>((hs[i] >> 16) & 0xFFu);
        out[i * 4 + 2] = static_cast<std::uint8_t>((hs[i] >> 8) & 0xFFu);
        out[i * 4 + 3] = static_cast<std::uint8_t>(hs[i] & 0xFFu);
    }
    return out;
}

std::string base64_encode(const std::uint8_t* data, std::size_t len) {
    static constexpr char kTbl[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((len + 2u) / 3u) * 4u);
    for (std::size_t i = 0; i < len; i += 3u) {
        const std::uint32_t b0 = data[i];
        const std::uint32_t b1 = (i + 1u < len) ? data[i + 1u] : 0u;
        const std::uint32_t b2 = (i + 2u < len) ? data[i + 2u] : 0u;
        const std::uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
        out.push_back(kTbl[(triple >> 18) & 0x3Fu]);
        out.push_back(kTbl[(triple >> 12) & 0x3Fu]);
        out.push_back((i + 1u < len) ? kTbl[(triple >> 6) & 0x3Fu] : '=');
        out.push_back((i + 2u < len) ? kTbl[triple & 0x3Fu] : '=');
    }
    return out;
}

std::string ws_accept_key(const std::string& client_key) {
    static constexpr const char* kMagicGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    const auto digest = sha1_digest(client_key + kMagicGuid);
    return base64_encode(digest.data(), digest.size());
}

// ---------------------------------------------------------------------------
// Socket & HTTP / MIME / Path Helpers
// ---------------------------------------------------------------------------

bool set_nonblocking(int fd) {
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) return false;
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

std::string to_lower_copy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    return s;
}

std::string trim_copy(const std::string& s) {
    std::size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    std::size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

const char* mime_type_for_path(const fs::path& p) {
    const std::string ext = to_lower_copy(p.extension().string());
    if (ext == ".html" || ext == ".htm") return "text/html; charset=utf-8";
    if (ext == ".js" || ext == ".mjs") return "application/javascript; charset=utf-8";
    if (ext == ".css") return "text/css; charset=utf-8";
    if (ext == ".wasm") return "application/wasm";
    if (ext == ".bin" || ext == ".gz") return "application/octet-stream";
    if (ext == ".svg") return "image/svg+xml";
    if (ext == ".json") return "application/json; charset=utf-8";
    if (ext == ".png") return "image/png";
    if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
    if (ext == ".ico") return "image/x-icon";
    if (ext == ".txt") return "text/plain; charset=utf-8";
    return "application/octet-stream";
}

bool read_file_bytes(const fs::path& p, std::vector<std::uint8_t>& out) {
    std::ifstream ifs(p, std::ios::binary | std::ios::ate);
    if (!ifs) return false;
    const auto sz = ifs.tellg();
    if (sz < 0) return false;
    out.resize(static_cast<std::size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (sz > 0) {
        ifs.read(reinterpret_cast<char*>(out.data()), sz);
    }
    return ifs.good() || ifs.eof();
}

bool safe_subpath(const fs::path& root, const std::string& rel_url, fs::path& out_path) {
    std::string clean = rel_url;
    while (!clean.empty() && clean.front() == '/') {
        clean.erase(clean.begin());
    }
    if (clean.find("..") != std::string::npos || clean.find('\\') != std::string::npos) {
        return false;
    }
    std::error_code ec;
    const fs::path base = fs::weakly_canonical(root, ec);
    if (ec) return false;
    const fs::path cand = fs::weakly_canonical(base / clean, ec);
    if (ec) return false;
    const auto base_str = base.string();
    const auto cand_str = cand.string();
    if (cand_str.compare(0, base_str.size(), base_str) != 0) {
        return false;
    }
    out_path = cand;
    return true;
}

void append_ws_frame(std::vector<std::uint8_t>& dst, std::uint8_t opcode, const std::uint8_t* data, std::size_t len) {
    dst.push_back(static_cast<std::uint8_t>(0x80u | (opcode & 0x0Fu)));
    if (len < 126u) {
        dst.push_back(static_cast<std::uint8_t>(len));
    } else if (len <= 0xFFFFu) {
        dst.push_back(126u);
        dst.push_back(static_cast<std::uint8_t>((len >> 8) & 0xFFu));
        dst.push_back(static_cast<std::uint8_t>(len & 0xFFu));
    } else {
        dst.push_back(127u);
        const std::uint64_t l64 = static_cast<std::uint64_t>(len);
        for (int i = 7; i >= 0; --i) {
            dst.push_back(static_cast<std::uint8_t>((l64 >> (i * 8)) & 0xFFu));
        }
    }
    if (len > 0u && data != nullptr) {
        dst.insert(dst.end(), data, data + len);
    }
}

void append_http_response(
    std::vector<std::uint8_t>& dst,
    int status_code,
    const char* status_text,
    const char* content_type,
    const void* body,
    std::size_t body_len,
    bool keep_alive) {
    std::ostringstream oss;
    oss << "HTTP/1.1 " << status_code << " " << status_text << "\r\n"
        << "Content-Type: " << content_type << "\r\n"
        << "Content-Length: " << body_len << "\r\n"
        << "Access-Control-Allow-Origin: *\r\n"
        << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
        << "Access-Control-Allow-Headers: Content-Type\r\n"
        << "Cache-Control: no-cache\r\n"
        << "Connection: " << (keep_alive ? "keep-alive" : "close") << "\r\n\r\n";
    const std::string hdr = oss.str();
    dst.insert(dst.end(), hdr.begin(), hdr.end());
    if (body_len > 0 && body != nullptr) {
        const auto* b = static_cast<const std::uint8_t*>(body);
        dst.insert(dst.end(), b, b + body_len);
    }
}

struct ClientConn {
    int fd = -1;
    bool is_ws = false;
    bool close_after_tx = false;
    std::vector<std::uint8_t> rx_buf;
    std::vector<std::uint8_t> tx_buf;
    std::size_t tx_off = 0;
    std::vector<std::uint8_t> ws_frag_buf;
    std::uint8_t ws_frag_opcode = 0;
};

struct ServerConfig {
    std::string host = "0.0.0.0";
    std::uint16_t port = 8000;
    std::string initial_scenario = "airborne_bay_cruise";
    fs::path data_dir;
    fs::path web_dir = "web/dist";
    fs::path replays_dir = "web/public/replays";
    double broadcast_hz = 60.0;
};

}  // namespace

int main(int argc, char** argv) {
    (void)std::signal(SIGPIPE, SIG_IGN);
    (void)std::signal(SIGINT, handle_signal);
    (void)std::signal(SIGTERM, handle_signal);

    ServerConfig cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto need_val = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--host") {
            cfg.host = need_val("--host");
        } else if (arg == "--port") {
            cfg.port = static_cast<std::uint16_t>(std::stoi(need_val("--port")));
        } else if (arg == "--scenario") {
            cfg.initial_scenario = need_val("--scenario");
        } else if (arg == "--data-dir") {
            cfg.data_dir = need_val("--data-dir");
        } else if (arg == "--web-dir") {
            cfg.web_dir = need_val("--web-dir");
        } else if (arg == "--replays-dir") {
            cfg.replays_dir = need_val("--replays-dir");
        } else if (arg == "--hz") {
            cfg.broadcast_hz = std::clamp(std::stod(need_val("--hz")), 10.0, 120.0);
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: leftseat_server [--host 0.0.0.0] [--port 8000] "
                      << "[--scenario <id>] [--data-dir <dir>] [--web-dir <dir>] "
                      << "[--replays-dir <dir>] [--hz 60]\n";
            return 0;
        }
    }

    if (cfg.data_dir.empty()) {
        for (const auto& cand : {fs::path("data"), fs::path("../data"), fs::path("../../data")}) {
            if (fs::exists(cand / "airports" / "KPAO.json")) {
                cfg.data_dir = cand;
                break;
            }
        }
    }
    if (!fs::exists(cfg.web_dir)) {
        for (const auto& cand : {fs::path("web/dist"), fs::path("../web/dist"), fs::path("../../web/dist")}) {
            if (fs::exists(cand)) {
                cfg.web_dir = cand;
                break;
            }
        }
    }
    if (!fs::exists(cfg.replays_dir)) {
        for (const auto& cand :
             {fs::path("web/public/replays"), fs::path("../web/public/replays"), fs::path("../../web/public/replays")}) {
            if (fs::exists(cand)) {
                cfg.replays_dir = cand;
                break;
            }
        }
    }

    const fs::path aircraft_dir = cfg.data_dir.empty() ? fs::path{} : (cfg.data_dir / "aircraft");

    auto session = std::make_shared<leftseat::sim::SimSession>(
        cfg.initial_scenario,
        leftseat::apps::make_pilot_session_adapter(),
        cfg.data_dir,
        aircraft_dir);

    int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        std::cerr << "socket() failed: " << std::strerror(errno) << "\n";
        return 1;
    }
    int opt = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    set_nonblocking(listen_fd);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(cfg.port);
    if (inet_pton(AF_INET, cfg.host.c_str(), &addr.sin_addr) != 1) {
        addr.sin_addr.s_addr = INADDR_ANY;
    }
    if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "bind() on " << cfg.host << ":" << cfg.port << " failed: " << std::strerror(errno) << "\n";
        ::close(listen_fd);
        return 1;
    }
    if (::listen(listen_fd, 64) < 0) {
        std::cerr << "listen() failed: " << std::strerror(errno) << "\n";
        ::close(listen_fd);
        return 1;
    }

    int wake_pipe[2]{-1, -1};
    if (::pipe(wake_pipe) != 0) {
        std::cerr << "pipe() failed\n";
        ::close(listen_fd);
        return 1;
    }
    set_nonblocking(wake_pipe[0]);
    set_nonblocking(wake_pipe[1]);

    std::mutex frame_mu;
    std::vector<std::uint8_t> pending_bcast_frame;
    std::atomic<int> ws_client_count{0};

    auto push_broadcast_frame = [&](std::vector<std::uint8_t> frame) {
        {
            std::lock_guard<std::mutex> lk(frame_mu);
            pending_bcast_frame = std::move(frame);
        }
        const std::uint8_t b = 1u;
        if (::write(wake_pipe[1], &b, 1) < 0) {
            // Non-blocking wake pipe; EAGAIN means a wake byte is already pending.
        }
    };

    // Simulation thread running at 60 Hz pilot ticks * time_warp
    std::thread sim_thread([&]() {
        using clock = std::chrono::steady_clock;
        auto last_wall = clock::now();
        double sim_accum = 0.0;
        double bcast_accum = 0.0;
        constexpr double kPilotDt = 1.0 / 60.0;
        const double bcast_dt = 1.0 / cfg.broadcast_hz;

        while (g_running.load()) {
            const auto now = clock::now();
            const double wall_dt = std::min(0.10, std::max(0.0, std::chrono::duration<double>(now - last_wall).count()));
            last_wall = now;

            if (!session->paused()) {
                const double warp = session->time_warp();
                sim_accum += wall_dt * warp;
                int steps = static_cast<int>(std::floor(sim_accum / kPilotDt));
                const int max_batch = std::max(4, static_cast<int>(std::ceil(warp * 3.0)));
                if (steps > max_batch) {
                    steps = max_batch;
                    sim_accum = 0.0;
                } else {
                    sim_accum -= static_cast<double>(steps) * kPilotDt;
                }
                if (steps > 0) {
                    session->step_n(steps, leftseat::sim::StepPolicy::RESPECT_PAUSE);
                }
            } else {
                sim_accum = 0.0;
            }

            bcast_accum += wall_dt;
            if (bcast_accum >= bcast_dt) {
                bcast_accum = 0.0;
                if (ws_client_count.load() > 0) {
                    push_broadcast_frame(session->build_lsfb_frame(
                        leftseat::sim::FrameDetail::FULL_TLV, leftseat::sim::StreamMode::LIVE));
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
    });

    std::cout << "[leftseat_server] Listening on http://" << cfg.host << ":" << cfg.port
              << " (scenario=" << cfg.initial_scenario
              << ", web=" << cfg.web_dir.string()
              << ", replays=" << cfg.replays_dir.string() << ")\n"
              << std::flush;

    std::vector<ClientConn> clients;

    auto handle_http_request = [&](ClientConn& c) -> bool {
        const std::string_view sv(reinterpret_cast<const char*>(c.rx_buf.data()), c.rx_buf.size());
        const std::size_t hdr_end = sv.find("\r\n\r\n");
        if (hdr_end == std::string_view::npos) {
            return false;
        }
        const std::string hdr_block(sv.substr(0, hdr_end));
        std::istringstream iss(hdr_block);
        std::string req_line;
        if (!std::getline(iss, req_line)) {
            c.rx_buf.clear();
            return false;
        }
        if (!req_line.empty() && req_line.back() == '\r') req_line.pop_back();

        std::istringstream rls(req_line);
        std::string method, raw_target, version;
        rls >> method >> raw_target >> version;
        method = to_lower_copy(method);

        std::string upgrade_hdr;
        std::string ws_key;
        std::string conn_hdr;
        std::size_t content_len = 0;

        std::string line;
        while (std::getline(iss, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos) continue;
            const std::string k = to_lower_copy(trim_copy(line.substr(0, colon)));
            const std::string v = trim_copy(line.substr(colon + 1));
            if (k == "upgrade") upgrade_hdr = to_lower_copy(v);
            else if (k == "sec-websocket-key") ws_key = v;
            else if (k == "connection") conn_hdr = to_lower_copy(v);
            else if (k == "content-length") {
                content_len = static_cast<std::size_t>(std::strtoull(v.c_str(), nullptr, 10));
            }
        }

        const std::size_t total_req_bytes = hdr_end + 4u + content_len;
        if (c.rx_buf.size() < total_req_bytes) {
            return false;
        }

        std::vector<std::uint8_t> body(
            c.rx_buf.begin() + static_cast<std::ptrdiff_t>(hdr_end + 4u),
            c.rx_buf.begin() + static_cast<std::ptrdiff_t>(total_req_bytes));
        c.rx_buf.erase(c.rx_buf.begin(), c.rx_buf.begin() + static_cast<std::ptrdiff_t>(total_req_bytes));

        std::string target = raw_target;
        const std::size_t qpos = target.find('?');
        if (qpos != std::string::npos) {
            target.resize(qpos);
        }

        const bool keep_alive = (version == "HTTP/1.1") && (conn_hdr.find("close") == std::string::npos);

        // WebSocket upgrade on /ws/telemetry
        if (target == "/ws/telemetry" && upgrade_hdr == "websocket" && !ws_key.empty()) {
            std::ostringstream resp;
            resp << "HTTP/1.1 101 Switching Protocols\r\n"
                 << "Upgrade: websocket\r\n"
                 << "Connection: Upgrade\r\n"
                 << "Sec-WebSocket-Accept: " << ws_accept_key(ws_key) << "\r\n\r\n";
            const std::string rs = resp.str();
            c.tx_buf.insert(c.tx_buf.end(), rs.begin(), rs.end());
            c.is_ws = true;
            c.close_after_tx = false;
            ws_client_count.fetch_add(1);

            const auto init_lsfb = session->build_lsfb_frame(
                leftseat::sim::FrameDetail::FULL_TLV, leftseat::sim::StreamMode::LIVE);
            append_ws_frame(c.tx_buf, 0x2u, init_lsfb.data(), init_lsfb.size());
            return false;  // remaining rx_buf bytes (if any) will be handled as WS frames
        }

        if (method == "options") {
            append_http_response(c.tx_buf, 204, "No Content", "text/plain", nullptr, 0, keep_alive);
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        if (method == "get" && target == "/api/health") {
            std::ostringstream js;
            js << "{\"status\":\"ok\",\"version\":" << LSRB_PROTOCOL_VERSION
               << ",\"scenario_id\":\"" << session->scenario_id() << "\""
               << ",\"control_mode\":\"" << leftseat::chart::to_string(session->control_mode()) << "\""
               << ",\"sim_time_s\":" << session->sim().truth().sim_time_s
               << ",\"paused\":" << (session->paused() ? "true" : "false")
               << ",\"time_warp\":" << session->time_warp()
               << ",\"ws_clients\":" << ws_client_count.load()
               << "}";
            const std::string payload = js.str();
            append_http_response(
                c.tx_buf, 200, "OK", "application/json; charset=utf-8",
                payload.data(), payload.size(), keep_alive);
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        if (method == "get" && target == "/api/world.bin") {
            const auto bytes = session->build_lswb_world(leftseat::sim::WorldCatalogMode::ACTIVE_ONLY);
            append_http_response(
                c.tx_buf, 200, "OK", "application/octet-stream",
                bytes.data(), bytes.size(), keep_alive);
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        if (method == "get" && target == "/api/scenarios.bin") {
            const auto bytes = session->build_lswb_world(leftseat::sim::WorldCatalogMode::INCLUDE_SCENARIOS);
            append_http_response(
                c.tx_buf, 200, "OK", "application/octet-stream",
                bytes.data(), bytes.size(), keep_alive);
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        if (method == "post" && target == "/api/control/lscb") {
            if (body.size() >= 64u && session->apply_lscb(body.data())) {
                const auto lsfb = session->build_lsfb_frame(
                    leftseat::sim::FrameDetail::FULL_TLV, leftseat::sim::StreamMode::LIVE);
                append_http_response(
                    c.tx_buf, 200, "OK", "application/octet-stream",
                    lsfb.data(), lsfb.size(), keep_alive);
                if (ws_client_count.load() > 0) {
                    push_broadcast_frame(lsfb);
                }
            } else {
                const char* err = "Invalid LSCB command";
                append_http_response(c.tx_buf, 400, "Bad Request", "text/plain", err, std::strlen(err), keep_alive);
            }
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        if (method == "get" && target.rfind("/replays/", 0) == 0) {
            fs::path file_path;
            const std::string sub = target.substr(std::strlen("/replays/"));
            std::vector<std::uint8_t> fbytes;
            if (!sub.empty() && safe_subpath(cfg.replays_dir, sub, file_path) &&
                fs::is_regular_file(file_path) && read_file_bytes(file_path, fbytes)) {
                append_http_response(
                    c.tx_buf, 200, "OK", "application/octet-stream",
                    fbytes.data(), fbytes.size(), keep_alive);
            } else {
                const char* nf = "Not Found";
                append_http_response(c.tx_buf, 404, "Not Found", "text/plain", nf, std::strlen(nf), keep_alive);
            }
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        if (method == "get") {
            std::string rel = (target == "/") ? std::string("index.html") : target;
            fs::path file_path;
            std::vector<std::uint8_t> fbytes;
            bool served = false;
            if (safe_subpath(cfg.web_dir, rel, file_path) &&
                fs::is_regular_file(file_path) && read_file_bytes(file_path, fbytes)) {
                append_http_response(
                    c.tx_buf, 200, "OK", mime_type_for_path(file_path),
                    fbytes.data(), fbytes.size(), keep_alive);
                served = true;
            } else if (target.rfind("/api/", 0) != 0 && target.rfind("/ws/", 0) != 0) {
                const fs::path idx = cfg.web_dir / "index.html";
                if (fs::is_regular_file(idx) && read_file_bytes(idx, fbytes)) {
                    append_http_response(
                        c.tx_buf, 200, "OK", "text/html; charset=utf-8",
                        fbytes.data(), fbytes.size(), keep_alive);
                    served = true;
                }
            }
            if (!served) {
                const char* nf = "Not Found";
                append_http_response(c.tx_buf, 404, "Not Found", "text/plain", nf, std::strlen(nf), keep_alive);
            }
            if (!keep_alive) c.close_after_tx = true;
            return keep_alive;
        }

        const char* bad = "Method Not Allowed";
        append_http_response(c.tx_buf, 405, "Method Not Allowed", "text/plain", bad, std::strlen(bad), false);
        c.close_after_tx = true;
        return false;
    };

    auto handle_ws_frames = [&](ClientConn& c) -> bool {
        while (c.rx_buf.size() >= 2u) {
            const std::uint8_t b0 = c.rx_buf[0];
            const std::uint8_t b1 = c.rx_buf[1];
            const bool fin = (b0 & 0x80u) != 0u;
            const std::uint8_t opcode = b0 & 0x0Fu;
            const bool masked = (b1 & 0x80u) != 0u;
            std::uint64_t plen = b1 & 0x7Fu;
            std::size_t hdr_len = 2u;
            if (plen == 126u) {
                if (c.rx_buf.size() < 4u) break;
                plen = (static_cast<std::uint64_t>(c.rx_buf[2]) << 8) | c.rx_buf[3];
                hdr_len = 4u;
            } else if (plen == 127u) {
                if (c.rx_buf.size() < 10u) break;
                plen = 0;
                for (int i = 0; i < 8; ++i) {
                    plen = (plen << 8) | c.rx_buf[2u + static_cast<std::size_t>(i)];
                }
                hdr_len = 10u;
            }
            if (plen > 1048576u) {
                return false;  // reject oversized WS frame
            }
            const std::size_t mask_len = masked ? 4u : 0u;
            const std::size_t frame_len = hdr_len + mask_len + static_cast<std::size_t>(plen);
            if (c.rx_buf.size() < frame_len) {
                break;
            }

            std::vector<std::uint8_t> payload(static_cast<std::size_t>(plen));
            if (masked) {
                const std::uint8_t* mask = c.rx_buf.data() + hdr_len;
                const std::uint8_t* src = c.rx_buf.data() + hdr_len + 4u;
                for (std::size_t i = 0; i < payload.size(); ++i) {
                    payload[i] = src[i] ^ mask[i & 3u];
                }
            } else if (plen > 0u) {
                std::memcpy(payload.data(), c.rx_buf.data() + hdr_len, payload.size());
            }
            c.rx_buf.erase(c.rx_buf.begin(), c.rx_buf.begin() + static_cast<std::ptrdiff_t>(frame_len));

            if (opcode == 0x8u) {
                append_ws_frame(c.tx_buf, 0x8u, nullptr, 0u);
                c.close_after_tx = true;
                return true;
            }
            if (opcode == 0x9u) {
                append_ws_frame(c.tx_buf, 0xAu, payload.data(), payload.size());
                continue;
            }
            if (opcode == 0xAu) {
                continue;
            }

            if (opcode != 0x0u) {
                c.ws_frag_opcode = opcode;
                c.ws_frag_buf = std::move(payload);
            } else {
                c.ws_frag_buf.insert(c.ws_frag_buf.end(), payload.begin(), payload.end());
            }

            if (fin) {
                if (c.ws_frag_opcode == 0x2u && c.ws_frag_buf.size() >= 64u) {
                    const std::uint8_t cmd_op = c.ws_frag_buf[4];
                    if (session->apply_lscb(c.ws_frag_buf.data())) {
                        if (cmd_op != LSCB_OP_MANUAL_INPUT) {
                            push_broadcast_frame(session->build_lsfb_frame(
                                leftseat::sim::FrameDetail::FULL_TLV, leftseat::sim::StreamMode::LIVE));
                        }
                    }
                }
                c.ws_frag_buf.clear();
            }
        }
        return true;
    };

    while (g_running.load()) {
        std::vector<pollfd> pfds;
        pfds.reserve(2u + clients.size());
        pfds.push_back(pollfd{listen_fd, POLLIN, 0});
        pfds.push_back(pollfd{wake_pipe[0], POLLIN, 0});
        for (const auto& c : clients) {
            short events = POLLIN;
            if (c.tx_off < c.tx_buf.size()) {
                events |= POLLOUT;
            }
            pfds.push_back(pollfd{c.fd, events, 0});
        }

        const int rc = ::poll(pfds.data(), static_cast<nfds_t>(pfds.size()), 16);
        if (rc < 0) {
            if (errno == EINTR) continue;
            break;
        }

        // Accept new connections
        if ((pfds[0].revents & POLLIN) != 0) {
            while (true) {
                sockaddr_in cli_addr{};
                socklen_t cli_len = sizeof(cli_addr);
                const int cfd = ::accept(listen_fd, reinterpret_cast<sockaddr*>(&cli_addr), &cli_len);
                if (cfd < 0) {
                    break;
                }
                set_nonblocking(cfd);
                int nodelay = 1;
                setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                clients.push_back(ClientConn{cfd, false, false, {}, {}, 0, {}, 0});
            }
        }

        // Wakeup pipe: broadcast latest LSFB binary frame to all WS clients
        if ((pfds[1].revents & POLLIN) != 0) {
            std::uint8_t drain[64];
            while (::read(wake_pipe[0], drain, sizeof(drain)) > 0) {}

            std::vector<std::uint8_t> bcast;
            {
                std::lock_guard<std::mutex> lk(frame_mu);
                bcast.swap(pending_bcast_frame);
            }
            if (!bcast.empty()) {
                for (auto& c : clients) {
                    if (c.is_ws && !c.close_after_tx) {
                        // Avoid unbounded buffer growth on stalled clients
                        if (c.tx_buf.size() - c.tx_off > 524288u) {
                            continue;
                        }
                        append_ws_frame(c.tx_buf, 0x2u, bcast.data(), bcast.size());
                    }
                }
            }
        }

        // Process client I/O (note: pfds index = 2 + i)
        for (std::size_t i = 0; i < clients.size();) {
            auto& c = clients[i];
            const short rev = (2u + i < pfds.size()) ? pfds[2u + i].revents : static_cast<short>(0);
            bool drop = (rev & (POLLERR | POLLHUP | POLLNVAL)) != 0;

            if (!drop && (rev & POLLIN) != 0) {
                std::uint8_t buf[16384];
                while (true) {
                    const ssize_t n = ::recv(c.fd, buf, sizeof(buf), 0);
                    if (n > 0) {
                        c.rx_buf.insert(c.rx_buf.end(), buf, buf + n);
                        if (c.rx_buf.size() > 4194304u) {
                            drop = true;
                            break;
                        }
                    } else if (n == 0) {
                        drop = true;
                        break;
                    } else {
                        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                        drop = true;
                        break;
                    }
                }
                if (!drop) {
                    if (!c.is_ws) {
                        while (!c.is_ws && handle_http_request(c)) {}
                    }
                    if (c.is_ws) {
                        if (!handle_ws_frames(c)) {
                            drop = true;
                        }
                    }
                }
            }

            if (!drop && c.tx_off < c.tx_buf.size()) {
                while (c.tx_off < c.tx_buf.size()) {
                    const std::size_t rem = c.tx_buf.size() - c.tx_off;
                    const ssize_t n = ::send(c.fd, c.tx_buf.data() + c.tx_off, rem, 0);
                    if (n > 0) {
                        c.tx_off += static_cast<std::size_t>(n);
                    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                        break;
                    } else {
                        drop = true;
                        break;
                    }
                }
                if (c.tx_off >= c.tx_buf.size()) {
                    c.tx_buf.clear();
                    c.tx_off = 0;
                    if (c.close_after_tx) {
                        drop = true;
                    }
                }
            }

            if (drop) {
                if (c.is_ws) {
                    ws_client_count.fetch_sub(1);
                }
                ::close(c.fd);
                clients.erase(clients.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
        }
    }

    for (auto& c : clients) {
        if (c.is_ws) {
            ws_client_count.fetch_sub(1);
        }
        ::close(c.fd);
    }
    ::close(wake_pipe[0]);
    ::close(wake_pipe[1]);
    ::close(listen_fd);
    if (sim_thread.joinable()) {
        sim_thread.join();
    }
    return 0;
}
