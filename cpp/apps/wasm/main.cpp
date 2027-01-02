#include "common/pilot_adapter.hpp"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/sim/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define LS_WASM_KEEPALIVE EMSCRIPTEN_KEEPALIVE
#else
#define LS_WASM_KEEPALIVE
#endif

namespace {

std::unique_ptr<leftseat::sim::SimSession> g_session;
std::vector<std::uint8_t> g_lsfb_buf;
std::vector<std::uint8_t> g_lswb_buf;
std::uint16_t g_world_seq = 0;
double g_sim_accum_s = 0.0;

void refresh_buffers(bool force_world) {
    if (!g_session) {
        return;
    }
    g_lsfb_buf = g_session->build_lsfb_frame(
        leftseat::sim::FrameDetail::FULL_TLV, leftseat::sim::StreamMode::LIVE);
    std::uint16_t cur_world_seq = g_world_seq;
    if (g_lsfb_buf.size() >= LSFB_HEADER_BYTES) {
        cur_world_seq = lsrb_read_u16_le(g_lsfb_buf.data() + 0x1BA);
    }
    if (force_world || cur_world_seq != g_world_seq || g_lswb_buf.empty()) {
        g_lswb_buf = g_session->build_lswb_world(leftseat::sim::WorldCatalogMode::INCLUDE_SCENARIOS);
        g_world_seq = cur_world_seq;
    }
}

}  // namespace

extern "C" {

LS_WASM_KEEPALIVE int leftseat_wasm_init(const char* data_dir) {
    try {
        const std::filesystem::path data_path =
            (data_dir && data_dir[0] != '\0') ? std::filesystem::path(data_dir)
                                             : std::filesystem::path("/data");
        const std::filesystem::path aircraft_path = data_path / "aircraft";

        g_sim_accum_s = 0.0;
        g_world_seq = 0;
        g_lsfb_buf.clear();
        g_lswb_buf.clear();

        g_session = std::make_unique<leftseat::sim::SimSession>(
            "airborne_bay_cruise",
            leftseat::apps::make_pilot_session_adapter(),
            data_path,
            aircraft_path);

        refresh_buffers(true);
        return 0;
    } catch (...) {
        g_session.reset();
        return -1;
    }
}

LS_WASM_KEEPALIVE int leftseat_wasm_apply_lscb(const std::uint8_t* ptr, int len) {
    if (!g_session || !ptr || len < 64) {
        return -1;
    }
    const bool ok = g_session->apply_lscb(ptr);
    if (!ok) {
        return -2;
    }
    g_sim_accum_s = 0.0;
    refresh_buffers(false);
    return 0;
}

LS_WASM_KEEPALIVE int leftseat_wasm_step(double dt_s) {
    if (!g_session) {
        return -1;
    }
    if (g_session->paused()) {
        g_sim_accum_s = 0.0;
        refresh_buffers(false);
        return 0;
    }

    constexpr double kPilotDt = 1.0 / 60.0;
    const double clamped_dt = std::clamp(dt_s, 0.0, 0.10);
    const double warp = g_session->time_warp();
    g_sim_accum_s += clamped_dt * warp;

    int steps = static_cast<int>(std::floor(g_sim_accum_s / kPilotDt));
    const int max_batch = std::max(4, static_cast<int>(std::ceil(warp * 3.0)));
    if (steps > max_batch) {
        steps = max_batch;
        g_sim_accum_s = 0.0;
    } else {
        g_sim_accum_s -= static_cast<double>(steps) * kPilotDt;
    }

    if (steps > 0) {
        g_session->step_n(steps, leftseat::sim::StepPolicy::RESPECT_PAUSE);
    }
    refresh_buffers(false);
    return 0;
}

LS_WASM_KEEPALIVE std::uintptr_t leftseat_wasm_get_lsfb_ptr() {
    return g_lsfb_buf.empty() ? 0u : reinterpret_cast<std::uintptr_t>(g_lsfb_buf.data());
}

LS_WASM_KEEPALIVE std::uint32_t leftseat_wasm_get_lsfb_len() {
    return static_cast<std::uint32_t>(g_lsfb_buf.size());
}

LS_WASM_KEEPALIVE std::uintptr_t leftseat_wasm_get_lswb_ptr() {
    return g_lswb_buf.empty() ? 0u : reinterpret_cast<std::uintptr_t>(g_lswb_buf.data());
}

LS_WASM_KEEPALIVE std::uint32_t leftseat_wasm_get_lswb_len() {
    return static_cast<std::uint32_t>(g_lswb_buf.size());
}

LS_WASM_KEEPALIVE std::uint32_t leftseat_wasm_get_world_seq() {
    return static_cast<std::uint32_t>(g_world_seq);
}

}  // extern "C"

int main() {
    return 0;
}
