#include "test_harness.hpp"
#include "../checkrides/pilot_session_adapter.hpp"

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/sim/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace leftseat;

std::uint64_t g_fuzz_iterations = 100000ULL;

struct SplitMix64 {
    std::uint64_t state = 0x9E3779B97F4A7C15ULL;

    explicit SplitMix64(std::uint64_t seed) noexcept : state(seed) {}

    std::uint64_t next_u64() noexcept {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31U);
    }

    std::uint32_t next_u32() noexcept {
        return static_cast<std::uint32_t>(next_u64() >> 32U);
    }

    std::uint16_t next_u16() noexcept {
        return static_cast<std::uint16_t>(next_u64() & 0xFFFFULL);
    }

    std::uint8_t next_u8() noexcept {
        return static_cast<std::uint8_t>(next_u64() & 0xFFULL);
    }

    void fill_bytes(std::uint8_t* dst, std::size_t n) noexcept {
        std::size_t i = 0;
        while (i + 8U <= n) {
            const std::uint64_t v = next_u64();
            std::memcpy(dst + i, &v, 8U);
            i += 8U;
        }
        while (i < n) {
            dst[i++] = next_u8();
        }
    }
};

float fuzz_special_or_random_f32(SplitMix64& rng) noexcept {
    const std::uint32_t sel = rng.next_u32() % 8U;
    if (sel == 0U) return std::numeric_limits<float>::quiet_NaN();
    if (sel == 1U) return std::numeric_limits<float>::infinity();
    if (sel == 2U) return -std::numeric_limits<float>::infinity();
    if (sel == 3U) return -0.0f;
    float f = 0.0f;
    const std::uint32_t bits = rng.next_u32();
    std::memcpy(&f, &bits, sizeof(f));
    return f;
}

void exercise_tlv_tail_reader(const std::uint8_t* tail, std::size_t len) {
    std::size_t off = 0;
    while (off + 8U <= len) {
        LsfbTlvHeader_t th{};
        lsfb_tlv_header_unpack(tail + off, &th);
        off += 8U;
        if (th.byte_len > len - off) {
            break;  // Overflowing byte_len rejected safely
        }
        if (th.tag == LSFB_TAG_EVENTS || th.tag == LSFB_TAG_PATHS_AND_STRINGS) {
            chart::BinaryReader rdr(tail + off, th.byte_len);
            std::size_t caught_truncated = 0U;
            try {
                while (rdr.remaining() > 0U) {
                    (void)rdr.read_str16();
                }
            } catch (const std::exception&) {
                ++caught_truncated;
            }
            (void)caught_truncated;
        }
        off += th.byte_len;
    }
}

LS_TEST(fuzz_binary_protocol_100k) {
    SplitMix64 rng(0x4C45465453454154ULL);

    auto handle = std::make_shared<leftseat::test::PilotAdapterHandle>();
    sim::SimSession session(
        "airborne_bay_cruise",
        leftseat::test::make_pilot_session_adapter(handle),
        leftseat::test::data_dir(),
        leftseat::test::aircraft_dir());
    session.step_once(sim::StepPolicy::FORCE);

    std::uint8_t buf544[LSFB_HEADER_BYTES]{};
    std::uint8_t buf64[64]{};
    std::uint8_t buf48[48]{};
    std::uint8_t buf32[32]{};
    std::uint8_t buf16[16]{};
    std::uint8_t tlv_buf[128]{};

    std::uint64_t lsfb_valid = 0;
    std::uint64_t lsfb_rejected = 0;
    std::uint64_t lscb_rejected = 0;
    std::uint64_t reader_caught = 0;

    for (std::uint64_t iter = 0; iter < g_fuzz_iterations; ++iter) {
        // 1. Fuzz LSFB 544 B header + malformed TLV tail
        rng.fill_bytes(buf544, sizeof(buf544));
        const bool inject_lsfb_magic = (iter % 4U == 0U);
        if (inject_lsfb_magic) {
            buf544[0] = LSFB_MAGIC_0;
            buf544[1] = LSFB_MAGIC_1;
            buf544[2] = LSFB_MAGIC_2;
            buf544[3] = LSFB_MAGIC_3;
        }
        LsfbHeader_t fh{};
        const int rc_fb = lsfb_header_unpack(buf544, &fh);
        if (inject_lsfb_magic) {
            LS_CHECK_EQ(rc_fb, 0);
            ++lsfb_valid;
        } else if (rc_fb != 0) {
            ++lsfb_rejected;
        }

        const std::size_t tlv_len = 8U + (rng.next_u32() % (sizeof(tlv_buf) - 8U));
        rng.fill_bytes(tlv_buf, tlv_len);
        if (iter % 3U == 0U) {
            // Deliberately inject overflowing byte_len & unknown tag
            LsfbTlvHeader_t bad_th{};
            bad_th.tag = static_cast<std::uint16_t>(100U + (rng.next_u16() % 500U));
            bad_th.count = rng.next_u16();
            bad_th.byte_len = 0x7FFFFFFFU;
            lsfb_tlv_header_pack(&bad_th, tlv_buf);
        }
        exercise_tlv_tail_reader(tlv_buf, tlv_len);

        // 2. Fuzz LSCB 64 B (including extreme int16/uint16, NaN/Inf, out-of-range chaos/fault)
        rng.fill_bytes(buf64, sizeof(buf64));
        const bool valid_lscb_magic = (iter % 5U != 0U);
        if (valid_lscb_magic) {
            buf64[0] = LSCB_MAGIC_0;
            buf64[1] = LSCB_MAGIC_1;
            buf64[2] = LSCB_MAGIC_2;
            buf64[3] = LSCB_MAGIC_3;
        }
        LscbCommand_t cmd{};
        const int rc_cb = lscb_command_unpack(buf64, &cmd);
        if (!valid_lscb_magic) {
            if (rc_cb != 0) {
                ++lscb_rejected;
                LS_CHECK(!session.apply_lscb(buf64));
            }
        } else {
            LS_CHECK_EQ(rc_cb, 0);
            // Force special NaN/Inf & out-of-range opcodes/enums cleanly
            cmd.time_warp = fuzz_special_or_random_f32(rng);
            cmd.fcc_fault_param = fuzz_special_or_random_f32(rng);
            const std::uint8_t op_sel = static_cast<std::uint8_t>(rng.next_u32() % 12U);
            cmd.cmd_opcode = op_sel;
            if (op_sel == LSCB_OP_LOAD_SCENARIO) {
                // Use out-of-range scenario_index (48..65534) or LSCB_SCENARIO_UNCHANGED so JSBSim isn't reloaded 8k times
                cmd.scenario_index = (iter % 2U == 0U)
                                         ? LSCB_SCENARIO_UNCHANGED
                                         : static_cast<std::uint16_t>(48U + (rng.next_u16() % 500U));
            } else if (op_sel == LSCB_OP_STEP_N) {
                cmd.step_count = 0U;  // keep 100k fuzz fast while exercising LSCB_OP_STEP_N dispatch
            } else if (op_sel == LSCB_OP_MANUAL_INPUT) {
                if (iter % 7U == 0U) {
                    cmd.aileron_e4 = std::numeric_limits<std::int16_t>::min();
                    cmd.elevator_e4 = std::numeric_limits<std::int16_t>::max();
                    cmd.throttle_e4 = std::numeric_limits<std::uint16_t>::max();
                }
            } else if (op_sel == LSCB_OP_INJECT_CHAOS) {
                cmd.chaos_id = static_cast<std::uint8_t>(29U + (rng.next_u8() % 227U));
                if (cmd.chaos_id == LSCB_CHAOS_CLEAR_FAULTS) {
                    cmd.chaos_id = 250U;
                }
            } else if (op_sel == LSCB_OP_INJECT_FCC_FAULT) {
                cmd.fcc_fault_lane = static_cast<std::uint8_t>(rng.next_u8() % 10U);
                cmd.fcc_fault_mode = static_cast<std::uint8_t>(rng.next_u8() % 16U);
            }
            lscb_command_pack(&cmd, buf64);
            (void)session.apply_lscb(buf64);
        }

        // 3. Fuzz LSRB v5, LSWB, LSMN headers
        rng.fill_bytes(buf48, sizeof(buf48));
        if (iter % 4U == 0U) {
            buf48[0] = LSRB_MAGIC_0;
            buf48[1] = LSRB_MAGIC_1;
            buf48[2] = LSRB_MAGIC_2;
            buf48[3] = LSRB_MAGIC_3;
        }
        LsrbHeader_t rh{};
        (void)lsrb_header_unpack(buf48, &rh);

        rng.fill_bytes(buf32, sizeof(buf32));
        if (iter % 4U == 0U) {
            buf32[0] = LSWB_MAGIC_0;
            buf32[1] = LSWB_MAGIC_1;
            buf32[2] = LSWB_MAGIC_2;
            buf32[3] = LSWB_MAGIC_3;
        }
        LswbHeader_t wh{};
        (void)lswb_header_unpack(buf32, &wh);

        rng.fill_bytes(buf16, sizeof(buf16));
        if (iter % 4U == 0U) {
            buf16[0] = LSMN_MAGIC_0;
            buf16[1] = LSMN_MAGIC_1;
            buf16[2] = LSMN_MAGIC_2;
            buf16[3] = LSMN_MAGIC_3;
        }
        LsmnHeader_t mh{};
        (void)lsmn_header_unpack(buf16, &mh);

        // 4. Fuzz BinaryReader bounds checking on truncated/random slices
        const std::size_t rlen = static_cast<std::size_t>(rng.next_u32() % 17U);
        chart::BinaryReader rdr(buf16, rlen);
        try {
            switch (rng.next_u32() % 8U) {
                case 0U: (void)rdr.read_u8(); break;
                case 1U: (void)rdr.read_u16(); break;
                case 2U: (void)rdr.read_i16(); break;
                case 3U: (void)rdr.read_u32(); break;
                case 4U: (void)rdr.read_u64(); break;
                case 5U: (void)rdr.read_f64(); break;
                case 6U: (void)rdr.read_str16(); break;
                default: rdr.seek(rlen + 1U); break;
            }
        } catch (const std::exception&) {
            ++reader_caught;
        }
    }

    LS_CHECK(lsfb_valid > 0U);
    LS_CHECK(lsfb_rejected > 0U);
    LS_CHECK(lscb_rejected > 0U);
    LS_CHECK(reader_caught > 0U);

    // Ensure SimSession stays completely healthy & finite after 100k fuzzed commands
    session.clear_faults();
    (void)session.set_control_mode(chart::ControlMode::AUTONOMOUS);
    session.step_once(sim::StepPolicy::FORCE);
    const auto frame = session.build_lsfb_frame(
        sim::FrameDetail::FULL_TLV, sim::StreamMode::LIVE);
    LsfbHeader_t post_hdr{};
    LS_CHECK_EQ(lsfb_header_unpack(frame.data(), &post_hdr), 0);
    LS_CHECK(std::isfinite(post_hdr.alt_msl_ft));
    LS_CHECK(std::isfinite(post_hdr.ias_kt));
    LS_CHECK(std::isfinite(post_hdr.time_warp));
}

}  // namespace

int main(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--iterations") {
            const long long parsed = std::strtoll(argv[i + 1], nullptr, 10);
            if (parsed > 0) {
                g_fuzz_iterations = static_cast<std::uint64_t>(parsed);
            }
        }
    }
    return leftseat::test::run_all("test_protocol_fuzz_robustness");
}
