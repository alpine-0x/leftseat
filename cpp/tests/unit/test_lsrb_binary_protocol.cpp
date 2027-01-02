#include "test_harness.hpp"
#include "../checkrides/pilot_session_adapter.hpp"

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/sim/scenarios.hpp"

#include <cmath>
#include <cstring>
#include <set>
#include <string>
#include <vector>

namespace {

using namespace leftseat;

LS_TEST(lsfb_header_544b_and_lscb_64b_pack_unpack_fidelity) {
    LS_CHECK_EQ(sizeof(LsfbHeader_t), 544u);
    LS_CHECK_EQ(sizeof(LscbCommand_t), 64u);
    LS_CHECK_EQ(sizeof(LsfbTlvHeader_t), 8u);
    LS_CHECK_EQ(sizeof(LsfbAdsbEntry_t), 48u);
    LS_CHECK_EQ(sizeof(LsfbGlidePoint_t), 8u);
    LS_CHECK_EQ(sizeof(LsfbCloudEntry_t), 64u);
    LS_CHECK_EQ(sizeof(LsfbTouchdownEntry_t), 32u);
    LS_CHECK_EQ(sizeof(LswbHeader_t), 32u);
    LS_CHECK_EQ(sizeof(LsrbHeader_t), 48u);
    LS_CHECK_EQ(sizeof(LsmnHeader_t), 16u);

    LsfbHeader_t h{};
    lsfb_header_init(&h);
    h.flags = LSFB_FLAG_KEYFRAME_FULL_TLV | LSFB_FLAG_REPLAY_MODE;
    h.sim_time_s = 123.456;
    h.lat_deg = 37.6213;
    h.lon_deg = -122.3790;
    h.alt_msl_ft = 4500.5f;
    h.ias_kt = 92.5f;
    h.checkride_score = 98.5f;
    h.truth_flags = LSFB_TRUTH_CHECKRIDE_PASSED | LSFB_TRUTH_FD_ACTIVE;
    h.active_faults_mask = (1u << 21) | (1u << 3);
    h.fcc_redundancy_mode = 1u;
    h.active_lane = 1u;
    h.lane_health_mask = 0x0Eu;
    h.adahrs_health_mask = 0x06u;
    h.adahrs_ssm_packed = 0x03u;
    h.scenario_index = 17u;
    std::memcpy(h.dep_icao, "KPAO", 4);
    std::memcpy(h.dst_icao, "KHAF", 4);
    h.precip_rate_norm = 0.85f;
    h.nexrad_dbz = 54.0f;
    h.turbulence_intensity = 0.78f;
    h.convective_vertical_fpm = 640.0f;
    h.lightning_intensity = 0.65f;
    h.gear_static_friction = 0.28f;
    h.density_altitude_ft = 8450.0f;
    h.precip_type = static_cast<uint8_t>(LSFB_PRECIP_THUNDERSTORM_HAIL);
    h.surface_contamination = static_cast<uint8_t>(LSFB_CONTAM_COMPACTED_SNOW);
    h.runway_rcc = 3u;
    h.isa_delta_t_c = -18;
    h.tail_bytes = 256u;

    uint8_t buf544[LSFB_HEADER_BYTES]{};
    lsfb_header_pack(&h, buf544);
    LsfbHeader_t h2{};
    LS_CHECK_EQ(lsfb_header_unpack(buf544, &h2), 0);
    LS_CHECK_EQ(h2.version, LSRB_PROTOCOL_VERSION);
    LS_CHECK_EQ(h2.flags, h.flags);
    LS_CHECK_NEAR(h2.sim_time_s, 123.456, 1e-9);
    LS_CHECK_NEAR(h2.lat_deg, 37.6213, 1e-9);
    LS_CHECK_NEAR(h2.lon_deg, -122.3790, 1e-9);
    LS_CHECK_NEAR(h2.alt_msl_ft, 4500.5f, 1e-5f);
    LS_CHECK_NEAR(h2.checkride_score, 98.5f, 1e-5f);
    LS_CHECK_EQ(h2.truth_flags, h.truth_flags);
    LS_CHECK_EQ(h2.active_faults_mask, h.active_faults_mask);
    LS_CHECK_EQ(h2.fcc_redundancy_mode, 1u);
    LS_CHECK_EQ(h2.active_lane, 1u);
    LS_CHECK_EQ(h2.lane_health_mask, 0x0Eu);
    LS_CHECK_EQ(h2.adahrs_health_mask, 0x06u);
    LS_CHECK_EQ(h2.scenario_index, 17u);
    LS_CHECK(std::memcmp(h2.dep_icao, "KPAO", 4) == 0);
    LS_CHECK(std::memcmp(h2.dst_icao, "KHAF", 4) == 0);
    LS_CHECK_NEAR(h2.precip_rate_norm, 0.85f, 1e-5f);
    LS_CHECK_NEAR(h2.nexrad_dbz, 54.0f, 1e-4f);
    LS_CHECK_NEAR(h2.turbulence_intensity, 0.78f, 1e-5f);
    LS_CHECK_NEAR(h2.convective_vertical_fpm, 640.0f, 1e-3f);
    LS_CHECK_NEAR(h2.lightning_intensity, 0.65f, 1e-5f);
    LS_CHECK_NEAR(h2.gear_static_friction, 0.28f, 1e-5f);
    LS_CHECK_NEAR(h2.density_altitude_ft, 8450.0f, 1e-3f);
    LS_CHECK_EQ(h2.precip_type, static_cast<uint8_t>(LSFB_PRECIP_THUNDERSTORM_HAIL));
    LS_CHECK_EQ(h2.surface_contamination, static_cast<uint8_t>(LSFB_CONTAM_COMPACTED_SNOW));
    LS_CHECK_EQ(h2.runway_rcc, 3u);
    LS_CHECK_EQ(h2.isa_delta_t_c, static_cast<int8_t>(-18));
    LS_CHECK_EQ(h2.tail_bytes, 256u);

    // LSCB pack/unpack + all 12 analog controls + FCC faults via SimSession::apply_lscb
    LscbCommand_t cmd{};
    lscb_command_init(&cmd);
    cmd.cmd_opcode = LSCB_OP_MANUAL_INPUT;
    cmd.takeover_flag = 1u;
    cmd.aileron_e4 = -2500;       // -0.25
    cmd.elevator_e4 = 1500;       // +0.15
    cmd.rudder_e4 = -1000;        // -0.10
    cmd.elevator_trim_e4 = 500;   // +0.05
    cmd.left_brake_e4 = 4000;     // 0.40
    cmd.right_brake_e4 = 6000;    // 0.60
    cmd.throttle_e4 = 7500;       // 0.75
    cmd.mixture_e4 = 8200;        // 0.82
    cmd.kollsman_e2 = 3012;       // 30.12 inHg
    cmd.com_khz_off = 10600;      // 118.600 MHz
    cmd.nav_khz_off = 9000;       // 117.000 MHz
    cmd.obs_e1 = 1925;            // 192.5 deg
    cmd.switch_mask = (1u << LSCB_SW_MASTER_BAT) | (1u << LSCB_SW_AVIONICS) | (1u << LSCB_SW_CARB_HEAT);
    cmd.switch_values = (1u << LSCB_SW_MASTER_BAT) | (1u << LSCB_SW_AVIONICS) | (1u << LSCB_SW_CARB_HEAT);
    cmd.client_seq = 42u;

    uint8_t raw64[64]{};
    lscb_command_pack(&cmd, raw64);
    LscbCommand_t cmd2{};
    LS_CHECK_EQ(lscb_command_unpack(raw64, &cmd2), 0);
    LS_CHECK_EQ(cmd2.aileron_e4, -2500);
    LS_CHECK_EQ(cmd2.obs_e1, 1925u);
    LS_CHECK_EQ(cmd2.client_seq, 42u);

    auto handle = std::make_shared<leftseat::test::PilotAdapterHandle>();
    sim::SimSession session(
        "airborne_bay_cruise",
        leftseat::test::make_pilot_session_adapter(handle),
        leftseat::test::data_dir(),
        leftseat::test::aircraft_dir());
    LS_CHECK(session.apply_lscb(raw64));
    LS_CHECK(session.control_mode() == chart::ControlMode::MANUAL);
    session.step_once(sim::StepPolicy::FORCE);
    const auto frame_bytes = session.build_lsfb_frame(
        sim::FrameDetail::FULL_TLV, sim::StreamMode::LIVE);
    LsfbHeader_t fh{};
    LS_CHECK_EQ(lsfb_header_unpack(frame_bytes.data(), &fh), 0);
    LS_CHECK_NEAR(fh.act_kollsman_inhg, 30.12f, 0.02f);
    LS_CHECK_NEAR(fh.act_com_freq_mhz, 118.600f, 0.005f);
    LS_CHECK_NEAR(fh.act_nav_freq_mhz, 117.000f, 0.005f);
    LS_CHECK_NEAR(fh.act_obs_deg, 192.5f, 0.2f);
    LS_CHECK_NEAR(fh.act_throttle, 0.75f, 0.05f);
    LS_CHECK_NEAR(fh.act_mixture, 0.82f, 0.05f);
    LS_CHECK_NEAR(fh.act_left_brake, 0.40f, 0.05f);
    LS_CHECK_NEAR(fh.act_right_brake, 0.60f, 0.05f);

    // LSCB_OP_INJECT_FCC_FAULT + LSCB_OP_SET_ESP + LSCB_OP_SET_TIME
    LscbCommand_t fcmd{};
    lscb_command_init(&fcmd);
    fcmd.cmd_opcode = LSCB_OP_INJECT_FCC_FAULT;
    fcmd.fcc_fault_lane = 0u;
    fcmd.fcc_fault_mode = static_cast<uint8_t>(FCC_FAULT_HARDOVER_POS);
    fcmd.fcc_fault_param = 0.85f;
    LS_CHECK(session.apply_lscb(fcmd));
    LS_CHECK((session.active_faults_mask() & (1u << 21)) != 0u);

    lscb_command_init(&fcmd);
    fcmd.cmd_opcode = LSCB_OP_SET_ESP;
    fcmd.esp_enabled = 0u;
    LS_CHECK(session.apply_lscb(fcmd));
    LS_CHECK(session.esp_policy() == chart::EspPolicy::DISABLED);

    lscb_command_init(&fcmd);
    fcmd.cmd_opcode = LSCB_OP_SET_TIME;
    fcmd.paused = 1u;
    fcmd.time_warp = 4.0f;
    LS_CHECK(session.apply_lscb(fcmd));
    LS_CHECK(session.paused());
    LS_CHECK_NEAR(session.time_warp(), 4.0, 1e-6);
}

LS_TEST(lswb_lsrb_v5_lsmn_and_tlv_tags_1_to_7_round_trip) {
    // 1. Pack & verify all 7 TLV tags explicitly in one LSFB frame
    LsfbHeader_t hdr{};
    lsfb_header_init(&hdr);
    hdr.flags = LSFB_FLAG_KEYFRAME_FULL_TLV;

    chart::BinaryWriter tail;
    std::vector<LsfbAdsbEntry_t> adsb(1);
    adsb[0].lat_deg = 37.50;
    adsb[0].lon_deg = -122.20;
    adsb[0].alt_msl_ft = 3500.0f;
    adsb[0].groundspeed_kt = 105.0f;
    std::memcpy(adsb[0].icao_hex, "A17201", 6);
    std::memcpy(adsb[0].callsign, "N482SP  ", 8);
    hdr.adsb_count = 1u;
    chart::append_tlv_record(tail, LSFB_TAG_ADSB, 1u, chart::pack_adsb_tlv(adsb));

    std::vector<chart::LatLon> ring = {{37.46, -122.11}, {37.47, -122.12}, {37.48, -122.10}};
    hdr.glide_pts = 3u;
    chart::append_tlv_record(tail, LSFB_TAG_GLIDE_RING, 3u, chart::pack_glide_ring_tlv(ring));

    std::vector<LsfbCloudEntry_t> clouds(1);
    std::memcpy(clouds[0].name, "TestStratus", 11);
    clouds[0].center_lat_deg = 37.5f;
    clouds[0].center_lon_deg = -122.2f;
    clouds[0].radius_nm = 8.0f;
    clouds[0].cloud_base_msl_ft = 800.0f;
    clouds[0].cloud_top_msl_ft = 3200.0f;
    clouds[0].visibility_sm = 1.5f;
    clouds[0].drift_heading_deg = 105.0f;
    clouds[0].drift_speed_kt = 14.0f;
    clouds[0].nexrad_dbz = 52.0f;
    clouds[0].precip_rate_norm = 0.85f;
    clouds[0].precip_type = static_cast<uint8_t>(LSFB_PRECIP_THUNDERSTORM_HAIL);
    clouds[0].is_convective = 1u;
    hdr.cloud_cnt = 1u;
    chart::append_tlv_record(tail, LSFB_TAG_CLOUDS, 1u, chart::pack_clouds_tlv(clouds));

    std::vector<std::string> events = {"RUNUP_PASSED", "ILS_LOC_CAPTURED"};
    hdr.event_cnt = 2u;
    chart::append_tlv_record(tail, LSFB_TAG_EVENTS, 2u, chart::pack_events_tlv(events));

    std::vector<chart::RadioLogEntry> radio_log = {
        {12.5, chart::RadioDirection::TX, 118.6, "N172LS", "Palo Alto Tower", chart::RadioIntent::REQ_TAKEOFF, "Ready for departure RWY 31"}
    };
    hdr.radio_cnt = 1u;
    chart::append_tlv_record(tail, LSFB_TAG_RADIO, 1u, chart::pack_radio_tlv(radio_log));

    chart::LsfbPathsAndStrings paths;
    paths.scenario_id = "kpao_to_khaf_xc";
    paths.active_waypoint = "KHAF";
    paths.active_checklist = chart::ChecklistRef{chart::ChecklistId::CRUISE_NAVIGATION, {}};
    paths.active_node = "CrossCountryEnroute";
    paths.outcome = chart::MissionOutcome::IN_PROGRESS;
    paths.bt_active_path = {"Mission", "Enroute"};
    chart::append_tlv_record(
        tail, LSFB_TAG_PATHS_AND_STRINGS, 1u, chart::pack_paths_and_strings_tlv(paths));

    LsfbTouchdownEntry_t td{};
    td.sim_time_s = 320.5;
    td.along_m = 145.0f;
    td.cross_m = 1.2f;
    td.sink_rate_fpm = 180.0f;
    td.ias_kt = 54.0f;
    std::memcpy(td.runway_end_id, "31  ", 4);
    chart::LsfbViolationEntry vio{
        10.0, 91.0f, 90.0f,
        chart::ViolationSeverity::WARNING,
        chart::ViolationCode::FUEL_IMBALANCE_EXCESSIVE,
        "Sample warning"};
    hdr.touchdown_cnt = 1u;
    hdr.violation_cnt = 1u;
    chart::append_tlv_record(
        tail, LSFB_TAG_CHECKRIDE_FULL, 1u, chart::pack_checkride_full_tlv({td}, {vio}));

    const auto lsfb_frame = chart::pack_lsfb_frame(hdr, tail.data());
    LS_CHECK(lsfb_frame.size() > LSFB_HEADER_BYTES);

    LsfbHeader_t unpacked_hdr{};
    LS_CHECK_EQ(lsfb_header_unpack(lsfb_frame.data(), &unpacked_hdr), 0);
    LS_CHECK_EQ(unpacked_hdr.tail_bytes, static_cast<uint16_t>(lsfb_frame.size() - LSFB_HEADER_BYTES));

    std::set<uint16_t> seen_tags;
    std::size_t off = LSFB_HEADER_BYTES;
    while (off + 8u <= lsfb_frame.size()) {
        LsfbTlvHeader_t th{};
        lsfb_tlv_header_unpack(lsfb_frame.data() + off, &th);
        off += 8u;
        LS_CHECK(off + th.byte_len <= lsfb_frame.size());
        seen_tags.insert(th.tag);
        if (th.tag == LSFB_TAG_ADSB) {
            LS_CHECK_EQ(th.byte_len, sizeof(LsfbAdsbEntry_t));
        } else if (th.tag == LSFB_TAG_GLIDE_RING) {
            LS_CHECK_EQ(th.byte_len, 3u * sizeof(LsfbGlidePoint_t));
        } else if (th.tag == LSFB_TAG_CLOUDS) {
            LS_CHECK_EQ(th.byte_len, sizeof(LsfbCloudEntry_t));
        }
        off += th.byte_len;
    }
    LS_CHECK_EQ(off, lsfb_frame.size());
    for (uint16_t tag = 1u; tag <= 7u; ++tag) {
        LS_CHECK_MSG(seen_tags.count(tag) == 1u, "Missing TLV tag 1..7");
    }

    // 2. LSWB build & section directory verification (including 48 scenario catalog)
    auto handle = std::make_shared<leftseat::test::PilotAdapterHandle>();
    sim::SimSession session(
        "kpao_to_khaf_xc",
        leftseat::test::make_pilot_session_adapter(handle),
        leftseat::test::data_dir(),
        leftseat::test::aircraft_dir());
    session.step_once(sim::StepPolicy::FORCE);
    const auto lswb = session.build_lswb_world(sim::WorldCatalogMode::INCLUDE_SCENARIOS);
    LS_CHECK(lswb.size() >= 32u + 9u * 8u);
    LswbHeader_t wh{};
    LS_CHECK_EQ(lswb_header_unpack(lswb.data(), &wh), 0);
    LS_CHECK_EQ(wh.version, LSRB_PROTOCOL_VERSION);
    LS_CHECK(std::memcmp(wh.origin_icao, "KPAO", 4) == 0);

    std::vector<LswbSectionDirEntry_t> dir(9);
    for (std::size_t i = 0; i < 9; ++i) {
        dir[i].offset = lsrb_read_u32_le(lswb.data() + 32u + i * 8u);
        dir[i].count = lsrb_read_u32_le(lswb.data() + 32u + i * 8u + 4u);
        LS_CHECK(dir[i].offset > 0u && dir[i].offset <= lswb.size());
    }
    LS_CHECK_EQ(dir[0].count, 25u);   // airports
    LS_CHECK_EQ(dir[1].count, 16u);   // emergency fields
    LS_CHECK(dir[2].count >= 1u);     // terrain patches
    LS_CHECK_EQ(dir[3].count, 194u);  // obstacles
    LS_CHECK_EQ(dir[4].count, 18u);   // airspace shelves
    LS_CHECK_EQ(dir[5].count, 8u);    // TRACON sectors
    LS_CHECK_EQ(dir[7].count, 1u);    // flight_plan
    LS_CHECK_EQ(dir[8].count, 48u);   // scenario_catalog

    // 3. LSRB v5 & LSMN round-trip verification
    chart::LsrbMeta meta{"nominal_kpao_khaf_xc", "Title", "Sub", "Desc", "Nominal",
                         "KPAO", "KHAF", "31", "30", chart::MissionOutcome::FLIGHT_COMPLETE};
    std::vector<chart::LsrbHighlight> hls = {
        {10.5, chart::HighlightKind::MILESTONE, "Engine Start"},
        {120.0, chart::HighlightKind::SUCCESS, "Shutdown"},
    };
    chart::LsrbArchiveInput lsrb_in;
    lsrb_in.meta = meta;
    lsrb_in.highlights = hls;
    lsrb_in.lswb_bytes = lswb;
    lsrb_in.lsfb_frames_bytes = lsfb_frame;
    lsrb_in.duration_s = 120.5;
    lsrb_in.sample_hz = 2.0f;
    lsrb_in.frame_count = 1u;
    lsrb_in.seed = 301u;
    lsrb_in.checkride_score = 99.5f;
    lsrb_in.checkride_passed = true;
    lsrb_in.flags = 0u;
    const auto lsrb = chart::pack_lsrb_archive(lsrb_in);
    LsrbHeader_t rh{};
    LS_CHECK_EQ(lsrb_header_unpack(lsrb.data(), &rh), 0);
    LS_CHECK_EQ(rh.version, LSRB_PROTOCOL_VERSION);
    LS_CHECK_NEAR(rh.duration_s, 120.5, 1e-9);
    LS_CHECK_EQ(rh.frame_count, 1u);
    LS_CHECK_EQ(rh.highlights_count, 2u);
    LS_CHECK_EQ(rh.world_bytes, static_cast<uint32_t>(lswb.size()));
    LS_CHECK_EQ(rh.frames_bytes, static_cast<uint32_t>(lsfb_frame.size()));
    LS_CHECK_EQ(rh.checkride_passed, 1u);
    LS_CHECK_NEAR(rh.checkride_score, 99.5f, 1e-5f);

    chart::BinaryReader rdr(lsrb.data() + 48u, lsrb.size() - 48u);
    LS_CHECK_EQ(rdr.read_str16(), "nominal_kpao_khaf_xc");
    LS_CHECK_EQ(rdr.read_str16(), "Title");
    LS_CHECK_EQ(rdr.read_str16(), "Sub");
    LS_CHECK_EQ(rdr.read_str16(), "Desc");
    LS_CHECK_EQ(rdr.read_str16(), "Nominal");
    LS_CHECK_EQ(rdr.read_str16(), "KPAO");
    LS_CHECK_EQ(rdr.read_str16(), "KHAF");
    LS_CHECK_EQ(rdr.read_str16(), "31");
    LS_CHECK_EQ(rdr.read_str16(), "30");
    LS_CHECK_EQ(rdr.read_str16(), "FLIGHT_COMPLETE");
    LS_CHECK_EQ(rdr.pos(), static_cast<std::size_t>(rh.meta_bytes));

    const auto lsmn = chart::pack_lsmn_manifest(
        {chart::LsmnEntry{"nominal_kpao_khaf_xc", "Title", "Sub", "Desc", "Nominal",
                          "nominal.flightreplay.bin.gz", static_cast<uint32_t>(lsrb.size()),
                          120.5f, 1u, "KPAO", "KHAF", chart::MissionOutcome::FLIGHT_COMPLETE, 1u, 99.5f}},
        1735689600ULL);
    LsmnHeader_t mh{};
    LS_CHECK_EQ(lsmn_header_unpack(lsmn.data(), &mh), 0);
    LS_CHECK_EQ(mh.version, LSRB_PROTOCOL_VERSION);
    LS_CHECK_EQ(mh.count, 1u);
    LS_CHECK_EQ(mh.generated_epoch_s, 1735689600ULL);
    chart::BinaryReader mr(lsmn.data() + 16u, lsmn.size() - 16u);
    LS_CHECK_EQ(mr.read_str16(), "nominal_kpao_khaf_xc");
    LS_CHECK_EQ(mr.read_str16(), "Title");
    (void)mr.read_str16();
    (void)mr.read_str16();
    (void)mr.read_str16();
    LS_CHECK_EQ(mr.read_str16(), "nominal.flightreplay.bin.gz");
    LS_CHECK_EQ(mr.read_u32(), static_cast<uint32_t>(lsrb.size()));
    LS_CHECK_NEAR(mr.read_f32(), 120.5f, 1e-4f);
    LS_CHECK_EQ(mr.read_u32(), 1u);
    LS_CHECK_EQ(mr.read_str16(), "KPAO");
    LS_CHECK_EQ(mr.read_str16(), "KHAF");
    LS_CHECK_EQ(mr.read_str16(), "FLIGHT_COMPLETE");
    LS_CHECK_EQ(mr.read_u8(), 1u);
    LS_CHECK_NEAR(mr.read_f32(), 99.5f, 1e-4f);
    LS_CHECK_EQ(mr.remaining(), 0u);
}

LS_TEST(sim_session_all_48_live_scenarios_and_29_chaos_triggers_plus_clear) {
    const auto& scenarios = sim::all_live_scenarios();
    LS_CHECK_EQ(scenarios.size(), 48u);
    LS_CHECK_EQ(sim::all_curated_replays().size(), 36u);
    const auto& chaos_names = sim::all_chaos_trigger_names();
    LS_CHECK_EQ(chaos_names.size(), 29u);

    auto handle = std::make_shared<leftseat::test::PilotAdapterHandle>();
    sim::SimSession session(
        scenarios.front().id,
        leftseat::test::make_pilot_session_adapter(handle),
        leftseat::test::data_dir(),
        leftseat::test::aircraft_dir());

    // Verify all 48 live scenarios load cleanly, step, and emit valid LSFB + LSWB
    for (const auto& sc : scenarios) {
        LS_CHECK_MSG(session.load_scenario_by_index(sc.index), sc.id.c_str());
        LS_CHECK_EQ(session.scenario_id(), sc.id);
        LS_CHECK_EQ(session.scenario_index(), sc.index);
        session.step_n(12, sim::StepPolicy::FORCE);
        const auto frame = session.build_lsfb_frame(
            sim::FrameDetail::FULL_TLV, sim::StreamMode::LIVE);
        LS_CHECK(frame.size() >= LSFB_HEADER_BYTES);
        LsfbHeader_t fh{};
        LS_CHECK_EQ(lsfb_header_unpack(frame.data(), &fh), 0);
        LS_CHECK_EQ(fh.scenario_index, sc.index);
        LS_CHECK(std::isfinite(fh.alt_msl_ft));
        LS_CHECK(std::isfinite(fh.ias_kt));
        LS_CHECK(fh.tail_bytes > 0u);
    }

    // Verify all 29 chaos triggers (indices 0..28) set their respective bit & clear_faults resets all
    LS_CHECK(session.load_scenario("airborne_bay_cruise"));
    session.step_n(10, sim::StepPolicy::FORCE);
    for (std::size_t idx = 0; idx < chaos_names.size(); ++idx) {
        const auto chaos_id = sim::chaos_id_from_name(chaos_names[idx]);
        LS_CHECK_MSG(chaos_id.has_value() && session.inject_chaos(*chaos_id), chaos_names[idx].c_str());
        const uint32_t bit = (1u << static_cast<uint32_t>(idx));
        LS_CHECK_MSG((session.active_faults_mask() & bit) != 0u, chaos_names[idx].c_str());

        session.clear_faults();
        LS_CHECK_EQ(session.active_faults_mask(), 0u);

        // Also test via binary LSCB command opcode LSCB_OP_INJECT_CHAOS + LSCB_CHAOS_CLEAR_FAULTS
        LscbCommand_t c{};
        lscb_command_init(&c);
        c.cmd_opcode = LSCB_OP_INJECT_CHAOS;
        c.chaos_id = static_cast<uint8_t>(idx);
        LS_CHECK(session.apply_lscb(c));
        LS_CHECK((session.active_faults_mask() & bit) != 0u);

        c.chaos_id = LSCB_CHAOS_CLEAR_FAULTS;
        LS_CHECK(session.apply_lscb(c));
        LS_CHECK_EQ(session.active_faults_mask(), 0u);
    }

    // Verify FCC lane fault injection + clear_faults resets DAL-A FCC MVS latches back to TRIPLEX
    LS_CHECK(session.inject_chaos(sim::ChaosFaultId::FAULT_FCC_LANE_A));
    session.step_n(20, sim::StepPolicy::FORCE);
    LS_CHECK_EQ(session.last_pilot_telemetry().fcc_redundancy_mode,
                static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX));
    session.clear_faults();
    session.step_n(2, sim::StepPolicy::FORCE);
    LS_CHECK_EQ(session.active_faults_mask(), 0u);
    LS_CHECK_EQ(session.last_pilot_telemetry().fcc_redundancy_mode,
                static_cast<uint8_t>(FCC_REDUNDANCY_TRIPLEX));
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_lsrb_binary_protocol");
}
