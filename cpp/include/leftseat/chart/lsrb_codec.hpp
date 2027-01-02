#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/chart_world.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/radio.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace leftseat::chart {

class BinaryWriter {
public:
    void reserve(std::size_t bytes) { buf_.reserve(bytes); }
    [[nodiscard]] std::size_t size() const noexcept { return buf_.size(); }
    [[nodiscard]] const std::vector<std::uint8_t>& data() const noexcept { return buf_; }
    [[nodiscard]] std::vector<std::uint8_t> take() noexcept { return std::move(buf_); }

    void write_u8(std::uint8_t v);
    void write_u16(std::uint16_t v);
    void write_i16(std::int16_t v);
    void write_u32(std::uint32_t v);
    void write_u64(std::uint64_t v);
    void write_f32(float v);
    void write_f64(double v);
    void write_bytes(const void* data, std::size_t len);
    void write_fixed_ascii(std::string_view s, std::size_t width);
    void write_str16(std::string_view s);
    void write_str8(std::string_view s);

    void patch_u32(std::size_t offset, std::uint32_t v);

private:
    std::vector<std::uint8_t> buf_;
};

class BinaryReader {
public:
    BinaryReader(const std::uint8_t* data, std::size_t size) noexcept
        : data_(data), size_(size) {}

    [[nodiscard]] std::size_t remaining() const noexcept { return size_ - pos_; }
    [[nodiscard]] std::size_t pos() const noexcept { return pos_; }
    void seek(std::size_t offset);

    [[nodiscard]] std::uint8_t read_u8();
    [[nodiscard]] std::uint16_t read_u16();
    [[nodiscard]] std::int16_t read_i16();
    [[nodiscard]] std::uint32_t read_u32();
    [[nodiscard]] std::uint64_t read_u64();
    [[nodiscard]] float read_f32();
    [[nodiscard]] double read_f64();
    [[nodiscard]] std::string read_fixed_ascii(std::size_t width);
    [[nodiscard]] std::string read_str16();
    [[nodiscard]] std::string read_str8();
    void read_bytes(void* dst, std::size_t len);

private:
    void require(std::size_t n) const;
    const std::uint8_t* data_ = nullptr;
    std::size_t size_ = 0;
    std::size_t pos_ = 0;
};

// ---------------------------------------------------------------------------
// LSFB TLV Tail Packing Helpers
// ---------------------------------------------------------------------------

struct LsfbViolationEntry {
    double sim_time_s = 0.0;
    float measured = 0.0f;
    float limit = 0.0f;
    ViolationSeverity severity = ViolationSeverity::WARNING;
    ViolationCode code = ViolationCode::VNE_EXCEEDED;
    std::string message;
};

struct LsfbPathsAndStrings {
    std::string scenario_id;
    std::string active_waypoint;
    ChecklistRef active_checklist{};
    std::string active_node;
    MissionOutcome outcome = MissionOutcome::IN_PROGRESS;
    AbortReason abort_reason = AbortReason::NONE;
    std::string active_procedure_id;
    std::string holding_fix;
    HoldingEntryType holding_entry_type = HoldingEntryType::NONE;
    std::string emergency_site_id;
    std::string traffic_threat_callsign;
    std::vector<std::string> bt_active_path;
    std::vector<std::string> assigned_taxi_route;
    std::vector<std::string> active_taxi_route;
};

void append_tlv_record(
    BinaryWriter& out,
    LsfbTlvTag_t tag,
    std::uint16_t count,
    const std::vector<std::uint8_t>& payload);

[[nodiscard]] std::vector<std::uint8_t> pack_adsb_tlv(
    const std::vector<LsfbAdsbEntry_t>& targets);

[[nodiscard]] std::vector<std::uint8_t> pack_glide_ring_tlv(
    const std::vector<LatLon>& ring);

[[nodiscard]] std::vector<std::uint8_t> pack_clouds_tlv(
    const std::vector<LsfbCloudEntry_t>& clouds);

[[nodiscard]] std::vector<std::uint8_t> pack_events_tlv(
    const std::vector<std::string>& events);

[[nodiscard]] std::vector<std::uint8_t> pack_radio_tlv(
    const std::vector<RadioLogEntry>& entries);

[[nodiscard]] std::vector<std::uint8_t> pack_paths_and_strings_tlv(
    const LsfbPathsAndStrings& paths);

[[nodiscard]] std::vector<std::uint8_t> pack_checkride_full_tlv(
    const std::vector<LsfbTouchdownEntry_t>& touchdowns,
    const std::vector<LsfbViolationEntry>& violations);

[[nodiscard]] std::vector<std::uint8_t> pack_lsfb_frame(
    LsfbHeader_t& hdr,
    const std::vector<std::uint8_t>& tlv_tail);

// ---------------------------------------------------------------------------
// LSWB Binary World Payload Serializer
// ---------------------------------------------------------------------------

struct LswbTerrainPatch {
    std::string id;
    TerrainLod lod = TerrainLod::REGIONAL;
    LatLonBox bounds{};
    GridDimensions dims{};
    std::vector<std::int16_t> elev_ft;
    std::vector<std::uint8_t> water_mask_bits;  // MSB-first packed bits
};

struct LswbWaypoint {
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_msl_ft = 0.0;
};

struct LswbFlightPlan {
    std::string departure_icao;
    std::string destination_icao;
    std::string departure_runway_id;
    std::string destination_runway_id;
    double cruise_alt_msl_ft = 0.0;
    std::vector<LswbWaypoint> waypoints;
};

struct LswbScenarioSummary {
    std::uint16_t index = 0;
    std::string id;
    std::string title;
    std::string category;
    std::string departure_icao;
    std::string destination_icao;
    std::string description;
};

struct RouteEndpoints {
    std::string dep_icao;
    std::string dst_icao;
};

[[nodiscard]] LswbTerrainPatch sample_terrain_patch(
    const TerrainGrid& terrain,
    const std::string& patch_id,
    TerrainLod lod,
    const LatLonBox& bounds,
    GridDimensions dims);

[[nodiscard]] std::vector<LswbTerrainPatch> build_dual_lod_terrain_patches(
    const ChartWorld& world,
    const RouteEndpoints& endpoints);

[[nodiscard]] std::vector<std::uint8_t> serialize_lswb(
    const ChartWorld& world,
    const LswbFlightPlan& flight_plan,
    const std::string& origin_icao,
    std::uint16_t world_seq = 1u,
    const InstrumentApproachProcedure* procedure = nullptr,
    const std::vector<LswbScenarioSummary>& scenarios = {});

// ---------------------------------------------------------------------------
// LSRB v5 & LSMN Packing Helpers
// ---------------------------------------------------------------------------

struct LsrbMeta {
    std::string id;
    std::string title;
    std::string subtitle;
    std::string description;
    std::string category;
    std::string departure_icao;
    std::string destination_icao;
    std::string departure_runway;
    std::string destination_runway;
    MissionOutcome outcome = MissionOutcome::IN_PROGRESS;
};

struct LsrbHighlight {
    double sim_time_s = 0.0;
    HighlightKind kind = HighlightKind::MILESTONE;
    std::string label;
};

struct LsmnEntry {
    std::string id;
    std::string title;
    std::string subtitle;
    std::string description;
    std::string category;
    std::string file;
    std::uint32_t size_bytes = 0;
    float duration_s = 0.0f;
    std::uint32_t frame_count = 0;
    std::string departure_icao;
    std::string destination_icao;
    MissionOutcome outcome = MissionOutcome::IN_PROGRESS;
    std::uint8_t checkride_passed = 1;
    float checkride_score = 100.0f;
};

struct LsrbArchiveInput {
    LsrbMeta meta;
    std::vector<LsrbHighlight> highlights;
    std::vector<std::uint8_t> lswb_bytes;
    std::vector<std::uint8_t> lsfb_frames_bytes;
    double duration_s = 0.0;
    float sample_hz = 2.0f;
    std::uint32_t frame_count = 0u;
    std::uint32_t seed = 0u;
    float checkride_score = 100.0f;
    bool checkride_passed = true;
    std::uint16_t flags = 0u;
};

[[nodiscard]] std::vector<std::uint8_t> pack_lsrb_archive(const LsrbArchiveInput& input);

[[nodiscard]] std::vector<std::uint8_t> pack_lsmn_manifest(
    const std::vector<LsmnEntry>& entries,
    std::uint64_t generated_epoch_s);

}  // namespace leftseat::chart
