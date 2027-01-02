#include "leftseat/chart/lsrb_codec.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace leftseat::chart {

void BinaryWriter::write_u8(std::uint8_t v) {
    buf_.push_back(v);
}

void BinaryWriter::write_u16(std::uint16_t v) {
    std::uint8_t tmp[2];
    lsrb_write_u16_le(tmp, v);
    buf_.insert(buf_.end(), tmp, tmp + 2);
}

void BinaryWriter::write_i16(std::int16_t v) {
    std::uint8_t tmp[2];
    lsrb_write_i16_le(tmp, v);
    buf_.insert(buf_.end(), tmp, tmp + 2);
}

void BinaryWriter::write_u32(std::uint32_t v) {
    std::uint8_t tmp[4];
    lsrb_write_u32_le(tmp, v);
    buf_.insert(buf_.end(), tmp, tmp + 4);
}

void BinaryWriter::write_u64(std::uint64_t v) {
    std::uint8_t tmp[8];
    lsrb_write_u64_le(tmp, v);
    buf_.insert(buf_.end(), tmp, tmp + 8);
}

void BinaryWriter::write_f32(float v) {
    std::uint8_t tmp[4];
    lsrb_write_f32_le(tmp, v);
    buf_.insert(buf_.end(), tmp, tmp + 4);
}

void BinaryWriter::write_f64(double v) {
    std::uint8_t tmp[8];
    lsrb_write_f64_le(tmp, v);
    buf_.insert(buf_.end(), tmp, tmp + 8);
}

void BinaryWriter::write_bytes(const void* data, std::size_t len) {
    if (len == 0) return;
    const auto* p = static_cast<const std::uint8_t*>(data);
    buf_.insert(buf_.end(), p, p + len);
}

void BinaryWriter::write_fixed_ascii(std::string_view s, std::size_t width) {
    const std::size_t copy_len = std::min(width, s.size());
    write_bytes(s.data(), copy_len);
    for (std::size_t i = copy_len; i < width; ++i) {
        buf_.push_back(0u);
    }
}

void BinaryWriter::write_str16(std::string_view s) {
    const std::size_t len = std::min<std::size_t>(s.size(), 65535u);
    write_u16(static_cast<std::uint16_t>(len));
    write_bytes(s.data(), len);
}

void BinaryWriter::write_str8(std::string_view s) {
    const std::size_t len = std::min<std::size_t>(s.size(), 255u);
    write_u8(static_cast<std::uint8_t>(len));
    write_bytes(s.data(), len);
}

void BinaryWriter::patch_u32(std::size_t offset, std::uint32_t v) {
    if (offset + 4u > buf_.size()) {
        throw std::out_of_range("BinaryWriter::patch_u32 out of bounds");
    }
    lsrb_write_u32_le(buf_.data() + offset, v);
}

void BinaryReader::require(std::size_t n) const {
    if (n > size_ - pos_) {
        throw std::out_of_range("BinaryReader unexpected EOF");
    }
}

void BinaryReader::seek(std::size_t offset) {
    if (offset > size_) {
        throw std::out_of_range("BinaryReader::seek out of bounds");
    }
    pos_ = offset;
}

std::uint8_t BinaryReader::read_u8() {
    require(1u);
    return data_[pos_++];
}

std::uint16_t BinaryReader::read_u16() {
    require(2u);
    const std::uint16_t v = lsrb_read_u16_le(data_ + pos_);
    pos_ += 2u;
    return v;
}

std::int16_t BinaryReader::read_i16() {
    require(2u);
    const std::int16_t v = lsrb_read_i16_le(data_ + pos_);
    pos_ += 2u;
    return v;
}

std::uint32_t BinaryReader::read_u32() {
    require(4u);
    const std::uint32_t v = lsrb_read_u32_le(data_ + pos_);
    pos_ += 4u;
    return v;
}

std::uint64_t BinaryReader::read_u64() {
    require(8u);
    const std::uint64_t v = lsrb_read_u64_le(data_ + pos_);
    pos_ += 8u;
    return v;
}

float BinaryReader::read_f32() {
    require(4u);
    const float v = lsrb_read_f32_le(data_ + pos_);
    pos_ += 4u;
    return v;
}

double BinaryReader::read_f64() {
    require(8u);
    const double v = lsrb_read_f64_le(data_ + pos_);
    pos_ += 8u;
    return v;
}

std::string BinaryReader::read_fixed_ascii(std::size_t width) {
    require(width);
    const char* p = reinterpret_cast<const char*>(data_ + pos_);
    std::size_t len = 0;
    while (len < width && p[len] != '\0') {
        ++len;
    }
    pos_ += width;
    return std::string(p, len);
}

std::string BinaryReader::read_str16() {
    const std::uint16_t len = read_u16();
    require(len);
    std::string s(reinterpret_cast<const char*>(data_ + pos_), len);
    pos_ += len;
    return s;
}

std::string BinaryReader::read_str8() {
    const std::uint8_t len = read_u8();
    require(len);
    std::string s(reinterpret_cast<const char*>(data_ + pos_), len);
    pos_ += len;
    return s;
}

void BinaryReader::read_bytes(void* dst, std::size_t len) {
    require(len);
    if (len > 0) {
        std::memcpy(dst, data_ + pos_, len);
        pos_ += len;
    }
}

// ---------------------------------------------------------------------------
// LSFB TLV Tail Packing Helpers
// ---------------------------------------------------------------------------

void append_tlv_record(
    BinaryWriter& out,
    LsfbTlvTag_t tag,
    std::uint16_t count,
    const std::vector<std::uint8_t>& payload) {
    LsfbTlvHeader_t hdr{};
    hdr.tag = static_cast<std::uint16_t>(tag);
    hdr.count = count;
    hdr.byte_len = static_cast<std::uint32_t>(payload.size());
    std::uint8_t hbuf[8];
    lsfb_tlv_header_pack(&hdr, hbuf);
    out.write_bytes(hbuf, sizeof(hbuf));
    if (!payload.empty()) {
        out.write_bytes(payload.data(), payload.size());
    }
}

std::vector<std::uint8_t> pack_adsb_tlv(const std::vector<LsfbAdsbEntry_t>& targets) {
    BinaryWriter w;
    w.reserve(targets.size() * 48u);
    for (const auto& t : targets) {
        w.write_f64(t.lat_deg);
        w.write_f64(t.lon_deg);
        w.write_f32(t.alt_msl_ft);
        w.write_f32(t.groundspeed_kt);
        w.write_f32(t.track_deg);
        w.write_f32(t.vertical_rate_fpm);
        w.write_bytes(t.icao_hex, sizeof(t.icao_hex));
        w.write_u8(t.on_ground);
        w.write_u8(t.threat_level);
        w.write_bytes(t.callsign, sizeof(t.callsign));
    }
    return w.take();
}

std::vector<std::uint8_t> pack_glide_ring_tlv(const std::vector<LatLon>& ring) {
    BinaryWriter w;
    w.reserve(ring.size() * 8u);
    for (const auto& pt : ring) {
        w.write_f32(static_cast<float>(pt.lat_deg));
        w.write_f32(static_cast<float>(pt.lon_deg));
    }
    return w.take();
}

std::vector<std::uint8_t> pack_clouds_tlv(const std::vector<LsfbCloudEntry_t>& clouds) {
    BinaryWriter w;
    w.reserve(clouds.size() * LSFB_CLOUD_ENTRY_BYTES);
    for (const auto& c : clouds) {
        w.write_bytes(c.name, sizeof(c.name));
        w.write_f32(c.center_lat_deg);
        w.write_f32(c.center_lon_deg);
        w.write_f32(c.radius_nm);
        w.write_f32(c.cloud_base_msl_ft);
        w.write_f32(c.cloud_top_msl_ft);
        w.write_f32(c.visibility_sm);
        w.write_f32(c.precip_rate_norm);
        w.write_f32(c.nexrad_dbz);
        w.write_f32(c.drift_heading_deg);
        w.write_f32(c.drift_speed_kt);
        w.write_f32(c.lightning_intensity);
        w.write_u8(c.precip_type);
        w.write_u8(c.is_convective);
        w.write_u8(c.hail_likely);
        w.write_u8(c._pad);
    }
    return w.take();
}

std::vector<std::uint8_t> pack_events_tlv(const std::vector<std::string>& events) {
    BinaryWriter w;
    for (const auto& ev : events) {
        w.write_str16(ev);
    }
    return w.take();
}

std::vector<std::uint8_t> pack_radio_tlv(const std::vector<RadioLogEntry>& entries) {
    BinaryWriter w;
    for (const auto& r : entries) {
        w.write_f64(r.sim_time_s);
        w.write_f32(static_cast<float>(r.freq_mhz));
        w.write_u8(static_cast<std::uint8_t>(r.direction));
        w.write_u8(static_cast<std::uint8_t>(r.intent));
        const std::size_t tlen = std::min<std::size_t>(r.phraseology.size(), 65535u);
        w.write_u16(static_cast<std::uint16_t>(tlen));
        w.write_fixed_ascii(r.sender, 16u);
        w.write_fixed_ascii(r.recipient, 16u);
        w.write_bytes(r.phraseology.data(), tlen);
    }
    return w.take();
}

std::vector<std::uint8_t> pack_paths_and_strings_tlv(const LsfbPathsAndStrings& paths) {
    BinaryWriter w;
    w.write_str16(paths.scenario_id);
    w.write_str16(paths.active_waypoint);
    w.write_str16(to_wire_string(paths.active_checklist));
    w.write_str16(paths.active_node);
    w.write_str16(to_string(paths.outcome));
    w.write_str16(to_wire_string(paths.abort_reason));
    w.write_str16(paths.active_procedure_id);
    w.write_str16(paths.holding_fix);
    w.write_str16(to_wire_string(paths.holding_entry_type));
    w.write_str16(paths.emergency_site_id);
    w.write_str16(paths.traffic_threat_callsign);

    const auto write_str_list = [&](const std::vector<std::string>& items) {
        const std::size_t n = std::min<std::size_t>(items.size(), 255u);
        w.write_u8(static_cast<std::uint8_t>(n));
        for (std::size_t i = 0; i < n; ++i) {
            w.write_str16(items[i]);
        }
    };
    write_str_list(paths.bt_active_path);
    write_str_list(paths.assigned_taxi_route);
    write_str_list(paths.active_taxi_route);
    return w.take();
}

std::vector<std::uint8_t> pack_checkride_full_tlv(
    const std::vector<LsfbTouchdownEntry_t>& touchdowns,
    const std::vector<LsfbViolationEntry>& violations) {
    BinaryWriter w;
    for (const auto& td : touchdowns) {
        w.write_f64(td.sim_time_s);
        w.write_f32(td.along_m);
        w.write_f32(td.cross_m);
        w.write_f32(td.sink_rate_fpm);
        w.write_f32(td.crab_deg);
        w.write_f32(td.ias_kt);
        w.write_bytes(td.runway_end_id, sizeof(td.runway_end_id));
    }
    for (const auto& v : violations) {
        w.write_f64(v.sim_time_s);
        w.write_f32(v.measured);
        w.write_f32(v.limit);
        w.write_u8(static_cast<std::uint8_t>(v.severity));
        const std::string_view code_sv = to_string(v.code);
        const std::size_t clen = std::min<std::size_t>(code_sv.size(), 255u);
        const std::size_t mlen = std::min<std::size_t>(v.message.size(), 65535u);
        w.write_u8(static_cast<std::uint8_t>(clen));
        w.write_u16(static_cast<std::uint16_t>(mlen));
        w.write_bytes(code_sv.data(), clen);
        w.write_bytes(v.message.data(), mlen);
    }
    return w.take();
}

std::vector<std::uint8_t> pack_lsfb_frame(
    LsfbHeader_t& hdr,
    const std::vector<std::uint8_t>& tlv_tail) {
    hdr.tail_bytes = static_cast<std::uint16_t>(
        std::min<std::size_t>(tlv_tail.size(), std::numeric_limits<std::uint16_t>::max()));
    std::vector<std::uint8_t> out(LSFB_HEADER_BYTES + hdr.tail_bytes);
    lsfb_header_pack(&hdr, out.data());
    if (hdr.tail_bytes > 0u) {
        std::memcpy(out.data() + LSFB_HEADER_BYTES, tlv_tail.data(), hdr.tail_bytes);
    }
    return out;
}

// ---------------------------------------------------------------------------
// LSWB Binary World Payload Serializer
// ---------------------------------------------------------------------------

LswbTerrainPatch sample_terrain_patch(
    const TerrainGrid& terrain,
    const std::string& patch_id,
    TerrainLod lod,
    const LatLonBox& bounds,
    GridDimensions dims) {
    const double la0 = std::clamp(bounds.lat_min_deg, terrain.lat_min_deg(), terrain.lat_max_deg());
    const double la1 = std::clamp(bounds.lat_max_deg, terrain.lat_min_deg(), terrain.lat_max_deg());
    const double lo0 = std::clamp(bounds.lon_min_deg, terrain.lon_min_deg(), terrain.lon_max_deg());
    const double lo1 = std::clamp(bounds.lon_max_deg, terrain.lon_min_deg(), terrain.lon_max_deg());

    LswbTerrainPatch patch;
    patch.id = patch_id;
    patch.lod = lod;
    patch.bounds = LatLonBox{la0, la1, lo0, lo1};
    patch.dims = dims;

    const std::size_t n_cells =
        static_cast<std::size_t>(dims.n_lat) * static_cast<std::size_t>(dims.n_lon);
    patch.elev_ft.resize(n_cells);
    patch.water_mask_bits.assign((n_cells + 7u) / 8u, 0u);

    for (std::uint16_t i = 0; i < dims.n_lat; ++i) {
        const double fi =
            (dims.n_lat > 1) ? (static_cast<double>(i) / static_cast<double>(dims.n_lat - 1)) : 0.0;
        const double lat = la0 + fi * (la1 - la0);
        for (std::uint16_t j = 0; j < dims.n_lon; ++j) {
            const double fj =
                (dims.n_lon > 1) ? (static_cast<double>(j) / static_cast<double>(dims.n_lon - 1)) : 0.0;
            const double lon = lo0 + fj * (lo1 - lo0);
            const LatLon pt{lat, lon};
            const double z = terrain.elevation_ft(pt);
            const long q = std::clamp(std::lround(z), -32768L, 32767L);
            const std::size_t idx =
                static_cast<std::size_t>(i) * static_cast<std::size_t>(dims.n_lon) + j;
            patch.elev_ft[idx] = static_cast<std::int16_t>(q);
            if (terrain.is_water(pt)) {
                patch.water_mask_bits[idx >> 3u] |= static_cast<std::uint8_t>(0x80u >> (idx & 7u));
            }
        }
    }
    return patch;
}

std::vector<LswbTerrainPatch> build_dual_lod_terrain_patches(
    const ChartWorld& world,
    const RouteEndpoints& endpoints) {
    std::vector<LswbTerrainPatch> patches;
    const auto& tg = world.terrain;
    if (tg.n_lat() < 2 || tg.n_lon() < 2) {
        return patches;
    }

    patches.push_back(sample_terrain_patch(
        tg, "regional_norcal", TerrainLod::REGIONAL, tg.bounds(), GridDimensions{136u, 128u}));

    const Airport* dep_ap = world.get_airport(endpoints.dep_icao);
    const Airport* dst_ap = world.get_airport(endpoints.dst_icao);
    if (dep_ap == nullptr) {
        return patches;
    }
    if (dst_ap == nullptr) {
        dst_ap = dep_ap;
    }

    struct PatchCenter {
        std::string id;
        double lat;
        double lon;
    };
    auto lower_str = [](std::string s) {
        for (char& ch : s) {
            if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
        }
        return s;
    };

    std::vector<PatchCenter> centers;
    centers.push_back({"local_" + lower_str(dep_ap->icao), dep_ap->ref_lat_deg, dep_ap->ref_lon_deg});
    const double route_dist_m = distance_m(
        LatLon{dep_ap->ref_lat_deg, dep_ap->ref_lon_deg},
        LatLon{dst_ap->ref_lat_deg, dst_ap->ref_lon_deg});
    if (route_dist_m > 20000.0) {
        centers.push_back({"local_" + lower_str(dst_ap->icao), dst_ap->ref_lat_deg, dst_ap->ref_lon_deg});
    }
    if (route_dist_m > 65000.0) {
        double mid_lat = 0.5 * (dep_ap->ref_lat_deg + dst_ap->ref_lat_deg);
        double mid_lon = 0.5 * (dep_ap->ref_lon_deg + dst_ap->ref_lon_deg);
        double best_z = -1e9;
        for (int k = 2; k < 19; ++k) {
            const double frac = static_cast<double>(k) / 20.0;
            const double la = dep_ap->ref_lat_deg + frac * (dst_ap->ref_lat_deg - dep_ap->ref_lat_deg);
            const double lo = dep_ap->ref_lon_deg + frac * (dst_ap->ref_lon_deg - dep_ap->ref_lon_deg);
            const double z = tg.elevation_ft(LatLon{la, lo});
            if (z > best_z) {
                best_z = z;
                mid_lat = la;
                mid_lon = lo;
            }
        }
        centers.push_back({"local_pass", mid_lat, mid_lon});
    }

    constexpr double half_dlat = 0.14;
    constexpr double half_dlon = 0.16;
    for (const auto& c : centers) {
        patches.push_back(sample_terrain_patch(
            tg, c.id, TerrainLod::LOCAL,
            LatLonBox{c.lat - half_dlat, c.lat + half_dlat, c.lon - half_dlon, c.lon + half_dlon},
            GridDimensions{88u, 88u}));
    }
    return patches;
}

namespace {

void write_opt_f32(BinaryWriter& w, const std::optional<double>& v) {
    if (v.has_value()) {
        w.write_u8(1u);
        w.write_f32(static_cast<float>(*v));
    } else {
        w.write_u8(0u);
    }
}

void write_holding_pattern(BinaryWriter& w, const HoldingPattern& h) {
    w.write_str8(h.fix_name);
    w.write_f64(h.fix_lat_deg);
    w.write_f64(h.fix_lon_deg);
    w.write_f32(static_cast<float>(h.inbound_course_true_deg));
    w.write_f32(static_cast<float>(h.inbound_course_mag_deg));
    w.write_u8((h.turn_direction == LateralDirection::LEFT) ? 1u : 0u);
    w.write_f32(static_cast<float>(h.leg_time_s));
    write_opt_f32(w, h.leg_length_nm);
    w.write_f32(static_cast<float>(h.min_alt_msl_ft));
    w.write_u8(static_cast<std::uint8_t>(h.nav_source));
    w.write_str8(h.vor_ident.value_or(""));
    write_opt_f32(w, h.vor_freq_mhz);
}

void write_procedure(BinaryWriter& w, const InstrumentApproachProcedure& p) {
    w.write_str16(p.id);
    w.write_fixed_ascii(p.airport_icao, 4u);
    w.write_str8(p.runway_end_id);
    w.write_u8(static_cast<std::uint8_t>(p.approach_type));
    w.write_str16(p.title);
    w.write_f32(static_cast<float>(p.final_course_true_deg));
    w.write_f32(static_cast<float>(p.final_course_mag_deg));
    w.write_f32(static_cast<float>(p.glidepath_deg));
    write_opt_f32(w, p.da_msl_ft);
    write_opt_f32(w, p.mda_msl_ft);
    w.write_f32(static_cast<float>(p.min_vis_sm));
    w.write_str8(p.vor_ident.value_or(""));
    write_opt_f32(w, p.vor_freq_mhz);
    w.write_u8(static_cast<std::uint8_t>(p.vor_to_from_final));

    auto write_fixes = [&](const std::vector<ApproachFix>& fixes) {
        w.write_u16(static_cast<std::uint16_t>(fixes.size()));
        for (const auto& fx : fixes) {
            w.write_str8(fx.name);
            w.write_f64(fx.lat_deg);
            w.write_f64(fx.lon_deg);
            w.write_str8(to_string(fx.role));
            w.write_f32(static_cast<float>(fx.min_alt_msl_ft));
            write_opt_f32(w, fx.dme_nm);
        }
    };
    write_fixes(p.iaf_fixes);
    write_fixes(p.final_legs);
    write_holding_pattern(w, p.missed_hold);
    if (p.iaf_hold.has_value()) {
        w.write_u8(1u);
        write_holding_pattern(w, *p.iaf_hold);
    } else {
        w.write_u8(0u);
    }
}

}  // namespace

std::vector<std::uint8_t> serialize_lswb(
    const ChartWorld& world,
    const LswbFlightPlan& flight_plan,
    const std::string& origin_icao,
    std::uint16_t world_seq,
    const InstrumentApproachProcedure* procedure,
    const std::vector<LswbScenarioSummary>& scenarios) {
    const Airport* orig = world.get_airport(origin_icao);
    if (orig == nullptr && !world.airports.empty()) {
        orig = &world.airports.begin()->second;
    }

    LswbHeader_t hdr{};
    lswb_header_init(&hdr);
    hdr.world_seq = world_seq;
    if (orig != nullptr) {
        hdr.origin_lat_deg = orig->ref_lat_deg;
        hdr.origin_lon_deg = orig->ref_lon_deg;
        hdr.origin_elev_ft = static_cast<float>(orig->elevation_ft);
        const std::size_t n = std::min<std::size_t>(orig->icao.size(), 4u);
        std::memcpy(hdr.origin_icao, orig->icao.data(), n);
    }

    BinaryWriter w;
    // Reserve 32 B LswbHeader_t + 9 * 8 B LswbSectionDirEntry_t = 104 B
    std::uint8_t hdr_buf[32]{};
    lswb_header_pack(&hdr, hdr_buf);
    w.write_bytes(hdr_buf, sizeof(hdr_buf));
    constexpr std::size_t dir_offset = 32u;
    for (int i = 0; i < 9; ++i) {
        w.write_u32(0u);
        w.write_u32(0u);
    }

    std::array<LswbSectionDirEntry_t, 9> dir{};
    auto begin_section = [&](int idx, std::uint32_t count) {
        dir[static_cast<std::size_t>(idx)].offset = static_cast<std::uint32_t>(w.size());
        dir[static_cast<std::size_t>(idx)].count = count;
    };

    // Section 0: airports
    begin_section(0, static_cast<std::uint32_t>(world.airports.size()));
    for (const auto& [_icao, ap] : world.airports) {
        w.write_fixed_ascii(ap.icao, 4u);
        w.write_str16(ap.name);
        w.write_f64(ap.ref_lat_deg);
        w.write_f64(ap.ref_lon_deg);
        w.write_f32(static_cast<float>(ap.elevation_ft));
        w.write_f32(static_cast<float>(ap.mag_variation_deg));
        w.write_f32(static_cast<float>(ap.pattern_altitude_agl_ft));
        w.write_u8(ap.frequencies.towered ? 1u : 0u);
        w.write_str8(to_string(ap.frequencies.airspace_class));
        write_opt_f32(w, ap.frequencies.atis_mhz);
        write_opt_f32(w, ap.frequencies.ground_mhz);
        write_opt_f32(w, ap.frequencies.tower_mhz);
        write_opt_f32(w, ap.frequencies.ctaf_mhz);
        write_opt_f32(w, ap.frequencies.approach_mhz);

        w.write_u16(static_cast<std::uint16_t>(ap.runways.size()));
        for (const auto& [_rid, rwy] : ap.runways) {
            w.write_str8(rwy.id);
            w.write_f32(static_cast<float>(rwy.length_ft));
            w.write_f32(static_cast<float>(rwy.width_ft));
            w.write_str8(to_string(rwy.surface));
            for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
                w.write_str8(thr->id);
                w.write_f64(thr->lat_deg);
                w.write_f64(thr->lon_deg);
                w.write_f32(static_cast<float>(thr->elevation_ft));
                w.write_f32(static_cast<float>(thr->heading_true_deg));
                w.write_f32(static_cast<float>(thr->heading_mag_deg));
                w.write_f32(static_cast<float>(thr->displaced_m));
                w.write_u8((thr->traffic_pattern == LateralDirection::RIGHT) ? 1u : 0u);
                if (thr->papi.has_value()) {
                    w.write_u8(1u);
                    w.write_f64(thr->papi->lat_deg);
                    w.write_f64(thr->papi->lon_deg);
                    w.write_f32(static_cast<float>(thr->papi->glidepath_deg));
                    w.write_u8((thr->papi->side == LateralDirection::RIGHT) ? 1u : 0u);
                    w.write_f32(static_cast<float>(thr->papi->along_m));
                } else {
                    w.write_u8(0u);
                }
                if (thr->ils.has_value()) {
                    w.write_u8(1u);
                    w.write_str8(thr->ils->ident);
                    w.write_f32(static_cast<float>(thr->ils->freq_mhz));
                    w.write_f32(static_cast<float>(thr->ils->course_true_deg));
                    w.write_f32(static_cast<float>(thr->ils->course_mag_deg));
                    w.write_f32(static_cast<float>(thr->ils->glideslope_deg));
                    w.write_f64(thr->ils->loc_lat_deg);
                    w.write_f64(thr->ils->loc_lon_deg);
                    w.write_f64(thr->ils->gs_lat_deg);
                    w.write_f64(thr->ils->gs_lon_deg);
                    w.write_f32(static_cast<float>(thr->ils->gs_elev_ft));
                    w.write_f32(static_cast<float>(thr->ils->range_nm));
                } else {
                    w.write_u8(0u);
                }
            }
        }

        w.write_u16(static_cast<std::uint16_t>(ap.nodes.size()));
        for (const auto& [_nid, n] : ap.nodes) {
            w.write_str8(n.id);
            w.write_u8(static_cast<std::uint8_t>(n.node_type));
            w.write_f64(n.lat_deg);
            w.write_f64(n.lon_deg);
            write_opt_f32(w, n.heading_deg);
            w.write_str8(n.name);
            w.write_str8(n.runway_id.value_or(""));
        }

        w.write_u16(static_cast<std::uint16_t>(ap.edges.size()));
        for (const auto& e : ap.edges) {
            w.write_str8(e.u);
            w.write_str8(e.v);
            w.write_str8(e.name);
            w.write_f32(static_cast<float>(e.width_m));
            w.write_f32(static_cast<float>(e.max_speed_kt));
            w.write_u8(static_cast<std::uint8_t>((e.bidirectional ? 1u : 0u) | (e.is_runway ? 2u : 0u)));
        }
    }

    // Section 1: emergency_fields
    const auto& fields = world.terrain.emergency_fields();
    begin_section(1, static_cast<std::uint32_t>(fields.size()));
    for (const auto& ef : fields) {
        w.write_str8(ef.id);
        w.write_str16(ef.name);
        w.write_f64(ef.lat_deg);
        w.write_f64(ef.lon_deg);
        w.write_f32(static_cast<float>(ef.elevation_ft));
        w.write_f32(static_cast<float>(ef.heading_true_deg));
        w.write_f32(static_cast<float>(ef.length_ft));
        w.write_f32(static_cast<float>(ef.width_ft));
        w.write_str8(to_string(ef.surface));
    }

    // Section 2: terrain_patches
    const std::string dep_id = flight_plan.departure_icao.empty() ? origin_icao : flight_plan.departure_icao;
    const std::string dst_id = flight_plan.destination_icao.empty() ? dep_id : flight_plan.destination_icao;
    const auto patches = build_dual_lod_terrain_patches(world, RouteEndpoints{dep_id, dst_id});
    begin_section(2, static_cast<std::uint32_t>(patches.size()));
    for (const auto& p : patches) {
        w.write_str8(p.id);
        w.write_u8(static_cast<std::uint8_t>(p.lod));
        w.write_f64(p.bounds.lat_min_deg);
        w.write_f64(p.bounds.lat_max_deg);
        w.write_f64(p.bounds.lon_min_deg);
        w.write_f64(p.bounds.lon_max_deg);
        w.write_u16(p.dims.n_lat);
        w.write_u16(p.dims.n_lon);
        for (std::int16_t z : p.elev_ft) {
            w.write_i16(z);
        }
        w.write_u32(static_cast<std::uint32_t>(p.water_mask_bits.size()));
        w.write_bytes(p.water_mask_bits.data(), p.water_mask_bits.size());
    }

    // Section 3: obstacles
    const auto& obs_list = world.obstacles.obstacles();
    begin_section(3, static_cast<std::uint32_t>(obs_list.size()));
    for (const auto& obs : obs_list) {
        w.write_str8(obs.id);
        w.write_str8(to_string(obs.kind));
        w.write_str16(obs.name);
        w.write_f64(obs.lat_deg);
        w.write_f64(obs.lon_deg);
        w.write_f32(static_cast<float>(obs.base_elev_ft));
        w.write_f32(static_cast<float>(obs.height_agl_ft));
        w.write_f32(static_cast<float>(obs.width_m));
        w.write_f32(static_cast<float>(obs.depth_m));
        w.write_f32(static_cast<float>(obs.heading_true_deg));
        w.write_u8(obs.lit_beacon ? 1u : 0u);
        w.write_str8(obs.airport_icao.value_or(""));
    }

    // Section 4: airspace
    const auto& shelves = world.airspace.shelves();
    begin_section(4, static_cast<std::uint32_t>(shelves.size()));
    for (const auto& s : shelves) {
        w.write_str8(s.id);
        w.write_str16(s.name);
        w.write_u8(static_cast<std::uint8_t>(s.airspace_class));
        w.write_str8(s.primary_icao.value_or(""));
        w.write_f32(static_cast<float>(s.floor_msl_ft));
        w.write_f32(static_cast<float>(s.ceiling_msl_ft));
        w.write_u8(s.floor_is_surface ? 1u : 0u);
        w.write_f64(s.center_lat_deg);
        w.write_f64(s.center_lon_deg);
        w.write_f32(static_cast<float>(s.inner_radius_nm));
        w.write_f32(static_cast<float>(s.outer_radius_nm));
        write_opt_f32(w, s.azimuth_start_deg);
        write_opt_f32(w, s.azimuth_end_deg);
        w.write_u16(static_cast<std::uint16_t>(s.polygon_latlon.size()));
        for (const auto& pt : s.polygon_latlon) {
            w.write_f64(pt.lat_deg);
            w.write_f64(pt.lon_deg);
        }
    }

    // Section 5: tracon_sectors
    const auto& sectors = world.tracon.sectors();
    begin_section(5, static_cast<std::uint32_t>(sectors.size()));
    for (const auto& sec : sectors) {
        w.write_str8(sec.id);
        w.write_str16(sec.name);
        w.write_str8(sec.facility_callsign);
        w.write_u8((sec.facility_type == RadioFacility::CENTER) ? 1u : 0u);
        w.write_f32(static_cast<float>(sec.freq_mhz));
        w.write_u8(static_cast<std::uint8_t>(sec.alt_freqs_mhz.size()));
        for (double af : sec.alt_freqs_mhz) {
            w.write_f32(static_cast<float>(af));
        }
        w.write_u8(static_cast<std::uint8_t>(sec.airports.size()));
        for (const auto& icao : sec.airports) {
            w.write_str8(icao);
        }
        w.write_u16(static_cast<std::uint16_t>(sec.polygon_latlon.size()));
        for (const auto& pt : sec.polygon_latlon) {
            w.write_f64(pt.lat_deg);
            w.write_f64(pt.lon_deg);
        }
        w.write_f32(static_cast<float>(sec.base_mva_ft));
        w.write_u8(sec.is_mountainous ? 1u : 0u);
        w.write_f64(sec.centroid_lat_deg);
        w.write_f64(sec.centroid_lon_deg);
    }

    // Section 6: procedure (0 or 1)
    begin_section(6, (procedure != nullptr) ? 1u : 0u);
    if (procedure != nullptr) {
        write_procedure(w, *procedure);
    }

    // Section 7: flight_plan
    begin_section(7, 1u);
    w.write_fixed_ascii(flight_plan.departure_icao, 4u);
    w.write_fixed_ascii(flight_plan.destination_icao, 4u);
    w.write_str8(flight_plan.departure_runway_id);
    w.write_str8(flight_plan.destination_runway_id);
    w.write_f32(static_cast<float>(flight_plan.cruise_alt_msl_ft));
    w.write_u16(static_cast<std::uint16_t>(flight_plan.waypoints.size()));
    for (const auto& wp : flight_plan.waypoints) {
        w.write_str8(wp.name);
        w.write_f64(wp.lat_deg);
        w.write_f64(wp.lon_deg);
        w.write_f32(static_cast<float>(wp.alt_msl_ft));
    }

    // Section 8: scenario_catalog
    begin_section(8, static_cast<std::uint32_t>(scenarios.size()));
    for (const auto& sc : scenarios) {
        w.write_u16(sc.index);
        w.write_str16(sc.id);
        w.write_str16(sc.title);
        w.write_str8(sc.category);
        w.write_fixed_ascii(sc.departure_icao, 4u);
        w.write_fixed_ascii(sc.destination_icao, 4u);
        w.write_str16(sc.description);
    }

    // Patch section directory
    for (std::size_t i = 0; i < 9u; ++i) {
        w.patch_u32(dir_offset + i * 8u, dir[i].offset);
        w.patch_u32(dir_offset + i * 8u + 4u, dir[i].count);
    }

    return w.take();
}

// ---------------------------------------------------------------------------
// LSRB v5 & LSMN Packing Helpers
// ---------------------------------------------------------------------------

std::vector<std::uint8_t> pack_lsrb_archive(const LsrbArchiveInput& input) {
    BinaryWriter meta_w;
    meta_w.write_str16(input.meta.id);
    meta_w.write_str16(input.meta.title);
    meta_w.write_str16(input.meta.subtitle);
    meta_w.write_str16(input.meta.description);
    meta_w.write_str16(input.meta.category);
    meta_w.write_str16(input.meta.departure_icao);
    meta_w.write_str16(input.meta.destination_icao);
    meta_w.write_str16(input.meta.departure_runway);
    meta_w.write_str16(input.meta.destination_runway);
    meta_w.write_str16(to_string(input.meta.outcome));
    const auto meta_bytes = meta_w.take();

    LsrbHeader_t hdr{};
    lsrb_header_init(&hdr);
    hdr.flags = input.flags;
    hdr.duration_s = input.duration_s;
    hdr.sample_hz = input.sample_hz;
    hdr.frame_count = input.frame_count;
    hdr.seed = input.seed;
    hdr.checkride_score = input.checkride_score;
    hdr.checkride_passed = input.checkride_passed ? 1u : 0u;
    hdr.meta_bytes = static_cast<std::uint16_t>(meta_bytes.size());
    hdr.highlights_count = static_cast<std::uint16_t>(input.highlights.size());
    hdr.world_bytes = static_cast<std::uint32_t>(input.lswb_bytes.size());
    hdr.frames_bytes = static_cast<std::uint32_t>(input.lsfb_frames_bytes.size());

    BinaryWriter out;
    std::uint8_t hbuf[48]{};
    lsrb_header_pack(&hdr, hbuf);
    out.write_bytes(hbuf, sizeof(hbuf));
    out.write_bytes(meta_bytes.data(), meta_bytes.size());

    for (const auto& hl : input.highlights) {
        LsrbHighlightHeader_t hh{};
        hh.sim_time_s = hl.sim_time_s;
        hh.kind = static_cast<std::uint8_t>(hl.kind);
        const std::size_t llen = std::min<std::size_t>(hl.label.size(), 65535u);
        hh.label_len = static_cast<std::uint16_t>(llen);
        out.write_f64(hh.sim_time_s);
        out.write_u8(hh.kind);
        out.write_u8(0u);
        out.write_u16(hh.label_len);
        out.write_u32(0u);
        out.write_bytes(hl.label.data(), llen);
    }

    out.write_bytes(input.lswb_bytes.data(), input.lswb_bytes.size());
    out.write_bytes(input.lsfb_frames_bytes.data(), input.lsfb_frames_bytes.size());
    return out.take();
}

std::vector<std::uint8_t> pack_lsmn_manifest(
    const std::vector<LsmnEntry>& entries,
    std::uint64_t generated_epoch_s) {
    LsmnHeader_t hdr{};
    lsmn_header_init(&hdr);
    hdr.count = static_cast<std::uint16_t>(entries.size());
    hdr.generated_epoch_s = generated_epoch_s;

    BinaryWriter out;
    std::uint8_t hbuf[16]{};
    lsmn_header_pack(&hdr, hbuf);
    out.write_bytes(hbuf, sizeof(hbuf));

    for (const auto& e : entries) {
        out.write_str16(e.id);
        out.write_str16(e.title);
        out.write_str16(e.subtitle);
        out.write_str16(e.description);
        out.write_str16(e.category);
        out.write_str16(e.file);
        out.write_u32(e.size_bytes);
        out.write_f32(e.duration_s);
        out.write_u32(e.frame_count);
        out.write_str16(e.departure_icao);
        out.write_str16(e.destination_icao);
        out.write_str16(to_string(e.outcome));
        out.write_u8(e.checkride_passed);
        out.write_f32(e.checkride_score);
    }
    return out.take();
}

}  // namespace leftseat::chart
