#!/usr/bin/env python3
"""Open FAA / X-Plane `apt.dat` & `earth_nav.dat` airport graph importer & NorCal builder.

Capabilities:
1. Parse standard X-Plane `apt.dat` (row codes 1, 15, 21, 50-56, 100, 1050-1056, 1201, 1202, 1300)
   and optional `earth_nav.dat` (row codes 4 LOC, 6 GS) into LeftSeat's `Airport` graph schema.
2. Automatically synthesize smooth, Stanley-controller-friendly GA taxiway graphs when an
   imported airport does not include a 1201/1202 routing network.
3. Validate taxiway graph connectivity, runway/hold-short/run-up topology, and ILS geometry.
4. Build and export the curated 7-airport Northern California dataset (`KPAO`, `KSQL`, `KHAF`,
   `KSJC`, `KLVK`, `KMRY`, `KTVL`) plus the NorCal SRTM terrain heightmap & emergency fields.
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

# Allow running as a standalone script without editable install
REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from leftseat.core.airport import (
    Airport,
    AirportNode,
    NodeType,
    PapiLights,
    Runway,
    RunwayThreshold,
    TaxiwayEdge,
    build_kpao_airport,
)
from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_to_unit_en,
    latlon_to_enu_m,
    wrap_360,
)
from leftseat.core.nav import AirportFrequencies, IlsApproach, compute_ils_reading
from leftseat.core.terrain import build_norcal_terrain_grid

_SURFACE_MAP: dict[int, str] = {
    1: "ASPHALT",
    2: "CONCRETE",
    3: "TURF",
    4: "DIRT",
    5: "GRAVEL",
}


def _make_ils_for_threshold(
    ident: str,
    freq_mhz: float,
    thr: RunwayThreshold,
    opp: RunwayThreshold,
    rwy_len_m: float,
    glideslope_deg: float = 3.0,
    gs_along_m: float = 280.0,
) -> IlsApproach:
    """Construct physically placed LOC (beyond far end) & GS (touchdown zone) antennas."""
    ue, un = heading_to_unit_en(thr.heading_true_deg)
    re, rn = un, -ue
    # Localizer sits ~250 m past departure end of runway along extended centerline
    loc_lat, loc_lon = enu_to_latlon(
        (rwy_len_m + 250.0) * ue,
        (rwy_len_m + 250.0) * un,
        thr.lat_deg,
        thr.lon_deg,
    )
    # Glideslope transmitter sits abeam touchdown zone (~280 m past threshold, 90 m lateral)
    gs_lat, gs_lon = enu_to_latlon(
        gs_along_m * ue - 90.0 * re,
        gs_along_m * un - 90.0 * rn,
        thr.lat_deg,
        thr.lon_deg,
    )
    return IlsApproach(
        ident=ident,
        freq_mhz=freq_mhz,
        course_true_deg=thr.heading_true_deg,
        course_mag_deg=thr.heading_mag_deg,
        glideslope_deg=glideslope_deg,
        loc_lat_deg=loc_lat,
        loc_lon_deg=loc_lon,
        gs_lat_deg=gs_lat,
        gs_lon_deg=gs_lon,
        gs_elev_ft=thr.elevation_ft,
        range_nm=18.0,
    )


def _synthesize_parallel_taxi_graph(
    ref_lat: float,
    ref_lon: float,
    primary_rwy: Runway,
    ramp_side: float = -1.0,  # -1 = left of end_a heading (like KPAO SW ramp), +1 = right
    ramp_offset_m: float | None = None,
) -> tuple[dict[str, AirportNode], list[TaxiwayEdge]]:
    """Build a validated, Stanley-ready parallel-taxiway GA ground graph around `primary_rwy`.

    Uses smooth corner fillets (~17-25 m radius) matching KPAO's verified < 1.5 m RMS taxi geometry.
    """
    thr_a = primary_rwy.end_a
    thr_b = primary_rwy.end_b
    rwy_len_m = primary_rwy.length_m
    rwy_half_w = primary_rwy.width_m * 0.5
    hdg_a = thr_a.heading_true_deg
    hdg_b = thr_b.heading_true_deg

    ue, un = heading_to_unit_en(hdg_a)
    re, rn = un, -ue  # +cross is right of end_a
    s = -1.0 if ramp_side < 0 else 1.0

    # Taxiway Alpha offset scales gently with runway width so hold-short clears wide Class C runways
    twy_cross = s * (ramp_offset_m if ramp_offset_m is not None else max(95.0, rwy_half_w + 85.0))
    delta_cross = s * (abs(twy_cross) + 40.0)
    delta_ramp_fillet_cross = s * (abs(delta_cross) + 8.0)
    delta_ad_mid_cross = s * (abs(twy_cross) + 20.0)
    hold_cross = s * max(28.0, rwy_half_w + 20.0)
    runup_cross = s * (abs(hold_cross) + 24.0)
    conn_cross = s * (abs(twy_cross) - 25.0)
    ramp_cross = s * (abs(twy_cross) + 60.0)
    ramp_conn_cross = s * (abs(twy_cross) + 25.0)
    fillet_twy_cross = s * (abs(twy_cross) - 8.0)
    ramp_fillet_cross = s * (abs(twy_cross) + 8.0)

    # Along-runway geometry scaled cleanly to runway length (2,400 ft .. 11,000 ft)
    lineup_a = 36.0
    exit_mid = min(max(430.0, 0.56 * rwy_len_m), 950.0, rwy_len_m - 260.0)
    lineup_b = rwy_len_m - 75.0
    exit_end = rwy_len_m - 60.0
    ramp_along = max(180.0, min(exit_mid - 85.0, 0.44 * rwy_len_m))
    mid_south_along = 0.5 * (25.0 + (ramp_along - 25.0))
    park2_along = ramp_along - 40.0
    d_p2_s_along = park2_along - 25.0
    d_2_s_along = max(60.0, mid_south_along - 45.0)

    # Directions perpendicular to runway: toward runway vs toward ramp
    hdg_toward_rwy = wrap_360(hdg_a + (90.0 if s < 0 else -90.0))
    hdg_toward_ramp = wrap_360(hdg_toward_rwy + 180.0)

    thr_a_e, thr_a_n = 0.0, 0.0
    # Offset from ref_lat, ref_lon to threshold A
    d_lat = thr_a.lat_deg - ref_lat
    d_lon = thr_a.lon_deg - ref_lon
    # Convert threshold-local (along_m, cross_m) directly via enu_to_latlon centered on thr_a
    def mk(
        nid: str,
        ntype: NodeType,
        along_m: float,
        cross_m: float,
        heading_deg: float | None = None,
        name: str = "",
        runway_id: str | None = None,
    ) -> AirportNode:
        e = along_m * ue + cross_m * re
        n = along_m * un + cross_m * rn
        lat, lon = enu_to_latlon(e, n, thr_a.lat_deg, thr_a.lon_deg)
        return AirportNode(
            id=nid,
            node_type=ntype,
            lat_deg=lat,
            lon_deg=lon,
            heading_deg=heading_deg,
            name=name,
            runway_id=runway_id,
        )

    _ = (thr_a_e, thr_a_n, d_lat, d_lon)
    id_a = thr_a.id
    id_b = thr_b.id

    f1_cross = s * max(12.0, rwy_half_w * 0.6)
    f2_cross = s * 3.0
    exit_f1_cross = s * max(6.0, rwy_half_w * 0.35)
    exit_f2_cross = s * max(18.0, abs(hold_cross) - 12.0)

    node_list = [
        # GA Ramp & Parking Spot 1
        mk("PARK_1", NodeType.PARKING, ramp_along, ramp_cross, heading_deg=hdg_toward_rwy, name="GA Ramp Spot 1"),
        mk("RAMP_1", NodeType.TAXIWAY, ramp_along, ramp_conn_cross, name="Ramp Connector"),
        mk("RAMP_F_S", NodeType.TAXIWAY, ramp_along - 8.0, ramp_fillet_cross, name="Ramp South Fillet"),
        mk("RAMP_F_N", NodeType.TAXIWAY, ramp_along + 8.0, ramp_fillet_cross, name="Ramp North Fillet"),

        # Parallel Taxiway Alpha spine
        mk("A_RAMP_S", NodeType.TAXIWAY, ramp_along - 25.0, twy_cross, name="Taxiway A South of Ramp"),
        mk("A_RAMP_N", NodeType.TAXIWAY, ramp_along + 25.0, twy_cross, name="Taxiway A North of Ramp"),
        mk("A_2", NodeType.TAXIWAY, mid_south_along, twy_cross, name="Taxiway A Mid-South"),
        mk("A_1_N", NodeType.TAXIWAY, 25.0, twy_cross, name="Taxiway A Approach Turn"),
        mk("A_1_F", NodeType.TAXIWAY, 8.0, fillet_twy_cross, name="Taxiway A1 Fillet"),
        mk("A_1_C", NodeType.TAXIWAY, 0.0, conn_cross, name="Connector A1"),

        # Run-Up Pad & Hold Short for Runway End A
        mk(f"RUNUP_{id_a}", NodeType.RUNUP_PAD, 0.0, runup_cross, heading_deg=hdg_toward_rwy, name=f"Runway {id_a} Run-Up Pad", runway_id=id_a),
        mk(f"HOLD_{id_a}", NodeType.HOLD_SHORT, 0.0, hold_cross, heading_deg=hdg_toward_rwy, name=f"Hold Short RWY {id_a}", runway_id=id_a),

        # Runway End A Lineup Fillets & Runway Centerline Nodes
        mk(f"RWY_{id_a}_F1", NodeType.RUNWAY_ENTRY, 5.0, f1_cross, name=f"RWY {id_a} Entry Fillet 1", runway_id=id_a),
        mk(f"RWY_{id_a}_F2", NodeType.RUNWAY_ENTRY, 17.0, f2_cross, name=f"RWY {id_a} Entry Fillet 2", runway_id=id_a),
        mk(f"RWY_{id_a}_LINEUP", NodeType.RUNWAY_THRESHOLD, lineup_a, 0.0, heading_deg=hdg_a, name=f"RWY {id_a} Lineup", runway_id=id_a),
        mk("RWY_EXIT_MID", NodeType.RUNWAY_EXIT, exit_mid, 0.0, heading_deg=hdg_a, name=f"RWY {id_a} Mid Exit", runway_id=id_a),
        mk("RWY_EXIT_MID_B", NodeType.RUNWAY_EXIT, exit_mid + 60.0, 0.0, heading_deg=hdg_b, name=f"RWY {id_b} Mid Exit", runway_id=id_b),
        mk(f"RWY_{id_b}_LINEUP", NodeType.RUNWAY_THRESHOLD, lineup_b, 0.0, heading_deg=hdg_b, name=f"RWY {id_b} Lineup", runway_id=id_b),
        mk("RWY_EXIT_END", NodeType.RUNWAY_EXIT, exit_end, 0.0, heading_deg=hdg_a, name=f"RWY {id_a} End Exit", runway_id=id_a),

        # Mid-Field Runway Exit Connector (Taxiway B) back to Taxiway Alpha (smooth fillets for both ends)
        mk("EXIT_MID_F1", NodeType.TAXIWAY, exit_mid + 17.0, exit_f1_cross, name="Taxiway B Fillet 1"),
        mk("EXIT_MID_F2", NodeType.TAXIWAY, exit_mid + 27.0, exit_f2_cross, name="Taxiway B Fillet 2"),
        mk("EXIT_MID_B_F1", NodeType.TAXIWAY, exit_mid + 43.0, exit_f1_cross, name="Taxiway B Reciprocal Fillet 1"),
        mk("EXIT_MID_B_F2", NodeType.TAXIWAY, exit_mid + 33.0, exit_f2_cross, name="Taxiway B Reciprocal Fillet 2"),
        mk("HOLD_EXIT_MID", NodeType.HOLD_SHORT, exit_mid + 30.0, hold_cross, heading_deg=hdg_toward_ramp, name="Hold Short B", runway_id=id_a),
        mk("EXIT_MID_C", NodeType.TAXIWAY, exit_mid + 30.0, conn_cross, name="Taxiway B Connector"),
        mk("EXIT_MID_A_F", NodeType.TAXIWAY, exit_mid + 22.0, fillet_twy_cross, name="Taxiway B/A Fillet"),
        mk("A_MID_N", NodeType.TAXIWAY, exit_mid + 5.0, twy_cross, name="Taxiway A at B"),

        # End-of-Runway Exit / RWY End B Entry Connector (Taxiway C)
        mk("EXIT_END_F1", NodeType.TAXIWAY, exit_end + 17.0, exit_f1_cross, name="Taxiway C Fillet 1"),
        mk("EXIT_END_F2", NodeType.TAXIWAY, exit_end + 27.0, exit_f2_cross, name="Taxiway C Fillet 2"),
        mk(f"HOLD_{id_b}", NodeType.HOLD_SHORT, exit_end + 30.0, hold_cross, heading_deg=hdg_toward_rwy, name=f"Hold Short C / RWY {id_b}", runway_id=id_b),
        mk(f"RUNUP_{id_b}", NodeType.RUNUP_PAD, exit_end + 30.0, runup_cross, heading_deg=hdg_toward_rwy, name=f"Runway {id_b} Run-Up Pad", runway_id=id_b),
        mk("EXIT_END_C", NodeType.TAXIWAY, exit_end + 30.0, conn_cross, name="Taxiway C Connector"),
        mk("EXIT_END_A_F", NodeType.TAXIWAY, exit_end + 22.0, fillet_twy_cross, name="Taxiway C/A Fillet"),
        mk("A_END", NodeType.TAXIWAY, exit_end + 5.0, twy_cross, name="Taxiway A at C"),

        # Phase 11: Secondary GA Ramp Spot 2 & Parallel Outer Taxilane Delta (40 m outboard of Alpha)
        mk("PARK_2", NodeType.PARKING, park2_along, ramp_cross, heading_deg=hdg_toward_rwy, name="GA Ramp Spot 2"),
        mk("D_RAMP_FS", NodeType.TAXIWAY, ramp_along - 8.0, delta_ramp_fillet_cross, name="Ramp to Delta South Fillet"),
        mk("D_RAMP_FN", NodeType.TAXIWAY, ramp_along + 8.0, delta_ramp_fillet_cross, name="Ramp to Delta North Fillet"),
        mk("D_P2_FS", NodeType.TAXIWAY, park2_along - 8.0, delta_ramp_fillet_cross, name="Park 2 to Delta South Fillet"),
        mk("D_P2_FN", NodeType.TAXIWAY, park2_along + 8.0, delta_ramp_fillet_cross, name="Park 2 to Delta North Fillet"),
        mk("D_END", NodeType.TAXIWAY, exit_end + 5.0, delta_cross, name="Taxiway D at C"),
        mk("D_MID_N", NodeType.TAXIWAY, exit_mid + 5.0, delta_cross, name="Taxiway D at B"),
        mk("D_RAMP_N", NodeType.TAXIWAY, ramp_along + 25.0, delta_cross, name="Taxiway D North of Ramp"),
        mk("D_RAMP_S", NodeType.TAXIWAY, ramp_along - 25.0, delta_cross, name="Taxiway D South of Ramp"),
        mk("D_P2_S", NodeType.TAXIWAY, d_p2_s_along, delta_cross, name="Taxiway D South of Park 2"),
        mk("D_2", NodeType.TAXIWAY, mid_south_along, delta_cross, name="Taxiway D Mid-South"),
        mk("D_2_S", NodeType.TAXIWAY, d_2_s_along, delta_cross, name="Taxiway D Mid-South Crossover"),
        mk("D_1_N", NodeType.TAXIWAY, 25.0, delta_cross, name="Taxiway D Approach Turn"),
        mk("D_1_S", NodeType.TAXIWAY, -5.0, delta_cross, name="Taxiway D End A Loop Start"),
        mk("D_1_F1", NodeType.TAXIWAY, -20.0, s * (abs(delta_cross) - 8.0), name="Taxiway D1 Fillet 1"),
        mk("D_1_F2", NodeType.TAXIWAY, -26.0, s * (abs(delta_cross) - 23.0), name="Taxiway D1 Fillet 2"),
        mk("D_1_F3", NodeType.TAXIWAY, -22.0, s * abs(twy_cross), name="Taxiway D1 Fillet 3"),
        mk("D_1_F4", NodeType.TAXIWAY, -10.0, s * (abs(conn_cross) + 12.0), name="Taxiway D1 Fillet 4"),
        mk("AD_RAMP_F", NodeType.TAXIWAY, 0.5 * ((ramp_along - 25.0) + d_p2_s_along), delta_ad_mid_cross, name="Alpha-Delta Ramp Crossover"),
        mk("AD_MID_F", NodeType.TAXIWAY, 0.5 * (mid_south_along + d_2_s_along), delta_ad_mid_cross, name="Alpha-Delta Mid Crossover"),
        mk("B_D_1", NodeType.TAXIWAY, exit_mid + 37.0, s * (abs(twy_cross) - 5.0), name="Taxiway B to D Connector 1"),
        mk("B_D_2", NodeType.TAXIWAY, exit_mid + 41.0, s * (abs(twy_cross) + 15.0), name="Taxiway B to D Connector 2"),
        mk("B_D_F", NodeType.TAXIWAY, exit_mid + 31.0, s * (abs(delta_cross) - 8.0), name="Taxiway B to D Fillet"),
        mk("C_D_1", NodeType.TAXIWAY, exit_end + 37.0, s * (abs(twy_cross) - 5.0), name="Taxiway C to D Connector 1"),
        mk("C_D_2", NodeType.TAXIWAY, exit_end + 41.0, s * (abs(twy_cross) + 15.0), name="Taxiway C to D Connector 2"),
        mk("C_D_F", NodeType.TAXIWAY, exit_end + 31.0, s * (abs(delta_cross) - 8.0), name="Taxiway C to D Fillet"),
    ]

    nodes = {n.id: n for n in node_list}

    edges = [
        # Ramp <-> Taxiway Alpha
        TaxiwayEdge("PARK_1", "RAMP_1", name="Ramp", max_speed_kt=6.0),
        TaxiwayEdge("RAMP_1", "RAMP_F_S", name="Ramp", max_speed_kt=5.0),
        TaxiwayEdge("RAMP_F_S", "A_RAMP_S", name="A", max_speed_kt=5.0),
        TaxiwayEdge("RAMP_1", "RAMP_F_N", name="Ramp", max_speed_kt=5.0),
        TaxiwayEdge("RAMP_F_N", "A_RAMP_N", name="A", max_speed_kt=5.0),

        # Parallel Taxiway Alpha spine
        TaxiwayEdge("A_END", "A_MID_N", name="A", max_speed_kt=10.0),
        TaxiwayEdge("A_MID_N", "A_RAMP_N", name="A", max_speed_kt=10.0),
        TaxiwayEdge("A_RAMP_N", "A_RAMP_S", name="A", max_speed_kt=10.0),
        TaxiwayEdge("A_RAMP_S", "A_2", name="A", max_speed_kt=10.0),
        TaxiwayEdge("A_2", "A_1_N", name="A", max_speed_kt=10.0),

        # Connector A1 -> Runup -> Hold Short -> RWY A Lineup
        TaxiwayEdge("A_1_N", "A_1_F", name="A1", max_speed_kt=5.0),
        TaxiwayEdge("A_1_F", "A_1_C", name="A1", max_speed_kt=5.0),
        TaxiwayEdge("A_1_C", f"RUNUP_{id_a}", name="A1", max_speed_kt=6.0),
        TaxiwayEdge(f"RUNUP_{id_a}", f"HOLD_{id_a}", name="A1", max_speed_kt=6.0),
        TaxiwayEdge(f"HOLD_{id_a}", f"RWY_{id_a}_F1", name="A1", max_speed_kt=6.0),
        TaxiwayEdge(f"RWY_{id_a}_F1", f"RWY_{id_a}_F2", name="A1", max_speed_kt=6.0),
        TaxiwayEdge(f"RWY_{id_a}_F2", f"RWY_{id_a}_LINEUP", name=f"RWY{id_a}", max_speed_kt=6.0),

        # Runway spine
        TaxiwayEdge(f"RWY_{id_a}_LINEUP", "RWY_EXIT_MID", name=f"RWY{id_a}", width_m=primary_rwy.width_m, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge("RWY_EXIT_MID", "RWY_EXIT_MID_B", name=f"RWY{id_a}", width_m=primary_rwy.width_m, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge("RWY_EXIT_MID_B", f"RWY_{id_b}_LINEUP", name=f"RWY{id_a}", width_m=primary_rwy.width_m, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge(f"RWY_{id_b}_LINEUP", "RWY_EXIT_END", name=f"RWY{id_b}", width_m=primary_rwy.width_m, max_speed_kt=65.0, is_runway=True),

        # Mid Exit (Taxiway B) -> Alpha (both End A and End B directions)
        TaxiwayEdge("RWY_EXIT_MID", "EXIT_MID_F1", name="B", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_MID_F1", "EXIT_MID_F2", name="B", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_MID_F2", "HOLD_EXIT_MID", name="B", max_speed_kt=6.0),
        TaxiwayEdge("RWY_EXIT_MID_B", "EXIT_MID_B_F1", name="B", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_MID_B_F1", "EXIT_MID_B_F2", name="B", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_MID_B_F2", "HOLD_EXIT_MID", name="B", max_speed_kt=6.0),
        TaxiwayEdge("HOLD_EXIT_MID", "EXIT_MID_C", name="B", max_speed_kt=8.0),
        TaxiwayEdge("EXIT_MID_C", "EXIT_MID_A_F", name="B", max_speed_kt=5.0),
        TaxiwayEdge("EXIT_MID_A_F", "A_MID_N", name="A", max_speed_kt=5.0),

        # End Exit / RWY End B Entry (Taxiway C) -> Alpha
        TaxiwayEdge("RWY_EXIT_END", "EXIT_END_F1", name="C", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_END_F1", "EXIT_END_F2", name="C", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_END_F2", f"HOLD_{id_b}", name="C", max_speed_kt=6.0),
        TaxiwayEdge(f"HOLD_{id_b}", f"RUNUP_{id_b}", name="C", max_speed_kt=6.0),
        TaxiwayEdge(f"RUNUP_{id_b}", "EXIT_END_C", name="C", max_speed_kt=8.0),
        TaxiwayEdge("EXIT_END_C", "EXIT_END_A_F", name="C", max_speed_kt=5.0),
        TaxiwayEdge("EXIT_END_A_F", "A_END", name="A", max_speed_kt=5.0),

        # Phase 11: Parallel Outer Taxilane Delta (40 m outboard of Alpha) & PARK_2
        TaxiwayEdge("PARK_1", "D_RAMP_FS", name="Ramp", max_speed_kt=5.0),
        TaxiwayEdge("D_RAMP_FS", "D_RAMP_S", name="D", max_speed_kt=5.0),
        TaxiwayEdge("PARK_1", "D_RAMP_FN", name="Ramp", max_speed_kt=5.0),
        TaxiwayEdge("D_RAMP_FN", "D_RAMP_N", name="D", max_speed_kt=5.0),
        TaxiwayEdge("PARK_2", "D_P2_FS", name="Ramp", max_speed_kt=5.0),
        TaxiwayEdge("D_P2_FS", "D_P2_S", name="D", max_speed_kt=5.0),
        TaxiwayEdge("PARK_2", "D_P2_FN", name="Ramp", max_speed_kt=5.0),
        TaxiwayEdge("D_P2_FN", "D_RAMP_S", name="D", max_speed_kt=5.0),

        # Delta spine
        TaxiwayEdge("D_END", "D_MID_N", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_MID_N", "D_RAMP_N", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_RAMP_N", "D_RAMP_S", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_RAMP_S", "D_P2_S", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_P2_S", "D_2", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_2", "D_2_S", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_2_S", "D_1_N", name="D", max_speed_kt=10.0),
        TaxiwayEdge("D_1_N", "D_1_S", name="D", max_speed_kt=8.0),

        # Delta -> Connector A1 loop
        TaxiwayEdge("D_1_S", "D_1_F1", name="D", max_speed_kt=5.0),
        TaxiwayEdge("D_1_F1", "D_1_F2", name="D", max_speed_kt=5.0),
        TaxiwayEdge("D_1_F2", "D_1_F3", name="D", max_speed_kt=5.0),
        TaxiwayEdge("D_1_F3", "D_1_F4", name="A1", max_speed_kt=5.0),
        TaxiwayEdge("D_1_F4", "A_1_C", name="A1", max_speed_kt=5.0),

        # Alpha <-> Delta smooth crossovers (for mid-taxi dynamic blocker reroutes)
        TaxiwayEdge("A_RAMP_S", "AD_RAMP_F", name="D", max_speed_kt=5.0),
        TaxiwayEdge("AD_RAMP_F", "D_P2_S", name="D", max_speed_kt=5.0),
        TaxiwayEdge("A_2", "AD_MID_F", name="D", max_speed_kt=5.0),
        TaxiwayEdge("AD_MID_F", "D_2_S", name="D", max_speed_kt=5.0),

        # Connectors B & C <-> Delta
        TaxiwayEdge("EXIT_MID_C", "B_D_1", name="B", max_speed_kt=5.0),
        TaxiwayEdge("B_D_1", "B_D_2", name="B", max_speed_kt=5.0),
        TaxiwayEdge("B_D_2", "B_D_F", name="D", max_speed_kt=5.0),
        TaxiwayEdge("B_D_F", "D_MID_N", name="D", max_speed_kt=5.0),
        TaxiwayEdge("EXIT_END_C", "C_D_1", name="C", max_speed_kt=5.0),
        TaxiwayEdge("C_D_1", "C_D_2", name="C", max_speed_kt=5.0),
        TaxiwayEdge("C_D_2", "C_D_F", name="D", max_speed_kt=5.0),
        TaxiwayEdge("C_D_F", "D_END", name="D", max_speed_kt=5.0),
    ]
    return nodes, edges


def _attach_secondary_parallel_runway(
    nodes: dict[str, AirportNode],
    edges: list[TaxiwayEdge],
    primary_rwy: Runway,
    secondary_rwy: Runway,
    ramp_side: float,
) -> None:
    """Attach full Stanley-ready run-up, hold-short, lineup, and exit nodes for a parallel runway.

    Connects a parallel Taxiway P between `primary_rwy` and `secondary_rwy` to Taxiway Alpha
    via a smooth end-around perimeter taxiway past primary End A (`along = -95 m`) so A* routing
    with `allow_runway=False` never crosses the primary active runway.
    """
    p_thr = primary_rwy.end_a
    s_thr_a = secondary_rwy.end_a
    s_thr_b = secondary_rwy.end_b
    ue, un = heading_to_unit_en(p_thr.heading_true_deg)
    re, rn = un, -ue

    # Secondary runway offset in primary runway local frame
    e_off, n_off = latlon_to_enu_m(s_thr_a.lat_deg, s_thr_a.lon_deg, p_thr.lat_deg, p_thr.lon_deg)
    sec_along0 = e_off * ue + n_off * un
    sec_cross = e_off * re + n_off * rn
    sec_len = secondary_rwy.length_m
    sec_half_w = secondary_rwy.width_m * 0.5
    p_half_w = primary_rwy.width_m * 0.5

    # Side of secondary runway facing primary runway
    s_to_p = -1.0 if sec_cross > 0.0 else 1.0
    twy_p_cross = 0.5 * sec_cross  # Centered midway between primary and secondary runways
    hold_gap = max(28.0, sec_half_w + 18.0)
    if abs(sec_cross - twy_p_cross) < hold_gap + 35.0:
        # Ensure enough lateral room between Taxiway P and secondary runway
        twy_p_cross = sec_cross + s_to_p * (hold_gap + 42.0)

    # Primary Taxiway Alpha lateral position
    a_e, a_n = latlon_to_enu_m(nodes["A_1_N"].lat_deg, nodes["A_1_N"].lon_deg, p_thr.lat_deg, p_thr.lon_deg)
    twy_a_cross = a_e * re + a_n * rn
    s_ramp = -1.0 if ramp_side < 0 else 1.0

    hold_cross = sec_cross + s_to_p * hold_gap
    runup_cross = sec_cross + s_to_p * (hold_gap + 20.0)
    conn_cross = twy_p_cross - s_to_p * min(18.0, max(8.0, abs(runup_cross - twy_p_cross) * 0.4))
    fillet_twy_cross = twy_p_cross - s_to_p * 8.0
    f1_cross = sec_cross + s_to_p * max(12.0, sec_half_w * 0.6)
    f2_cross = sec_cross + s_to_p * 3.0
    exit_f1_cross = sec_cross + s_to_p * max(6.0, sec_half_w * 0.35)
    exit_f2_cross = sec_cross + s_to_p * max(18.0, hold_gap - 12.0)

    id_a = s_thr_a.id
    id_b = s_thr_b.id
    hdg_a = s_thr_a.heading_true_deg
    hdg_b = s_thr_b.heading_true_deg
    hdg_toward_rwy = wrap_360(hdg_a + (90.0 if s_to_p < 0 else -90.0))
    hdg_toward_p = wrap_360(hdg_toward_rwy + 180.0)

    exit_mid = min(max(430.0, 0.56 * sec_len), 950.0, sec_len - 260.0)
    lineup_a = 36.0
    lineup_b = sec_len - 75.0
    exit_end = sec_len - 60.0

    def mk_p(
        nid: str,
        ntype: NodeType,
        along_prim: float,
        cross_prim: float,
        heading_deg: float | None = None,
        name: str = "",
        runway_id: str | None = None,
    ) -> None:
        e = along_prim * ue + cross_prim * re
        n = along_prim * un + cross_prim * rn
        lat, lon = enu_to_latlon(e, n, p_thr.lat_deg, p_thr.lon_deg)
        nodes[nid] = AirportNode(
            id=nid,
            node_type=ntype,
            lat_deg=lat,
            lon_deg=lon,
            heading_deg=heading_deg,
            name=name,
            runway_id=runway_id,
        )

    pfx = f"P_{id_a}"
    # End-around perimeter taxiway past primary End A (along = -95 m, well clear of primary runway)
    perim_along = -95.0
    turn_dir = -s_ramp  # Direction from Taxiway A toward Taxiway P
    mk_p(f"{pfx}_EA_A1", NodeType.TAXIWAY, -70.0, twy_a_cross, name="End-Around Alpha South")
    mk_p(f"{pfx}_EA_AF", NodeType.TAXIWAY, -87.0, twy_a_cross + turn_dir * 8.0, name="End-Around Alpha Fillet")
    mk_p(f"{pfx}_EA_A2", NodeType.TAXIWAY, perim_along, twy_a_cross + turn_dir * 25.0, name="End-Around West")
    mk_p(f"{pfx}_EA_P2", NodeType.TAXIWAY, perim_along, twy_p_cross - turn_dir * 25.0, name="End-Around East")
    mk_p(f"{pfx}_EA_PF", NodeType.TAXIWAY, -87.0, twy_p_cross - turn_dir * 8.0, name="End-Around P Fillet")
    mk_p(f"{pfx}_EA_P1", NodeType.TAXIWAY, -70.0, twy_p_cross, name="Taxiway P South")

    # Parallel Taxiway P spine & End A entry (smooth fillets from BOTH south end-around and north spine)
    mk_p(f"{pfx}_1_S", NodeType.TAXIWAY, sec_along0 - 25.0, twy_p_cross, name="Taxiway P South of End A")
    mk_p(f"{pfx}_1_SF", NodeType.TAXIWAY, sec_along0 - 8.0, fillet_twy_cross, name="Taxiway P1 South Fillet")
    mk_p(f"{pfx}_1_N", NodeType.TAXIWAY, sec_along0 + 25.0, twy_p_cross, name="Taxiway P North of End A")
    mk_p(f"{pfx}_1_F", NodeType.TAXIWAY, sec_along0 + 8.0, fillet_twy_cross, name="Taxiway P1 North Fillet")
    mk_p(f"{pfx}_1_C", NodeType.TAXIWAY, sec_along0, conn_cross, name="Connector P1")
    mk_p(f"RUNUP_{id_a}", NodeType.RUNUP_PAD, sec_along0, runup_cross, heading_deg=hdg_toward_rwy, name=f"Runway {id_a} Run-Up Pad", runway_id=id_a)
    mk_p(f"HOLD_{id_a}", NodeType.HOLD_SHORT, sec_along0, hold_cross, heading_deg=hdg_toward_rwy, name=f"Hold Short RWY {id_a}", runway_id=id_a)
    mk_p(f"RWY_{id_a}_F1", NodeType.RUNWAY_ENTRY, sec_along0 + 5.0, f1_cross, name=f"RWY {id_a} Entry Fillet 1", runway_id=id_a)
    mk_p(f"RWY_{id_a}_F2", NodeType.RUNWAY_ENTRY, sec_along0 + 17.0, f2_cross, name=f"RWY {id_a} Entry Fillet 2", runway_id=id_a)
    mk_p(f"RWY_{id_a}_LINEUP", NodeType.RUNWAY_THRESHOLD, sec_along0 + lineup_a, sec_cross, heading_deg=hdg_a, name=f"RWY {id_a} Lineup", runway_id=id_a)

    # Secondary runway centerline exits & End B lineup
    mk_p(f"RWY_{id_a}_EXIT_MID", NodeType.RUNWAY_EXIT, sec_along0 + exit_mid, sec_cross, heading_deg=hdg_a, name=f"RWY {id_a} Mid Exit", runway_id=id_a)
    mk_p(f"RWY_{id_b}_EXIT_MID", NodeType.RUNWAY_EXIT, sec_along0 + exit_mid + 60.0, sec_cross, heading_deg=hdg_b, name=f"RWY {id_b} Mid Exit", runway_id=id_b)
    mk_p(f"RWY_{id_b}_LINEUP", NodeType.RUNWAY_THRESHOLD, sec_along0 + lineup_b, sec_cross, heading_deg=hdg_b, name=f"RWY {id_b} Lineup", runway_id=id_b)
    mk_p(f"RWY_{id_a}_EXIT_END", NodeType.RUNWAY_EXIT, sec_along0 + exit_end, sec_cross, heading_deg=hdg_a, name=f"RWY {id_a} End Exit", runway_id=id_a)

    # Mid exit connectors back to Taxiway P
    mk_p(f"{pfx}_EM_F1", NodeType.TAXIWAY, sec_along0 + exit_mid + 17.0, exit_f1_cross, name="P Mid Fillet 1")
    mk_p(f"{pfx}_EM_F2", NodeType.TAXIWAY, sec_along0 + exit_mid + 27.0, exit_f2_cross, name="P Mid Fillet 2")
    mk_p(f"{pfx}_EMB_F1", NodeType.TAXIWAY, sec_along0 + exit_mid + 43.0, exit_f1_cross, name="P Mid Recip Fillet 1")
    mk_p(f"{pfx}_EMB_F2", NodeType.TAXIWAY, sec_along0 + exit_mid + 33.0, exit_f2_cross, name="P Mid Recip Fillet 2")
    mk_p(f"HOLD_EXIT_MID_{id_a}", NodeType.HOLD_SHORT, sec_along0 + exit_mid + 30.0, hold_cross, heading_deg=hdg_toward_p, name=f"Hold Short Mid {id_a}", runway_id=id_a)
    mk_p(f"{pfx}_EM_C", NodeType.TAXIWAY, sec_along0 + exit_mid + 30.0, conn_cross, name="P Mid Connector")
    mk_p(f"{pfx}_EM_AF", NodeType.TAXIWAY, sec_along0 + exit_mid + 22.0, fillet_twy_cross, name="P Mid/P Fillet")
    mk_p(f"{pfx}_MID_N", NodeType.TAXIWAY, sec_along0 + exit_mid + 5.0, twy_p_cross, name="Taxiway P Mid")

    # End B connector back to Taxiway P
    mk_p(f"{pfx}_EE_F1", NodeType.TAXIWAY, sec_along0 + exit_end + 17.0, exit_f1_cross, name="P End Fillet 1")
    mk_p(f"{pfx}_EE_F2", NodeType.TAXIWAY, sec_along0 + exit_end + 27.0, exit_f2_cross, name="P End Fillet 2")
    mk_p(f"HOLD_{id_b}", NodeType.HOLD_SHORT, sec_along0 + exit_end + 30.0, hold_cross, heading_deg=hdg_toward_rwy, name=f"Hold Short RWY {id_b}", runway_id=id_b)
    mk_p(f"RUNUP_{id_b}", NodeType.RUNUP_PAD, sec_along0 + exit_end + 30.0, runup_cross, heading_deg=hdg_toward_rwy, name=f"Runway {id_b} Run-Up Pad", runway_id=id_b)
    mk_p(f"{pfx}_EE_C", NodeType.TAXIWAY, sec_along0 + exit_end + 30.0, conn_cross, name="P End Connector")
    mk_p(f"{pfx}_EE_AF", NodeType.TAXIWAY, sec_along0 + exit_end + 22.0, fillet_twy_cross, name="P End/P Fillet")
    mk_p(f"{pfx}_END", NodeType.TAXIWAY, sec_along0 + exit_end + 5.0, twy_p_cross, name="Taxiway P End")

    _ = p_half_w
    edges.extend([
        # End-around perimeter connection from Taxiway A (A_1_N) to Taxiway P
        TaxiwayEdge("A_1_N", f"{pfx}_EA_A1", name="A", max_speed_kt=10.0),
        TaxiwayEdge(f"{pfx}_EA_A1", f"{pfx}_EA_AF", name="P", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_EA_AF", f"{pfx}_EA_A2", name="P", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_EA_A2", f"{pfx}_EA_P2", name="P", max_speed_kt=10.0),
        TaxiwayEdge(f"{pfx}_EA_P2", f"{pfx}_EA_PF", name="P", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_EA_PF", f"{pfx}_EA_P1", name="P", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_EA_P1", f"{pfx}_1_S", name="P", max_speed_kt=10.0),

        # Parallel Taxiway P spine
        TaxiwayEdge(f"{pfx}_1_S", f"{pfx}_1_N", name="P", max_speed_kt=10.0),
        TaxiwayEdge(f"{pfx}_1_N", f"{pfx}_MID_N", name="P", max_speed_kt=10.0),
        TaxiwayEdge(f"{pfx}_MID_N", f"{pfx}_END", name="P", max_speed_kt=10.0),

        # End A connector (smooth fillets from south AND north)
        TaxiwayEdge(f"{pfx}_1_S", f"{pfx}_1_SF", name="P1", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_1_SF", f"{pfx}_1_C", name="P1", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_1_N", f"{pfx}_1_F", name="P1", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_1_F", f"{pfx}_1_C", name="P1", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_1_C", f"RUNUP_{id_a}", name="P1", max_speed_kt=6.0),
        TaxiwayEdge(f"RUNUP_{id_a}", f"HOLD_{id_a}", name="P1", max_speed_kt=6.0),
        TaxiwayEdge(f"HOLD_{id_a}", f"RWY_{id_a}_F1", name="P1", max_speed_kt=6.0),
        TaxiwayEdge(f"RWY_{id_a}_F1", f"RWY_{id_a}_F2", name="P1", max_speed_kt=6.0),
        TaxiwayEdge(f"RWY_{id_a}_F2", f"RWY_{id_a}_LINEUP", name=f"RWY{id_a}", max_speed_kt=6.0),

        # Secondary runway spine
        TaxiwayEdge(f"RWY_{id_a}_LINEUP", f"RWY_{id_a}_EXIT_MID", name=f"RWY{id_a}", width_m=secondary_rwy.width_m, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge(f"RWY_{id_a}_EXIT_MID", f"RWY_{id_b}_EXIT_MID", name=f"RWY{id_a}", width_m=secondary_rwy.width_m, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge(f"RWY_{id_b}_EXIT_MID", f"RWY_{id_b}_LINEUP", name=f"RWY{id_a}", width_m=secondary_rwy.width_m, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge(f"RWY_{id_b}_LINEUP", f"RWY_{id_a}_EXIT_END", name=f"RWY{id_b}", width_m=secondary_rwy.width_m, max_speed_kt=65.0, is_runway=True),

        # Mid exit (both directions) -> Taxiway P
        TaxiwayEdge(f"RWY_{id_a}_EXIT_MID", f"{pfx}_EM_F1", name="P2", max_speed_kt=6.0),
        TaxiwayEdge(f"{pfx}_EM_F1", f"{pfx}_EM_F2", name="P2", max_speed_kt=6.0),
        TaxiwayEdge(f"{pfx}_EM_F2", f"HOLD_EXIT_MID_{id_a}", name="P2", max_speed_kt=6.0),
        TaxiwayEdge(f"RWY_{id_b}_EXIT_MID", f"{pfx}_EMB_F1", name="P2", max_speed_kt=6.0),
        TaxiwayEdge(f"{pfx}_EMB_F1", f"{pfx}_EMB_F2", name="P2", max_speed_kt=6.0),
        TaxiwayEdge(f"{pfx}_EMB_F2", f"HOLD_EXIT_MID_{id_a}", name="P2", max_speed_kt=6.0),
        TaxiwayEdge(f"HOLD_EXIT_MID_{id_a}", f"{pfx}_EM_C", name="P2", max_speed_kt=8.0),
        TaxiwayEdge(f"{pfx}_EM_C", f"{pfx}_EM_AF", name="P2", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_EM_AF", f"{pfx}_MID_N", name="P", max_speed_kt=5.0),

        # End B exit/entry -> Taxiway P
        TaxiwayEdge(f"RWY_{id_a}_EXIT_END", f"{pfx}_EE_F1", name="P3", max_speed_kt=6.0),
        TaxiwayEdge(f"{pfx}_EE_F1", f"{pfx}_EE_F2", name="P3", max_speed_kt=6.0),
        TaxiwayEdge(f"{pfx}_EE_F2", f"HOLD_{id_b}", name="P3", max_speed_kt=6.0),
        TaxiwayEdge(f"HOLD_{id_b}", f"RUNUP_{id_b}", name="P3", max_speed_kt=6.0),
        TaxiwayEdge(f"RUNUP_{id_b}", f"{pfx}_EE_C", name="P3", max_speed_kt=8.0),
        TaxiwayEdge(f"{pfx}_EE_C", f"{pfx}_EE_AF", name="P3", max_speed_kt=5.0),
        TaxiwayEdge(f"{pfx}_EE_AF", f"{pfx}_END", name="P", max_speed_kt=5.0),
    ])


_RUNWAY_ID_RE = re.compile(r"^(?:0?[1-9]|[12]\d|3[0-6])[LRC]?$")


@dataclass(slots=True)
class _ParsedNavIls:
    icao: str
    runway_id: str
    ident: str
    freq_mhz: float
    course_true_deg: float
    loc_lat: float
    loc_lon: float
    gs_lat: float | None = None
    gs_lon: float | None = None
    gs_elev_ft: float | None = None
    glideslope_deg: float = 3.0
    range_nm: float = 18.0


def parse_earth_nav_dat(text: str, icao: str | None = None) -> dict[tuple[str, str], _ParsedNavIls]:
    """Parse X-Plane `earth_nav.dat` row codes 4 (LOC) and 6 (GS)."""
    target = icao.upper() if icao else None
    results: dict[tuple[str, str], _ParsedNavIls] = {}
    gs_pending: list[tuple[str, str, float, float, float, float]] = []

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) < 10:
            continue
        code = parts[0]
        if code not in ("4", "6"):
            continue
        lat = float(parts[1])
        lon = float(parts[2])
        elev_ft = float(parts[3])
        freq_raw = float(parts[4])
        freq_mhz = freq_raw / 100.0 if freq_raw > 1000.0 else freq_raw
        range_nm = float(parts[5])
        bearing_field = float(parts[6])
        ident = parts[7].upper()
        ap_icao = parts[8].upper()
        # Handle both X-Plane 810 (parts[9]=rwy_id) and X-Plane 1100/1200 (parts[9]=region, parts[10]=rwy_id)
        cand9 = parts[9].upper()
        if len(parts) >= 11 and not _RUNWAY_ID_RE.match(cand9) and _RUNWAY_ID_RE.match(parts[10].upper()):
            rwy_id = parts[10].upper()
        else:
            rwy_id = cand9
        if target and ap_icao != target:
            continue

        if code == "4":
            results[(ap_icao, rwy_id)] = _ParsedNavIls(
                icao=ap_icao,
                runway_id=rwy_id,
                ident=ident,
                freq_mhz=freq_mhz,
                course_true_deg=wrap_360(bearing_field),
                loc_lat=lat,
                loc_lon=lon,
                range_nm=max(10.0, range_nm),
            )
        elif code == "6":
            # In X-Plane earth_nav.dat, row 6 bearing_field is `gs_deg*100000 + course`
            # e.g., `300319.000` -> 3.00 deg glideslope on course 319.000
            gs_deg = 3.0
            if bearing_field >= 100000.0:
                gs_deg = int(bearing_field // 1000.0) / 100.0
            gs_pending.append((ap_icao, rwy_id, lat, lon, elev_ft, gs_deg))

    for ap_icao, rwy_id, lat, lon, elev_ft, gs_deg in gs_pending:
        item = results.get((ap_icao, rwy_id))
        if item is not None:
            item.gs_lat = lat
            item.gs_lon = lon
            item.gs_elev_ft = elev_ft
            item.glideslope_deg = gs_deg
    return results


def parse_apt_dat(
    text: str,
    icao: str | None = None,
    mag_variation_deg: float = 13.0,
    nav_dat_text: str | None = None,
) -> Airport:
    """Parse an X-Plane / FAA `apt.dat` file for `icao` (or the first airport in file)."""
    target_icao = icao.upper() if icao else None
    lines = text.splitlines()

    in_target = False
    found_icao = ""
    ap_name = ""
    ap_elev_ft = 0.0
    runways: dict[str, Runway] = {}
    papi_map: dict[str, PapiLights] = {}
    atis_mhz: float | None = None
    ground_mhz: float | None = None
    tower_mhz: float | None = None
    ctaf_mhz: float | None = None
    approach_mhz: float | None = None

    raw_parking: list[tuple[str, float, float, float]] = []
    raw_1201: dict[str, tuple[float, float, str, str]] = {}
    raw_1202: list[tuple[str, str, bool, bool, str]] = []

    for raw in lines:
        line = raw.strip()
        if not line:
            continue
        parts = line.split()
        code = parts[0]

        if code in ("1", "16", "17", "99"):
            if in_target:
                break
            if code == "1" and len(parts) >= 6:
                row_icao = parts[4].upper()
                if target_icao is None or row_icao == target_icao:
                    in_target = True
                    found_icao = row_icao
                    ap_elev_ft = float(parts[1])
                    ap_name = " ".join(parts[5:])
            continue

        if not in_target:
            continue

        if code == "100" and len(parts) >= 26:
            width_m = float(parts[1])
            surf_code = int(float(parts[2]))
            surface = _SURFACE_MAP.get(surf_code, "ASPHALT")
            end1_id = parts[8].upper()
            lat1, lon1 = float(parts[9]), float(parts[10])
            disp1 = float(parts[11])
            end2_id = parts[17].upper()
            lat2, lon2 = float(parts[18]), float(parts[19])
            disp2 = float(parts[20])

            len_m = distance_m(lat1, lon1, lat2, lon2)
            hdg1_true = bearing_deg(lat1, lon1, lat2, lon2)
            hdg2_true = wrap_360(hdg1_true + 180.0)
            rwy_id = f"{end1_id}/{end2_id}"
            runways[rwy_id] = Runway(
                id=rwy_id,
                length_ft=round(len_m * FT_PER_M, 1),
                width_ft=round(width_m * FT_PER_M, 1),
                surface=surface,
                end_a=RunwayThreshold(
                    id=end1_id,
                    lat_deg=lat1,
                    lon_deg=lon1,
                    elevation_ft=ap_elev_ft,
                    heading_true_deg=round(hdg1_true, 2),
                    heading_mag_deg=round(wrap_360(hdg1_true - mag_variation_deg), 2),
                    displaced_m=disp1,
                ),
                end_b=RunwayThreshold(
                    id=end2_id,
                    lat_deg=lat2,
                    lon_deg=lon2,
                    elevation_ft=ap_elev_ft,
                    heading_true_deg=round(hdg2_true, 2),
                    heading_mag_deg=round(wrap_360(hdg2_true - mag_variation_deg), 2),
                    displaced_m=disp2,
                ),
            )
        elif code == "21" and len(parts) >= 7:
            lat, lon = float(parts[1]), float(parts[2])
            papi_type = parts[3]
            gs_deg = float(parts[5])
            rwy_end = parts[6].upper()
            papi_map[rwy_end] = PapiLights(
                lat_deg=lat,
                lon_deg=lon,
                glidepath_deg=gs_deg,
                side="RIGHT" if papi_type == "3" else "LEFT",
                along_m=100.0,
            )
        elif code in ("50", "51", "53", "54", "55", "1050", "1051", "1053", "1054", "1055") and len(parts) >= 2:
            raw_f = float(parts[1])
            freq_mhz = raw_f / 1000.0 if raw_f >= 100000.0 else (raw_f / 100.0 if raw_f >= 1000.0 else raw_f)
            if code in ("50", "1050"):
                atis_mhz = freq_mhz
            elif code in ("51", "1051"):
                ctaf_mhz = freq_mhz
            elif code in ("53", "1053"):
                ground_mhz = freq_mhz
            elif code in ("54", "1054"):
                tower_mhz = freq_mhz
            elif code in ("55", "1055"):
                approach_mhz = freq_mhz
        elif code == "15" and len(parts) >= 5:
            lat, lon, hdg = float(parts[1]), float(parts[2]), float(parts[3])
            name = " ".join(parts[4:])
            raw_parking.append((name, lat, lon, hdg))
        elif code == "1300" and len(parts) >= 6:
            lat, lon, hdg = float(parts[1]), float(parts[2]), float(parts[3])
            name = " ".join(parts[6:]) if len(parts) > 6 else f"Spot {len(raw_parking) + 1}"
            raw_parking.append((name, lat, lon, hdg))
        elif code == "1201" and len(parts) >= 5:
            lat, lon = float(parts[1]), float(parts[2])
            usage = parts[3].lower()
            nid = parts[4]
            name = " ".join(parts[5:]) if len(parts) > 5 else nid
            raw_1201[nid] = (lat, lon, usage, name)
        elif code == "1202" and len(parts) >= 5:
            u, v = parts[1], parts[2]
            bidir = parts[3].lower() == "twoway"
            is_rwy = parts[4].lower() == "runway"
            name = " ".join(parts[5:]) if len(parts) > 5 else ""
            raw_1202.append((u, v, bidir, is_rwy, name))

    if not in_target or not runways:
        raise ValueError(f"Airport '{target_icao or 'ANY'}' not found or has no runways in apt.dat")

    # Attach parsed PAPI & earth_nav.dat ILS onto runway thresholds
    nav_ils = parse_earth_nav_dat(nav_dat_text, found_icao) if nav_dat_text else {}
    updated_runways: dict[str, Runway] = {}
    for rid, rwy in runways.items():
        ends = []
        for thr, opp in ((rwy.end_a, rwy.end_b), (rwy.end_b, rwy.end_a)):
            papi = papi_map.get(thr.id, thr.papi)
            ils_obj = thr.ils
            parsed_ils = nav_ils.get((found_icao, thr.id))
            if parsed_ils is not None:
                if parsed_ils.gs_lat is not None and parsed_ils.gs_lon is not None:
                    ils_obj = IlsApproach(
                        ident=parsed_ils.ident,
                        freq_mhz=parsed_ils.freq_mhz,
                        course_true_deg=parsed_ils.course_true_deg,
                        course_mag_deg=round(wrap_360(parsed_ils.course_true_deg - mag_variation_deg), 2),
                        glideslope_deg=parsed_ils.glideslope_deg,
                        loc_lat_deg=parsed_ils.loc_lat,
                        loc_lon_deg=parsed_ils.loc_lon,
                        gs_lat_deg=parsed_ils.gs_lat,
                        gs_lon_deg=parsed_ils.gs_lon,
                        gs_elev_ft=parsed_ils.gs_elev_ft or thr.elevation_ft,
                        range_nm=parsed_ils.range_nm,
                    )
                else:
                    ils_obj = _make_ils_for_threshold(
                        parsed_ils.ident,
                        parsed_ils.freq_mhz,
                        thr,
                        opp,
                        rwy.length_m,
                        glideslope_deg=parsed_ils.glideslope_deg,
                    )
            ends.append(
                RunwayThreshold(
                    id=thr.id,
                    lat_deg=thr.lat_deg,
                    lon_deg=thr.lon_deg,
                    elevation_ft=thr.elevation_ft,
                    heading_true_deg=thr.heading_true_deg,
                    heading_mag_deg=thr.heading_mag_deg,
                    displaced_m=thr.displaced_m,
                    papi=papi,
                    ils=ils_obj,
                )
            )
        updated_runways[rid] = Runway(
            id=rwy.id,
            length_ft=rwy.length_ft,
            width_ft=rwy.width_ft,
            surface=rwy.surface,
            end_a=ends[0],
            end_b=ends[1],
        )

    primary_rwy = max(updated_runways.values(), key=lambda r: r.length_ft)
    ref_lat = 0.5 * (primary_rwy.end_a.lat_deg + primary_rwy.end_b.lat_deg)
    ref_lon = 0.5 * (primary_rwy.end_a.lon_deg + primary_rwy.end_b.lon_deg)

    # Convert 1201/1202 taxi network if present & complete; otherwise synthesize clean GA graph
    nodes: dict[str, AirportNode] = {}
    edges: list[TaxiwayEdge] = []
    if raw_1201 and raw_1202:
        for nid, (lat, lon, usage, name) in raw_1201.items():
            ntype = NodeType.TAXIWAY
            upper_name = name.upper()
            if "PARK" in upper_name or "RAMP" in upper_name and usage == "init":
                ntype = NodeType.PARKING
            elif "RUNUP" in upper_name:
                ntype = NodeType.RUNUP_PAD
            elif "HOLD" in upper_name:
                ntype = NodeType.HOLD_SHORT
            elif "EXIT" in upper_name:
                ntype = NodeType.RUNWAY_EXIT
            elif "LINEUP" in upper_name or "THR" in upper_name:
                ntype = NodeType.RUNWAY_THRESHOLD
            nodes[nid] = AirportNode(
                id=nid,
                node_type=ntype,
                lat_deg=lat,
                lon_deg=lon,
                name=name,
            )
        for u, v, bidir, is_rwy, name in raw_1202:
            if u in nodes and v in nodes:
                edges.append(
                    TaxiwayEdge(
                        u=u,
                        v=v,
                        name=name,
                        max_speed_kt=65.0 if is_rwy else 10.0,
                        bidirectional=bidir,
                        is_runway=is_rwy,
                    )
                )
        # Connect any parsed 15/1300 parking nodes to nearest taxiway node
        for idx, (pname, plat, plon, phdg) in enumerate(raw_parking, start=1):
            pid = f"PARK_{idx}"
            if pid not in nodes and nodes:
                nearest_id = min(
                    nodes.keys(),
                    key=lambda k: distance_m(plat, plon, nodes[k].lat_deg, nodes[k].lon_deg),
                )
                nodes[pid] = AirportNode(
                    id=pid,
                    node_type=NodeType.PARKING,
                    lat_deg=plat,
                    lon_deg=plon,
                    heading_deg=phdg,
                    name=pname,
                )
                edges.append(TaxiwayEdge(pid, nearest_id, name="Ramp", max_speed_kt=6.0))
        # Use parsed 1201/1202 network only if it provides all required semantic roles;
        # otherwise synthesize a validated parallel GA taxiway graph around primary_rwy.
        present_types = {n.node_type for n in nodes.values()}
        required_types = {
            NodeType.PARKING,
            NodeType.RUNUP_PAD,
            NodeType.HOLD_SHORT,
            NodeType.RUNWAY_THRESHOLD,
            NodeType.RUNWAY_EXIT,
        }
        if not required_types.issubset(present_types):
            nodes, edges = _synthesize_parallel_taxi_graph(ref_lat, ref_lon, primary_rwy)
    else:
        nodes, edges = _synthesize_parallel_taxi_graph(ref_lat, ref_lon, primary_rwy)

    towered = tower_mhz is not None
    freqs = AirportFrequencies(
        towered=towered,
        airspace_class="D" if towered else "G",
        atis_mhz=atis_mhz,
        ground_mhz=ground_mhz,
        tower_mhz=tower_mhz,
        ctaf_mhz=ctaf_mhz or tower_mhz or 122.80,
        approach_mhz=approach_mhz,
    )
    return Airport(
        icao=found_icao,
        name=ap_name,
        ref_lat_deg=round(ref_lat, 6),
        ref_lon_deg=round(ref_lon, 6),
        elevation_ft=ap_elev_ft,
        mag_variation_deg=mag_variation_deg,
        pattern_altitude_agl_ft=1000.0,
        frequencies=freqs,
        nodes=nodes,
        edges=edges,
        runways=updated_runways,
    )


def validate_airport_graph(airport: Airport) -> list[str]:
    """Validate an `Airport` graph for structural, routing, and ILS integrity.

    Returns a list of error strings (empty list means valid).
    """
    errors: list[str] = []
    if not airport.runways:
        errors.append(f"{airport.icao}: no runways defined")
        return errors
    if not airport.nodes:
        errors.append(f"{airport.icao}: no ground nodes defined")
        return errors

    for edge in airport.edges:
        if edge.u not in airport.nodes:
            errors.append(f"{airport.icao}: edge references missing node '{edge.u}'")
        if edge.v not in airport.nodes:
            errors.append(f"{airport.icao}: edge references missing node '{edge.v}'")

    park_nodes = [n for n in airport.nodes.values() if n.node_type == NodeType.PARKING]
    runup_nodes = [n for n in airport.nodes.values() if n.node_type == NodeType.RUNUP_PAD]
    hold_nodes = [n for n in airport.nodes.values() if n.node_type == NodeType.HOLD_SHORT]
    thr_nodes = [n for n in airport.nodes.values() if n.node_type == NodeType.RUNWAY_THRESHOLD]
    exit_nodes = [n for n in airport.nodes.values() if n.node_type == NodeType.RUNWAY_EXIT]

    if not park_nodes:
        errors.append(f"{airport.icao}: missing PARKING node")
    if not runup_nodes:
        errors.append(f"{airport.icao}: missing RUNUP_PAD node")
    if not hold_nodes:
        errors.append(f"{airport.icao}: missing HOLD_SHORT node")
    if not thr_nodes:
        errors.append(f"{airport.icao}: missing RUNWAY_THRESHOLD lineup node")
    if not exit_nodes:
        errors.append(f"{airport.icao}: missing RUNWAY_EXIT node")

    if park_nodes and runup_nodes and hold_nodes and thr_nodes:
        p0 = park_nodes[0].id
        r0 = runup_nodes[0].id
        h0 = hold_nodes[0].id
        t0 = thr_nodes[0].id
        try:
            airport.route_a_star(p0, r0, allow_runway=False)
            airport.route_a_star(r0, h0, allow_runway=False)
            airport.route_a_star(h0, t0, allow_runway=True)
        except Exception as exc:
            errors.append(f"{airport.icao}: departure A* routing failed: {exc}")

    if park_nodes and exit_nodes:
        p0 = park_nodes[0].id
        for ex in exit_nodes:
            try:
                airport.route_a_star(ex.id, p0, allow_runway=False)
            except Exception as exc:
                errors.append(f"{airport.icao}: exit routing from {ex.id} -> {p0} failed: {exc}")

    # Validate any published ILS beacons on 3 nm final along centerline & glideslope
    for rwy in airport.runways.values():
        for thr in (rwy.end_a, rwy.end_b):
            if thr.ils is None:
                continue
            ils = thr.ils
            ue, un = heading_to_unit_en(ils.course_true_deg)
            # Place test aircraft 3 nm (5556 m) back from threshold along inbound localizer centerline
            dist_m = 5556.0
            e_cl, n_cl = -dist_m * ue, -dist_m * un
            lat_f, lon_f = enu_to_latlon(e_cl, n_cl, thr.lat_deg, thr.lon_deg)
            # Compute actual along-track distance to glideslope antenna (supports arbitrary real-world GS offsets)
            e_gs, n_gs = latlon_to_enu_m(lat_f, lon_f, ils.gs_lat_deg, ils.gs_lon_deg)
            gs_dist_m = -(e_gs * ue + n_gs * un)
            alt_f = ils.gs_elev_ft + gs_dist_m * math.tan(math.radians(ils.glideslope_deg)) * FT_PER_M
            rd = compute_ils_reading(ils, lat_f, lon_f, alt_f)
            if not rd.valid or not rd.gs_valid:
                errors.append(f"{airport.icao} RWY {thr.id} ILS {ils.ident}: invalid on 3 nm final")
            elif abs(rd.loc_dots) > 0.25 or abs(rd.gs_dots) > 0.35:
                errors.append(
                    f"{airport.icao} RWY {thr.id} ILS {ils.ident}: excessive final error "
                    f"(loc={rd.loc_dots:.2f}, gs={rd.gs_dots:.2f})"
                )

    return errors


def _build_runway_from_center(
    ref_lat: float,
    ref_lon: float,
    elev_ft: float,
    mag_var_deg: float,
    end_a_id: str,
    end_b_id: str,
    length_ft: float,
    width_ft: float,
    hdg_a_true_deg: float,
    surface: str = "ASPHALT",
    cross_offset_m: float = 0.0,
    along_offset_m: float = 0.0,
    ils_a: tuple[str, float] | None = None,
    ils_b: tuple[str, float] | None = None,
    traffic_pattern_a: str = "LEFT",
    traffic_pattern_b: str = "LEFT",
) -> Runway:
    """Create a Runway centered at `(ref_lat, ref_lon)` (+ optional parallel runway offset)."""
    rwy_len_m = length_ft * M_PER_FT
    ue, un = heading_to_unit_en(hdg_a_true_deg)
    re, rn = un, -ue
    hdg_b_true_deg = wrap_360(hdg_a_true_deg + 180.0)

    def _pt(along_m: float, cross_m: float) -> tuple[float, float]:
        e = (along_offset_m - 0.5 * rwy_len_m + along_m) * ue + (cross_offset_m + cross_m) * re
        n = (along_offset_m - 0.5 * rwy_len_m + along_m) * un + (cross_offset_m + cross_m) * rn
        return enu_to_latlon(e, n, ref_lat, ref_lon)

    lat_a, lon_a = _pt(0.0, 0.0)
    lat_b, lon_b = _pt(rwy_len_m, 0.0)
    papi_a_lat, papi_a_lon = _pt(120.0, -(width_ft * M_PER_FT * 0.5 + 12.0))
    papi_b_lat, papi_b_lon = _pt(rwy_len_m - 120.0, (width_ft * M_PER_FT * 0.5 + 12.0))

    thr_a = RunwayThreshold(
        id=end_a_id,
        lat_deg=lat_a,
        lon_deg=lon_a,
        elevation_ft=elev_ft,
        heading_true_deg=hdg_a_true_deg,
        heading_mag_deg=wrap_360(hdg_a_true_deg - mag_var_deg),
        papi=PapiLights(lat_deg=papi_a_lat, lon_deg=papi_a_lon, glidepath_deg=3.0, side="LEFT", along_m=120.0),
        traffic_pattern=traffic_pattern_a,
    )
    thr_b = RunwayThreshold(
        id=end_b_id,
        lat_deg=lat_b,
        lon_deg=lon_b,
        elevation_ft=elev_ft,
        heading_true_deg=hdg_b_true_deg,
        heading_mag_deg=wrap_360(hdg_b_true_deg - mag_var_deg),
        papi=PapiLights(lat_deg=papi_b_lat, lon_deg=papi_b_lon, glidepath_deg=3.0, side="LEFT", along_m=120.0),
        traffic_pattern=traffic_pattern_b,
    )
    if ils_a is not None:
        thr_a = RunwayThreshold(
            id=thr_a.id,
            lat_deg=thr_a.lat_deg,
            lon_deg=thr_a.lon_deg,
            elevation_ft=thr_a.elevation_ft,
            heading_true_deg=thr_a.heading_true_deg,
            heading_mag_deg=thr_a.heading_mag_deg,
            papi=thr_a.papi,
            ils=_make_ils_for_threshold(ils_a[0], ils_a[1], thr_a, thr_b, rwy_len_m),
            traffic_pattern=thr_a.traffic_pattern,
        )
    if ils_b is not None:
        thr_b = RunwayThreshold(
            id=thr_b.id,
            lat_deg=thr_b.lat_deg,
            lon_deg=thr_b.lon_deg,
            elevation_ft=thr_b.elevation_ft,
            heading_true_deg=thr_b.heading_true_deg,
            heading_mag_deg=thr_b.heading_mag_deg,
            papi=thr_b.papi,
            ils=_make_ils_for_threshold(ils_b[0], ils_b[1], thr_b, thr_a, rwy_len_m),
            traffic_pattern=thr_b.traffic_pattern,
        )
    return Runway(
        id=f"{end_a_id}/{end_b_id}",
        length_ft=length_ft,
        width_ft=width_ft,
        surface=surface,
        end_a=thr_a,
        end_b=thr_b,
    )


def build_norcal_airports() -> dict[str, Airport]:
    """Build all 7 verified Northern California airports with validated taxiway graphs & ILS."""
    airports: dict[str, Airport] = {}

    # 1. KPAO — Palo Alto Airport (preserves exact Phase 2 geometry)
    airports["KPAO"] = build_kpao_airport()

    # 2. KSQL — San Carlos Airport (Towered Class D GA hub; authentic FAA right traffic RWY 30 over Bay)
    rwy_sql = _build_runway_from_center(
        37.5119, -122.2495, 5.0, 13.0, "30", "12", 2621.0, 75.0, 317.0,
        traffic_pattern_a="RIGHT",
    )
    nodes_sql, edges_sql = _synthesize_parallel_taxi_graph(37.5119, -122.2495, rwy_sql, ramp_side=-1.0)
    airports["KSQL"] = Airport(
        icao="KSQL",
        name="San Carlos Airport",
        ref_lat_deg=37.5119,
        ref_lon_deg=-122.2495,
        elevation_ft=5.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=125.90,
            ground_mhz=121.60,
            tower_mhz=119.00,
            ctaf_mhz=119.00,
            approach_mhz=135.65,
        ),
        nodes=nodes_sql,
        edges=edges_sql,
        runways={rwy_sql.id: rwy_sql},
    )

    # 3. KHAF — Half Moon Bay Airport (Non-towered CTAF coastal strip; right traffic RWY 12 offshore)
    rwy_haf = _build_runway_from_center(
        37.5134, -122.5012, 66.0, 13.0, "30", "12", 5000.0, 150.0, 315.0, surface="CONCRETE",
        traffic_pattern_b="RIGHT",
    )
    nodes_haf, edges_haf = _synthesize_parallel_taxi_graph(37.5134, -122.5012, rwy_haf, ramp_side=1.0)
    airports["KHAF"] = Airport(
        icao="KHAF",
        name="Eddie Andreini Sr. Airfield (Half Moon Bay)",
        ref_lat_deg=37.5134,
        ref_lon_deg=-122.5012,
        elevation_ft=66.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=127.65,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.80,
            approach_mhz=135.65,
        ),
        nodes=nodes_haf,
        edges=edges_haf,
        runways={rwy_haf.id: rwy_haf},
    )

    # 4. KSJC — San Jose International (Multi-runway Class C ILS diversion target)
    rwy_sjc_l = _build_runway_from_center(
        37.3626, -121.9290, 62.0, 13.0, "30L", "12R", 11000.0, 150.0, 319.0,
        surface="CONCRETE", ils_a=("ISJC", 110.90), ils_b=("IZLV", 109.70),
    )
    rwy_sjc_r = _build_runway_from_center(
        37.3626, -121.9290, 62.0, 13.0, "30R", "12L", 11000.0, 150.0, 319.0,
        surface="CONCRETE", cross_offset_m=215.0, ils_a=("ISJX", 110.30),
    )
    nodes_sjc, edges_sjc = _synthesize_parallel_taxi_graph(37.3626, -121.9290, rwy_sjc_l, ramp_side=-1.0)
    _attach_secondary_parallel_runway(nodes_sjc, edges_sjc, rwy_sjc_l, rwy_sjc_r, ramp_side=-1.0)
    airports["KSJC"] = Airport(
        icao="KSJC",
        name="Norman Y. Mineta San Jose International Airport",
        ref_lat_deg=37.3626,
        ref_lon_deg=-121.9290,
        elevation_ft=62.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="C",
            atis_mhz=126.95,
            ground_mhz=121.70,
            tower_mhz=124.00,
            ctaf_mhz=124.00,
            approach_mhz=120.10,
        ),
        nodes=nodes_sjc,
        edges=edges_sjc,
        runways={rwy_sjc_l.id: rwy_sjc_l, rwy_sjc_r.id: rwy_sjc_r},
    )

    # 5. KLVK — Livermore Municipal (Inland valley crosswinds & ILS 25R)
    rwy_lvk_r = _build_runway_from_center(
        37.6934, -121.8204, 400.0, 13.0, "25R", "07L", 5253.0, 100.0, 268.0,
        surface="ASPHALT", ils_a=("ILVK", 110.50),
    )
    rwy_lvk_l = _build_runway_from_center(
        37.6934, -121.8204, 400.0, 13.0, "25L", "07R", 2699.0, 75.0, 268.0,
        surface="ASPHALT", cross_offset_m=-165.0,
    )
    nodes_lvk, edges_lvk = _synthesize_parallel_taxi_graph(37.6934, -121.8204, rwy_lvk_r, ramp_side=1.0)
    _attach_secondary_parallel_runway(nodes_lvk, edges_lvk, rwy_lvk_r, rwy_lvk_l, ramp_side=1.0)
    airports["KLVK"] = Airport(
        icao="KLVK",
        name="Livermore Municipal Airport",
        ref_lat_deg=37.6934,
        ref_lon_deg=-121.8204,
        elevation_ft=400.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=119.65,
            ground_mhz=121.60,
            tower_mhz=118.10,
            ctaf_mhz=118.10,
            approach_mhz=125.35,
        ),
        nodes=nodes_lvk,
        edges=edges_lvk,
        runways={rwy_lvk_r.id: rwy_lvk_r, rwy_lvk_l.id: rwy_lvk_l},
    )

    # 6. KMRY — Monterey Regional (Coastal ILS 10R cross-country destination; right traffic RWY 28L)
    rwy_mry = _build_runway_from_center(
        36.5870, -121.8430, 257.0, 13.0, "10R", "28L", 7175.0, 150.0, 112.0,
        surface="ASPHALT", ils_a=("IMRY", 110.70), traffic_pattern_b="RIGHT",
    )
    nodes_mry, edges_mry = _synthesize_parallel_taxi_graph(36.5870, -121.8430, rwy_mry, ramp_side=-1.0)
    airports["KMRY"] = Airport(
        icao="KMRY",
        name="Monterey Regional Airport",
        ref_lat_deg=36.5870,
        ref_lon_deg=-121.8430,
        elevation_ft=257.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="C",
            atis_mhz=119.25,
            ground_mhz=121.90,
            tower_mhz=118.40,
            ctaf_mhz=118.40,
            approach_mhz=127.15,
        ),
        nodes=nodes_mry,
        edges=edges_mry,
        runways={rwy_mry.id: rwy_mry},
    )

    # 7. KTVL — Lake Tahoe Airport (6,268 ft MSL high-density-altitude mountain test, CTAF; right traffic RWY 36)
    rwy_tvl = _build_runway_from_center(
        38.8939, -119.9953, 6268.0, 13.0, "18", "36", 8541.0, 150.0, 191.0,
        surface="ASPHALT", traffic_pattern_b="RIGHT",
    )
    nodes_tvl, edges_tvl = _synthesize_parallel_taxi_graph(38.8939, -119.9953, rwy_tvl, ramp_side=-1.0)
    airports["KTVL"] = Airport(
        icao="KTVL",
        name="Lake Tahoe Airport",
        ref_lat_deg=38.8939,
        ref_lon_deg=-119.9953,
        elevation_ft=6268.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="E",
            atis_mhz=124.725,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.80,
            approach_mhz=127.95,
        ),
        nodes=nodes_tvl,
        edges=edges_tvl,
        runways={rwy_tvl.id: rwy_tvl},
    )

    # 8. KSFO — San Francisco International Airport (Class B, parallel 28L/10R & 28R/10L, ILS 28L/28R)
    rwy_sfo_l = _build_runway_from_center(
        37.6188, -122.3754, 13.0, 13.0, "28L", "10R", 11381.0, 200.0, 298.0,
        surface="ASPHALT", ils_a=("ISFO", 109.55),
    )
    rwy_sfo_r = _build_runway_from_center(
        37.6188, -122.3754, 13.0, 13.0, "28R", "10L", 11870.0, 200.0, 298.0,
        surface="ASPHALT", cross_offset_m=228.0, ils_a=("IGWQ", 111.70),
        traffic_pattern_a="RIGHT",
    )
    nodes_sfo, edges_sfo = _synthesize_parallel_taxi_graph(37.6188, -122.3754, rwy_sfo_l, ramp_side=-1.0)
    _attach_secondary_parallel_runway(nodes_sfo, edges_sfo, rwy_sfo_l, rwy_sfo_r, ramp_side=-1.0)
    airports["KSFO"] = Airport(
        icao="KSFO",
        name="San Francisco International Airport",
        ref_lat_deg=37.6188,
        ref_lon_deg=-122.3754,
        elevation_ft=13.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="B",
            atis_mhz=118.85,
            ground_mhz=121.80,
            tower_mhz=120.50,
            ctaf_mhz=120.50,
            approach_mhz=135.10,
        ),
        nodes=nodes_sfo,
        edges=edges_sfo,
        runways={rwy_sfo_l.id: rwy_sfo_l, rwy_sfo_r.id: rwy_sfo_r},
    )

    # 9. KRHV — Reid-Hillview of Santa Clara County (Class D parallel 31R/13L & 31L/13R; right traffic 31R)
    rwy_rhv_r = _build_runway_from_center(
        37.3329, -121.8198, 135.0, 13.0, "31R", "13L", 3100.0, 75.0, 324.0,
        surface="ASPHALT", traffic_pattern_a="RIGHT",
    )
    rwy_rhv_l = _build_runway_from_center(
        37.3329, -121.8198, 135.0, 13.0, "31L", "13R", 3099.0, 75.0, 324.0,
        surface="ASPHALT", cross_offset_m=-155.0,
    )
    nodes_rhv, edges_rhv = _synthesize_parallel_taxi_graph(37.3329, -121.8198, rwy_rhv_r, ramp_side=1.0)
    _attach_secondary_parallel_runway(nodes_rhv, edges_rhv, rwy_rhv_r, rwy_rhv_l, ramp_side=1.0)
    airports["KRHV"] = Airport(
        icao="KRHV",
        name="Reid-Hillview Airport of Santa Clara County",
        ref_lat_deg=37.3329,
        ref_lon_deg=-121.8198,
        elevation_ft=135.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=125.20,
            ground_mhz=121.65,
            tower_mhz=119.80,
            ctaf_mhz=119.80,
            approach_mhz=120.10,
        ),
        nodes=nodes_rhv,
        edges=edges_rhv,
        runways={rwy_rhv_r.id: rwy_rhv_r, rwy_rhv_l.id: rwy_rhv_l},
    )

    # 10. KWVI — Watsonville Municipal Airport (Monterey Bay CTAF 20/02)
    rwy_wvi = _build_runway_from_center(
        36.9357, -121.7896, 163.0, 13.0, "20", "02", 4501.0, 149.0, 212.0,
        surface="ASPHALT",
    )
    nodes_wvi, edges_wvi = _synthesize_parallel_taxi_graph(36.9357, -121.7896, rwy_wvi, ramp_side=-1.0)
    airports["KWVI"] = Airport(
        icao="KWVI",
        name="Watsonville Municipal Airport",
        ref_lat_deg=36.9357,
        ref_lon_deg=-121.7896,
        elevation_ft=163.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=132.275,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.80,
            approach_mhz=127.15,
        ),
        nodes=nodes_wvi,
        edges=edges_wvi,
        runways={rwy_wvi.id: rwy_wvi},
    )

    # 11. KOAK — Metropolitan Oakland International (Class C Metro, 30/12 & 28R/10L, ILS 30/28R)
    rwy_oak_30 = _build_runway_from_center(
        37.7213, -122.2207, 9.0, 13.0, "30", "12", 10520.0, 150.0, 309.0,
        surface="ASPHALT", ils_a=("IOAK", 109.90),
    )
    rwy_oak_28r = _build_runway_from_center(
        37.7213, -122.2207, 9.0, 13.0, "28R", "10L", 6213.0, 150.0, 309.0,
        surface="ASPHALT", cross_offset_m=260.0, ils_a=("INB", 111.90),
        traffic_pattern_a="RIGHT",
    )
    nodes_oak, edges_oak = _synthesize_parallel_taxi_graph(37.7213, -122.2207, rwy_oak_30, ramp_side=-1.0)
    _attach_secondary_parallel_runway(nodes_oak, edges_oak, rwy_oak_30, rwy_oak_28r, ramp_side=-1.0)
    airports["KOAK"] = Airport(
        icao="KOAK",
        name="Metropolitan Oakland International Airport",
        ref_lat_deg=37.7213,
        ref_lon_deg=-122.2207,
        elevation_ft=9.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="C",
            atis_mhz=133.775,
            ground_mhz=121.90,
            tower_mhz=127.20,
            ctaf_mhz=127.20,
            approach_mhz=125.35,
        ),
        nodes=nodes_oak,
        edges=edges_oak,
        runways={rwy_oak_30.id: rwy_oak_30, rwy_oak_28r.id: rwy_oak_28r},
    )

    # 12. KHWD — Hayward Executive Airport (East Bay Class D 28L/10R)
    rwy_hwd = _build_runway_from_center(
        37.6592, -122.1217, 52.0, 13.0, "28L", "10R", 5694.0, 150.0, 296.0,
        surface="ASPHALT",
    )
    nodes_hwd, edges_hwd = _synthesize_parallel_taxi_graph(37.6592, -122.1217, rwy_hwd, ramp_side=1.0)
    airports["KHWD"] = Airport(
        icao="KHWD",
        name="Hayward Executive Airport",
        ref_lat_deg=37.6592,
        ref_lon_deg=-122.1217,
        elevation_ft=52.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=126.70,
            ground_mhz=121.40,
            tower_mhz=120.20,
            ctaf_mhz=120.20,
            approach_mhz=125.35,
        ),
        nodes=nodes_hwd,
        edges=edges_hwd,
        runways={rwy_hwd.id: rwy_hwd},
    )

    # 13. KCCR — Buchanan Field / Concord (East Bay Class D 19R/01L)
    rwy_ccr = _build_runway_from_center(
        37.9897, -122.0569, 26.0, 13.0, "19R", "01L", 5001.0, 150.0, 205.0,
        surface="ASPHALT",
    )
    nodes_ccr, edges_ccr = _synthesize_parallel_taxi_graph(37.9897, -122.0569, rwy_ccr, ramp_side=1.0)
    airports["KCCR"] = Airport(
        icao="KCCR",
        name="Buchanan Field Airport (Concord)",
        ref_lat_deg=37.9897,
        ref_lon_deg=-122.0569,
        elevation_ft=26.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=124.70,
            ground_mhz=121.90,
            tower_mhz=119.70,
            ctaf_mhz=119.70,
            approach_mhz=119.90,
        ),
        nodes=nodes_ccr,
        edges=edges_ccr,
        runways={rwy_ccr.id: rwy_ccr},
    )

    # 14. KDVO — Gnoss Field / Marin County (North Bay CTAF 31/13; right traffic RWY 31 away from Mt. Burdell)
    rwy_dvo = _build_runway_from_center(
        38.1436, -122.5567, 2.0, 13.0, "31", "13", 3300.0, 75.0, 325.0,
        surface="ASPHALT", traffic_pattern_a="RIGHT",
    )
    nodes_dvo, edges_dvo = _synthesize_parallel_taxi_graph(38.1436, -122.5567, rwy_dvo, ramp_side=1.0)
    airports["KDVO"] = Airport(
        icao="KDVO",
        name="Gnoss Field Airport (Marin County)",
        ref_lat_deg=38.1436,
        ref_lon_deg=-122.5567,
        elevation_ft=2.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=119.675,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=123.075,
            approach_mhz=127.80,
        ),
        nodes=nodes_dvo,
        edges=edges_dvo,
        runways={rwy_dvo.id: rwy_dvo},
    )

    # 15. KAPC — Napa County Airport (Wine Country Class D 19R/01L)
    rwy_apc = _build_runway_from_center(
        38.2132, -122.2807, 36.0, 13.0, "19R", "01L", 5930.0, 150.0, 196.0,
        surface="CONCRETE",
    )
    nodes_apc, edges_apc = _synthesize_parallel_taxi_graph(38.2132, -122.2807, rwy_apc, ramp_side=-1.0)
    airports["KAPC"] = Airport(
        icao="KAPC",
        name="Napa County Airport",
        ref_lat_deg=38.2132,
        ref_lon_deg=-122.2807,
        elevation_ft=36.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=124.25,
            ground_mhz=121.70,
            tower_mhz=118.70,
            ctaf_mhz=118.70,
            approach_mhz=127.80,
        ),
        nodes=nodes_apc,
        edges=edges_apc,
        runways={rwy_apc.id: rwy_apc},
    )

    # 16. KSTS — Charles M. Schulz-Sonoma County / Santa Rosa (Class D, ILS 32)
    rwy_sts = _build_runway_from_center(
        38.5090, -122.8129, 129.0, 13.0, "32", "14", 6000.0, 150.0, 336.0,
        surface="ASPHALT", ils_a=("ISTS", 109.30),
    )
    nodes_sts, edges_sts = _synthesize_parallel_taxi_graph(38.5090, -122.8129, rwy_sts, ramp_side=1.0)
    airports["KSTS"] = Airport(
        icao="KSTS",
        name="Charles M. Schulz-Sonoma County Airport",
        ref_lat_deg=38.5090,
        ref_lon_deg=-122.8129,
        elevation_ft=129.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=120.55,
            ground_mhz=121.90,
            tower_mhz=118.50,
            ctaf_mhz=118.50,
            approach_mhz=127.80,
        ),
        nodes=nodes_sts,
        edges=edges_sts,
        runways={rwy_sts.id: rwy_sts},
    )

    # 17. KSAC — Sacramento Executive Airport (Central Valley Class D, ILS 20)
    rwy_sac = _build_runway_from_center(
        38.5125, -121.4935, 24.0, 13.0, "20", "02", 5503.0, 150.0, 212.0,
        surface="ASPHALT", ils_a=("ISAC", 110.30),
    )
    nodes_sac, edges_sac = _synthesize_parallel_taxi_graph(38.5125, -121.4935, rwy_sac, ramp_side=-1.0)
    airports["KSAC"] = Airport(
        icao="KSAC",
        name="Sacramento Executive Airport",
        ref_lat_deg=38.5125,
        ref_lon_deg=-121.4935,
        elevation_ft=24.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=125.25,
            ground_mhz=121.70,
            tower_mhz=119.50,
            ctaf_mhz=119.50,
            approach_mhz=125.40,
        ),
        nodes=nodes_sac,
        edges=edges_sac,
        runways={rwy_sac.id: rwy_sac},
    )

    # 18. KSCK — Stockton Metropolitan Airport (Central Valley Class D, ILS 29R)
    rwy_sck = _build_runway_from_center(
        37.8942, -121.2383, 33.0, 13.0, "29R", "11L", 10649.0, 150.0, 306.0,
        surface="ASPHALT", ils_a=("ISCK", 109.10),
    )
    nodes_sck, edges_sck = _synthesize_parallel_taxi_graph(37.8942, -121.2383, rwy_sck, ramp_side=-1.0)
    airports["KSCK"] = Airport(
        icao="KSCK",
        name="Stockton Metropolitan Airport",
        ref_lat_deg=37.8942,
        ref_lon_deg=-121.2383,
        elevation_ft=33.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=118.25,
            ground_mhz=121.90,
            tower_mhz=120.30,
            ctaf_mhz=120.30,
            approach_mhz=125.10,
        ),
        nodes=nodes_sck,
        edges=edges_sck,
        runways={rwy_sck.id: rwy_sck},
    )

    # 19. KMOD — Modesto City-County Airport (Central Valley Class D, ILS 28R)
    rwy_mod = _build_runway_from_center(
        37.6258, -120.9544, 99.0, 13.0, "28R", "10L", 5911.0, 150.0, 296.0,
        surface="ASPHALT", ils_a=("IMOD", 111.90),
    )
    nodes_mod, edges_mod = _synthesize_parallel_taxi_graph(37.6258, -120.9544, rwy_mod, ramp_side=1.0)
    airports["KMOD"] = Airport(
        icao="KMOD",
        name="Modesto City-County Airport",
        ref_lat_deg=37.6258,
        ref_lon_deg=-120.9544,
        elevation_ft=99.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=127.70,
            ground_mhz=121.70,
            tower_mhz=125.30,
            ctaf_mhz=125.30,
            approach_mhz=125.10,
        ),
        nodes=nodes_mod,
        edges=edges_mod,
        runways={rwy_mod.id: rwy_mod},
    )

    # 20. KPVF — Placerville Airport (Sierra Foothill Mesa 2,585 ft CTAF 23/05; right traffic RWY 05)
    rwy_pvf = _build_runway_from_center(
        38.7242, -120.7533, 2585.0, 13.0, "23", "05", 3910.0, 75.0, 244.0,
        surface="ASPHALT", traffic_pattern_b="RIGHT",
    )
    nodes_pvf, edges_pvf = _synthesize_parallel_taxi_graph(38.7242, -120.7533, rwy_pvf, ramp_side=1.0)
    airports["KPVF"] = Airport(
        icao="KPVF",
        name="Placerville Airport",
        ref_lat_deg=38.7242,
        ref_lon_deg=-120.7533,
        elevation_ft=2585.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=120.025,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.80,
            approach_mhz=127.40,
        ),
        nodes=nodes_pvf,
        edges=edges_pvf,
        runways={rwy_pvf.id: rwy_pvf},
    )

    # 21. KGOO — Nevada County Airport / Grass Valley (Sierra Foothills 3,152 ft CTAF 25/07)
    rwy_goo = _build_runway_from_center(
        39.2240, -121.0031, 3152.0, 13.0, "25", "07", 4351.0, 75.0, 264.0,
        surface="ASPHALT",
    )
    nodes_goo, edges_goo = _synthesize_parallel_taxi_graph(39.2240, -121.0031, rwy_goo, ramp_side=-1.0)
    airports["KGOO"] = Airport(
        icao="KGOO",
        name="Nevada County Airport (Grass Valley)",
        ref_lat_deg=39.2240,
        ref_lon_deg=-121.0031,
        elevation_ft=3152.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=118.575,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.70,
            approach_mhz=125.40,
        ),
        nodes=nodes_goo,
        edges=edges_goo,
        runways={rwy_goo.id: rwy_goo},
    )

    # 22. KTRK — Truckee-Tahoe Airport (High-Sierra 5,904 ft Class D 29/11)
    rwy_trk = _build_runway_from_center(
        39.3201, -120.1396, 5904.0, 13.0, "29", "11", 7001.0, 100.0, 303.0,
        surface="ASPHALT",
    )
    nodes_trk, edges_trk = _synthesize_parallel_taxi_graph(39.3201, -120.1396, rwy_trk, ramp_side=-1.0)
    airports["KTRK"] = Airport(
        icao="KTRK",
        name="Truckee-Tahoe Airport",
        ref_lat_deg=39.3201,
        ref_lon_deg=-120.1396,
        elevation_ft=5904.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=118.00,
            ground_mhz=121.90,
            tower_mhz=120.575,
            ctaf_mhz=120.575,
            approach_mhz=127.95,
        ),
        nodes=nodes_trk,
        edges=edges_trk,
        runways={rwy_trk.id: rwy_trk},
    )

    # 23. KRNO — Reno-Tahoe International Airport (High-Desert Class C 4,415 ft, parallel 17R/35L & 17L/35R, ILS 17R)
    rwy_rno_r = _build_runway_from_center(
        39.4991, -119.7681, 4415.0, 13.0, "17R", "35L", 11001.0, 150.0, 180.0,
        surface="CONCRETE", ils_a=("IRNO", 110.90),
    )
    rwy_rno_l = _build_runway_from_center(
        39.4991, -119.7681, 4415.0, 13.0, "17L", "35R", 9000.0, 150.0, 180.0,
        surface="CONCRETE", cross_offset_m=-220.0, traffic_pattern_a="RIGHT",
    )
    nodes_rno, edges_rno = _synthesize_parallel_taxi_graph(39.4991, -119.7681, rwy_rno_r, ramp_side=1.0)
    _attach_secondary_parallel_runway(nodes_rno, edges_rno, rwy_rno_r, rwy_rno_l, ramp_side=1.0)
    airports["KRNO"] = Airport(
        icao="KRNO",
        name="Reno-Tahoe International Airport",
        ref_lat_deg=39.4991,
        ref_lon_deg=-119.7681,
        elevation_ft=4415.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="C",
            atis_mhz=135.80,
            ground_mhz=121.90,
            tower_mhz=118.70,
            ctaf_mhz=118.70,
            approach_mhz=119.20,
        ),
        nodes=nodes_rno,
        edges=edges_rno,
        runways={rwy_rno_r.id: rwy_rno_r, rwy_rno_l.id: rwy_rno_l},
    )

    # 24. O22 — Columbia Airport (Sierra Gold Country 2,121 ft CTAF: paved 17/35 ASPHALT + turf 17G/35G)
    rwy_o22_paved = _build_runway_from_center(
        38.0304, -120.4146, 2121.0, 13.0, "17", "35", 4673.0, 75.0, 183.0,
        surface="ASPHALT",
    )
    rwy_o22_turf = _build_runway_from_center(
        38.0304, -120.4146, 2121.0, 13.0, "17G", "35G", 2600.0, 100.0, 183.0,
        surface="TURF", cross_offset_m=155.0,
    )
    nodes_o22, edges_o22 = _synthesize_parallel_taxi_graph(38.0304, -120.4146, rwy_o22_paved, ramp_side=-1.0)
    _attach_secondary_parallel_runway(nodes_o22, edges_o22, rwy_o22_paved, rwy_o22_turf, ramp_side=-1.0)
    airports["O22"] = Airport(
        icao="O22",
        name="Columbia Airport",
        ref_lat_deg=38.0304,
        ref_lon_deg=-120.4146,
        elevation_ft=2121.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=124.65,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.975,
            approach_mhz=125.10,
        ),
        nodes=nodes_o22,
        edges=edges_o22,
        runways={rwy_o22_paved.id: rwy_o22_paved, rwy_o22_turf.id: rwy_o22_turf},
    )

    # 25. 1C9 — Frazier Lake Airpark (Hollister Valley 153 ft CTAF: turf 23/05 grass runway)
    rwy_1c9 = _build_runway_from_center(
        36.9530, -121.4622, 153.0, 13.0, "23", "05", 2500.0, 100.0, 245.0,
        surface="TURF",
    )
    nodes_1c9, edges_1c9 = _synthesize_parallel_taxi_graph(36.9530, -121.4622, rwy_1c9, ramp_side=-1.0)
    airports["1C9"] = Airport(
        icao="1C9",
        name="Frazier Lake Airpark",
        ref_lat_deg=36.9530,
        ref_lon_deg=-121.4622,
        elevation_ft=153.0,
        mag_variation_deg=13.0,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=False,
            airspace_class="G",
            atis_mhz=120.50,
            ground_mhz=None,
            tower_mhz=None,
            ctaf_mhz=122.90,
            approach_mhz=120.10,
        ),
        nodes=nodes_1c9,
        edges=edges_1c9,
        runways={rwy_1c9.id: rwy_1c9},
    )

    return airports


def export_norcal_dataset(
    airports_dir: Path | None = None,
    terrain_dir: Path | None = None,
) -> dict[str, Airport]:
    """Generate, validate, and write all 25 NorCal airports + preserve/build SRTM terrain."""
    ap_dir = airports_dir or (REPO_ROOT / "data" / "airports")
    tr_dir = terrain_dir or (REPO_ROOT / "data" / "terrain")
    ap_dir.mkdir(parents=True, exist_ok=True)
    tr_dir.mkdir(parents=True, exist_ok=True)

    airports = build_norcal_airports()
    for code, ap in airports.items():
        errs = validate_airport_graph(ap)
        if errs:
            raise RuntimeError(f"Validation failed for {code}:\n" + "\n".join(errs))
        (ap_dir / f"{code}.json").write_text(ap.to_json(indent=2) + "\n", encoding="utf-8")

    npz_path = tr_dir / "norcal_srtm.npz"
    fields_path = tr_dir / "emergency_fields.json"
    # Preserve high-resolution real SRTM DEM built by `scripts/build_norcal_dem.py`
    preserve_real_dem = False
    if npz_path.exists():
        try:
            from leftseat.core.terrain import TerrainGrid

            existing = TerrainGrid.load(npz_path, fields_path)
            if existing.elev_ft_grid.shape == (901, 951) and existing.water_mask is not None:
                preserve_real_dem = True
        except Exception:
            preserve_real_dem = False

    if not preserve_real_dem:
        pads = [(ap.ref_lat_deg, ap.ref_lon_deg, ap.elevation_ft) for ap in airports.values()]
        terrain = build_norcal_terrain_grid(airport_flattening=pads)
        terrain.save(npz_path, fields_path)
    return airports


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="LeftSeat FAA / X-Plane apt.dat airport importer")
    parser.add_argument("--build-norcal", action="store_true", help="Build & validate all 25 NorCal airports + terrain")
    parser.add_argument("--apt-dat", type=Path, help="Path to X-Plane apt.dat file")
    parser.add_argument("--nav-dat", type=Path, help="Optional path to X-Plane earth_nav.dat file")
    parser.add_argument("--icao", type=str, help="ICAO code to import from apt.dat")
    parser.add_argument("--mag-var", type=float, default=13.0, help="Magnetic variation deg East")
    parser.add_argument("--out", type=Path, help="Output airport JSON path")
    args = parser.parse_args(argv)

    if args.build_norcal:
        airports = export_norcal_dataset()
        print(f"Exported and validated {len(airports)} NorCal airports + SRTM terrain:")
        for code, ap in airports.items():
            ils_ids = [
                f"{t.id}:{t.ils.ident}({t.ils.freq_mhz:.2f})"
                for r in ap.runways.values()
                for t in (r.end_a, r.end_b)
                if t.ils is not None
            ]
            print(
                f"  {code}: elev={ap.elevation_ft:.0f}ft, class={ap.frequencies.airspace_class}, "
                f"towered={ap.frequencies.towered}, rwys={list(ap.runways.keys())}, "
                f"nodes={len(ap.nodes)}, ils={ils_ids or 'none'}"
            )
        return 0

    if args.apt_dat is None:
        parser.error("Provide --build-norcal or --apt-dat <path>")

    apt_text = args.apt_dat.read_text(encoding="utf-8")
    nav_text = args.nav_dat.read_text(encoding="utf-8") if args.nav_dat else None
    ap = parse_apt_dat(apt_text, icao=args.icao, mag_variation_deg=args.mag_var, nav_dat_text=nav_text)
    errs = validate_airport_graph(ap)
    if errs:
        print("Validation errors:\n" + "\n".join(errs), file=sys.stderr)
        return 1

    out_path = args.out or (REPO_ROOT / "data" / "airports" / f"{ap.icao}.json")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(ap.to_json(indent=2) + "\n", encoding="utf-8")
    print(f"Imported and validated {ap.icao} -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
