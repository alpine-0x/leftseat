"""Unit tests for WGS84 geodesy, meteorological wind math, and KPAO airport graph."""

from __future__ import annotations

import math

import pytest

from leftseat.core.airport import Airport, NodeType, build_kpao_airport, load_airport
from leftseat.core.geo import (
    KT_TO_FPS,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    latlon_to_enu_m,
    project_onto_segment_m,
    wind_from_to_ne_fps,
    wind_ne_fps_to_from_kt,
)


def test_wgs84_enu_roundtrip_and_bearing_accuracy() -> None:
    ref_lat, ref_lon = 37.4611, -122.1150
    for e_in, n_in in [(0.0, 0.0), (1500.0, -2400.0), (-8000.0, 6500.0)]:
        lat, lon = enu_to_latlon(e_in, n_in, ref_lat, ref_lon)
        e_out, n_out = latlon_to_enu_m(lat, lon, ref_lat, ref_lon)
        assert abs(e_out - e_in) < 1e-4
        assert abs(n_out - n_in) < 1e-4
        assert abs(distance_m(ref_lat, ref_lon, lat, lon) - math.hypot(e_in, n_in)) < 1e-3

    # Bearing east = 90 deg, south = 180 deg, northwest = 315 deg
    lat_e, lon_e = enu_to_latlon(1000.0, 0.0, ref_lat, ref_lon)
    assert abs(bearing_deg(ref_lat, ref_lon, lat_e, lon_e) - 90.0) < 1e-3
    lat_nw, lon_nw = enu_to_latlon(-1000.0, 1000.0, ref_lat, ref_lon)
    assert abs(bearing_deg(ref_lat, ref_lon, lat_nw, lon_nw) - 315.0) < 1e-3


def test_meteorological_wind_sign_conventions_and_roundtrip() -> None:
    # Wind FROM 090 (East) at 10 kt blows air toward West (vn=0, ve=-10 kt)
    vn, ve = wind_from_to_ne_fps(90.0, 10.0)
    assert abs(vn) < 1e-6
    assert abs(ve - (-10.0 * KT_TO_FPS)) < 1e-6

    # Wind FROM 360 (North) at 12 kt blows air toward South (vn=-12 kt, ve=0)
    vn_n, ve_n = wind_from_to_ne_fps(0.0, 12.0)
    assert abs(vn_n - (-12.0 * KT_TO_FPS)) < 1e-6
    assert abs(ve_n) < 1e-6

    # Roundtrip across all quadrants
    for d in (0.0, 45.0, 135.0, 225.0, 324.0):
        vn, ve = wind_from_to_ne_fps(d, 14.5)
        d_out, spd_out = wind_ne_fps_to_from_kt(vn, ve)
        assert abs(heading_diff_deg(d, d_out)) < 1e-6
        assert abs(spd_out - 14.5) < 1e-6


def test_segment_projection_signed_cross_track() -> None:
    # Segment pointing North (0,0) -> (0,100): point at (+10, 40) is +10 m RIGHT
    along, cross, seg_len, hdg = project_onto_segment_m(10.0, 40.0, 0.0, 0.0, 0.0, 100.0)
    assert abs(along - 40.0) < 1e-6
    assert abs(cross - 10.0) < 1e-6
    assert abs(seg_len - 100.0) < 1e-6
    assert abs(hdg - 0.0) < 1e-6

    # Point at (-7, 40) is -7 m LEFT
    _, cross_l, _, _ = project_onto_segment_m(-7.0, 40.0, 0.0, 0.0, 0.0, 100.0)
    assert abs(cross_l - (-7.0)) < 1e-6


def test_kpao_airport_json_geometry_and_a_star_routing() -> None:
    kpao = load_airport("KPAO")
    assert kpao.icao == "KPAO"
    assert abs(kpao.elevation_ft - 4.0) < 1e-6
    assert abs(kpao.mag_variation_deg - 13.0) < 1e-6

    rwy, thr31, thr13 = kpao.get_runway_by_end("31")
    assert rwy.id == "31/13"
    assert abs(rwy.length_ft - 2443.0) < 1e-3
    assert abs(rwy.width_ft - 70.0) < 1e-3
    assert thr31.papi is not None and abs(thr31.papi.glidepath_deg - 3.0) < 1e-6
    assert abs(heading_diff_deg(thr31.heading_true_deg + 180.0, thr13.heading_true_deg)) < 1e-6

    # Thresholds match exact runway length
    d_rwy = distance_m(thr31.lat_deg, thr31.lon_deg, thr13.lat_deg, thr13.lon_deg)
    assert abs(d_rwy - rwy.length_m) < 0.05

    # Local frame checks
    a0, c0 = rwy.local_frame("31", thr31.lat_deg, thr31.lon_deg, kpao.ref_lat_deg, kpao.ref_lon_deg)
    a1, c1 = rwy.local_frame("31", thr13.lat_deg, thr13.lon_deg, kpao.ref_lat_deg, kpao.ref_lon_deg)
    assert abs(a0) < 0.05 and abs(c0) < 0.05
    assert abs(a1 - rwy.length_m) < 0.05 and abs(c1) < 0.05

    # JSON roundtrip preserves structure
    restored = Airport.from_json(kpao.to_json())
    assert restored.icao == "KPAO"
    assert set(restored.nodes.keys()) == set(kpao.nodes.keys())
    assert len(restored.edges) == len(kpao.edges)

    # A* routes avoid runway spine unless allow_runway=True
    p_runup = kpao.route_a_star("PARK_1", "RUNUP_31")
    assert p_runup[0].id == "PARK_1" and p_runup[-1].id == "RUNUP_31"
    assert p_runup[-1].node_type == NodeType.RUNUP_PAD
    assert all(n.id not in ("RWY_31_LINEUP", "RWY_EXIT_MID", "RWY_EXIT_END") for n in p_runup)

    p_hold = kpao.route_a_star("RUNUP_31", "HOLD_31")
    assert [n.id for n in p_hold] == ["RUNUP_31", "HOLD_31"]

    p_exit = kpao.route_a_star("RWY_EXIT_MID", "PARK_1")
    assert p_exit[0].id == "RWY_EXIT_MID" and p_exit[-1].id == "PARK_1"
    assert "HOLD_EXIT_MID" in [n.id for n in p_exit]

    with pytest.raises(KeyError):
        kpao.route_a_star("UNKNOWN_NODE", "PARK_1")
    with pytest.raises(KeyError):
        kpao.get_runway_by_end("99")
    assert build_kpao_airport().icao == "KPAO"
