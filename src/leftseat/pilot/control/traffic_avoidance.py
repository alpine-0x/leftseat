"""Zero-cheat Airborne (14 CFR § 91.113 3D CPA) & Ground Taxiway Traffic Avoidance.

Reads EXCLUSIVELY `EstimatedState`, `AvionicsSensorBus.adsb_targets`, and published `Airport`
taxiway graphs from `leftseat.core`. Zero access to `leftseat.sim` ground truth.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport, AirportNode
from leftseat.core.bus import AdsbTarget
from leftseat.core.geo import (
    KT_TO_MPS,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    project_onto_segment_m,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM
from leftseat.pilot.estimator import EstimatedState


@dataclass(frozen=True, slots=True)
class TrafficCpaAssessment:
    """Closed-form 3D ENU Closest Point of Approach (CPA) & FAR 91.113 classification."""

    icao_hex: str
    callsign: str
    range_nm: float
    vert_sep_ft: float
    t_cpa_s: float
    d_h_cpa_nm: float
    d_v_cpa_ft: float
    rel_bearing_deg: float  # -180..+180 (+ right of nose)
    track_diff_deg: float   # -180..+180 (target track - own track)
    range_rate_mps: float   # negative = closing
    geometry: str           # "HEAD_ON" | "CROSSING_FROM_RIGHT" | "CROSSING_FROM_LEFT" | "OVERTAKING" | "NONE"
    threat_level: str       # "NONE" | "PROXIMITY" | "TA" | "RA"


def compute_traffic_cpa(
    own_lat_deg: float,
    own_lon_deg: float,
    own_alt_msl_ft: float,
    own_gs_kt: float,
    own_track_deg: float,
    own_vs_fpm: float,
    target: AdsbTarget,
) -> TrafficCpaAssessment:
    """Compute exact 3D ENU CPA and FAR 91.113 encounter geometry against one `AdsbTarget`."""
    re, rn = latlon_to_enu_m(target.lat_deg, target.lon_deg, own_lat_deg, own_lon_deg)
    range_m = math.hypot(re, rn)
    range_nm = range_m / M_PER_NM
    rz_ft = target.alt_msl_ft - own_alt_msl_ft
    vert_sep_ft = abs(rz_ft)

    own_ue, own_un = heading_to_unit_en(own_track_deg)
    own_ve = own_gs_kt * KT_TO_MPS * own_ue
    own_vn = own_gs_kt * KT_TO_MPS * own_un

    tgt_ue, tgt_un = heading_to_unit_en(target.track_deg)
    tgt_ve = target.groundspeed_kt * KT_TO_MPS * tgt_ue
    tgt_vn = target.groundspeed_kt * KT_TO_MPS * tgt_un

    v_re = tgt_ve - own_ve
    v_rn = tgt_vn - own_vn
    v_rel2 = v_re * v_re + v_rn * v_rn

    t_cpa_s = max(0.0, min(120.0, -(re * v_re + rn * v_rn) / (v_rel2 + 1e-6)))
    cpa_e = re + t_cpa_s * v_re
    cpa_n = rn + t_cpa_s * v_rn
    d_h_cpa_nm = math.hypot(cpa_e, cpa_n) / M_PER_NM

    v_rz_fps = (target.vertical_rate_fpm - own_vs_fpm) / 60.0
    d_v_cpa_ft = abs(rz_ft + t_cpa_s * v_rz_fps)
    range_rate_mps = (re * v_re + rn * v_rn) / max(range_m, 1.0)

    brg_to_tgt = wrap_360(math.degrees(math.atan2(re, rn))) if range_m > 1.0 else own_track_deg
    rel_bearing_deg = heading_diff_deg(brg_to_tgt, own_track_deg)
    track_diff_deg = heading_diff_deg(target.track_deg, own_track_deg)

    # 14 CFR § 91.113 encounter geometry classification
    geometry = "NONE"
    if abs(abs(track_diff_deg) - 180.0) <= 28.0 and abs(rel_bearing_deg) <= 35.0:
        geometry = "HEAD_ON"
    elif (
        abs(track_diff_deg) <= 60.0
        and abs(rel_bearing_deg) <= 45.0
        and own_gs_kt > (target.groundspeed_kt + 3.0)
    ):
        geometry = "OVERTAKING"
    elif 15.0 < rel_bearing_deg <= 125.0:
        geometry = "CROSSING_FROM_RIGHT"
    elif -125.0 <= rel_bearing_deg < -15.0:
        geometry = "CROSSING_FROM_LEFT"

    # Threat level classification (TCAS-inspired TA / RA thresholds for GA speeds)
    threat_level = "NONE"
    if target.on_ground:
        if range_m < 35.0:
            threat_level = "RA"
        elif range_m < 85.0:
            threat_level = "TA"
        elif range_m < 250.0:
            threat_level = "PROXIMITY"
    else:
        if (
            (t_cpa_s <= 48.0 and d_h_cpa_nm < 0.65 and d_v_cpa_ft < 450.0 and range_nm < 4.5)
            or (range_nm < 0.60 and vert_sep_ft < 400.0)
        ):
            threat_level = "RA"
        elif (
            (t_cpa_s <= 85.0 and d_h_cpa_nm < 1.10 and d_v_cpa_ft < 700.0 and range_nm < 6.5)
            or (range_nm < 1.25 and vert_sep_ft < 650.0)
        ):
            threat_level = "TA"
        elif range_nm < 4.0 and vert_sep_ft < 1200.0:
            threat_level = "PROXIMITY"

    return TrafficCpaAssessment(
        icao_hex=target.icao_hex,
        callsign=target.callsign,
        range_nm=range_nm,
        vert_sep_ft=vert_sep_ft,
        t_cpa_s=t_cpa_s,
        d_h_cpa_nm=d_h_cpa_nm,
        d_v_cpa_ft=d_v_cpa_ft,
        rel_bearing_deg=rel_bearing_deg,
        track_diff_deg=track_diff_deg,
        range_rate_mps=range_rate_mps,
        geometry=geometry,
        threat_level=threat_level,
    )


@dataclass(frozen=True, slots=True)
class Far91113AvoidanceCommand:
    """Output of `Far91113TrafficSupervisor` for 60 Hz lateral/vertical preemption."""

    active: bool
    alert_level: str  # "NONE" | "PROXIMITY" | "TA" | "RA"
    threat_callsign: str
    geometry: str
    cpa_nm: float | None
    cpa_time_s: float | None
    avoid_heading_true_deg: float | None
    avoid_alt_offset_ft: float


_THREAT_RANK = {"NONE": 0, "PROXIMITY": 1, "TA": 2, "RA": 3}


class Far91113TrafficSupervisor:
    """60 Hz zero-cheat airborne collision avoidance implementing 14 CFR § 91.113."""

    CLEAR_HYSTERESIS_S = 3.0

    def __init__(self) -> None:
        self._active: bool = False
        self._threat_icao: str = ""
        self._threat_callsign: str = ""
        self._geometry: str = "NONE"
        self._avoid_heading_true_deg: float | None = None
        self._avoid_alt_offset_ft: float = 0.0
        self._clear_since_s: float | None = None

    def reset(self) -> None:
        self._active = False
        self._threat_icao = ""
        self._threat_callsign = ""
        self._geometry = "NONE"
        self._avoid_heading_true_deg = None
        self._avoid_alt_offset_ft = 0.0
        self._clear_since_s = None

    @property
    def active(self) -> bool:
        return self._active

    def step(
        self,
        est: EstimatedState,
        adsb_targets: tuple[AdsbTarget, ...],
        nominal_track_deg: float | None = None,
        min_agl_ft: float = 450.0,
    ) -> Far91113AvoidanceCommand:
        """Evaluate all airborne ADS-B targets and return FAR 91.113 avoidance guidance."""
        if est.weight_on_wheels or est.wheel_agl_ft < min_agl_ft or not adsb_targets:
            self.reset()
            return Far91113AvoidanceCommand(
                active=False,
                alert_level="NONE",
                threat_callsign="",
                geometry="NONE",
                cpa_nm=None,
                cpa_time_s=None,
                avoid_heading_true_deg=None,
                avoid_alt_offset_ft=0.0,
            )

        own_track = est.track_true_deg if est.groundspeed_kt >= 15.0 else est.heading_true_deg
        ref_track = nominal_track_deg if nominal_track_deg is not None else own_track

        assessments: list[TrafficCpaAssessment] = []
        own_lat = est.lat_deg
        own_lon = est.lon_deg
        for tgt in adsb_targets:
            if tgt.on_ground:
                continue
            # Fast bounding-box reject (> ~9.5 nm) before full 3D ENU CPA math
            if abs(tgt.lat_deg - own_lat) > 0.16 or abs(tgt.lon_deg - own_lon) > 0.20:
                continue
            a = compute_traffic_cpa(
                own_lat,
                own_lon,
                est.alt_msl_ft,
                est.groundspeed_kt,
                own_track,
                est.vsi_fpm,
                tgt,
            )
            if a.range_nm <= 8.0:
                assessments.append(a)

        if not assessments:
            self.reset()
            return Far91113AvoidanceCommand(
                active=False,
                alert_level="NONE",
                threat_callsign="",
                geometry="NONE",
                cpa_nm=None,
                cpa_time_s=None,
                avoid_heading_true_deg=None,
                avoid_alt_offset_ft=0.0,
            )

        # Order assessments strictly by urgency (RA > TA > PROXIMITY > NONE, earliest CPA, tightest CPA)
        assessments.sort(
            key=lambda a: (-_THREAT_RANK[a.threat_level], a.t_cpa_s, a.d_h_cpa_nm, a.range_nm)
        )
        worst = assessments[0]

        # Check if an avoidance trigger fires on the highest-priority threat
        trigger_cand: tuple[TrafficCpaAssessment, float, float, str] | None = None
        for a in assessments:
            # Skip non-closing far traffic unless already inside RA bubble
            if a.range_rate_mps > 2.0 and a.range_nm >= 0.70:
                continue
            if a.geometry == "HEAD_ON" and a.t_cpa_s <= 60.0 and a.d_h_cpa_nm < 0.85 and a.d_v_cpa_ft < 550.0:
                trigger_cand = (a, 38.0, 0.0, "HEAD_ON")
                break
            if (
                a.geometry == "CROSSING_FROM_RIGHT"
                and a.t_cpa_s <= 65.0
                and a.d_h_cpa_nm < 0.85
                and a.d_v_cpa_ft < 550.0
            ):
                trigger_cand = (a, 42.0, 200.0, "CROSSING_FROM_RIGHT")
                break
            if (
                a.geometry == "OVERTAKING"
                and a.t_cpa_s <= 65.0
                and a.d_h_cpa_nm < 0.70
                and a.d_v_cpa_ft < 500.0
            ):
                trigger_cand = (a, 32.0, 0.0, "OVERTAKING")
                break
            if (
                a.geometry == "CROSSING_FROM_LEFT"
                and a.t_cpa_s <= 32.0
                and a.d_h_cpa_nm < 0.55
                and a.d_v_cpa_ft < 450.0
            ):
                trigger_cand = (a, 42.0, 250.0, "BLUNDER_RA")
                break
            if a.threat_level == "RA" and a.range_nm < 0.65 and a.vert_sep_ft < 400.0:
                trigger_cand = (a, 40.0, 250.0, "BLUNDER_RA")
                break

        if not self._active:
            if trigger_cand is not None:
                a, offset_deg, alt_off, geom = trigger_cand
                self._active = True
                self._threat_icao = a.icao_hex
                self._threat_callsign = a.callsign
                self._geometry = geom
                self._avoid_heading_true_deg = wrap_360(ref_track + offset_deg)
                self._avoid_alt_offset_ft = alt_off
                self._clear_since_s = None
        else:
            # Track the latched threat (or switch if a brand-new closer / higher-urgency RA appears)
            tracked = next((a for a in assessments if a.icao_hex == self._threat_icao), None)
            if (
                trigger_cand is not None
                and trigger_cand[0].icao_hex != self._threat_icao
                and trigger_cand[0].threat_level == "RA"
                and (
                    tracked is None
                    or _THREAT_RANK[trigger_cand[0].threat_level] > _THREAT_RANK[tracked.threat_level]
                    or trigger_cand[0].t_cpa_s + 3.0 < tracked.t_cpa_s
                    or trigger_cand[0].range_nm < tracked.range_nm
                )
            ):
                a, offset_deg, alt_off, geom = trigger_cand
                self._threat_icao = a.icao_hex
                self._threat_callsign = a.callsign
                self._geometry = geom
                self._avoid_heading_true_deg = wrap_360(ref_track + offset_deg)
                self._avoid_alt_offset_ft = alt_off
                self._clear_since_s = None
                tracked = a

            # Evaluate post-CPA divergence hysteresis (3.0 s) before resuming own navigation.
            # NEVER clear an active closing threat simply because range_nm >= 1.35 nm!
            is_clear = False
            if tracked is None:
                is_clear = True
            elif self._geometry == "OVERTAKING":
                # Do not cut back in front of an overtaken aircraft until well abeam/ahead or clear
                is_clear = (
                    (abs(tracked.rel_bearing_deg) > 105.0 and tracked.range_nm >= 0.35)
                    or (tracked.range_rate_mps > 0.5 and tracked.range_nm >= 0.85)
                    or tracked.vert_sep_ft >= 650.0
                )
            else:
                is_clear = (
                    (tracked.range_rate_mps > 0.5 and (tracked.range_nm >= 0.75 or tracked.vert_sep_ft >= 600.0))
                    or (abs(tracked.rel_bearing_deg) > 100.0 and tracked.range_nm >= 0.65)
                    or tracked.vert_sep_ft >= 650.0
                    or (tracked.range_rate_mps >= -1.0 and tracked.range_nm >= 1.60)
                    or tracked.range_nm >= 4.8
                )

            if is_clear:
                if self._clear_since_s is None:
                    self._clear_since_s = est.sim_time_s
                elif (est.sim_time_s - self._clear_since_s) >= self.CLEAR_HYSTERESIS_S:
                    self.reset()
            else:
                self._clear_since_s = None
                # If still actively closing within 0.60 nm, widen offset slightly for extra margin
                if tracked is not None and tracked.range_nm < 0.65 and tracked.d_h_cpa_nm < 0.45:
                    self._avoid_heading_true_deg = wrap_360(ref_track + 48.0)
                    if self._avoid_alt_offset_ft < 200.0:
                        self._avoid_alt_offset_ft = 200.0

        active_alert = worst.threat_level
        if self._active and _THREAT_RANK[active_alert] < _THREAT_RANK["TA"]:
            active_alert = "TA"

        return Far91113AvoidanceCommand(
            active=self._active,
            alert_level=active_alert,
            threat_callsign=self._threat_callsign if self._active else (worst.callsign if worst.threat_level != "NONE" else ""),
            geometry=self._geometry if self._active else worst.geometry,
            cpa_nm=worst.d_h_cpa_nm if worst.threat_level != "NONE" else None,
            cpa_time_s=worst.t_cpa_s if worst.threat_level != "NONE" else None,
            avoid_heading_true_deg=self._avoid_heading_true_deg if self._active else None,
            avoid_alt_offset_ft=self._avoid_alt_offset_ft if self._active else 0.0,
        )


@dataclass(frozen=True, slots=True)
class GroundTrafficYieldAdvice:
    """Output of `GroundTrafficYieldAdvisor` for 60 Hz Stanley taxiway speed capping & rerouting."""

    yield_active: bool
    speed_cap_kt: float | None  # None = unconstrained, 0.0 = full hold stop
    reason: str                 # "CLEAR" | "QUEUE_FOLLOW" | "CROSSING_HOLD_SHORT" | "HEAD_ON_BLOCKER"
    threat_callsign: str
    separation_m: float | None
    head_on_blocked_edge: str   # e.g. "A" when opposing traffic blocks Taxiway Alpha


class GroundTrafficYieldAdvisor:
    """60 Hz zero-cheat surface taxiway conflict detector & progressive yield advisor."""

    QUEUE_STOP_M = 24.0
    QUEUE_RESUME_M = 29.0
    QUEUE_SLOW_M = 52.0
    CROSSING_HOLD_M = 18.0
    CROSSING_RESUME_M = 25.0
    LOOKAHEAD_M = 250.0

    def __init__(self) -> None:
        self._holding_queue = False
        self._holding_crossing = False

    def reset(self) -> None:
        self._holding_queue = False
        self._holding_crossing = False

    def step(
        self,
        airport: Airport,
        est: EstimatedState,
        route_nodes: list[AirportNode],
        active_seg_idx: int,
        adsb_targets: tuple[AdsbTarget, ...],
    ) -> GroundTrafficYieldAdvice:
        """Project surface ADS-B traffic onto `route_nodes` and return speed cap / reroute advice."""
        if not adsb_targets or len(route_nodes) < 2:
            self.reset()
            return GroundTrafficYieldAdvice(False, None, "CLEAR", "", None, "")

        pts = [
            airport.node_enu(n.id) if n.id in airport.nodes else airport.latlon_to_enu(n.lat_deg, n.lon_deg)
            for n in route_nodes
        ]
        seg_idx = max(0, min(active_seg_idx, len(pts) - 2))
        own_e, own_n = airport.latlon_to_enu(est.lat_deg, est.lon_deg)
        e1, n1 = pts[seg_idx]
        e2, n2 = pts[seg_idx + 1]
        own_along_cur, _, cur_seg_len, cur_seg_hdg = project_onto_segment_m(own_e, own_n, e1, n1, e2, n2)

        # Build lookahead segments starting from current aircraft projection up to LOOKAHEAD_M
        lookahead_segs: list[tuple[float, float, float, float, float, float, str]] = []
        # tuple: (e1, n1, e2, n2, cum_start_m, seg_len, edge_name)
        rem_cur = max(0.0, cur_seg_len - own_along_cur)
        cur_edge = airport.edge_between(route_nodes[seg_idx].id, route_nodes[seg_idx + 1].id)
        cur_ename = cur_edge.name.strip().upper() if cur_edge is not None else ""
        # Start from aircraft's projection point on current segment
        if cur_seg_len > 1e-3:
            frac0 = max(0.0, min(1.0, own_along_cur / cur_seg_len))
            se = e1 + frac0 * (e2 - e1)
            sn = n1 + frac0 * (n2 - n1)
        else:
            se, sn = own_e, own_n
        lookahead_segs.append((se, sn, e2, n2, 0.0, rem_cur, cur_ename))
        cum = rem_cur
        for i in range(seg_idx + 1, len(pts) - 1):
            if cum >= self.LOOKAHEAD_M:
                break
            pe1, pn1 = pts[i]
            pe2, pn2 = pts[i + 1]
            slen = math.hypot(pe2 - pe1, pn2 - pn1)
            edge = airport.edge_between(route_nodes[i].id, route_nodes[i + 1].id)
            ename = edge.name.strip().upper() if edge is not None else ""
            lookahead_segs.append((pe1, pn1, pe2, pn2, cum, slen, ename))
            cum += slen

        best_cap: float | None = None
        best_reason = "CLEAR"
        best_callsign = ""
        best_sep: float | None = None
        blocked_edge = ""
        any_queue_hold = False
        any_cross_hold = False

        own_ue, own_un = heading_to_unit_en(est.heading_true_deg)
        own_ve = est.groundspeed_kt * KT_TO_MPS * own_ue
        own_vn = est.groundspeed_kt * KT_TO_MPS * own_un

        for tgt in adsb_targets:
            if (not tgt.on_ground) and (tgt.alt_msl_ft - airport.elevation_ft) >= 45.0:
                continue
            te, tn = airport.latlon_to_enu(tgt.lat_deg, tgt.lon_deg)
            direct_d = math.hypot(te - own_e, tn - own_n)
            if direct_d > 270.0:
                continue

            # Find closest projection of target onto our upcoming lookahead polyline
            min_lat_off = float("inf")
            proj_ahead_m = -1.0
            proj_seg_hdg = cur_seg_hdg
            proj_edge_name = ""
            for s_e1, s_n1, s_e2, s_n2, c_start, s_len, e_name in lookahead_segs:
                if s_len < 0.5:
                    continue
                al, cr, _, s_hdg = project_onto_segment_m(te, tn, s_e1, s_n1, s_e2, s_n2)
                if -4.0 <= al <= s_len + 4.0:
                    abs_cr = abs(cr)
                    if abs_cr < min_lat_off:
                        min_lat_off = abs_cr
                        proj_ahead_m = c_start + max(0.0, min(s_len, al))
                        proj_seg_hdg = s_hdg
                        proj_edge_name = e_name

            if proj_ahead_m < 0.0:
                continue

            rel_hdg = abs(heading_diff_deg(tgt.track_deg, proj_seg_hdg))

            # Case 1: Target is directly on our taxiway path ahead (lateral offset <= 14 m)
            if min_lat_off <= 14.0 and 0.5 <= proj_ahead_m <= self.LOOKAHEAD_M:
                # Head-on opposing blocker on a named taxiway spine
                is_opposing = rel_hdg >= 120.0
                if is_opposing:
                    # Identify the edge the INTRUDER actually occupies (not a crossover we're peeling onto!)
                    d_ne, ne = airport.nearest_taxiway_distance_m(tgt.lat_deg, tgt.lon_deg, include_runway=False)
                    cand_edge = ne.name.strip().upper() if (ne is not None and d_ne <= 14.0) else proj_edge_name
                    if not cand_edge or cand_edge == "RAMP":
                        cand_edge = proj_edge_name
                    blocked_edge = cand_edge if (cand_edge and cand_edge != "RAMP" and not cand_edge.startswith("RWY")) else ""
                    best_cap = 0.0 if direct_d <= 65.0 else 3.0
                    best_reason = "HEAD_ON_BLOCKER"
                    best_callsign = tgt.callsign
                    best_sep = direct_d
                    break

                # Same-direction queue / lead aircraft following
                if rel_hdg <= 70.0:
                    stop_thresh = self.QUEUE_RESUME_M if self._holding_queue else self.QUEUE_STOP_M
                    if direct_d <= stop_thresh or proj_ahead_m <= stop_thresh:
                        any_queue_hold = True
                        cap = 0.0
                    elif direct_d <= self.QUEUE_SLOW_M:
                        cap = max(1.5, min(6.2, (direct_d - self.QUEUE_STOP_M) * 0.24))
                    else:
                        cap = None
                    if cap is not None and (best_cap is None or cap < best_cap):
                        best_cap = cap
                        best_reason = "QUEUE_FOLLOW"
                        best_callsign = tgt.callsign
                        best_sep = direct_d
                    continue

            # Case 2: Crossing intersection conflict (off centerline, moving across our path)
            if 10.0 < min_lat_off <= 48.0 and 50.0 < rel_hdg < 135.0 and tgt.groundspeed_kt >= 0.8:
                t_ue, t_un = heading_to_unit_en(tgt.track_deg)
                t_ve = tgt.groundspeed_kt * KT_TO_MPS * t_ue
                t_vn = tgt.groundspeed_kt * KT_TO_MPS * t_un
                de, dn = te - own_e, tn - own_n
                vre, vrn = t_ve - own_ve, t_vn - own_vn
                v2 = vre * vre + vrn * vrn
                t_cpa = max(0.0, min(18.0, -(de * vre + dn * vrn) / (v2 + 1e-6)))
                d_cpa = math.hypot(de + t_cpa * vre, dn + t_cpa * vrn)
                # Also check if target is approaching our projected crossing point
                if d_cpa < 22.0 or (min_lat_off <= 30.0 and proj_ahead_m <= 32.0):
                    hold_thresh = self.CROSSING_RESUME_M if self._holding_crossing else (self.CROSSING_HOLD_M + 4.0)
                    if proj_ahead_m <= hold_thresh:
                        any_cross_hold = True
                        cap = 0.0
                    elif proj_ahead_m <= 45.0:
                        cap = max(1.6, (proj_ahead_m - self.CROSSING_HOLD_M) * 0.22)
                    else:
                        cap = None
                    if cap is not None and (best_cap is None or cap < best_cap):
                        best_cap = cap
                        best_reason = "CROSSING_HOLD_SHORT"
                        best_callsign = tgt.callsign
                        best_sep = direct_d

        self._holding_queue = any_queue_hold
        self._holding_crossing = any_cross_hold
        return GroundTrafficYieldAdvice(
            yield_active=(best_cap is not None),
            speed_cap_kt=best_cap,
            reason=best_reason,
            threat_callsign=best_callsign,
            separation_m=best_sep,
            head_on_blocked_edge=blocked_edge,
        )
