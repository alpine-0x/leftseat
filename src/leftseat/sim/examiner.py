"""Independent FAA Checkride & C172P POH Examiner (Ground-Truth Referee).

Sits exclusively on simulator ground truth (`SimTruthState`, `CockpitActuatorBus`,
and published `Airport` geometry). Never imported by `pilot/`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from leftseat.core.airspace import AirspaceCatalog, AirspaceClass
from leftseat.core.airport import Airport
from leftseat.core.bus import CockpitActuatorBus, MagnetoPosition
from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    distance_m,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
)
from leftseat.core.nav import M_PER_NM
from leftseat.core.obstacles import ObstacleCatalog, VerticalObstacle
from leftseat.core.terrain import TerrainGrid
from leftseat.core.weight_balance import (
    AFT_CG_LIMIT_NORMAL_IN,
    MAX_BAGGAGE_LBS,
    MAX_GROSS_NORMAL_LBS,
    forward_cg_limit_in,
)
from leftseat.sim.atc_traffic import AtcEngine
from leftseat.sim.truth import SimTruthState


@dataclass(frozen=True, slots=True)
class CheckrideViolation:
    """Single POH or FAA ACS tolerance violation."""

    code: str
    severity: str  # "FAIL" or "WARNING"
    sim_time_s: float
    message: str
    measured: float = 0.0
    limit: float = 0.0


@dataclass(slots=True)
class TouchdownRecord:
    """Ground-truth kinematics at main-gear touchdown."""

    sim_time_s: float
    runway_end_id: str
    along_m: float
    cross_m: float
    sink_rate_fpm: float
    crab_deg: float
    ias_kt: float
    groundspeed_kt: float
    pitch_deg: float
    roll_deg: float


@dataclass(slots=True)
class CheckrideMetrics:
    """Summary precision & envelope metrics collected across the flight."""

    duration_s: float = 0.0
    max_ias_kt: float = 0.0
    max_flaps10_ias_kt: float = 0.0
    max_flaps30_ias_kt: float = 0.0
    max_load_factor_g: float = 1.0
    min_load_factor_g: float = 1.0
    max_alpha_airborne_deg: float = 0.0
    max_alt_agl_ft: float = 0.0

    # Systems & checklists
    avionics_on_during_crank_events: int = 0
    oil_pressure_time_s: float | None = None
    runup_mag_right_checked: bool = False
    runup_mag_left_checked: bool = False
    runup_carb_heat_checked: bool = False
    carb_heat_used_on_approach: bool = False
    max_density_alt_ft: float = 0.0
    high_da_mixture_leaned: bool = False
    min_flight_mixture: float = 1.0
    min_enroute_agl_ft: float = 99999.0
    min_obstacle_clearance_ft: float = 99999.0
    airspace_bust_count: int = 0
    min_restricted_clearance_m: float = 999999.0
    max_airframe_ice_fraction: float = 0.0
    max_gross_weight_lbs: float = 1920.0
    final_fuel_imbalance_gal: float = 0.0
    wb_within_envelope: bool = True

    # Phase 11: Multi-sector TRACON & traffic separation metrics
    min_airborne_traffic_sep_nm: float = 999.0
    min_ground_traffic_sep_m: float = 9999.0
    atc_handoffs_completed: int = 0

    # Ground taxi metrics
    taxi_max_straight_kt: float = 0.0
    taxi_max_turn_kt: float = 0.0
    taxi_centerline_rms_m: float = 0.0
    taxi_centerline_max_m: float = 0.0
    taxi_samples: int = 0

    # Cruise / pattern level metrics
    cruise_max_alt_err_ft: float = 0.0
    cruise_max_ias_err_kt: float = 0.0
    cruise_max_hdg_err_deg: float = 0.0
    cruise_samples: int = 0

    # Landing & rollout metrics
    touchdowns: list[TouchdownRecord] = field(default_factory=list)
    max_rollout_cross_m: float = 0.0

    # Gate-to-gate milestones
    started_cold_and_dark: bool = False
    engine_started: bool = False
    took_off: bool = False
    landed_on_runway: bool = False
    exited_runway: bool = False
    returned_to_parking: bool = False
    shutdown_secured: bool = False


@dataclass(slots=True)
class CheckrideReport:
    """Final FAA Checkride & POH Report Card."""

    passed: bool
    score: float
    violations: list[CheckrideViolation]
    metrics: CheckrideMetrics

    def summary(self) -> str:
        lines = [
            f"Checkride {'PASS' if self.passed else 'FAIL'} (score={self.score:.1f}/100)",
            f"  Duration: {self.metrics.duration_s:.1f}s | MaxIAS: {self.metrics.max_ias_kt:.1f}kt | "
            f"G: [{self.metrics.min_load_factor_g:.2f}, {self.metrics.max_load_factor_g:.2f}]",
            f"  Taxi: straight_max={self.metrics.taxi_max_straight_kt:.1f}kt, "
            f"turn_max={self.metrics.taxi_max_turn_kt:.1f}kt, "
            f"cl_rms={self.metrics.taxi_centerline_rms_m:.2f}m, cl_max={self.metrics.taxi_centerline_max_m:.2f}m",
        ]
        if self.metrics.touchdowns:
            td = self.metrics.touchdowns[0]
            lines.append(
                f"  Touchdown RWY {td.runway_end_id}: along={td.along_m:.1f}m, "
                f"cross={td.cross_m:+.2f}m, sink={td.sink_rate_fpm:.1f}fpm, crab={td.crab_deg:.2f}deg"
            )
        if self.violations:
            lines.append(f"  Violations ({len(self.violations)}):")
            for v in self.violations:
                lines.append(f"    [{v.severity}] {v.code} @ t={v.sim_time_s:.1f}s: {v.message}")
        return "\n".join(lines)


class CheckrideExaminer:
    """Real-time ground-truth auditor enforcing C172P POH & FAA ACS tolerances."""

    # C172P POH Airframe Limitations
    VNE_KIAS = 158.0
    VFE_10_KIAS = 110.0
    VFE_30_KIAS = 85.0
    MAX_LOAD_G = 3.80
    MIN_LOAD_G = -1.52
    STALL_ALPHA_DEG = 16.0

    # FAA ACS & Precision Tolerances
    MAX_TAXI_STRAIGHT_KT = 12.0
    MAX_TAXI_TURN_KT = 6.0
    MAX_TAXI_CENTERLINE_RMS_M = 1.5
    MAX_CRUISE_ALT_ERR_FT = 100.0
    MAX_CRUISE_IAS_ERR_KT = 10.0
    MAX_CRUISE_HDG_ERR_DEG = 10.0
    MAX_TOUCHDOWN_SINK_FPM = 250.0
    MAX_TOUCHDOWN_CROSS_M = 3.0
    MAX_TOUCHDOWN_CRAB_DEG = 3.0
    OIL_PRESS_TIMEOUT_S = 30.0

    def __init__(
        self,
        airport: Airport,
        target_runway_id: str = "31",
        parking_node_id: str = "PARK_1",
        cruise_alt_msl_ft: float | None = None,
        cruise_ias_kt: float | None = None,
        cruise_heading_true_deg: float | None = None,
        require_gate_to_gate: bool = True,
        destination_airport: Airport | None = None,
        destination_runway_id: str | None = None,
        destination_parking_id: str | None = None,
        require_high_da_leaning: bool = True,
        emergency_mode: bool = False,
        alternate_airports: dict[str, Airport] | None = None,
        terrain: TerrainGrid | None = None,
        obstacles: ObstacleCatalog | tuple[VerticalObstacle, ...] | None = None,
        ignore_initial_stall_s: float = 0.0,
        airspace: AirspaceCatalog | None = None,
        atc: AtcEngine | None = None,
        enforce_airspace: bool = False,
        allow_fuel_imbalance: bool = False,
    ) -> None:
        self.airport = airport
        self.dest_airport = destination_airport or airport
        self.target_runway_id = destination_runway_id or target_runway_id
        self.parking_node_id = destination_parking_id or parking_node_id
        self.runway, self.rwy_thr, self.rwy_opp = self.dest_airport.get_runway_by_end(
            self.target_runway_id
        )
        self.cruise_alt_msl_ft = cruise_alt_msl_ft
        self.cruise_ias_kt = cruise_ias_kt
        self.cruise_heading_true_deg = cruise_heading_true_deg
        self.require_gate_to_gate = require_gate_to_gate
        self.require_high_da_leaning = require_high_da_leaning
        self.emergency_mode = emergency_mode
        self.alternate_airports = dict(alternate_airports) if alternate_airports else {}
        self.terrain = terrain
        if isinstance(obstacles, ObstacleCatalog):
            self._obstacle_catalog: ObstacleCatalog | None = obstacles
        elif obstacles is not None:
            self._obstacle_catalog = ObstacleCatalog(tuple(obstacles))
        elif terrain is not None and terrain.obstacle_catalog is not None:
            self._obstacle_catalog = terrain.obstacle_catalog
        else:
            self._obstacle_catalog = None
        self.ignore_initial_stall_s = max(0.0, float(ignore_initial_stall_s))
        self.airspace = airspace
        self.atc = atc
        self.enforce_airspace = bool(enforce_airspace)
        self.allow_fuel_imbalance = bool(allow_fuel_imbalance)
        self._severe_ice_s = 0.0
        self._taxi_route_dev_s = 0.0

        self.metrics = CheckrideMetrics()
        self._violations: list[CheckrideViolation] = []
        self._recorded_codes: set[str] = set()

        self._initialized = False
        self._prev_wow = True
        self._prev_vs_fpm = 0.0
        self._airborne_time_s = 0.0
        self._engine_first_run_t: float | None = None
        self._taxi_sq_err_sum = 0.0
        self._turn_sustained_s = 0.0
        self._cruise_entered_t: float | None = None
        self._stall_sustained_s = 0.0
        self._high_da_duration_s = 0.0
        self._last_truth: SimTruthState | None = None
        self._last_actuators: CockpitActuatorBus | None = None

        # Precompute destination runway threshold ENU & unit basis vectors for fast auditing
        self._thr_e, self._thr_n = self.dest_airport.latlon_to_enu(
            self.rwy_thr.lat_deg, self.rwy_thr.lon_deg
        )
        self._rwy_ue, self._rwy_un = heading_to_unit_en(self.rwy_thr.heading_true_deg)
        self._rwy_re, self._rwy_rn = self._rwy_un, -self._rwy_ue

    def _is_on_any_airport_surface(self, lat_deg: float, lon_deg: float) -> bool:
        """Return True if `(lat_deg, lon_deg)` lies on any published runway or taxiway surface."""
        checked: set[str] = set()
        candidates = [self.dest_airport, self.airport, *self.alternate_airports.values()]
        for ap in candidates:
            if ap.icao in checked:
                continue
            checked.add(ap.icao)
            if distance_m(lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg) > 6500.0:
                continue
            for rwy in ap.runways.values():
                al_m, cr_m = rwy.local_frame(
                    rwy.end_a.id, lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg
                )
                if -40.0 <= al_m <= (rwy.length_m + 40.0) and abs(cr_m) <= (rwy.width_m * 0.5 + 18.0):
                    return True
            twy_dist_m, _ = ap.nearest_taxiway_distance_m(lat_deg, lon_deg, include_runway=True)
            if twy_dist_m <= 22.0:
                return True
        return False

    def _is_on_emergency_field(self, lat_deg: float, lon_deg: float) -> bool:
        """Return True if `(lat_deg, lon_deg)` lies inside any surveyed emergency landing field."""
        if self.terrain is None or not self.terrain.emergency_fields:
            return False
        for ef in self.terrain.emergency_fields:
            d_m = distance_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg)
            half_len_m = 0.5 * ef.length_ft * M_PER_FT + 120.0
            if d_m > half_len_m + 150.0:
                continue
            e_ef, n_ef = latlon_to_enu_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg)
            ue, un = heading_to_unit_en(ef.heading_true_deg)
            re, rn = un, -ue
            al = abs(e_ef * ue + n_ef * un)
            cr = abs(e_ef * re + n_ef * rn)
            if al <= half_len_m and cr <= (0.5 * ef.width_ft * M_PER_FT + 60.0):
                return True
        return False

    def _add_violation(
        self,
        code: str,
        severity: str,
        sim_time_s: float,
        message: str,
        measured: float = 0.0,
        limit: float = 0.0,
        once: bool = True,
    ) -> None:
        if once and code in self._recorded_codes:
            return
        self._recorded_codes.add(code)
        self._violations.append(
            CheckrideViolation(
                code=code,
                severity=severity,
                sim_time_s=sim_time_s,
                message=message,
                measured=measured,
                limit=limit,
            )
        )

    def update(
        self,
        truth: SimTruthState,
        actuators: CockpitActuatorBus,
        dt: float,
        pilot_phase: str = "",
    ) -> None:
        """Audit one ground-truth step."""
        t = truth.sim_time_s
        m = self.metrics
        m.duration_s = t
        self._last_truth = truth
        self._last_actuators = actuators

        if not self._initialized:
            self._initialized = True
            self._prev_wow = truth.weight_on_wheels
            self._prev_vs_fpm = truth.vertical_speed_fpm
            if not truth.engine_running and truth.weight_on_wheels and truth.groundspeed_kt < 0.5:
                m.started_cold_and_dark = True

        # 1. POH Airspeed & Flap Envelope (unconditional)
        ias = truth.ias_true_kt
        m.max_ias_kt = max(m.max_ias_kt, ias)
        if ias > self.VNE_KIAS:
            self._add_violation(
                "VNE_EXCEEDED",
                "FAIL",
                t,
                f"Airspeed {ias:.1f} KIAS exceeded Vne ({self.VNE_KIAS:.0f} KIAS)",
                ias,
                self.VNE_KIAS,
            )

        if truth.flaps_deg > 12.0:
            m.max_flaps30_ias_kt = max(m.max_flaps30_ias_kt, ias)
            if ias > self.VFE_30_KIAS:
                self._add_violation(
                    "VFE_30_EXCEEDED",
                    "FAIL",
                    t,
                    f"Airspeed {ias:.1f} KIAS exceeded Vfe(20-30 deg) ({self.VFE_30_KIAS:.0f} KIAS) at flaps={truth.flaps_deg:.1f} deg",
                    ias,
                    self.VFE_30_KIAS,
                )
        elif truth.flaps_deg > 2.0:
            m.max_flaps10_ias_kt = max(m.max_flaps10_ias_kt, ias)
            if ias > self.VFE_10_KIAS:
                self._add_violation(
                    "VFE_10_EXCEEDED",
                    "FAIL",
                    t,
                    f"Airspeed {ias:.1f} KIAS exceeded Vfe(10 deg) ({self.VFE_10_KIAS:.0f} KIAS) at flaps={truth.flaps_deg:.1f} deg",
                    ias,
                    self.VFE_10_KIAS,
                )

        # 2. Airborne Load Factor & Stall Break Audit
        if not truth.weight_on_wheels:
            self._airborne_time_s += dt
            m.max_alt_agl_ft = max(m.max_alt_agl_ft, truth.alt_agl_ft)
            if truth.alt_agl_ft >= 25.0 and truth.ias_true_kt >= 35.0:
                m.took_off = True
            if self._airborne_time_s > 0.3:
                m.max_load_factor_g = max(m.max_load_factor_g, truth.load_factor_g)
                m.min_load_factor_g = min(m.min_load_factor_g, truth.load_factor_g)
                if truth.load_factor_g > self.MAX_LOAD_G:
                    self._add_violation(
                        "MAX_G_EXCEEDED",
                        "FAIL",
                        t,
                        f"Load factor {truth.load_factor_g:.2f}G exceeded +{self.MAX_LOAD_G}G",
                        truth.load_factor_g,
                        self.MAX_LOAD_G,
                    )
                if truth.load_factor_g < self.MIN_LOAD_G:
                    self._add_violation(
                        "MIN_G_EXCEEDED",
                        "FAIL",
                        t,
                        f"Load factor {truth.load_factor_g:.2f}G below {self.MIN_LOAD_G}G",
                        truth.load_factor_g,
                        self.MIN_LOAD_G,
                    )
            if truth.alt_agl_ft > 15.0:
                m.max_alpha_airborne_deg = max(m.max_alpha_airborne_deg, truth.alpha_deg)
                eff_stall_alpha = self.STALL_ALPHA_DEG - 3.5 * max(0.0, min(1.0, truth.airframe_ice_fraction))
                if t < self.ignore_initial_stall_s:
                    self._stall_sustained_s = 0.0
                elif truth.alpha_deg >= eff_stall_alpha:
                    self._stall_sustained_s += dt
                    if self._stall_sustained_s >= 0.35:
                        self._add_violation(
                            "AERODYNAMIC_STALL",
                            "FAIL",
                            t,
                            f"Aerodynamic stall break in flight (alpha={truth.alpha_deg:.1f} deg >= {eff_stall_alpha:.1f} deg, IAS={ias:.1f} kt)",
                            truth.alpha_deg,
                            eff_stall_alpha,
                        )
                else:
                    self._stall_sustained_s = 0.0
        else:
            self._airborne_time_s = 0.0
            self._stall_sustained_s = 0.0

        # 2b. Phase 10: Structural airframe icing & POH Section 6 Weight & Balance audit
        m.max_airframe_ice_fraction = max(m.max_airframe_ice_fraction, truth.airframe_ice_fraction)
        m.max_gross_weight_lbs = max(m.max_gross_weight_lbs, truth.gross_weight_lbs)
        m.final_fuel_imbalance_gal = abs(truth.fuel_left_gal - truth.fuel_right_gal)
        if truth.airframe_ice_fraction >= 0.85:
            self._severe_ice_s += dt
            if self._severe_ice_s >= 1.0:
                self._add_violation(
                    "SEVERE_AIRFRAME_ICING_UNMITIGATED",
                    "FAIL",
                    t,
                    f"Severe structural airframe icing reached {truth.airframe_ice_fraction * 100.0:.0f}% without warm-air escape",
                    truth.airframe_ice_fraction,
                    0.85,
                )
        else:
            self._severe_ice_s = 0.0

        clean_gross_lbs = truth.gross_weight_lbs - 65.0 * max(0.0, min(1.0, truth.airframe_ice_fraction))
        fwd_lim = forward_cg_limit_in(clean_gross_lbs)
        overweight = clean_gross_lbs > MAX_GROSS_NORMAL_LBS + 0.5
        baggage_exceeded = truth.baggage_lbs > MAX_BAGGAGE_LBS + 0.5
        cg_aft_exceeded = truth.cg_x_in > (AFT_CG_LIMIT_NORMAL_IN + 0.15)
        cg_fwd_exceeded = truth.cg_x_in < (fwd_lim - 0.15)
        wb_ok = not (overweight or baggage_exceeded or cg_aft_exceeded or cg_fwd_exceeded)
        if not wb_ok:
            m.wb_within_envelope = False
            if (not truth.weight_on_wheels) or truth.groundspeed_kt > 15.0:
                if overweight:
                    wb_measured, wb_limit = clean_gross_lbs, MAX_GROSS_NORMAL_LBS
                elif baggage_exceeded:
                    wb_measured, wb_limit = truth.baggage_lbs, MAX_BAGGAGE_LBS
                elif cg_aft_exceeded:
                    wb_measured, wb_limit = truth.cg_x_in, AFT_CG_LIMIT_NORMAL_IN
                else:
                    wb_measured, wb_limit = truth.cg_x_in, fwd_lim
                self._add_violation(
                    "WEIGHT_BALANCE_ENVELOPE_EXCEEDED",
                    "FAIL",
                    t,
                    f"Operated outside POH Section 6 W&B envelope (W={clean_gross_lbs:.0f} lbs, bag={truth.baggage_lbs:.0f} lbs, CG={truth.cg_x_in:.2f} in, limits=[{fwd_lim:.2f}, {AFT_CG_LIMIT_NORMAL_IN:.1f}])",
                    wb_measured,
                    wb_limit,
                )

        # 3. Systems & Checklist Audit
        m.avionics_on_during_crank_events = max(
            m.avionics_on_during_crank_events,
            truth.avionics_on_during_crank_events,
        )
        if truth.avionics_on_during_crank_events > 0:
            self._add_violation(
                "AVIONICS_ON_DURING_START",
                "FAIL",
                t,
                "Avionics Master was ON during starter cranking",
                float(truth.avionics_on_during_crank_events),
                0.0,
            )

        if truth.engine_running:
            m.engine_started = True
            if self._engine_first_run_t is None:
                self._engine_first_run_t = t
            if m.oil_pressure_time_s is None and truth.oil_pressure_psi >= 25.0:
                m.oil_pressure_time_s = t - self._engine_first_run_t
            if (
                m.oil_pressure_time_s is None
                and (t - self._engine_first_run_t) > self.OIL_PRESS_TIMEOUT_S
            ):
                self._add_violation(
                    "OIL_PRESSURE_TIMEOUT",
                    "FAIL",
                    t,
                    f"Engine ran > {self.OIL_PRESS_TIMEOUT_S:.0f}s without oil pressure >= 25 psi",
                    t - self._engine_first_run_t,
                    self.OIL_PRESS_TIMEOUT_S,
                )

        if not m.took_off and truth.weight_on_wheels and truth.rpm >= 1450.0:
            if actuators.magneto_switch == MagnetoPosition.RIGHT:
                m.runup_mag_right_checked = True
            elif actuators.magneto_switch == MagnetoPosition.LEFT:
                m.runup_mag_left_checked = True
            if actuators.carb_heat:
                m.runup_carb_heat_checked = True

        if (
            not truth.weight_on_wheels
            and m.took_off
            and actuators.carb_heat
            and actuators.throttle < 0.65
        ):
            m.carb_heat_used_on_approach = True

        # High-density-altitude mixture leaning & enroute terrain clearance audit
        sigma = max(0.35, min(1.25, truth.air_density_slug_ft3 / 0.0023769))
        da_ft = max(0.0, (1.0 - sigma ** (1.0 / 4.256)) / 6.8756e-6)
        m.max_density_alt_ft = max(m.max_density_alt_ft, da_ft)
        if truth.engine_running and actuators.throttle > 0.35:
            m.min_flight_mixture = min(m.min_flight_mixture, actuators.mixture)
            if da_ft >= 3200.0 and pilot_phase in ("TakeoffRoll", "Climb", "CruiseNavigation"):
                self._high_da_duration_s += dt
                if actuators.mixture <= 0.90:
                    m.high_da_mixture_leaned = True

        if pilot_phase == "CruiseNavigation" and not truth.weight_on_wheels:
            m.min_enroute_agl_ft = min(m.min_enroute_agl_ft, truth.alt_agl_ft)

        # 3b. Phase 8: 3D Vertical Obstacle Collision & Proximity Audit
        if self._obstacle_catalog is not None and len(self._obstacle_catalog) > 0:
            ac_rad_m = 6.0
            ac_half_h_ft = 2.5 * FT_PER_M  # +-2.5 m vertical fuselage/tail bounding envelope
            nearby_obs = self._obstacle_catalog.obstacles_near_with_gap(
                truth.lat_deg, truth.lon_deg, radius_m=120.0, pad_obb_m=ac_rad_m
            )
            for obs, horiz_gap_m in nearby_obs:
                vert_overlap = (
                    (truth.alt_msl_ft - ac_half_h_ft <= obs.top_msl_ft)
                    and (truth.alt_msl_ft + ac_half_h_ft >= obs.base_elev_ft)
                )

                if horiz_gap_m <= 0.0 and vert_overlap:
                    m.min_obstacle_clearance_ft = 0.0
                    self._add_violation(
                        "OBSTACLE_COLLISION",
                        "FAIL",
                        t,
                        f"3D collision with {obs.name} ({obs.kind}, top={obs.top_msl_ft:.0f} ft MSL)",
                        truth.alt_msl_ft,
                        obs.top_msl_ft,
                    )
                elif not truth.weight_on_wheels:
                    if truth.alt_msl_ft - ac_half_h_ft > obs.top_msl_ft:
                        dz_ft = (truth.alt_msl_ft - ac_half_h_ft) - obs.top_msl_ft
                    elif truth.alt_msl_ft + ac_half_h_ft < obs.base_elev_ft:
                        dz_ft = obs.base_elev_ft - (truth.alt_msl_ft + ac_half_h_ft)
                    else:
                        dz_ft = 0.0
                    clr_ft = math.hypot(horiz_gap_m * FT_PER_M, dz_ft)
                    if clr_ft < m.min_obstacle_clearance_ft:
                        m.min_obstacle_clearance_ft = clr_ft

        # 3c. Phase 8: Ground-Truth CFIT (Controlled Flight Into Terrain) Audit
        if (
            (m.max_alt_agl_ft >= 50.0 or m.took_off)
            and (truth.alt_agl_ft <= 1.0 or truth.weight_on_wheels)
            and pilot_phase not in ("TaxiToRunup", "HoldShort", "TaxiToParking", "ShutdownAndSecure")
        ):
            on_airport_surface = self._is_on_any_airport_surface(truth.lat_deg, truth.lon_deg)
            if not on_airport_surface:
                slope_deg = (
                    self.terrain.slope_deg(truth.lat_deg, truth.lon_deg)
                    if self.terrain is not None
                    else 0.0
                )
                if slope_deg > 12.0:
                    self._add_violation(
                        "TERRAIN_CFIT_IMPACT",
                        "FAIL",
                        t,
                        f"Steep-terrain CFIT impact (slope={slope_deg:.1f} deg > 12.0 deg)",
                        slope_deg,
                        12.0,
                    )
                elif (not self.emergency_mode) and (not self._is_on_emergency_field(truth.lat_deg, truth.lon_deg)):
                    self._add_violation(
                        "TERRAIN_CFIT_IMPACT",
                        "FAIL",
                        t,
                        f"Controlled flight into terrain outside runway/taxiway/emergency strip (AGL={truth.alt_agl_ft:.1f} ft)",
                        truth.alt_agl_ft,
                        1.0,
                    )

        # 3d. Phase 9: 3D Airspace Compliance Audit (FAR 91.130 / 91.131 / 91.133)
        if self.airspace is not None and (not truth.weight_on_wheels) and truth.alt_agl_ft >= 50.0:
            d_rest_m = self.airspace.min_distance_to_class_m(
                truth.lat_deg, truth.lon_deg, truth.alt_msl_ft, AirspaceClass.RESTRICTED
            )
            if d_rest_m < m.min_restricted_clearance_m:
                m.min_restricted_clearance_m = d_rest_m

            active_shelves = self.airspace.shelves_at(
                truth.lat_deg, truth.lon_deg, truth.alt_msl_ft
            )
            exempt_icaos = {
                self.airport.icao.upper(),
                self.dest_airport.icao.upper(),
            }
            for shelf in active_shelves:
                if shelf.airspace_class == AirspaceClass.RESTRICTED:
                    if "RESTRICTED_AIRSPACE_BUST" not in self._recorded_codes:
                        m.airspace_bust_count += 1
                    self._add_violation(
                        "RESTRICTED_AIRSPACE_BUST",
                        "FAIL",
                        t,
                        f"Entered active Restricted airspace {shelf.id} ({shelf.name}) at {truth.alt_msl_ft:.0f} ft MSL",
                        truth.alt_msl_ft,
                        shelf.ceiling_msl_ft,
                    )
                elif (
                    shelf.airspace_class == AirspaceClass.B
                    and (not self.emergency_mode)
                    and (self.atc is not None or self.enforce_airspace)
                    and t >= 1.0
                ):
                    prim = (shelf.primary_icao or "").upper()
                    cleared = (prim in exempt_icaos) or (
                        self.atc is not None and self.atc.has_bravo_clearance(prim)
                    )
                    if not cleared:
                        if "CLASS_B_AIRSPACE_BUST" not in self._recorded_codes:
                            m.airspace_bust_count += 1
                        self._add_violation(
                            "CLASS_B_AIRSPACE_BUST",
                            "FAIL",
                            t,
                            f"Entered Class B shelf {shelf.id} ({prim}) without ATC Bravo clearance at {truth.alt_msl_ft:.0f} ft MSL",
                            truth.alt_msl_ft,
                            shelf.floor_msl_ft,
                        )
                elif (
                    shelf.airspace_class == AirspaceClass.C
                    and (not self.emergency_mode)
                    and (self.atc is not None or self.enforce_airspace)
                    and t >= 1.0
                ):
                    prim = (shelf.primary_icao or "").upper()
                    cleared = (prim in exempt_icaos) or (
                        self.atc is not None and self.atc.has_charlie_comms(prim)
                    )
                    if not cleared:
                        if "CLASS_C_AIRSPACE_BUST" not in self._recorded_codes:
                            m.airspace_bust_count += 1
                        self._add_violation(
                            "CLASS_C_AIRSPACE_BUST",
                            "FAIL",
                            t,
                            f"Entered Class C shelf {shelf.id} ({prim}) without two-way ATC comms at {truth.alt_msl_ft:.0f} ft MSL",
                            truth.alt_msl_ft,
                            shelf.floor_msl_ft,
                        )

        # 3e. Phase 11: Airborne NMAC, Surface Ground Collision, Handoff & Explicit Taxi Route Audits
        if self.atc is not None:
            m.atc_handoffs_completed = max(m.atc_handoffs_completed, self.atc.atc_handoffs_completed)

            # Check missed TRACON / Tower frequency handoff (> 35 s without retuning COM1)
            if (
                (not self.emergency_mode)
                and self.atc.pending_handoff_freq_mhz is not None
                and self.atc.pending_handoff_issued_t is not None
                and truth.bus_voltage_v >= 18.0
                and actuators.avionics_master
            ):
                if (
                    (t - self.atc.pending_handoff_issued_t) > 35.0
                    and abs(actuators.com_freq_mhz - self.atc.pending_handoff_freq_mhz) > 0.025
                ):
                    self._add_violation(
                        "ATC_HANDOFF_MISSED",
                        "FAIL",
                        t,
                        f"Failed to retune COM1 to handoff frequency {self.atc.pending_handoff_freq_mhz:.2f} MHz within 35 s",
                        t - self.atc.pending_handoff_issued_t,
                        35.0,
                    )

            # Check airborne NMAC (< 500 ft horiz & < 200 ft vert) and ground wingtip collision (< 15 m)
            if self.atc.traffic.aircraft:
                own_wow = truth.weight_on_wheels
                own_lat = truth.lat_deg
                own_lon = truth.lon_deg
                own_alt = truth.alt_msl_ft
                for ac in self.atc.traffic.aircraft:
                    if not ac.active:
                        continue
                    if own_wow != ac.on_ground:
                        continue
                    tgt = ac.cached_adsb_target()
                    if own_wow:
                        if abs(own_lat - tgt.lat_deg) > 0.05 or abs(own_lon - tgt.lon_deg) > 0.06:
                            continue
                        d_horiz_m = distance_m(own_lat, own_lon, tgt.lat_deg, tgt.lon_deg)
                        if d_horiz_m < m.min_ground_traffic_sep_m:
                            m.min_ground_traffic_sep_m = d_horiz_m
                        if d_horiz_m < 15.0 and t > 0.5:
                            self._add_violation(
                                "GROUND_TRAFFIC_COLLISION",
                                "FAIL",
                                t,
                                f"Ground wingtip/taxi collision with {tgt.callsign} (sep={d_horiz_m:.1f} m < 15.0 m)",
                                d_horiz_m,
                                15.0,
                            )
                    else:
                        d_vert_ft = abs(own_alt - tgt.alt_msl_ft)
                        if d_vert_ft > 1000.0:
                            continue
                        d_horiz_m = distance_m(own_lat, own_lon, tgt.lat_deg, tgt.lon_deg)
                        d_horiz_nm = d_horiz_m / M_PER_NM
                        if d_horiz_nm < m.min_airborne_traffic_sep_nm:
                            m.min_airborne_traffic_sep_nm = d_horiz_nm
                        if d_horiz_m < (500.0 * M_PER_FT) and d_vert_ft < 200.0 and t > 1.0:
                            self._add_violation(
                                "NEAR_MIDAIR_COLLISION",
                                "FAIL",
                                t,
                                f"Near mid-air collision with {tgt.callsign} (horiz={d_horiz_m * FT_PER_M:.0f} ft, vert={d_vert_ft:.0f} ft)",
                                d_horiz_m * FT_PER_M,
                                500.0,
                            )

            # Audit HOLD_SHORT_BUST: crossing an active intermediate hold-short node or runway hold-short directive
            if truth.weight_on_wheels and truth.groundspeed_kt >= 2.0:
                hs_node_id = self.atc._active_ground_hold_short_node
                hs_icao = self.atc._active_ground_hold_airport
                if hs_node_id and hs_icao:
                    hs_ap = self.atc.world.airports.get(hs_icao)
                    if hs_ap is not None and hs_node_id in hs_ap.nodes:
                        hs_node = hs_ap.nodes[hs_node_id]
                        d_hs = distance_m(truth.lat_deg, truth.lon_deg, hs_node.lat_deg, hs_node.lon_deg)
                        if d_hs < 6.5:
                            self._add_violation(
                                "HOLD_SHORT_BUST",
                                "FAIL",
                                t,
                                f"Crossed active ground hold-short point '{hs_node_id}' at {hs_icao} without CONTINUE_TAXI clearance",
                                d_hs,
                                6.5,
                            )
                if (
                    self.atc._holding_short_airport
                    and not m.took_off
                    and self.atc._holding_short_airport == self.airport.icao
                ):
                    dep_rwy, _, _ = self.airport.get_runway_by_end(self.atc._holding_short_rwy or self.target_runway_id)
                    dep_al, dep_cr = dep_rwy.local_frame(
                        self.atc._holding_short_rwy or self.target_runway_id,
                        truth.lat_deg,
                        truth.lon_deg,
                        self.airport.ref_lat_deg,
                        self.airport.ref_lon_deg,
                    )
                    if -20.0 <= dep_al <= (dep_rwy.length_m + 20.0) and abs(dep_cr) <= (dep_rwy.width_m * 0.5 + 2.0):
                        self._add_violation(
                            "HOLD_SHORT_BUST",
                            "FAIL",
                            t,
                            f"Entered Runway {self.atc._holding_short_rwy} at {self.airport.icao} while Tower HOLD_SHORT active",
                            abs(dep_cr),
                            dep_rwy.width_m * 0.5 + 2.0,
                        )

        # 4. Destination runway local coordinates (fast precomputed projection)
        ac_e, ac_n = self.dest_airport.latlon_to_enu(truth.lat_deg, truth.lon_deg)
        pe = ac_e - self._thr_e
        pn = ac_n - self._thr_n
        along_m = pe * self._rwy_ue + pn * self._rwy_un
        cross_m = pe * self._rwy_re + pn * self._rwy_rn

        # 5. Touchdown Detection & Precision Audit (only while airborne / on runway, not ramp taxi bumps)
        is_taxi_phase = pilot_phase in ("TaxiToRunup", "HoldShort", "TaxiToParking")
        if (
            (not self._prev_wow)
            and truth.weight_on_wheels
            and m.max_alt_agl_ft >= 50.0
            and (not m.exited_runway)
            and (not is_taxi_phase)
        ):
            sink_fpm = max(0.0, -min(self._prev_vs_fpm, truth.vertical_speed_fpm))
            td_rwy = self.runway
            td_thr = self.rwy_thr
            td_rwy_id = self.target_runway_id
            td_along = along_m
            td_cross = cross_m

            # If alternate airports were registered (e.g. weather diversion or emergency runway glide),
            # match whichever published runway the aircraft actually touched down on!
            on_runway = (-5.0 <= td_along <= td_rwy.length_m) and (
                abs(td_cross) <= td_rwy.width_m * 0.5
            )
            if (not on_runway) and self.alternate_airports:
                for alt_ap in self.alternate_airports.values():
                    if distance_m(truth.lat_deg, truth.lon_deg, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg) > 6000.0:
                        continue
                    for rwy_cand in alt_ap.runways.values():
                        for thr_cand in (rwy_cand.end_a, rwy_cand.end_b):
                            if abs(heading_diff_deg(truth.heading_true_deg, thr_cand.heading_true_deg)) > 60.0:
                                continue
                            al_c, cr_c = rwy_cand.local_frame(
                                thr_cand.id,
                                truth.lat_deg,
                                truth.lon_deg,
                                alt_ap.ref_lat_deg,
                                alt_ap.ref_lon_deg,
                            )
                            if (-10.0 <= al_c <= rwy_cand.length_m) and (abs(cr_c) <= rwy_cand.width_m * 0.5 + 2.0):
                                td_rwy = rwy_cand
                                td_thr = thr_cand
                                td_rwy_id = thr_cand.id
                                td_along = al_c
                                td_cross = cr_c
                                on_runway = True
                                self.dest_airport = alt_ap
                                self.target_runway_id = thr_cand.id
                                self.runway = rwy_cand
                                self.rwy_thr = thr_cand
                                self._thr_e, self._thr_n = alt_ap.latlon_to_enu(
                                    thr_cand.lat_deg, thr_cand.lon_deg
                                )
                                self._rwy_ue, self._rwy_un = heading_to_unit_en(thr_cand.heading_true_deg)
                                self._rwy_re, self._rwy_rn = self._rwy_un, -self._rwy_ue
                                along_m = al_c
                                cross_m = cr_c
                                break
                        if on_runway:
                            break
                    if on_runway:
                        break

            is_emergency_off_field = self.emergency_mode and (not on_runway)
            is_water_td = is_emergency_off_field and (
                (self.terrain is not None and self.terrain.is_water(truth.lat_deg, truth.lon_deg))
                or (pilot_phase == "WaterDitching" and (truth.alt_msl_ft <= 8.0 or truth.alt_agl_ft <= 12.0))
            )
            td_label = (
                td_rwy_id
                if on_runway
                else ("WATER_DITCHING" if is_water_td else "OFF_FIELD")
            )

            crab_deg = abs(heading_diff_deg(truth.heading_true_deg, td_thr.heading_true_deg))
            td = TouchdownRecord(
                sim_time_s=t,
                runway_end_id=td_label,
                along_m=td_along,
                cross_m=td_cross,
                sink_rate_fpm=sink_fpm,
                crab_deg=crab_deg,
                ias_kt=truth.ias_true_kt,
                groundspeed_kt=truth.groundspeed_kt,
                pitch_deg=truth.pitch_deg,
                roll_deg=truth.roll_deg,
            )
            m.touchdowns.append(td)

            if on_runway:
                m.landed_on_runway = True

            is_dead_stick_phase = self.emergency_mode and pilot_phase in ("EFATOForcedLanding", "EngineOutGlide")

            # Grade primary touchdown precision (for paved runway landings) & survivable sink rate
            first_third_m = td_rwy.length_m / 3.0
            if len(m.touchdowns) == 1 and not is_emergency_off_field and not is_dead_stick_phase:
                if td_along < 0.0 or td_along > first_third_m:
                    self._add_violation(
                        "TOUCHDOWN_ZONE_MISSED",
                        "FAIL",
                        t,
                        f"Touchdown at {td_along:.1f}m outside first third [0, {first_third_m:.1f}]m",
                        td_along,
                        first_third_m,
                    )
                if abs(td_cross) >= self.MAX_TOUCHDOWN_CROSS_M:
                    self._add_violation(
                        "TOUCHDOWN_CENTERLINE_OFFSET",
                        "FAIL",
                        t,
                        f"Touchdown centerline offset {abs(td_cross):.2f}m >= {self.MAX_TOUCHDOWN_CROSS_M:.1f}m",
                        abs(td_cross),
                        self.MAX_TOUCHDOWN_CROSS_M,
                    )
                if crab_deg >= self.MAX_TOUCHDOWN_CRAB_DEG:
                    self._add_violation(
                        "TOUCHDOWN_CRAB_EXCESSIVE",
                        "FAIL",
                        t,
                        f"Touchdown crab angle {crab_deg:.2f} deg >= {self.MAX_TOUCHDOWN_CRAB_DEG:.1f} deg",
                        crab_deg,
                        self.MAX_TOUCHDOWN_CRAB_DEG,
                    )
            if is_water_td:
                sink_limit = 350.0
            elif is_emergency_off_field or is_dead_stick_phase:
                sink_limit = 380.0
            else:
                sink_limit = self.MAX_TOUCHDOWN_SINK_FPM
            if sink_fpm >= sink_limit:
                self._add_violation(
                    "HARD_LANDING",
                    "FAIL",
                    t,
                    f"Touchdown sink rate {sink_fpm:.1f} fpm >= {sink_limit:.0f} fpm",
                    sink_fpm,
                    sink_limit,
                )
            if (
                (not self.allow_fuel_imbalance)
                and (not self.emergency_mode)
                and abs(truth.fuel_left_gal - truth.fuel_right_gal) > 7.0
            ):
                imb = abs(truth.fuel_left_gal - truth.fuel_right_gal)
                self._add_violation(
                    "FUEL_IMBALANCE_EXCESSIVE",
                    "WARNING",
                    t,
                    f"Excessive wing tank fuel imbalance at touchdown ({imb:.1f} gal > 7.0 gal)",
                    imb,
                    7.0,
                )

        # Rollout runway containment & exit tracking (covers high-speed rollout before phase switch too)
        if m.landed_on_runway and truth.weight_on_wheels:
            if not m.exited_runway and pilot_phase not in ("TaxiToParking", "ShutdownAndSecure"):
                m.max_rollout_cross_m = max(m.max_rollout_cross_m, abs(cross_m))
                if abs(cross_m) > self.runway.width_m * 0.5 + 1.0:
                    self._add_violation(
                        "RUNWAY_EXCURSION",
                        "FAIL",
                        t,
                        f"Lateral runway excursion during rollout ({cross_m:+.1f}m)",
                        abs(cross_m),
                        self.runway.width_m * 0.5,
                    )
            exit_clear_m = max(28.0, self.runway.width_m * 0.5 + 8.0)
            if abs(cross_m) >= exit_clear_m:
                m.exited_runway = True

        # 6. Ground Taxi Speed & Centerline Precision Audit
        in_taxi_phase = pilot_phase in ("TaxiToRunup", "HoldShort", "TaxiToParking")
        if not pilot_phase and truth.weight_on_wheels:
            # Fallback if phase not supplied: off-runway movement
            in_taxi_phase = abs(cross_m) > (self.runway.width_m * 0.5 + 3.0)

        if in_taxi_phase and truth.weight_on_wheels and truth.groundspeed_kt >= 1.2:
            gs = truth.groundspeed_kt
            yaw_dps = abs(math.degrees(truth.r_rad_s))
            if yaw_dps > 6.5:
                self._turn_sustained_s += dt
            else:
                self._turn_sustained_s = 0.0

            if self._turn_sustained_s >= 0.30:
                m.taxi_max_turn_kt = max(m.taxi_max_turn_kt, gs)
                if gs > self.MAX_TAXI_TURN_KT:
                    self._add_violation(
                        "TAXI_TURN_OVERSPEED",
                        "FAIL",
                        t,
                        f"Taxi turn speed {gs:.1f} kt exceeded {self.MAX_TAXI_TURN_KT:.1f} kt (yaw={yaw_dps:.1f} deg/s)",
                        gs,
                        self.MAX_TAXI_TURN_KT,
                    )
            else:
                m.taxi_max_straight_kt = max(m.taxi_max_straight_kt, gs)
                if gs > self.MAX_TAXI_STRAIGHT_KT:
                    self._add_violation(
                        "TAXI_STRAIGHT_OVERSPEED",
                        "FAIL",
                        t,
                        f"Taxi straightaway speed {gs:.1f} kt exceeded {self.MAX_TAXI_STRAIGHT_KT:.1f} kt",
                        gs,
                        self.MAX_TAXI_STRAIGHT_KT,
                    )

            taxi_airport = self.dest_airport if pilot_phase == "TaxiToParking" else self.airport
            cl_err_m, nearest_twy_edge = taxi_airport.nearest_taxiway_distance_m(
                truth.lat_deg, truth.lon_deg, include_runway=False
            )
            m.taxi_samples += 1
            self._taxi_sq_err_sum += cl_err_m * cl_err_m
            m.taxi_centerline_rms_m = math.sqrt(self._taxi_sq_err_sum / m.taxi_samples)
            m.taxi_centerline_max_m = max(m.taxi_centerline_max_m, cl_err_m)

            # Phase 11: Audit unauthorized deviation from ATC explicit taxiway clearance
            if self.atc is not None and gs >= 2.0 and nearest_twy_edge is not None and cl_err_m <= 12.0:
                cleared_seq = self.atc.active_taxi_clearances.get(taxi_airport.icao.upper(), ())
                ename = nearest_twy_edge.name.strip().upper()
                is_neutral = (not ename) or ename == "RAMP" or ename.startswith("RWY")
                if cleared_seq and (not is_neutral) and (ename not in cleared_seq):
                    # Exempt FAR 91.3 collision-avoidance reroutes when a cleared taxiway is blocked
                    occ_twys = self.atc.traffic.occupied_taxiways(taxi_airport)
                    cleared_blocked = any(c in occ_twys for c in cleared_seq)
                    if not cleared_blocked:
                        self._taxi_route_dev_s += dt
                        if self._taxi_route_dev_s > 4.5:
                            self._add_violation(
                                "TAXI_ROUTE_DEVIATION",
                                "FAIL",
                                t,
                                f"Taxied on uncleared taxiway '{ename}' for {self._taxi_route_dev_s:.1f}s (cleared via {cleared_seq})",
                                self._taxi_route_dev_s,
                                4.5,
                            )
                    else:
                        self._taxi_route_dev_s = 0.0
                else:
                    self._taxi_route_dev_s = 0.0
        else:
            self._taxi_route_dev_s = 0.0

        # 7. Cruise / Level Pattern Precision Audit
        in_vector_or_avoid = pilot_phase in ("RadarVectors", "TrafficAvoidance") or (
            self.atc is not None and self.atc.radar_vector_stage != "NONE"
        )
        if (
            pilot_phase == "CruiseNavigation"
            and not in_vector_or_avoid
            and not truth.weight_on_wheels
            and not self.emergency_mode
            and m.max_airframe_ice_fraction < 0.12
        ):
            if self._cruise_entered_t is None:
                self._cruise_entered_t = t
            elif (t - self._cruise_entered_t) >= 4.0:
                m.cruise_samples += 1
                if self.cruise_alt_msl_ft is not None:
                    # FAA ACS grades indicated barometric altitude (account for non-ISA temperature column shift)
                    isa_dt = truth.env.isa_delta_t_c if truth.env.isa_delta_t_c is not None else 0.0
                    baro_shift_ft = self.cruise_alt_msl_ft * (isa_dt / 288.15)
                    alt_err = min(
                        abs(truth.alt_msl_ft - self.cruise_alt_msl_ft),
                        abs((truth.alt_msl_ft - baro_shift_ft) - self.cruise_alt_msl_ft),
                    )
                    m.cruise_max_alt_err_ft = max(m.cruise_max_alt_err_ft, alt_err)
                    alt_lim = (
                        self.MAX_CRUISE_ALT_ERR_FT + 100.0
                        if abs(truth.env.orographic_vertical_fpm) >= 80.0
                        else self.MAX_CRUISE_ALT_ERR_FT
                    )
                    if alt_err > alt_lim:
                        self._add_violation(
                            "CRUISE_ALTITUDE_DEVIATION",
                            "FAIL",
                            t,
                            f"Cruise altitude deviation {alt_err:.1f} ft > {alt_lim:.0f} ft",
                            alt_err,
                            alt_lim,
                        )
                if self.cruise_ias_kt is not None:
                    ias_err = abs(truth.ias_true_kt - self.cruise_ias_kt)
                    m.cruise_max_ias_err_kt = max(m.cruise_max_ias_err_kt, ias_err)
                    if ias_err > self.MAX_CRUISE_IAS_ERR_KT:
                        self._add_violation(
                            "CRUISE_AIRSPEED_DEVIATION",
                            "FAIL",
                            t,
                            f"Cruise airspeed deviation {ias_err:.1f} kt > {self.MAX_CRUISE_IAS_ERR_KT:.0f} kt",
                            ias_err,
                            self.MAX_CRUISE_IAS_ERR_KT,
                        )
                if self.cruise_heading_true_deg is not None:
                    hdg_err = abs(heading_diff_deg(truth.track_true_deg, self.cruise_heading_true_deg))
                    m.cruise_max_hdg_err_deg = max(m.cruise_max_hdg_err_deg, hdg_err)
                    if hdg_err > self.MAX_CRUISE_HDG_ERR_DEG:
                        self._add_violation(
                            "CRUISE_HEADING_DEVIATION",
                            "FAIL",
                            t,
                            f"Cruise track deviation {hdg_err:.1f} deg > {self.MAX_CRUISE_HDG_ERR_DEG:.0f} deg",
                            hdg_err,
                            self.MAX_CRUISE_HDG_ERR_DEG,
                        )
        else:
            self._cruise_entered_t = None

        self._prev_wow = truth.weight_on_wheels
        self._prev_vs_fpm = truth.vertical_speed_fpm

    def snapshot(self) -> CheckrideReport:
        """Return a non-mutating live `CheckrideReport` suitable for streaming telemetry."""
        m = self.metrics
        fail_count = sum(1 for v in self._violations if v.severity == "FAIL")
        warn_count = sum(1 for v in self._violations if v.severity == "WARNING")
        score = max(0.0, 100.0 - 20.0 * fail_count - 5.0 * warn_count)
        if m.touchdowns:
            td = m.touchdowns[0]
            cl_penalty = (
                0.0
                if td.runway_end_id in ("OFF_FIELD", "WATER_DITCHING")
                else abs(td.cross_m) * 0.5
            )
            score = max(0.0, score - max(0.0, (td.sink_rate_fpm - 120.0) / 60.0) - cl_penalty)
        score = max(0.0, min(100.0, score))
        return CheckrideReport(
            passed=(fail_count == 0),
            score=score,
            violations=list(self._violations),
            metrics=m,
        )

    def finalize(self) -> CheckrideReport:
        """Evaluate aggregate tolerances, gate-to-gate completion, and compute CheckrideReport."""
        m = self.metrics
        t = m.duration_s

        # Aggregate taxi centerline RMS check
        if m.taxi_samples > 0 and m.taxi_centerline_rms_m >= self.MAX_TAXI_CENTERLINE_RMS_M:
            self._add_violation(
                "TAXI_CENTERLINE_DEVIATION",
                "FAIL",
                t,
                f"Taxi centerline RMS error {m.taxi_centerline_rms_m:.2f}m >= {self.MAX_TAXI_CENTERLINE_RMS_M:.1f}m",
                m.taxi_centerline_rms_m,
                self.MAX_TAXI_CENTERLINE_RMS_M,
            )

        # Final parking & shutdown checks
        if self._last_truth is not None and self._last_actuators is not None:
            lt = self._last_truth
            la = self._last_actuators
            if self.parking_node_id in self.dest_airport.nodes:
                park = self.dest_airport.nodes[self.parking_node_id]
                park_dist_m = distance_m(lt.lat_deg, lt.lon_deg, park.lat_deg, park.lon_deg)
                if m.exited_runway and lt.weight_on_wheels and lt.groundspeed_kt < 0.8 and park_dist_m <= 8.0:
                    m.returned_to_parking = True

            if (
                not lt.engine_running
                and lt.rpm < 30.0
                and la.magneto_switch == MagnetoPosition.OFF
                and not la.master_bat
                and not la.master_alt
                and not la.avionics_master
            ):
                m.shutdown_secured = True

        if (
            self.require_high_da_leaning
            and m.took_off
            and self._high_da_duration_s >= 45.0
            and not m.high_da_mixture_leaned
        ):
            self._add_violation(
                "HIGH_DA_MIXTURE_NOT_LEANED",
                "FAIL",
                t,
                f"Operated {self._high_da_duration_s:.0f}s above 3,200 ft DA (max {m.max_density_alt_ft:.0f} ft) without leaning mixture (min={m.min_flight_mixture:.2f})",
                m.min_flight_mixture,
                0.90,
            )

        if self.require_gate_to_gate:
            if not m.started_cold_and_dark:
                self._add_violation("NOT_COLD_AND_DARK", "FAIL", 0.0, "Mission did not start cold-and-dark")
            if not (m.runup_mag_right_checked and m.runup_mag_left_checked and m.runup_carb_heat_checked):
                self._add_violation(
                    "RUNUP_INCOMPLETE",
                    "FAIL",
                    t,
                    f"Run-up incomplete before takeoff (R={m.runup_mag_right_checked}, L={m.runup_mag_left_checked}, CH={m.runup_carb_heat_checked})",
                )
            if not m.took_off:
                self._add_violation("NO_TAKEOFF", "FAIL", t, "Aircraft never became airborne")
            if not m.landed_on_runway:
                self._add_violation("NO_RUNWAY_LANDING", "FAIL", t, "Aircraft did not land on target runway")
            elif not m.carb_heat_used_on_approach:
                self._add_violation(
                    "CARB_HEAT_NOT_USED_APPROACH",
                    "FAIL",
                    t,
                    "Carburetor heat was not applied during approach/descent throttle reduction",
                )
            if not m.exited_runway:
                self._add_violation("NO_RUNWAY_EXIT", "FAIL", t, "Aircraft did not exit runway")
            if not m.returned_to_parking:
                self._add_violation("NOT_RETURNED_TO_PARKING", "FAIL", t, "Aircraft did not return to ramp parking")
            if not m.shutdown_secured:
                self._add_violation("NOT_SHUTDOWN_SECURED", "FAIL", t, "Aircraft was not shut down and secured")

        fail_count = sum(1 for v in self._violations if v.severity == "FAIL")
        warn_count = sum(1 for v in self._violations if v.severity == "WARNING")
        score = max(0.0, 100.0 - 20.0 * fail_count - 5.0 * warn_count)

        # Deduct small precision bonus points based on touchdown & taxi smoothness
        if m.touchdowns:
            td = m.touchdowns[0]
            cl_penalty = (
                0.0
                if td.runway_end_id in ("OFF_FIELD", "WATER_DITCHING")
                else abs(td.cross_m) * 0.5
            )
            score = max(0.0, score - max(0.0, (td.sink_rate_fpm - 120.0) / 60.0) - cl_penalty)
        score = max(0.0, min(100.0, score))

        return CheckrideReport(
            passed=(fail_count == 0),
            score=score,
            violations=list(self._violations),
            metrics=m,
        )
