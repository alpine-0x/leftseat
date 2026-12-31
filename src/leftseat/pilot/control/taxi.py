"""Stanley Ground Taxi Controller with differential braking and POH crosswind controls."""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport, AirportNode, NodeType
from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import (
    KT_TO_MPS,
    heading_diff_deg,
    project_onto_segment_m,
)
from leftseat.pilot.estimator import EstimatedState


@dataclass(slots=True)
class TaxiStatus:
    """Diagnostic output from a single Stanley taxi controller tick."""

    arrived: bool
    remaining_dist_m: float
    cross_track_err_m: float
    heading_err_deg: float
    target_speed_kt: float
    active_segment_idx: int


def compute_poh_crosswind_taxi_controls(
    heading_true_deg: float,
    wind_from_true_deg: float,
    wind_speed_kt: float,
) -> tuple[float, float]:
    """Compute C172P POH crosswind taxi (aileron, elevator) deflections in [-1, 1].

    - Quartering headwind / crosswind: climb into the wind (aileron into wind, elevator neutral).
    - Quartering tailwind: dive away from the wind (aileron away from wind, elevator down/negative).
    """
    if wind_speed_kt < 1.5:
        return 0.0, 0.0

    scale = max(0.0, min(1.0, wind_speed_kt / 15.0))
    rel_deg = heading_diff_deg(wind_from_true_deg, heading_true_deg)
    rel_rad = math.radians(rel_deg)

    if abs(rel_deg) <= 95.0:
        # Headwind / direct crosswind: roll aileron INTO the wind, elevator neutral
        aileron = scale * math.sin(rel_rad)
        elevator = 0.0
    else:
        # Quartering tailwind: roll aileron AWAY from the wind, gentle elevator DOWN
        # (capped at -0.35 to keep main-gear tire normal force planted for braking)
        aileron = -scale * math.sin(rel_rad)
        tailwind_frac = max(0.0, -math.cos(rel_rad))
        elevator = -0.35 * scale * tailwind_frac

    return max(-1.0, min(1.0, aileron)), max(-1.0, min(1.0, elevator))


class StanleyTaxiController:
    """60 Hz Stanley centerline taxi controller with corner lookahead & differential braking."""

    STRAIGHT_SPEED_KT = 7.2
    TURN_SPEED_KT = 2.8
    HOLD_SHORT_STANDOFF_M = 5.0
    STOP_TOLERANCE_M = 1.6
    STOP_SPEED_KT = 0.45

    def __init__(
        self,
        airport: Airport,
        route: list[AirportNode],
        stop_before_m: float | None = None,
        straight_speed_kt: float = STRAIGHT_SPEED_KT,
        turn_speed_kt: float = TURN_SPEED_KT,
        stop_at_end: bool = True,
        soft_surface: bool = False,
    ) -> None:
        if len(route) < 2:
            raise ValueError("Taxi route must contain at least 2 nodes")
        self.airport = airport
        self.route = list(route)
        self.straight_speed_kt = min(10.0, straight_speed_kt)
        self.turn_speed_kt = min(4.0, turn_speed_kt)
        self.stop_at_end = stop_at_end
        self.soft_surface = bool(soft_surface)

        if stop_before_m is not None:
            self.stop_before_m = max(0.0, stop_before_m)
        elif route[-1].node_type == NodeType.HOLD_SHORT:
            self.stop_before_m = self.HOLD_SHORT_STANDOFF_M
        else:
            self.stop_before_m = 0.0

        self._pts: list[tuple[float, float]] = [
            airport.node_enu(n.id) if n.id in airport.nodes else airport.latlon_to_enu(n.lat_deg, n.lon_deg)
            for n in self.route
        ]
        self._seg_lens: list[float] = []
        self._seg_hdgs: list[float] = []
        for i in range(len(self._pts) - 1):
            e1, n1 = self._pts[i]
            e2, n2 = self._pts[i + 1]
            _, _, length, hdg = project_onto_segment_m(e1, n1, e1, n1, e2, n2)
            self._seg_lens.append(length)
            self._seg_hdgs.append(hdg)

        # Corner bend angle (deg) at each interior waypoint
        self._corner_deg: list[float] = [0.0] * len(self._pts)
        for i in range(1, len(self._pts) - 1):
            self._corner_deg[i] = abs(heading_diff_deg(self._seg_hdgs[i], self._seg_hdgs[i - 1]))

        self._seg_idx = 0
        self._speed_int = 0.0
        self._stopped_since: float | None = None
        self._started = False
        self._prev_rudder = 0.0
        self._prev_lbrk = 0.0
        self._prev_rbrk = 0.0

    def reset(self) -> None:
        self._seg_idx = 0
        self._speed_int = 0.0
        self._stopped_since = None
        self._started = False
        self._prev_rudder = 0.0
        self._prev_lbrk = 0.0
        self._prev_rbrk = 0.0

    @staticmethod
    def _slew(prev: float, target: float, max_rate: float, dt: float) -> float:
        step = max_rate * dt
        if target > prev + step:
            return prev + step
        if target < prev - step:
            return prev - step
        return target

    def _remaining_path_distance_m(self, seg_idx: int, along_m: float) -> float:
        rem = max(0.0, self._seg_lens[seg_idx] - along_m)
        for j in range(seg_idx + 1, len(self._seg_lens)):
            rem += self._seg_lens[j]
        return max(0.0, rem - self.stop_before_m)

    def _distance_to_next_turn_m(self, seg_idx: int, along_m: float) -> tuple[float, float]:
        """Return (distance_m, corner_angle_deg) to the sharpest upcoming turn within 55 m."""
        dist = max(0.0, self._seg_lens[seg_idx] - along_m)
        best_dist = 999.0
        max_angle = 0.0
        for wp_idx in range(seg_idx + 1, len(self._pts) - 1):
            ang = self._corner_deg[wp_idx]
            if ang >= 12.0 and dist < 55.0:
                if ang > max_angle:
                    max_angle = ang
                    best_dist = dist
            dist += self._seg_lens[wp_idx]
            if dist >= 55.0:
                break
        return best_dist, max_angle

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        traffic_speed_cap_kt: float | None = None,
    ) -> TaxiStatus:
        """Compute one 60 Hz taxi control update into `actuators`."""
        if not self._started:
            self._started = True
            self._prev_rudder = actuators.rudder
            self._prev_lbrk = 0.0 if actuators.parking_brake else actuators.left_brake
            self._prev_rbrk = 0.0 if actuators.parking_brake else actuators.right_brake

        # Advance segment smoothly when nearing end of current segment
        while self._seg_idx < len(self._seg_lens) - 1:
            e1, n1 = self._pts[self._seg_idx]
            e2, n2 = self._pts[self._seg_idx + 1]
            along_m, _, seg_len, _ = project_onto_segment_m(est.east_m, est.north_m, e1, n1, e2, n2)
            # Advance slightly early (2.0 m) before curved fillet vertices for smooth arc tracking
            lead = 2.0 if self._corner_deg[self._seg_idx + 1] >= 12.0 else 0.5
            if along_m >= max(0.0, seg_len - lead):
                self._seg_idx += 1
            else:
                break

        e1, n1 = self._pts[self._seg_idx]
        e2, n2 = self._pts[self._seg_idx + 1]
        along_m, cross_m, seg_len, seg_hdg = project_onto_segment_m(
            est.east_m, est.north_m, e1, n1, e2, n2
        )

        rem_m = self._remaining_path_distance_m(self._seg_idx, along_m)
        hdg_err_deg = heading_diff_deg(seg_hdg, est.heading_true_deg)

        # POH crosswind taxi aileron & elevator positioning (+ full aft elevator on soft turf/gravel)
        cur_surf = self.airport.surface_at(est.lat_deg, est.lon_deg) if est.valid_position else "ASPHALT"
        on_soft_surface = self.soft_surface or (cur_surf in ("TURF", "GRASS", "GRAVEL", "DIRT"))
        ail_xw, ele_xw = compute_poh_crosswind_taxi_controls(
            est.heading_true_deg, est.wind_from_true_deg, est.wind_speed_kt
        )
        actuators.aileron = ail_xw
        actuators.elevator = max(0.65, ele_xw) if on_soft_surface else ele_xw
        actuators.elevator_trim = 0.0
        actuators.parking_brake = False

        # Check arrival condition
        if self.stop_at_end and rem_m <= self.STOP_TOLERANCE_M:
            actuators.throttle = 0.0
            stop_brk = 0.55 if est.groundspeed_kt > 1.2 else 0.70
            actuators.left_brake = stop_brk
            actuators.right_brake = stop_brk
            actuators.elevator = max(0.08, actuators.elevator)
            actuators.rudder = 0.0
            if est.groundspeed_kt <= self.STOP_SPEED_KT:
                if self._stopped_since is None:
                    self._stopped_since = est.sim_time_s
                if (est.sim_time_s - self._stopped_since) >= 0.4:
                    actuators.parking_brake = True
                    actuators.left_brake = 0.0
                    actuators.right_brake = 0.0
                    return TaxiStatus(
                        arrived=True,
                        remaining_dist_m=rem_m,
                        cross_track_err_m=cross_m,
                        heading_err_deg=hdg_err_deg,
                        target_speed_kt=0.0,
                        active_segment_idx=self._seg_idx,
                    )
            else:
                self._stopped_since = None
            return TaxiStatus(
                arrived=False,
                remaining_dist_m=rem_m,
                cross_track_err_m=cross_m,
                heading_err_deg=hdg_err_deg,
                target_speed_kt=0.0,
                active_segment_idx=self._seg_idx,
            )

        if (not self.stop_at_end) and rem_m <= 2.5:
            return TaxiStatus(
                arrived=True,
                remaining_dist_m=rem_m,
                cross_track_err_m=cross_m,
                heading_err_deg=hdg_err_deg,
                target_speed_kt=self.turn_speed_kt,
                active_segment_idx=self._seg_idx,
            )

        self._stopped_since = None

        # Phase 11: Reactive ground-traffic full hold stop (never reports arrived=True while yielding!)
        if traffic_speed_cap_kt is not None and traffic_speed_cap_kt <= 0.05:
            actuators.throttle = 0.0
            actuators.rudder = self._slew(self._prev_rudder, 0.0, max_rate=2.2, dt=dt)
            self._prev_rudder = actuators.rudder
            actuators.elevator = max(0.10, actuators.elevator)
            if est.groundspeed_kt <= self.STOP_SPEED_KT:
                actuators.parking_brake = True
                actuators.left_brake = 0.0
                actuators.right_brake = 0.0
                self._prev_lbrk = 0.0
                self._prev_rbrk = 0.0
            else:
                actuators.parking_brake = False
                brk = 0.58 if est.groundspeed_kt > 1.5 else 0.72
                self._prev_lbrk = self._slew(self._prev_lbrk, brk, max_rate=3.0, dt=dt)
                self._prev_rbrk = self._slew(self._prev_rbrk, brk, max_rate=3.0, dt=dt)
                actuators.left_brake = self._prev_lbrk
                actuators.right_brake = self._prev_rbrk
            return TaxiStatus(
                arrived=False,
                remaining_dist_m=rem_m,
                cross_track_err_m=cross_m,
                heading_err_deg=hdg_err_deg,
                target_speed_kt=0.0,
                active_segment_idx=self._seg_idx,
            )

        # 1. Target speed scheduling: crisp straightaways, early deceleration before turns & stops
        target_kt = self.straight_speed_kt
        if traffic_speed_cap_kt is not None:
            target_kt = min(target_kt, max(0.0, float(traffic_speed_cap_kt)))
        if est.wind_speed_kt > 8.0:
            # Moderate straightaway speed in strong/gusty winds while preserving timely ramp-to-ramp taxi
            target_kt = min(target_kt, 6.4)

        # Anticipate upcoming turns (start slowing 48 m out, at turn speed by 28 m)
        turn_dist_m, turn_ang_deg = self._distance_to_next_turn_m(self._seg_idx, along_m)
        if turn_ang_deg >= 12.0:
            if turn_dist_m <= 28.0:
                target_kt = min(target_kt, self.turn_speed_kt)
            elif turn_dist_m <= 48.0:
                frac = (turn_dist_m - 28.0) / 20.0
                target_kt = min(target_kt, self.turn_speed_kt + frac * (target_kt - self.turn_speed_kt))

        # Keep speed strictly <= 2.8 kt whenever currently turning or significantly misaligned
        if abs(hdg_err_deg) > 10.0 or abs(est.yaw_rate_dps) > 4.2 or abs(cross_m) > 2.0:
            target_kt = min(target_kt, self.turn_speed_kt)

        # Ramp speed down smoothly approaching stop point (v = sqrt(2 a d))
        if self.stop_at_end and rem_m < 32.0:
            v_stop_kt = math.sqrt(2.0 * 0.55 * max(0.0, rem_m - 0.5)) / KT_TO_MPS
            target_kt = min(target_kt, max(1.8, v_stop_kt))

        # 2. Stanley Steering Law: delta = psi_err - atan(k_e * cross_m / (v + k_s))
        v_mps = max(0.5, est.groundspeed_mps)
        k_e = 0.85
        k_s = 2.4
        ct_corr_deg = math.degrees(math.atan2(k_e * cross_m, v_mps + k_s))
        ct_corr_deg = max(-35.0, min(35.0, ct_corr_deg))
        steer_deg = hdg_err_deg - ct_corr_deg

        # Map steering angle to rudder/nosewheel command [-1, +1] with speed-scheduled authority:
        # at straightaway speed (> 4.8 kt), limit nosewheel deflection to prevent abrupt high-speed yaw
        rudder_target = (steer_deg / 24.0) - 0.026 * est.yaw_rate_dps
        if est.groundspeed_kt < 0.8:
            max_rud = 0.35 + 0.50 * (est.groundspeed_kt / 0.8)
        elif est.groundspeed_kt > 4.5:
            # Smoothly taper steering authority from 0.85 @ 4.5 kt down to 0.24 @ >= 5.5 kt
            hi_frac = min(1.0, (est.groundspeed_kt - 4.5) / 1.0)
            max_rud = 0.85 - 0.61 * hi_frac
        else:
            max_rud = 0.85
        rudder_target = max(-max_rud, min(max_rud, rudder_target))
        self._prev_rudder = self._slew(self._prev_rudder, rudder_target, max_rate=2.2, dt=dt)
        actuators.rudder = self._prev_rudder

        # 3. Speed Governor (Throttle PI + smooth authoritative braking + differential turn braking)
        spd_err_kt = target_kt - est.groundspeed_kt
        if spd_err_kt > 0.0:
            self._speed_int = max(-0.08, min(0.40, self._speed_int + 0.045 * spd_err_kt * dt))
        else:
            self._speed_int = max(-0.05, self._speed_int + max(-0.35, 0.16 * spd_err_kt) * dt)

        in_turn_or_curve = (
            abs(est.yaw_rate_dps) > 4.2
            or abs(hdg_err_deg) > 10.5
            or (turn_ang_deg >= 12.0 and turn_dist_m <= 30.0)
        )
        if in_turn_or_curve and est.groundspeed_kt > 3.2:
            # Strict POH/ACS turn speed guard (smooth braking <= 0.65 easily holds <= 4.8 kt in gusts)
            actuators.throttle = 0.0
            sym_brake = max(0.30, min(0.65, (est.groundspeed_kt - 2.6) * 0.36))
        elif spd_err_kt >= -0.25:
            soft_ff = 0.18 if on_soft_surface else 0.0
            thr = 0.16 + soft_ff + 0.065 * spd_err_kt + self._speed_int
            if est.groundspeed_kt < 0.8 and target_kt > 1.5:
                breakaway_min = 0.52 if on_soft_surface else 0.36
                thr = max(thr, breakaway_min + max(0.0, self._speed_int * 0.7))
                actuators.throttle = max(0.0, min(0.72 if on_soft_surface else 0.58, thr))
            else:
                actuators.throttle = max(0.0, min(0.66 if on_soft_surface else 0.52, thr))
            sym_brake = 0.0
        else:
            actuators.throttle = 0.0
            sym_brake = max(0.0, min(0.58, (-spd_err_kt - 0.15) * 0.28))

        # Keep elevator neutral or slightly aft while actively braking to unload nosewheel
        if sym_brake > 0.12:
            actuators.elevator = max(0.10, actuators.elevator)

        # 4. Differential toe-brake blending for tight ramp turns (when heading error is large)
        left_brk = sym_brake
        right_brk = sym_brake
        if abs(steer_deg) > 26.0 and 1.8 < est.groundspeed_kt < 3.8 and sym_brake < 0.20:
            diff_mag = min(0.32, (abs(steer_deg) - 26.0) / 70.0)
            if steer_deg > 0.0:
                right_brk = max(right_brk, diff_mag)
            else:
                left_brk = max(left_brk, diff_mag)
            if est.groundspeed_kt < 2.8:
                actuators.throttle = min(0.40, max(actuators.throttle, 0.24))

        # Slew-rate limit toe brakes (<= 3.0/s) for smooth deceleration without strut bounce
        left_target = max(0.0, min(1.0, left_brk))
        right_target = max(0.0, min(1.0, right_brk))
        self._prev_lbrk = self._slew(self._prev_lbrk, left_target, max_rate=3.0, dt=dt)
        self._prev_rbrk = self._slew(self._prev_rbrk, right_target, max_rate=3.0, dt=dt)
        actuators.left_brake = self._prev_lbrk
        actuators.right_brake = self._prev_rbrk

        return TaxiStatus(
            arrived=False,
            remaining_dist_m=rem_m,
            cross_track_err_m=cross_m,
            heading_err_deg=hdg_err_deg,
            target_speed_kt=target_kt,
            active_segment_idx=self._seg_idx,
        )
