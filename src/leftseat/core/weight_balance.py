"""1982 Cessna 172P POH Section 6 Weight & Balance Envelope and CG Calculator.

Station arms match both the 1982 C172P POH Section 6 and JSBSim `c172p.xml`
(`emptywt=1500 lbs @ x=41.0 in`, `pointmass[0..4]`, `tank[0..1] @ x=56.0 in, y=+-112.0 in`)
so preflight analytical CG matches live JSBSim `inertia/cg-x-in` and `inertia/cg-y-in`
to < 0.01 in.

Lives in `leftseat.core` as published aircraft loading manifest data shared across
`sim/` (JSBSim mass-balance sync, CheckrideExaminer) and `pilot/` (preflight W&B gate,
weight-compensated V-speeds & clean aerodynamic polar).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

LBS_PER_GAL_AVGAS = 6.0
BASELINE_GROSS_WEIGHT_LBS = 1920.0

# 1982 C172P POH Section 6 limits
MAX_GROSS_NORMAL_LBS = 2400.0
MAX_GROSS_UTILITY_LBS = 2100.0
MAX_BAGGAGE_LBS = 120.0
AFT_CG_LIMIT_NORMAL_IN = 47.3
AFT_CG_LIMIT_UTILITY_IN = 40.5
FWD_CG_BASE_IN = 35.0
FWD_CG_BASE_WT_LBS = 1950.0
FWD_CG_MAX_IN = 38.5

# Station arms (inches aft of datum / lateral from centerline) matching JSBSim c172p.xml
STATION_EMPTY_X_IN = 41.0
STATION_FRONT_X_IN = 36.0
STATION_REAR_X_IN = 70.0
STATION_BAGGAGE_X_IN = 95.0
STATION_FUEL_X_IN = 56.0

STATION_LEFT_SEAT_Y_IN = -14.0
STATION_RIGHT_SEAT_Y_IN = 14.0
STATION_FUEL_LEFT_Y_IN = -112.0
STATION_FUEL_RIGHT_Y_IN = 112.0


def forward_cg_limit_in(gross_weight_lbs: float) -> float:
    """1982 C172P POH Section 6 forward CG limit (in) as a function of gross weight."""
    if gross_weight_lbs <= FWD_CG_BASE_WT_LBS:
        return FWD_CG_BASE_IN
    slope = (FWD_CG_MAX_IN - FWD_CG_BASE_IN) / (MAX_GROSS_NORMAL_LBS - FWD_CG_BASE_WT_LBS)
    return FWD_CG_BASE_IN + slope * (gross_weight_lbs - FWD_CG_BASE_WT_LBS)


@dataclass(frozen=True, slots=True)
class WeightAndBalanceReport:
    """Evaluated C172P weight, CG, POH Normal/Utility envelope status, and speed scale."""

    gross_weight_lbs: float
    cg_x_in: float
    cg_y_in: float
    forward_limit_in: float
    aft_limit_in: float
    within_normal_envelope: bool
    within_utility_envelope: bool
    violation_reason: str | None
    speed_scale_factor: float


@dataclass(frozen=True, slots=True)
class WeightAndBalanceConfig:
    """Preflight passenger, baggage, and airframe loading manifest for 1982 C172P."""

    empty_weight_lbs: float = 1500.0
    empty_cg_x_in: float = STATION_EMPTY_X_IN
    pilot_lbs: float = 180.0
    copilot_lbs: float = 0.0
    rear_left_pax_lbs: float = 0.0
    rear_right_pax_lbs: float = 0.0
    baggage_lbs: float = 0.0

    def pointmass_weights_lbs(self) -> tuple[float, float, float, float, float]:
        """Return JSBSim `pointmass[0..4]` weights (Pilot, Co-Pilot, Rear L, Rear R, Baggage)."""
        return (
            max(0.0, float(self.pilot_lbs)),
            max(0.0, float(self.copilot_lbs)),
            max(0.0, float(self.rear_left_pax_lbs)),
            max(0.0, float(self.rear_right_pax_lbs)),
            max(0.0, float(self.baggage_lbs)),
        )

    def evaluate(
        self,
        fuel_left_gal: float = 20.0,
        fuel_right_gal: float = 20.0,
    ) -> WeightAndBalanceReport:
        """Compute total weight, longitudinal/lateral CG, and POH Section 6 envelope compliance."""
        w_empty = max(0.0, float(self.empty_weight_lbs))
        w_pilot, w_copilot, w_rl, w_rr, w_bag = self.pointmass_weights_lbs()
        w_fl = max(0.0, float(fuel_left_gal)) * LBS_PER_GAL_AVGAS
        w_fr = max(0.0, float(fuel_right_gal)) * LBS_PER_GAL_AVGAS

        gross = w_empty + w_pilot + w_copilot + w_rl + w_rr + w_bag + w_fl + w_fr
        if gross <= 1e-6:
            return WeightAndBalanceReport(
                gross_weight_lbs=0.0,
                cg_x_in=self.empty_cg_x_in,
                cg_y_in=0.0,
                forward_limit_in=FWD_CG_BASE_IN,
                aft_limit_in=AFT_CG_LIMIT_NORMAL_IN,
                within_normal_envelope=False,
                within_utility_envelope=False,
                violation_reason="INVALID_ZERO_GROSS_WEIGHT",
                speed_scale_factor=1.0,
            )

        moment_x = (
            w_empty * self.empty_cg_x_in
            + (w_pilot + w_copilot) * STATION_FRONT_X_IN
            + (w_rl + w_rr) * STATION_REAR_X_IN
            + w_bag * STATION_BAGGAGE_X_IN
            + (w_fl + w_fr) * STATION_FUEL_X_IN
        )
        moment_y = (
            w_pilot * STATION_LEFT_SEAT_Y_IN
            + w_copilot * STATION_RIGHT_SEAT_Y_IN
            + w_rl * STATION_LEFT_SEAT_Y_IN
            + w_rr * STATION_RIGHT_SEAT_Y_IN
            + w_fl * STATION_FUEL_LEFT_Y_IN
            + w_fr * STATION_FUEL_RIGHT_Y_IN
        )
        cg_x = moment_x / gross
        cg_y = moment_y / gross
        fwd_lim = forward_cg_limit_in(gross)
        aft_lim = AFT_CG_LIMIT_NORMAL_IN

        reasons: list[str] = []
        if gross > MAX_GROSS_NORMAL_LBS + 1e-6:
            reasons.append(f"OVERWEIGHT_{gross:.0f}_GT_{MAX_GROSS_NORMAL_LBS:.0f}LBS")
        if w_bag > MAX_BAGGAGE_LBS + 1e-6:
            reasons.append(f"BAGGAGE_EXCEEDED_{w_bag:.0f}_GT_{MAX_BAGGAGE_LBS:.0f}LBS")
        if cg_x < fwd_lim - 1e-6:
            reasons.append(f"CG_FORWARD_{cg_x:.2f}_LT_{fwd_lim:.2f}IN")
        if cg_x > aft_lim + 1e-6:
            reasons.append(f"CG_AFT_{cg_x:.2f}_GT_{aft_lim:.2f}IN")

        violation = "; ".join(reasons) if reasons else None
        within_normal = violation is None
        within_utility = (
            within_normal
            and gross <= MAX_GROSS_UTILITY_LBS + 1e-6
            and cg_x <= AFT_CG_LIMIT_UTILITY_IN + 1e-6
            and w_rl <= 1e-6
            and w_rr <= 1e-6
            and w_bag <= 1e-6
        )
        speed_scale = math.sqrt(max(1200.0, gross) / BASELINE_GROSS_WEIGHT_LBS)
        return WeightAndBalanceReport(
            gross_weight_lbs=gross,
            cg_x_in=cg_x,
            cg_y_in=cg_y,
            forward_limit_in=fwd_lim,
            aft_limit_in=aft_lim,
            within_normal_envelope=within_normal,
            within_utility_envelope=within_utility,
            violation_reason=violation,
            speed_scale_factor=speed_scale,
        )
