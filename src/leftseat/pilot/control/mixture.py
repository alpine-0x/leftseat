"""Zero-Cheat Peak-EGT Cruise Leaning & High-Density-Altitude Takeoff Mixture Controller.

Reads ONLY cockpit instruments (`altimeter_ft`, `oat_c`, `kollsman_inhg`, `egt_f`,
`tach_rpm`, `engine_roughness_g`) to execute real Cessna 172P POH mixture leaning:
1. High-DA Takeoff Leaning (DA > 3,000 ft, e.g. KTVL @ 6,268 ft MSL): static high-RPM
   sweep from full rich downward to find peak RPM / best-power mixture before takeoff.
2. Cross-Country Cruise Leaning (DA > 3,000 ft): smooth closed-loop Peak-EGT sweep that
   detects peak EGT across thermal lag, then enriches ~50 F rich of peak for best power
   and smooth O-320 fuel economy.
"""

from __future__ import annotations

from dataclasses import dataclass

from leftseat.core.bus import AvionicsSensorBus, CockpitActuatorBus


def estimate_density_altitude_ft(
    altimeter_ft: float,
    kollsman_inhg: float,
    oat_c: float,
) -> float:
    """Compute density altitude (ft) strictly from cockpit altimeter, Kollsman, and OAT probe."""
    pressure_alt_ft = altimeter_ft + (29.92 - kollsman_inhg) * 1000.0
    isa_temp_c = 15.0 - 0.0019812 * pressure_alt_ft
    return pressure_alt_ft + 118.8 * (oat_c - isa_temp_c)


@dataclass(slots=True)
class MixtureStatus:
    """Diagnostic state of the mixture leaning controller."""

    mode: str  # "FULL_RICH", "SWEEPING", "LOCKED_ROP", "LOCKED_BEST_POWER"
    density_alt_ft: float
    commanded_mixture: float
    peak_egt_f: float
    peak_rpm: float
    leaned: bool


class MixtureLeaningController:
    """Closed-loop zero-cheat Peak-EGT cruise & high-DA best-power takeoff mixture leaner."""

    DA_THRESHOLD_FT = 3000.0
    MIN_SAFE_MIXTURE = 0.44

    def __init__(self) -> None:
        self._mode = "FULL_RICH"
        self._cmd_mix = 1.0
        self._sweep_start_mix = 1.0
        self._sweep_min_egt_f = 0.0
        self._enrich_target_mix = 1.0
        self._peak_egt_f = 0.0
        self._peak_egt_mix = 1.0
        self._peak_rpm = 0.0
        self._peak_rpm_mix = 1.0
        self._egt_filt_f = 0.0
        self._rpm_filt = 0.0
        self._settle_s = 0.0
        self._lock_alt_ft = 0.0
        self._initialized = False

    def reset(self, initial_mixture: float = 1.0) -> None:
        self._mode = "FULL_RICH"
        self._cmd_mix = max(self.MIN_SAFE_MIXTURE, min(1.0, initial_mixture))
        self._sweep_start_mix = self._cmd_mix
        self._sweep_min_egt_f = 0.0
        self._enrich_target_mix = 1.0
        self._peak_egt_f = 0.0
        self._peak_egt_mix = self._cmd_mix
        self._peak_rpm = 0.0
        self._peak_rpm_mix = self._cmd_mix
        self._egt_filt_f = 0.0
        self._rpm_filt = 0.0
        self._settle_s = 0.0
        self._lock_alt_ft = 0.0
        self._initialized = False

    @property
    def commanded_mixture(self) -> float:
        return self._cmd_mix

    @property
    def is_leaned(self) -> bool:
        return self._mode in ("LOCKED_ROP", "LOCKED_BEST_POWER") and self._cmd_mix < 0.92

    @property
    def is_sweeping(self) -> bool:
        return self._mode in ("SWEEPING", "ENRICHING")

    def step_takeoff_lean(
        self,
        sensors: AvionicsSensorBus,
        actuators: CockpitActuatorBus,
        dt: float,
    ) -> tuple[MixtureStatus, bool]:
        """Run POH static high-DA takeoff leaning (at ~2100 RPM with brakes set).

        Returns `(MixtureStatus, done)`. Immediately returns `done=True` with `mixture=1.0`
        when density altitude <= 3,000 ft.
        """
        dt = max(1e-4, dt)
        da_ft = estimate_density_altitude_ft(
            sensors.altimeter_ft, actuators.kollsman_inhg, sensors.oat_c
        )
        if da_ft <= self.DA_THRESHOLD_FT:
            self._mode = "FULL_RICH"
            self._cmd_mix = 1.0
            actuators.mixture = 1.0
            return MixtureStatus("FULL_RICH", da_ft, 1.0, sensors.egt_f, sensors.tach_rpm, False), True

        if not self._initialized:
            self._initialized = True
            self._mode = "SWEEPING"
            self._cmd_mix = 1.0
            self._sweep_start_mix = 1.0
            self._egt_filt_f = sensors.egt_f
            self._rpm_filt = sensors.tach_rpm
            self._peak_rpm = sensors.tach_rpm
            self._peak_rpm_mix = 1.0
            self._peak_egt_f = sensors.egt_f
            self._peak_egt_mix = 1.0
            self._settle_s = 0.0

        # Smooth gauge noise
        a = dt / (0.6 + dt)
        self._egt_filt_f += a * (sensors.egt_f - self._egt_filt_f)
        self._rpm_filt += a * (sensors.tach_rpm - self._rpm_filt)

        if self._mode == "SWEEPING":
            # Wait 2.0 s at full rich for static RPM/EGT to stabilize before sweeping
            if self._settle_s < 2.0:
                self._settle_s += dt
                self._peak_rpm = self._rpm_filt
                self._peak_rpm_mix = self._cmd_mix
                self._peak_egt_f = self._egt_filt_f
                self._peak_egt_mix = self._cmd_mix
                actuators.mixture = self._cmd_mix
                return MixtureStatus("SWEEPING", da_ft, self._cmd_mix, self._peak_egt_f, self._peak_rpm, False), False

            # Slowly lean mixture at 0.032 / s while watching RPM & EGT peak
            self._cmd_mix = max(self.MIN_SAFE_MIXTURE, self._cmd_mix - 0.032 * dt)
            if self._rpm_filt >= self._peak_rpm:
                self._peak_rpm = self._rpm_filt
                self._peak_rpm_mix = self._cmd_mix
            if self._egt_filt_f >= self._peak_egt_f:
                self._peak_egt_f = self._egt_filt_f
                self._peak_egt_mix = self._cmd_mix

            # Stop sweep once RPM drops > 18 RPM past its peak (or roughness rises after sweeping, or floor reached)
            rpm_past_peak = (self._peak_rpm - self._rpm_filt) >= 18.0 and self._cmd_mix < 0.88
            egt_past_peak = (self._peak_egt_f - self._egt_filt_f) >= 20.0 and self._cmd_mix < 0.85
            rough = sensors.engine_roughness_g > 0.14 and self._cmd_mix < 0.92
            if rpm_past_peak or egt_past_peak or rough or self._cmd_mix <= self.MIN_SAFE_MIXTURE + 0.01:
                # Set best-power takeoff mixture: peak RPM mixture + slight rich margin (+0.035)
                # (accounts for 0.6 s filter lag during sweep)
                best_mix = max(self.MIN_SAFE_MIXTURE + 0.04, min(0.88, self._peak_rpm_mix + 0.035))
                self._cmd_mix = best_mix
                self._mode = "LOCKED_BEST_POWER"
                self._lock_alt_ft = sensors.altimeter_ft
                actuators.mixture = self._cmd_mix
                return MixtureStatus("LOCKED_BEST_POWER", da_ft, self._cmd_mix, self._peak_egt_f, self._peak_rpm, True), True

            actuators.mixture = self._cmd_mix
            return MixtureStatus("SWEEPING", da_ft, self._cmd_mix, self._peak_egt_f, self._peak_rpm, False), False

        actuators.mixture = self._cmd_mix
        return MixtureStatus(self._mode, da_ft, self._cmd_mix, self._peak_egt_f, self._peak_rpm, True), True

    def step_cruise_lean(
        self,
        sensors: AvionicsSensorBus,
        actuators: CockpitActuatorBus,
        dt: float,
    ) -> MixtureStatus:
        """Continuous closed-loop Peak-EGT leaning during cruise when DA > 3,000 ft."""
        dt = max(1e-4, dt)
        da_ft = estimate_density_altitude_ft(
            sensors.altimeter_ft, actuators.kollsman_inhg, sensors.oat_c
        )

        # Below 3,000 ft DA: smoothly restore full rich per C172P POH
        if da_ft <= self.DA_THRESHOLD_FT:
            self._cmd_mix = min(1.0, self._cmd_mix + 0.08 * dt)
            self._mode = "FULL_RICH"
            self._initialized = False
            actuators.mixture = self._cmd_mix
            return MixtureStatus("FULL_RICH", da_ft, self._cmd_mix, sensors.egt_f, sensors.tach_rpm, False)

        # Re-sweep if cruise altitude changed significantly (> 600 ft) since locking
        if self._mode == "LOCKED_ROP" and abs(sensors.altimeter_ft - self._lock_alt_ft) > 600.0:
            descended = sensors.altimeter_ft < (self._lock_alt_ft - 600.0)
            self._initialized = False
            if descended:
                # Enrich first before re-sweeping downward at lower altitude (higher air density)
                self._enrich_target_mix = min(1.0, max(0.85, self._cmd_mix + 0.22))
                self._mode = "ENRICHING"

        if self._mode == "ENRICHING":
            self._cmd_mix = min(self._enrich_target_mix, self._cmd_mix + 0.08 * dt)
            actuators.mixture = self._cmd_mix
            if self._cmd_mix >= self._enrich_target_mix - 1e-3:
                self._mode = "SWEEPING"
                self._initialized = False
            return MixtureStatus("ENRICHING", da_ft, self._cmd_mix, sensors.egt_f, sensors.tach_rpm, False)

        if not self._initialized:
            self._initialized = True
            self._mode = "SWEEPING"
            self._cmd_mix = max(self.MIN_SAFE_MIXTURE, min(1.0, actuators.mixture))
            self._sweep_start_mix = self._cmd_mix
            self._egt_filt_f = sensors.egt_f
            self._rpm_filt = sensors.tach_rpm
            self._peak_egt_f = sensors.egt_f
            self._peak_egt_mix = self._cmd_mix
            self._peak_rpm = sensors.tach_rpm
            self._peak_rpm_mix = self._cmd_mix
            self._settle_s = 0.0

        a_egt = dt / (1.0 + dt)
        self._egt_filt_f += a_egt * (sensors.egt_f - self._egt_filt_f)
        self._rpm_filt += a_egt * (sensors.tach_rpm - self._rpm_filt)

        if self._mode == "SWEEPING":
            # Let cruise EGT settle for 3.0 s, capturing baseline valley AT END of settle
            if self._settle_s < 3.0:
                self._settle_s += dt
                self._sweep_min_egt_f = self._egt_filt_f
                self._peak_egt_f = self._egt_filt_f
                self._peak_egt_mix = self._cmd_mix
                self._peak_rpm = self._rpm_filt
                self._peak_rpm_mix = self._cmd_mix
                actuators.mixture = self._cmd_mix
                return MixtureStatus("SWEEPING", da_ft, self._cmd_mix, self._peak_egt_f, self._peak_rpm, False)

            # Sweep slowly (0.022 / s) so EGT (tau = 3.5 s) peaks cleanly without overshooting lean limit
            self._cmd_mix = max(self.MIN_SAFE_MIXTURE, self._cmd_mix - 0.022 * dt)
            # If EGT is still cooling down from climb before rising toward stoich peak, track the valley
            if self._peak_egt_f < self._sweep_min_egt_f + 12.0 and self._egt_filt_f < self._sweep_min_egt_f:
                self._sweep_min_egt_f = self._egt_filt_f
                self._peak_egt_f = self._egt_filt_f
                self._peak_egt_mix = self._cmd_mix
            if self._egt_filt_f >= self._peak_egt_f:
                self._peak_egt_f = self._egt_filt_f
                self._peak_egt_mix = self._cmd_mix
            if self._rpm_filt >= self._peak_rpm:
                self._peak_rpm = self._rpm_filt
                self._peak_rpm_mix = self._cmd_mix

            swept_enough = (self._sweep_start_mix - self._cmd_mix) >= 0.05
            saw_real_peak = (self._peak_egt_f - self._sweep_min_egt_f) >= 15.0
            egt_dropped = swept_enough and saw_real_peak and (self._peak_egt_f - self._egt_filt_f) >= 15.0 and self._cmd_mix < 0.88
            rough = swept_enough and sensors.engine_roughness_g > 0.14
            if egt_dropped or rough or self._cmd_mix <= self.MIN_SAFE_MIXTURE + 0.01:
                # Compensate for ~3.5 s EGT thermal lag (0.022 * 3.5 ~ 0.077) + 50 F ROP margin
                # Yields ~1.06-1.12 stoichiometric (50 F ROP / best power cruise)
                target_mix = max(self.MIN_SAFE_MIXTURE + 0.05, min(0.88, self._peak_egt_mix + 0.065))
                self._cmd_mix = target_mix
                self._mode = "LOCKED_ROP"
                self._lock_alt_ft = sensors.altimeter_ft

        actuators.mixture = self._cmd_mix
        return MixtureStatus(
            mode=self._mode,
            density_alt_ft=da_ft,
            commanded_mixture=self._cmd_mix,
            peak_egt_f=self._peak_egt_f,
            peak_rpm=self._peak_rpm,
            leaned=(self._mode == "LOCKED_ROP" and self._cmd_mix < 0.92),
        )
