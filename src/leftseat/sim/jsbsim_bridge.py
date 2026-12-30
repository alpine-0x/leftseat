"""120 Hz JSBSim 6-DOF Cessna 172P aerodynamics & tricycle landing-gear wrapper.

Couples JSBSim's validated `c172p` airframe/gear/propwash physics to LeftSeat's
study-level `LycomingO320Engine` and `ElectricalSystem`.
Uses cached `FGPropertyNode` handles for 200x+ real-time headless execution.
"""

from __future__ import annotations

import math

import jsbsim

from leftseat.core.bus import CockpitActuatorBus
from leftseat.sim.electrical import ElectricalOutput
from leftseat.sim.engine_o320 import EngineOutput
from leftseat.sim.truth import EnvironmentState, SimTruthState

FPS_TO_KT = 0.5924838
LBS_PER_GAL_AVGAS = 6.0
PSF_PER_INHG = 70.7262


class JSBSimBridge:
    """Thin, fast 120 Hz wrapper around JSBSim's `c172p` 6-DOF model."""

    DEFAULT_DT = 1.0 / 120.0

    def __init__(self, dt: float = DEFAULT_DT) -> None:
        self.dt = dt
        self.fdm = jsbsim.FGFDMExec(None)
        self.fdm.set_debug_level(0)
        ok = self.fdm.load_model("c172p")
        if not ok:
            raise RuntimeError("Failed to load JSBSim 'c172p' aircraft model")
        self.fdm.set_dt(self.dt)
        self._jsb_engine_running = False
        self.sim_time_s = 0.0
        self._last_env_sig: tuple[float, float, float, float, float, float] | None = None

        # Cache direct FGPropertyNode handles to avoid per-step string tree lookups
        pm = self.fdm.get_property_manager()
        self._n_ail = pm.get_node("fcs/aileron-cmd-norm")
        self._n_ele = pm.get_node("fcs/elevator-cmd-norm")
        self._n_trim = pm.get_node("fcs/pitch-trim-cmd-norm")
        self._n_rud = pm.get_node("fcs/rudder-cmd-norm")
        self._n_steer = pm.get_node("fcs/steer-cmd-norm")
        self._n_flap = pm.get_node("fcs/flap-cmd-norm")
        self._n_lbrk = pm.get_node("fcs/left-brake-cmd-norm")
        self._n_rbrk = pm.get_node("fcs/right-brake-cmd-norm")
        self._n_thr = pm.get_node("fcs/throttle-cmd-norm")
        self._n_mix = pm.get_node("fcs/mixture-cmd-norm")
        self._n_mag = pm.get_node("propulsion/magneto_cmd")
        self._n_set_run_all = pm.get_node("propulsion/set-running")
        self._n_set_run_0 = pm.get_node("propulsion/engine/set-running")
        self._n_tank0 = pm.get_node("propulsion/tank/contents-lbs")
        self._n_tank1 = pm.get_node("propulsion/tank[1]/contents-lbs")

        self._n_terr = pm.get_node("position/terrain-elevation-asl-ft")
        self._n_psl = pm.get_node("atmosphere/P-sl-psf")
        self._n_dt_sl = pm.get_node("atmosphere/SL-graded-delta-T")
        self._n_wn = pm.get_node("atmosphere/wind-north-fps")
        self._n_we = pm.get_node("atmosphere/wind-east-fps")
        self._n_wd = pm.get_node("atmosphere/wind-down-fps")

        # Output nodes
        self._n_lat = pm.get_node("position/lat-geod-deg")
        self._n_lon = pm.get_node("position/long-gc-deg")
        self._n_hsl = pm.get_node("position/h-sl-ft")
        self._n_hagl = pm.get_node("position/h-agl-ft")
        self._n_psi = pm.get_node("attitude/psi-deg")
        self._n_theta = pm.get_node("attitude/theta-deg")
        self._n_phi = pm.get_node("attitude/phi-deg")
        self._n_vtrue = pm.get_node("velocities/vtrue-kts")
        self._n_vn = pm.get_node("velocities/v-north-fps")
        self._n_ve = pm.get_node("velocities/v-east-fps")
        self._n_hdot = pm.get_node("velocities/h-dot-fps")
        self._n_alpha = pm.get_node("aero/alpha-deg")
        self._n_beta = pm.get_node("aero/beta-deg")
        self._n_p = pm.get_node("velocities/p-rad_sec")
        self._n_q = pm.get_node("velocities/q-rad_sec")
        self._n_r = pm.get_node("velocities/r-rad_sec")
        self._n_ax = pm.get_node("accelerations/a-pilot-x-ft_sec2")
        self._n_ay = pm.get_node("accelerations/a-pilot-y-ft_sec2")
        self._n_az = pm.get_node("accelerations/a-pilot-z-ft_sec2")
        self._n_nz = pm.get_node("forces/load-factor")
        self._n_wow = pm.get_node("gear/wow")
        self._n_p_psf = pm.get_node("atmosphere/P-psf")
        self._n_qbar = pm.get_node("aero/qbar-psf")
        self._n_rho = pm.get_node("atmosphere/rho-slugs_ft3")

    def reset_parked(
        self,
        lat_deg: float = 37.4611,
        lon_deg: float = -122.1150,
        field_elevation_ft: float = 4.0,
        heading_true_deg: float = 310.0,
        env: EnvironmentState | None = None,
        fuel_left_gal: float = 20.0,
        fuel_right_gal: float = 20.0,
        settle_seconds: float = 1.0,
    ) -> SimTruthState:
        """Initialize the C172P parked cold-and-dark on the ramp and settle gear struts."""
        self.sim_time_s = 0.0
        self._jsb_engine_running = False
        self._last_env_sig = None

        self.fdm.reset_to_initial_conditions(0)
        self.fdm.set_dt(self.dt)
        self.fdm["ic/lat-geod-deg"] = lat_deg
        self.fdm["ic/long-gc-deg"] = lon_deg
        self.fdm["ic/terrain-elevation-ft"] = field_elevation_ft
        self.fdm["ic/h-agl-ft"] = 4.36  # C172P static resting CG height above ground
        self.fdm["ic/psi-true-deg"] = heading_true_deg
        self.fdm["ic/theta-deg"] = 2.6
        self.fdm["ic/phi-deg"] = 0.0
        self.fdm["ic/vc-kts"] = 0.0
        self.fdm["ic/u-fps"] = 0.0
        self.fdm["ic/v-fps"] = 0.0
        self.fdm["ic/w-fps"] = 0.0
        self.fdm.run_ic()

        # Freeze JSBSim internal fuel burn; we sync tank weights from LycomingO320Engine
        self.fdm["propulsion/fuel_freeze"] = 1
        self._n_tank0.set_double_value(fuel_left_gal * LBS_PER_GAL_AVGAS)
        self._n_tank1.set_double_value(fuel_right_gal * LBS_PER_GAL_AVGAS)

        # Engine off, parking brake locked
        self._n_mag.set_double_value(0.0)
        self._n_mix.set_double_value(0.0)
        self._n_thr.set_double_value(0.0)
        self._n_set_run_0.set_double_value(0.0)
        self._n_lbrk.set_double_value(1.0)
        self._n_rbrk.set_double_value(1.0)
        self._n_flap.set_double_value(0.0)

        if env is not None:
            self._apply_environment(env)

        steps = max(1, int(round(settle_seconds / self.dt)))
        for _ in range(steps):
            self.fdm.run()

        return self.read_truth(env or EnvironmentState(field_elevation_ft=field_elevation_ft))

    def _apply_environment(self, env: EnvironmentState) -> None:
        sig = (
            env.field_elevation_ft,
            env.static_pressure_inhg,
            env.oat_c,
            env.wind_north_fps,
            env.wind_east_fps,
            env.wind_down_fps,
        )
        if sig == self._last_env_sig:
            return
        self._last_env_sig = sig
        self._n_terr.set_double_value(env.field_elevation_ft)
        self._n_psl.set_double_value(env.static_pressure_inhg * PSF_PER_INHG)
        # Convert ambient OAT at field elevation to ISA sea-level delta-T (°F)
        t_isa_field_c = 15.0 - 0.0019812 * env.field_elevation_ft
        self._n_dt_sl.set_double_value((env.oat_c - t_isa_field_c) * 1.8)
        self._n_wn.set_double_value(env.wind_north_fps)
        self._n_we.set_double_value(env.wind_east_fps)
        self._n_wd.set_double_value(env.wind_down_fps)

    def step(
        self,
        actuators: CockpitActuatorBus,
        elec: ElectricalOutput,
        engine: EngineOutput,
        env: EnvironmentState,
    ) -> SimTruthState:
        """Advance JSBSim 6-DOF aerodynamics & gear by one `self.dt` tick."""
        self._apply_environment(env)

        # Primary flight surfaces (mapping CockpitActuatorBus signs -> JSBSim c172p signs)
        # Note: in JSBSim c172p.xml, fcs/rudder-cmd-norm +1 gives LEFT yaw (Cndr < 0),
        # while fcs/steer-cmd-norm +1 turns nosewheel RIGHT.
        self._n_ail.set_double_value(actuators.aileron)
        self._n_ele.set_double_value(-actuators.elevator)
        self._n_trim.set_double_value(-actuators.elevator_trim)
        self._n_rud.set_double_value(-actuators.rudder)
        self._n_steer.set_double_value(actuators.rudder)

        # Electric flap actuator position drives JSBSim flap aero (0..30 deg -> 0..1)
        self._n_flap.set_double_value(max(0.0, min(1.0, elec.flaps_deg / 30.0)))

        # Brakes (parking brake locks both main gear brakes to 1.0)
        if actuators.parking_brake:
            self._n_lbrk.set_double_value(1.0)
            self._n_rbrk.set_double_value(1.0)
        else:
            self._n_lbrk.set_double_value(actuators.left_brake)
            self._n_rbrk.set_double_value(actuators.right_brake)

        # Sync fuel tank masses for accurate gross weight & lateral CG
        self._n_tank0.set_double_value(max(0.1, engine.fuel_left_gal * LBS_PER_GAL_AVGAS))
        self._n_tank1.set_double_value(max(0.1, engine.fuel_right_gal * LBS_PER_GAL_AVGAS))

        # Couple study-level O-320 power/running state to JSBSim McCauley propeller.
        # Normalize engine.bhp by air density ratio so JSBSim does not double-count
        # altitude density lapse, and scale JSBSim internal mixture to best-power AFR.
        if engine.running and engine.bhp > 0.5:
            sigma = max(0.35, min(1.25, self._n_rho.get_double_value() / 0.0023769))
            jsb_mix = max(0.35, min(1.0, 0.90 * sigma))
            bhp_sl_equiv = engine.bhp / sigma
            frac = max(0.0, min(1.0, (bhp_sl_equiv - 3.0) / 155.0))
            power_norm = frac ** 0.55 if frac > 0.0 else 0.0
            if not self._jsb_engine_running:
                self._n_mag.set_double_value(3.0)
                self._n_mix.set_double_value(jsb_mix)
                self._n_set_run_all.set_double_value(-1.0)
                self._jsb_engine_running = True
            self._n_mag.set_double_value(3.0)
            self._n_mix.set_double_value(jsb_mix)
            self._n_thr.set_double_value(power_norm)
        else:
            if self._jsb_engine_running:
                self._n_set_run_0.set_double_value(0.0)
                self._jsb_engine_running = False
            self._n_mag.set_double_value(0.0)
            self._n_mix.set_double_value(0.0)
            self._n_thr.set_double_value(0.0)

        self.fdm.run()
        self.sim_time_s += self.dt
        return self.read_truth(env)

    def read_truth(self, env: EnvironmentState) -> SimTruthState:
        """Extract 6-DOF kinematics and atmosphere into a `SimTruthState` snapshot."""
        vn = self._n_vn.get_double_value()
        ve = self._n_ve.get_double_value()
        gs_fps = math.hypot(vn, ve)
        heading_deg = self._n_psi.get_double_value() % 360.0
        track_deg = math.degrees(math.atan2(ve, vn)) % 360.0 if gs_fps > 1.0 else heading_deg

        qbar = max(0.0, self._n_qbar.get_double_value())
        ias_true_kt = math.sqrt(2.0 * qbar / 0.0023769) * FPS_TO_KT

        return SimTruthState(
            sim_time_s=self.sim_time_s,
            lat_deg=self._n_lat.get_double_value(),
            lon_deg=self._n_lon.get_double_value(),
            alt_msl_ft=self._n_hsl.get_double_value(),
            alt_agl_ft=max(0.0, self._n_hagl.get_double_value()),
            heading_true_deg=heading_deg,
            pitch_deg=self._n_theta.get_double_value(),
            roll_deg=self._n_phi.get_double_value(),
            tas_kt=self._n_vtrue.get_double_value(),
            ias_true_kt=ias_true_kt,
            groundspeed_kt=gs_fps * FPS_TO_KT,
            track_true_deg=track_deg,
            vertical_speed_fpm=self._n_hdot.get_double_value() * 60.0,
            alpha_deg=self._n_alpha.get_double_value(),
            beta_deg=self._n_beta.get_double_value(),
            p_rad_s=self._n_p.get_double_value(),
            q_rad_s=self._n_q.get_double_value(),
            r_rad_s=self._n_r.get_double_value(),
            ax_body_fps2=self._n_ax.get_double_value(),
            ay_body_fps2=self._n_ay.get_double_value(),
            az_body_fps2=self._n_az.get_double_value(),
            load_factor_g=self._n_nz.get_double_value(),
            weight_on_wheels=self._n_wow.get_double_value() > 0.5,
            static_pressure_psf=self._n_p_psf.get_double_value(),
            dynamic_pressure_psf=qbar,
            air_density_slug_ft3=self._n_rho.get_double_value(),
            env=env,
        )
