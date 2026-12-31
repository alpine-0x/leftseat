"""120 Hz JSBSim 6-DOF Cessna 172P aerodynamics & tricycle landing-gear wrapper.

Couples JSBSim's validated `c172p` airframe/gear/propwash physics to LeftSeat's
study-level `LycomingO320Engine` and `ElectricalSystem`.
Uses cached `FGPropertyNode` handles for 200x+ real-time headless execution.
"""

from __future__ import annotations

import hashlib
import math
import tempfile
from pathlib import Path

import jsbsim

from leftseat.core.airport import resolve_surface_friction
from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.weight_balance import WeightAndBalanceConfig
from leftseat.sim.electrical import ElectricalOutput
from leftseat.sim.engine_o320 import EngineOutput
from leftseat.sim.truth import EnvironmentState, SimTruthState

FPS_TO_KT = 0.5924838
LBS_PER_GAL_AVGAS = 6.0
PSF_PER_INHG = 70.7262

_PATCHED_AIRCRAFT_DIR: Path | None = None

_CMALPHA_TABLE = """<table>
                        <independentVar>aero/alpha-rad</independentVar>
                        <tableData>
                           -3.1416    0.0000
                           -1.5708    0.0000
                           -0.7854   -0.3500
                           -0.5000   -0.5000
                            0.5000    0.5000
                            0.7854    0.3500
                            1.5708    0.0000
                            3.1416    0.0000
                        </tableData>
                    </table>"""


_ICE_POINTMASS_XML = """        <pointmass name="AirframeIce">
            <weight unit="LBS"> 0 </weight>
            <location unit="IN">
                <x> 42 </x>
                <y>  0 </y>
                <z> 48 </z>
            </location>
        </pointmass>
    </mass_balance>"""

_ICE_AERO_PROPERTIES_XML = """<aerodynamics>
        <property value="1.0">aero/ice-cl-factor</property>
        <property value="0.0">aero/ice-cd-delta</property>
        <property value="0.0">aero/extra-axial-drag-lbs</property>"""

_ICE_AND_PROP_DRAG_XML = """            <function name="aero/coefficient/CDice">
                <description>Structural_airframe_ice_parasite_drag</description>
                <product>
                    <property>aero/qbar-psf</property>
                    <property>metrics/Sw-sqft</property>
                    <property>aero/ice-cd-delta</property>
                </product>
            </function>
            <function name="aero/coefficient/Dprop_extra">
                <description>Windmilling_propeller_extra_drag_lbs</description>
                <property>aero/extra-axial-drag-lbs</property>
            </function>
        </axis>"""


def _get_patched_c172p_aircraft_dir() -> tuple[Path, Path]:
    """Return `(jsbsim_default_root, patched_aircraft_dir)` with Phase 10 aero/ice/mass patches.

    Patches upstream JSBSim `c172p.xml`:
    1. Replaces `qbar-psf` with `qbarUW-psf` in `CLadot`/`Cmadot`/`Cmalpha` + tabled `Cmalpha`
       to eliminate ground-wind singularities while preserving airborne aerodynamics.
    2. Adds `AirframeIce` distributed pointmass (`pointmass[5]`), `aero/ice-cl-factor` on
       `CLwbh`/`CLDf`, `aero/ice-cd-delta` in `CDice`, and `aero/extra-axial-drag-lbs` in
       `Dprop_extra` (defaults `1.0, 0.0, 0.0` -> bit-for-bit clean flight when un-iced).
    """
    global _PATCHED_AIRCRAFT_DIR
    default_root = Path(jsbsim.get_default_root_dir())
    if _PATCHED_AIRCRAFT_DIR is not None and (_PATCHED_AIRCRAFT_DIR / "c172p" / "c172p.xml").exists():
        return default_root, _PATCHED_AIRCRAFT_DIR

    src_xml = (default_root / "aircraft" / "c172p" / "c172p.xml").read_text(encoding="utf-8")
    patched = src_xml
    for fn_name in ("aero/coefficient/CLadot", "aero/coefficient/Cmadot", "aero/coefficient/Cmalpha"):
        marker = f'<function name="{fn_name}">'
        idx = patched.find(marker)
        if idx == -1:
            continue
        end_idx = patched.find("</function>", idx)
        if end_idx == -1:
            continue
        block = patched[idx:end_idx]
        block = block.replace("<property>aero/qbar-psf</property>", "<property>aero/qbarUW-psf</property>", 1)
        if fn_name == "aero/coefficient/Cmalpha":
            block = block.replace("<property>aero/alpha-rad</property>", _CMALPHA_TABLE, 1)
        patched = patched[:idx] + block + patched[end_idx:]

    # Phase 10: Add AirframeIce pointmass[5]
    patched = patched.replace("</mass_balance>", _ICE_POINTMASS_XML, 1)

    # Phase 10: Declare aero/ice-cl-factor, aero/ice-cd-delta, aero/extra-axial-drag-lbs
    patched = patched.replace("<aerodynamics>", _ICE_AERO_PROPERTIES_XML, 1)

    # Phase 10: Multiply CLwbh and CLDf by aero/ice-cl-factor
    for fn_name in ("aero/coefficient/CLwbh", "aero/coefficient/CLDf"):
        marker = f'<function name="{fn_name}">'
        idx = patched.find(marker)
        if idx == -1:
            continue
        end_idx = patched.find("</function>", idx)
        if end_idx == -1:
            continue
        block = patched[idx:end_idx]
        block = block.replace(
            "<product>",
            "<product>\n                    <property>aero/ice-cl-factor</property>",
            1,
        )
        patched = patched[:idx] + block + patched[end_idx:]

    # Phase 10: Add CDice and Dprop_extra inside <axis name="DRAG">
    drag_idx = patched.find('<axis name="DRAG">')
    if drag_idx != -1:
        drag_end = patched.find("</axis>", drag_idx)
        if drag_end != -1:
            patched = patched[:drag_end] + _ICE_AND_PROP_DRAG_XML + patched[drag_end + len("</axis>") :]

    digest = hashlib.sha256(patched.encode("utf-8")).hexdigest()[:12]
    out_root = Path(tempfile.gettempdir()) / f"leftseat_jsbsim_{digest}"
    ac_dir = out_root / "c172p"
    xml_out = ac_dir / "c172p.xml"
    if not xml_out.exists():
        ac_dir.mkdir(parents=True, exist_ok=True)
        tmp_out = ac_dir / f"c172p.xml.tmp.{digest}"
        tmp_out.write_text(patched, encoding="utf-8")
        tmp_out.replace(xml_out)
    _PATCHED_AIRCRAFT_DIR = out_root
    return default_root, out_root


class JSBSimBridge:
    """Thin, fast 120 Hz wrapper around JSBSim's `c172p` 6-DOF model."""

    DEFAULT_DT = 1.0 / 120.0

    def __init__(self, dt: float = DEFAULT_DT) -> None:
        self.dt = dt
        default_root, patched_aircraft_dir = _get_patched_c172p_aircraft_dir()
        self.fdm = jsbsim.FGFDMExec(str(default_root))
        self.fdm.set_debug_level(0)
        self.fdm.set_aircraft_path(str(patched_aircraft_dir))
        ok = self.fdm.load_model("c172p")
        if not ok:
            raise RuntimeError("Failed to load JSBSim 'c172p' aircraft model")
        self.fdm.set_dt(self.dt)
        self._jsb_engine_running = False
        self.sim_time_s = 0.0
        self._last_env_sig: tuple[float, float, float, float, float, float] | None = None
        self._last_surface_sig: tuple[str, bool] | None = None
        self._cur_rolling_friction = 0.020
        self._cur_static_friction = 0.80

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

        # Phase 10: Structural icing, windmilling prop drag, W&B mass-balance & surface gear friction
        self._n_ice_cl = pm.get_node("aero/ice-cl-factor")
        self._n_ice_cd = pm.get_node("aero/ice-cd-delta")
        self._n_extra_drag = pm.get_node("aero/extra-axial-drag-lbs")
        self._n_fbx_prop = pm.get_node("forces/fbx-prop-lbs")
        self._n_pm_wts = (
            pm.get_node("inertia/pointmass-weight-lbs"),
            pm.get_node("inertia/pointmass-weight-lbs[1]"),
            pm.get_node("inertia/pointmass-weight-lbs[2]"),
            pm.get_node("inertia/pointmass-weight-lbs[3]"),
            pm.get_node("inertia/pointmass-weight-lbs[4]"),
            pm.get_node("inertia/pointmass-weight-lbs[5]"),
        )
        self._n_weight_lbs = pm.get_node("inertia/weight-lbs")
        self._n_cg_x = pm.get_node("inertia/cg-x-in")
        self._n_cg_y = pm.get_node("inertia/cg-y-in")
        self._gear_nodes = tuple(
            (
                pm.get_node(f"{pfx}/rolling_friction_coeff"),
                pm.get_node(f"{pfx}/static_friction_coeff"),
                pm.get_node(f"{pfx}/dynamic_friction_coeff"),
                pm.get_node(f"{pfx}/bumpiness"),
            )
            for pfx in ("gear/unit", "gear/unit[1]", "gear/unit[2]")
        )

    def apply_weight_balance(
        self,
        weight_balance: WeightAndBalanceConfig | None,
        airframe_ice_fraction: float = 0.0,
    ) -> None:
        """Sync cabin/baggage pointmasses [0..4] and distributed airframe ice mass [5] to JSBSim."""
        wb = weight_balance if weight_balance is not None else WeightAndBalanceConfig()
        wts = wb.pointmass_weights_lbs()
        for i in range(5):
            self._n_pm_wts[i].set_double_value(wts[i])
        ice_lbs = 65.0 * max(0.0, min(1.0, airframe_ice_fraction))
        self._n_pm_wts[5].set_double_value(ice_lbs)

    def _apply_surface_friction(self, surface_type: str, surface_wet: bool) -> None:
        sig = (surface_type, surface_wet)
        if sig == self._last_surface_sig:
            return
        self._last_surface_sig = sig
        prof = resolve_surface_friction(surface_type, wet=surface_wet)
        self._cur_rolling_friction = prof.rolling_friction
        self._cur_static_friction = prof.static_friction
        for n_roll, n_stat, n_dyn, n_bump in self._gear_nodes:
            n_roll.set_double_value(prof.rolling_friction)
            n_stat.set_double_value(prof.static_friction)
            n_dyn.set_double_value(prof.dynamic_friction)
            n_bump.set_double_value(prof.bumpiness)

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
        weight_balance: WeightAndBalanceConfig | None = None,
        airframe_ice_fraction: float = 0.0,
    ) -> SimTruthState:
        """Initialize the C172P parked cold-and-dark on the ramp and settle gear struts."""
        self.sim_time_s = 0.0
        self._jsb_engine_running = False
        self._last_env_sig = None
        self._last_surface_sig = None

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
        self.apply_weight_balance(weight_balance, airframe_ice_fraction=airframe_ice_fraction)
        ice_cl = 1.0 - 0.28 * max(0.0, min(1.0, airframe_ice_fraction))
        ice_cd = 0.023 * max(0.0, min(1.0, airframe_ice_fraction))
        self._n_ice_cl.set_double_value(ice_cl)
        self._n_ice_cd.set_double_value(ice_cd)
        self._n_extra_drag.set_double_value(0.0)
        if env is not None:
            self._apply_surface_friction(env.surface_type, env.surface_wet)
        else:
            self._apply_surface_friction("ASPHALT", False)

        # Engine off, parking brake locked
        self._n_mag.set_double_value(0.0)
        self._n_mix.set_double_value(0.0)
        self._n_thr.set_double_value(0.0)
        self._n_set_run_0.set_double_value(0.0)
        self._n_lbrk.set_double_value(1.0)
        self._n_rbrk.set_double_value(1.0)
        self._n_flap.set_double_value(0.0)

        # Settle landing-gear struts cleanly before applying full surface wind so
        # strong tailwinds cannot nudge the parked aircraft before brakes load the tires
        if env is not None:
            calm_settle = EnvironmentState(
                oat_c=env.oat_c,
                dewpoint_c=env.dewpoint_c,
                relative_humidity=env.relative_humidity,
                static_pressure_inhg=env.static_pressure_inhg,
                field_elevation_ft=env.field_elevation_ft,
                mag_variation_deg=env.mag_variation_deg,
                visible_moisture=env.visible_moisture,
            )
            self._apply_environment(calm_settle)

        settle_calm_steps = max(1, int(round(0.4 / self.dt)))
        for _ in range(settle_calm_steps):
            self.fdm.run()

        if env is not None:
            self._apply_environment(env)

        steps = max(1, int(round(settle_seconds / self.dt)))
        for _ in range(steps):
            self.fdm.run()

        return self.read_truth(env or EnvironmentState(field_elevation_ft=field_elevation_ft))

    def reset_airborne(
        self,
        lat_deg: float = 37.4611,
        lon_deg: float = -122.1150,
        alt_msl_ft: float = 1000.0,
        ias_kt: float = 85.0,
        heading_true_deg: float = 324.0,
        pitch_deg: float = 1.0,
        roll_deg: float = 0.0,
        flaps_deg: float = 0.0,
        throttle: float = 0.65,
        field_elevation_ft: float = 4.0,
        env: EnvironmentState | None = None,
        fuel_left_gal: float = 20.0,
        fuel_right_gal: float = 20.0,
        weight_balance: WeightAndBalanceConfig | None = None,
        airframe_ice_fraction: float = 0.0,
    ) -> SimTruthState:
        """Initialize the C172P airborne at a specified pose and speed for GNC unit tests."""
        self.sim_time_s = 0.0
        self._jsb_engine_running = False
        self._last_env_sig = None
        self._last_surface_sig = None

        self.fdm.reset_to_initial_conditions(0)
        self.fdm.set_dt(self.dt)
        self.fdm["ic/lat-geod-deg"] = lat_deg
        self.fdm["ic/long-gc-deg"] = lon_deg
        self.fdm["ic/terrain-elevation-ft"] = field_elevation_ft
        self.fdm["ic/h-sl-ft"] = alt_msl_ft
        self.fdm["ic/psi-true-deg"] = heading_true_deg
        self.fdm["ic/theta-deg"] = pitch_deg
        self.fdm["ic/phi-deg"] = roll_deg
        self.fdm["ic/vc-kts"] = ias_kt
        self.fdm.run_ic()

        self.fdm["propulsion/fuel_freeze"] = 1
        self._n_tank0.set_double_value(fuel_left_gal * LBS_PER_GAL_AVGAS)
        self._n_tank1.set_double_value(fuel_right_gal * LBS_PER_GAL_AVGAS)
        self.apply_weight_balance(weight_balance, airframe_ice_fraction=airframe_ice_fraction)
        ice_f = max(0.0, min(1.0, airframe_ice_fraction))
        self._n_ice_cl.set_double_value(1.0 - 0.28 * ice_f)
        self._n_ice_cd.set_double_value(0.023 * ice_f)
        self._n_extra_drag.set_double_value(0.0)
        if env is not None:
            self._apply_surface_friction(env.surface_type, env.surface_wet)
        else:
            self._apply_surface_friction("ASPHALT", False)
        self._n_lbrk.set_double_value(0.0)
        self._n_rbrk.set_double_value(0.0)
        self._n_flap.set_double_value(max(0.0, min(1.0, flaps_deg / 30.0)))
        self._n_mag.set_double_value(3.0)
        self._n_mix.set_double_value(0.90)
        self._n_thr.set_double_value(max(0.0, min(1.0, throttle)))
        self._n_set_run_all.set_double_value(-1.0)
        self._jsb_engine_running = True

        if env is not None:
            self._apply_environment(env)

        return self.read_truth(env or EnvironmentState(field_elevation_ft=field_elevation_ft))

    def _apply_environment(self, env: EnvironmentState) -> None:
        if env.isa_delta_t_c is not None:
            dt_sl_f = env.isa_delta_t_c * 1.8
        else:
            # Convert ambient OAT at field elevation to ISA sea-level delta-T (°F)
            t_isa_field_c = 15.0 - 0.0019812 * env.field_elevation_ft
            dt_sl_f = (env.oat_c - t_isa_field_c) * 1.8
        sig = (
            env.field_elevation_ft,
            env.static_pressure_inhg,
            dt_sl_f,
            env.wind_north_fps,
            env.wind_east_fps,
            env.wind_down_fps,
        )
        if sig == self._last_env_sig:
            return
        self._last_env_sig = sig
        self._n_terr.set_double_value(env.field_elevation_ft)
        self._n_psl.set_double_value(env.static_pressure_inhg * PSF_PER_INHG)
        self._n_dt_sl.set_double_value(dt_sl_f)
        self._n_wn.set_double_value(env.wind_north_fps)
        self._n_we.set_double_value(env.wind_east_fps)
        self._n_wd.set_double_value(env.wind_down_fps)

    def step(
        self,
        actuators: CockpitActuatorBus,
        elec: ElectricalOutput,
        engine: EngineOutput,
        env: EnvironmentState,
        read_full_truth: bool = True,
        trim_override: float | None = None,
        airframe_ice_fraction: float = 0.0,
    ) -> SimTruthState | None:
        """Advance JSBSim 6-DOF aerodynamics & gear by one `self.dt` tick."""
        self._apply_environment(env)
        self._apply_surface_friction(env.surface_type, env.surface_wet)

        # Phase 10: Structural airframe icing aero degradation + distributed ice mass
        ice_f = max(0.0, min(1.0, airframe_ice_fraction))
        self._n_ice_cl.set_double_value(1.0 - 0.28 * ice_f)
        self._n_ice_cd.set_double_value(0.023 * ice_f)
        self._n_pm_wts[5].set_double_value(65.0 * ice_f)

        # Phase 10: Windmilling vs. seized prop drag (also cancels residual JSBSim coast-down
        # thrust spike when our study-level O-320 is dead-stick)
        extra_drag = engine.prop_drag_lbs
        if not engine.running:
            fbx_prop = self._n_fbx_prop.get_double_value()
            if fbx_prop > 0.0:
                extra_drag += fbx_prop
        self._n_extra_drag.set_double_value(max(0.0, extra_drag))

        # Primary flight surfaces (mapping CockpitActuatorBus signs -> JSBSim c172p signs)
        # Note: in JSBSim c172p.xml, fcs/rudder-cmd-norm +1 gives LEFT yaw (Cndr < 0),
        # while fcs/steer-cmd-norm +1 turns nosewheel RIGHT.
        self._n_ail.set_double_value(actuators.aileron)
        self._n_ele.set_double_value(-actuators.elevator)
        eff_trim = (
            actuators.elevator_trim
            if trim_override is None
            else max(-1.0, min(1.0, float(trim_override)))
        )
        self._n_trim.set_double_value(-eff_trim)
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
        if not read_full_truth:
            return None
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
            gross_weight_lbs=self._n_weight_lbs.get_double_value(),
            cg_x_in=self._n_cg_x.get_double_value(),
            cg_y_in=self._n_cg_y.get_double_value(),
            gear_rolling_friction=self._cur_rolling_friction,
            gear_static_friction=self._cur_static_friction,
            env=env,
        )
