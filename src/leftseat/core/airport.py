"""Published airport chart & taxiway graph model (Zero-Cheat shared chart data).

Lives in `leftseat.core` so both `sim/` (world, examiner) and `pilot/` (taxi routing,
pattern planning, approach guidance) use the same published FAA/apt.dat airport model.
"""

from __future__ import annotations

import heapq
import json
import math
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any

from leftseat.core.geo import (
    M_PER_FT,
    enu_to_latlon,
    heading_to_unit_en,
    latlon_to_enu_m,
    wgs84_deg_to_m_scales,
    wrap_360,
)
from leftseat.core.nav import AirportFrequencies, IlsApproach


@dataclass(frozen=True, slots=True)
class SurfaceFrictionProfile:
    """Published tire-to-runway surface rolling, static, dynamic friction & roughness profile."""

    surface_key: str
    rolling_friction: float
    static_friction: float
    dynamic_friction: float
    bumpiness: float
    is_soft_unpaved: bool


def resolve_surface_friction(surface: str, wet: bool = False) -> SurfaceFrictionProfile:
    """Resolve JSBSim landing-gear friction coefficients for runway/field surface & wetness."""
    s = (surface or "ASPHALT").strip().upper()
    if s in ("TURF", "GRASS", "PASTURE", "MEADOW", "AG_FIELD"):
        if wet:
            return SurfaceFrictionProfile(
                surface_key=f"{s}_WET",
                rolling_friction=0.078,
                static_friction=0.34,
                dynamic_friction=0.24,
                bumpiness=0.04,
                is_soft_unpaved=True,
            )
        return SurfaceFrictionProfile(
            surface_key=f"{s}_DRY",
            rolling_friction=0.058,
            static_friction=0.52,
            dynamic_friction=0.36,
            bumpiness=0.03,
            is_soft_unpaved=True,
        )
    if s in ("GRAVEL", "DIRT", "DIRT_LEVEE"):
        if wet:
            return SurfaceFrictionProfile(
                surface_key=f"{s}_WET",
                rolling_friction=0.064,
                static_friction=0.36,
                dynamic_friction=0.25,
                bumpiness=0.04,
                is_soft_unpaved=True,
            )
        return SurfaceFrictionProfile(
            surface_key=f"{s}_DRY",
            rolling_friction=0.048,
            static_friction=0.55,
            dynamic_friction=0.38,
            bumpiness=0.04,
            is_soft_unpaved=True,
        )
    # Paved surfaces: ASPHALT, CONCRETE, HIGHWAY
    if wet:
        return SurfaceFrictionProfile(
            surface_key=f"{s}_WET",
            rolling_friction=0.024,
            static_friction=0.42,
            dynamic_friction=0.28,
            bumpiness=0.00,
            is_soft_unpaved=False,
        )
    return SurfaceFrictionProfile(
        surface_key=f"{s}_DRY",
        rolling_friction=0.020,
        static_friction=0.80,
        dynamic_friction=0.50,
        bumpiness=0.00,
        is_soft_unpaved=False,
    )


class NodeType(str, Enum):
    PARKING = "PARKING"
    TAXIWAY = "TAXIWAY"
    RUNUP_PAD = "RUNUP_PAD"
    HOLD_SHORT = "HOLD_SHORT"
    RUNWAY_ENTRY = "RUNWAY_ENTRY"
    RUNWAY_EXIT = "RUNWAY_EXIT"
    RUNWAY_THRESHOLD = "RUNWAY_THRESHOLD"


@dataclass(frozen=True, slots=True)
class AirportNode:
    """Single node on the airport ground-movement graph."""

    id: str
    node_type: NodeType
    lat_deg: float
    lon_deg: float
    heading_deg: float | None = None
    name: str = ""
    runway_id: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "node_type": self.node_type.value,
            "lat_deg": round(self.lat_deg, 8),
            "lon_deg": round(self.lon_deg, 8),
            "heading_deg": self.heading_deg,
            "name": self.name,
            "runway_id": self.runway_id,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> AirportNode:
        return cls(
            id=str(d["id"]),
            node_type=NodeType(d["node_type"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            heading_deg=None if d.get("heading_deg") is None else float(d["heading_deg"]),
            name=str(d.get("name", "")),
            runway_id=d.get("runway_id"),
        )


@dataclass(frozen=True, slots=True)
class TaxiwayEdge:
    """Directed or bidirectional ground-movement centerline edge."""

    u: str
    v: str
    name: str = ""
    width_m: float = 12.0
    max_speed_kt: float = 10.0
    bidirectional: bool = True
    is_runway: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "u": self.u,
            "v": self.v,
            "name": self.name,
            "width_m": self.width_m,
            "max_speed_kt": self.max_speed_kt,
            "bidirectional": self.bidirectional,
            "is_runway": self.is_runway,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> TaxiwayEdge:
        return cls(
            u=str(d["u"]),
            v=str(d["v"]),
            name=str(d.get("name", "")),
            width_m=float(d.get("width_m", 12.0)),
            max_speed_kt=float(d.get("max_speed_kt", 10.0)),
            bidirectional=bool(d.get("bidirectional", True)),
            is_runway=bool(d.get("is_runway", False)),
        )


@dataclass(frozen=True, slots=True)
class PapiLights:
    """Precision Approach Path Indicator geometry for a runway end."""

    lat_deg: float
    lon_deg: float
    glidepath_deg: float = 3.0
    side: str = "LEFT"
    along_m: float = 100.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "lat_deg": round(self.lat_deg, 8),
            "lon_deg": round(self.lon_deg, 8),
            "glidepath_deg": self.glidepath_deg,
            "side": self.side,
            "along_m": self.along_m,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> PapiLights:
        return cls(
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            glidepath_deg=float(d.get("glidepath_deg", 3.0)),
            side=str(d.get("side", "LEFT")),
            along_m=float(d.get("along_m", 100.0)),
        )


@dataclass(frozen=True, slots=True)
class RunwayThreshold:
    """One end of a runway (e.g., Runway 31 or Runway 13)."""

    id: str
    lat_deg: float
    lon_deg: float
    elevation_ft: float
    heading_true_deg: float
    heading_mag_deg: float
    displaced_m: float = 0.0
    papi: PapiLights | None = None
    ils: IlsApproach | None = None
    traffic_pattern: str = "LEFT"  # "LEFT" or "RIGHT"

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "lat_deg": round(self.lat_deg, 8),
            "lon_deg": round(self.lon_deg, 8),
            "elevation_ft": self.elevation_ft,
            "heading_true_deg": self.heading_true_deg,
            "heading_mag_deg": self.heading_mag_deg,
            "displaced_m": self.displaced_m,
            "papi": None if self.papi is None else self.papi.to_dict(),
            "ils": None if self.ils is None else self.ils.to_dict(),
            "traffic_pattern": self.traffic_pattern,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> RunwayThreshold:
        tp = str(d.get("traffic_pattern", "LEFT")).upper()
        if tp not in ("LEFT", "RIGHT"):
            tp = "LEFT"
        return cls(
            id=str(d["id"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            elevation_ft=float(d["elevation_ft"]),
            heading_true_deg=float(d["heading_true_deg"]),
            heading_mag_deg=float(d["heading_mag_deg"]),
            displaced_m=float(d.get("displaced_m", 0.0)),
            papi=None if d.get("papi") is None else PapiLights.from_dict(d["papi"]),
            ils=None if d.get("ils") is None else IlsApproach.from_dict(d["ils"]),
            traffic_pattern=tp,
        )


@dataclass(frozen=True, slots=True)
class Runway:
    """Published runway with both reciprocal thresholds."""

    id: str
    length_ft: float
    width_ft: float
    surface: str
    end_a: RunwayThreshold
    end_b: RunwayThreshold

    @property
    def length_m(self) -> float:
        return self.length_ft * M_PER_FT

    @property
    def width_m(self) -> float:
        return self.width_ft * M_PER_FT

    def get_end(self, ident: str) -> tuple[RunwayThreshold, RunwayThreshold]:
        """Return (threshold, opposite_threshold) for runway end `ident`."""
        if ident == self.end_a.id:
            return self.end_a, self.end_b
        if ident == self.end_b.id:
            return self.end_b, self.end_a
        raise KeyError(f"Runway {self.id} has no end '{ident}'")

    def local_frame(
        self,
        ident: str,
        lat_deg: float,
        lon_deg: float,
        ref_lat_deg: float | None = None,
        ref_lon_deg: float | None = None,
    ) -> tuple[float, float]:
        """Return (along_m, cross_m) relative to runway `ident` threshold.

        - `along_m`: distance past threshold toward opposite end (negative on final)
        - `cross_m`: lateral offset from centerline (+ right of runway heading)
        """
        thr, opp = self.get_end(ident)
        rlat = thr.lat_deg if ref_lat_deg is None else ref_lat_deg
        m_lat, m_lon = wgs84_deg_to_m_scales(rlat)
        pe = (lon_deg - thr.lon_deg) * m_lon
        pn = (lat_deg - thr.lat_deg) * m_lat
        de = (opp.lon_deg - thr.lon_deg) * m_lon
        dn = (opp.lat_deg - thr.lat_deg) * m_lat
        seg_len = math.hypot(de, dn)
        if seg_len < 1e-9:
            return 0.0, math.hypot(pe, pn)
        inv_len = 1.0 / seg_len
        ue = de * inv_len
        un = dn * inv_len
        return pe * ue + pn * un, pe * un - pn * ue

    def enu_from_local(
        self,
        ident: str,
        along_m: float,
        cross_m: float,
        ref_lat_deg: float,
        ref_lon_deg: float,
    ) -> tuple[float, float]:
        """Convert runway-local (along_m, cross_m) to airport ENU (east_m, north_m)."""
        thr, _ = self.get_end(ident)
        e0, n0 = latlon_to_enu_m(thr.lat_deg, thr.lon_deg, ref_lat_deg, ref_lon_deg)
        ue, un = heading_to_unit_en(thr.heading_true_deg)
        re, rn = un, -ue
        return e0 + along_m * ue + cross_m * re, n0 + along_m * un + cross_m * rn

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "length_ft": self.length_ft,
            "width_ft": self.width_ft,
            "surface": self.surface,
            "end_a": self.end_a.to_dict(),
            "end_b": self.end_b.to_dict(),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> Runway:
        return cls(
            id=str(d["id"]),
            length_ft=float(d["length_ft"]),
            width_ft=float(d["width_ft"]),
            surface=str(d.get("surface", "ASPHALT")),
            end_a=RunwayThreshold.from_dict(d["end_a"]),
            end_b=RunwayThreshold.from_dict(d["end_b"]),
        )


@dataclass(slots=True)
class Airport:
    """Complete published airport diagram & routable taxiway graph."""

    icao: str
    name: str
    ref_lat_deg: float
    ref_lon_deg: float
    elevation_ft: float
    mag_variation_deg: float
    pattern_altitude_agl_ft: float = 1000.0
    frequencies: AirportFrequencies = field(default_factory=AirportFrequencies)
    nodes: dict[str, AirportNode] = field(default_factory=dict)
    edges: list[TaxiwayEdge] = field(default_factory=list)
    runways: dict[str, Runway] = field(default_factory=dict)
    _node_enu: dict[str, tuple[float, float]] = field(default_factory=dict, repr=False)
    _adj: dict[str, list[tuple[str, float, TaxiwayEdge]]] = field(default_factory=dict, repr=False)
    _m_per_deg_lat: float = field(default=110992.0, init=False, repr=False)
    _m_per_deg_lon: float = field(default=88475.0, init=False, repr=False)
    _taxi_segs: list[tuple[float, float, float, float, float, TaxiwayEdge]] = field(
        default_factory=list, init=False, repr=False
    )
    _all_segs: list[tuple[float, float, float, float, float, TaxiwayEdge]] = field(
        default_factory=list, init=False, repr=False
    )

    def __post_init__(self) -> None:
        self._rebuild_index()

    def _rebuild_index(self) -> None:
        from leftseat.core.geo import _wgs84_radii

        m_rad, n_rad = _wgs84_radii(self.ref_lat_deg)
        self._m_per_deg_lat = math.radians(1.0) * m_rad
        self._m_per_deg_lon = math.radians(1.0) * n_rad * math.cos(math.radians(self.ref_lat_deg))

        self._node_enu = {
            nid: self.latlon_to_enu(n.lat_deg, n.lon_deg)
            for nid, n in self.nodes.items()
        }
        adj: dict[str, list[tuple[str, float, TaxiwayEdge]]] = {nid: [] for nid in self.nodes}
        taxi_segs: list[tuple[float, float, float, float, float, TaxiwayEdge]] = []
        all_segs: list[tuple[float, float, float, float, float, TaxiwayEdge]] = []
        for edge in self.edges:
            if edge.u not in self._node_enu or edge.v not in self._node_enu:
                continue
            eu, nu = self._node_enu[edge.u]
            ev, nv = self._node_enu[edge.v]
            de = ev - eu
            dn = nv - nu
            len2 = de * de + dn * dn
            dist = math.sqrt(len2)
            adj[edge.u].append((edge.v, dist, edge))
            if edge.bidirectional:
                adj[edge.v].append((edge.u, dist, edge))
            inv_len2 = (1.0 / len2) if len2 > 1e-12 else 0.0
            seg = (eu, nu, de, dn, inv_len2, edge)
            all_segs.append(seg)
            if not edge.is_runway:
                taxi_segs.append(seg)
        self._adj = adj
        self._taxi_segs = taxi_segs
        self._all_segs = all_segs

    def node_enu(self, node_id: str) -> tuple[float, float]:
        return self._node_enu[node_id]

    def neighbors(
        self,
        node_id: str,
        include_runway: bool = True,
    ) -> tuple[tuple[str, float, TaxiwayEdge], ...]:
        """Return outgoing adjacency entries `(neighbor_id, distance_m, edge)` for `node_id`."""
        entries = self._adj.get(node_id, ())
        if include_runway:
            return tuple(entries)
        return tuple(item for item in entries if not item[2].is_runway)

    def latlon_to_enu(self, lat_deg: float, lon_deg: float) -> tuple[float, float]:
        return (
            (lon_deg - self.ref_lon_deg) * self._m_per_deg_lon,
            (lat_deg - self.ref_lat_deg) * self._m_per_deg_lat,
        )

    def enu_to_latlon(self, east_m: float, north_m: float) -> tuple[float, float]:
        return (
            self.ref_lat_deg + north_m / self._m_per_deg_lat,
            self.ref_lon_deg + east_m / self._m_per_deg_lon,
        )

    def get_runway_by_end(self, ident: str) -> tuple[Runway, RunwayThreshold, RunwayThreshold]:
        for rwy in self.runways.values():
            if rwy.end_a.id == ident:
                return rwy, rwy.end_a, rwy.end_b
            if rwy.end_b.id == ident:
                return rwy, rwy.end_b, rwy.end_a
        raise KeyError(f"Airport {self.icao} has no runway end '{ident}'")

    def edge_between(self, u: str, v: str) -> TaxiwayEdge | None:
        """Return the `TaxiwayEdge` connecting `u -> v`, or `None` if not adjacent."""
        for nxt, _, edge in self._adj.get(u, ()):
            if nxt == v:
                return edge
        return None

    def extract_taxiway_sequence(self, route: list[AirportNode]) -> tuple[str, ...]:
        """Return ordered, deduplicated named taxiway designators along `route` (e.g. `('D', 'A1')`)."""
        seq: list[str] = []
        for i in range(len(route) - 1):
            edge = self.edge_between(route[i].id, route[i + 1].id)
            if edge is None or edge.is_runway:
                continue
            name = edge.name.strip().upper()
            if not name or name == "RAMP" or name.startswith("RWY"):
                continue
            if not seq or seq[-1] != name:
                seq.append(name)
        return tuple(seq)

    def nearest_node_id(
        self,
        lat_deg: float,
        lon_deg: float,
        exclude_runway: bool = True,
    ) -> str:
        """Return the ID of the airport graph node closest to `(lat_deg, lon_deg)`."""
        e, n = self.latlon_to_enu(lat_deg, lon_deg)
        rwy_types = (NodeType.RUNWAY_THRESHOLD, NodeType.RUNWAY_EXIT, NodeType.RUNWAY_ENTRY)
        best_id = ""
        best_d2 = float("inf")
        for nid, node in self.nodes.items():
            if exclude_runway and node.node_type in rwy_types:
                continue
            ne, nn = self._node_enu[nid]
            d2 = (ne - e) ** 2 + (nn - n) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_id = nid
        if best_id:
            return best_id
        return min(
            self.nodes.keys(),
            key=lambda nid: (self._node_enu[nid][0] - e) ** 2 + (self._node_enu[nid][1] - n) ** 2,
        )

    def route_a_star(
        self,
        start_id: str,
        goal_id: str,
        allow_runway: bool = False,
        turn_penalty_m: float = 12.0,
        preferred_taxiways: tuple[str, ...] = (),
        blocked_taxiways: frozenset[str] = frozenset(),
        blocked_nodes: frozenset[str] = frozenset(),
    ) -> list[AirportNode]:
        """A* shortest-path search over the taxiway graph (supports explicit taxiway clearances)."""
        if start_id not in self.nodes:
            raise KeyError(f"Unknown start node '{start_id}' in {self.icao}")
        if goal_id not in self.nodes:
            raise KeyError(f"Unknown goal node '{goal_id}' in {self.icao}")
        if start_id == goal_id:
            return [self.nodes[start_id]]

        pref_set = {t.strip().upper() for t in preferred_taxiways if t.strip()}
        blk_twy = {t.strip().upper() for t in blocked_taxiways if t.strip()}
        blk_nodes = set(blocked_nodes)

        ge, gn = self._node_enu[goal_id]

        def heuristic(nid: str) -> float:
            e, n = self._node_enu[nid]
            return math.hypot(ge - e, gn - n)

        # State key is (node_id, prev_node_id) so sharp reversals are penalized
        start_state = (start_id, "")
        open_heap: list[tuple[float, float, str, str]] = [
            (heuristic(start_id), 0.0, start_id, "")
        ]
        g_score: dict[tuple[str, str], float] = {start_state: 0.0}
        came_from: dict[tuple[str, str], tuple[str, str]] = {}

        best_goal_state: tuple[str, str] | None = None
        while open_heap:
            _, cur_g, cur, prev = heapq.heappop(open_heap)
            state = (cur, prev)
            if cur_g > g_score.get(state, float("inf")) + 1e-9:
                continue
            if cur == goal_id:
                best_goal_state = state
                break

            ce, cn = self._node_enu[cur]
            pe, pn = self._node_enu[prev] if prev else (ce, cn)
            has_prev = bool(prev)
            in_len = math.hypot(ce - pe, cn - pn) if has_prev else 0.0

            for nxt, edge_dist, edge in self._adj.get(cur, ()):
                if edge.is_runway and not allow_runway and nxt != goal_id:
                    continue
                if nxt == prev:
                    continue  # Never bounce back immediately
                turn_cost = 0.0
                if has_prev and in_len > 1e-6 and edge_dist > 1e-6:
                    ne, nn = self._node_enu[nxt]
                    dot = ((ce - pe) * (ne - ce) + (cn - pn) * (nn - cn)) / (in_len * edge_dist)
                    dot = max(-1.0, min(1.0, dot))
                    turn_rad = math.acos(dot)
                    # Penalize sharp >65 deg turns so A* naturally uses corner fillets
                    if turn_rad > math.radians(65.0):
                        turn_cost = turn_penalty_m * (turn_rad / math.pi) * 4.0
                    else:
                        turn_cost = turn_penalty_m * (turn_rad / math.pi) * 0.25

                extra_cost = 0.0
                if pref_set or blk_twy or blk_nodes:
                    ename = edge.name.strip().upper()
                    is_neutral = (not ename) or ename == "RAMP" or ename.startswith("RWY")
                    if blk_twy and ename in blk_twy:
                        extra_cost += 5000.0
                    if blk_nodes and nxt in blk_nodes and nxt != goal_id:
                        extra_cost += 5000.0
                    if pref_set and (not is_neutral) and (ename not in pref_set):
                        extra_cost += 250.0 + 3.0 * edge_dist

                nxt_state = (nxt, cur)
                tentative_g = cur_g + edge_dist + turn_cost + extra_cost
                if tentative_g < g_score.get(nxt_state, float("inf")):
                    g_score[nxt_state] = tentative_g
                    came_from[nxt_state] = state
                    f_val = tentative_g + heuristic(nxt)
                    heapq.heappush(open_heap, (f_val, tentative_g, nxt, cur))

        if best_goal_state is None:
            raise ValueError(f"No taxi route from '{start_id}' to '{goal_id}' at {self.icao}")

        node_ids: list[str] = []
        s: tuple[str, str] | None = best_goal_state
        while s is not None:
            node_ids.append(s[0])
            s = came_from.get(s)
        node_ids.reverse()
        return [self.nodes[nid] for nid in node_ids]

    def nearest_taxiway_distance_m(
        self,
        lat_deg: float,
        lon_deg: float,
        include_runway: bool = False,
    ) -> tuple[float, TaxiwayEdge | None]:
        """Compute exact shortest distance (m) from (lat, lon) to any taxiway centerline."""
        e = (lon_deg - self.ref_lon_deg) * self._m_per_deg_lon
        n = (lat_deg - self.ref_lat_deg) * self._m_per_deg_lat
        best_d2 = float("inf")
        best_edge: TaxiwayEdge | None = None
        segs = self._all_segs if include_runway else self._taxi_segs
        for eu, nu, de, dn, inv_len2, edge in segs:
            pe = e - eu
            pn = n - nu
            if inv_len2 > 0.0:
                t = (pe * de + pn * dn) * inv_len2
                if t <= 0.0:
                    d2 = pe * pe + pn * pn
                elif t >= 1.0:
                    qe = pe - de
                    qn = pn - dn
                    d2 = qe * qe + qn * qn
                else:
                    qe = pe - t * de
                    qn = pn - t * dn
                    d2 = qe * qe + qn * qn
            else:
                d2 = pe * pe + pn * pn
            if d2 < best_d2:
                best_d2 = d2
                best_edge = edge
        return math.sqrt(best_d2), best_edge

    def surface_at(self, lat_deg: float, lon_deg: float) -> str:
        """Return runway/taxiway/off-pavement surface classification at `(lat_deg, lon_deg)`."""
        for rwy in self.runways.values():
            along_m, cross_m = rwy.local_frame(
                rwy.end_a.id, lat_deg, lon_deg, self.ref_lat_deg, self.ref_lon_deg
            )
            if -35.0 <= along_m <= (rwy.length_m + 35.0) and abs(cross_m) <= (rwy.width_m * 0.5 + 8.0):
                return rwy.surface.upper()
        twy_dist_m, edge = self.nearest_taxiway_distance_m(lat_deg, lon_deg, include_runway=False)
        if edge is not None and twy_dist_m <= max(18.0, edge.width_m * 0.5 + 10.0):
            # All-turf airports (e.g. 1C9) have turf taxiways; mixed airports have paved ramps/taxiways
            rwy_surfaces = {r.surface.upper() for r in self.runways.values()}
            if len(rwy_surfaces) == 1:
                only = next(iter(rwy_surfaces))
                if only in ("TURF", "GRASS", "GRAVEL", "DIRT"):
                    return only
            return "ASPHALT"
        return "TURF"

    def to_dict(self) -> dict[str, Any]:
        return {
            "icao": self.icao,
            "name": self.name,
            "ref_lat_deg": self.ref_lat_deg,
            "ref_lon_deg": self.ref_lon_deg,
            "elevation_ft": self.elevation_ft,
            "mag_variation_deg": self.mag_variation_deg,
            "pattern_altitude_agl_ft": self.pattern_altitude_agl_ft,
            "frequencies": self.frequencies.to_dict(),
            "runways": [r.to_dict() for r in self.runways.values()],
            "nodes": [n.to_dict() for n in self.nodes.values()],
            "edges": [e.to_dict() for e in self.edges],
        }

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> Airport:
        nodes = {n["id"]: AirportNode.from_dict(n) for n in d["nodes"]}
        edges = [TaxiwayEdge.from_dict(e) for e in d["edges"]]
        runways = {r["id"]: Runway.from_dict(r) for r in d["runways"]}
        freqs = (
            AirportFrequencies.from_dict(d["frequencies"])
            if d.get("frequencies") is not None
            else AirportFrequencies()
        )
        return cls(
            icao=str(d["icao"]),
            name=str(d["name"]),
            ref_lat_deg=float(d["ref_lat_deg"]),
            ref_lon_deg=float(d["ref_lon_deg"]),
            elevation_ft=float(d["elevation_ft"]),
            mag_variation_deg=float(d["mag_variation_deg"]),
            pattern_altitude_agl_ft=float(d.get("pattern_altitude_agl_ft", 1000.0)),
            frequencies=freqs,
            nodes=nodes,
            edges=edges,
            runways=runways,
        )

    @classmethod
    def from_json(cls, text: str) -> Airport:
        return cls.from_dict(json.loads(text))


def build_kpao_airport() -> Airport:
    """Build the verified KPAO (Palo Alto) airport graph & Runway 31/13 geometry."""
    ref_lat = 37.4611
    ref_lon = -122.1150
    elev_ft = 4.0
    mag_var = 13.0  # 13 deg East (mag = true - 13)

    rwy_len_ft = 2443.0
    rwy_wid_ft = 70.0
    rwy_len_m = rwy_len_ft * M_PER_FT  # 744.6264 m
    hdg_31_true = 324.0
    hdg_31_mag = wrap_360(hdg_31_true - mag_var)  # 311.0
    hdg_13_true = wrap_360(hdg_31_true + 180.0)   # 144.0
    hdg_13_mag = wrap_360(hdg_13_true - mag_var)  # 131.0

    ue, un = heading_to_unit_en(hdg_31_true)
    re, rn = un, -ue  # +cross = right of RWY 31 (054 deg true)

    # Center Runway 31/13 on (ref_lat, ref_lon)
    thr31_e = -0.5 * rwy_len_m * ue
    thr31_n = -0.5 * rwy_len_m * un

    def rwy_local_to_latlon(along_m: float, cross_m: float) -> tuple[float, float]:
        e = thr31_e + along_m * ue + cross_m * re
        n = thr31_n + along_m * un + cross_m * rn
        return enu_to_latlon(e, n, ref_lat, ref_lon)

    thr31_lat, thr31_lon = rwy_local_to_latlon(0.0, 0.0)
    thr13_lat, thr13_lon = rwy_local_to_latlon(rwy_len_m, 0.0)
    papi31_lat, papi31_lon = rwy_local_to_latlon(100.0, -22.0)
    papi13_lat, papi13_lon = rwy_local_to_latlon(rwy_len_m - 100.0, 22.0)

    rwy_31_13 = Runway(
        id="31/13",
        length_ft=rwy_len_ft,
        width_ft=rwy_wid_ft,
        surface="ASPHALT",
        end_a=RunwayThreshold(
            id="31",
            lat_deg=thr31_lat,
            lon_deg=thr31_lon,
            elevation_ft=elev_ft,
            heading_true_deg=hdg_31_true,
            heading_mag_deg=hdg_31_mag,
            papi=PapiLights(
                lat_deg=papi31_lat,
                lon_deg=papi31_lon,
                glidepath_deg=3.0,
                side="LEFT",
                along_m=100.0,
            ),
        ),
        end_b=RunwayThreshold(
            id="13",
            lat_deg=thr13_lat,
            lon_deg=thr13_lon,
            elevation_ft=elev_ft,
            heading_true_deg=hdg_13_true,
            heading_mag_deg=hdg_13_mag,
            papi=PapiLights(
                lat_deg=papi13_lat,
                lon_deg=papi13_lon,
                glidepath_deg=3.0,
                side="LEFT",
                along_m=100.0,
            ),
        ),
    )

    def make_node(
        nid: str,
        ntype: NodeType,
        along_m: float,
        cross_m: float,
        heading_deg: float | None = None,
        name: str = "",
        runway_id: str | None = None,
    ) -> AirportNode:
        lat, lon = rwy_local_to_latlon(along_m, cross_m)
        return AirportNode(
            id=nid,
            node_type=ntype,
            lat_deg=lat,
            lon_deg=lon,
            heading_deg=heading_deg,
            name=name,
            runway_id=runway_id,
        )

    hdg_ne = wrap_360(hdg_31_true + 90.0)   # 054 deg true (+cross)
    hdg_sw = wrap_360(hdg_31_true - 90.0)   # 234 deg true (-cross)

    node_list = [
        # Southwest GA Ramp & Parking (nose-out facing Taxiway Alpha connector)
        make_node("PARK_1", NodeType.PARKING, 360.0, -155.0, heading_deg=hdg_ne, name="GA Ramp Spot 1"),
        make_node("RAMP_1", NodeType.TAXIWAY, 360.0, -120.0, name="Ramp Connector"),
        make_node("RAMP_F_S", NodeType.TAXIWAY, 352.0, -103.0, name="Ramp South Fillet"),
        make_node("RAMP_F_N", NodeType.TAXIWAY, 368.0, -103.0, name="Ramp North Fillet"),

        # Parallel Taxiway Alpha (cross = -95 m southwest of RWY 31/13)
        make_node("A_RAMP_S", NodeType.TAXIWAY, 335.0, -95.0, name="Taxiway A South of Ramp"),
        make_node("A_RAMP_N", NodeType.TAXIWAY, 385.0, -95.0, name="Taxiway A North of Ramp"),
        make_node("A_2", NodeType.TAXIWAY, 180.0, -95.0, name="Taxiway A Mid-South"),
        make_node("A_1_N", NodeType.TAXIWAY, 25.0, -95.0, name="Taxiway A Approach Turn"),
        make_node("A_1_F", NodeType.TAXIWAY, 8.0, -87.0, name="Taxiway A1 Fillet"),
        make_node("A_1_C", NodeType.TAXIWAY, 0.0, -70.0, name="Connector A1"),

        # Run-Up Pad & Hold Short Runway 31
        make_node("RUNUP_31", NodeType.RUNUP_PAD, 0.0, -52.0, heading_deg=hdg_ne, name="Runway 31 Run-Up Pad", runway_id="31"),
        make_node("HOLD_31", NodeType.HOLD_SHORT, 0.0, -28.0, heading_deg=hdg_ne, name="Hold Short RWY 31", runway_id="31"),

        # Runway 31 Lineup Fillets & Runway Centerline Nodes
        make_node("RWY_31_F1", NodeType.RUNWAY_ENTRY, 5.0, -12.0, name="RWY 31 Entry Fillet 1", runway_id="31"),
        make_node("RWY_31_F2", NodeType.RUNWAY_ENTRY, 17.0, -3.0, name="RWY 31 Entry Fillet 2", runway_id="31"),
        make_node("RWY_31_LINEUP", NodeType.RUNWAY_THRESHOLD, 36.0, 0.0, heading_deg=hdg_31_true, name="RWY 31 Lineup", runway_id="31"),
        make_node("RWY_EXIT_MID", NodeType.RUNWAY_EXIT, 445.0, 0.0, heading_deg=hdg_31_true, name="RWY 31 Mid Exit", runway_id="31"),
        make_node("RWY_13_LINEUP", NodeType.RUNWAY_THRESHOLD, 665.0, 0.0, heading_deg=hdg_13_true, name="RWY 13 Lineup", runway_id="13"),
        make_node("RWY_EXIT_END", NodeType.RUNWAY_EXIT, 680.0, 0.0, heading_deg=hdg_31_true, name="RWY 31 End Exit", runway_id="31"),

        # Mid-Field Runway Exit Connector (Taxiway B) back to Taxiway Alpha
        make_node("EXIT_MID_F1", NodeType.TAXIWAY, 462.0, -6.0, name="Taxiway B Fillet 1"),
        make_node("EXIT_MID_F2", NodeType.TAXIWAY, 472.0, -18.0, name="Taxiway B Fillet 2"),
        make_node("HOLD_EXIT_MID", NodeType.HOLD_SHORT, 475.0, -33.0, heading_deg=hdg_sw, name="Hold Short B", runway_id="31"),
        make_node("EXIT_MID_C", NodeType.TAXIWAY, 475.0, -70.0, name="Taxiway B Connector"),
        make_node("EXIT_MID_A_F", NodeType.TAXIWAY, 467.0, -87.0, name="Taxiway B/A Fillet"),
        make_node("A_MID_N", NodeType.TAXIWAY, 450.0, -95.0, name="Taxiway A at B"),

        # End-of-Runway Exit / RWY 13 Entry Connector (Taxiway C) back to Taxiway Alpha
        make_node("EXIT_END_F1", NodeType.TAXIWAY, 697.0, -6.0, name="Taxiway C Fillet 1"),
        make_node("EXIT_END_F2", NodeType.TAXIWAY, 707.0, -18.0, name="Taxiway C Fillet 2"),
        make_node("HOLD_EXIT_END", NodeType.HOLD_SHORT, 710.0, -33.0, heading_deg=hdg_sw, name="Hold Short C / RWY 13", runway_id="13"),
        make_node("RUNUP_13", NodeType.RUNUP_PAD, 710.0, -52.0, heading_deg=hdg_ne, name="Runway 13 Run-Up Pad", runway_id="13"),
        make_node("EXIT_END_C", NodeType.TAXIWAY, 710.0, -70.0, name="Taxiway C Connector"),
        make_node("EXIT_END_A_F", NodeType.TAXIWAY, 702.0, -87.0, name="Taxiway C/A Fillet"),
        make_node("A_END", NodeType.TAXIWAY, 685.0, -95.0, name="Taxiway A at C"),

        # Phase 11: Secondary GA Ramp Spot 2 & Parallel Outer Taxilane Delta (40 m outboard of Alpha)
        make_node("PARK_2", NodeType.PARKING, 320.0, -155.0, heading_deg=hdg_ne, name="GA Ramp Spot 2"),
        make_node("D_RAMP_FS", NodeType.TAXIWAY, 352.0, -143.0, name="Ramp to Delta South Fillet"),
        make_node("D_RAMP_FN", NodeType.TAXIWAY, 368.0, -143.0, name="Ramp to Delta North Fillet"),
        make_node("D_P2_FS", NodeType.TAXIWAY, 312.0, -143.0, name="Park 2 to Delta South Fillet"),
        make_node("D_P2_FN", NodeType.TAXIWAY, 328.0, -143.0, name="Park 2 to Delta North Fillet"),
        make_node("D_END", NodeType.TAXIWAY, 685.0, -135.0, name="Taxiway D at C"),
        make_node("D_MID_N", NodeType.TAXIWAY, 450.0, -135.0, name="Taxiway D at B"),
        make_node("D_RAMP_N", NodeType.TAXIWAY, 385.0, -135.0, name="Taxiway D North of Ramp"),
        make_node("D_RAMP_S", NodeType.TAXIWAY, 335.0, -135.0, name="Taxiway D South of Ramp"),
        make_node("D_P2_S", NodeType.TAXIWAY, 295.0, -135.0, name="Taxiway D South of Park 2"),
        make_node("D_2", NodeType.TAXIWAY, 180.0, -135.0, name="Taxiway D Mid-South"),
        make_node("D_2_S", NodeType.TAXIWAY, 135.0, -135.0, name="Taxiway D Mid-South Crossover"),
        make_node("D_1_N", NodeType.TAXIWAY, 25.0, -135.0, name="Taxiway D Approach Turn"),
        make_node("D_1_S", NodeType.TAXIWAY, -5.0, -135.0, name="Taxiway D End A Loop Start"),
        make_node("D_1_F1", NodeType.TAXIWAY, -20.0, -127.0, name="Taxiway D1 Fillet 1"),
        make_node("D_1_F2", NodeType.TAXIWAY, -26.0, -112.0, name="Taxiway D1 Fillet 2"),
        make_node("D_1_F3", NodeType.TAXIWAY, -22.0, -95.0, name="Taxiway D1 Fillet 3"),
        make_node("D_1_F4", NodeType.TAXIWAY, -10.0, -82.0, name="Taxiway D1 Fillet 4"),
        make_node("AD_RAMP_F", NodeType.TAXIWAY, 315.0, -115.0, name="Alpha-Delta Ramp Crossover"),
        make_node("AD_MID_F", NodeType.TAXIWAY, 158.0, -115.0, name="Alpha-Delta Mid Crossover"),
        make_node("B_D_1", NodeType.TAXIWAY, 482.0, -90.0, name="Taxiway B to D Connector 1"),
        make_node("B_D_2", NodeType.TAXIWAY, 486.0, -110.0, name="Taxiway B to D Connector 2"),
        make_node("B_D_F", NodeType.TAXIWAY, 476.0, -127.0, name="Taxiway B to D Fillet"),
        make_node("C_D_1", NodeType.TAXIWAY, 717.0, -90.0, name="Taxiway C to D Connector 1"),
        make_node("C_D_2", NodeType.TAXIWAY, 721.0, -110.0, name="Taxiway C to D Connector 2"),
        make_node("C_D_F", NodeType.TAXIWAY, 711.0, -127.0, name="Taxiway C to D Fillet"),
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

        # Connector A1 -> Runup -> Hold Short -> RWY 31 Lineup
        TaxiwayEdge("A_1_N", "A_1_F", name="A1", max_speed_kt=5.0),
        TaxiwayEdge("A_1_F", "A_1_C", name="A1", max_speed_kt=5.0),
        TaxiwayEdge("A_1_C", "RUNUP_31", name="A1", max_speed_kt=6.0),
        TaxiwayEdge("RUNUP_31", "HOLD_31", name="A1", max_speed_kt=6.0),
        TaxiwayEdge("HOLD_31", "RWY_31_F1", name="A1", max_speed_kt=6.0),
        TaxiwayEdge("RWY_31_F1", "RWY_31_F2", name="A1", max_speed_kt=6.0),
        TaxiwayEdge("RWY_31_F2", "RWY_31_LINEUP", name="RWY31", max_speed_kt=6.0),

        # Runway 31/13 spine (marked is_runway=True so taxi router avoids it unless requested)
        TaxiwayEdge("RWY_31_LINEUP", "RWY_EXIT_MID", name="RWY31", width_m=21.3, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge("RWY_EXIT_MID", "RWY_13_LINEUP", name="RWY31", width_m=21.3, max_speed_kt=65.0, is_runway=True),
        TaxiwayEdge("RWY_13_LINEUP", "RWY_EXIT_END", name="RWY13", width_m=21.3, max_speed_kt=65.0, is_runway=True),

        # Mid Exit (Taxiway B) -> Alpha
        TaxiwayEdge("RWY_EXIT_MID", "EXIT_MID_F1", name="B", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_MID_F1", "EXIT_MID_F2", name="B", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_MID_F2", "HOLD_EXIT_MID", name="B", max_speed_kt=6.0),
        TaxiwayEdge("HOLD_EXIT_MID", "EXIT_MID_C", name="B", max_speed_kt=8.0),
        TaxiwayEdge("EXIT_MID_C", "EXIT_MID_A_F", name="B", max_speed_kt=5.0),
        TaxiwayEdge("EXIT_MID_A_F", "A_MID_N", name="A", max_speed_kt=5.0),

        # End Exit / RWY 13 Entry (Taxiway C) -> Alpha
        TaxiwayEdge("RWY_EXIT_END", "EXIT_END_F1", name="C", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_END_F1", "EXIT_END_F2", name="C", max_speed_kt=6.0),
        TaxiwayEdge("EXIT_END_F2", "HOLD_EXIT_END", name="C", max_speed_kt=6.0),
        TaxiwayEdge("HOLD_EXIT_END", "RUNUP_13", name="C", max_speed_kt=6.0),
        TaxiwayEdge("RUNUP_13", "EXIT_END_C", name="C", max_speed_kt=8.0),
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

    return Airport(
        icao="KPAO",
        name="Palo Alto Airport",
        ref_lat_deg=ref_lat,
        ref_lon_deg=ref_lon,
        elevation_ft=elev_ft,
        mag_variation_deg=mag_var,
        pattern_altitude_agl_ft=1000.0,
        frequencies=AirportFrequencies(
            towered=True,
            airspace_class="D",
            atis_mhz=120.60,
            ground_mhz=125.00,
            tower_mhz=118.60,
            ctaf_mhz=118.60,
            approach_mhz=120.10,
        ),
        nodes=nodes,
        edges=edges,
        runways={"31/13": rwy_31_13},
    )


NORCAL_AIRPORT_ICAOS: tuple[str, ...] = (
    # Peninsula & Coast
    "KPAO",
    "KSQL",
    "KHAF",
    "KSFO",
    "KMRY",
    # South Bay, Monterey Bay & Hollister Valley
    "KSJC",
    "KRHV",
    "KWVI",
    "1C9",
    # East Bay & Tri-Valley
    "KOAK",
    "KHWD",
    "KCCR",
    "KLVK",
    # North Bay / Wine Country
    "KDVO",
    "KAPC",
    "KSTS",
    # Central Valley
    "KSAC",
    "KSCK",
    "KMOD",
    # Sierra Foothills, Gold Country, Tahoe & Reno
    "O22",
    "KPVF",
    "KGOO",
    "KTVL",
    "KTRK",
    "KRNO",
)


def _default_airports_dir() -> Path:
    return Path(__file__).resolve().parents[3] / "data" / "airports"


def list_available_airports(airports_dir: Path | None = None) -> list[str]:
    """List ICAO codes present in `data/airports/`."""
    directory = airports_dir or _default_airports_dir()
    if not directory.exists():
        return ["KPAO"]
    codes = sorted(p.stem.upper() for p in directory.glob("*.json"))
    return codes or ["KPAO"]


def load_airport(icao: str, airports_dir: Path | None = None) -> Airport:
    """Load an airport graph JSON from `data/airports/<ICAO>.json`."""
    code = icao.upper()
    directory = airports_dir or _default_airports_dir()
    path = directory / f"{code}.json"
    if path.exists():
        return Airport.from_json(path.read_text(encoding="utf-8"))
    if code == "KPAO":
        return build_kpao_airport()
    raise FileNotFoundError(f"Airport data not found for '{code}' at {path}")


def load_norcal_airports(airports_dir: Path | None = None) -> dict[str, Airport]:
    """Load all 25 curated NorCal–Bay–Valley–Sierra airports into a dict keyed by ICAO code."""
    return {code: load_airport(code, airports_dir=airports_dir) for code in NORCAL_AIRPORT_ICAOS}
