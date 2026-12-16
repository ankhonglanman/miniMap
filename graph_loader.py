"""Zero-dependency loader for the Làng Đại học routing graph."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

EARTH_RADIUS_M = 6371000.0
WGS84_MIN_RADIUS_M = 6335439.0
VALID_WEIGHTS = ("road_distance_m", "road_duration_s", "haversine_m")


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Return great-circle Haversine distance in meters between two WGS84 points."""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


class RoutingGraph:
    """Graph container exposing sparse adjacency and complete matrix lookups."""

    def __init__(self, payload: dict[str, Any]) -> None:
        self.metadata: dict[str, Any] = payload["metadata"]
        node_list: list[dict[str, Any]] = payload["nodes"]
        self.nodes: dict[str, dict[str, Any]] = {n["id"]: n for n in node_list}
        self.node_ids: list[str] = [n["id"] for n in node_list]
        self.id_to_idx: dict[str, int] = {nid: idx for idx, nid in enumerate(self.node_ids)}
        self.adjacency: dict[str, list[dict[str, Any]]] = payload["sparse_graph"]["adjacency_list"]
        cm = payload["complete_matrix"]
        self.matrices: dict[str, list[list[float]]] = {
            "haversine_m": cm["haversine_m"],
            "road_distance_m": cm["road_distance_m"],
            "road_duration_s": cm["road_duration_s"],
        }

    @classmethod
    def from_json(cls, path: str | Path = "lang_dai_hoc_graph.json") -> "RoutingGraph":
        """Load RoutingGraph from a JSON file built by build_graph.py."""
        p = Path(path)
        if not p.exists() and not p.is_absolute():
            candidate = Path(__file__).resolve().parent / p
            if candidate.exists():
                p = candidate
        with p.open("r", encoding="utf-8") as f:
            payload = json.load(f)
        return cls(payload)

    def _validate_node(self, node_id: str) -> None:
        if node_id not in self.nodes:
            raise KeyError(f"Unknown node_id: {node_id!r}")

    @staticmethod
    def _validate_weight(weight: str) -> None:
        if weight not in VALID_WEIGHTS:
            raise ValueError(f"Invalid weight {weight!r}; expected one of {VALID_WEIGHTS}")

    def validate_node(self, node_id: str) -> None:
        """Raise KeyError if node_id does not exist in the graph."""
        self._validate_node(node_id)

    def validate_weight(self, weight: str) -> None:
        """Raise ValueError if weight is not one of VALID_WEIGHTS."""
        self._validate_weight(weight)

    def get_edge(self, u: str, v: str) -> dict[str, Any]:
        """Return the outgoing sparse edge dictionary from u to v."""
        self._validate_node(u)
        self._validate_node(v)
        for edge in self.adjacency[u]:
            if edge["to"] == v:
                return edge
        raise KeyError(f"No sparse edge from {u!r} to {v!r}")

    def neighbors(self, node_id: str, weight: str = "road_distance_m") -> list[tuple[str, float]]:
        """Return outgoing sparse neighbors as (target_id, cost) pairs."""
        self._validate_node(node_id)
        self._validate_weight(weight)
        return [(edge["to"], float(edge[weight])) for edge in self.adjacency[node_id]]

    def matrix_cost(self, u: str, v: str, weight: str = "road_distance_m") -> float:
        """Return O(1) complete-graph cost between u and v."""
        self._validate_node(u)
        self._validate_node(v)
        self._validate_weight(weight)
        return float(self.matrices[weight][self.id_to_idx[u]][self.id_to_idx[v]])

    def heuristic_m(
        self, u: str, v: str, use_snapped: bool = True, strict_admissible: bool = True
    ) -> float:
        """Return Haversine distance in meters between u and v (admissible when strict_admissible=True)."""
        self._validate_node(u)
        self._validate_node(v)
        if u == v:
            return 0.0
        nu, nv = self.nodes[u], self.nodes[v]
        if use_snapped:
            lat1, lon1 = nu["snapped_latitude"], nu["snapped_longitude"]
            lat2, lon2 = nv["snapped_latitude"], nv["snapped_longitude"]
        else:
            lat1, lon1 = nu["latitude"], nu["longitude"]
            lat2, lon2 = nv["latitude"], nv["longitude"]
        dist = haversine_m(lat1, lon1, lat2, lon2)
        if strict_admissible:
            if use_snapped:
                dist = dist * (WGS84_MIN_RADIUS_M / EARTH_RADIUS_M) - 0.1
            else:
                dist = dist - 0.1
            dist = max(0.0, dist)
        return dist

    def heuristic_s(self, u: str, v: str) -> float:
        """Return admissible travel-time heuristic in seconds between u and v."""
        self._validate_node(u)
        self._validate_node(v)
        if u == v:
            return 0.0
        max_speed = float(self.metadata["max_effective_speed_mps"])
        return self.heuristic_m(u, v, use_snapped=True, strict_admissible=True) / max_speed

    def heuristic(self, u: str, v: str, weight: str = "road_distance_m") -> float:
        """Return an admissible A* heuristic value from u to v for the given weight metric."""
        self._validate_weight(weight)
        if weight == "road_distance_m":
            return self.heuristic_m(u, v, use_snapped=True, strict_admissible=True)
        if weight == "road_duration_s":
            return self.heuristic_s(u, v)
        return self.heuristic_m(u, v, use_snapped=False, strict_admissible=True)

    def summary(self) -> str:
        """Return a concise human-readable summary of the routing graph."""
        st = self.metadata["stats"]
        return (
            f"RoutingGraph ({self.metadata['routing_engine']}): "
            f"{st['node_count']} nodes, {st['directed_edge_count']} directed edges "
            f"({st['undirected_pair_count']} undirected pairs, {st['mst_pair_count']} MST edges), "
            f"degree min/avg/max={st['out_degree_min']}/{st['out_degree_avg']}/{st['out_degree_max']}, "
            f"hop_diameter={st['hop_diameter']}, strongly_connected={st['strongly_connected']}, "
            f"road_dist min/median/max={st['road_distance_m_min']}/{st['road_distance_m_median']}/{st['road_distance_m_max']} m"
        )


if __name__ == "__main__":
    graph = RoutingGraph.from_json()
    print(graph.summary())
    start_id = "phuc_dat_tower"
    if start_id in graph.nodes:
        print(f"\nOutgoing neighbors from {graph.nodes[start_id]['short_name']} ({start_id}):")
        for edge in graph.adjacency[start_id]:
            target_name = graph.nodes[edge["to"]]["short_name"]
            mst_flag = " [MST]" if edge["in_mst"] else ""
            print(
                f"  -> {target_name:28s} ({edge['to']:24s}) | "
                f"road={edge['road_distance_m']:7.1f} m | dur={edge['road_duration_s']:6.1f} s | "
                f"hv={edge['haversine_m']:7.1f} m{mst_flag}"
            )
