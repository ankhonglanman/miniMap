"""Shared data structures, formatting, and GeoJSON export helpers for routing."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from graph_loader import RoutingGraph


@dataclass
class RouteResult:
    """Result container returned by shortest-path routing algorithms."""

    algorithm: str
    start: str
    goal: str
    weight: str
    found: bool
    path: list[str]
    total_cost: float
    total_road_distance_m: float
    total_road_duration_s: float
    total_haversine_m: float
    segments: list[dict[str, Any]]
    expanded_nodes: int
    visited_nodes: int
    runtime_ms: float


def reconstruct_path(came_from: dict[str, str | None], goal: str) -> list[str]:
    """Reconstruct node ID path from start to goal using a parent pointer map."""
    if goal not in came_from:
        return []
    path: list[str] = []
    cur: str | None = goal
    while cur is not None:
        path.append(cur)
        cur = came_from[cur]
    path.reverse()
    return path


def build_route_result(
    graph: RoutingGraph,
    algorithm: str,
    start: str,
    goal: str,
    weight: str,
    path: list[str],
    expanded_nodes: int,
    visited_nodes: int,
    runtime_ms: float,
) -> RouteResult:
    """Construct a complete RouteResult by accumulating segment metrics along path."""
    if not path:
        return RouteResult(
            algorithm=algorithm,
            start=start,
            goal=goal,
            weight=weight,
            found=False,
            path=[],
            total_cost=math.inf,
            total_road_distance_m=0.0,
            total_road_duration_s=0.0,
            total_haversine_m=0.0,
            segments=[],
            expanded_nodes=expanded_nodes,
            visited_nodes=visited_nodes,
            runtime_ms=runtime_ms,
        )

    total_cost = 0.0
    total_road_distance_m = 0.0
    total_road_duration_s = 0.0
    total_haversine_m = 0.0
    segments: list[dict[str, Any]] = []

    for step_idx in range(len(path) - 1):
        u = path[step_idx]
        v = path[step_idx + 1]
        edge = graph.get_edge(u, v)
        road_dist = float(edge["road_distance_m"])
        road_dur = float(edge["road_duration_s"])
        hv_dist = float(edge["haversine_m"])

        total_cost += float(edge[weight])
        total_road_distance_m += road_dist
        total_road_duration_s += road_dur
        total_haversine_m += hv_dist

        segments.append(
            {
                "step": step_idx + 1,
                "from": u,
                "to": v,
                "from_name": graph.nodes[u]["short_name"],
                "to_name": graph.nodes[v]["short_name"],
                "road_distance_m": road_dist,
                "road_duration_s": road_dur,
                "haversine_m": hv_dist,
            }
        )

    return RouteResult(
        algorithm=algorithm,
        start=start,
        goal=goal,
        weight=weight,
        found=True,
        path=path,
        total_cost=round(total_cost, 3),
        total_road_distance_m=round(total_road_distance_m, 1),
        total_road_duration_s=round(total_road_duration_s, 1),
        total_haversine_m=round(total_haversine_m, 1),
        segments=segments,
        expanded_nodes=expanded_nodes,
        visited_nodes=visited_nodes,
        runtime_ms=round(runtime_ms, 4),
    )


def format_route(graph: RoutingGraph, result: RouteResult) -> str:
    """Format a RouteResult as a readable Vietnamese summary."""
    start_name = graph.nodes[result.start]["short_name"]
    goal_name = graph.nodes[result.goal]["short_name"]
    lines = [
        f"=== Kết quả định tuyến ({result.algorithm}) ===",
        f"Điểm đi   : {start_name} ({result.start})",
        f"Điểm đến  : {goal_name} ({result.goal})",
        f"Trọng số  : {result.weight}",
    ]
    if not result.found:
        lines.append("Trạng thái: KHÔNG TÌM THẤY ĐƯỜNG ĐI")
        lines.append(
            f"Thống kê  : expanded={result.expanded_nodes}, visited={result.visited_nodes}, time={result.runtime_ms:.4f} ms"
        )
        return "\n".join(lines)

    dist_km = result.total_road_distance_m / 1000.0
    dur_min = result.total_road_duration_s / 60.0
    lines.extend(
        [
            f"Lộ trình  : {' -> '.join(graph.nodes[nid]['short_name'] for nid in result.path)}",
            f"ID chuỗi  : {' -> '.join(result.path)}",
            f"Quãng đường bộ : {result.total_road_distance_m:.1f} m ({dist_km:.2f} km)",
            f"Thời gian dự kiến: {result.total_road_duration_s:.1f} s (~{dur_min:.1f} phút)",
            f"Đường chim bay : {result.total_haversine_m:.1f} m",
            f"Số chặng / số bước: {len(result.segments)} chặng ({len(result.path)} điểm)",
            f"Hiệu năng : expanded={result.expanded_nodes} đỉnh, visited={result.visited_nodes} đỉnh, runtime={result.runtime_ms:.4f} ms",
        ]
    )

    if result.segments:
        lines.append("\nChi tiết từng chặng:")
        for seg in result.segments:
            lines.append(
                f"  {seg['step']:2d}. {seg['from_name']} -> {seg['to_name']} | "
                f"road={seg['road_distance_m']:.1f} m | dur={seg['road_duration_s']:.1f} s | hv={seg['haversine_m']:.1f} m"
            )
    else:
        lines.append("\nĐiểm đi trùng với điểm đến (0 chặng).")
    return "\n".join(lines)


def format_node_list(graph: RoutingGraph) -> str:
    """Format all graph nodes with index, id, short_name, and category."""
    lines = [f"Danh sách {len(graph.node_ids)} điểm trong đồ thị:"]
    for idx, nid in enumerate(graph.node_ids):
        node = graph.nodes[nid]
        lines.append(f"  {idx:2d}. {nid:24s} | {node['short_name']:24s} | {node['category_vi']}")
    return "\n".join(lines)


def export_route_geojson(graph: RoutingGraph, result: RouteResult, output_path: str | Path) -> Path:
    """Export a found route as an RFC 7946 GeoJSON FeatureCollection (LineString + Point stops)."""
    if not result.found:
        raise ValueError("Cannot export GeoJSON for an unfound route.")

    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    features: list[dict[str, Any]] = []

    if len(result.path) >= 2:
        line_coords = [
            [graph.nodes[nid]["longitude"], graph.nodes[nid]["latitude"]]
            for nid in result.path
        ]
        features.append(
            {
                "type": "Feature",
                "geometry": {"type": "LineString", "coordinates": line_coords},
                "properties": {
                    "feature_kind": "route_path",
                    "algorithm": result.algorithm,
                    "start": result.start,
                    "goal": result.goal,
                    "weight": result.weight,
                    "total_cost": result.total_cost,
                    "total_road_distance_m": result.total_road_distance_m,
                    "total_road_duration_s": result.total_road_duration_s,
                    "total_haversine_m": result.total_haversine_m,
                    "hop_count": len(result.segments),
                    "stroke": "#dc2626",
                    "stroke-width": 4,
                },
            }
        )

    last_idx = len(result.path) - 1
    for i, nid in enumerate(result.path):
        node = graph.nodes[nid]
        role = "start" if i == 0 else ("goal" if i == last_idx else "via")
        features.append(
            {
                "type": "Feature",
                "geometry": {
                    "type": "Point",
                    "coordinates": [node["longitude"], node["latitude"]],
                },
                "properties": {
                    "feature_kind": "route_stop",
                    "step": i,
                    "role": role,
                    "id": node["id"],
                    "name": node["name"],
                    "short_name": node["short_name"],
                    "category": node["category"],
                },
            }
        )

    payload = {
        "type": "FeatureCollection",
        "name": f"Lộ trình {result.algorithm}: {result.start} -> {result.goal}",
        "features": features,
    }
    with out_path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
        f.write("\n")
    return out_path
