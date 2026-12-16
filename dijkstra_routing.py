"""Dijkstra shortest-path routing on the Làng Đại học graph."""

from __future__ import annotations

import argparse
import heapq
import math
import time

from graph_loader import RoutingGraph, VALID_WEIGHTS
from routing_common import (
    RouteResult,
    build_route_result,
    export_route_geojson,
    format_node_list,
    format_route,
    reconstruct_path,
)


def dijkstra_shortest_path(
    graph: RoutingGraph,
    start: str,
    goal: str,
    weight: str = "road_distance_m",
) -> RouteResult:
    """Find an optimal shortest path from start to goal using Dijkstra's algorithm."""
    graph.validate_node(start)
    graph.validate_node(goal)
    graph.validate_weight(weight)

    t0 = time.perf_counter()
    counter = 0
    heap: list[tuple[float, int, str]] = [(0.0, counter, start)]

    dist: dict[str, float] = {start: 0.0}
    came_from: dict[str, str | None] = {start: None}
    settled: set[str] = set()
    discovered: set[str] = {start}
    path: list[str] = []

    while heap:
        dist_val, _, current = heapq.heappop(heap)
        if current in settled:
            continue

        settled.add(current)
        if current == goal:
            path = reconstruct_path(came_from, goal)
            break

        for neighbor, edge_cost in graph.neighbors(current, weight=weight):
            if neighbor in settled:
                continue
            cand_dist = dist_val + edge_cost
            if cand_dist < dist.get(neighbor, math.inf):
                came_from[neighbor] = current
                dist[neighbor] = cand_dist
                discovered.add(neighbor)
                counter += 1
                heapq.heappush(heap, (cand_dist, counter, neighbor))

    runtime_ms = (time.perf_counter() - t0) * 1000.0
    return build_route_result(
        graph=graph,
        algorithm="Dijkstra",
        start=start,
        goal=goal,
        weight=weight,
        path=path,
        expanded_nodes=len(settled),
        visited_nodes=len(discovered),
        runtime_ms=runtime_ms,
    )


def dijkstra_all_targets(
    graph: RoutingGraph,
    start: str,
    weight: str = "road_distance_m",
) -> tuple[dict[str, float], dict[str, str | None], int, float]:
    """Compute shortest paths from start to all reachable nodes in the graph."""
    graph.validate_node(start)
    graph.validate_weight(weight)

    t0 = time.perf_counter()
    counter = 0
    heap: list[tuple[float, int, str]] = [(0.0, counter, start)]

    dist: dict[str, float] = {start: 0.0}
    came_from: dict[str, str | None] = {start: None}
    settled: set[str] = set()

    while heap:
        dist_val, _, current = heapq.heappop(heap)
        if current in settled:
            continue
        settled.add(current)

        for neighbor, edge_cost in graph.neighbors(current, weight=weight):
            if neighbor in settled:
                continue
            cand_dist = dist_val + edge_cost
            if cand_dist < dist.get(neighbor, math.inf):
                came_from[neighbor] = current
                dist[neighbor] = cand_dist
                counter += 1
                heapq.heappush(heap, (cand_dist, counter, neighbor))

    runtime_ms = (time.perf_counter() - t0) * 1000.0
    return dist, came_from, len(settled), runtime_ms


def format_all_targets(
    graph: RoutingGraph,
    start: str,
    weight: str,
    dist: dict[str, float],
    came_from: dict[str, str | None],
    expanded_nodes: int,
    runtime_ms: float,
) -> str:
    """Format single-source Dijkstra distances to all other nodes."""
    unit = "s" if weight == "road_duration_s" else "m"
    start_name = graph.nodes[start]["short_name"]
    lines = [
        f"=== Dijkstra All-Targets từ {start_name} ({start}) | weight={weight} ===",
        f"Đã duyệt {expanded_nodes} đỉnh trong {runtime_ms:.4f} ms",
        "",
    ]
    targets = sorted(
        ((dist.get(nid, math.inf), nid) for nid in graph.node_ids if nid != start),
        key=lambda x: (x[0], x[1]),
    )
    for rank, (cost, nid) in enumerate(targets, start=1):
        path = reconstruct_path(came_from, nid)
        hops = max(0, len(path) - 1)
        name = graph.nodes[nid]["short_name"]
        lines.append(f"  {rank:2d}. {name:26s} ({nid:24s}) | {cost:8.1f} {unit} | {hops} chặng")
    return "\n".join(lines)


def main() -> None:
    """CLI entrypoint for Dijkstra routing."""
    parser = argparse.ArgumentParser(description="Find shortest path using Dijkstra on Làng Đại học graph.")
    parser.add_argument("--graph", default="lang_dai_hoc_graph.json", help="Path to graph JSON file.")
    parser.add_argument("--start", default="phuc_dat_tower", help="Start node ID.")
    parser.add_argument("--goal", default="uit", help="Goal node ID.")
    parser.add_argument("--weight", choices=VALID_WEIGHTS, default="road_distance_m", help="Edge weight metric.")
    parser.add_argument("--list-nodes", action="store_true", help="List all 54 node IDs and exit.")
    parser.add_argument("--all-targets", action="store_true", help="Compute shortest paths from --start to all nodes.")
    parser.add_argument("--export-geojson", default="", help="Optional path to export route GeoJSON.")
    args = parser.parse_args()

    graph = RoutingGraph.from_json(args.graph)
    if args.list_nodes:
        print(format_node_list(graph))
        return

    if args.all_targets:
        dist, came_from, expanded, runtime_ms = dijkstra_all_targets(graph, start=args.start, weight=args.weight)
        print(format_all_targets(graph, args.start, args.weight, dist, came_from, expanded, runtime_ms))
        return

    result = dijkstra_shortest_path(graph, start=args.start, goal=args.goal, weight=args.weight)
    print(format_route(graph, result))
    if args.export_geojson and result.found:
        out = export_route_geojson(graph, result, args.export_geojson)
        print(f"\nĐã xuất lộ trình GeoJSON tại: {out}")


if __name__ == "__main__":
    main()
