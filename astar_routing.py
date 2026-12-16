"""A* (A-Star) shortest-path routing on the Làng Đại học graph."""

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


def astar_shortest_path(
    graph: RoutingGraph,
    start: str,
    goal: str,
    weight: str = "road_distance_m",
) -> RouteResult:
    """Find an optimal shortest path from start to goal using A* with an admissible heuristic."""
    graph.validate_node(start)
    graph.validate_node(goal)
    graph.validate_weight(weight)

    t0 = time.perf_counter()
    counter = 0
    initial_h = graph.heuristic(start, goal, weight=weight)
    heap: list[tuple[float, float, int, str]] = [(initial_h, 0.0, counter, start)]

    g_score: dict[str, float] = {start: 0.0}
    came_from: dict[str, str | None] = {start: None}
    closed: set[str] = set()
    discovered: set[str] = {start}
    path: list[str] = []

    while heap:
        _, g_val, _, current = heapq.heappop(heap)
        if current in closed:
            continue

        closed.add(current)
        if current == goal:
            path = reconstruct_path(came_from, goal)
            break

        for neighbor, edge_cost in graph.neighbors(current, weight=weight):
            if neighbor in closed:
                continue
            tentative_g = g_val + edge_cost
            if tentative_g < g_score.get(neighbor, math.inf):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                discovered.add(neighbor)
                counter += 1
                f_score = tentative_g + graph.heuristic(neighbor, goal, weight=weight)
                heapq.heappush(heap, (f_score, tentative_g, counter, neighbor))

    runtime_ms = (time.perf_counter() - t0) * 1000.0
    return build_route_result(
        graph=graph,
        algorithm="A*",
        start=start,
        goal=goal,
        weight=weight,
        path=path,
        expanded_nodes=len(closed),
        visited_nodes=len(discovered),
        runtime_ms=runtime_ms,
    )


def main() -> None:
    """CLI entrypoint for A* routing."""
    parser = argparse.ArgumentParser(description="Find shortest path using A* on Làng Đại học graph.")
    parser.add_argument("--graph", default="lang_dai_hoc_graph.json", help="Path to graph JSON file.")
    parser.add_argument("--start", default="phuc_dat_tower", help="Start node ID.")
    parser.add_argument("--goal", default="uit", help="Goal node ID.")
    parser.add_argument("--weight", choices=VALID_WEIGHTS, default="road_distance_m", help="Edge weight metric.")
    parser.add_argument("--list-nodes", action="store_true", help="List all 54 node IDs and exit.")
    parser.add_argument("--export-geojson", default="", help="Optional path to export route GeoJSON.")
    args = parser.parse_args()

    graph = RoutingGraph.from_json(args.graph)
    if args.list_nodes:
        print(format_node_list(graph))
        return

    result = astar_shortest_path(graph, start=args.start, goal=args.goal, weight=args.weight)
    print(format_route(graph, result))
    if args.export_geojson and result.found:
        out = export_route_geojson(graph, result, args.export_geojson)
        print(f"\nĐã xuất lộ trình GeoJSON tại: {out}")


if __name__ == "__main__":
    main()
