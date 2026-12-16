"""Compare and exhaustively verify A* vs Dijkstra across all node pairs and weights."""

from __future__ import annotations

import argparse

from astar_routing import astar_shortest_path
from dijkstra_routing import dijkstra_shortest_path
from graph_loader import RoutingGraph, VALID_WEIGHTS

REPRESENTATIVE_ROUTES: tuple[tuple[str, str], ...] = (
    ("phuc_dat_tower", "uit"),
    ("phuc_dat_tower", "hcmut_cs2"),
    ("phuc_dat_tower", "ga_metro_dhqg"),
    ("ktx_khu_b", "ktx_khu_a"),
    ("uel", "tt_gdqp_an"),
    ("bv_hoan_my_thu_duc", "bv_ung_buou_cs2"),
)


def print_representative_comparison(graph: RoutingGraph, weight: str) -> None:
    """Print A* vs Dijkstra comparison table for representative routes."""
    unit = "s" if weight == "road_duration_s" else "m"
    print(f"\n=== So sánh các tuyến tiêu biểu (weight={weight}) ===")
    print(f"{'Tuyến đường':42s} | {'Chi phí':>10s} | {'Chặng':>5s} | {'Dijk exp':>8s} | {'A* exp':>6s} | {'Giảm':>7s}")
    print("-" * 92)
    for start, goal in REPRESENTATIVE_ROUTES:
        res_a = astar_shortest_path(graph, start, goal, weight=weight)
        res_d = dijkstra_shortest_path(graph, start, goal, weight=weight)
        assert res_a.found and res_d.found, f"Route not found for {start} -> {goal}"
        assert abs(res_a.total_cost - res_d.total_cost) <= 1e-6, (
            f"Cost mismatch on {start} -> {goal}: A*={res_a.total_cost}, Dijk={res_d.total_cost}"
        )
        label = f"{graph.nodes[start]['short_name']} -> {graph.nodes[goal]['short_name']}"
        reduction = (1.0 - res_a.expanded_nodes / res_d.expanded_nodes) * 100.0 if res_d.expanded_nodes else 0.0
        print(
            f"{label:42s} | {res_a.total_cost:8.1f} {unit} | {len(res_a.segments):5d} | "
            f"{res_d.expanded_nodes:8d} | {res_a.expanded_nodes:6d} | {reduction:6.1f}%"
        )


def run_all_pairs_verification(graph: RoutingGraph) -> int:
    """Verify A* and Dijkstra match in optimal cost over all 54*53 pairs for all 3 weights."""
    node_ids = graph.node_ids
    total_pairs = len(node_ids) * (len(node_ids) - 1)
    total_mismatches = 0

    print(f"\n=== Kiểm chứng toàn bộ {total_pairs} cặp (start, goal) x {len(VALID_WEIGHTS)} trọng số ===")
    print(
        f"{'Trọng số':18s} | {'Cặp kiểm tra':>12s} | {'Sai khác':>8s} | "
        f"{'TB Dijk exp':>11s} | {'TB A* exp':>9s} | {'Giảm mở rộng':>12s} | {'Dijk ms':>8s} | {'A* ms':>8s}"
    )
    print("-" * 104)

    for weight in VALID_WEIGHTS:
        mismatches = 0
        sum_d_exp = 0
        sum_a_exp = 0
        sum_d_ms = 0.0
        sum_a_ms = 0.0

        for start in node_ids:
            for goal in node_ids:
                if start == goal:
                    continue
                res_d = dijkstra_shortest_path(graph, start, goal, weight=weight)
                res_a = astar_shortest_path(graph, start, goal, weight=weight)
                if (not res_d.found) or (not res_a.found) or abs(res_d.total_cost - res_a.total_cost) > 1e-6:
                    mismatches += 1
                sum_d_exp += res_d.expanded_nodes
                sum_a_exp += res_a.expanded_nodes
                sum_d_ms += res_d.runtime_ms
                sum_a_ms += res_a.runtime_ms

        total_mismatches += mismatches
        avg_d = sum_d_exp / total_pairs
        avg_a = sum_a_exp / total_pairs
        reduction = (1.0 - avg_a / avg_d) * 100.0 if avg_d > 0 else 0.0
        print(
            f"{weight:18s} | {total_pairs:12d} | {mismatches:8d} | "
            f"{avg_d:11.2f} | {avg_a:9.2f} | {reduction:11.1f}% | {sum_d_ms:8.2f} | {sum_a_ms:8.2f}"
        )

    return total_mismatches


def main() -> None:
    """CLI entrypoint for A* vs Dijkstra comparison and verification."""
    parser = argparse.ArgumentParser(description="Compare and verify A* vs Dijkstra on Làng Đại học graph.")
    parser.add_argument("--graph", default="lang_dai_hoc_graph.json", help="Path to graph JSON file.")
    args = parser.parse_args()

    graph = RoutingGraph.from_json(args.graph)
    print_representative_comparison(graph, "road_distance_m")
    print_representative_comparison(graph, "road_duration_s")
    mismatches = run_all_pairs_verification(graph)
    if mismatches != 0:
        raise SystemExit(f"Verification failed with {mismatches} mismatches.")


if __name__ == "__main__":
    main()
