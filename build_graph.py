"""Build pairwise distance matrices and a sparse routing graph from GeoJSON coordinates."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import urllib.error
import urllib.request
from collections import deque
from pathlib import Path
from typing import Any

EARTH_RADIUS_M = 6371000.0
OSRM_ENDPOINTS = (
    (
        "OSRM (routing.openstreetmap.de / routed-car)",
        "https://routing.openstreetmap.de/routed-car/table/v1/driving",
    ),
    (
        "OSRM (router.project-osrm.org / driving)",
        "https://router.project-osrm.org/table/v1/driving",
    ),
)


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Return great-circle Haversine distance in meters between two WGS84 points."""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def load_nodes(geojson_path: Path) -> list[dict[str, Any]]:
    """Load Point features from the input GeoJSON file into indexed node records."""
    with geojson_path.open("r", encoding="utf-8") as f:
        data = json.load(f)

    if data.get("type") != "FeatureCollection":
        raise ValueError(f"Expected FeatureCollection in {geojson_path}")

    nodes: list[dict[str, Any]] = []
    for idx, feat in enumerate(data.get("features", [])):
        geom = feat.get("geometry", {})
        if geom.get("type") != "Point":
            raise ValueError(f"Feature {idx} is not a Point")
        lon, lat = geom["coordinates"]
        props = feat.get("properties", {})
        nodes.append(
            {
                "index": idx,
                "id": props["id"],
                "name": props["name"],
                "short_name": props.get("short_name", props["name"]),
                "category": props["category"],
                "category_vi": props.get("category_vi", props["category"]),
                "latitude": float(props.get("latitude", lat)),
                "longitude": float(props.get("longitude", lon)),
                "osm_id": props.get("osm_id", ""),
                "osm_url": props.get("osm_url", ""),
            }
        )
    if not nodes:
        raise ValueError("No nodes found in GeoJSON")
    return nodes


def compute_haversine_matrix(nodes: list[dict[str, Any]]) -> list[list[float]]:
    """Compute N x N symmetric Haversine distance matrix in meters."""
    n = len(nodes)
    mat = [[0.0] * n for _ in range(n)]
    for i in range(n):
        lat1, lon1 = nodes[i]["latitude"], nodes[i]["longitude"]
        for j in range(i + 1, n):
            lat2, lon2 = nodes[j]["latitude"], nodes[j]["longitude"]
            d = round(haversine_m(lat1, lon1, lat2, lon2), 1)
            mat[i][j] = d
            mat[j][i] = d
    return mat


def fetch_osrm_table(nodes: list[dict[str, Any]]) -> tuple[str, list[list[float]], list[list[float]], list[dict[str, Any]]]:
    """Fetch N x N driving road distance (m), duration (s), and snapped sources from OSRM."""
    coords = ";".join(f"{node['longitude']},{node['latitude']}" for node in nodes)
    n = len(nodes)
    last_err: Exception | None = None

    for engine_label, base_url in OSRM_ENDPOINTS:
        url = f"{base_url}/{coords}?annotations=distance,duration"
        req = urllib.request.Request(url, headers={"User-Agent": "antigravity-ktrqd/1.0"})
        try:
            with urllib.request.urlopen(req, timeout=25) as resp:
                payload = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError, json.JSONDecodeError) as exc:
            last_err = exc
            continue

        if payload.get("code") != "Ok":
            last_err = RuntimeError(f"OSRM returned code={payload.get('code')}")
            continue

        distances = payload.get("distances")
        durations = payload.get("durations")
        sources = payload.get("sources")
        if not distances or not durations or not sources:
            last_err = RuntimeError("OSRM response missing distances/durations/sources")
            continue

        if len(distances) != n or any(len(row) != n for row in distances):
            last_err = RuntimeError("OSRM distance matrix shape mismatch")
            continue
        if len(durations) != n or any(len(row) != n for row in durations):
            last_err = RuntimeError("OSRM duration matrix shape mismatch")
            continue
        if any(x is None or x < 0 for row in distances for x in row):
            last_err = RuntimeError("OSRM distance matrix contains null or negative entries")
            continue
        if any(x is None or x < 0 for row in durations for x in row):
            last_err = RuntimeError("OSRM duration matrix contains null or negative entries")
            continue

        clean_dists = [[0.0 if i == j else round(float(distances[i][j]), 1) for j in range(n)] for i in range(n)]
        clean_durs = [[0.0 if i == j else round(float(durations[i][j]), 1) for j in range(n)] for i in range(n)]
        return engine_label, clean_dists, clean_durs, sources

    raise RuntimeError(f"All OSRM endpoints failed: {last_err}")


def attach_snapped_metadata(nodes: list[dict[str, Any]], sources: list[dict[str, Any]] | None) -> None:
    """Attach snapped road coordinates and snap distance metadata to each node."""
    for i, node in enumerate(nodes):
        if sources is None:
            node["snapped_latitude"] = node["latitude"]
            node["snapped_longitude"] = node["longitude"]
            node["snap_distance_m"] = 0.0
            node["snapped_road"] = ""
        else:
            src = sources[i]
            lon_s, lat_s = src["location"]
            node["snapped_latitude"] = float(lat_s)
            node["snapped_longitude"] = float(lon_s)
            node["snap_distance_m"] = round(float(src.get("distance", 0.0)), 1)
            node["snapped_road"] = src.get("name", "") or ""


def compute_max_effective_speed(nodes: list[dict[str, Any]], road_dur_s: list[list[float]]) -> float:
    """Compute an admissible upper-bound speed (m/s) for time-based A* heuristics."""
    n = len(nodes)
    max_speed = 0.0
    for i in range(n):
        lat1, lon1 = nodes[i]["snapped_latitude"], nodes[i]["snapped_longitude"]
        for j in range(n):
            if i == j:
                continue
            dur = road_dur_s[i][j]
            if dur > 0.0:
                shv = haversine_m(lat1, lon1, nodes[j]["snapped_latitude"], nodes[j]["snapped_longitude"])
                speed = shv / dur
                if speed > max_speed:
                    max_speed = speed
    if max_speed <= 0.0:
        return 15.0
    return round(max_speed * 1.01, 4)


def build_mst_pairs(
    n: int, road_dist_m: list[list[float]], hv_dist_m: list[list[float]]
) -> set[tuple[int, int]]:
    """Build Kruskal MST over undirected pairs weighted by symmetric average road distance."""
    candidates: list[tuple[float, float, int, int]] = []
    for i in range(n):
        for j in range(i + 1, n):
            sym_road = 0.5 * (road_dist_m[i][j] + road_dist_m[j][i])
            candidates.append((sym_road, hv_dist_m[i][j], i, j))
    candidates.sort()

    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    mst_pairs: set[tuple[int, int]] = set()
    for _, _, i, j in candidates:
        ri, rj = find(i), find(j)
        if ri != rj:
            parent[ri] = rj
            mst_pairs.add((i, j))
            if len(mst_pairs) == n - 1:
                break
    return mst_pairs


def bfs_distances(n: int, adj: list[list[int]], start: int) -> list[int]:
    """Return unweighted shortest-path hop distances from start via BFS."""
    dist = [-1] * n
    dist[start] = 0
    q: deque[int] = deque([start])
    while q:
        u = q.popleft()
        for v in adj[u]:
            if dist[v] == -1:
                dist[v] = dist[u] + 1
                q.append(v)
    return dist


def build_sparse_graph(
    nodes: list[dict[str, Any]],
    hv_dist_m: list[list[float]],
    road_dist_m: list[list[float]],
    road_dur_s: list[list[float]],
    k: int,
) -> tuple[list[dict[str, Any]], dict[str, list[dict[str, Any]]], set[tuple[int, int]], set[tuple[int, int]], dict[str, Any]]:
    """Build MST + symmetrized k-NN sparse directed graph and compute topology stats."""
    n = len(nodes)
    mst_pairs = build_mst_pairs(n, road_dist_m, hv_dist_m)
    undirected_pairs: set[tuple[int, int]] = set(mst_pairs)

    for i in range(n):
        nearest = sorted(
            ((road_dist_m[i][j], hv_dist_m[i][j], j) for j in range(n) if j != i)
        )[:k]
        for _, _, j in nearest:
            undirected_pairs.add((min(i, j), max(i, j)))

    edges: list[dict[str, Any]] = []
    adj_indices: list[list[int]] = [[] for _ in range(n)]
    rev_indices: list[list[int]] = [[] for _ in range(n)]
    adjacency_list: dict[str, list[dict[str, Any]]] = {node["id"]: [] for node in nodes}

    def add_directed_edge(u: int, v: int, in_mst: bool) -> None:
        hv = hv_dist_m[u][v]
        rd = road_dist_m[u][v]
        dur = road_dur_s[u][v]
        detour = round(rd / hv, 3) if hv > 0.0 else None
        src_node = nodes[u]
        dst_node = nodes[v]
        edges.append(
            {
                "source": src_node["id"],
                "target": dst_node["id"],
                "source_idx": u,
                "target_idx": v,
                "haversine_m": hv,
                "road_distance_m": rd,
                "road_duration_s": dur,
                "detour_ratio": detour,
                "in_mst": in_mst,
            }
        )
        adjacency_list[src_node["id"]].append(
            {
                "to": dst_node["id"],
                "to_idx": v,
                "haversine_m": hv,
                "road_distance_m": rd,
                "road_duration_s": dur,
                "in_mst": in_mst,
            }
        )
        adj_indices[u].append(v)
        rev_indices[v].append(u)

    for u, v in sorted(undirected_pairs):
        in_mst = (u, v) in mst_pairs
        add_directed_edge(u, v, in_mst)
        add_directed_edge(v, u, in_mst)

    for node in nodes:
        nid = node["id"]
        adjacency_list[nid].sort(key=lambda e: (e["road_distance_m"], e["haversine_m"], e["to"]))

    # Verify strong connectivity with forward & reverse BFS from node 0
    fwd = bfs_distances(n, adj_indices, 0)
    rev = bfs_distances(n, rev_indices, 0)
    strongly_connected = all(d >= 0 for d in fwd) and all(d >= 0 for d in rev)
    if not strongly_connected:
        raise RuntimeError("Generated sparse graph is not strongly connected")

    # Compute hop diameter and degree stats
    hop_diameter = 0
    for i in range(n):
        dists = bfs_distances(n, adj_indices, i)
        hop_diameter = max(hop_diameter, max(dists))

    out_degrees = [len(adjacency_list[node["id"]]) for node in nodes]
    off_diag_road = [road_dist_m[i][j] for i in range(n) for j in range(n) if i != j]
    off_diag_hv = [hv_dist_m[i][j] for i in range(n) for j in range(n) if i != j]

    stats = {
        "node_count": n,
        "directed_edge_count": len(edges),
        "undirected_pair_count": len(undirected_pairs),
        "mst_pair_count": len(mst_pairs),
        "out_degree_min": min(out_degrees),
        "out_degree_avg": round(sum(out_degrees) / n, 2),
        "out_degree_max": max(out_degrees),
        "density": round(len(edges) / (n * (n - 1)), 4),
        "hop_diameter": hop_diameter,
        "strongly_connected": strongly_connected,
        "road_distance_m_min": round(min(off_diag_road), 1),
        "road_distance_m_median": round(statistics.median(off_diag_road), 1),
        "road_distance_m_max": round(max(off_diag_road), 1),
        "haversine_m_min": round(min(off_diag_hv), 1),
        "haversine_m_median": round(statistics.median(off_diag_hv), 1),
        "haversine_m_max": round(max(off_diag_hv), 1),
    }
    return edges, adjacency_list, undirected_pairs, mst_pairs, stats


def write_outputs(
    output_dir: Path,
    input_name: str,
    routing_engine: str,
    k: int,
    max_effective_speed_mps: float,
    nodes: list[dict[str, Any]],
    hv_dist_m: list[list[float]],
    road_dist_m: list[list[float]],
    road_dur_s: list[list[float]],
    edges: list[dict[str, Any]],
    adjacency_list: dict[str, list[dict[str, Any]]],
    undirected_pairs: set[tuple[int, int]],
    mst_pairs: set[tuple[int, int]],
    stats: dict[str, Any],
) -> None:
    """Write graph JSON, edges CSV, distance matrix CSV, and visualizable GeoJSON."""
    node_ids = [n["id"] for n in nodes]
    id_to_node = {n["id"]: n for n in nodes}

    # 1. lang_dai_hoc_graph.json
    graph_payload = {
        "metadata": {
            "description": "Đồ thị định tuyến khu vực Làng Đại học ĐHQG-HCM & Phúc Đạt Tower",
            "input_file": input_name,
            "routing_engine": routing_engine,
            "distance_unit": "meters",
            "duration_unit": "seconds",
            "max_effective_speed_mps": max_effective_speed_mps,
            "stats": stats,
            "a_star_heuristic_note": (
                "Một số điểm là tâm đa giác khu vực lớn (ví dụ Hồ Đá 01, KTX Khu A) nên khi gắn lên lưới đường "
                "sẽ snap ra đường ven khu vực. Để heuristic Haversine của thuật toán A* luôn admissible (không đánh giá "
                "quá khoảng cách đường đi thực tế), hãy tính Haversine theo cặp tọa độ snapped_latitude / snapped_longitude."
            ),
        },
        "nodes": nodes,
        "sparse_graph": {
            "construction": "mst_plus_knn_symmetrized",
            "k": k,
            "directed": True,
            "strongly_connected": True,
            "edges": edges,
            "adjacency_list": adjacency_list,
        },
        "complete_matrix": {
            "node_ids": node_ids,
            "haversine_m": hv_dist_m,
            "road_distance_m": road_dist_m,
            "road_duration_s": road_dur_s,
        },
    }
    with (output_dir / "lang_dai_hoc_graph.json").open("w", encoding="utf-8") as f:
        json.dump(graph_payload, f, ensure_ascii=False, indent=2)
        f.write("\n")

    # 2. lang_dai_hoc_edges.csv
    with (output_dir / "lang_dai_hoc_edges.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "source",
                "target",
                "source_name",
                "target_name",
                "haversine_m",
                "road_distance_m",
                "road_duration_s",
                "detour_ratio",
                "in_mst",
            ]
        )
        for edge in edges:
            writer.writerow(
                [
                    edge["source"],
                    edge["target"],
                    id_to_node[edge["source"]]["short_name"],
                    id_to_node[edge["target"]]["short_name"],
                    f"{edge['haversine_m']:.1f}",
                    f"{edge['road_distance_m']:.1f}",
                    f"{edge['road_duration_s']:.1f}",
                    "" if edge["detour_ratio"] is None else f"{edge['detour_ratio']:.3f}",
                    edge["in_mst"],
                ]
            )

    # 3. lang_dai_hoc_distance_matrix.csv
    with (output_dir / "lang_dai_hoc_distance_matrix.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["node_id", *node_ids])
        for i, nid in enumerate(node_ids):
            writer.writerow([nid, *(f"{val:.1f}" for val in road_dist_m[i])])

    # 4. lang_dai_hoc_graph.geojson
    geojson_features: list[dict[str, Any]] = []
    for u, v in sorted(undirected_pairs):
        nu, nv = nodes[u], nodes[v]
        in_mst = (u, v) in mst_pairs
        geojson_features.append(
            {
                "type": "Feature",
                "geometry": {
                    "type": "LineString",
                    "coordinates": [
                        [nu["longitude"], nu["latitude"]],
                        [nv["longitude"], nv["latitude"]],
                    ],
                },
                "properties": {
                    "feature_kind": "edge",
                    "u": nu["id"],
                    "v": nv["id"],
                    "u_name": nu["short_name"],
                    "v_name": nv["short_name"],
                    "haversine_m": hv_dist_m[u][v],
                    "road_distance_m_uv": road_dist_m[u][v],
                    "road_distance_m_vu": road_dist_m[v][u],
                    "road_duration_s_uv": road_dur_s[u][v],
                    "road_duration_s_vu": road_dur_s[v][u],
                    "in_mst": in_mst,
                    "stroke": "#2563eb" if in_mst else "#94a3b8",
                    "stroke-width": 2.5 if in_mst else 1.2,
                },
            }
        )

    for node in nodes:
        geojson_features.append(
            {
                "type": "Feature",
                "geometry": {
                    "type": "Point",
                    "coordinates": [node["longitude"], node["latitude"]],
                },
                "properties": {
                    "feature_kind": "node",
                    "id": node["id"],
                    "name": node["name"],
                    "short_name": node["short_name"],
                    "category": node["category"],
                    "category_vi": node["category_vi"],
                    "latitude": node["latitude"],
                    "longitude": node["longitude"],
                    "degree": len(adjacency_list[node["id"]]),
                },
            }
        )

    geojson_payload = {
        "type": "FeatureCollection",
        "name": "Đồ thị định tuyến Làng Đại học ĐHQG-HCM & Phúc Đạt Tower",
        "features": geojson_features,
    }
    with (output_dir / "lang_dai_hoc_graph.geojson").open("w", encoding="utf-8") as f:
        json.dump(geojson_payload, f, ensure_ascii=False, indent=2)
        f.write("\n")


def main() -> None:
    """CLI entrypoint to compute matrices and build the routing graph."""
    default_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Build routing graph from Làng Đại học GeoJSON.")
    parser.add_argument(
        "--input",
        default=str(default_dir / "lang_dai_hoc_coordinates.geojson"),
        help="Path to input GeoJSON coordinates file.",
    )
    parser.add_argument(
        "--k",
        type=int,
        default=5,
        help="Number of nearest outgoing road neighbors per node (default: 5).",
    )
    parser.add_argument(
        "--offline-haversine",
        action="store_true",
        help="Skip OSRM HTTP call and use Haversine-based fallback distances.",
    )
    args = parser.parse_args()

    input_path = Path(args.input).resolve()
    output_dir = input_path.parent
    nodes = load_nodes(input_path)
    hv_dist_m = compute_haversine_matrix(nodes)

    if args.offline_haversine:
        routing_engine = "Offline Haversine fallback (no OSRM)"
        road_dist_m = [row[:] for row in hv_dist_m]
        road_dur_s = [[round(val / (30.0 / 3.6), 1) for val in row] for row in hv_dist_m]
        attach_snapped_metadata(nodes, None)
    else:
        routing_engine, road_dist_m, road_dur_s, sources = fetch_osrm_table(nodes)
        attach_snapped_metadata(nodes, sources)

    max_speed = compute_max_effective_speed(nodes, road_dur_s)
    edges, adjacency_list, undirected_pairs, mst_pairs, stats = build_sparse_graph(
        nodes=nodes,
        hv_dist_m=hv_dist_m,
        road_dist_m=road_dist_m,
        road_dur_s=road_dur_s,
        k=args.k,
    )

    write_outputs(
        output_dir=output_dir,
        input_name=input_path.name,
        routing_engine=routing_engine,
        k=args.k,
        max_effective_speed_mps=max_speed,
        nodes=nodes,
        hv_dist_m=hv_dist_m,
        road_dist_m=road_dist_m,
        road_dur_s=road_dur_s,
        edges=edges,
        adjacency_list=adjacency_list,
        undirected_pairs=undirected_pairs,
        mst_pairs=mst_pairs,
        stats=stats,
    )

    print(
        f"Built graph: {stats['node_count']} nodes, {stats['directed_edge_count']} directed edges "
        f"({stats['undirected_pair_count']} undirected pairs), hop_diameter={stats['hop_diameter']}, "
        f"strongly_connected={stats['strongly_connected']}"
    )


if __name__ == "__main__":
    main()
