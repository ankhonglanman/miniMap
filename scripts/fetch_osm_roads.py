"""Fetch real OpenStreetMap street network for Làng Đại học & Phúc Đạt Tower and extract largest SCC."""

from __future__ import annotations

import json
import math
import time
import urllib.request
from pathlib import Path
from typing import Any

EARTH_RADIUS_M = 6371000.0
ROUTABLE_HIGHWAYS = {
    "trunk",
    "trunk_link",
    "primary",
    "primary_link",
    "secondary",
    "secondary_link",
    "tertiary",
    "tertiary_link",
    "unclassified",
    "residential",
    "living_street",
    "service",
    "road",
}
SPEED_KMH = {
    "trunk": 45.0,
    "trunk_link": 25.0,
    "primary": 40.0,
    "primary_link": 25.0,
    "secondary": 35.0,
    "secondary_link": 25.0,
    "tertiary": 30.0,
    "tertiary_link": 25.0,
    "unclassified": 25.0,
    "residential": 25.0,
    "living_street": 15.0,
    "service": 15.0,
    "road": 25.0,
}


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Return geodesic Haversine distance in meters between two WGS84 points."""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def parse_speed_kmh(tags: dict[str, str], highway: str) -> float:
    """Determine realistic urban/motorbike speed in km/h from OSM tags."""
    raw_ms = tags.get("maxspeed", "").strip()
    if raw_ms:
        token = raw_ms.split()[0]
        try:
            val = float(token)
            if 10.0 <= val <= 80.0:
                return val
        except ValueError:
            pass
    return SPEED_KMH.get(highway, 25.0)


def is_routable_way(tags: dict[str, str]) -> bool:
    """Check whether an OSM way is routable for motorbike/car navigation."""
    hw = tags.get("highway", "")
    if hw not in ROUTABLE_HIGHWAYS:
        return False
    access = tags.get("access", "")
    if access in {"private", "no"} and tags.get("motorcycle", "") != "yes":
        return False
    motor_vehicle = tags.get("motor_vehicle", "")
    if motor_vehicle == "no" and tags.get("motorcycle", "") != "yes":
        return False
    return True


def fetch_osm_tiles() -> tuple[dict[int, tuple[float, float]], dict[int, dict[str, Any]]]:
    """Fetch 2x2 OSM map tiles covering Làng Đại học & Phúc Đạt Tower."""
    lon_bounds = [(106.770, 106.794), (106.794, 106.818)]
    lat_bounds = [(10.862, 10.879), (10.879, 10.896)]

    osm_nodes: dict[int, tuple[float, float]] = {}
    osm_ways: dict[int, dict[str, Any]] = {}

    tile_idx = 0
    for min_lon, max_lon in lon_bounds:
        for min_lat, max_lat in lat_bounds:
            tile_idx += 1
            url = f"https://api.openstreetmap.org/api/0.6/map.json?bbox={min_lon},{min_lat},{max_lon},{max_lat}"
            req = urllib.request.Request(url, headers={"User-Agent": "antigravity-ktrqd/1.0"})
            with urllib.request.urlopen(req, timeout=25) as resp:
                payload = json.loads(resp.read().decode("utf-8"))
            elements = payload.get("elements", [])
            for el in elements:
                etype = el.get("type")
                if etype == "node":
                    osm_nodes[int(el["id"])] = (float(el["lat"]), float(el["lon"]))
                elif etype == "way":
                    tags = el.get("tags") or {}
                    if is_routable_way(tags):
                        osm_ways[int(el["id"])] = el
            print(f"Fetched tile {tile_idx}/4 ({min_lon},{min_lat},{max_lon},{max_lat}): {len(elements)} elements")
            if tile_idx < 4:
                time.sleep(0.5)

    return osm_nodes, osm_ways


def largest_scc_iterative(n: int, adj: list[list[int]], rev: list[list[int]]) -> set[int]:
    """Find the largest strongly connected component using iterative Kosaraju's algorithm."""
    visited = [False] * n
    order: list[int] = []

    for start in range(n):
        if visited[start]:
            continue
        stack: list[tuple[int, int]] = [(start, 0)]
        visited[start] = True
        while stack:
            u, idx = stack[-1]
            nbrs = adj[u]
            if idx < len(nbrs):
                stack[-1] = (u, idx + 1)
                v = nbrs[idx]
                if not visited[v]:
                    visited[v] = True
                    stack.append((v, 0))
            else:
                stack.pop()
                order.append(u)

    comp_visited = [False] * n
    best_comp: list[int] = []

    for start in reversed(order):
        if comp_visited[start]:
            continue
        comp: list[int] = []
        stack_rev: list[int] = [start]
        comp_visited[start] = True
        while stack_rev:
            u = stack_rev.pop()
            comp.append(u)
            for v in rev[u]:
                if not comp_visited[v]:
                    comp_visited[v] = True
                    stack_rev.append(v)
        if len(comp) > len(best_comp):
            best_comp = comp

    return set(best_comp)


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    poi_path = root / "lang_dai_hoc_coordinates.geojson"
    out_path = root / "data" / "osm_roads_lang_dai_hoc.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    osm_nodes, osm_ways = fetch_osm_tiles()

    # Collect active road nodes referenced by routable ways
    raw_edges: list[tuple[int, int, float, float, str, str]] = []
    used_node_ids: set[int] = set()

    for way in osm_ways.values():
        tags = way.get("tags") or {}
        highway = tags["highway"]
        name = tags.get("name", "")
        speed_kmh = parse_speed_kmh(tags, highway)
        oneway = tags.get("oneway", "").lower()
        junction = tags.get("junction", "").lower()

        if oneway in {"yes", "true", "1"} or junction == "roundabout":
            allow_fwd, allow_bwd = True, False
        elif oneway in {"-1", "reverse"}:
            allow_fwd, allow_bwd = False, True
        else:
            allow_fwd, allow_bwd = True, True

        nds = [int(nid) for nid in way.get("nodes", []) if int(nid) in osm_nodes]
        for i in range(len(nds) - 1):
            u_osm, v_osm = nds[i], nds[i + 1]
            if u_osm == v_osm:
                continue
            lat1, lon1 = osm_nodes[u_osm]
            lat2, lon2 = osm_nodes[v_osm]
            dist_m = max(0.1, haversine_m(lat1, lon1, lat2, lon2))
            dur_s = dist_m / (speed_kmh / 3.6)
            used_node_ids.add(u_osm)
            used_node_ids.add(v_osm)
            if allow_fwd:
                raw_edges.append((u_osm, v_osm, dist_m, dur_s, name, highway))
            if allow_bwd:
                raw_edges.append((v_osm, u_osm, dist_m, dur_s, name, highway))

    sorted_osm_ids = sorted(used_node_ids)
    osm_to_tmp = {nid: idx for idx, nid in enumerate(sorted_osm_ids)}
    n_tmp = len(sorted_osm_ids)

    adj: list[list[int]] = [[] for _ in range(n_tmp)]
    rev: list[list[int]] = [[] for _ in range(n_tmp)]
    for u_osm, v_osm, _, _, _, _ in raw_edges:
        u_idx = osm_to_tmp[u_osm]
        v_idx = osm_to_tmp[v_osm]
        adj[u_idx].append(v_idx)
        rev[v_idx].append(u_idx)

    scc_tmp = largest_scc_iterative(n_tmp, adj, rev)
    scc_sorted_tmp = sorted(scc_tmp)
    tmp_to_final = {old: new for new, old in enumerate(scc_sorted_tmp)}

    final_nodes = []
    for old_idx in scc_sorted_tmp:
        osm_id = sorted_osm_ids[old_idx]
        lat, lon = osm_nodes[osm_id]
        final_nodes.append({"id": osm_id, "lat": round(lat, 7), "lon": round(lon, 7)})

    # Deduplicate parallel directed edges by keeping the shortest one
    best_edge: dict[tuple[int, int], tuple[float, float, str, str]] = {}
    for u_osm, v_osm, dist_m, dur_s, name, highway in raw_edges:
        u_tmp = osm_to_tmp[u_osm]
        v_tmp = osm_to_tmp[v_osm]
        if u_tmp not in scc_tmp or v_tmp not in scc_tmp:
            continue
        u = tmp_to_final[u_tmp]
        v = tmp_to_final[v_tmp]
        if u == v:
            continue
        prev = best_edge.get((u, v))
        if prev is None or dist_m < prev[0]:
            best_edge[(u, v)] = (dist_m, dur_s, name, highway)

    final_edges = []
    for (u, v), (dist_m, dur_s, name, highway) in sorted(best_edge.items()):
        final_edges.append(
            {
                "u": u,
                "v": v,
                "dist_m": round(dist_m, 1),
                "dur_s": round(dur_s, 1),
                "hv_m": round(dist_m, 1),
                "name": name,
                "highway": highway,
            }
        )

    # Snap 54 POIs to nearest SCC node
    with poi_path.open("r", encoding="utf-8") as f:
        poi_gj = json.load(f)

    pois = []
    for feat in poi_gj["features"]:
        props = feat["properties"]
        plat = float(props["latitude"])
        plon = float(props["longitude"])
        best_idx = 0
        best_d = float("inf")
        for idx, nd in enumerate(final_nodes):
            d = haversine_m(plat, plon, nd["lat"], nd["lon"])
            if d < best_d:
                best_d = d
                best_idx = idx
        pois.append(
            {
                "node_idx": best_idx,
                "snap_distance_m": round(best_d, 1),
                "id": props["id"],
                "name": props["name"],
                "short_name": props.get("short_name", props["name"]),
                "category": props["category"],
                "category_vi": props.get("category_vi", props["category"]),
                "latitude": plat,
                "longitude": plon,
            }
        )

    payload = {
        "metadata": {
            "source": "OpenStreetMap /api/0.6/map.json (2x2 tiles)",
            "bbox": {"min_lat": 10.862, "max_lat": 10.896, "min_lon": 106.770, "max_lon": 106.818},
            "node_count": len(final_nodes),
            "edge_count": len(final_edges),
            "poi_count": len(pois),
            "raw_routable_ways": len(osm_ways),
            "raw_active_nodes": n_tmp,
        },
        "nodes": final_nodes,
        "edges": final_edges,
        "pois": pois,
    }
    with out_path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False)
        f.write("\n")

    max_snap = max(p["snap_distance_m"] for p in pois)
    print(
        f"Saved {out_path.name}: {len(final_nodes)} SCC nodes (from {n_tmp} active), "
        f"{len(final_edges)} directed edges, {len(pois)} POIs (max snap={max_snap:.1f} m)"
    )


if __name__ == "__main__":
    main()
