"""Các mẫu đồ thị dựng sẵn cho trình diễn Đường đi ngắn nhất & Luồng cực đại."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rust_bridge import RealMapEngine, RustDemoGraph


PRESET_NAMES: list[str] = [
    "Làng Đại học ĐHQG-HCM (11 đỉnh - mét thật)",
    "Mạng lõi IP/OSPF & MPLS-TE (12 router)",
    "Mạng Luồng Cực Đại CLRS (6 đỉnh)",
    "So sánh A* và Dijkstra (9 đỉnh)",
    "Tuyến quang EDFA trọng số âm (10 nút)",
    "Trọng số âm - Bellman-Ford (6 đỉnh)",
    "Đồ thị trống",
]


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    h = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl * 0.5) ** 2
    return 2.0 * r * math.asin(math.sqrt(min(1.0, max(0.0, h))))


def _load_real_11_nodes_and_edges(
    map_engine: RealMapEngine | None,
) -> tuple[list[tuple[str, str, float, float]], list[tuple[str, str, int, int]]]:
    """Đọc tọa độ GPS thật từ GeoJSON và đo khoảng cách đường bộ thật bằng mét."""
    repo_root = Path(__file__).resolve().parents[2]
    geo_path = repo_root / "lang_dai_hoc_coordinates.geojson"
    selected_ids = [
        "phuc_dat_tower",
        "cho_dong_hoa",
        "ktx_khu_b",
        "ho_da_01",
        "hcmiu",
        "hcmus_cs2",
        "hcmut_cs2",
        "ktx_khu_a",
        "nha_van_hoa_sinh_vien",
        "uit",
        "ga_metro_dhqg",
    ]
    short_override = {
        "phuc_dat_tower": "Phúc Đạt",
        "cho_dong_hoa": "Chợ Đ.Hòa",
        "ktx_khu_b": "KTX B",
        "ho_da_01": "Hồ Đá",
        "hcmiu": "HCMIU",
        "hcmus_cs2": "HCMUS",
        "hcmut_cs2": "HCMUT",
        "ktx_khu_a": "KTX A",
        "nha_van_hoa_sinh_vien": "NVHSV",
        "uit": "UIT",
        "ga_metro_dhqg": "Ga ĐHQG",
    }

    coords: dict[str, tuple[str, float, float]] = {}
    data = json.loads(geo_path.read_text(encoding="utf-8"))
    for feat in data["features"]:
        pid = feat["properties"]["id"]
        if pid in short_override:
            lon, lat = feat["geometry"]["coordinates"]
            coords[pid] = (short_override[pid], float(lat), float(lon))

    # Chiếu Equirectangular giữ đúng tỷ lệ hình học thực tế lên khung (110..850, 90..540)
    lats = [coords[pid][1] for pid in selected_ids]
    lons = [coords[pid][2] for pid in selected_ids]
    lat0 = 0.5 * (min(lats) + max(lats))
    cos_lat0 = math.cos(math.radians(lat0))

    raw_xy: dict[str, tuple[float, float]] = {}
    for pid in selected_ids:
        _name, lat, lon = coords[pid]
        raw_xy[pid] = ((lon - min(lons)) * cos_lat0, max(lats) - lat)

    max_dx = max(xy[0] for xy in raw_xy.values()) or 1.0
    max_dy = max(xy[1] for xy in raw_xy.values()) or 1.0
    scale = min(740.0 / max_dx, 450.0 / max_dy)
    off_x = 105.0 + 0.5 * (740.0 - max_dx * scale)
    off_y = 85.0 + 0.5 * (450.0 - max_dy * scale)

    pts_xy: list[list[float]] = []
    for pid in selected_ids:
        rx, ry = raw_xy[pid]
        pts_xy.append([off_x + rx * scale, off_y + ry * scale])

    # Giãn nhẹ các đỉnh quá sát nhau (như Phúc Đạt - Chợ Đông Hòa) để không đè nhãn
    # trong khi vẫn giữ hướng địa lý và khoảng cách mét đường bộ thật trên cạnh.
    min_sep = 115.0
    for _ in range(80):
        moved = False
        for i in range(len(pts_xy)):
            for j in range(i + 1, len(pts_xy)):
                dx = pts_xy[j][0] - pts_xy[i][0]
                dy = pts_xy[j][1] - pts_xy[i][1]
                d = math.hypot(dx, dy)
                if d < min_sep:
                    if d < 1e-3:
                        dx, dy, d = 1.0, 0.3, math.hypot(1.0, 0.3)
                    push = 0.5 * (min_sep - d)
                    ux, uy = dx / d, dy / d
                    pts_xy[i][0] -= ux * push
                    pts_xy[i][1] -= uy * push
                    pts_xy[j][0] += ux * push
                    pts_xy[j][1] += uy * push
                    moved = True
        for p in pts_xy:
            p[0] = max(85.0, min(865.0, p[0]))
            p[1] = max(80.0, min(555.0, p[1]))
        if not moved:
            break

    nodes_out: list[tuple[str, str, float, float]] = []
    for idx, pid in enumerate(selected_ids):
        name, _lat, _lon = coords[pid]
        nodes_out.append((pid, name, pts_xy[idx][0], pts_xy[idx][1]))

    edge_specs = [
        ("phuc_dat_tower", "cho_dong_hoa", 20),
        ("phuc_dat_tower", "ktx_khu_b", 25),
        ("cho_dong_hoa", "ho_da_01", 18),
        ("cho_dong_hoa", "hcmut_cs2", 22),
        ("ktx_khu_b", "ho_da_01", 20),
        ("ktx_khu_b", "hcmus_cs2", 16),
        ("ktx_khu_b", "ga_metro_dhqg", 15),
        ("ho_da_01", "hcmiu", 14),
        ("ho_da_01", "hcmus_cs2", 16),
        ("hcmiu", "hcmut_cs2", 18),
        ("hcmiu", "ktx_khu_a", 16),
        ("hcmiu", "nha_van_hoa_sinh_vien", 20),
        ("hcmut_cs2", "ktx_khu_a", 24),
        ("ktx_khu_a", "uit", 18),
        ("hcmus_cs2", "nha_van_hoa_sinh_vien", 18),
        ("hcmus_cs2", "ga_metro_dhqg", 16),
        ("nha_van_hoa_sinh_vien", "uit", 22),
        ("nha_van_hoa_sinh_vien", "ga_metro_dhqg", 14),
        ("ga_metro_dhqg", "uit", 16),
    ]

    edges_out: list[tuple[str, str, int, int]] = []
    for u_id, v_id, cap in edge_specs:
        dist_m = None
        if map_engine is not None:
            r = map_engine.route_pois(u_id, v_id, weight_code=0, algo_code=2)
            if r.get("found"):
                dist_m = int(round(float(r["road_distance_m"])))
        if dist_m is None:
            _, lat1, lon1 = coords[u_id]
            _, lat2, lon2 = coords[v_id]
            dist_m = int(round(_haversine_m(lat1, lon1, lat2, lon2)))
        edges_out.append((u_id, v_id, max(1, dist_m), cap))

    return nodes_out, edges_out


def load_preset(
    graph: RustDemoGraph,
    preset_name: str,
    map_engine: RealMapEngine | None = None,
) -> tuple[int | None, int | None, int, int, str]:
    """Nạp mẫu đồ thị theo tên.

    Trả về `(source_id, target_id, category, algo_code, unit_suffix)`.
    category: 0 = Đường đi ngắn nhất, 1 = Luồng cực đại.
    """
    graph.clear()

    if preset_name == "Mạng lõi IP/OSPF & MPLS-TE (12 router)":
        coords = [
            ("R0", 75.0, 295.0),
            ("R1", 250.0, 115.0),
            ("R2", 250.0, 245.0),
            ("R3", 250.0, 480.0),
            ("R10", 390.0, 415.0),
            ("R4", 510.0, 115.0),
            ("R5", 510.0, 325.0),
            ("R6", 510.0, 480.0),
            ("R7", 700.0, 115.0),
            ("R8", 700.0, 265.0),
            ("R9", 700.0, 480.0),
            ("R11", 865.0, 295.0),
        ]
        vs = [graph.add_vertex(lbl, x, y) for lbl, x, y in coords]
        links = [
            (0, 1, 14, 80), (0, 2, 22, 70), (0, 3, 7, 70),
            (1, 4, 15, 50), (1, 5, 19, 30), (2, 5, 21, 40),
            (2, 8, 42, 20), (3, 10, 4, 60), (10, 6, 4, 55),
            (3, 6, 16, 25), (4, 5, 8, 25), (6, 5, 9, 25),
            (4, 7, 13, 40), (5, 8, 12, 45), (6, 9, 5, 35),
            (7, 8, 9, 20), (7, 11, 12, 75), (8, 11, 11, 80),
            (9, 11, 6, 75),
        ]
        # Ánh xạ theo thứ tự: R0..R3 (0..3), R10 (4), R4..R6 (5..7), R7..R9 (8..10), R11 (11)
        idx_map = {0: 0, 1: 1, 2: 2, 3: 3, 10: 4, 4: 5, 5: 6, 6: 7, 7: 8, 8: 9, 9: 10, 11: 11}
        for u, v, w, c in links:
            graph.add_edge(vs[idx_map[u]], vs[idx_map[v]], w, c, True)
        return vs[0], vs[11], 0, 0, "ms"

    if preset_name == "Tuyến quang EDFA trọng số âm (10 nút)":
        coords = [
            ("N0", 75.0, 295.0),
            ("N1", 210.0, 135.0),
            ("N2", 345.0, 135.0),
            ("N3", 615.0, 135.0),
            ("N4", 755.0, 135.0),
            ("N5", 210.0, 455.0),
            ("N6", 345.0, 455.0),
            ("N7", 635.0, 455.0),
            ("N8", 765.0, 455.0),
            ("N9", 870.0, 295.0),
        ]
        vs = [graph.add_vertex(lbl, x, y) for lbl, x, y in coords]
        edges_edfa = [
            (0, 1, 8), (1, 2, -3), (2, 3, 7), (3, 4, -4), (4, 9, 6),
            (0, 5, 11), (5, 6, 4), (6, 7, -2), (7, 8, 5), (8, 9, 3),
            (1, 5, 5), (2, 6, 6), (3, 7, 2), (6, 4, 4),
        ]
        for u, v, w in edges_edfa:
            graph.add_edge(vs[u], vs[v], w, 10, True)
        return vs[0], vs[9], 0, 3, "dB"

    if preset_name == "Làng Đại học ĐHQG-HCM (11 đỉnh - mét thật)":
        nodes_out, edges_out = _load_real_11_nodes_and_edges(map_engine)
        vid_by_pid: dict[str, int] = {}
        for pid, name, x, y in nodes_out:
            vid_by_pid[pid] = graph.add_vertex(name, x, y)
        for u_id, v_id, dist_m, cap in edges_out:
            graph.add_edge(vid_by_pid[u_id], vid_by_pid[v_id], dist_m, cap, False)
        return vid_by_pid["phuc_dat_tower"], vid_by_pid["uit"], 0, 2, "m"

    if preset_name == "Mạng Luồng Cực Đại CLRS (6 đỉnh)":
        s = graph.add_vertex("S", 130, 305)
        v1 = graph.add_vertex("V1", 345, 160)
        v2 = graph.add_vertex("V2", 345, 450)
        v3 = graph.add_vertex("V3", 605, 160)
        v4 = graph.add_vertex("V4", 605, 450)
        t = graph.add_vertex("T", 815, 305)

        graph.add_edge(s, v1, 10, 16, True)
        graph.add_edge(s, v2, 12, 13, True)
        graph.add_edge(v1, v2, 7, 10, True)
        graph.add_edge(v2, v1, 7, 4, True)
        graph.add_edge(v1, v3, 14, 12, True)
        graph.add_edge(v3, v2, 15, 9, True)
        graph.add_edge(v2, v4, 14, 14, True)
        graph.add_edge(v4, v3, 12, 7, True)
        graph.add_edge(v3, t, 11, 20, True)
        graph.add_edge(v4, t, 11, 4, True)
        return s, t, 1, 11, ""

    if preset_name == "So sánh A* và Dijkstra (9 đỉnh)":
        s = graph.add_vertex("Đầu", 295, 290)
        w1 = graph.add_vertex("Bẫy 1", 125, 220)
        w2 = graph.add_vertex("Bẫy 2", 165, 95)
        w3 = graph.add_vertex("Bẫy 3", 145, 435)
        m1 = graph.add_vertex("Giữa 1", 470, 185)
        m2 = graph.add_vertex("Giữa 2", 470, 395)
        m3 = graph.add_vertex("Trạm", 645, 290)
        n1 = graph.add_vertex("Vòng", 640, 105)
        t = graph.add_vertex("Đích", 825, 290)

        graph.add_edge(s, w1, 9, 10, False)
        graph.add_edge(s, w3, 10, 10, False)
        graph.add_edge(w1, w2, 7, 10, False)
        graph.add_edge(w2, m1, 16, 10, False)
        graph.add_edge(w3, m2, 17, 10, False)

        graph.add_edge(s, m1, 10, 15, False)
        graph.add_edge(s, m2, 11, 15, False)
        graph.add_edge(m1, m3, 10, 15, False)
        graph.add_edge(m2, m3, 12, 15, False)
        graph.add_edge(m1, n1, 9, 12, False)
        graph.add_edge(n1, t, 14, 12, False)
        graph.add_edge(m3, t, 9, 18, False)
        return s, t, 0, 1, ""

    if preset_name == "Trọng số âm - Bellman-Ford (6 đỉnh)":
        s = graph.add_vertex("S", 120, 305)
        a = graph.add_vertex("A", 315, 140)
        b = graph.add_vertex("B", 380, 470)
        c = graph.add_vertex("C", 615, 160)
        d = graph.add_vertex("D", 555, 450)
        t = graph.add_vertex("T", 815, 305)

        graph.add_edge(s, a, 6, 10, True)
        graph.add_edge(s, b, 7, 10, True)
        graph.add_edge(a, c, 5, 10, True)
        graph.add_edge(a, b, 8, 10, True)
        graph.add_edge(a, d, -4, 10, True)
        graph.add_edge(b, c, -3, 10, True)
        graph.add_edge(b, d, 9, 10, True)
        graph.add_edge(c, a, -2, 10, True)
        graph.add_edge(d, c, 7, 10, True)
        graph.add_edge(c, t, 4, 10, True)
        graph.add_edge(d, t, 2, 10, True)
        return s, t, 0, 3, ""

    return None, None, 0, 2, ""
