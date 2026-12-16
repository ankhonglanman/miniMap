"""C-ABI bridge from the GTK4/Cairo Linux demo app to Rust `libnav_ffi.so`."""

from __future__ import annotations

import ctypes
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any


ALGO_DIJKSTRA = 0
ALGO_ASTAR = 1
ALGO_BI_ASTAR = 2
ALGO_BELLMAN_FORD = 3
ALGO_BFS_UNWEIGHTED = 4

ALGO_EDMONDS_KARP = 10
ALGO_DINIC = 11
ALGO_FORD_FULKERSON = 12

SHORTEST_PATH_ALGOS: list[tuple[int, str, str]] = [
    (ALGO_BI_ASTAR, "A* Hai chiều (Bi-A*)", "Tìm kiếm heuristic hai chiều (tối ưu nhanh nhất)"),
    (ALGO_ASTAR, "A* (Heuristic Euclid)", "Heuristic một chiều đảm bảo tối ưu tuyệt đối"),
    (ALGO_DIJKSTRA, "Dijkstra", "Thuật toán chuẩn cho đồ thị trọng số không âm"),
    (ALGO_BELLMAN_FORD, "Bellman-Ford", "Hỗ trợ cạnh trọng số âm & phát hiện chu trình âm"),
    (ALGO_BFS_UNWEIGHTED, "BFS (Ít cạnh nhất)", "Tìm đường qua ít cạnh nhất (bỏ qua trọng số)"),
]

MAX_FLOW_ALGOS: list[tuple[int, str, str]] = [
    (ALGO_DINIC, "Dinic (Đồ thị tầng + DFS)", "Dựng đồ thị tầng & đẩy luồng chặn nhanh"),
    (ALGO_EDMONDS_KARP, "Edmonds-Karp (BFS)", "Tìm đường tăng luồng ít cạnh nhất mỗi bước"),
    (ALGO_FORD_FULKERSON, "Ford-Fulkerson (DFS)", "Tìm đường tăng luồng DFS ưu tiên dung lượng dư lớn"),
]


@dataclass
class VertexItem:
    id: int
    label: str
    x: float
    y: float


@dataclass
class EdgeItem:
    id: int
    u: int
    v: int
    weight: int
    capacity: int
    directed: bool


def default_ffi_lib_path() -> Path:
    repo_root = Path(__file__).resolve().parents[2]
    if sys.platform == "win32":
        lib_name = "nav_ffi.dll"
    elif sys.platform == "darwin":
        lib_name = "libnav_ffi.dylib"
    else:
        lib_name = "libnav_ffi.so"
    return repo_root / "rust" / "target" / "release" / lib_name


def default_roads_navbin_path() -> Path:
    repo_root = Path(__file__).resolve().parents[2]
    return repo_root / "data" / "compiled" / "lang_dai_hoc_roads.navbin"


def default_osm_roads_json_path() -> Path:
    repo_root = Path(__file__).resolve().parents[2]
    return repo_root / "data" / "osm_roads_lang_dai_hoc.json"


class _NavFfiLib:
    """Singleton ctypes loader for `libnav_ffi.so`."""

    def __init__(self, so_path: Path | None = None) -> None:
        path = so_path or default_ffi_lib_path()
        if not path.exists():
            raise FileNotFoundError(
                f"Rust shared library not found at {path}. Build it via: cargo build --release -p nav-ffi"
            )
        lib = ctypes.CDLL(str(path))
        self.lib = lib

        c_void_p = ctypes.c_void_p
        c_char_p = ctypes.c_char_p
        c_uint32 = ctypes.c_uint32
        c_int32 = ctypes.c_int32
        c_int64 = ctypes.c_int64
        c_double = ctypes.c_double

        lib.nav_string_free.argtypes = [c_void_p]
        lib.nav_string_free.restype = None

        lib.demo_graph_new.argtypes = []
        lib.demo_graph_new.restype = c_void_p

        lib.demo_graph_free.argtypes = [c_void_p]
        lib.demo_graph_free.restype = None

        lib.demo_graph_clear.argtypes = [c_void_p]
        lib.demo_graph_clear.restype = None

        lib.demo_graph_add_vertex.argtypes = [c_void_p, c_char_p, c_double, c_double]
        lib.demo_graph_add_vertex.restype = c_uint32

        lib.demo_graph_move_vertex.argtypes = [c_void_p, c_uint32, c_double, c_double]
        lib.demo_graph_move_vertex.restype = c_int32

        lib.demo_graph_rename_vertex.argtypes = [c_void_p, c_uint32, c_char_p]
        lib.demo_graph_rename_vertex.restype = c_int32

        lib.demo_graph_remove_vertex.argtypes = [c_void_p, c_uint32]
        lib.demo_graph_remove_vertex.restype = c_int32

        lib.demo_graph_add_edge.argtypes = [
            c_void_p,
            c_uint32,
            c_uint32,
            c_int64,
            c_int64,
            c_int32,
        ]
        lib.demo_graph_add_edge.restype = c_uint32

        lib.demo_graph_update_edge.argtypes = [
            c_void_p,
            c_uint32,
            c_int64,
            c_int64,
            c_int32,
        ]
        lib.demo_graph_update_edge.restype = c_int32

        lib.demo_graph_reverse_edge.argtypes = [c_void_p, c_uint32]
        lib.demo_graph_reverse_edge.restype = c_int32

        lib.demo_graph_remove_edge.argtypes = [c_void_p, c_uint32]
        lib.demo_graph_remove_edge.restype = c_int32

        lib.demo_graph_run_algorithm_json.argtypes = [
            c_void_p,
            c_int32,
            c_uint32,
            c_uint32,
        ]
        lib.demo_graph_run_algorithm_json.restype = c_void_p

        lib.demo_graph_compare_json.argtypes = [
            c_void_p,
            c_int32,
            c_uint32,
            c_uint32,
        ]
        lib.demo_graph_compare_json.restype = c_void_p

        # Real-map street network routing C-ABI
        lib.nav_engine_load_file.argtypes = [c_char_p]
        lib.nav_engine_load_file.restype = c_void_p

        lib.nav_engine_free.argtypes = [c_void_p]
        lib.nav_engine_free.restype = None

        lib.nav_engine_search_pois_json.argtypes = [c_void_p, c_char_p, c_uint32]
        lib.nav_engine_search_pois_json.restype = c_void_p

        lib.nav_engine_route_pois_json.argtypes = [
            c_void_p,
            c_char_p,
            c_char_p,
            c_int32,
            c_int32,
        ]
        lib.nav_engine_route_pois_json.restype = c_void_p


_LIB_SINGLETON: _NavFfiLib | None = None


def get_ffi_lib(so_path: Path | None = None) -> _NavFfiLib:
    global _LIB_SINGLETON
    if _LIB_SINGLETON is None:
        _LIB_SINGLETON = _NavFfiLib(so_path)
    return _LIB_SINGLETON


class RustDemoGraph:
    """Interactive graph backed directly by Rust `DemoGraphHandle`."""

    def __init__(self, so_path: Path | None = None) -> None:
        self._ffi = get_ffi_lib(so_path)
        self._handle = self._ffi.lib.demo_graph_new()
        if not self._handle:
            raise RuntimeError("Failed to allocate Rust DemoGraphHandle")
        self.vertices: dict[int, VertexItem] = {}
        self.edges: dict[int, EdgeItem] = {}

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._ffi.lib.demo_graph_free(self._handle)
            self._handle = None

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    def _consume_json(self, ptr: int | None) -> dict[str, Any]:
        if not ptr:
            return {"ok": False, "error": "Null response from Rust FFI", "steps": []}
        try:
            raw = ctypes.cast(ptr, ctypes.c_char_p).value
            if raw is None:
                return {"ok": False, "error": "Empty response from Rust FFI", "steps": []}
            return json.loads(raw.decode("utf-8"))
        finally:
            self._ffi.lib.nav_string_free(ptr)

    def clear(self) -> None:
        self._ffi.lib.demo_graph_clear(self._handle)
        self.vertices.clear()
        self.edges.clear()

    def add_vertex(self, label: str, x: float, y: float) -> int:
        vid = int(self._ffi.lib.demo_graph_add_vertex(self._handle, label.encode("utf-8"), float(x), float(y)))
        if vid == 0:
            raise RuntimeError("Rust failed to add vertex")
        clean = label.strip() or f"V{vid}"
        self.vertices[vid] = VertexItem(id=vid, label=clean, x=float(x), y=float(y))
        return vid

    def move_vertex(self, vertex_id: int, x: float, y: float) -> bool:
        ok = bool(self._ffi.lib.demo_graph_move_vertex(self._handle, int(vertex_id), float(x), float(y)))
        if ok and vertex_id in self.vertices:
            self.vertices[vertex_id].x = float(x)
            self.vertices[vertex_id].y = float(y)
        return ok

    def rename_vertex(self, vertex_id: int, label: str) -> bool:
        ok = bool(self._ffi.lib.demo_graph_rename_vertex(self._handle, int(vertex_id), label.encode("utf-8")))
        if ok and vertex_id in self.vertices and label.strip():
            self.vertices[vertex_id].label = label.strip()
        return ok

    def remove_vertex(self, vertex_id: int) -> bool:
        ok = bool(self._ffi.lib.demo_graph_remove_vertex(self._handle, int(vertex_id)))
        if ok:
            self.vertices.pop(vertex_id, None)
            self.edges = {eid: e for eid, e in self.edges.items() if e.u != vertex_id and e.v != vertex_id}
        return ok

    def add_edge(self, u: int, v: int, weight: int, capacity: int, directed: bool) -> int:
        if capacity < 0:
            raise ValueError("Capacity cannot be negative")
        eid = int(
            self._ffi.lib.demo_graph_add_edge(
                self._handle,
                int(u),
                int(v),
                int(weight),
                int(capacity),
                1 if directed else 0,
            )
        )
        if eid == 0:
            raise RuntimeError(f"Failed to add edge {u} -> {v}")
        self.edges[eid] = EdgeItem(
            id=eid,
            u=int(u),
            v=int(v),
            weight=int(weight),
            capacity=int(capacity),
            directed=bool(directed),
        )
        return eid

    def update_edge(self, edge_id: int, weight: int, capacity: int, directed: bool) -> bool:
        if capacity < 0:
            return False
        ok = bool(
            self._ffi.lib.demo_graph_update_edge(
                self._handle,
                int(edge_id),
                int(weight),
                int(capacity),
                1 if directed else 0,
            )
        )
        if ok and edge_id in self.edges:
            e = self.edges[edge_id]
            e.weight = int(weight)
            e.capacity = int(capacity)
            e.directed = bool(directed)
        return ok

    def reverse_edge(self, edge_id: int) -> bool:
        ok = bool(self._ffi.lib.demo_graph_reverse_edge(self._handle, int(edge_id)))
        if ok and edge_id in self.edges:
            e = self.edges[edge_id]
            e.u, e.v = e.v, e.u
        return ok

    def remove_edge(self, edge_id: int) -> bool:
        ok = bool(self._ffi.lib.demo_graph_remove_edge(self._handle, int(edge_id)))
        if ok:
            self.edges.pop(edge_id, None)
        return ok

    def run_algorithm(self, algo_code: int, source_id: int, target_id: int) -> dict[str, Any]:
        ptr = self._ffi.lib.demo_graph_run_algorithm_json(
            self._handle,
            int(algo_code),
            int(source_id),
            int(target_id),
        )
        return self._consume_json(ptr)

    def compare_all(self, category_code: int, source_id: int, target_id: int) -> dict[str, Any]:
        ptr = self._ffi.lib.demo_graph_compare_json(
            self._handle,
            int(category_code),
            int(source_id),
            int(target_id),
        )
        return self._consume_json(ptr)


class RealMapEngine:
    """Bộ định tuyến trên mạng đường phố OpenStreetMap thực tế (.navbin)."""

    def __init__(
        self,
        navbin_path: Path | None = None,
        so_path: Path | None = None,
    ) -> None:
        self._ffi = get_ffi_lib(so_path)
        path = navbin_path or default_roads_navbin_path()
        if not path.exists():
            raise FileNotFoundError(f"Không tìm thấy dữ liệu đồ thị đường thật tại {path}")
        self._handle = self._ffi.lib.nav_engine_load_file(str(path).encode("utf-8"))
        if not self._handle:
            raise RuntimeError(f"Không thể nạp dữ liệu đồ thị từ {path}")

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._ffi.lib.nav_engine_free(self._handle)
            self._handle = None

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    def _consume_json_any(self, ptr: int | None) -> Any:
        if not ptr:
            return None
        try:
            raw = ctypes.cast(ptr, ctypes.c_char_p).value
            if raw is None:
                return None
            return json.loads(raw.decode("utf-8"))
        finally:
            self._ffi.lib.nav_string_free(ptr)

    def get_all_pois(self) -> list[dict[str, Any]]:
        return self.search_pois("", limit=100)

    def search_pois(self, query: str, limit: int = 20) -> list[dict[str, Any]]:
        ptr = self._ffi.lib.nav_engine_search_pois_json(
            self._handle,
            query.encode("utf-8"),
            int(limit),
        )
        res = self._consume_json_any(ptr)
        return res if isinstance(res, list) else []

    def route_pois(
        self,
        start_id: str,
        goal_id: str,
        weight_code: int = 0,
        algo_code: int = 2,
    ) -> dict[str, Any]:
        t0 = time.perf_counter()
        ptr = self._ffi.lib.nav_engine_route_pois_json(
            self._handle,
            start_id.encode("utf-8"),
            goal_id.encode("utf-8"),
            int(weight_code),
            int(algo_code),
        )
        elapsed_us = (time.perf_counter() - t0) * 1e6
        res = self._consume_json_any(ptr)
        if not isinstance(res, dict):
            return {
                "found": False,
                "algorithm_code": algo_code,
                "weight_code": weight_code,
                "runtime_us": elapsed_us,
                "coordinates": [],
            }
        res["runtime_us"] = elapsed_us
        res["algorithm_code"] = algo_code
        res["weight_code"] = weight_code
        return res

    def compare_algorithms(
        self,
        start_id: str,
        goal_id: str,
        weight_code: int = 0,
    ) -> tuple[bool, list[dict[str, Any]]]:
        specs = [
            (2, "A* Hai chiều (Bi-A*)"),
            (1, "A* (Heuristic Euclid)"),
            (0, "Dijkstra"),
        ]
        rows: list[dict[str, Any]] = []
        for code, label in specs:
            r = self.route_pois(start_id, goal_id, weight_code=weight_code, algo_code=code)
            r["label"] = label
            rows.append(r)

        key_metric = "road_duration_s" if weight_code == 1 else "road_distance_m"
        vals = [round(float(r[key_metric]), 1) for r in rows if r.get("found")]
        all_match = len(vals) == len(rows) and len(set(vals)) == 1
        return all_match, rows
