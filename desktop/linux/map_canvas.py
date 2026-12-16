"""Bản đồ đường phố OpenStreetMap thực tế + 54 POI (Cairo phẳng Trắng/Đen/Xám/Xanh dương đậm)."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import cairo
import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Pango", "1.0")
gi.require_version("PangoCairo", "1.0")
from gi.repository import Gtk, Pango, PangoCairo  # noqa: E402

from canvas import _hex, _rounded_rect  # noqa: E402
from rust_bridge import default_osm_roads_json_path  # noqa: E402


MAJOR_HIGHWAYS = {"motorway", "trunk", "primary", "secondary", "motorway_link", "trunk_link", "primary_link", "secondary_link"}
MID_HIGHWAYS = {"tertiary", "tertiary_link", "unclassified", "residential"}

PRIORITY_LANDMARKS = {
    "phuc_dat_tower",
    "uit",
    "hcmut_cs2",
    "hcmus_cs2",
    "hcmiu",
    "uel",
    "hcmussh_cs2",
    "uhs",
    "ktx_khu_a",
    "ktx_khu_b",
    "ktx_co_may",
    "ho_da_01",
    "nha_van_hoa_sinh_vien",
    "thu_vien_trung_tam",
    "cho_dong_hoa",
    "go_di_an",
    "ga_metro_dhqg",
    "ben_xe_mien_dong_moi",
    "bv_hoan_my_thu_duc",
    "bv_ung_buou_cs2",
    "hcmuaf",
}


class RealMapDataset:
    """Nạp dữ liệu mạng đường OSM thực tế và chiếu sang đơn vị mét thực địa."""

    def __init__(self, json_path: Path | None = None) -> None:
        path = json_path or default_osm_roads_json_path()
        raw = json.loads(path.read_text(encoding="utf-8"))
        nodes = raw["nodes"]
        edges = raw["edges"]

        lats = [float(n["lat"]) for n in nodes]
        lons = [float(n["lon"]) for n in nodes]
        self.lat0 = 0.5 * (min(lats) + max(lats))
        self.lon0 = 0.5 * (min(lons) + max(lons))
        self.m_per_deg_lat = 111_320.0
        self.m_per_deg_lon = 111_320.0 * math.cos(math.radians(self.lat0))

        self.node_xy: list[tuple[float, float]] = [
            self.project_lat_lon(float(n["lat"]), float(n["lon"])) for n in nodes
        ]

        seen: set[tuple[int, int]] = set()
        self.major_segs: list[tuple[float, float, float, float]] = []
        self.mid_segs: list[tuple[float, float, float, float]] = []
        self.minor_segs: list[tuple[float, float, float, float]] = []

        for e in edges:
            u = int(e["u"])
            v = int(e["v"])
            if u == v:
                continue
            key = (u, v) if u < v else (v, u)
            if key in seen:
                continue
            seen.add(key)
            x1, y1 = self.node_xy[u]
            x2, y2 = self.node_xy[v]
            hw = str(e.get("highway", ""))
            if hw in MAJOR_HIGHWAYS:
                self.major_segs.append((x1, y1, x2, y2))
            elif hw in MID_HIGHWAYS:
                self.mid_segs.append((x1, y1, x2, y2))
            else:
                self.minor_segs.append((x1, y1, x2, y2))

    def project_lat_lon(self, lat: float, lon: float) -> tuple[float, float]:
        x_m = (lon - self.lon0) * self.m_per_deg_lon
        y_m = -(lat - self.lat0) * self.m_per_deg_lat
        return x_m, y_m


@dataclass
class RealMapState:
    pois: list[dict[str, Any]] = field(default_factory=list)
    start_id: str | None = None
    goal_id: str | None = None
    hover_id: str | None = None
    route_coords: list[tuple[float, float]] = field(default_factory=list)  # (lon, lat)
    dark_mode: bool = False


class RealMapRenderer:
    """Bộ vẽ bản đồ thực tế Cairo phẳng kèm bộ đệm bề mặt mạng đường."""

    def __init__(self, dataset: RealMapDataset) -> None:
        self.dataset = dataset
        self._cache_key: tuple[int, int, float, float, float, bool] | None = None
        self._cache_surf: cairo.ImageSurface | None = None

    def _ensure_road_cache(
        self, width: int, height: int, pan_x: float, pan_y: float, zoom: float, dark: bool
    ) -> cairo.ImageSurface:
        key = (width, height, round(pan_x, 2), round(pan_y, 2), round(zoom, 6), dark)
        if self._cache_key == key and self._cache_surf is not None:
            return self._cache_surf

        surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, max(1, width), max(1, height))
        cr = cairo.Context(surf)
        bg = _hex("#0B111A") if dark else _hex("#F8FAFC")
        cr.set_source_rgb(*bg)
        cr.rectangle(0, 0, width, height)
        cr.fill()

        cr.save()
        cr.translate(pan_x, pan_y)
        cr.scale(zoom, zoom)

        minor_c = _hex("#1E293B") if dark else _hex("#E2E8F0")
        mid_c = _hex("#334155") if dark else _hex("#CBD5E1")
        major_c = _hex("#475569") if dark else _hex("#94A3B8")

        # Giữ độ dày nét ổn định theo pixel ở mọi mức zoom
        inv_z = 1.0 / max(zoom, 1e-4)

        for segs, col, px_w in (
            (self.dataset.minor_segs, minor_c, 0.7),
            (self.dataset.mid_segs, mid_c, 1.25),
            (self.dataset.major_segs, major_c, 2.3),
        ):
            cr.new_path()
            cr.set_source_rgb(*col)
            cr.set_line_width(px_w * inv_z)
            cr.set_line_cap(cairo.LINE_CAP_ROUND)
            for x1, y1, x2, y2 in segs:
                cr.move_to(x1, y1)
                cr.line_to(x2, y2)
            cr.stroke()

        cr.restore()
        self._cache_key = key
        self._cache_surf = surf
        return surf

    def _draw_pill(
        self,
        cr: cairo.Context,
        text: str,
        x_left: float,
        y_mid: float,
        bg_rgb: tuple[float, float, float],
        fg_rgb: tuple[float, float, float],
        bd_rgb: tuple[float, float, float],
        font_str: str = "Sans Bold 8",
    ) -> tuple[float, float, float, float]:
        layout = PangoCairo.create_layout(cr)
        layout.set_font_description(Pango.FontDescription(font_str))
        layout.set_text(text, -1)
        tw, th = layout.get_pixel_size()
        px, py = 5.0, 2.0
        w = tw + 2 * px
        h = th + 2 * py
        y_top = y_mid - 0.5 * h

        cr.new_path()
        _rounded_rect(cr, x_left, y_top, w, h, 4.5)
        cr.set_source_rgb(*bg_rgb)
        cr.fill_preserve()
        cr.set_source_rgb(*bd_rgb)
        cr.set_line_width(1.0)
        cr.stroke()

        cr.set_source_rgb(*fg_rgb)
        cr.move_to(x_left + px, y_top + py)
        PangoCairo.show_layout(cr, layout)
        cr.new_path()
        return (x_left, y_top, x_left + w, y_top + h)

    def render(
        self,
        cr: cairo.Context,
        width: int,
        height: int,
        state: RealMapState,
        pan_x: float,
        pan_y: float,
        zoom: float,
    ) -> None:
        dark = state.dark_mode
        surf = self._ensure_road_cache(width, height, pan_x, pan_y, zoom, dark)
        cr.set_source_surface(surf, 0, 0)
        cr.paint()

        navy = _hex("#5B89B8") if dark else _hex("#1E3A5F")
        ink = _hex("#F1F5F9") if dark else _hex("#0F172A")
        halo_c = _hex("#0B111A") if dark else _hex("#FFFFFF")

        # Vẽ tuyến đường bộ thực tế
        if len(state.route_coords) >= 2:
            pts = [self.dataset.project_lat_lon(lat, lon) for lon, lat in state.route_coords]
            cr.save()
            cr.translate(pan_x, pan_y)
            cr.scale(zoom, zoom)
            inv_z = 1.0 / max(zoom, 1e-4)

            cr.new_path()
            cr.set_line_cap(cairo.LINE_CAP_ROUND)
            cr.set_line_join(cairo.LINE_JOIN_ROUND)
            cr.move_to(*pts[0])
            for x, y in pts[1:]:
                cr.line_to(x, y)
            cr.set_source_rgb(*halo_c)
            cr.set_line_width(7.2 * inv_z)
            cr.stroke_preserve()
            cr.set_source_rgb(*navy)
            cr.set_line_width(4.2 * inv_z)
            cr.stroke()
            cr.restore()

        # Chuẩn bị vị trí màn hình của 54 POI theo thứ tự ưu tiên hiển thị nhãn
        def prio(p: dict[str, Any]) -> int:
            pid = p["id"]
            if pid == state.hover_id:
                return 0
            if pid == state.start_id or pid == state.goal_id:
                return 1
            if pid in PRIORITY_LANDMARKS:
                return 2
            return 3

        sorted_pois = sorted(state.pois, key=prio)

        # Vẽ chấm tròn tất cả 54 POI trước
        screen_pos: dict[str, tuple[float, float]] = {}
        for p in state.pois:
            xm, ym = self.dataset.project_lat_lon(float(p["lat"]), float(p["lon"]))
            sx = xm * zoom + pan_x
            sy = ym * zoom + pan_y
            screen_pos[p["id"]] = (sx, sy)
            if sx < -30 or sx > width + 30 or sy < -30 or sy > height + 30:
                continue

            pid = p["id"]
            is_s = pid == state.start_id
            is_t = pid == state.goal_id
            is_h = pid == state.hover_id

            if is_s:
                r = 8.5
                fill, bd = _hex("#0F172A"), halo_c
            elif is_t:
                r = 8.5
                fill, bd = navy, halo_c
            elif is_h:
                r = 7.0
                fill, bd = _hex("#475569"), halo_c
            elif pid in PRIORITY_LANDMARKS:
                r = 5.0
                fill, bd = (_hex("#E2E8F0") if dark else _hex("#FFFFFF")), (_hex("#64748B") if dark else _hex("#334155"))
            else:
                r = 3.8
                fill, bd = (_hex("#94A3B8") if dark else _hex("#FFFFFF")), (_hex("#475569") if dark else _hex("#64748B"))

            cr.new_path()
            cr.arc(sx, sy, r, 0, math.tau)
            cr.set_source_rgb(*fill)
            cr.fill_preserve()
            cr.set_source_rgb(*bd)
            cr.set_line_width(2.2 if (is_s or is_t or is_h) else 1.4)
            cr.stroke()

        # Vẽ nhãn không chồng lấn
        placed_boxes: list[tuple[float, float, float, float]] = []
        for p in sorted_pois:
            pid = p["id"]
            sx, sy = screen_pos[pid]
            if sx < 10 or sx > width - 80 or sy < 15 or sy > height - 45:
                continue
            pr = prio(p)
            # Chỉ hiện nhóm phụ khi zoom đủ gần hoặc đang hover
            if pr == 3 and zoom < 0.25:
                continue

            prefix = "S: " if pid == state.start_id else ("T: " if pid == state.goal_id else "")
            text = prefix + p["short_name"]
            if pid == state.hover_id and p.get("name") and p["name"] != p["short_name"]:
                text = p["short_name"]

            if pid == state.start_id:
                bg, fg, bd = _hex("#0F172A"), (1.0, 1.0, 1.0), _hex("#64748B") if dark else _hex("#0F172A")
                font = "Sans Bold 8.5"
            elif pid == state.goal_id:
                bg, fg, bd = _hex("#1E3A5F"), (1.0, 1.0, 1.0), navy
                font = "Sans Bold 8.5"
            elif pid == state.hover_id:
                bg, fg, bd = _hex("#1E293B") if dark else _hex("#0F172A"), (1.0, 1.0, 1.0), ink
                font = "Sans Bold 8.5"
            else:
                bg = _hex("#162030") if dark else _hex("#FFFFFF")
                fg = _hex("#CBD5E1") if dark else _hex("#1E293B")
                bd = _hex("#334155") if dark else _hex("#CBD5E1")
                font = "Sans 7.8"

            # Đo trước kích thước nhãn để tránh chồng đè
            layout = PangoCairo.create_layout(cr)
            layout.set_font_description(Pango.FontDescription(font))
            layout.set_text(text, -1)
            tw, th = layout.get_pixel_size()
            x0 = sx + 10.0
            y0 = sy - 0.5 * (th + 4.0)
            x1 = x0 + tw + 10.0
            y1 = y0 + th + 4.0

            if pr >= 2:
                pad = 3.0
                collides = any(
                    not (x1 + pad < bx0 or x0 - pad > bx1 or y1 + pad < by0 or y0 - pad > by1)
                    for bx0, by0, bx1, by1 in placed_boxes
                )
                if collides:
                    continue

            box = self._draw_pill(cr, text, x0, sy, bg, fg, bd, font_str=font)
            placed_boxes.append(box)

        self._draw_scale_and_legend(cr, width, height, state, zoom)

    def _draw_scale_and_legend(
        self, cr: cairo.Context, width: int, height: int, state: RealMapState, zoom: float
    ) -> None:
        dark = state.dark_mode
        navy = _hex("#5B89B8") if dark else _hex("#1E3A5F")
        ink = _hex("#F1F5F9") if dark else _hex("#0F172A")
        card_bg = _hex("#162030") if dark else _hex("#FFFFFF")
        card_bd = _hex("#334155") if dark else _hex("#CBD5E1")

        # Thanh thước tỷ lệ vật lý thực (mét / km)
        nice_meters = [50, 100, 200, 500, 1000, 2000, 5000]
        chosen_m = 500
        for m in nice_meters:
            if m * zoom >= 70.0:
                chosen_m = m
                break
        bar_px = chosen_m * zoom
        bar_label = f"{chosen_m // 1000} km" if chosen_m >= 1000 else f"{chosen_m} m"

        cr.new_path()
        _rounded_rect(cr, 12.0, height - 42.0, bar_px + 24.0, 30.0, 6.0)
        cr.set_source_rgb(*card_bg)
        cr.fill_preserve()
        cr.set_source_rgb(*card_bd)
        cr.set_line_width(1.0)
        cr.stroke()

        bx, by = 24.0, height - 21.0
        cr.new_path()
        cr.set_source_rgb(*ink)
        cr.set_line_width(2.0)
        cr.move_to(bx, by - 5.0)
        cr.line_to(bx, by)
        cr.line_to(bx + bar_px, by)
        cr.line_to(bx + bar_px, by - 5.0)
        cr.stroke()

        layout = PangoCairo.create_layout(cr)
        layout.set_font_description(Pango.FontDescription("Sans Bold 8"))
        layout.set_text(bar_label, -1)
        tw, th = layout.get_pixel_size()
        cr.set_source_rgb(*ink)
        cr.move_to(bx + 0.5 * (bar_px - tw), by - th - 3.0)
        PangoCairo.show_layout(cr, layout)

        # Chú thích nhỏ gọn bên phải thanh tỷ lệ
        lx = 12.0 + bar_px + 34.0
        items = [
            (_hex("#0F172A") if not dark else ink, "Điểm đi (S)"),
            (navy, "Điểm đến (T) / Tuyến"),
            (_hex("#64748B"), "54 địa điểm"),
        ]
        measured: list[tuple[tuple[float, float, float], Pango.Layout, int, int]] = []
        legend_w = 18.0
        for col, txt in items:
            l2 = PangoCairo.create_layout(cr)
            l2.set_font_description(Pango.FontDescription("Sans 8"))
            l2.set_text(txt, -1)
            tw2, th2 = l2.get_pixel_size()
            measured.append((col, l2, tw2, th2))
            legend_w += tw2 + 22.0

        if lx + legend_w < width - 10.0:
            _rounded_rect(cr, lx, height - 42.0, legend_w, 30.0, 6.0)
            cr.set_source_rgb(*card_bg)
            cr.fill_preserve()
            cr.set_source_rgb(*card_bd)
            cr.set_line_width(1.0)
            cr.stroke()

            cx = lx + 12.0
            cy = height - 27.0
            for col, l2, tw2, th2 in measured:
                cr.new_path()
                cr.arc(cx + 4.0, cy, 4.0, 0, math.tau)
                cr.set_source_rgb(*col)
                cr.fill()
                cr.set_source_rgb(*(_hex("#CBD5E1") if dark else _hex("#1E293B")))
                cr.move_to(cx + 12.0, cy - 0.5 * th2)
                PangoCairo.show_layout(cr, l2)
                cx += tw2 + 22.0
        cr.new_path()


def compute_real_map_fit(
    dataset: RealMapDataset,
    state: RealMapState,
    width: int,
    height: int,
    coords_only: bool = False,
) -> tuple[float, float, float]:
    pts: list[tuple[float, float]] = []
    if coords_only and len(state.route_coords) >= 2:
        pts = [dataset.project_lat_lon(lat, lon) for lon, lat in state.route_coords]
    elif state.pois:
        pts = [dataset.project_lat_lon(float(p["lat"]), float(p["lon"])) for p in state.pois]
    else:
        pts = dataset.node_xy

    if not pts or width <= 40 or height <= 40:
        return 0.0, 0.0, 0.15

    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    pad_m = 250.0 if coords_only else 350.0
    min_x, max_x = min(xs) - pad_m, max(xs) + pad_m
    min_y, max_y = min(ys) - pad_m, max(ys) + pad_m
    bw = max(max_x - min_x, 200.0)
    bh = max(max_y - min_y, 200.0)
    zoom = min(1.8, max(0.04, min((width - 50.0) / bw, (height - 70.0) / bh)))
    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    return 0.5 * width - cx * zoom, 0.5 * (height - 20.0) - cy * zoom, zoom


def render_real_map_to_png(
    out_path: str,
    width: int,
    height: int,
    dataset: RealMapDataset,
    state: RealMapState,
    fit_route: bool = False,
) -> None:
    surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, width, height)
    cr = cairo.Context(surf)
    pan_x, pan_y, zoom = compute_real_map_fit(dataset, state, width, height, coords_only=fit_route)
    RealMapRenderer(dataset).render(cr, width, height, state, pan_x, pan_y, zoom)
    surf.write_to_png(out_path)


@dataclass
class RealMapCallbacks:
    on_select_start_poi: Callable[[str], None] = field(default=lambda _: None)
    on_select_goal_poi: Callable[[str], None] = field(default=lambda _: None)


class RealMapCanvasWidget(Gtk.DrawingArea):
    """Vùng vẽ bản đồ thực tế tương tác (chọn Điểm đi / Điểm đến, pan, zoom)."""

    def __init__(
        self,
        dataset: RealMapDataset,
        state: RealMapState,
        callbacks: RealMapCallbacks,
    ) -> None:
        super().__init__()
        self.dataset = dataset
        self.state = state
        self.callbacks = callbacks
        self.renderer = RealMapRenderer(dataset)

        self.pan_x: float = 0.0
        self.pan_y: float = 0.0
        self.zoom: float = 0.18
        self._did_auto_fit: bool = False
        self._drag_start_pan: tuple[float, float] = (0.0, 0.0)
        self._dragging: bool = False

        self.set_hexpand(True)
        self.set_vexpand(True)
        self.set_focusable(True)
        self.set_draw_func(self._on_draw)
        self._install_gestures()

    def reset_view(self) -> None:
        w = max(self.get_width(), 900)
        h = max(self.get_height(), 640)
        self.pan_x, self.pan_y, self.zoom = compute_real_map_fit(
            self.dataset, self.state, w, h, coords_only=False
        )
        self._did_auto_fit = True
        self.queue_draw()

    def fit_route(self) -> None:
        w = max(self.get_width(), 900)
        h = max(self.get_height(), 640)
        self.pan_x, self.pan_y, self.zoom = compute_real_map_fit(
            self.dataset, self.state, w, h, coords_only=True
        )
        self._did_auto_fit = True
        self.queue_draw()

    def _hit_poi(self, sx: float, sy: float) -> str | None:
        best_id = None
        best_d = 15.0
        for p in self.state.pois:
            xm, ym = self.dataset.project_lat_lon(float(p["lat"]), float(p["lon"]))
            px = xm * self.zoom + self.pan_x
            py = ym * self.zoom + self.pan_y
            d = math.hypot(sx - px, sy - py)
            if d <= best_d:
                best_d = d
                best_id = p["id"]
        return best_id

    def _install_gestures(self) -> None:
        click_left = Gtk.GestureClick()
        click_left.set_button(1)
        click_left.connect("pressed", self._on_left_click)
        self.add_controller(click_left)

        click_right = Gtk.GestureClick()
        click_right.set_button(3)
        click_right.connect("pressed", self._on_right_click)
        self.add_controller(click_right)

        drag = Gtk.GestureDrag()
        drag.set_button(1)
        drag.connect("drag-begin", self._on_drag_begin)
        drag.connect("drag-update", self._on_drag_update)
        drag.connect("drag-end", self._on_drag_end)
        self.add_controller(drag)

        motion = Gtk.EventControllerMotion()
        motion.connect("motion", self._on_motion)
        self.add_controller(motion)

        scroll = Gtk.EventControllerScroll.new(Gtk.EventControllerScrollFlags.VERTICAL)
        scroll.connect("scroll", self._on_scroll)
        self.add_controller(scroll)

    def _on_draw(self, _area: Gtk.DrawingArea, cr: cairo.Context, width: int, height: int) -> None:
        if not self._did_auto_fit:
            self.pan_x, self.pan_y, self.zoom = compute_real_map_fit(
                self.dataset, self.state, width, height, coords_only=False
            )
            self._did_auto_fit = True
        self.renderer.render(cr, width, height, self.state, self.pan_x, self.pan_y, self.zoom)

    def _on_left_click(self, _g: Gtk.GestureClick, _n: int, sx: float, sy: float) -> None:
        hit = self._hit_poi(sx, sy)
        if hit is not None:
            self.callbacks.on_select_start_poi(hit)

    def _on_right_click(self, _g: Gtk.GestureClick, _n: int, sx: float, sy: float) -> None:
        hit = self._hit_poi(sx, sy)
        if hit is not None:
            self.callbacks.on_select_goal_poi(hit)

    def _on_drag_begin(self, _g: Gtk.GestureDrag, sx: float, sy: float) -> None:
        if self._hit_poi(sx, sy) is None:
            self._dragging = True
            self._drag_start_pan = (self.pan_x, self.pan_y)
        else:
            self._dragging = False

    def _on_drag_update(self, _g: Gtk.GestureDrag, ox: float, oy: float) -> None:
        if self._dragging and (abs(ox) >= 2.0 or abs(oy) >= 2.0):
            self.pan_x = self._drag_start_pan[0] + ox
            self.pan_y = self._drag_start_pan[1] + oy
            self.queue_draw()

    def _on_drag_end(self, _g: Gtk.GestureDrag, _ox: float, _oy: float) -> None:
        self._dragging = False

    def _on_motion(self, _ctrl: Gtk.EventControllerMotion, sx: float, sy: float) -> None:
        hit = self._hit_poi(sx, sy)
        if hit != self.state.hover_id:
            self.state.hover_id = hit
            self.queue_draw()

    def _on_scroll(self, _ctrl: Gtk.EventControllerScroll, _dx: float, dy: float) -> bool:
        factor = 1.15 if dy < 0 else (1.0 / 1.15)
        new_zoom = max(0.03, min(3.5, self.zoom * factor))
        if abs(new_zoom - self.zoom) < 1e-6:
            return True
        sx = self.get_width() * 0.5
        sy = self.get_height() * 0.5
        if self.state.hover_id is not None:
            for p in self.state.pois:
                if p["id"] == self.state.hover_id:
                    xm, ym = self.dataset.project_lat_lon(float(p["lat"]), float(p["lon"]))
                    sx = xm * self.zoom + self.pan_x
                    sy = ym * self.zoom + self.pan_y
                    break
        xm = (sx - self.pan_x) / self.zoom
        ym = (sy - self.pan_y) / self.zoom
        self.zoom = new_zoom
        self.pan_x = sx - xm * self.zoom
        self.pan_y = sy - ym * self.zoom
        self.queue_draw()
        return True
