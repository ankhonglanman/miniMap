"""Bộ vẽ đồ thị vector Cairo + PangoCairo phẳng (Trắng / Đen / Xám / Xanh dương đậm) cho GTK4."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable

import cairo
import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Pango", "1.0")
gi.require_version("PangoCairo", "1.0")
from gi.repository import Gtk, Pango, PangoCairo  # noqa: E402

from rust_bridge import EdgeItem, RustDemoGraph, VertexItem  # noqa: E402


VERTEX_RADIUS = 23.0

MODE_SELECT = "select"
MODE_ADD_VERTEX = "add_vertex"
MODE_ADD_EDGE = "add_edge"
MODE_SET_ST = "set_st"
MODE_DELETE = "delete"


@dataclass
class RenderState:
    source_id: int | None = None
    target_id: int | None = None
    selected_vertex_id: int | None = None
    selected_edge_id: int | None = None
    hover_vertex_id: int | None = None
    hover_edge_id: int | None = None
    edge_draft_start_id: int | None = None
    cursor_world: tuple[float, float] | None = None
    category: int = 0  # 0 = Đường đi ngắn nhất, 1 = Luồng cực đại
    dark_mode: bool = False
    unit_suffix: str = ""
    step: dict[str, Any] | None = None
    result_summary: dict[str, Any] | None = None


def _hex(h: str) -> tuple[float, float, float]:
    h = h.lstrip("#")
    return tuple(int(h[i : i + 2], 16) / 255.0 for i in (0, 2, 4))


def _rounded_rect(cr: cairo.Context, x: float, y: float, w: float, h: float, r: float) -> None:
    r = min(r, w * 0.5, h * 0.5)
    cr.new_sub_path()
    cr.arc(x + w - r, y + r, r, -math.pi * 0.5, 0.0)
    cr.arc(x + w - r, y + h - r, r, 0.0, math.pi * 0.5)
    cr.arc(x + r, y + h - r, r, math.pi * 0.5, math.pi)
    cr.arc(x + r, y + r, r, math.pi, math.pi * 1.5)
    cr.close_path()


def _quad_point(
    p0: tuple[float, float], pc: tuple[float, float], p1: tuple[float, float], t: float
) -> tuple[float, float]:
    omt = 1.0 - t
    return (
        omt * omt * p0[0] + 2.0 * omt * t * pc[0] + t * t * p1[0],
        omt * omt * p0[1] + 2.0 * omt * t * pc[1] + t * t * p1[1],
    )


def _cubic_from_quad(
    p0: tuple[float, float], pc: tuple[float, float], p1: tuple[float, float]
) -> tuple[float, float, float, float, float, float]:
    c1x = p0[0] + (2.0 / 3.0) * (pc[0] - p0[0])
    c1y = p0[1] + (2.0 / 3.0) * (pc[1] - p0[1])
    c2x = p1[0] + (2.0 / 3.0) * (pc[0] - p1[0])
    c2y = p1[1] + (2.0 / 3.0) * (pc[1] - p1[1])
    return c1x, c1y, c2x, c2y, p1[0], p1[1]


def _dist_point_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _compute_edge_curves(graph: RustDemoGraph) -> dict[int, float]:
    by_pair: dict[tuple[int, int], list[EdgeItem]] = {}
    for e in sorted(graph.edges.values(), key=lambda x: x.id):
        key = (min(e.u, e.v), max(e.u, e.v))
        by_pair.setdefault(key, []).append(e)

    offsets: dict[int, float] = {}
    for (a, _b), group in by_pair.items():
        if len(group) == 1:
            offsets[group[0].id] = 0.0
            continue
        k = len(group)
        for idx, e in enumerate(group):
            slot = idx - 0.5 * (k - 1)
            mag = slot * 76.0
            offsets[e.id] = mag if e.u == a else -mag
    return offsets


def _edge_geometry(
    u: VertexItem,
    v: VertexItem,
    curve_offset: float,
) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float], float]:
    if u.id == v.id:
        ctrl = (u.x, u.y - VERTEX_RADIUS - 52.0)
        p0 = (u.x - 13.0, u.y - VERTEX_RADIUS + 4.0)
        p1 = (u.x + 13.0, u.y - VERTEX_RADIUS + 4.0)
        lbl = (u.x, u.y - VERTEX_RADIUS - 42.0)
        ang = math.atan2(p1[1] - ctrl[1], p1[0] - ctrl[0])
        return p0, ctrl, p1, lbl, ang

    dx = v.x - u.x
    dy = v.y - u.y
    dist = max(math.hypot(dx, dy), 1e-6)
    ux, uy = dx / dist, dy / dist
    nx, ny = -uy, ux

    mx = 0.5 * (u.x + v.x) + nx * curve_offset
    my = 0.5 * (u.y + v.y) + ny * curve_offset
    ctrl = (mx, my)

    s_dx, s_dy = ctrl[0] - u.x, ctrl[1] - u.y
    s_len = max(math.hypot(s_dx, s_dy), 1e-6)
    p0 = (u.x + (s_dx / s_len) * (VERTEX_RADIUS + 1.5), u.y + (s_dy / s_len) * (VERTEX_RADIUS + 1.5))

    e_dx, e_dy = v.x - ctrl[0], v.y - ctrl[1]
    e_len = max(math.hypot(e_dx, e_dy), 1e-6)
    p1 = (v.x - (e_dx / e_len) * (VERTEX_RADIUS + 3.0), v.y - (e_dy / e_len) * (VERTEX_RADIUS + 3.0))

    lbl = _quad_point((u.x, u.y), ctrl, (v.x, v.y), 0.5)
    ang = math.atan2(e_dy, e_dx)
    return p0, ctrl, p1, lbl, ang


class GraphCanvasRenderer:
    """Bộ vẽ Cairo phẳng (Trắng / Đen / Xám / Xanh dương đậm), không dùng gradient."""

    def draw_text_pill(
        self,
        cr: cairo.Context,
        text: str,
        cx: float,
        cy: float,
        bg_rgb: tuple[float, float, float],
        fg_rgb: tuple[float, float, float],
        border_rgb: tuple[float, float, float] | None = None,
        font_desc_str: str = "Sans Bold 9",
        pad_x: float = 6.0,
        pad_y: float = 2.5,
        border_w: float = 1.2,
    ) -> None:
        layout = PangoCairo.create_layout(cr)
        layout.set_font_description(Pango.FontDescription(font_desc_str))
        layout.set_text(text, -1)
        tw, th = layout.get_pixel_size()
        w = tw + 2 * pad_x
        h = th + 2 * pad_y
        x = cx - 0.5 * w
        y = cy - 0.5 * h

        cr.new_path()
        _rounded_rect(cr, x, y, w, h, h * 0.42)
        cr.set_source_rgb(*bg_rgb)
        cr.fill_preserve()
        if border_rgb is not None:
            cr.set_source_rgb(*border_rgb)
            cr.set_line_width(border_w)
            cr.stroke()
        else:
            cr.new_path()

        cr.set_source_rgb(*fg_rgb)
        cr.move_to(x + pad_x, y + pad_y)
        PangoCairo.show_layout(cr, layout)
        cr.new_path()

    def draw_arrow_head(
        self,
        cr: cairo.Context,
        tip_x: float,
        tip_y: float,
        angle: float,
        color: tuple[float, float, float],
        size: float = 10.5,
    ) -> None:
        cr.save()
        cr.new_path()
        cr.translate(tip_x, tip_y)
        cr.rotate(angle)
        cr.move_to(0.0, 0.0)
        cr.line_to(-size, -size * 0.44)
        cr.line_to(-size * 0.72, 0.0)
        cr.line_to(-size, size * 0.44)
        cr.close_path()
        cr.set_source_rgb(*color)
        cr.fill()
        cr.restore()

    def render(
        self,
        cr: cairo.Context,
        width: int,
        height: int,
        graph: RustDemoGraph,
        state: RenderState,
        pan_x: float,
        pan_y: float,
        zoom: float,
    ) -> None:
        dark = state.dark_mode
        bg = _hex("#0B111A") if dark else _hex("#FFFFFF")
        grid_dot = _hex("#1E293B") if dark else _hex("#E2E8F0")
        navy = _hex("#5B89B8") if dark else _hex("#1E3A5F")
        ink = _hex("#F1F5F9") if dark else _hex("#0F172A")
        slate = _hex("#64748B") if dark else _hex("#94A3B8")

        cr.set_source_rgb(*bg)
        cr.rectangle(0, 0, width, height)
        cr.fill()

        # Lưới chấm nền tinh tế
        step_px = max(24.0, 32.0 * zoom)
        ox = pan_x % step_px
        oy = pan_y % step_px
        cr.set_source_rgb(*grid_dot)
        gx = ox
        while gx < width:
            gy = oy
            while gy < height:
                cr.new_path()
                cr.arc(gx, gy, 1.1, 0, math.tau)
                cr.fill()
                gy += step_px
            gx += step_px

        cr.save()
        cr.translate(pan_x, pan_y)
        cr.scale(zoom, zoom)

        step = state.step or {}
        step_kind = step.get("kind", "")
        active_v = step.get("active_vertex")
        active_e = step.get("active_edge")
        settled_fwd = set(step.get("settled", []))
        settled_bwd = set(step.get("settled_backward", []))
        frontier = set(step.get("frontier", []))
        distances: dict[int, int] = {int(k): int(v) for k, v in step.get("distances", {}).items()}
        levels: dict[int, int] = {int(k): int(v) for k, v in step.get("levels", {}).items()}
        path_vs = set(step.get("path_vertices", []))
        path_es = set(step.get("path_edges", []))
        edge_flows: dict[int, int] = {int(k): int(v) for k, v in step.get("edge_flows", {}).items()}
        min_cut_s = set(step.get("min_cut_s_side", []))
        min_cut_es = set(step.get("min_cut_edges", []))

        curve_offsets = _compute_edge_curves(graph)

        # Đường nối tạm khi kéo tạo cạnh mới
        if state.edge_draft_start_id is not None and state.cursor_world is not None:
            sv = graph.vertices.get(state.edge_draft_start_id)
            if sv is not None:
                cx, cy = state.cursor_world
                cr.save()
                cr.new_path()
                cr.set_dash([6.0, 4.0])
                cr.set_source_rgb(*navy)
                cr.set_line_width(2.4)
                cr.move_to(sv.x, sv.y)
                cr.line_to(cx, cy)
                cr.stroke()
                cr.restore()
                ang = math.atan2(cy - sv.y, cx - sv.x)
                self.draw_arrow_head(cr, cx, cy, ang, navy, 10.5)

        # Vẽ các cạnh
        for e in sorted(graph.edges.values(), key=lambda item: item.id):
            u = graph.vertices.get(e.u)
            v = graph.vertices.get(e.v)
            if u is None or v is None:
                continue

            offset = curve_offsets.get(e.id, 0.0)
            p0, ctrl, p1, lbl, end_ang = _edge_geometry(u, v, offset)

            is_sel = e.id == state.selected_edge_id
            is_hov = e.id == state.hover_edge_id
            is_path = e.id in path_es
            is_cut = e.id in min_cut_es
            is_active_e = e.id == active_e
            flow_val = edge_flows.get(e.id, 0)

            stroke_w = 2.2
            dashed = False
            if is_cut:
                col = ink
                stroke_w = 4.2
                dashed = True
            elif is_path and step_kind == "negative_cycle":
                col = ink
                stroke_w = 4.4
                dashed = True
            elif is_path and state.category == 1:
                col = navy
                stroke_w = 4.2
            elif is_path:
                col = navy
                stroke_w = 4.4
            elif is_active_e:
                col = _hex("#CBD5E1") if dark else _hex("#334155")
                stroke_w = 3.8
            elif state.category == 1 and step:
                if abs(flow_val) >= e.capacity and e.capacity > 0:
                    col = ink
                    stroke_w = 3.4
                elif abs(flow_val) > 0:
                    col = navy
                    stroke_w = 3.0
                else:
                    col = slate
            else:
                col = slate

            # Vòng highlight phẳng khi chọn/rê chuột
            if is_sel or is_hov:
                cr.save()
                cr.new_path()
                cr.set_source_rgb(*(_hex("#334155") if dark else _hex("#CBD5E1")))
                cr.set_line_width(stroke_w + 5.0)
                cr.move_to(*p0)
                cr.curve_to(*_cubic_from_quad(p0, ctrl, p1))
                cr.stroke()
                cr.restore()

            cr.save()
            cr.new_path()
            if dashed:
                cr.set_dash([8.0, 4.5])
            cr.set_source_rgb(*col)
            cr.set_line_width(stroke_w)
            cr.set_line_cap(cairo.LINE_CAP_ROUND)
            cr.move_to(*p0)
            cr.curve_to(*_cubic_from_quad(p0, ctrl, p1))
            cr.stroke()
            cr.restore()

            if e.directed:
                self.draw_arrow_head(
                    cr, p1[0], p1[1], end_ang, col, size=10.0 + (1.2 if stroke_w > 3.0 else 0.0)
                )
            elif state.category == 1 and flow_val != 0 and u.id != v.id:
                mid_ang = math.atan2(v.y - u.y, v.x - u.x)
                if flow_val < 0:
                    mid_ang += math.pi
                chev = _quad_point((u.x, u.y), ctrl, (v.x, v.y), 0.72 if flow_val > 0 else 0.28)
                self.draw_arrow_head(cr, chev[0], chev[1], mid_ang, col, size=10.0)

            # Nhãn trọng số hoặc luồng trên cạnh
            pill_bw = 1.2
            if state.category == 1:
                badge_txt = f"{abs(flow_val)}/{e.capacity}" if step else f"c={e.capacity}"
                if is_cut:
                    p_bg = _hex("#E2E8F0") if dark else _hex("#0F172A")
                    p_fg = _hex("#0F172A") if dark else _hex("#FFFFFF")
                    p_bd = ink
                    pill_bw = 1.6
                elif step and abs(flow_val) >= e.capacity and e.capacity > 0:
                    p_bg = _hex("#CBD5E1") if dark else _hex("#1E293B")
                    p_fg = _hex("#0F172A") if dark else _hex("#FFFFFF")
                    p_bd = ink
                elif step and abs(flow_val) > 0:
                    p_bg = _hex("#1E3A5F") if dark else _hex("#DCE6F2")
                    p_fg = _hex("#FFFFFF") if dark else _hex("#0F172A")
                    p_bd = navy
                else:
                    p_bg = _hex("#162030") if dark else _hex("#FFFFFF")
                    p_fg = _hex("#CBD5E1") if dark else _hex("#475569")
                    p_bd = _hex("#334155") if dark else _hex("#CBD5E1")
            else:
                badge_txt = f"{e.weight} {state.unit_suffix}".strip() if state.unit_suffix else str(e.weight)
                if e.weight < 0:
                    p_bg = _hex("#334155") if dark else _hex("#E2E8F0")
                    p_fg = _hex("#FFFFFF") if dark else _hex("#0F172A")
                    p_bd = ink
                    pill_bw = 1.8
                elif is_path:
                    p_bg = _hex("#1E3A5F")
                    p_fg = _hex("#FFFFFF")
                    p_bd = navy
                else:
                    p_bg = _hex("#162030") if dark else _hex("#FFFFFF")
                    p_fg = _hex("#E2E8F0") if dark else _hex("#1E293B")
                    p_bd = _hex("#334155") if dark else _hex("#CBD5E1")

            self.draw_text_pill(
                cr,
                badge_txt,
                lbl[0],
                lbl[1],
                p_bg,
                p_fg,
                border_rgb=p_bd,
                font_desc_str="Sans Bold 8.5",
                border_w=pill_bw,
            )

        # Vẽ các đỉnh
        for vt in sorted(graph.vertices.values(), key=lambda item: item.id):
            is_sel = vt.id == state.selected_vertex_id
            is_hov = vt.id == state.hover_vertex_id
            is_draft = vt.id == state.edge_draft_start_id
            is_s = vt.id == state.source_id
            is_t = vt.id == state.target_id

            # Vòng phân hoạch Lát cắt cực tiểu S / T (phẳng, nét đứt)
            if min_cut_s and step_kind == "min_cut":
                in_s = vt.id in min_cut_s
                halo_col = navy if in_s else slate
                cr.save()
                cr.new_path()
                cr.set_dash([5.5, 3.0] if in_s else [2.2, 3.2])
                cr.set_source_rgb(*halo_col)
                cr.set_line_width(2.4)
                cr.arc(vt.x, vt.y, VERTEX_RADIUS + 7.5, 0, math.tau)
                cr.stroke()
                cr.restore()

            # Vòng chọn phẳng
            if is_sel or is_hov or is_draft:
                cr.save()
                cr.new_path()
                cr.set_source_rgb(*(_hex("#475569") if dark else _hex("#CBD5E1")))
                cr.set_line_width(2.6)
                cr.arc(vt.x, vt.y, VERTEX_RADIUS + 4.5, 0, math.tau)
                cr.stroke()
                cr.restore()

            # Màu nền & viền đỉnh (thuần Trắng/Đen/Xám/Xanh dương đậm)
            if vt.id == active_v:
                fill_c = _hex("#334155") if dark else _hex("#CBD5E1")
                bd_c = ink
                txt_c = _hex("#FFFFFF") if dark else _hex("#0F172A")
            elif vt.id in path_vs:
                if step_kind == "negative_cycle":
                    fill_c = _hex("#1E293B") if dark else _hex("#E2E8F0")
                    bd_c = ink
                    txt_c = _hex("#FFFFFF") if dark else _hex("#0F172A")
                elif state.category == 1:
                    fill_c = _hex("#1E3A5F")
                    bd_c = navy
                    txt_c = _hex("#FFFFFF")
                else:
                    fill_c = _hex("#1E3A5F")
                    bd_c = navy
                    txt_c = _hex("#FFFFFF")
            elif vt.id in settled_bwd:
                fill_c = _hex("#273B53") if dark else _hex("#D8E2EE")
                bd_c = navy
                txt_c = _hex("#E2E8F0") if dark else _hex("#0F172A")
            elif vt.id in settled_fwd:
                fill_c = _hex("#1E293B") if dark else _hex("#E2E8F0")
                bd_c = _hex("#64748B") if dark else _hex("#475569")
                txt_c = _hex("#E2E8F0") if dark else _hex("#0F172A")
            elif vt.id in frontier:
                fill_c = _hex("#162030") if dark else _hex("#F1F5F9")
                bd_c = _hex("#94A3B8") if dark else _hex("#64748B")
                txt_c = _hex("#E2E8F0") if dark else _hex("#334155")
            else:
                fill_c = _hex("#162030") if dark else _hex("#FFFFFF")
                bd_c = _hex("#475569") if dark else _hex("#334155")
                txt_c = _hex("#F1F5F9") if dark else _hex("#0F172A")

            if is_s:
                bd_c = ink
            elif is_t:
                bd_c = navy

            cr.new_path()
            cr.arc(vt.x, vt.y, VERTEX_RADIUS, 0, math.tau)
            cr.set_source_rgb(*fill_c)
            cr.fill_preserve()
            cr.set_source_rgb(*bd_c)
            cr.set_line_width(3.0 if (is_s or is_t or is_sel) else 2.0)
            cr.stroke()

            # Nhãn bên trong đỉnh
            layout = PangoCairo.create_layout(cr)
            fsize = 9.5 if len(vt.label) <= 4 else (8.0 if len(vt.label) <= 7 else 7.0)
            layout.set_font_description(Pango.FontDescription(f"Sans Bold {fsize}"))
            layout.set_text(vt.label, -1)
            tw, th = layout.get_pixel_size()
            cr.set_source_rgb(*txt_c)
            cr.move_to(vt.x - 0.5 * tw, vt.y - 0.5 * th)
            PangoCairo.show_layout(cr, layout)
            cr.new_path()

            # Nhãn S (Nguồn) / T (Đích) ở góc trên trái
            if is_s:
                self.draw_text_pill(
                    cr,
                    "S",
                    vt.x - VERTEX_RADIUS * 0.72,
                    vt.y - VERTEX_RADIUS * 0.78,
                    _hex("#0F172A"),
                    (1.0, 1.0, 1.0),
                    border_rgb=_hex("#64748B") if dark else None,
                    font_desc_str="Sans Bold 7.5",
                    pad_x=4.5,
                    pad_y=1.0,
                )
            elif is_t:
                self.draw_text_pill(
                    cr,
                    "T",
                    vt.x - VERTEX_RADIUS * 0.72,
                    vt.y - VERTEX_RADIUS * 0.78,
                    _hex("#1E3A5F"),
                    (1.0, 1.0, 1.0),
                    border_rgb=_hex("#5B89B8") if dark else None,
                    font_desc_str="Sans Bold 7.5",
                    pad_x=4.5,
                    pad_y=1.0,
                )

            # Giá trị d= hoặc tầng L= dưới đỉnh
            bottom_txt = None
            if vt.id in distances:
                bottom_txt = f"d={distances[vt.id]}"
            elif vt.id in levels:
                bottom_txt = f"Tầng {levels[vt.id]}"
            if bottom_txt is not None:
                self.draw_text_pill(
                    cr,
                    bottom_txt,
                    vt.x,
                    vt.y + VERTEX_RADIUS + 11.0,
                    _hex("#E2E8F0") if dark else _hex("#0F172A"),
                    _hex("#0F172A") if dark else _hex("#FFFFFF"),
                    font_desc_str="Sans Bold 7.5",
                    pad_x=5.0,
                    pad_y=1.0,
                )

        cr.restore()
        self._draw_legend(cr, width, height, state)

    def _draw_legend(self, cr: cairo.Context, width: int, height: int, state: RenderState) -> None:
        dark = state.dark_mode
        navy = _hex("#5B89B8") if dark else _hex("#1E3A5F")
        ink = _hex("#F1F5F9") if dark else _hex("#0F172A")
        slate = _hex("#64748B") if dark else _hex("#94A3B8")

        if state.category == 0:
            items = [
                (ink, "Nguồn (S)"),
                (navy, "Đích (T)"),
                (_hex("#94A3B8") if dark else _hex("#64748B"), "Đang chờ"),
                (_hex("#475569") if dark else _hex("#94A3B8"), "Duyệt xuôi"),
                (_hex("#273B53") if dark else _hex("#475569"), "Duyệt ngược"),
                (navy, "Đường tối ưu"),
            ]
        else:
            items = [
                (ink, "Nguồn (S)"),
                (navy, "Đích (T)"),
                (navy, "Có luồng"),
                (ink, "Bão hòa / Cắt"),
                (slate, "Phân hoạch S | T"),
            ]

        measured: list[tuple[tuple[float, float, float], Pango.Layout, int, int]] = []
        total_w = 18.0
        for col, label in items:
            layout = PangoCairo.create_layout(cr)
            layout.set_font_description(Pango.FontDescription("Sans 8"))
            layout.set_text(label, -1)
            tw, th = layout.get_pixel_size()
            measured.append((col, layout, tw, th))
            total_w += tw + 22.0

        box_y = height - 34.0
        box_w = min(total_w, width - 24.0)
        cr.new_path()
        _rounded_rect(cr, 12.0, box_y, box_w, 26.0, 6.0)
        cr.set_source_rgb(*(_hex("#162030") if dark else _hex("#F8FAFC")))
        cr.fill_preserve()
        cr.set_source_rgb(*(_hex("#334155") if dark else _hex("#CBD5E1")))
        cr.set_line_width(1.0)
        cr.stroke()

        cx = 22.0
        cy = box_y + 13.0
        for col, layout, tw, th in measured:
            if cx + tw + 16.0 > width - 16.0:
                break
            cr.new_path()
            cr.arc(cx + 5.0, cy, 4.3, 0, math.tau)
            cr.set_source_rgb(*col)
            cr.fill()
            cr.set_source_rgb(*(_hex("#E2E8F0") if dark else _hex("#1E293B")))
            cr.move_to(cx + 13.0, cy - 0.5 * th)
            PangoCairo.show_layout(cr, layout)
            cx += tw + 22.0
        cr.new_path()


def render_graph_to_png(
    out_path: str,
    width: int,
    height: int,
    graph: RustDemoGraph,
    state: RenderState,
) -> None:
    """Xuất đồ thị ra ảnh PNG phục vụ kiểm thử hiển thị."""
    surf = cairo.ImageSurface(cairo.FORMAT_ARGB32, width, height)
    cr = cairo.Context(surf)
    pan_x, pan_y, zoom = compute_fit_transform(graph, width, height)
    GraphCanvasRenderer().render(cr, width, height, graph, state, pan_x, pan_y, zoom)
    surf.write_to_png(out_path)


def compute_fit_transform(graph: RustDemoGraph, width: int, height: int) -> tuple[float, float, float]:
    if not graph.vertices or width <= 20 or height <= 20:
        return 0.0, 0.0, 1.0
    xs = [v.x for v in graph.vertices.values()]
    ys = [v.y for v in graph.vertices.values()]
    min_x, max_x = min(xs) - 70.0, max(xs) + 70.0
    min_y, max_y = min(ys) - 65.0, max(ys) + 85.0
    bw = max(max_x - min_x, 120.0)
    bh = max(max_y - min_y, 120.0)
    zoom = min(1.35, max(0.45, min((width - 36.0) / bw, (height - 46.0) / bh)))
    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    return 0.5 * width - cx * zoom, 0.5 * (height - 16.0) - cy * zoom, zoom


@dataclass
class GraphCanvasCallbacks:
    on_select_vertex: Callable[[int | None], None] = field(default=lambda _: None)
    on_select_edge: Callable[[int | None], None] = field(default=lambda _: None)
    on_add_vertex: Callable[[float, float], None] = field(default=lambda _x, _y: None)
    on_move_vertex: Callable[[int, float, float], None] = field(default=lambda _id, _x, _y: None)
    on_add_edge: Callable[[int, int], None] = field(default=lambda _u, _v: None)
    on_set_source: Callable[[int], None] = field(default=lambda _: None)
    on_set_target: Callable[[int], None] = field(default=lambda _: None)
    on_delete_vertex: Callable[[int], None] = field(default=lambda _: None)
    on_delete_edge: Callable[[int], None] = field(default=lambda _: None)


class GraphCanvasWidget(Gtk.DrawingArea):
    """Vùng vẽ đồ thị tương tác GTK4 hỗ trợ thêm/kéo đỉnh, nối cạnh, pan và zoom."""

    def __init__(
        self,
        graph: RustDemoGraph,
        state: RenderState,
        callbacks: GraphCanvasCallbacks,
    ) -> None:
        super().__init__()
        self.graph = graph
        self.state = state
        self.callbacks = callbacks
        self.mode: str = MODE_SELECT
        self.renderer = GraphCanvasRenderer()

        self.pan_x: float = 0.0
        self.pan_y: float = 0.0
        self.zoom: float = 1.0
        self._did_auto_fit: bool = False

        self._drag_kind: str | None = None
        self._drag_vertex_id: int | None = None
        self._drag_start_world: tuple[float, float] = (0.0, 0.0)
        self._drag_start_pan: tuple[float, float] = (0.0, 0.0)

        self.set_hexpand(True)
        self.set_vexpand(True)
        self.set_focusable(True)
        self.set_draw_func(self._on_draw)

        self._install_gestures()

    def reset_view(self) -> None:
        w = max(self.get_width(), 860)
        h = max(self.get_height(), 600)
        self.pan_x, self.pan_y, self.zoom = compute_fit_transform(self.graph, w, h)
        self._did_auto_fit = True
        self.queue_draw()

    def screen_to_world(self, sx: float, sy: float) -> tuple[float, float]:
        return (sx - self.pan_x) / self.zoom, (sy - self.pan_y) / self.zoom

    def hit_vertex(self, wx: float, wy: float) -> int | None:
        best_id = None
        best_d = VERTEX_RADIUS + 7.0
        for v in self.graph.vertices.values():
            d = math.hypot(wx - v.x, wy - v.y)
            if d <= best_d:
                best_d = d
                best_id = v.id
        return best_id

    def hit_edge(self, wx: float, wy: float) -> int | None:
        offsets = _compute_edge_curves(self.graph)
        best_id = None
        best_d = 12.0
        for e in self.graph.edges.values():
            u = self.graph.vertices.get(e.u)
            v = self.graph.vertices.get(e.v)
            if u is None or v is None:
                continue
            p0, ctrl, p1, _lbl, _ang = _edge_geometry(u, v, offsets.get(e.id, 0.0))
            pts = [_quad_point(p0, ctrl, p1, i / 12.0) for i in range(13)]
            for i in range(12):
                d = _dist_point_to_segment(wx, wy, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
                if d <= best_d:
                    best_d = d
                    best_id = e.id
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
        if not self._did_auto_fit and self.graph.vertices:
            self.pan_x, self.pan_y, self.zoom = compute_fit_transform(self.graph, width, height)
            self._did_auto_fit = True
        self.renderer.render(cr, width, height, self.graph, self.state, self.pan_x, self.pan_y, self.zoom)

    def _on_left_click(self, _g: Gtk.GestureClick, _n: int, sx: float, sy: float) -> None:
        wx, wy = self.screen_to_world(sx, sy)
        vhit = self.hit_vertex(wx, wy)
        ehit = None if vhit is not None else self.hit_edge(wx, wy)

        if self.mode == MODE_SELECT:
            if vhit is not None:
                self.callbacks.on_select_vertex(vhit)
            elif ehit is not None:
                self.callbacks.on_select_edge(ehit)
            else:
                self.callbacks.on_select_vertex(None)
        elif self.mode == MODE_ADD_VERTEX:
            if vhit is not None:
                self.callbacks.on_select_vertex(vhit)
            else:
                self.callbacks.on_add_vertex(wx, wy)
        elif self.mode == MODE_ADD_EDGE:
            if vhit is not None:
                if self.state.edge_draft_start_id is None:
                    self.state.edge_draft_start_id = vhit
                    self.state.cursor_world = (wx, wy)
                    self.callbacks.on_select_vertex(vhit)
                else:
                    start_id = self.state.edge_draft_start_id
                    self.state.edge_draft_start_id = None
                    if start_id != vhit:
                        self.callbacks.on_add_edge(start_id, vhit)
            else:
                self.state.edge_draft_start_id = None
            self.queue_draw()
        elif self.mode == MODE_SET_ST:
            if vhit is not None:
                self.callbacks.on_set_source(vhit)
        elif self.mode == MODE_DELETE:
            if vhit is not None:
                self.callbacks.on_delete_vertex(vhit)
            elif ehit is not None:
                self.callbacks.on_delete_edge(ehit)

    def _on_right_click(self, _g: Gtk.GestureClick, _n: int, sx: float, sy: float) -> None:
        wx, wy = self.screen_to_world(sx, sy)
        if self.state.edge_draft_start_id is not None:
            self.state.edge_draft_start_id = None
            self.queue_draw()
            return
        vhit = self.hit_vertex(wx, wy)
        if vhit is not None:
            self.callbacks.on_set_target(vhit)

    def _on_drag_begin(self, _g: Gtk.GestureDrag, sx: float, sy: float) -> None:
        wx, wy = self.screen_to_world(sx, sy)
        vhit = self.hit_vertex(wx, wy)
        if self.mode == MODE_SELECT and vhit is not None:
            self._drag_kind = "vertex"
            self._drag_vertex_id = vhit
            v = self.graph.vertices[vhit]
            self._drag_start_world = (v.x, v.y)
        elif self.mode == MODE_SELECT and vhit is None and self.hit_edge(wx, wy) is None:
            self._drag_kind = "pan"
            self._drag_start_pan = (self.pan_x, self.pan_y)
        else:
            self._drag_kind = None

    def _on_drag_update(self, _g: Gtk.GestureDrag, ox: float, oy: float) -> None:
        if abs(ox) < 2.0 and abs(oy) < 2.0:
            return
        if self._drag_kind == "vertex" and self._drag_vertex_id is not None:
            nx = self._drag_start_world[0] + ox / self.zoom
            ny = self._drag_start_world[1] + oy / self.zoom
            self.callbacks.on_move_vertex(self._drag_vertex_id, nx, ny)
            self.queue_draw()
        elif self._drag_kind == "pan":
            self.pan_x = self._drag_start_pan[0] + ox
            self.pan_y = self._drag_start_pan[1] + oy
            self.queue_draw()

    def _on_drag_end(self, _g: Gtk.GestureDrag, _ox: float, _oy: float) -> None:
        self._drag_kind = None
        self._drag_vertex_id = None

    def _on_motion(self, _ctrl: Gtk.EventControllerMotion, sx: float, sy: float) -> None:
        wx, wy = self.screen_to_world(sx, sy)
        self.state.cursor_world = (wx, wy)
        vh = self.hit_vertex(wx, wy)
        eh = None if vh is not None else self.hit_edge(wx, wy)
        changed = (
            vh != self.state.hover_vertex_id
            or eh != self.state.hover_edge_id
            or self.state.edge_draft_start_id is not None
        )
        self.state.hover_vertex_id = vh
        self.state.hover_edge_id = eh
        if changed:
            self.queue_draw()

    def _on_scroll(self, _ctrl: Gtk.EventControllerScroll, _dx: float, dy: float) -> bool:
        factor = 1.12 if dy < 0 else (1.0 / 1.12)
        new_zoom = max(0.35, min(2.8, self.zoom * factor))
        if abs(new_zoom - self.zoom) < 1e-4:
            return True
        sx = self.get_width() * 0.5
        sy = self.get_height() * 0.5
        if self.state.cursor_world is not None:
            wx, wy = self.state.cursor_world
            sx = wx * self.zoom + self.pan_x
            sy = wy * self.zoom + self.pan_y
        wx = (sx - self.pan_x) / self.zoom
        wy = (sy - self.pan_y) / self.zoom
        self.zoom = new_zoom
        self.pan_x = sx - wx * self.zoom
        self.pan_y = sy - wy * self.zoom
        self.queue_draw()
        return True
