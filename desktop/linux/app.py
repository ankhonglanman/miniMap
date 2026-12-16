"""Ứng dụng GTK4 + Libadwaita + Cairo: Định tuyến Bản đồ Thực tế & Tự dựng Đồ thị Thuật toán."""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any

import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Adw", "1")
from gi.repository import Adw, Gdk, GLib, Gtk  # noqa: E402

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from canvas import (  # noqa: E402
    MODE_ADD_EDGE,
    MODE_ADD_VERTEX,
    MODE_DELETE,
    MODE_SELECT,
    MODE_SET_ST,
    GraphCanvasCallbacks,
    GraphCanvasWidget,
    RenderState,
)
from map_canvas import (  # noqa: E402
    RealMapCallbacks,
    RealMapCanvasWidget,
    RealMapDataset,
    RealMapState,
)
from presets import PRESET_NAMES, load_preset  # noqa: E402
from rust_bridge import (  # noqa: E402
    MAX_FLOW_ALGOS,
    SHORTEST_PATH_ALGOS,
    RealMapEngine,
    RustDemoGraph,
)


# Bảng màu phẳng hoàn toàn (Trắng / Đen / Xám / Xanh dương đậm), tuyệt đối không dùng gradient.
APP_CSS = """
window, headerbar, scrolledwindow, box {
  background-image: none;
}
headerbar {
  background-color: #F4F6F8;
  background-image: none;
  border-bottom: 1px solid #CBD5E1;
  box-shadow: none;
}
.sidebar-bg {
  background-color: #F4F6F8;
}
.panel-card {
  background-color: #FFFFFF;
  background-image: none;
  border: 1px solid #CBD5E1;
  border-radius: 8px;
  padding: 10px 12px;
  box-shadow: none;
}
button, togglebutton {
  background-image: none;
  box-shadow: none;
  border-radius: 6px;
}
button.navy-btn {
  background-color: #1E3A5F;
  background-image: none;
  color: #FFFFFF;
  border: 1px solid #152945;
  font-weight: 700;
}
button.navy-btn:hover {
  background-color: #152945;
}
button.dark-outline-btn {
  background-color: #F1F5F9;
  background-image: none;
  color: #0F172A;
  border: 1px solid #64748B;
  font-weight: 700;
}
button.dark-outline-btn:hover {
  background-color: #E2E8F0;
}
togglebutton:checked {
  background-color: #1E3A5F;
  background-image: none;
  color: #FFFFFF;
  border-color: #152945;
}
switch {
  background-image: none;
  background-color: #CBD5E1;
  border-radius: 999px;
}
switch:checked {
  background-image: none;
  background-color: #1E3A5F;
}
switch slider {
  background-image: none;
  background-color: #FFFFFF;
  box-shadow: none;
}
.verified-banner {
  background-color: #EDF2F7;
  background-image: none;
  color: #1E3A5F;
  border: 1px solid #1E3A5F;
  border-radius: 6px;
  padding: 6px 10px;
  font-weight: 700;
}
.error-banner {
  background-color: #E2E8F0;
  background-image: none;
  color: #0F172A;
  border: 1px solid #0F172A;
  border-radius: 6px;
  padding: 6px 10px;
  font-weight: 700;
}
.step-banner {
  background-color: #F4F6F8;
  background-image: none;
  border-top: 1px solid #CBD5E1;
  padding: 8px 12px;
}
.mode-toolbar {
  background-color: #F4F6F8;
  background-image: none;
  border-bottom: 1px solid #CBD5E1;
  padding: 6px 10px;
}
.mono-val {
  font-family: monospace;
  font-weight: 700;
}
"""

DARK_OVERRIDE_CSS = """
headerbar, .sidebar-bg, .step-banner, .mode-toolbar {
  background-color: #0F172A;
  border-color: #334155;
  color: #F1F5F9;
}
.panel-card {
  background-color: #162030;
  border-color: #334155;
  color: #F1F5F9;
}
button.dark-outline-btn {
  background-color: #1E293B;
  color: #F1F5F9;
  border-color: #64748B;
}
.verified-banner {
  background-color: #1E293B;
  color: #E2E8F0;
  border-color: #5B89B8;
}
.error-banner {
  background-color: #1E293B;
  color: #FFFFFF;
  border-color: #CBD5E1;
}
"""


class GraphAlgoWindow(Adw.ApplicationWindow):
    def __init__(self, app: Adw.Application, app_ref: GraphAlgoStudioApp) -> None:
        super().__init__(
            application=app,
            title="Hệ thống Định tuyến & Mô phỏng Thuật toán Đồ thị",
        )
        self.app_ref = app_ref
        self.set_default_size(1400, 860)

        # Dữ liệu bản đồ thực tế
        self.map_engine = RealMapEngine()
        self.map_dataset = RealMapDataset()
        self.map_pois = self.map_engine.get_all_pois()
        self.map_state = RealMapState(
            pois=self.map_pois,
            start_id="phuc_dat_tower",
            goal_id="uit",
        )
        self.map_weight_code: int = 0  # 0 = Ngắn nhất (mét), 1 = Nhanh nhất (phút)
        self.map_algo_code: int = 2    # 2 = Bi-A*, 1 = A*, 0 = Dijkstra
        self.map_search_for_start: bool = False
        self._map_search_hits: list[dict[str, Any]] = []

        # Dữ liệu đồ thị tự dựng
        self.graph = RustDemoGraph()
        self.render_state = RenderState()
        self.category: int = 0
        self.algo_code: int = SHORTEST_PATH_ALGOS[0][0]
        self.last_result: dict[str, Any] | None = None
        self.last_compare: dict[str, Any] | None = None
        self.current_step_idx: int = 0

        self._updating_ui: bool = False
        self._playing: bool = False
        self._play_timer_id: int | None = None
        self._speed_multiplier: float = 1.0
        self._vertex_seq: int = 1

        self.default_weight: int = 250
        self.default_capacity: int = 15
        self.default_directed: bool = False
        self.auto_euclid_weight: bool = True

        self._build_ui()
        self._init_real_map_tab()
        self._load_named_preset(PRESET_NAMES[0])

    # ------------------------------------------------------------------
    # Xây dựng giao diện 2 tab
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        Adw.StyleManager.get_default().set_color_scheme(Adw.ColorScheme.FORCE_LIGHT)

        toolbar_view = Adw.ToolbarView()
        self.set_content(toolbar_view)

        header = Adw.HeaderBar()
        self.view_stack = Adw.ViewStack()
        switcher = Adw.ViewSwitcher()
        switcher.set_stack(self.view_stack)
        switcher.set_policy(Adw.ViewSwitcherPolicy.WIDE)
        header.set_title_widget(switcher)

        self.theme_btn = Gtk.ToggleButton(label="Nền tối")
        self.theme_btn.connect("toggled", self._on_theme_toggled)
        header.pack_end(self.theme_btn)

        toolbar_view.add_top_bar(header)
        toolbar_view.set_content(self.view_stack)

        # Tab 1: Bản đồ thực tế
        map_page = self._build_real_map_page()
        p1 = self.view_stack.add_titled(map_page, "real_map", "Bản đồ thực tế")
        p1.set_icon_name("mark-location-symbolic")

        # Tab 2: Tự dựng đồ thị
        graph_page = self._build_custom_graph_page()
        p2 = self.view_stack.add_titled(graph_page, "custom_graph", "Tự dựng đồ thị")
        p2.set_icon_name("view-grid-symbolic")

    def _build_real_map_page(self) -> Gtk.Paned:
        split = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL)
        split.set_wide_handle(True)
        split.set_position(975)

        left = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        bar = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        bar.add_css_class("mode-toolbar")

        fit_all_btn = Gtk.Button(label="Vừa bản đồ")
        fit_all_btn.connect("clicked", lambda *_: self.map_canvas.reset_view())
        fit_route_btn = Gtk.Button(label="Phóng vào tuyến")
        fit_route_btn.connect("clicked", lambda *_: self.map_canvas.fit_route())
        bar.append(fit_all_btn)
        bar.append(fit_route_btn)

        spacer = Gtk.Box()
        spacer.set_hexpand(True)
        bar.append(spacer)

        map_hint = Gtk.Label(
            label="Chuột trái vào điểm đặt Điểm đi (S) • Chuột phải đặt Điểm đến (T) • Lăn chuột thu phóng"
        )
        map_hint.add_css_class("dim-label")
        bar.append(map_hint)
        left.append(bar)

        self.map_canvas = RealMapCanvasWidget(
            self.map_dataset,
            self.map_state,
            RealMapCallbacks(
                on_select_start_poi=self._on_map_click_start,
                on_select_goal_poi=self._on_map_click_goal,
            ),
        )
        left.append(self.map_canvas)
        split.set_start_child(left)
        split.set_resize_start_child(True)
        split.set_shrink_start_child(False)

        # Cột phải Bản đồ thực tế
        scroll = Gtk.ScrolledWindow()
        scroll.set_size_request(390, -1)
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroll.add_css_class("sidebar-bg")

        sb = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        sb.set_margin_top(10)
        sb.set_margin_bottom(14)
        sb.set_margin_start(10)
        sb.set_margin_end(10)
        sb.add_css_class("sidebar-bg")

        # Card 1: Tìm đường thực tế
        c1 = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        c1.add_css_class("panel-card")
        h1 = Gtk.Label(label="1. Tìm đường trên Bản đồ thực tế (54 địa điểm)", xalign=0.0)
        h1.add_css_class("heading")
        c1.append(h1)

        info_net = Gtk.Label(
            label="Mạng đường OpenStreetMap: 13.174 nút • 26.019 cạnh đường bộ thực tế",
            xalign=0.0,
        )
        info_net.add_css_class("dim-label")
        info_net.set_wrap(True)
        c1.append(info_net)

        search_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.map_search_entry = Gtk.Entry()
        self.map_search_entry.set_placeholder_text("Tìm địa điểm (vd: phuc dat, uit, ktx b)...")
        self.map_search_entry.set_hexpand(True)
        self.map_search_entry.connect("changed", self._on_map_search_changed)
        self.map_pick_mode_btn = Gtk.ToggleButton(label="Gán cho T")
        self.map_pick_mode_btn.set_tooltip_text("Bật để kết quả tìm kiếm gán cho Điểm đi (S)")
        self.map_pick_mode_btn.connect("toggled", self._on_map_pick_mode_toggled)
        search_row.append(self.map_search_entry)
        search_row.append(self.map_pick_mode_btn)
        c1.append(search_row)

        self.map_search_list = Gtk.ListBox()
        self.map_search_list.set_selection_mode(Gtk.SelectionMode.SINGLE)
        self.map_search_list.set_visible(False)
        self.map_search_list.connect("row-activated", self._on_map_search_row_activated)
        c1.append(self.map_search_list)

        st_grid = Gtk.Grid(column_spacing=6, row_spacing=6)
        st_grid.attach(Gtk.Label(label="Điểm đi (S):", xalign=0.0), 0, 0, 1, 1)
        self.map_start_dd = Gtk.DropDown.new(Gtk.StringList.new([]), None)
        self.map_start_dd.set_hexpand(True)
        self.map_start_dd.connect("notify::selected", self._on_map_start_dd)
        st_grid.attach(self.map_start_dd, 1, 0, 1, 1)

        st_grid.attach(Gtk.Label(label="Điểm đến (T):", xalign=0.0), 0, 1, 1, 1)
        self.map_goal_dd = Gtk.DropDown.new(Gtk.StringList.new([]), None)
        self.map_goal_dd.set_hexpand(True)
        self.map_goal_dd.connect("notify::selected", self._on_map_goal_dd)
        st_grid.attach(self.map_goal_dd, 1, 1, 1, 1)

        map_swap = Gtk.Button(label="Đảo S/T")
        map_swap.connect("clicked", self._on_map_swap)
        st_grid.attach(map_swap, 2, 0, 1, 2)
        c1.append(st_grid)

        w_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        w_row.set_homogeneous(True)
        self.map_w_dist_btn = Gtk.ToggleButton(label="Ngắn nhất (mét)")
        self.map_w_dur_btn = Gtk.ToggleButton(label="Nhanh nhất (phút)")
        self.map_w_dur_btn.set_group(self.map_w_dist_btn)
        self.map_w_dist_btn.set_active(True)
        self.map_w_dist_btn.connect("toggled", self._on_map_weight_toggled, 0)
        self.map_w_dur_btn.connect("toggled", self._on_map_weight_toggled, 1)
        w_row.append(self.map_w_dist_btn)
        w_row.append(self.map_w_dur_btn)
        c1.append(w_row)

        a_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        a_row.set_homogeneous(True)
        self.map_a_bi_btn = Gtk.ToggleButton(label="A* Hai chiều")
        self.map_a_ast_btn = Gtk.ToggleButton(label="A*")
        self.map_a_dij_btn = Gtk.ToggleButton(label="Dijkstra")
        self.map_a_ast_btn.set_group(self.map_a_bi_btn)
        self.map_a_dij_btn.set_group(self.map_a_bi_btn)
        self.map_a_bi_btn.set_active(True)
        self.map_a_bi_btn.connect("toggled", self._on_map_algo_toggled, 2)
        self.map_a_ast_btn.connect("toggled", self._on_map_algo_toggled, 1)
        self.map_a_dij_btn.connect("toggled", self._on_map_algo_toggled, 0)
        a_row.append(self.map_a_bi_btn)
        a_row.append(self.map_a_ast_btn)
        a_row.append(self.map_a_dij_btn)
        c1.append(a_row)

        btn_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        btn_row.set_homogeneous(True)
        route_btn = Gtk.Button(label="Tìm đường")
        route_btn.add_css_class("navy-btn")
        route_btn.connect("clicked", lambda *_: self._run_real_map_route())
        cmp_btn = Gtk.Button(label="So sánh 3 thuật toán")
        cmp_btn.connect("clicked", lambda *_: self._run_real_map_compare())
        btn_row.append(route_btn)
        btn_row.append(cmp_btn)
        c1.append(btn_row)
        sb.append(c1)

        # Card 2: Thông số tuyến đường & đối chiếu
        c2 = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        c2.add_css_class("panel-card")
        h2 = Gtk.Label(label="2. Kết quả định tuyến thực địa", xalign=0.0)
        h2.add_css_class("heading")
        c2.append(h2)

        self.map_status_banner = Gtk.Label(label="Đang sẵn sàng", xalign=0.0)
        self.map_status_banner.set_wrap(True)
        c2.append(self.map_status_banner)

        self.map_metrics_lbl = Gtk.Label(label="", xalign=0.0)
        self.map_metrics_lbl.set_wrap(True)
        c2.append(self.map_metrics_lbl)

        self.map_compare_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        c2.append(self.map_compare_box)
        sb.append(c2)

        scroll.set_child(sb)
        split.set_end_child(scroll)
        split.set_resize_end_child(False)
        split.set_shrink_end_child(False)
        return split

    def _build_custom_graph_page(self) -> Gtk.Paned:
        split = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL)
        split.set_wide_handle(True)
        split.set_position(975)

        left_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        callbacks = GraphCanvasCallbacks(
            on_select_vertex=self._on_canvas_select_vertex,
            on_select_edge=self._on_canvas_select_edge,
            on_add_vertex=self._on_canvas_add_vertex,
            on_move_vertex=self._on_canvas_move_vertex,
            on_add_edge=self._on_canvas_add_edge,
            on_set_source=self._on_canvas_set_source,
            on_set_target=self._on_canvas_set_target,
            on_delete_vertex=self._on_canvas_delete_vertex,
            on_delete_edge=self._on_canvas_delete_edge,
        )
        self.canvas = GraphCanvasWidget(self.graph, self.render_state, callbacks)
        left_box.append(self._build_mode_toolbar())
        left_box.append(self.canvas)
        left_box.append(self._build_playback_bar())
        split.set_start_child(left_box)
        split.set_resize_start_child(True)
        split.set_shrink_start_child(False)

        scroll = Gtk.ScrolledWindow()
        scroll.set_size_request(390, -1)
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroll.add_css_class("sidebar-bg")
        self.sidebar_box = self._build_custom_sidebar()
        scroll.set_child(self.sidebar_box)
        split.set_end_child(scroll)
        split.set_resize_end_child(False)
        split.set_shrink_end_child(False)
        return split

    def _build_mode_toolbar(self) -> Gtk.Box:
        bar = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        bar.add_css_class("mode-toolbar")

        self.preset_dd = Gtk.DropDown.new(Gtk.StringList.new(PRESET_NAMES), None)
        self.preset_dd.set_tooltip_text("Chọn mẫu đồ thị dựng sẵn")
        self.preset_dd.connect("notify::selected", self._on_preset_selected)
        bar.append(self.preset_dd)

        modes = [
            (MODE_SELECT, "Chọn / Kéo", "Chọn đỉnh/cạnh để sửa hoặc kéo di chuyển đỉnh"),
            (MODE_ADD_VERTEX, "+ Thêm đỉnh", "Bấm vào vùng trống để thêm đỉnh với tên tự đặt"),
            (MODE_ADD_EDGE, "+ Nối cạnh", "Bấm đỉnh đầu rồi bấm đỉnh cuối để nối cạnh"),
            (MODE_SET_ST, "Đặt S / T", "Chuột trái chọn Nguồn (S), chuột phải chọn Đích (T)"),
            (MODE_DELETE, "Xóa", "Bấm vào đỉnh hoặc cạnh để xóa"),
        ]
        self.mode_buttons: dict[str, Gtk.ToggleButton] = {}
        first_btn: Gtk.ToggleButton | None = None
        for code, label, tip in modes:
            btn = Gtk.ToggleButton(label=label)
            btn.set_tooltip_text(tip)
            if first_btn is not None:
                btn.set_group(first_btn)
            else:
                first_btn = btn
            btn.connect("toggled", self._on_mode_toggled, code)
            bar.append(btn)
            self.mode_buttons[code] = btn
        self.mode_buttons[MODE_SELECT].set_active(True)

        clear_btn = Gtk.Button(label="Xóa hết")
        clear_btn.connect("clicked", self._on_clear_clicked)
        fit_btn = Gtk.Button(label="Vừa khung")
        fit_btn.connect("clicked", lambda *_: self.canvas.reset_view())
        bar.append(clear_btn)
        bar.append(fit_btn)
        return bar

    def _build_playback_bar(self) -> Gtk.Box:
        outer = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        outer.add_css_class("step-banner")

        top_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        btn_first = Gtk.Button(label="|<")
        btn_first.connect("clicked", lambda *_: self._jump_step(0))
        btn_prev = Gtk.Button(label="<")
        btn_prev.connect("clicked", lambda *_: self._jump_step(self.current_step_idx - 1))
        self.play_btn = Gtk.Button(label="Chạy")
        self.play_btn.add_css_class("navy-btn")
        self.play_btn.connect("clicked", lambda *_: self._toggle_play())
        btn_next = Gtk.Button(label=">")
        btn_next.connect("clicked", lambda *_: self._jump_step(self.current_step_idx + 1))
        btn_last = Gtk.Button(label=">|")
        btn_last.connect("clicked", lambda *_: self._jump_last_step())

        for b in (btn_first, btn_prev, self.play_btn, btn_next, btn_last):
            top_row.append(b)

        self.step_scale = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0, 1, 1)
        self.step_scale.set_draw_value(False)
        self.step_scale.set_hexpand(True)
        self.step_scale.connect("value-changed", self._on_scale_changed)
        top_row.append(self.step_scale)

        self.step_counter_lbl = Gtk.Label(label="Bước 0 / 0")
        self.step_counter_lbl.add_css_class("mono-val")
        top_row.append(self.step_counter_lbl)

        self.speed_dd = Gtk.DropDown.new(Gtk.StringList.new(["0.5x", "1x", "2x", "4x"]), None)
        self.speed_dd.set_selected(1)
        self.speed_dd.connect("notify::selected", self._on_speed_changed)
        top_row.append(self.speed_dd)

        outer.append(top_row)

        self.step_desc_lbl = Gtk.Label(
            label="Nhập tên đỉnh và khoảng cách tùy chọn, thêm đỉnh/nối cạnh hoặc chọn mẫu sẵn.",
            xalign=0.0,
        )
        self.step_desc_lbl.set_wrap(True)
        outer.append(self.step_desc_lbl)
        return outer

    def _build_custom_sidebar(self) -> Gtk.Box:
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        box.set_margin_top(10)
        box.set_margin_bottom(14)
        box.set_margin_start(10)
        box.set_margin_end(10)
        box.add_css_class("sidebar-bg")

        # 1. Thiết lập thuật toán
        algo_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        algo_card.add_css_class("panel-card")
        hdr1 = Gtk.Label(label="1. Thiết lập Thuật toán", xalign=0.0)
        hdr1.add_css_class("heading")
        algo_card.append(hdr1)

        cat_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        cat_row.set_homogeneous(True)
        self.cat_sp_btn = Gtk.ToggleButton(label="Đường ngắn nhất")
        self.cat_mf_btn = Gtk.ToggleButton(label="Luồng cực đại")
        self.cat_mf_btn.set_group(self.cat_sp_btn)
        self.cat_sp_btn.set_active(True)
        self.cat_sp_btn.connect("toggled", self._on_category_toggled, 0)
        self.cat_mf_btn.connect("toggled", self._on_category_toggled, 1)
        cat_row.append(self.cat_sp_btn)
        cat_row.append(self.cat_mf_btn)
        algo_card.append(cat_row)

        self.algo_dd = Gtk.DropDown.new(
            Gtk.StringList.new([a[1] for a in SHORTEST_PATH_ALGOS]),
            None,
        )
        self.algo_dd.connect("notify::selected", self._on_algo_selected)
        algo_card.append(self.algo_dd)

        self.algo_sub_lbl = Gtk.Label(label=SHORTEST_PATH_ALGOS[0][2], xalign=0.0)
        self.algo_sub_lbl.add_css_class("dim-label")
        self.algo_sub_lbl.set_wrap(True)
        algo_card.append(self.algo_sub_lbl)

        st_grid = Gtk.Grid(column_spacing=6, row_spacing=6)
        st_grid.attach(Gtk.Label(label="Nguồn (S):", xalign=0.0), 0, 0, 1, 1)
        self.source_dd = Gtk.DropDown.new(Gtk.StringList.new([]), None)
        self.source_dd.set_hexpand(True)
        self.source_dd.connect("notify::selected", self._on_source_dd_changed)
        st_grid.attach(self.source_dd, 1, 0, 1, 1)

        st_grid.attach(Gtk.Label(label="Đích (T):", xalign=0.0), 0, 1, 1, 1)
        self.target_dd = Gtk.DropDown.new(Gtk.StringList.new([]), None)
        self.target_dd.set_hexpand(True)
        self.target_dd.connect("notify::selected", self._on_target_dd_changed)
        st_grid.attach(self.target_dd, 1, 1, 1, 1)

        swap_btn = Gtk.Button(label="Đảo S/T")
        swap_btn.connect("clicked", self._on_swap_st)
        st_grid.attach(swap_btn, 2, 0, 1, 2)
        algo_card.append(st_grid)

        act_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        act_row.set_homogeneous(True)
        run_btn = Gtk.Button(label="Chạy từng bước")
        run_btn.add_css_class("navy-btn")
        run_btn.connect("clicked", lambda *_: self._run_current_algorithm(jump_to_end=False))
        cmp_btn = Gtk.Button(label="So sánh tất cả")
        cmp_btn.connect("clicked", lambda *_: self._run_compare())
        act_row.append(run_btn)
        act_row.append(cmp_btn)
        algo_card.append(act_row)
        box.append(algo_card)

        # 2. Thêm đỉnh / Cạnh & Chỉnh sửa
        insp_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        insp_card.add_css_class("panel-card")
        hdr2 = Gtk.Label(label="2. Thêm đỉnh / Cạnh & Chỉnh sửa", xalign=0.0)
        hdr2.add_css_class("heading")
        insp_card.append(hdr2)

        def_grid = Gtk.Grid(column_spacing=8, row_spacing=6)
        def_grid.attach(Gtk.Label(label="Tên đỉnh mới:", xalign=0.0), 0, 0, 1, 1)
        self.new_v_name_entry = Gtk.Entry()
        self.new_v_name_entry.set_placeholder_text("Trống = tự đặt (A, B, C...)")
        self.new_v_name_entry.set_hexpand(True)
        def_grid.attach(self.new_v_name_entry, 1, 0, 1, 1)

        def_grid.attach(Gtk.Label(label="Khoảng cách (m/w):", xalign=0.0), 0, 1, 1, 1)
        self.def_weight_spin = Gtk.SpinButton.new_with_range(-999, 99999, 1)
        self.def_weight_spin.set_value(self.default_weight)
        self.def_weight_spin.connect("value-changed", self._on_def_edge_changed)
        def_grid.attach(self.def_weight_spin, 1, 1, 1, 1)

        def_grid.attach(Gtk.Label(label="Dung lượng luồng:", xalign=0.0), 0, 2, 1, 1)
        self.def_cap_spin = Gtk.SpinButton.new_with_range(0, 99999, 1)
        self.def_cap_spin.set_value(self.default_capacity)
        self.def_cap_spin.connect("value-changed", self._on_def_edge_changed)
        def_grid.attach(self.def_cap_spin, 1, 2, 1, 1)

        def_grid.attach(Gtk.Label(label="Cạnh có hướng:", xalign=0.0), 0, 3, 1, 1)
        self.def_dir_switch = Gtk.Switch(active=self.default_directed, halign=Gtk.Align.START)
        self.def_dir_switch.connect("notify::active", self._on_def_edge_changed)
        def_grid.attach(self.def_dir_switch, 1, 3, 1, 1)

        def_grid.attach(Gtk.Label(label="Tự tính khoảng cách:", xalign=0.0), 0, 4, 1, 1)
        self.auto_w_switch = Gtk.Switch(active=self.auto_euclid_weight, halign=Gtk.Align.START)
        self.auto_w_switch.connect("notify::active", self._on_def_edge_changed)
        def_grid.attach(self.auto_w_switch, 1, 4, 1, 1)
        insp_card.append(def_grid)

        self.sel_vertex_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        self.sel_vertex_box.set_visible(False)
        self.sel_vertex_box.append(Gtk.Separator())
        v_hdr = Gtk.Label(label="Đỉnh đang chọn", xalign=0.0)
        v_hdr.add_css_class("heading")
        self.sel_vertex_box.append(v_hdr)
        self.v_label_entry = Gtk.Entry()
        self.v_label_entry.set_placeholder_text("Tên đỉnh")
        v_row1 = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.v_label_entry.set_hexpand(True)
        v_rename_btn = Gtk.Button(label="Đổi tên")
        v_rename_btn.connect("clicked", self._on_rename_selected_vertex)
        v_row1.append(self.v_label_entry)
        v_row1.append(v_rename_btn)
        self.sel_vertex_box.append(v_row1)

        v_row2 = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        v_row2.set_homogeneous(True)
        b_set_s = Gtk.Button(label="Đặt S")
        b_set_s.connect("clicked", self._on_sel_v_set_s)
        b_set_t = Gtk.Button(label="Đặt T")
        b_set_t.connect("clicked", self._on_sel_v_set_t)
        b_del_v = Gtk.Button(label="Xóa đỉnh")
        b_del_v.add_css_class("dark-outline-btn")
        b_del_v.connect("clicked", self._on_sel_v_delete)
        v_row2.append(b_set_s)
        v_row2.append(b_set_t)
        v_row2.append(b_del_v)
        self.sel_vertex_box.append(v_row2)
        insp_card.append(self.sel_vertex_box)

        self.sel_edge_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        self.sel_edge_box.set_visible(False)
        self.sel_edge_box.append(Gtk.Separator())
        self.sel_edge_lbl = Gtk.Label(label="Cạnh đang chọn", xalign=0.0)
        self.sel_edge_lbl.add_css_class("heading")
        self.sel_edge_box.append(self.sel_edge_lbl)

        e_grid = Gtk.Grid(column_spacing=8, row_spacing=6)
        e_grid.attach(Gtk.Label(label="Khoảng cách:", xalign=0.0), 0, 0, 1, 1)
        self.e_weight_spin = Gtk.SpinButton.new_with_range(-999, 99999, 1)
        self.e_weight_spin.connect("value-changed", self._on_sel_edge_edited)
        e_grid.attach(self.e_weight_spin, 1, 0, 1, 1)

        e_grid.attach(Gtk.Label(label="Dung lượng:", xalign=0.0), 0, 1, 1, 1)
        self.e_cap_spin = Gtk.SpinButton.new_with_range(0, 99999, 1)
        self.e_cap_spin.connect("value-changed", self._on_sel_edge_edited)
        e_grid.attach(self.e_cap_spin, 1, 1, 1, 1)

        e_grid.attach(Gtk.Label(label="Có hướng:", xalign=0.0), 0, 2, 1, 1)
        self.e_dir_switch = Gtk.Switch(halign=Gtk.Align.START)
        self.e_dir_switch.connect("notify::active", self._on_sel_edge_edited)
        e_grid.attach(self.e_dir_switch, 1, 2, 1, 1)
        self.sel_edge_box.append(e_grid)

        e_btn_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        e_btn_row.set_homogeneous(True)
        e_rev_btn = Gtk.Button(label="Đảo chiều")
        e_rev_btn.connect("clicked", self._on_sel_edge_reverse)
        e_del_btn = Gtk.Button(label="Xóa cạnh")
        e_del_btn.add_css_class("dark-outline-btn")
        e_del_btn.connect("clicked", self._on_sel_edge_delete)
        e_btn_row.append(e_rev_btn)
        e_btn_row.append(e_del_btn)
        self.sel_edge_box.append(e_btn_row)
        insp_card.append(self.sel_edge_box)

        box.append(insp_card)

        # 3. Kết quả & Kiểm chứng
        res_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        res_card.add_css_class("panel-card")
        hdr3 = Gtk.Label(label="3. Kết quả & Kiểm chứng Toán học", xalign=0.0)
        hdr3.add_css_class("heading")
        res_card.append(hdr3)

        self.status_banner = Gtk.Label(label="Sẵn sàng", xalign=0.0)
        self.status_banner.set_wrap(True)
        res_card.append(self.status_banner)

        self.metrics_lbl = Gtk.Label(label="", xalign=0.0)
        self.metrics_lbl.set_wrap(True)
        res_card.append(self.metrics_lbl)

        self.compare_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        res_card.append(self.compare_box)
        box.append(res_card)

        # 4. Nhật ký từng bước
        log_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        log_card.add_css_class("panel-card")
        hdr4 = Gtk.Label(label="4. Nhật ký từng bước (Bấm để xem)", xalign=0.0)
        hdr4.add_css_class("heading")
        log_card.append(hdr4)

        self.step_list = Gtk.ListBox()
        self.step_list.set_selection_mode(Gtk.SelectionMode.SINGLE)
        self.step_list.connect("row-selected", self._on_step_row_selected)
        log_card.append(self.step_list)
        box.append(log_card)

        return box

    # ------------------------------------------------------------------
    # Tab 1: Logic Bản đồ thực tế (54 địa điểm, 13.174 nút OSM)
    # ------------------------------------------------------------------
    def _init_real_map_tab(self) -> None:
        sorted_pois = sorted(self.map_pois, key=lambda p: p["short_name"])
        self._map_poi_ids = [p["id"] for p in sorted_pois]
        labels = [f"{p['short_name']} — {p['category_vi']}" for p in sorted_pois]
        self._updating_ui = True
        try:
            self.map_start_dd.set_model(Gtk.StringList.new(labels))
            self.map_goal_dd.set_model(Gtk.StringList.new(labels))
            self._sync_map_dropdowns()
        finally:
            self._updating_ui = False
        self._run_real_map_route()
        self._run_real_map_compare()

    def _sync_map_dropdowns(self) -> None:
        if self.map_state.start_id in self._map_poi_ids:
            self.map_start_dd.set_selected(self._map_poi_ids.index(self.map_state.start_id))
        if self.map_state.goal_id in self._map_poi_ids:
            self.map_goal_dd.set_selected(self._map_poi_ids.index(self.map_state.goal_id))

    def _on_map_search_changed(self, entry: Gtk.Entry) -> None:
        q = entry.get_text().strip()
        while True:
            row = self.map_search_list.get_first_child()
            if row is None:
                break
            self.map_search_list.remove(row)
        if not q:
            self.map_search_list.set_visible(False)
            self._map_search_hits = []
            return
        hits = self.map_engine.search_pois(q, limit=6)
        self._map_search_hits = hits
        for p in hits:
            lbl = Gtk.Label(label=f"{p['short_name']} ({p['name']})", xalign=0.0)
            lbl.set_wrap(True)
            lbl.set_margin_top(4)
            lbl.set_margin_bottom(4)
            lbl.set_margin_start(6)
            lbl.set_margin_end(6)
            self.map_search_list.append(lbl)
        self.map_search_list.set_visible(bool(hits))

    def _on_map_pick_mode_toggled(self, btn: Gtk.ToggleButton) -> None:
        self.map_search_for_start = btn.get_active()
        btn.set_label("Gán cho S" if self.map_search_for_start else "Gán cho T")

    def _on_map_search_row_activated(self, _lb: Gtk.ListBox, row: Gtk.ListBoxRow) -> None:
        idx = row.get_index()
        if 0 <= idx < len(self._map_search_hits):
            pid = self._map_search_hits[idx]["id"]
            if self.map_search_for_start:
                self._on_map_click_start(pid)
            else:
                self._on_map_click_goal(pid)
            self.map_search_entry.set_text("")
            self.map_search_list.set_visible(False)

    def _on_map_start_dd(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        if self._updating_ui:
            return
        idx = dd.get_selected()
        if 0 <= idx < len(self._map_poi_ids):
            self.map_state.start_id = self._map_poi_ids[idx]
            self._run_real_map_route()
            self._run_real_map_compare()

    def _on_map_goal_dd(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        if self._updating_ui:
            return
        idx = dd.get_selected()
        if 0 <= idx < len(self._map_poi_ids):
            self.map_state.goal_id = self._map_poi_ids[idx]
            self._run_real_map_route()
            self._run_real_map_compare()

    def _on_map_swap(self, _btn: Gtk.Button) -> None:
        self.map_state.start_id, self.map_state.goal_id = (
            self.map_state.goal_id,
            self.map_state.start_id,
        )
        self._updating_ui = True
        try:
            self._sync_map_dropdowns()
        finally:
            self._updating_ui = False
        self._run_real_map_route()
        self._run_real_map_compare()

    def _on_map_weight_toggled(self, btn: Gtk.ToggleButton, code: int) -> None:
        if self._updating_ui or not btn.get_active():
            return
        self.map_weight_code = code
        self._run_real_map_route()
        self._run_real_map_compare()

    def _on_map_algo_toggled(self, btn: Gtk.ToggleButton, code: int) -> None:
        if self._updating_ui or not btn.get_active():
            return
        self.map_algo_code = code
        self._run_real_map_route()

    def _on_map_click_start(self, pid: str) -> None:
        self.map_state.start_id = pid
        self._updating_ui = True
        try:
            self._sync_map_dropdowns()
        finally:
            self._updating_ui = False
        self._run_real_map_route()
        self._run_real_map_compare()

    def _on_map_click_goal(self, pid: str) -> None:
        self.map_state.goal_id = pid
        self._updating_ui = True
        try:
            self._sync_map_dropdowns()
        finally:
            self._updating_ui = False
        self._run_real_map_route()
        self._run_real_map_compare()

    def _run_real_map_route(self) -> None:
        s = self.map_state.start_id
        t = self.map_state.goal_id
        self.map_status_banner.remove_css_class("verified-banner")
        self.map_status_banner.remove_css_class("error-banner")
        if not s or not t:
            return
        res = self.map_engine.route_pois(s, t, self.map_weight_code, self.map_algo_code)
        if not res.get("found"):
            self.map_state.route_coords = []
            self.map_status_banner.add_css_class("error-banner")
            self.map_status_banner.set_text("Không tìm được tuyến nối giữa hai địa điểm này.")
            self.map_metrics_lbl.set_text("")
            self.map_canvas.queue_draw()
            return

        self.map_state.route_coords = [(float(c[0]), float(c[1])) for c in res.get("coordinates", [])]
        dist_m = float(res["road_distance_m"])
        dur_s = float(res["road_duration_s"])
        hv_m = float(res["haversine_m"])
        nodes_n = int(res["node_count"])
        exp_n = int(res["expanded_nodes"])
        us = float(res["runtime_us"])

        self.map_status_banner.add_css_class("verified-banner")
        self.map_status_banner.set_text(
            f"Quãng đường thực: {dist_m / 1000.0:.2f} km ({dist_m:.0f} m)  •  ~{max(1, round(dur_s / 60.0))} phút"
        )
        self.map_metrics_lbl.set_text(
            f"Chim bay (thẳng): {hv_m:.0f} m  •  Tuyến qua: {nodes_n} nút đường\n"
            f"Đã duyệt: {exp_n} nút  •  Thời gian xử lý: {us:.1f} us"
        )
        self.map_canvas.queue_draw()

    def _run_real_map_compare(self) -> None:
        while True:
            child = self.map_compare_box.get_first_child()
            if child is None:
                break
            self.map_compare_box.remove(child)

        s = self.map_state.start_id
        t = self.map_state.goal_id
        if not s or not t:
            return

        all_match, rows = self.map_engine.compare_algorithms(s, t, self.map_weight_code)
        sep = Gtk.Separator()
        sep.set_margin_top(4)
        self.map_compare_box.append(sep)

        head = Gtk.Label(
            label=(
                "Đối chiếu 3 thuật toán: KHỚP TUYỆT ĐỐI (sai lệch 0 m)"
                if all_match
                else "Đối chiếu 3 thuật toán: Có sai khác"
            ),
            xalign=0.0,
        )
        head.set_wrap(True)
        head.add_css_class("verified-banner" if all_match else "error-banner")
        self.map_compare_box.append(head)

        for r in rows:
            lbl = r["label"]
            if r.get("found"):
                val = (
                    f"{r['road_distance_m']:.0f} m • "
                    f"mở {r['expanded_nodes']} nút • {r['runtime_us']:.0f} us"
                )
            else:
                val = "Không tìm thấy"
            row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            l1 = Gtk.Label(label=lbl, xalign=0.0)
            l1.set_hexpand(True)
            l2 = Gtk.Label(label=val, xalign=1.0)
            l2.add_css_class("mono-val")
            row.append(l1)
            row.append(l2)
            self.map_compare_box.append(row)

    # ------------------------------------------------------------------
    # Tab 2: Logic Đồ thị tự dựng
    # ------------------------------------------------------------------
    def _stop_playback(self) -> None:
        self._playing = False
        if self._play_timer_id is not None:
            GLib.source_remove(self._play_timer_id)
            self._play_timer_id = None
        if hasattr(self, "play_btn"):
            self.play_btn.set_label("Chạy")

    def _load_named_preset(self, name: str) -> None:
        self._stop_playback()
        s_id, t_id, cat, algo, unit_suffix = load_preset(
            self.graph, name, map_engine=self.map_engine
        )
        self.render_state.source_id = s_id
        self.render_state.target_id = t_id
        self.render_state.selected_vertex_id = None
        self.render_state.selected_edge_id = None
        self.render_state.edge_draft_start_id = None
        self.render_state.unit_suffix = unit_suffix
        self.render_state.step = None
        self.last_result = None
        self.last_compare = None
        self._vertex_seq = len(self.graph.vertices) + 1

        self._updating_ui = True
        try:
            self.category = cat
            self.render_state.category = cat
            if cat == 0:
                self.cat_sp_btn.set_active(True)
                self._populate_algo_dropdown(SHORTEST_PATH_ALGOS, algo)
            else:
                self.cat_mf_btn.set_active(True)
                self._populate_algo_dropdown(MAX_FLOW_ALGOS, algo)
            self._sync_st_dropdowns()
            self._sync_inspector()
        finally:
            self._updating_ui = False

        self.canvas._did_auto_fit = False
        if s_id is not None and t_id is not None:
            self._run_current_algorithm(jump_to_end=True)
            self._run_compare()
        else:
            self._refresh_trace_ui()
            self.canvas.queue_draw()

    def _populate_algo_dropdown(self, algos: list[tuple[int, str, str]], selected_code: int) -> None:
        self.algo_dd.set_model(Gtk.StringList.new([a[1] for a in algos]))
        idx = next((i for i, a in enumerate(algos) if a[0] == selected_code), 0)
        self.algo_dd.set_selected(idx)
        self.algo_code = algos[idx][0]
        self.algo_sub_lbl.set_text(algos[idx][2])

    def _sync_st_dropdowns(self) -> None:
        vs = sorted(self.graph.vertices.values(), key=lambda v: v.id)
        self._st_ids = [v.id for v in vs]
        labels = [f"{v.label} (#{v.id})" for v in vs]
        self.source_dd.set_model(Gtk.StringList.new(labels))
        self.target_dd.set_model(Gtk.StringList.new(labels))
        if self.render_state.source_id in self._st_ids:
            self.source_dd.set_selected(self._st_ids.index(self.render_state.source_id))
        elif self._st_ids:
            self.render_state.source_id = self._st_ids[0]
            self.source_dd.set_selected(0)
        else:
            self.render_state.source_id = None

        if self.render_state.target_id in self._st_ids:
            self.target_dd.set_selected(self._st_ids.index(self.render_state.target_id))
        elif len(self._st_ids) >= 2:
            self.render_state.target_id = self._st_ids[-1]
            self.target_dd.set_selected(len(self._st_ids) - 1)
        elif self._st_ids:
            self.render_state.target_id = self._st_ids[0]
            self.target_dd.set_selected(0)
        else:
            self.render_state.target_id = None

    def _sync_inspector(self) -> None:
        self._updating_ui = True
        try:
            sv = self.graph.vertices.get(self.render_state.selected_vertex_id or -1)
            se = self.graph.edges.get(self.render_state.selected_edge_id or -1)
            self.sel_vertex_box.set_visible(sv is not None)
            self.sel_edge_box.set_visible(se is not None)
            if sv is not None:
                self.v_label_entry.set_text(sv.label)
            if se is not None:
                u = self.graph.vertices.get(se.u)
                v = self.graph.vertices.get(se.v)
                ul = u.label if u else f"#{se.u}"
                vl = v.label if v else f"#{se.v}"
                arrow = "->" if se.directed else "<->"
                self.sel_edge_lbl.set_text(f"Cạnh #{se.id}: {ul} {arrow} {vl}")
                self.e_weight_spin.set_value(se.weight)
                self.e_cap_spin.set_value(se.capacity)
                self.e_dir_switch.set_active(se.directed)
        finally:
            self._updating_ui = False

    def _next_auto_label(self) -> str:
        existing = {v.label for v in self.graph.vertices.values()}
        for i in range(26):
            ch = chr(ord("A") + i)
            if ch not in existing:
                return ch
        while f"Đỉnh {self._vertex_seq}" in existing:
            self._vertex_seq += 1
        return f"Đỉnh {self._vertex_seq}"

    def _run_current_algorithm(self, jump_to_end: bool = True) -> None:
        self._stop_playback()
        s = self.render_state.source_id
        t = self.render_state.target_id
        if s is None or t is None:
            self.last_result = None
            self.render_state.step = None
            self.status_banner.set_text("Hãy chọn đỉnh Nguồn (S) và Đích (T) để chạy thuật toán.")
            self.status_banner.remove_css_class("verified-banner")
            self.status_banner.remove_css_class("error-banner")
            self.metrics_lbl.set_text("")
            self._refresh_trace_ui()
            self.canvas.queue_draw()
            return

        res = self.graph.run_algorithm(self.algo_code, s, t)
        self.last_result = res
        self.render_state.result_summary = res
        steps = res.get("steps", [])
        target_idx = max(0, len(steps) - 1) if jump_to_end else 0
        self.current_step_idx = target_idx
        self.render_state.step = steps[target_idx] if steps else None
        self._update_result_card(res)
        self._refresh_trace_ui()
        self.canvas.queue_draw()

    def _run_compare(self) -> None:
        s = self.render_state.source_id
        t = self.render_state.target_id
        if s is None or t is None:
            return
        if self.last_result is None:
            self._run_current_algorithm(jump_to_end=True)
        cmp_res = self.graph.compare_all(self.category, s, t)
        self.last_compare = cmp_res
        self._update_compare_card(cmp_res)

    def _update_result_card(self, res: dict[str, Any]) -> None:
        self.status_banner.remove_css_class("verified-banner")
        self.status_banner.remove_css_class("error-banner")

        if not res.get("ok", False):
            self.status_banner.add_css_class("error-banner")
            self.status_banner.set_text(res.get("error") or "Thực thi thất bại")
            if res.get("negative_cycle"):
                self.metrics_lbl.set_text("Bellman-Ford đã khoanh vùng chu trình âm trên đồ thị.")
            else:
                self.metrics_lbl.set_text("")
            return

        unit = f" {self.render_state.unit_suffix}" if self.render_state.unit_suffix else ""
        if self.category == 1:
            mf = res.get("max_flow")
            mc = res.get("min_cut_capacity")
            ver = res.get("min_cut_verified", False)
            if ver:
                self.status_banner.add_css_class("verified-banner")
                self.status_banner.set_text(f"Luồng cực đại = {mf}  |  Lát cắt cực tiểu = {mc} (Khớp)")
            else:
                self.status_banner.add_css_class("error-banner")
                self.status_banner.set_text(f"Luồng = {mf} lệch Lát cắt = {mc}")
            cut_n = len(res.get("min_cut_edges", []))
            aug = res.get("augmentations", 0)
            us = res.get("runtime_us", 0.0)
            self.metrics_lbl.set_text(
                f"Số lần tăng luồng: {aug}  •  Cạnh cắt: {cut_n}  •  Thời gian: {us:.1f} us"
            )
        else:
            if res.get("reachable"):
                cost = res.get("total_cost")
                hops = res.get("hops", 0)
                exp = res.get("expanded_nodes", 0)
                us = res.get("runtime_us", 0.0)
                scale = res.get("heuristic_scale", 0.0)
                self.status_banner.add_css_class("verified-banner")
                self.status_banner.set_text(f"Tổng khoảng cách tối ưu = {cost}{unit}  (qua {hops} cạnh)")
                scale_note = f"  •  h_scale: {scale:.4f}" if self.algo_code in (1, 2) else ""
                self.metrics_lbl.set_text(
                    f"Mở rộng: {exp} đỉnh  •  Thời gian: {us:.1f} us{scale_note}"
                )
            else:
                self.status_banner.add_css_class("error-banner")
                self.status_banner.set_text("Không thể đi từ Nguồn (S) tới Đích (T).")
                self.metrics_lbl.set_text(f"Đã mở rộng: {res.get('expanded_nodes', 0)} đỉnh")

    def _update_compare_card(self, cmp_res: dict[str, Any] | None) -> None:
        while True:
            child = self.compare_box.get_first_child()
            if child is None:
                break
            self.compare_box.remove(child)

        if not cmp_res:
            return

        sep = Gtk.Separator()
        sep.set_margin_top(4)
        self.compare_box.append(sep)

        all_ok = cmp_res.get("all_optimal_match", False)
        head = Gtk.Label(
            label=(
                "Đối chiếu chéo: Tất cả thuật toán tối ưu KHỚP NHAU"
                if all_ok
                else "Đối chiếu chéo: Có thuật toán báo lỗi / không tương thích"
            ),
            xalign=0.0,
        )
        head.set_wrap(True)
        head.add_css_class("verified-banner" if all_ok else "error-banner")
        self.compare_box.append(head)

        unit = self.render_state.unit_suffix
        for r in cmp_res.get("results", []):
            name = r.get("algorithm_name", "?")
            us = r.get("runtime_us", 0.0)
            if not r.get("ok"):
                val = "Chu trình âm" if r.get("negative_cycle") else "Từ chối cạnh âm"
            elif cmp_res.get("category") == "max_flow":
                mc = "Khớp" if r.get("min_cut_verified") else "Lệch"
                val = f"flow={r.get('max_flow')} ({mc}), {r.get('augmentations')} bước, {us:.0f}us"
            else:
                cost = r.get("total_cost") if r.get("reachable") else "vô cực"
                val = f"d={cost}{unit}, mở {r.get('expanded_nodes')}đ, {us:.0f}us"

            row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            l1 = Gtk.Label(label=name, xalign=0.0)
            l1.set_hexpand(True)
            l2 = Gtk.Label(label=val, xalign=1.0)
            l2.add_css_class("mono-val")
            row.append(l1)
            row.append(l2)
            self.compare_box.append(row)

    def _refresh_trace_ui(self) -> None:
        while True:
            row = self.step_list.get_first_child()
            if row is None:
                break
            self.step_list.remove(row)

        steps = (self.last_result or {}).get("steps", [])
        self._updating_ui = True
        try:
            max_idx = max(1, len(steps) - 1)
            self.step_scale.set_range(0, max_idx)
            self.step_scale.set_sensitive(len(steps) > 1)
            self.step_scale.set_value(self.current_step_idx if steps else 0)
            if steps:
                self.step_counter_lbl.set_text(f"Bước {self.current_step_idx + 1} / {len(steps)}")
                st = steps[self.current_step_idx]
                self.step_desc_lbl.set_text(f"{st.get('title', '')} — {st.get('description', '')}")
            else:
                self.step_counter_lbl.set_text("Bước 0 / 0")
                self.step_desc_lbl.set_text("Nhập tên đỉnh, bấm '+ Thêm đỉnh' và '+ Nối cạnh' để bắt đầu.")

            for idx, st in enumerate(steps):
                lbl = Gtk.Label(label=f"[{idx + 1}] {st.get('title', '')}", xalign=0.0)
                lbl.set_margin_top(4)
                lbl.set_margin_bottom(4)
                lbl.set_margin_start(6)
                lbl.set_margin_end(6)
                lbl.set_wrap(True)
                self.step_list.append(lbl)

            if steps and 0 <= self.current_step_idx < len(steps):
                row = self.step_list.get_row_at_index(self.current_step_idx)
                if row is not None:
                    self.step_list.select_row(row)
        finally:
            self._updating_ui = False

    def _jump_step(self, idx: int) -> None:
        steps = (self.last_result or {}).get("steps", [])
        if not steps:
            return
        idx = max(0, min(len(steps) - 1, idx))
        self.current_step_idx = idx
        self.render_state.step = steps[idx]

        self._updating_ui = True
        try:
            self.step_scale.set_value(idx)
            self.step_counter_lbl.set_text(f"Bước {idx + 1} / {len(steps)}")
            st = steps[idx]
            self.step_desc_lbl.set_text(f"{st.get('title', '')} — {st.get('description', '')}")
            row = self.step_list.get_row_at_index(idx)
            if row is not None:
                self.step_list.select_row(row)
        finally:
            self._updating_ui = False

        self.canvas.queue_draw()

    def _jump_last_step(self) -> None:
        self._stop_playback()
        steps = (self.last_result or {}).get("steps", [])
        if steps:
            self._jump_step(len(steps) - 1)

    def _toggle_play(self) -> None:
        if self._playing:
            self._stop_playback()
            return
        if self.last_result is None:
            self._run_current_algorithm(jump_to_end=False)
        steps = (self.last_result or {}).get("steps", [])
        if not steps:
            return
        if self.current_step_idx >= len(steps) - 1:
            self._jump_step(0)
        self._playing = True
        self.play_btn.set_label("Tạm dừng")
        interval_ms = max(120, int(650 / self._speed_multiplier))
        self._play_timer_id = GLib.timeout_add(interval_ms, self._on_play_tick)

    def _on_play_tick(self) -> bool:
        if not self._playing:
            return False
        steps = (self.last_result or {}).get("steps", [])
        if self.current_step_idx + 1 >= len(steps):
            self._stop_playback()
            return False
        self._jump_step(self.current_step_idx + 1)
        return True

    def _on_preset_selected(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        if self._updating_ui:
            return
        idx = dd.get_selected()
        if 0 <= idx < len(PRESET_NAMES):
            self._load_named_preset(PRESET_NAMES[idx])

    def _on_clear_clicked(self, _btn: Gtk.Button) -> None:
        self._load_named_preset("Đồ thị trống")
        self._updating_ui = True
        try:
            self.preset_dd.set_selected(len(PRESET_NAMES) - 1)
        finally:
            self._updating_ui = False

    def _on_theme_toggled(self, btn: Gtk.ToggleButton) -> None:
        dark = btn.get_active()
        self.render_state.dark_mode = dark
        self.map_state.dark_mode = dark
        self.app_ref.set_dark_theme(dark)
        self.canvas.queue_draw()
        self.map_canvas.queue_draw()

    def _on_mode_toggled(self, btn: Gtk.ToggleButton, mode: str) -> None:
        if btn.get_active() and hasattr(self, "canvas"):
            self.canvas.mode = mode
            self.render_state.edge_draft_start_id = None
            self.canvas.queue_draw()

    def _on_category_toggled(self, btn: Gtk.ToggleButton, cat: int) -> None:
        if self._updating_ui or not btn.get_active():
            return
        self.category = cat
        self.render_state.category = cat
        self._updating_ui = True
        try:
            if cat == 0:
                self._populate_algo_dropdown(SHORTEST_PATH_ALGOS, SHORTEST_PATH_ALGOS[0][0])
            else:
                self._populate_algo_dropdown(MAX_FLOW_ALGOS, MAX_FLOW_ALGOS[0][0])
        finally:
            self._updating_ui = False
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_algo_selected(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        if self._updating_ui:
            return
        algos = MAX_FLOW_ALGOS if self.category == 1 else SHORTEST_PATH_ALGOS
        idx = dd.get_selected()
        if 0 <= idx < len(algos):
            self.algo_code = algos[idx][0]
            self.algo_sub_lbl.set_text(algos[idx][2])
            self._run_current_algorithm(jump_to_end=True)

    def _on_source_dd_changed(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        if self._updating_ui:
            return
        idx = dd.get_selected()
        if 0 <= idx < len(self._st_ids):
            self.render_state.source_id = self._st_ids[idx]
            self._run_current_algorithm(jump_to_end=True)
            self._run_compare()

    def _on_target_dd_changed(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        if self._updating_ui:
            return
        idx = dd.get_selected()
        if 0 <= idx < len(self._st_ids):
            self.render_state.target_id = self._st_ids[idx]
            self._run_current_algorithm(jump_to_end=True)
            self._run_compare()

    def _on_swap_st(self, _btn: Gtk.Button) -> None:
        self.render_state.source_id, self.render_state.target_id = (
            self.render_state.target_id,
            self.render_state.source_id,
        )
        self._updating_ui = True
        try:
            self._sync_st_dropdowns()
        finally:
            self._updating_ui = False
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_def_edge_changed(self, *_args: Any) -> None:
        if self._updating_ui:
            return
        self.default_weight = int(self.def_weight_spin.get_value())
        self.default_capacity = int(self.def_cap_spin.get_value())
        self.default_directed = self.def_dir_switch.get_active()
        self.auto_euclid_weight = self.auto_w_switch.get_active()

    def _on_scale_changed(self, scale: Gtk.Scale) -> None:
        if self._updating_ui:
            return
        self._stop_playback()
        self._jump_step(int(round(scale.get_value())))

    def _on_speed_changed(self, dd: Gtk.DropDown, _pspec: Any) -> None:
        speeds = [0.5, 1.0, 2.0, 4.0]
        idx = dd.get_selected()
        if 0 <= idx < len(speeds):
            self._speed_multiplier = speeds[idx]
            if self._playing:
                self._stop_playback()
                self._toggle_play()

    def _on_step_row_selected(self, _lb: Gtk.ListBox, row: Gtk.ListBoxRow | None) -> None:
        if self._updating_ui or row is None:
            return
        self._stop_playback()
        self._jump_step(row.get_index())

    def _on_canvas_select_vertex(self, vid: int | None) -> None:
        self.render_state.selected_vertex_id = vid
        self.render_state.selected_edge_id = None
        self._sync_inspector()
        self.canvas.queue_draw()

    def _on_canvas_select_edge(self, eid: int | None) -> None:
        self.render_state.selected_edge_id = eid
        self.render_state.selected_vertex_id = None
        self._sync_inspector()
        self.canvas.queue_draw()

    def _on_canvas_add_vertex(self, wx: float, wy: float) -> None:
        custom = self.new_v_name_entry.get_text().strip()
        label = custom if custom else self._next_auto_label()
        if custom:
            self.new_v_name_entry.set_text("")
        vid = self.graph.add_vertex(label, wx, wy)
        self.render_state.selected_vertex_id = vid
        self.render_state.selected_edge_id = None
        if self.render_state.source_id is None:
            self.render_state.source_id = vid
        elif self.render_state.target_id is None and vid != self.render_state.source_id:
            self.render_state.target_id = vid
        self._updating_ui = True
        try:
            self._sync_st_dropdowns()
        finally:
            self._updating_ui = False
        self._sync_inspector()
        self.canvas.queue_draw()

    def _on_canvas_move_vertex(self, vid: int, wx: float, wy: float) -> None:
        self.graph.move_vertex(vid, wx, wy)
        if self.last_result is not None and self.render_state.source_id and self.render_state.target_id:
            res = self.graph.run_algorithm(
                self.algo_code, self.render_state.source_id, self.render_state.target_id
            )
            self.last_result = res
            steps = res.get("steps", [])
            if steps:
                idx = min(self.current_step_idx, len(steps) - 1)
                self.current_step_idx = idx
                self.render_state.step = steps[idx]
                self._update_result_card(res)

    def _on_canvas_add_edge(self, u: int, v: int) -> None:
        w = self.default_weight
        if self.auto_euclid_weight:
            vu, vv = self.graph.vertices[u], self.graph.vertices[v]
            # Quy đổi tỷ lệ thực tế (~3.5 m/pixel khi vẽ tự do)
            w = max(1, int(round(math.hypot(vv.x - vu.x, vv.y - vu.y) * 3.5)))
        eid = self.graph.add_edge(u, v, w, self.default_capacity, self.default_directed)
        self.render_state.selected_edge_id = eid
        self.render_state.selected_vertex_id = None
        self._sync_inspector()
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_canvas_set_source(self, vid: int) -> None:
        self.render_state.source_id = vid
        self._updating_ui = True
        try:
            self._sync_st_dropdowns()
        finally:
            self._updating_ui = False
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_canvas_set_target(self, vid: int) -> None:
        self.render_state.target_id = vid
        self._updating_ui = True
        try:
            self._sync_st_dropdowns()
        finally:
            self._updating_ui = False
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_canvas_delete_vertex(self, vid: int) -> None:
        self.graph.remove_vertex(vid)
        if self.render_state.selected_vertex_id == vid:
            self.render_state.selected_vertex_id = None
        if self.render_state.source_id == vid:
            self.render_state.source_id = None
        if self.render_state.target_id == vid:
            self.render_state.target_id = None
        self._updating_ui = True
        try:
            self._sync_st_dropdowns()
        finally:
            self._updating_ui = False
        self._sync_inspector()
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_canvas_delete_edge(self, eid: int) -> None:
        self.graph.remove_edge(eid)
        if self.render_state.selected_edge_id == eid:
            self.render_state.selected_edge_id = None
        self._sync_inspector()
        self._run_current_algorithm(jump_to_end=True)
        self._run_compare()

    def _on_rename_selected_vertex(self, _btn: Gtk.Button) -> None:
        vid = self.render_state.selected_vertex_id
        if vid is None:
            return
        self.graph.rename_vertex(vid, self.v_label_entry.get_text())
        self._updating_ui = True
        try:
            self._sync_st_dropdowns()
        finally:
            self._updating_ui = False
        self.canvas.queue_draw()

    def _on_sel_v_set_s(self, _btn: Gtk.Button) -> None:
        if self.render_state.selected_vertex_id is not None:
            self._on_canvas_set_source(self.render_state.selected_vertex_id)

    def _on_sel_v_set_t(self, _btn: Gtk.Button) -> None:
        if self.render_state.selected_vertex_id is not None:
            self._on_canvas_set_target(self.render_state.selected_vertex_id)

    def _on_sel_v_delete(self, _btn: Gtk.Button) -> None:
        if self.render_state.selected_vertex_id is not None:
            self._on_canvas_delete_vertex(self.render_state.selected_vertex_id)

    def _on_sel_edge_edited(self, *_args: Any) -> None:
        if self._updating_ui:
            return
        eid = self.render_state.selected_edge_id
        if eid is None:
            return
        w = int(self.e_weight_spin.get_value())
        cap = int(self.e_cap_spin.get_value())
        d = self.e_dir_switch.get_active()
        if self.graph.update_edge(eid, w, cap, d):
            self._sync_inspector()
            self._run_current_algorithm(jump_to_end=True)
            self._run_compare()

    def _on_sel_edge_reverse(self, _btn: Gtk.Button) -> None:
        eid = self.render_state.selected_edge_id
        if eid is not None and self.graph.reverse_edge(eid):
            self._sync_inspector()
            self._run_current_algorithm(jump_to_end=True)
            self._run_compare()

    def _on_sel_edge_delete(self, _btn: Gtk.Button) -> None:
        if self.render_state.selected_edge_id is not None:
            self._on_canvas_delete_edge(self.render_state.selected_edge_id)


class GraphAlgoStudioApp(Adw.Application):
    def __init__(self) -> None:
        super().__init__(application_id="com.ktrqd.GraphAlgoStudio")
        self.win: GraphAlgoWindow | None = None
        self._dark_provider: Gtk.CssProvider | None = None

    def set_dark_theme(self, dark: bool) -> None:
        Adw.StyleManager.get_default().set_color_scheme(
            Adw.ColorScheme.FORCE_DARK if dark else Adw.ColorScheme.FORCE_LIGHT
        )
        display = Gdk.Display.get_default()
        if display is None or self._dark_provider is None:
            return
        if dark:
            self._dark_provider.load_from_data(DARK_OVERRIDE_CSS.encode("utf-8"))
        else:
            self._dark_provider.load_from_data(b"")

    def do_startup(self) -> None:
        Adw.Application.do_startup(self)
        display = Gdk.Display.get_default()
        if display is not None:
            base_provider = Gtk.CssProvider()
            base_provider.load_from_data(APP_CSS.encode("utf-8"))
            Gtk.StyleContext.add_provider_for_display(
                display,
                base_provider,
                Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION,
            )
            self._dark_provider = Gtk.CssProvider()
            Gtk.StyleContext.add_provider_for_display(
                display,
                self._dark_provider,
                Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION + 1,
            )

    def do_activate(self) -> None:
        if self.win is None:
            self.win = GraphAlgoWindow(self, self)
        self.win.present()


def main() -> int:
    app = GraphAlgoStudioApp()
    return app.run(sys.argv)


if __name__ == "__main__":
    raise SystemExit(main())
