#!/usr/bin/env python3
"""Headless GTK4/BroadWay screenshot capture of the real GraphAlgoStudio Linux window."""

from __future__ import annotations

import os
import subprocess
import sys
import time
import traceback
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
LINUX_DIR = REPO_ROOT / "desktop" / "linux"
OUT_DIR = REPO_ROOT / "report" / "Images"


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    broadway = subprocess.Popen(
        ["gtk4-broadwayd", ":57"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(0.5)

    try:
        os.environ["GDK_BACKEND"] = "broadway"
        os.environ["BROADWAY_DISPLAY"] = ":57"
        sys.path.insert(0, str(LINUX_DIR))

        import gi

        gi.require_version("Gtk", "4.0")
        gi.require_version("Adw", "1")
        from gi.repository import Adw, Gio, GLib, Graphene, Gsk, Gtk

        import app as studio_app
        from presets import PRESET_NAMES
        from rust_bridge import (
            ALGO_ASTAR,
            ALGO_BELLMAN_FORD,
            ALGO_DIJKSTRA,
            ALGO_FORD_FULKERSON,
            MAX_FLOW_ALGOS,
            SHORTEST_PATH_ALGOS,
        )

        class CaptureApp(studio_app.GraphAlgoStudioApp):
            def __init__(self) -> None:
                Adw.Application.__init__(
                    self,
                    application_id="com.ktrqd.GraphAlgoStudio.Capture",
                    flags=Gio.ApplicationFlags.NON_UNIQUE,
                )
                self.win = None
                self._dark_provider = None
                self.rc = 0

        app = CaptureApp()

        def try_snap_window(win: studio_app.GraphAlgoWindow, filename: str) -> bool:
            ctx = GLib.MainContext.default()
            for _ in range(30):
                if not ctx.pending():
                    break
                ctx.iteration(False)

            for target in (win.view_stack, win.view_stack.get_visible_child()):
                if target is None:
                    continue
                paintable = Gtk.WidgetPaintable.new(target)
                iw = paintable.get_intrinsic_width()
                ih = paintable.get_intrinsic_height()
                if iw <= 1 or ih <= 1:
                    continue
                sn = Gtk.Snapshot.new()
                paintable.snapshot(sn, float(iw), float(ih))
                node = sn.to_node()
                if node is not None:
                    renderer = Gsk.CairoRenderer.new()
                    renderer.realize(None)
                    rect = Graphene.Rect().init(0.0, 0.0, float(iw), float(ih))
                    tex = renderer.render_texture(node, rect)
                    out_path = OUT_DIR / filename
                    tex.save_to_png(str(out_path))
                    renderer.unrealize()
                    print(f"Saved {out_path.name} ({tex.get_width()}x{tex.get_height()})", flush=True)
                    return True
            return False

        def set_custom_state(win: studio_app.GraphAlgoWindow, preset_name: str, cat: int, algo_code: int) -> None:
            win.view_stack.set_visible_child_name("custom_graph")
            idx = PRESET_NAMES.index(preset_name)
            win.preset_dd.set_selected(idx)
            win._load_named_preset(preset_name)
            if cat == 1:
                win.cat_mf_btn.set_active(True)
                win._populate_algo_dropdown(MAX_FLOW_ALGOS, algo_code)
            else:
                win.cat_sp_btn.set_active(True)
                win._populate_algo_dropdown(SHORTEST_PATH_ALGOS, algo_code)
            win.algo_code = algo_code
            win._run_current_algorithm(jump_to_end=True)
            win._run_compare()

        def on_activate(a: CaptureApp) -> None:
            a.win = studio_app.GraphAlgoWindow(a, a)
            win = a.win
            win.set_default_size(1440, 880)
            win.present()

            # Safety timeout so script never hangs
            GLib.timeout_add(20000, lambda: (setattr(a, "rc", 1), a.quit(), False)[-1])

            steps = [
                ("gui_01_telecom_ospf_dijkstra.png", lambda: set_custom_state(win, "Mạng lõi IP/OSPF & MPLS-TE (12 router)", 0, ALGO_DIJKSTRA)),
                ("gui_02_telecom_maxflow_mincut.png", lambda: set_custom_state(win, "Mạng lõi IP/OSPF & MPLS-TE (12 router)", 1, ALGO_FORD_FULKERSON)),
                ("gui_03_astar_vs_dijkstra.png", lambda: set_custom_state(win, "So sánh A* và Dijkstra (9 đỉnh)", 0, ALGO_ASTAR)),
                ("gui_04_optical_edfa_neg.png", lambda: set_custom_state(win, "Tuyến quang EDFA trọng số âm (10 nút)", 0, ALGO_BELLMAN_FORD)),
                (
                    "gui_05_osm_real_map.png",
                    lambda: (
                        win.view_stack.set_visible_child_name("real_map"),
                        win._run_real_map_route(),
                        win._run_real_map_compare(),
                        win.map_canvas.fit_route(),
                    ),
                ),
            ]
            state = {"idx": 0, "tries": 0}

            def tick() -> bool:
                try:
                    w = win.get_width()
                    if w <= 10:
                        state["tries"] += 1
                        if state["tries"] > 30:
                            raise RuntimeError("Window never allocated width under broadway")
                        return True

                    idx = state["idx"]
                    if idx >= len(steps):
                        a.quit()
                        return False

                    fname, setup_fn = steps[idx]
                    setup_fn()

                    snap_tries = {"n": 0}

                    def do_snap() -> bool:
                        try:
                            if not try_snap_window(win, fname):
                                snap_tries["n"] += 1
                                if snap_tries["n"] < 20:
                                    return True
                                raise RuntimeError(f"Empty snapshot node after retries for {fname}")
                            state["idx"] += 1
                            if state["idx"] >= len(steps):
                                a.quit()
                            else:
                                GLib.timeout_add(150, tick)
                        except Exception:
                            traceback.print_exc()
                            a.rc = 1
                            a.quit()
                        return False

                    GLib.timeout_add(450, do_snap)
                    return False
                except Exception:
                    traceback.print_exc()
                    a.rc = 1
                    a.quit()
                    return False

            GLib.timeout_add(300, tick)

        app.connect("activate", on_activate)
        code = app.run([])
        return app.rc or code
    finally:
        broadway.terminate()
        broadway.wait(timeout=5)


if __name__ == "__main__":
    raise SystemExit(main())
