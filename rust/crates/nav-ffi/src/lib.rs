//! Zero-dependency C-ABI FFI surface for Android, Flutter, and iOS.

use std::ffi::{CStr, CString};
use std::os::raw::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;
use std::sync::{Arc, Mutex};

use nav_core::algo_demo::DemoGraph;
use nav_core::gps::GpsFix;
use nav_core::graph::CsrGraph;
use nav_core::routing::{
    astar, bidirectional_astar, dijkstra, BiSearchScratch, SearchScratch, WeightMetric,
};
use nav_core::session::NavSession;
use nav_core::spatial::SpatialGrid;

pub struct NavEngineHandle {
    graph: Arc<CsrGraph>,
    grid: Arc<SpatialGrid>,
}

pub struct NavSessionHandle {
    session: Mutex<NavSession>,
}

pub struct DemoGraphHandle {
    graph: Mutex<DemoGraph>,
}

fn cstr_to_str<'a>(ptr: *const c_char) -> Option<&'a str> {
    if ptr.is_null() {
        return None;
    }
    unsafe { CStr::from_ptr(ptr) }.to_str().ok()
}

fn into_c_string(s: String) -> *mut c_char {
    match CString::new(s) {
        Ok(cs) => cs.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

#[no_mangle]
pub extern "C" fn nav_engine_load_file(path_utf8: *const c_char) -> *mut NavEngineHandle {
    let res = catch_unwind(|| {
        let path = cstr_to_str(path_utf8)?;
        let graph = Arc::new(CsrGraph::from_file(path).ok()?);
        let grid = Arc::new(SpatialGrid::build(&graph));
        Some(Box::into_raw(Box::new(NavEngineHandle { graph, grid })))
    });
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_engine_load_bytes(data: *const u8, len: usize) -> *mut NavEngineHandle {
    if data.is_null() || len == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(|| {
        let bytes = unsafe { slice::from_raw_parts(data, len) };
        let graph = Arc::new(CsrGraph::from_bytes(bytes).ok()?);
        let grid = Arc::new(SpatialGrid::build(&graph));
        Some(Box::into_raw(Box::new(NavEngineHandle { graph, grid })))
    });
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_engine_free(handle: *mut NavEngineHandle) {
    if !handle.is_null() {
        unsafe {
            drop(Box::from_raw(handle));
        }
    }
}

#[no_mangle]
pub extern "C" fn nav_engine_search_pois_json(
    handle: *const NavEngineHandle,
    query_utf8: *const c_char,
    limit: u32,
) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*handle };
        let query = cstr_to_str(query_utf8).unwrap_or("");
        let hits = engine.graph.search_pois(query, limit as usize);
        let mut json = String::from("[");
        for (i, poi) in hits.iter().enumerate() {
            if i > 0 {
                json.push(',');
            }
            json.push_str(&format!(
                "{{\"id\":{},\"name\":{},\"short_name\":{},\"category\":{},\"category_vi\":{},\"lat\":{:.7},\"lon\":{:.7}}}",
                escape_json(&poi.id),
                escape_json(&poi.name),
                escape_json(&poi.short_name),
                escape_json(&poi.category),
                escape_json(&poi.category_vi),
                poi.lat_e7 as f64 * 1e-7,
                poi.lon_e7 as f64 * 1e-7
            ));
        }
        json.push(']');
        into_c_string(json)
    }));
    res.unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_engine_route_pois_json(
    handle: *const NavEngineHandle,
    start_poi_utf8: *const c_char,
    goal_poi_utf8: *const c_char,
    weight_code: i32,
    algo_code: i32,
) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*handle };
        let start_id = cstr_to_str(start_poi_utf8)?;
        let goal_id = cstr_to_str(goal_poi_utf8)?;
        let metric = WeightMetric::from_code(weight_code)?;
        let start_poi = engine.graph.find_poi(start_id)?;
        let goal_poi = engine.graph.find_poi(goal_id)?;

        let (stats, path): (_, Vec<u32>) = match algo_code {
            0 => {
                let mut scratch = SearchScratch::for_graph(&engine.graph);
                let st = dijkstra(&engine.graph, &mut scratch, start_poi.node_idx, goal_poi.node_idx, metric)?;
                (st, scratch.path_buf)
            }
            1 => {
                let mut scratch = SearchScratch::for_graph(&engine.graph);
                let st = astar(&engine.graph, &mut scratch, start_poi.node_idx, goal_poi.node_idx, metric)?;
                (st, scratch.path_buf)
            }
            2 => {
                let mut scratch = BiSearchScratch::for_graph(&engine.graph);
                let st = bidirectional_astar(&engine.graph, &mut scratch, start_poi.node_idx, goal_poi.node_idx, metric)?;
                (st, scratch.path_buf)
            }
            _ => return None,
        };

        let algo_name = match algo_code {
            0 => "dijkstra",
            1 => "astar",
            _ => "bidirectional_astar",
        };
        let mut coords = String::from("[");
        for (i, &nid) in path.iter().enumerate() {
            if i > 0 {
                coords.push(',');
            }
            let (lat, lon) = engine.graph.node_lat_lon(nid);
            coords.push_str(&format!("[{lon:.7},{lat:.7}]"));
        }
        coords.push(']');

        let json = format!(
            "{{\"found\":true,\"algorithm\":{},\"weight\":{},\"road_distance_m\":{:.1},\"road_duration_s\":{:.1},\"haversine_m\":{:.1},\"expanded_nodes\":{},\"node_count\":{},\"coordinates\":{coords}}}",
            escape_json(algo_name),
            escape_json(metric.as_str()),
            stats.total_dist_dm as f64 / 10.0,
            stats.total_dur_ds as f64 / 10.0,
            stats.total_hv_dm as f64 / 10.0,
            stats.expanded_nodes,
            path.len()
        );
        Some(into_c_string(json))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_session_create(
    handle: *const NavEngineHandle,
    goal_poi_utf8: *const c_char,
    weight_code: i32,
) -> *mut NavSessionHandle {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*handle };
        let goal_id = cstr_to_str(goal_poi_utf8)?;
        let metric = WeightMetric::from_code(weight_code)?;
        let session = NavSession::new(
            Arc::clone(&engine.graph),
            Arc::clone(&engine.grid),
            goal_id,
            metric,
        )
        .ok()?;
        Some(Box::into_raw(Box::new(NavSessionHandle {
            session: Mutex::new(session),
        })))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_session_push_gps_json(
    session: *mut NavSessionHandle,
    lat: f64,
    lon: f64,
    accuracy_m: f32,
    speed_mps: f32,
    bearing_deg: f32,
    timestamp_ms: i64,
) -> *mut c_char {
    if session.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*session };
        let mut guard = wrapper.session.lock().ok()?;
        let upd = guard.push_gps_fix(GpsFix {
            lat,
            lon,
            accuracy_m,
            speed_mps,
            bearing_deg,
            timestamp_ms,
        });
        let json = format!(
            "{{\"snapped_lat\":{:.7},\"snapped_lon\":{:.7},\"snapped_bearing_deg\":{:.1},\"remaining_distance_m\":{},\"remaining_duration_s\":{},\"distance_to_next_turn_m\":{},\"next_instruction\":{},\"is_off_route\":{},\"rerouted\":{},\"route_revision\":{},\"arrived\":{}}}",
            upd.snapped_lat,
            upd.snapped_lon,
            upd.snapped_bearing_deg,
            upd.remaining_distance_m,
            upd.remaining_duration_s,
            upd.distance_to_next_turn_m,
            escape_json(&upd.next_instruction),
            upd.is_off_route,
            upd.rerouted,
            upd.route_revision,
            upd.arrived
        );
        Some(into_c_string(json))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_session_get_route_geojson(session: *const NavSessionHandle) -> *mut c_char {
    if session.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*session };
        let guard = wrapper.session.lock().ok()?;
        Some(into_c_string(guard.route_geojson()))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn nav_session_free(session: *mut NavSessionHandle) {
    if !session.is_null() {
        unsafe {
            drop(Box::from_raw(session));
        }
    }
}

#[no_mangle]
pub extern "C" fn nav_string_free(ptr: *mut c_char) {
    if !ptr.is_null() {
        unsafe {
            drop(CString::from_raw(ptr));
        }
    }
}

// ============================================================================
// Interactive Graph Demo C-ABI (`DemoGraphHandle`)
// ============================================================================

#[no_mangle]
pub extern "C" fn demo_graph_new() -> *mut DemoGraphHandle {
    let res = catch_unwind(|| {
        Box::into_raw(Box::new(DemoGraphHandle {
            graph: Mutex::new(DemoGraph::new()),
        }))
    });
    res.unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn demo_graph_free(handle: *mut DemoGraphHandle) {
    if !handle.is_null() {
        unsafe {
            drop(Box::from_raw(handle));
        }
    }
}

#[no_mangle]
pub extern "C" fn demo_graph_clear(handle: *mut DemoGraphHandle) {
    if handle.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        if let Ok(mut g) = wrapper.graph.lock() {
            g.clear();
        }
    }));
}

#[no_mangle]
pub extern "C" fn demo_graph_add_vertex(
    handle: *mut DemoGraphHandle,
    label_utf8: *const c_char,
    x: f64,
    y: f64,
) -> u32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let label = cstr_to_str(label_utf8).unwrap_or("");
        let mut g = wrapper.graph.lock().ok()?;
        Some(g.add_vertex(label, x, y))
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_move_vertex(
    handle: *mut DemoGraphHandle,
    vertex_id: u32,
    x: f64,
    y: f64,
) -> i32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let mut g = wrapper.graph.lock().ok()?;
        Some(if g.move_vertex(vertex_id, x, y) { 1 } else { 0 })
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_rename_vertex(
    handle: *mut DemoGraphHandle,
    vertex_id: u32,
    label_utf8: *const c_char,
) -> i32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let label = cstr_to_str(label_utf8)?;
        let mut g = wrapper.graph.lock().ok()?;
        Some(if g.rename_vertex(vertex_id, label) { 1 } else { 0 })
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_remove_vertex(handle: *mut DemoGraphHandle, vertex_id: u32) -> i32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let mut g = wrapper.graph.lock().ok()?;
        Some(if g.remove_vertex(vertex_id) { 1 } else { 0 })
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_add_edge(
    handle: *mut DemoGraphHandle,
    u: u32,
    v: u32,
    weight: i64,
    capacity: i64,
    directed: i32,
) -> u32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let mut g = wrapper.graph.lock().ok()?;
        g.add_edge(u, v, weight, capacity, directed != 0)
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_update_edge(
    handle: *mut DemoGraphHandle,
    edge_id: u32,
    weight: i64,
    capacity: i64,
    directed: i32,
) -> i32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let mut g = wrapper.graph.lock().ok()?;
        Some(if g.update_edge(edge_id, weight, capacity, directed != 0) {
            1
        } else {
            0
        })
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_reverse_edge(handle: *mut DemoGraphHandle, edge_id: u32) -> i32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let mut g = wrapper.graph.lock().ok()?;
        Some(if g.reverse_edge(edge_id) { 1 } else { 0 })
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_remove_edge(handle: *mut DemoGraphHandle, edge_id: u32) -> i32 {
    if handle.is_null() {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let mut g = wrapper.graph.lock().ok()?;
        Some(if g.remove_edge(edge_id) { 1 } else { 0 })
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn demo_graph_run_algorithm_json(
    handle: *const DemoGraphHandle,
    algo_code: i32,
    source_id: u32,
    target_id: u32,
) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let g = wrapper.graph.lock().ok()?;
        Some(into_c_string(g.run_algorithm_json(algo_code, source_id, target_id)))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "C" fn demo_graph_compare_json(
    handle: *const DemoGraphHandle,
    category_code: i32,
    source_id: u32,
    target_id: u32,
) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*handle };
        let g = wrapper.graph.lock().ok()?;
        Some(into_c_string(g.compare_all_json(category_code, source_id, target_id)))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[cfg(test)]
mod tests {
    use super::*;
    use nav_core::graph::{fold_vietnamese_ascii, PoiRecord, FLAG_STREET_GRAPH};

    fn make_test_bytes() -> Vec<u8> {
        let pois = vec![
            PoiRecord {
                node_idx: 0,
                lat_e7: 108_912_435,
                lon_e7: 1_067_856_307,
                snap_distance_dm: 0,
                id: "phuc_dat_tower".into(),
                name: "Phúc Đạt Tower".into(),
                short_name: "Phúc Đạt Tower".into(),
                category: "residence".into(),
                category_vi: "Chung cư".into(),
                search_key: fold_vietnamese_ascii("phuc_dat_tower Phúc Đạt Tower"),
            },
            PoiRecord {
                node_idx: 2,
                lat_e7: 108_700_148,
                lon_e7: 1_068_033_328,
                snap_distance_dm: 0,
                id: "uit".into(),
                name: "Trường Đại học Công nghệ Thông tin".into(),
                short_name: "UIT".into(),
                category: "member_university".into(),
                category_vi: "ĐHQG".into(),
                search_key: fold_vietnamese_ascii("uit Trường Đại học Công nghệ Thông tin"),
            },
        ];
        let g = CsrGraph::from_parts(
            FLAG_STREET_GRAPH,
            10.892_f64.to_radians(),
            0.99,
            0.99,
            0.99,
            1.5,
            vec![108_912_435, 108_800_000, 108_700_148],
            vec![1_067_856_307, 1_067_940_000, 1_068_033_328],
            vec![108_912_435, 108_800_000, 108_700_148],
            vec![1_067_856_307, 1_067_940_000, 1_068_033_328],
            vec![0, 1, 3, 4],
            vec![1, 0, 2, 1],
            vec![15000, 15000, 15000, 15000],
            vec![1200, 1200, 1200, 1200],
            vec![15000, 15000, 15000, 15000],
            vec![1, 1, 2, 2],
            vec!["".into(), "Quốc lộ 1K".into(), "Đường Hàn Thuyên".into()],
            pois,
        )
        .unwrap();
        g.to_bytes()
    }

    #[test]
    fn ffi_end_to_end_smoke_test() {
        let bytes = make_test_bytes();
        let engine = nav_engine_load_bytes(bytes.as_ptr(), bytes.len());
        assert!(!engine.is_null());

        let q = CString::new("phuc dat").unwrap();
        let search_ptr = nav_engine_search_pois_json(engine, q.as_ptr(), 5);
        assert!(!search_ptr.is_null());
        let search_str = unsafe { CStr::from_ptr(search_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(search_ptr);
        assert!(search_str.contains("phuc_dat_tower"));

        let s = CString::new("phuc_dat_tower").unwrap();
        let g = CString::new("uit").unwrap();
        let route_ptr = nav_engine_route_pois_json(engine, s.as_ptr(), g.as_ptr(), 0, 2);
        assert!(!route_ptr.is_null());
        let route_str = unsafe { CStr::from_ptr(route_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(route_ptr);
        assert!(route_str.contains("\"found\":true"));
        assert!(route_str.contains("3000.0"));

        let sess = nav_session_create(engine, g.as_ptr(), 0);
        assert!(!sess.is_null());
        let gps_ptr = nav_session_push_gps_json(sess, 10.8912435, 106.7856307, 5.0, 8.0, 140.0, 1000);
        assert!(!gps_ptr.is_null());
        let gps_str = unsafe { CStr::from_ptr(gps_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(gps_ptr);
        assert!(gps_str.contains("\"route_revision\":1"));

        let gj_ptr = nav_session_get_route_geojson(sess);
        assert!(!gj_ptr.is_null());
        nav_string_free(gj_ptr);

        nav_session_free(sess);
        nav_engine_free(engine);
    }

    #[test]
    fn ffi_demo_graph_routing_and_max_flow() {
        let g = demo_graph_new();
        assert!(!g.is_null());

        let ls = CString::new("S").unwrap();
        let la = CString::new("A").unwrap();
        let lb = CString::new("B").unwrap();
        let lt = CString::new("T").unwrap();

        let s = demo_graph_add_vertex(g, ls.as_ptr(), 100.0, 200.0);
        let a = demo_graph_add_vertex(g, la.as_ptr(), 300.0, 100.0);
        let b = demo_graph_add_vertex(g, lb.as_ptr(), 300.0, 300.0);
        let t = demo_graph_add_vertex(g, lt.as_ptr(), 500.0, 200.0);

        let e1 = demo_graph_add_edge(g, s, a, 4, 10, 1);
        let e2 = demo_graph_add_edge(g, a, t, 3, 5, 1);
        let e3 = demo_graph_add_edge(g, s, b, 2, 8, 1);
        let e4 = demo_graph_add_edge(g, b, t, 10, 7, 1);
        assert!(e1 > 0 && e2 > 0 && e3 > 0 && e4 > 0);

        // Shortest path S -> A -> T = 7
        let sp_ptr = demo_graph_run_algorithm_json(g, 2, s, t);
        let sp_str = unsafe { CStr::from_ptr(sp_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(sp_ptr);
        assert!(sp_str.contains("\"total_cost\":7"));

        // Max flow S -> T = 5 + 7 = 12
        let mf_ptr = demo_graph_run_algorithm_json(g, 11, s, t);
        let mf_str = unsafe { CStr::from_ptr(mf_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(mf_ptr);
        assert!(mf_str.contains("\"max_flow\":12"));
        assert!(mf_str.contains("\"min_cut_verified\":true"));

        // Compare all shortest path and max flow
        let cmp_sp_ptr = demo_graph_compare_json(g, 0, s, t);
        let cmp_sp = unsafe { CStr::from_ptr(cmp_sp_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(cmp_sp_ptr);
        assert!(cmp_sp.contains("\"all_optimal_match\":true"));

        let cmp_mf_ptr = demo_graph_compare_json(g, 1, s, t);
        let cmp_mf = unsafe { CStr::from_ptr(cmp_mf_ptr) }.to_str().unwrap().to_owned();
        nav_string_free(cmp_mf_ptr);
        assert!(cmp_mf.contains("\"all_optimal_match\":true"));

        demo_graph_free(g);
    }
}
