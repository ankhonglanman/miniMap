//! Direct JNI bindings for `com.ktrqd.nav.RustNavBridge`.

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use jni::objects::{JByteArray, JClass, JString};
use jni::sys::{jdouble, jfloat, jint, jlong, jstring};
use jni::JNIEnv;

use nav_core::gps::GpsFix;
use nav_core::graph::CsrGraph;
use nav_core::routing::{
    astar, bidirectional_astar, dijkstra, BiSearchScratch, SearchScratch, WeightMetric,
};
use nav_core::session::NavSession;
use nav_core::spatial::SpatialGrid;

struct EngineState {
    graph: Arc<CsrGraph>,
    grid: Arc<SpatialGrid>,
    scratch_single: Mutex<SearchScratch>,
    scratch_bi: Mutex<BiSearchScratch>,
}

struct SessionState {
    session: Mutex<NavSession>,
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

fn to_jstring(env: &mut JNIEnv, s: &str) -> jstring {
    match env.new_string(s) {
        Ok(js) => js.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeLoadBytes(
    env: JNIEnv,
    _class: JClass,
    data: JByteArray,
) -> jlong {
    let res = catch_unwind(AssertUnwindSafe(|| {
        let bytes = env.convert_byte_array(&data).ok()?;
        let graph = Arc::new(CsrGraph::from_bytes(&bytes).ok()?);
        let grid = Arc::new(SpatialGrid::build(&graph));
        let mut scratch_single = SearchScratch::for_graph(&graph);
        let mut scratch_bi = BiSearchScratch::for_graph(&graph);
        // Pre-touch scratch memory so first route query has 0 page faults / 0 allocations
        scratch_single.path_buf.reserve(512);
        scratch_bi.path_buf.reserve(512);
        if graph.node_count > 1 {
            let _ = bidirectional_astar(&graph, &mut scratch_bi, 0, graph.node_count - 1, WeightMetric::RoadDistanceDm);
            let _ = astar(&graph, &mut scratch_single, 0, graph.node_count - 1, WeightMetric::RoadDistanceDm);
        }
        let boxed = Box::new(EngineState {
            graph,
            grid,
            scratch_single: Mutex::new(scratch_single),
            scratch_bi: Mutex::new(scratch_bi),
        });
        Some(Box::into_raw(boxed) as jlong)
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeGetStats(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
) -> jstring {
    if handle == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*(handle as *const EngineState) };
        let json = format!(
            "{{\"nodes\":{},\"edges\":{},\"pois\":{},\"streets\":{}}}",
            engine.graph.node_count,
            engine.graph.edge_count,
            engine.graph.pois.len(),
            engine.graph.street_names.len()
        );
        to_jstring(&mut env, &json)
    }));
    res.unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeGetAllPois(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
) -> jstring {
    if handle == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*(handle as *const EngineState) };
        let mut json = String::from("{\"type\":\"FeatureCollection\",\"features\":[");
        for (i, poi) in engine.graph.pois.iter().enumerate() {
            if i > 0 {
                json.push(',');
            }
            let lat = poi.lat_e7 as f64 * 1e-7;
            let lon = poi.lon_e7 as f64 * 1e-7;
            json.push_str(&format!(
                "{{\"type\":\"Feature\",\"geometry\":{{\"type\":\"Point\",\"coordinates\":[{lon:.7},{lat:.7}]}},\"properties\":{{\"id\":{},\"name\":{},\"short_name\":{},\"category\":{},\"category_vi\":{}}}}}",
                escape_json(&poi.id),
                escape_json(&poi.name),
                escape_json(&poi.short_name),
                escape_json(&poi.category),
                escape_json(&poi.category_vi)
            ));
        }
        json.push_str("]}");
        to_jstring(&mut env, &json)
    }));
    res.unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeSearchPois(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
    query: JString,
    limit: jint,
) -> jstring {
    if handle == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*(handle as *const EngineState) };
        let q: String = env.get_string(&query).map(|s| s.into()).unwrap_or_default();
        let hits = engine.graph.search_pois(&q, limit.max(1) as usize);
        let mut json = String::from("[");
        for (i, poi) in hits.iter().enumerate() {
            if i > 0 {
                json.push(',');
            }
            let lat = poi.lat_e7 as f64 * 1e-7;
            let lon = poi.lon_e7 as f64 * 1e-7;
            json.push_str(&format!(
                "{{\"id\":{},\"name\":{},\"short_name\":{},\"category\":{},\"category_vi\":{},\"lat\":{lat:.7},\"lon\":{lon:.7}}}",
                escape_json(&poi.id),
                escape_json(&poi.name),
                escape_json(&poi.short_name),
                escape_json(&poi.category),
                escape_json(&poi.category_vi)
            ));
        }
        json.push(']');
        to_jstring(&mut env, &json)
    }));
    res.unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeRoutePois(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
    start_id: JString,
    goal_id: JString,
    weight_code: jint,
    algo_code: jint,
) -> jstring {
    if handle == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*(handle as *const EngineState) };
        let start_s: String = env.get_string(&start_id).ok()?.into();
        let goal_s: String = env.get_string(&goal_id).ok()?.into();
        let metric = WeightMetric::from_code(weight_code)?;
        let start_poi = engine.graph.find_poi(&start_s)?;
        let goal_poi = engine.graph.find_poi(&goal_s)?;

        let mut runtime_us = 0.0_f64;
        let (stats, path): (_, Vec<u32>) = match algo_code {
            0 => {
                let mut sc = engine.scratch_single.lock().ok()?;
                let t0 = Instant::now();
                let st = dijkstra(
                    &engine.graph,
                    &mut sc,
                    start_poi.node_idx,
                    goal_poi.node_idx,
                    metric,
                )?;
                runtime_us = t0.elapsed().as_secs_f64() * 1e6;
                (st, sc.path_buf.clone())
            }
            1 => {
                let mut sc = engine.scratch_single.lock().ok()?;
                let t0 = Instant::now();
                let st = astar(
                    &engine.graph,
                    &mut sc,
                    start_poi.node_idx,
                    goal_poi.node_idx,
                    metric,
                )?;
                runtime_us = t0.elapsed().as_secs_f64() * 1e6;
                (st, sc.path_buf.clone())
            }
            2 => {
                let mut sc = engine.scratch_bi.lock().ok()?;
                let t0 = Instant::now();
                let st = bidirectional_astar(
                    &engine.graph,
                    &mut sc,
                    start_poi.node_idx,
                    goal_poi.node_idx,
                    metric,
                )?;
                runtime_us = t0.elapsed().as_secs_f64() * 1e6;
                (st, sc.path_buf.clone())
            }
            _ => return None,
        };

        let algo_name = match algo_code {
            0 => "Dijkstra",
            1 => "A*",
            _ => "Bidirectional A*",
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
            "{{\"found\":true,\"algorithm\":{},\"weight\":{},\"road_distance_m\":{:.1},\"road_duration_s\":{:.1},\"expanded_nodes\":{},\"runtime_us\":{:.1},\"node_count\":{},\"coordinates\":{coords}}}",
            escape_json(algo_name),
            escape_json(metric.as_str()),
            stats.total_dist_dm as f64 / 10.0,
            stats.total_dur_ds as f64 / 10.0,
            stats.expanded_nodes,
            runtime_us,
            path.len()
        );
        Some(to_jstring(&mut env, &json))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeCreateSession(
    mut env: JNIEnv,
    _class: JClass,
    handle: jlong,
    goal_id: JString,
    weight_code: jint,
) -> jlong {
    if handle == 0 {
        return 0;
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let engine = unsafe { &*(handle as *const EngineState) };
        let goal_s: String = env.get_string(&goal_id).ok()?.into();
        let metric = WeightMetric::from_code(weight_code)?;
        let session = NavSession::new(
            Arc::clone(&engine.graph),
            Arc::clone(&engine.grid),
            &goal_s,
            metric,
        )
        .ok()?;
        let boxed = Box::new(SessionState {
            session: Mutex::new(session),
        });
        Some(Box::into_raw(boxed) as jlong)
    }));
    res.unwrap_or(None).unwrap_or(0)
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativePushGps(
    mut env: JNIEnv,
    _class: JClass,
    session: jlong,
    lat: jdouble,
    lon: jdouble,
    accuracy_m: jfloat,
    speed_mps: jfloat,
    bearing_deg: jfloat,
    timestamp_ms: jlong,
) -> jstring {
    if session == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*(session as *const SessionState) };
        let mut guard = wrapper.session.lock().ok()?;
        let t0 = Instant::now();
        let upd = guard.push_gps_fix(GpsFix {
            lat,
            lon,
            accuracy_m,
            speed_mps,
            bearing_deg,
            timestamp_ms,
        });
        let compute_us = t0.elapsed().as_secs_f64() * 1e6;
        let json = format!(
            "{{\"snapped_lat\":{:.7},\"snapped_lon\":{:.7},\"snapped_bearing_deg\":{:.1},\"remaining_distance_m\":{},\"remaining_duration_s\":{},\"distance_to_next_turn_m\":{},\"next_instruction\":{},\"is_off_route\":{},\"rerouted\":{},\"route_revision\":{},\"arrived\":{},\"compute_us\":{:.1}}}",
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
            upd.arrived,
            compute_us
        );
        Some(to_jstring(&mut env, &json))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeGetRouteGeoJson(
    mut env: JNIEnv,
    _class: JClass,
    session: jlong,
) -> jstring {
    if session == 0 {
        return ptr::null_mut();
    }
    let res = catch_unwind(AssertUnwindSafe(|| {
        let wrapper = unsafe { &*(session as *const SessionState) };
        let guard = wrapper.session.lock().ok()?;
        Some(to_jstring(&mut env, &guard.route_geojson()))
    }));
    res.unwrap_or(None).unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeFreeSession(
    _env: JNIEnv,
    _class: JClass,
    session: jlong,
) {
    if session != 0 {
        unsafe {
            drop(Box::from_raw(session as *mut SessionState));
        }
    }
}

#[no_mangle]
pub extern "system" fn Java_com_ktrqd_nav_RustNavBridge_nativeFreeEngine(
    _env: JNIEnv,
    _class: JClass,
    handle: jlong,
) {
    if handle != 0 {
        unsafe {
            drop(Box::from_raw(handle as *mut EngineState));
        }
    }
}
