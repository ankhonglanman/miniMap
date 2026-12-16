//! CLI compiler converting poi54 or OSM street-network JSON into `.navbin` CSR binaries.

use std::collections::HashMap;
use std::env;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use nav_core::graph::{
    fold_vietnamese_ascii, CsrGraph, PoiRecord, FLAG_POI54_GRAPH, FLAG_STREET_GRAPH,
    WGS84_MIN_RADIUS_M,
};
use serde::Deserialize;

#[derive(Deserialize)]
struct Poi54GraphJson {
    nodes: Vec<Poi54Node>,
    sparse_graph: Poi54Sparse,
}

#[derive(Deserialize)]
struct Poi54Node {
    index: usize,
    id: String,
    name: String,
    short_name: String,
    category: String,
    category_vi: String,
    latitude: f64,
    longitude: f64,
    snapped_latitude: f64,
    snapped_longitude: f64,
    snap_distance_m: f64,
}

#[derive(Deserialize)]
struct Poi54Sparse {
    edges: Vec<Poi54Edge>,
}

#[derive(Deserialize)]
struct Poi54Edge {
    source_idx: u32,
    target_idx: u32,
    haversine_m: f64,
    road_distance_m: f64,
    road_duration_s: f64,
}

#[derive(Deserialize)]
struct OsmRoadsJson {
    nodes: Vec<OsmRoadNode>,
    edges: Vec<OsmRoadEdge>,
    pois: Vec<OsmRoadPoi>,
}

#[derive(Deserialize)]
struct OsmRoadNode {
    lat: f64,
    lon: f64,
}

#[derive(Deserialize)]
struct OsmRoadEdge {
    u: u32,
    v: u32,
    dist_m: f64,
    dur_s: f64,
    hv_m: f64,
    name: String,
}

#[derive(Deserialize)]
struct OsmRoadPoi {
    node_idx: u32,
    snap_distance_m: f64,
    id: String,
    name: String,
    short_name: String,
    category: String,
    category_vi: String,
    latitude: f64,
    longitude: f64,
}

#[inline]
fn to_e7(deg: f64) -> i32 {
    (deg * 1e7).round() as i32
}

#[inline]
fn to_deci(val: f64, min_positive: bool) -> u32 {
    let raw = (val * 10.0).round() as i64;
    if min_positive {
        raw.max(1) as u32
    } else {
        raw.max(0) as u32
    }
}

fn compute_scales(
    max_abs_lat_rad: f64,
    lat_e7: &[i32],
    lon_e7: &[i32],
    snapped_lat_e7: &[i32],
    snapped_lon_e7: &[i32],
    fwd_offsets: &[u32],
    fwd_targets: &[u32],
    fwd_dist_dm: &[u32],
    fwd_dur_ds: &[u32],
    fwd_hv_dm: &[u32],
) -> (f64, f64, f64, f64) {
    let ky_dm = WGS84_MIN_RADIUS_M * (PI / 180.0) * 1e-7 * 10.0;
    let kx_dm = ky_dm * max_abs_lat_rad.cos();

    let mut min_dist_ratio = f64::INFINITY;
    let mut min_hv_ratio = f64::INFINITY;
    let mut max_speed_dm_per_ds = 0.0_f64;

    let n = lat_e7.len();
    for u in 0..n {
        let e_start = fwd_offsets[u] as usize;
        let e_end = fwd_offsets[u + 1] as usize;
        for e in e_start..e_end {
            let v = fwd_targets[e] as usize;
            let dy_s = (snapped_lat_e7[u] - snapped_lat_e7[v]) as f64 * ky_dm;
            let dx_s = (snapped_lon_e7[u] - snapped_lon_e7[v]) as f64 * kx_dm;
            let flat_s_dm = (dx_s * dx_s + dy_s * dy_s).sqrt();

            if flat_s_dm > 0.0 {
                let d_dm = fwd_dist_dm[e] as f64;
                if d_dm == 0.0 {
                    min_dist_ratio = 0.0;
                } else {
                    min_dist_ratio = min_dist_ratio.min(d_dm / flat_s_dm);
                }

                let dur_ds = fwd_dur_ds[e] as f64;
                if dur_ds > 0.0 {
                    max_speed_dm_per_ds = max_speed_dm_per_ds.max(flat_s_dm / dur_ds);
                }
            }

            let dy_r = (lat_e7[u] - lat_e7[v]) as f64 * ky_dm;
            let dx_r = (lon_e7[u] - lon_e7[v]) as f64 * kx_dm;
            let flat_r_dm = (dx_r * dx_r + dy_r * dy_r).sqrt();
            if flat_r_dm > 0.0 {
                let hv_dm = fwd_hv_dm[e] as f64;
                if hv_dm == 0.0 {
                    min_hv_ratio = 0.0;
                } else {
                    min_hv_ratio = min_hv_ratio.min(hv_dm / flat_r_dm);
                }
            }
        }
    }

    let max_speed = if max_speed_dm_per_ds > 0.0 {
        max_speed_dm_per_ds * 1.01
    } else {
        1.5
    };

    let mut min_dur_ratio = f64::INFINITY;
    for u in 0..n {
        let e_start = fwd_offsets[u] as usize;
        let e_end = fwd_offsets[u + 1] as usize;
        for e in e_start..e_end {
            let v = fwd_targets[e] as usize;
            let dy_s = (snapped_lat_e7[u] - snapped_lat_e7[v]) as f64 * ky_dm;
            let dx_s = (snapped_lon_e7[u] - snapped_lon_e7[v]) as f64 * kx_dm;
            let flat_ds = (dx_s * dx_s + dy_s * dy_s).sqrt() / max_speed;
            if flat_ds > 0.0 {
                let dur_ds = fwd_dur_ds[e] as f64;
                if dur_ds == 0.0 {
                    min_dur_ratio = 0.0;
                } else {
                    min_dur_ratio = min_dur_ratio.min(dur_ds / flat_ds);
                }
            }
        }
    }

    let dist_scale = if min_dist_ratio.is_finite() {
        (min_dist_ratio * 0.995).clamp(0.0, 0.999)
    } else {
        0.995
    };
    let dur_scale = if min_dur_ratio.is_finite() {
        (min_dur_ratio * 0.995).clamp(0.0, 0.999)
    } else {
        0.995
    };
    let hv_scale = if min_hv_ratio.is_finite() {
        (min_hv_ratio * 0.995).clamp(0.0, 0.999)
    } else {
        0.995
    };

    (dist_scale, dur_scale, hv_scale, max_speed)
}

fn compile_poi54(input_path: &Path, output_path: &Path) {
    let raw = fs::read_to_string(input_path).expect("failed to read poi54 graph JSON");
    let parsed: Poi54GraphJson = serde_json::from_str(&raw).expect("failed to parse poi54 JSON");

    let n = parsed.nodes.len();
    let mut nodes_sorted = parsed.nodes;
    nodes_sorted.sort_by_key(|nd| nd.index);

    let mut lat_e7 = Vec::with_capacity(n);
    let mut lon_e7 = Vec::with_capacity(n);
    let mut snapped_lat_e7 = Vec::with_capacity(n);
    let mut snapped_lon_e7 = Vec::with_capacity(n);
    let mut max_abs_lat = 0.0_f64;
    let mut pois = Vec::with_capacity(n);

    for (idx, nd) in nodes_sorted.iter().enumerate() {
        assert_eq!(nd.index, idx);
        max_abs_lat = max_abs_lat.max(nd.latitude.abs()).max(nd.snapped_latitude.abs());
        lat_e7.push(to_e7(nd.latitude));
        lon_e7.push(to_e7(nd.longitude));
        snapped_lat_e7.push(to_e7(nd.snapped_latitude));
        snapped_lon_e7.push(to_e7(nd.snapped_longitude));
        let search_key = format!(
            "{} {} {}",
            fold_vietnamese_ascii(&nd.id),
            fold_vietnamese_ascii(&nd.short_name),
            fold_vietnamese_ascii(&nd.name)
        );
        pois.push(PoiRecord {
            node_idx: idx as u32,
            lat_e7: to_e7(nd.latitude),
            lon_e7: to_e7(nd.longitude),
            snap_distance_dm: to_deci(nd.snap_distance_m, false),
            id: nd.id.clone(),
            name: nd.name.clone(),
            short_name: nd.short_name.clone(),
            category: nd.category.clone(),
            category_vi: nd.category_vi.clone(),
            search_key,
        });
    }

    let mut edges = parsed.sparse_graph.edges;
    edges.sort_by_key(|e| (e.source_idx, e.target_idx));

    let mut fwd_offsets = vec![0_u32; n + 1];
    for e in &edges {
        fwd_offsets[e.source_idx as usize + 1] += 1;
    }
    for i in 0..n {
        fwd_offsets[i + 1] += fwd_offsets[i];
    }

    let mut fwd_targets = Vec::with_capacity(edges.len());
    let mut fwd_dist_dm = Vec::with_capacity(edges.len());
    let mut fwd_dur_ds = Vec::with_capacity(edges.len());
    let mut fwd_hv_dm = Vec::with_capacity(edges.len());
    let fwd_name_id = vec![0_u16; edges.len()];

    for e in &edges {
        fwd_targets.push(e.target_idx);
        fwd_dist_dm.push(to_deci(e.road_distance_m, false));
        fwd_dur_ds.push(to_deci(e.road_duration_s, false));
        fwd_hv_dm.push(to_deci(e.haversine_m, false));
    }

    let max_abs_lat_rad = max_abs_lat.to_radians();
    let (dist_scale, dur_scale, hv_scale, max_speed) = compute_scales(
        max_abs_lat_rad,
        &lat_e7,
        &lon_e7,
        &snapped_lat_e7,
        &snapped_lon_e7,
        &fwd_offsets,
        &fwd_targets,
        &fwd_dist_dm,
        &fwd_dur_ds,
        &fwd_hv_dm,
    );

    let graph = CsrGraph::from_parts(
        FLAG_POI54_GRAPH,
        max_abs_lat_rad,
        dist_scale,
        dur_scale,
        hv_scale,
        max_speed,
        lat_e7,
        lon_e7,
        snapped_lat_e7,
        snapped_lon_e7,
        fwd_offsets,
        fwd_targets,
        fwd_dist_dm,
        fwd_dur_ds,
        fwd_hv_dm,
        fwd_name_id,
        vec![String::new()],
        pois,
    )
    .expect("failed to build poi54 CSR graph");

    write_and_verify(&graph, output_path);
}

fn compile_roads(input_path: &Path, output_path: &Path) {
    let raw = fs::read_to_string(input_path).expect("failed to read OSM roads JSON");
    let parsed: OsmRoadsJson = serde_json::from_str(&raw).expect("failed to parse OSM roads JSON");

    let n = parsed.nodes.len();
    let mut lat_e7 = Vec::with_capacity(n);
    let mut lon_e7 = Vec::with_capacity(n);
    let mut max_abs_lat = 0.0_f64;

    for nd in &parsed.nodes {
        max_abs_lat = max_abs_lat.max(nd.lat.abs());
        lat_e7.push(to_e7(nd.lat));
        lon_e7.push(to_e7(nd.lon));
    }
    let snapped_lat_e7 = lat_e7.clone();
    let snapped_lon_e7 = lon_e7.clone();

    let mut edges = parsed.edges;
    edges.sort_by_key(|e| (e.u, e.v));

    let mut fwd_offsets = vec![0_u32; n + 1];
    for e in &edges {
        fwd_offsets[e.u as usize + 1] += 1;
    }
    for i in 0..n {
        fwd_offsets[i + 1] += fwd_offsets[i];
    }

    let mut street_names = vec![String::new()];
    let mut name_map: HashMap<String, u16> = HashMap::new();
    name_map.insert(String::new(), 0);

    let mut fwd_targets = Vec::with_capacity(edges.len());
    let mut fwd_dist_dm = Vec::with_capacity(edges.len());
    let mut fwd_dur_ds = Vec::with_capacity(edges.len());
    let mut fwd_hv_dm = Vec::with_capacity(edges.len());
    let mut fwd_name_id = Vec::with_capacity(edges.len());

    for e in &edges {
        fwd_targets.push(e.v);
        fwd_dist_dm.push(to_deci(e.dist_m, true));
        fwd_dur_ds.push(to_deci(e.dur_s, true));
        fwd_hv_dm.push(to_deci(e.hv_m, true));
        let nid = if let Some(&id) = name_map.get(&e.name) {
            id
        } else if street_names.len() < u16::MAX as usize {
            let id = street_names.len() as u16;
            street_names.push(e.name.clone());
            name_map.insert(e.name.clone(), id);
            id
        } else {
            0
        };
        fwd_name_id.push(nid);
    }

    let mut pois = Vec::with_capacity(parsed.pois.len());
    for p in parsed.pois {
        let search_key = format!(
            "{} {} {}",
            fold_vietnamese_ascii(&p.id),
            fold_vietnamese_ascii(&p.short_name),
            fold_vietnamese_ascii(&p.name)
        );
        pois.push(PoiRecord {
            node_idx: p.node_idx,
            lat_e7: to_e7(p.latitude),
            lon_e7: to_e7(p.longitude),
            snap_distance_dm: to_deci(p.snap_distance_m, false),
            id: p.id,
            name: p.name,
            short_name: p.short_name,
            category: p.category,
            category_vi: p.category_vi,
            search_key,
        });
    }

    let max_abs_lat_rad = max_abs_lat.to_radians();
    let (dist_scale, dur_scale, hv_scale, max_speed) = compute_scales(
        max_abs_lat_rad,
        &lat_e7,
        &lon_e7,
        &snapped_lat_e7,
        &snapped_lon_e7,
        &fwd_offsets,
        &fwd_targets,
        &fwd_dist_dm,
        &fwd_dur_ds,
        &fwd_hv_dm,
    );

    let graph = CsrGraph::from_parts(
        FLAG_STREET_GRAPH,
        max_abs_lat_rad,
        dist_scale,
        dur_scale,
        hv_scale,
        max_speed,
        lat_e7,
        lon_e7,
        snapped_lat_e7,
        snapped_lon_e7,
        fwd_offsets,
        fwd_targets,
        fwd_dist_dm,
        fwd_dur_ds,
        fwd_hv_dm,
        fwd_name_id,
        street_names,
        pois,
    )
    .expect("failed to build roads CSR graph");

    write_and_verify(&graph, output_path);
}

fn write_and_verify(graph: &CsrGraph, output_path: &Path) {
    if let Some(parent) = output_path.parent() {
        fs::create_dir_all(parent).expect("failed to create output directory");
    }
    let bytes = graph.to_bytes();
    let decoded = CsrGraph::from_bytes(&bytes).expect("round-trip decode failed");
    assert_eq!(decoded.node_count, graph.node_count);
    assert_eq!(decoded.edge_count, graph.edge_count);
    assert_eq!(decoded.pois.len(), graph.pois.len());

    fs::write(output_path, &bytes).expect("failed to write .navbin file");
    println!(
        "Compiled {}: {} nodes, {} edges, {} POIs, {} street names, size={} bytes ({:.1} KB), scales=(dist:{:.4}, dur:{:.4}, hv:{:.4})",
        output_path.display(),
        graph.node_count,
        graph.edge_count,
        graph.pois.len(),
        graph.street_names.len(),
        bytes.len(),
        bytes.len() as f64 / 1024.0,
        graph.dist_heuristic_scale,
        graph.dur_heuristic_scale,
        graph.hv_heuristic_scale
    );
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() != 4 {
        eprintln!("Usage: nav-compiler <poi54|roads> <input.json> <output.navbin>");
        std::process::exit(1);
    }
    let mode = args[1].as_str();
    let input_path = Path::new(&args[2]);
    let output_path = Path::new(&args[3]);
    match mode {
        "poi54" => compile_poi54(input_path, output_path),
        "roads" => compile_roads(input_path, output_path),
        other => {
            eprintln!("Unknown mode: {other}. Expected 'poi54' or 'roads'.");
            std::process::exit(1);
        }
    }
}
