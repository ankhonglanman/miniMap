//! Verification, zero-allocation proof, benchmarks, and realtime GPS rerouting test.

use std::alloc::{GlobalAlloc, Layout, System};
use std::env;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Instant;

use nav_core::gps::GpsFix;
use nav_core::graph::CsrGraph;
use nav_core::routing::{
    astar, bidirectional_astar, dijkstra, heuristic_micro, BiSearchScratch, SearchScratch,
    WeightMetric,
};
use nav_core::session::NavSession;
use nav_core::spatial::SpatialGrid;

struct CountingAlloc;

static COUNT_ACTIVE: AtomicBool = AtomicBool::new(false);
static ALLOC_COUNT: AtomicUsize = AtomicUsize::new(0);
static ALLOC_BYTES: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if COUNT_ACTIVE.load(Ordering::Relaxed) {
            ALLOC_COUNT.fetch_add(1, Ordering::Relaxed);
            ALLOC_BYTES.fetch_add(layout.size(), Ordering::Relaxed);
        }
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static GLOBAL: CountingAlloc = CountingAlloc;

fn verify_admissibility_and_consistency(graph: &CsrGraph, label: &str) {
    let h_scale: i64 = 1_000_000;
    for metric in [
        WeightMetric::RoadDistanceDm,
        WeightMetric::RoadDurationDs,
        WeightMetric::HaversineDm,
    ] {
        let mut max_adm_diff = i64::MIN;
        for u in 0..graph.node_count {
            let e_start = graph.fwd_offsets[u as usize] as usize;
            let e_end = graph.fwd_offsets[u as usize + 1] as usize;
            for e in e_start..e_end {
                let v = graph.fwd_targets[e];
                let cost = match metric {
                    WeightMetric::RoadDistanceDm => graph.fwd_dist_dm[e],
                    WeightMetric::RoadDurationDs => graph.fwd_dur_ds[e],
                    WeightMetric::HaversineDm => graph.fwd_hv_dm[e],
                } as i64
                    * h_scale;
                let h = heuristic_micro(graph, u, v, metric);
                max_adm_diff = max_adm_diff.max(h - cost);
                assert!(
                    h <= cost,
                    "[{label}] Admissibility violation ({:?}) {u}->{v}: h={h} > cost={cost}",
                    metric
                );
            }
        }
        println!(
            "  [{label}] Admissibility OK for {:?}: max(h - cost) = {} micro-units",
            metric, max_adm_diff
        );
    }
}

fn verify_and_bench_poi54(graph: &CsrGraph, dump_tsv: Option<&Path>) {
    let n = graph.node_count;
    let total_pairs = (n as usize) * (n as usize - 1);
    let mut s_d = SearchScratch::for_graph(graph);
    let mut s_a = SearchScratch::for_graph(graph);
    let mut s_b = BiSearchScratch::for_graph(graph);

    // Warm up scratch buffers
    let _ = dijkstra(graph, &mut s_d, 0, n - 1, WeightMetric::RoadDistanceDm);
    let _ = astar(graph, &mut s_a, 0, n - 1, WeightMetric::RoadDistanceDm);
    let _ = bidirectional_astar(graph, &mut s_b, 0, n - 1, WeightMetric::RoadDistanceDm);

    println!("\n=== [POI-54] Parity & Benchmark ({total_pairs} pairs x 3 weights = {} queries/algo) ===", total_pairs * 3);

    let mut tsv_lines = Vec::new();
    for metric in [
        WeightMetric::RoadDistanceDm,
        WeightMetric::RoadDurationDs,
        WeightMetric::HaversineDm,
    ] {
        let mut mismatches = 0_usize;
        let mut exp_d = 0_u64;
        let mut exp_a = 0_u64;
        let mut exp_b = 0_u64;

        ALLOC_COUNT.store(0, Ordering::SeqCst);
        ALLOC_BYTES.store(0, Ordering::SeqCst);
        COUNT_ACTIVE.store(true, Ordering::SeqCst);
        let t0 = Instant::now();
        for u in 0..n {
            for v in 0..n {
                if u == v {
                    continue;
                }
                let rd = dijkstra(graph, &mut s_d, u, v, metric).expect("dijkstra failed");
                exp_d += rd.expanded_nodes as u64;
            }
        }
        let dt_d = t0.elapsed();

        let t1 = Instant::now();
        for u in 0..n {
            for v in 0..n {
                if u == v {
                    continue;
                }
                let ra = astar(graph, &mut s_a, u, v, metric).expect("astar failed");
                exp_a += ra.expanded_nodes as u64;
            }
        }
        let dt_a = t1.elapsed();

        let t2 = Instant::now();
        for u in 0..n {
            for v in 0..n {
                if u == v {
                    continue;
                }
                let rb = bidirectional_astar(graph, &mut s_b, u, v, metric).expect("bi-astar failed");
                exp_b += rb.expanded_nodes as u64;
            }
        }
        let dt_b = t2.elapsed();
        COUNT_ACTIVE.store(false, Ordering::SeqCst);

        let allocs = ALLOC_COUNT.load(Ordering::SeqCst);
        assert_eq!(allocs, 0, "Expected 0 heap allocations during poi54 hot loops, got {allocs}");

        for u in 0..n {
            for v in 0..n {
                if u == v {
                    continue;
                }
                let rd = dijkstra(graph, &mut s_d, u, v, metric).unwrap();
                let ra = astar(graph, &mut s_a, u, v, metric).unwrap();
                let rb = bidirectional_astar(graph, &mut s_b, u, v, metric).unwrap();
                if rd.total_cost != ra.total_cost || rd.total_cost != rb.total_cost {
                    mismatches += 1;
                }
                if dump_tsv.is_some() && metric != WeightMetric::HaversineDm {
                    let uid = &graph.pois[u as usize].id;
                    let vid = &graph.pois[v as usize].id;
                    tsv_lines.push(format!(
                        "{}\t{}\t{}\t{:.1}",
                        metric.as_str(),
                        uid,
                        vid,
                        rd.total_cost as f64 / 10.0
                    ));
                }
            }
        }
        assert_eq!(mismatches, 0, "POI-54 parity mismatch detected!");

        println!(
            "  {:<16} | mismatches=0 | avg_exp (Dijk/A*/BiA*)={:.2}/{:.2}/{:.2} | avg_us={:.2}/{:.2}/{:.2} | 0 heap allocs",
            metric.as_str(),
            exp_d as f64 / total_pairs as f64,
            exp_a as f64 / total_pairs as f64,
            exp_b as f64 / total_pairs as f64,
            dt_d.as_secs_f64() * 1e6 / total_pairs as f64,
            dt_a.as_secs_f64() * 1e6 / total_pairs as f64,
            dt_b.as_secs_f64() * 1e6 / total_pairs as f64,
        );
    }

    if let Some(path) = dump_tsv {
        std::fs::write(path, tsv_lines.join("\n") + "\n").expect("failed to write dump TSV");
    }
}

fn verify_and_bench_roads(graph: &CsrGraph) {
    let p_count = graph.pois.len();
    let total_pairs = p_count * (p_count - 1);
    let mut s_d = SearchScratch::for_graph(graph);
    let mut s_a = SearchScratch::for_graph(graph);
    let mut s_b = BiSearchScratch::for_graph(graph);

    // Pre-warm path_buf capacity on longest expected street path
    s_d.path_buf.reserve(1024);
    s_a.path_buf.reserve(1024);
    s_b.path_buf.reserve(1024);
    let p0 = graph.pois[0].node_idx;
    let p1 = graph.pois[p_count - 1].node_idx;
    let _ = dijkstra(graph, &mut s_d, p0, p1, WeightMetric::RoadDistanceDm);
    let _ = astar(graph, &mut s_a, p0, p1, WeightMetric::RoadDistanceDm);
    let _ = bidirectional_astar(graph, &mut s_b, p0, p1, WeightMetric::RoadDistanceDm);

    println!(
        "\n=== [OSM Street Network: {} nodes, {} edges] POI-to-POI Parity & Benchmark ({total_pairs} pairs) ===",
        graph.node_count, graph.edge_count
    );

    for metric in [WeightMetric::RoadDistanceDm, WeightMetric::RoadDurationDs] {
        let mut mismatches = 0_usize;
        let mut exp_d = 0_u64;
        let mut exp_a = 0_u64;
        let mut exp_b = 0_u64;

        // First verify correctness on all 2,862 pairs
        for i in 0..p_count {
            let u = graph.pois[i].node_idx;
            for j in 0..p_count {
                if i == j {
                    continue;
                }
                let v = graph.pois[j].node_idx;
                let rd = dijkstra(graph, &mut s_d, u, v, metric).expect("roads dijkstra failed");
                let ra = astar(graph, &mut s_a, u, v, metric).expect("roads astar failed");
                let rb = bidirectional_astar(graph, &mut s_b, u, v, metric).expect("roads bi-astar failed");
                if rd.total_cost != ra.total_cost || rd.total_cost != rb.total_cost {
                    mismatches += 1;
                }
                exp_d += rd.expanded_nodes as u64;
                exp_a += ra.expanded_nodes as u64;
                exp_b += rb.expanded_nodes as u64;
            }
        }
        assert_eq!(mismatches, 0, "OSM street graph parity mismatch!");

        // Timed zero-allocation pass across 500 representative POI pairs
        let sample_n = 500_usize;
        ALLOC_COUNT.store(0, Ordering::SeqCst);
        ALLOC_BYTES.store(0, Ordering::SeqCst);
        COUNT_ACTIVE.store(true, Ordering::SeqCst);

        let t0 = Instant::now();
        for k in 0..sample_n {
            let u = graph.pois[k % p_count].node_idx;
            let v = graph.pois[(k * 17 + 5) % p_count].node_idx;
            let _ = dijkstra(graph, &mut s_d, u, v, metric);
        }
        let dt_d = t0.elapsed();

        let t1 = Instant::now();
        for k in 0..sample_n {
            let u = graph.pois[k % p_count].node_idx;
            let v = graph.pois[(k * 17 + 5) % p_count].node_idx;
            let _ = astar(graph, &mut s_a, u, v, metric);
        }
        let dt_a = t1.elapsed();

        let t2 = Instant::now();
        for k in 0..sample_n {
            let u = graph.pois[k % p_count].node_idx;
            let v = graph.pois[(k * 17 + 5) % p_count].node_idx;
            let _ = bidirectional_astar(graph, &mut s_b, u, v, metric);
        }
        let dt_b = t2.elapsed();

        COUNT_ACTIVE.store(false, Ordering::SeqCst);
        let allocs = ALLOC_COUNT.load(Ordering::SeqCst);
        assert_eq!(allocs, 0, "Expected 0 heap allocations during street-graph hot loops, got {allocs}");

        let us_d = dt_d.as_secs_f64() * 1e6 / sample_n as f64;
        let us_a = dt_a.as_secs_f64() * 1e6 / sample_n as f64;
        let us_b = dt_b.as_secs_f64() * 1e6 / sample_n as f64;
        println!(
            "  {:<16} | mismatches=0 | avg_exp (Dijk/A*/BiA*)={:.1}/{:.1}/{:.1} | avg_us={:.1}/{:.1}/{:.1} ({:.0} BiA* q/s) | 0 heap allocs",
            metric.as_str(),
            exp_d as f64 / total_pairs as f64,
            exp_a as f64 / total_pairs as f64,
            exp_b as f64 / total_pairs as f64,
            us_d,
            us_a,
            us_b,
            1e6 / us_b
        );
    }

    // Print sample route Phuc Dat Tower -> UIT on real OSM street graph
    let phuc_dat = graph.find_poi("phuc_dat_tower").unwrap();
    let uit = graph.find_poi("uit").unwrap();
    let st = bidirectional_astar(
        graph,
        &mut s_b,
        phuc_dat.node_idx,
        uit.node_idx,
        WeightMetric::RoadDistanceDm,
    )
    .unwrap();
    println!(
        "  Sample OSM route Phúc Đạt Tower -> UIT: {:.1} m, {:.1} s, {} street vertices, {} expanded nodes",
        st.total_dist_dm as f64 / 10.0,
        st.total_dur_ds as f64 / 10.0,
        s_b.path_buf.len(),
        st.expanded_nodes
    );
}

fn verify_gps_realtime_rerouting(graph: Arc<CsrGraph>) {
    println!("\n=== [Realtime GPS Replay & Off-Route Rerouting Simulation] ===");
    let grid = Arc::new(SpatialGrid::build(&graph));
    let start_poi = graph.find_poi("phuc_dat_tower").unwrap().clone();
    let goal_poi = graph.find_poi("uit").unwrap().clone();

    let mut scratch = BiSearchScratch::for_graph(&graph);
    let base_stats = bidirectional_astar(
        &graph,
        &mut scratch,
        start_poi.node_idx,
        goal_poi.node_idx,
        WeightMetric::RoadDistanceDm,
    )
    .expect("route must exist");
    let ref_path = scratch.path_buf.clone();
    assert!(ref_path.len() > 10);

    let mut session = NavSession::new(
        Arc::clone(&graph),
        Arc::clone(&grid),
        "uit",
        WeightMetric::RoadDistanceDm,
    )
    .unwrap();

    // 1. Follow first 6 vertices along reference path with +/- 3m jitter
    let mut ts = 1_000_i64;
    let mut prev_rem = u32::MAX;
    for (idx, &nid) in ref_path.iter().take(6).enumerate() {
        let (lat, lon) = graph.node_lat_lon(nid);
        let jitter_lat = if idx % 2 == 0 { 0.00002 } else { -0.00002 };
        let upd = session.push_gps_fix(GpsFix {
            lat: lat + jitter_lat,
            lon,
            accuracy_m: 6.0,
            speed_mps: 8.5,
            bearing_deg: -1.0,
            timestamp_ms: ts,
        });
        ts += 1000;
        assert_eq!(upd.route_revision, 1, "should stay on initial route revision");
        assert!(!upd.is_off_route, "should not flag off-route along initial path");
        if idx > 0 {
            assert!(
                upd.remaining_distance_m <= prev_rem + 35,
                "remaining distance should progress"
            );
        }
        prev_rem = upd.remaining_distance_m;
    }
    println!(
        "  Phase 1 (on-route tracking): rev={}, remaining={} m, next='{}'",
        session.route_revision(),
        prev_rem,
        base_stats.total_dist_dm / 10
    );

    // 2. Inject a 90m off-route deviation for 3 consecutive fixes -> trigger instant reroute
    let dev_node = ref_path[6];
    let (dev_lat, dev_lon) = graph.node_lat_lon(dev_node);
    let mut reroute_triggered = false;

    for step in 0..4 {
        let t0 = Instant::now();
        let upd = session.push_gps_fix(GpsFix {
            lat: dev_lat + 0.00085, // ~94m North off-route
            lon: dev_lon + 0.00025 * (step as f64),
            accuracy_m: 5.0,
            speed_mps: 7.0,
            bearing_deg: 90.0,
            timestamp_ms: ts,
        });
        let dt_us = t0.elapsed().as_secs_f64() * 1e6;
        ts += 1000;
        if upd.rerouted {
            reroute_triggered = true;
            let reroute_us = dt_us;
            println!(
                "  Phase 2 (off-route reroute triggered at step {}): rev={}, reroute_time={:.1} us, remaining={} m, next='{}'",
                step + 1,
                upd.route_revision,
                reroute_us,
                upd.remaining_distance_m,
                upd.next_instruction
            );
            assert!(upd.route_revision >= 2);
            assert!(reroute_us < 5000.0, "reroute took too long: {reroute_us} us");
            break;
        }
    }
    assert!(reroute_triggered, "Expected off-route reroute to trigger!");

    // 3. Follow the newly computed route until arrival
    let new_route = session.route_nodes().to_vec();
    let mut arrived = false;
    for &nid in new_route.iter().skip(1) {
        let (lat, lon) = graph.node_lat_lon(nid);
        let upd = session.push_gps_fix(GpsFix {
            lat,
            lon,
            accuracy_m: 4.0,
            speed_mps: 8.0,
            bearing_deg: -1.0,
            timestamp_ms: ts,
        });
        ts += 1000;
        if upd.arrived {
            arrived = true;
            println!(
                "  Phase 3 (arrived): rev={}, instruction='{}'",
                upd.route_revision, upd.next_instruction
            );
            break;
        }
    }
    assert!(arrived, "Expected GPS replay to reach destination!");
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut poi54_path: Option<String> = None;
    let mut roads_path: Option<String> = None;
    let mut dump_tsv: Option<String> = None;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--poi54" => {
                i += 1;
                poi54_path = Some(args[i].clone());
            }
            "--roads" => {
                i += 1;
                roads_path = Some(args[i].clone());
            }
            "--dump-poi54-tsv" => {
                i += 1;
                dump_tsv = Some(args[i].clone());
            }
            other => {
                eprintln!("Unknown arg: {other}");
                std::process::exit(1);
            }
        }
        i += 1;
    }

    if let Some(p54) = poi54_path {
        let g54 = CsrGraph::from_file(&p54).expect("failed to load poi54.navbin");
        println!("Loaded poi54.navbin: {} nodes, {} edges", g54.node_count, g54.edge_count);
        verify_admissibility_and_consistency(&g54, "POI-54");
        verify_and_bench_poi54(&g54, dump_tsv.as_deref().map(Path::new));
    }

    if let Some(prd) = roads_path {
        let grd = Arc::new(CsrGraph::from_file(&prd).expect("failed to load roads.navbin"));
        println!("\nLoaded roads.navbin: {} nodes, {} edges", grd.node_count, grd.edge_count);
        verify_admissibility_and_consistency(&grd, "OSM-Roads");
        verify_and_bench_roads(&grd);
        verify_gps_realtime_rerouting(grd);
    }
}
