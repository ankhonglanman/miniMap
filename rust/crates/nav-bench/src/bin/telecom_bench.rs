//! Reproducible Engineering & Electronics/Telecommunications benchmarks for `nav_core::network_flow`.
//! Exports CSV files into `report/data/` and prints detailed verified statistics.

use std::fs::{self, File};
use std::io::Write;
use std::path::Path;
use std::time::Instant;

use nav_core::network_flow::{
    mf_dinic, mf_edmonds_karp, mf_ford_fulkerson, sp_astar, sp_bellman_ford, sp_bfs_min_hops,
    sp_bidirectional_astar, sp_dijkstra, NetworkGraph,
};

struct Lcg(u64);
impl Lcg {
    fn next_u64(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        self.0
    }
    fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) / ((1_u64 << 53) as f64)
    }
    fn range(&mut self, lo: i64, hi: i64) -> i64 {
        let span = (hi - lo + 1) as u64;
        lo + (self.next_u64() % span) as i64
    }
}

fn median_and_p95(samples: &mut [f64]) -> (f64, f64) {
    samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let n = samples.len();
    let med = if n % 2 == 1 {
        samples[n / 2]
    } else {
        0.5 * (samples[n / 2 - 1] + samples[n / 2])
    };
    let p95_idx = ((n as f64) * 0.95).ceil() as usize;
    let p95 = samples[p95_idx.min(n).saturating_sub(1)];
    (med, p95)
}

fn build_backbone_12() -> (NetworkGraph, Vec<&'static str>) {
    // 12-router Core-Aggregation-Edge optical/IP backbone.
    // Coordinates in km; latency weight (ms) > 0.25 * km + switching delay; capacity in Gbps.
    let names = vec![
        "R0_CoreIn",
        "R1_AggN",
        "R2_AggC",
        "R3_AggS",
        "R4_CoreN",
        "R5_CoreC",
        "R6_CoreS",
        "R7_DistN",
        "R8_DistC",
        "R9_DistS",
        "R10_OptBypass",
        "R11_CoreOut",
    ];
    let coords = [
        (0.0, 20.0),  // R0
        (20.0, 38.0), // R1
        (20.0, 20.0), // R2
        (20.0, 2.0),  // R3
        (45.0, 38.0), // R4
        (45.0, 20.0), // R5
        (45.0, 2.0),  // R6
        (70.0, 38.0), // R7
        (70.0, 20.0), // R8
        (70.0, 2.0),  // R9
        (33.0, 11.0), // R10
        (90.0, 20.0), // R11
    ];

    let mut g = NetworkGraph::new(12);
    for (i, &(x, y)) in coords.iter().enumerate() {
        g.set_coords(i, x, y);
    }

    // (u, v, delay_ms, cap_Gbps)
    let links: &[(usize, usize, i64, i64)] = &[
        // Ingress fan-out (total 220 Gbps)
        (0, 1, 14, 80),
        (0, 2, 22, 70),
        (0, 3, 7, 70),
        // Aggregation mesh & optical bypass
        (1, 4, 15, 50),
        (1, 5, 19, 30),
        (2, 5, 21, 40),
        // Direct high-latency congested wireless/copper backup link -> traps BFS min-hop!
        (2, 8, 42, 20),
        (3, 10, 4, 60),
        (10, 6, 4, 55),
        (3, 6, 16, 25),
        // Core cross-connects
        (4, 5, 8, 25),
        (6, 5, 9, 25),
        // Core -> Distribution bottleneck cut! (sum = 40 + 45 + 35 + 20 = 140 Gbps if counting 2->8)
        (4, 7, 13, 40),
        (5, 8, 12, 45),
        (6, 9, 5, 35),
        (7, 8, 9, 20),
        // Egress fan-in (total 230 Gbps)
        (7, 11, 12, 75),
        (8, 11, 11, 80),
        (9, 11, 6, 75),
    ];

    for &(u, v, w, c) in links {
        g.add_edge(u, v, w, c, true);
    }
    (g, names)
}

fn build_layered_telecom(n: usize, seed: u64) -> NetworkGraph {
    let mut rng = Lcg(seed);
    let layers = ((n as f64).sqrt().round() as usize).max(4);
    let mut g = NetworkGraph::new(n);

    for i in 0..n {
        let layer = if i == 0 {
            0
        } else if i == n - 1 {
            layers + 1
        } else {
            1 + ((i - 1) * layers) / (n - 2)
        };
        let x = (layer as f64) * 120.0;
        let y = (i % 17) as f64 * 45.0;
        g.set_coords(i, x, y);
    }

    let mut buckets = vec![Vec::new(); layers + 2];
    for i in 0..n {
        let layer = if i == 0 {
            0
        } else if i == n - 1 {
            layers + 1
        } else {
            1 + ((i - 1) * layers) / (n - 2)
        };
        buckets[layer].push(i);
    }

    // Forward inter-layer links + intra-layer mesh
    for l in 0..(layers + 1) {
        let cur = &buckets[l];
        let nxt = &buckets[l + 1];
        for (idx, &u) in cur.iter().enumerate() {
            // Ensure strong forward connectivity
            let fanout = if l == 0 || l == layers {
                nxt.len()
            } else {
                3.min(nxt.len())
            };
            for f in 0..fanout {
                let v = nxt[(idx + f) % nxt.len()];
                let dx = g.nodes[v].x - g.nodes[u].x;
                let dy = g.nodes[v].y - g.nodes[u].y;
                let w = ((dx * dx + dy * dy).sqrt() * 0.25 + rng.range(2, 15) as f64).round() as i64;
                let cap = rng.range(10, 100);
                g.add_edge(u, v, w.max(1), cap, true);
            }
            if l > 0 && l <= layers && cur.len() > 1 {
                let v = cur[(idx + 1) % cur.len()];
                if u != v {
                    let cap = rng.range(10, 60);
                    g.add_edge(u, v, rng.range(3, 12), cap, true);
                }
            }
        }
        // Occasional skip-layer optical express links
        if l + 2 <= layers + 1 {
            let skip = &buckets[l + 2];
            for &u in cur.iter().step_by(2) {
                let v = skip[rng.range(0, (skip.len() - 1) as i64) as usize];
                let cap = rng.range(15, 80);
                g.add_edge(u, v, rng.range(12, 40), cap, true);
            }
        }
    }
    g
}

fn build_wsn_2d(n: usize, seed: u64) -> NetworkGraph {
    let mut rng = Lcg(seed);
    let mut g = NetworkGraph::new(n);
    for i in 0..n {
        let x = rng.next_f64() * 10_000.0;
        let y = rng.next_f64() * 10_000.0;
        g.set_coords(i, x, y);
    }

    // Choose radio range so average degree is roughly 8..12 while preserving geometric structure.
    let area = 10_000.0_f64 * 10_000.0;
    let target_deg = 10.0_f64;
    let radius = ((target_deg * area) / (std::f64::consts::PI * n as f64)).sqrt();
    let r2 = radius * radius;

    let mut deg = vec![0usize; n];
    for u in 0..n {
        for v in (u + 1)..n {
            let dx = g.nodes[u].x - g.nodes[v].x;
            let dy = g.nodes[u].y - g.nodes[v].y;
            let d2 = dx * dx + dy * dy;
            if d2 <= r2 {
                let dist = d2.sqrt();
                let fading = 1.0 + 0.30 * rng.next_f64();
                let w = (dist * fading).round().max(1.0) as i64;
                g.add_edge(u, v, w, 20, false);
                deg[u] += 1;
                deg[v] += 1;
            }
        }
    }

    // Guarantee single connected component by linking each vertex to its nearest neighbor if degree < 2,
    // plus bridging any remaining components using nearest-component edges.
    for u in 0..n {
        if deg[u] < 2 {
            let mut best = (f64::INFINITY, 0usize);
            for v in 0..n {
                if u == v {
                    continue;
                }
                let dx = g.nodes[u].x - g.nodes[v].x;
                let dy = g.nodes[u].y - g.nodes[v].y;
                let d2 = dx * dx + dy * dy;
                if d2 < best.0 {
                    best = (d2, v);
                }
            }
            let w = (best.0.sqrt() * 1.15).round().max(1.0) as i64;
            g.add_edge(u, best.1, w, 20, false);
            deg[u] += 1;
            deg[best.1] += 1;
        }
    }

    // BFS components and bridge with closest Euclidean nodes so all test pairs are reachable.
    let mut comp = vec![usize::MAX; n];
    let mut cid = 0usize;
    let mut q = std::collections::VecDeque::new();
    for start in 0..n {
        if comp[start] != usize::MAX {
            continue;
        }
        comp[start] = cid;
        q.push_back(start);
        while let Some(u) = q.pop_front() {
            for e in &g.edges {
                let nxt = if e.u == u {
                    Some(e.v)
                } else if !e.directed && e.v == u {
                    Some(e.u)
                } else {
                    None
                };
                if let Some(v) = nxt {
                    if comp[v] == usize::MAX {
                        comp[v] = cid;
                        q.push_back(v);
                    }
                }
            }
        }
        cid += 1;
    }

    if cid > 1 {
        // Connect component c to component 0 via closest pair
        for c in 1..cid {
            let mut best = (f64::INFINITY, 0usize, 0usize);
            for u in 0..n {
                if comp[u] != 0 {
                    continue;
                }
                for v in 0..n {
                    if comp[v] != c {
                        continue;
                    }
                    let dx = g.nodes[u].x - g.nodes[v].x;
                    let dy = g.nodes[u].y - g.nodes[v].y;
                    let d2 = dx * dx + dy * dy;
                    if d2 < best.0 {
                        best = (d2, u, v);
                    }
                }
            }
            let w = (best.0.sqrt() * 1.10).round().max(1.0) as i64;
            g.add_edge(best.1, best.2, w, 20, false);
            for x in 0..n {
                if comp[x] == c {
                    comp[x] = 0;
                }
            }
        }
    }

    g
}

fn bench_sp_pair<F>(iters: usize, mut f: F) -> (f64, f64, nav_core::network_flow::ShortestPathResult)
where
    F: FnMut() -> nav_core::network_flow::ShortestPathResult,
{
    let warmup = f();
    let mut times = Vec::with_capacity(iters);
    let mut last = warmup;
    for _ in 0..iters {
        let t0 = Instant::now();
        last = f();
        times.push(t0.elapsed().as_secs_f64() * 1e6);
    }
    let (med, p95) = median_and_p95(&mut times);
    (med, p95, last)
}

fn bench_mf<F>(iters: usize, mut f: F) -> (f64, f64, nav_core::network_flow::MaxFlowResult)
where
    F: FnMut() -> nav_core::network_flow::MaxFlowResult,
{
    let warmup = f();
    let mut times = Vec::with_capacity(iters);
    let mut last = warmup;
    for _ in 0..iters {
        let t0 = Instant::now();
        last = f();
        times.push(t0.elapsed().as_secs_f64() * 1e6);
    }
    let (med, p95) = median_and_p95(&mut times);
    (med, p95, last)
}

fn main() {
    let report_data_dir = Path::new("/home/an-vu/CodingCoding/ktrqd/report/data");
    fs::create_dir_all(report_data_dir).expect("Failed to create report/data");

    println!("==========================================================================");
    println!(" KTRQD TELECOM & ENGINEERING BENCHMARK SUITE (Release Binary, Warmed-Up)");
    println!("==========================================================================");

    // ----------------------------------------------------------------------
    // SUITE 1A: 12-Router IP/OSPF & MPLS-TE Core Backbone
    // ----------------------------------------------------------------------
    let (g12, names) = build_backbone_12();
    println!(
        "\n[Suite 1A] 12-Router IP/OSPF & MPLS-TE Backbone (V={}, E={})",
        g12.node_count(),
        g12.edges.len()
    );
    println!("  Admissible A* heuristic scale: {:.6} ms/km", g12.admissible_heuristic_scale());

    let iters_12 = 500;
    let r_d = bench_sp_pair(iters_12, || sp_dijkstra(&g12, 0, 11).unwrap());
    let r_a = bench_sp_pair(iters_12, || sp_astar(&g12, 0, 11).unwrap());
    let r_b = bench_sp_pair(iters_12, || sp_bidirectional_astar(&g12, 0, 11).unwrap());
    let r_bf = bench_sp_pair(iters_12, || sp_bellman_ford(&g12, 0, 11));
    let r_bfs = bench_sp_pair(iters_12, || sp_bfs_min_hops(&g12, 0, 11));

    assert_eq!(r_d.2.total_cost, r_a.2.total_cost);
    assert_eq!(r_d.2.total_cost, r_b.2.total_cost);
    assert_eq!(r_d.2.total_cost, r_bf.2.total_cost);

    let fmt_path = |p: &[usize]| -> String {
        p.iter().map(|&id| names[id]).collect::<Vec<_>>().join(" -> ")
    };
    println!("  Shortest Path Comparison (R0_CoreIn -> R11_CoreOut):");
    println!(
        "    Dijkstra       : cost={} ms, hops={}, expanded={}, med={:.2} us, p95={:.2} us, path=[{}]",
        r_d.2.total_cost.unwrap(),
        r_d.2.hops,
        r_d.2.expanded_nodes,
        r_d.0,
        r_d.1,
        fmt_path(&r_d.2.path)
    );
    println!(
        "    A*             : cost={} ms, hops={}, expanded={}, med={:.2} us, p95={:.2} us",
        r_a.2.total_cost.unwrap(),
        r_a.2.hops,
        r_a.2.expanded_nodes,
        r_a.0,
        r_a.1
    );
    println!(
        "    Bi-A*          : cost={} ms, hops={}, expanded={}, med={:.2} us, p95={:.2} us",
        r_b.2.total_cost.unwrap(),
        r_b.2.hops,
        r_b.2.expanded_nodes,
        r_b.0,
        r_b.1
    );
    println!(
        "    Bellman-Ford   : cost={} ms, hops={}, passes={}, relaxations={}, med={:.2} us",
        r_bf.2.total_cost.unwrap(),
        r_bf.2.hops,
        r_bf.2.expanded_nodes,
        r_bf.2.relaxations,
        r_bf.0
    );
    println!(
        "    BFS (Min-Hop)  : cost={} ms, hops={}, expanded={}, med={:.2} us, path=[{}]",
        r_bfs.2.total_cost.unwrap(),
        r_bfs.2.hops,
        r_bfs.2.expanded_nodes,
        r_bfs.0,
        fmt_path(&r_bfs.2.path)
    );

    let f_ff = bench_mf(iters_12, || mf_ford_fulkerson(&g12, 0, 11).unwrap());
    let f_ek = bench_mf(iters_12, || mf_edmonds_karp(&g12, 0, 11).unwrap());
    let f_dn = bench_mf(iters_12, || mf_dinic(&g12, 0, 11).unwrap());
    assert_eq!(f_ff.2.max_flow, f_ek.2.max_flow);
    assert_eq!(f_ff.2.max_flow, f_dn.2.max_flow);
    assert!(f_ff.2.min_cut_verified && f_ff.2.conservation_verified);
    assert!(f_ek.2.min_cut_verified && f_ek.2.conservation_verified);
    assert!(f_dn.2.min_cut_verified && f_dn.2.conservation_verified);

    println!("  Max-Flow & Min-Cut Comparison (R0_CoreIn -> R11_CoreOut):");
    println!(
        "    Ford-Fulkerson : max_flow={} Gbps, min_cut={} Gbps (verified={}), aug={}, med={:.2} us",
        f_ff.2.max_flow, f_ff.2.min_cut_capacity, f_ff.2.min_cut_verified, f_ff.2.augmentations, f_ff.0
    );
    println!(
        "    Edmonds-Karp   : max_flow={} Gbps, aug={}, med={:.2} us",
        f_ek.2.max_flow, f_ek.2.augmentations, f_ek.0
    );
    println!(
        "    Dinic          : max_flow={} Gbps, aug={}, phases={}, med={:.2} us",
        f_dn.2.max_flow, f_dn.2.augmentations, f_dn.2.phases, f_dn.0
    );
    println!("  Min-Cut Bottleneck Links:");
    for &(u, v, cap) in &f_ff.2.min_cut_edges {
        println!("    {} -> {} (cap = {} Gbps)", names[u], names[v], cap);
    }
    println!("  Edge Flows (Ford-Fulkerson):");
    for &(u, v, flow, cap) in &f_ff.2.edge_flows {
        println!("    {} -> {} : {}/{} Gbps", names[u], names[v], flow, cap);
    }

    // ----------------------------------------------------------------------
    // SUITE 1B: N-1 Link Failure Rerouting (Fail R10 -> R6 or R5 -> R8)
    // ----------------------------------------------------------------------
    let mut g12_fail = NetworkGraph::new(12);
    for (i, node) in g12.nodes.iter().enumerate() {
        g12_fail.set_coords(i, node.x, node.y);
    }
    // Simulate optical fiber cut on bottleneck/low-latency edge (10 -> 6) AND (5 -> 8) single failure
    let mut g_cut_10_6 = g12_fail.clone();
    for e in &g12.edges {
        if !(e.u == 10 && e.v == 6) {
            g_cut_10_6.add_edge(e.u, e.v, e.weight, e.capacity, e.directed);
        }
    }
    let sp_fail_1 = bench_sp_pair(iters_12, || sp_dijkstra(&g_cut_10_6, 0, 11).unwrap());
    let mf_fail_1 = bench_mf(iters_12, || mf_ford_fulkerson(&g_cut_10_6, 0, 11).unwrap());
    assert!(mf_fail_1.2.min_cut_verified && mf_fail_1.2.conservation_verified);

    let mut g_cut_4_7 = g12_fail;
    for e in &g12.edges {
        if !(e.u == 4 && e.v == 7) {
            g_cut_4_7.add_edge(e.u, e.v, e.weight, e.capacity, e.directed);
        }
    }
    let sp_fail_2 = bench_sp_pair(iters_12, || sp_dijkstra(&g_cut_4_7, 0, 11).unwrap());
    let mf_fail_2 = bench_mf(iters_12, || mf_ford_fulkerson(&g_cut_4_7, 0, 11).unwrap());
    assert!(mf_fail_2.2.min_cut_verified && mf_fail_2.2.conservation_verified);

    println!("\n[Suite 1B] N-1 Fiber Cut Rerouting on 12-Router Backbone:");
    println!(
        "  Cut (R10_OptBypass -> R6_CoreS): Dijkstra cost={} ms (was {} ms), path=[{}], med={:.2} us | MaxFlow={} Gbps (was {} Gbps)",
        sp_fail_1.2.total_cost.unwrap(),
        r_d.2.total_cost.unwrap(),
        fmt_path(&sp_fail_1.2.path),
        sp_fail_1.0,
        mf_fail_1.2.max_flow,
        f_ff.2.max_flow
    );
    println!(
        "  Cut (R4_CoreN -> R7_DistN)     : Dijkstra cost={} ms, path=[{}], med={:.2} us | MaxFlow={} Gbps (drop={} Gbps)",
        sp_fail_2.2.total_cost.unwrap(),
        fmt_path(&sp_fail_2.2.path),
        sp_fail_2.0,
        mf_fail_2.2.max_flow,
        f_ff.2.max_flow - mf_fail_2.2.max_flow
    );

    // ----------------------------------------------------------------------
    // SUITE 1C: Max-Flow Scaling on Hierarchical Telecom Cores
    // ----------------------------------------------------------------------
    let mut mf_csv = File::create(report_data_dir.join("maxflow_scaling.csv")).unwrap();
    writeln!(
        mf_csv,
        "nodes,edges,max_flow,ff_us,ff_p95,ff_aug,ek_us,ek_p95,ek_aug,dinic_us,dinic_p95,dinic_aug,dinic_phases"
    )
    .unwrap();
    println!("\n[Suite 1C] Max-Flow Scaling (Hierarchical Telecom Backbones):");
    for (idx, &n) in [20_usize, 60, 150, 400].iter().enumerate() {
        let g = build_layered_telecom(n, 7000 + idx as u64);
        let e = g.edges.len();
        let iters = if n <= 60 { 60 } else if n <= 150 { 25 } else { 10 };
        let r_ff = bench_mf(iters, || mf_ford_fulkerson(&g, 0, n - 1).unwrap());
        let r_ek = bench_mf(iters, || mf_edmonds_karp(&g, 0, n - 1).unwrap());
        let r_dn = bench_mf(iters, || mf_dinic(&g, 0, n - 1).unwrap());

        assert_eq!(r_ff.2.max_flow, r_ek.2.max_flow);
        assert_eq!(r_ff.2.max_flow, r_dn.2.max_flow);
        assert!(r_ff.2.min_cut_verified && r_ek.2.min_cut_verified && r_dn.2.min_cut_verified);

        println!(
            "  N={:>3}, E={:>4}, MaxFlow={:>4} Gbps | FF: {:>8.2} us ({:>3} aug) | EK: {:>8.2} us ({:>3} aug) | Dinic: {:>8.2} us ({:>3} aug, {} ph)",
            n, e, r_ff.2.max_flow,
            r_ff.0, r_ff.2.augmentations,
            r_ek.0, r_ek.2.augmentations,
            r_dn.0, r_dn.2.augmentations, r_dn.2.phases
        );
        writeln!(
            mf_csv,
            "{},{},{},{:.2},{:.2},{},{:.2},{:.2},{},{:.2},{:.2},{},{}",
            n,
            e,
            r_ff.2.max_flow,
            r_ff.0,
            r_ff.1,
            r_ff.2.augmentations,
            r_ek.0,
            r_ek.1,
            r_ek.2.augmentations,
            r_dn.0,
            r_dn.1,
            r_dn.2.augmentations,
            r_dn.2.phases
        )
        .unwrap();
    }

    // ----------------------------------------------------------------------
    // SUITE 1D: Pathological High-Capacity Diamond (Ford-Fulkerson vs EK/Dinic)
    // ----------------------------------------------------------------------
    let mut patho_csv = File::create(report_data_dir.join("maxflow_pathological.csv")).unwrap();
    writeln!(patho_csv, "cap,max_flow,ff_us,ff_aug,ek_us,ek_aug,dinic_us,dinic_aug").unwrap();
    println!("\n[Suite 1D] Pathological High-Capacity Network (4-node Diamond):");
    for &c in &[100_i64, 1_000, 5_000, 20_000] {
        let mut gp = NetworkGraph::new(4);
        // Insertion order triggers alternating 1-unit residual flips in standard DFS
        gp.add_edge(0, 1, 1, c, true);
        gp.add_edge(0, 2, 1, c, true);
        gp.add_edge(1, 2, 1, 1, true);
        gp.add_edge(1, 3, 1, c, true);
        gp.add_edge(2, 3, 1, c, true);

        let iters = if c <= 1000 { 40 } else { 10 };
        let r_ff = bench_mf(iters, || mf_ford_fulkerson(&gp, 0, 3).unwrap());
        let r_ek = bench_mf(iters, || mf_edmonds_karp(&gp, 0, 3).unwrap());
        let r_dn = bench_mf(iters, || mf_dinic(&gp, 0, 3).unwrap());

        assert_eq!(r_ff.2.max_flow, 2 * c);
        assert_eq!(r_ek.2.max_flow, 2 * c);
        assert_eq!(r_dn.2.max_flow, 2 * c);
        assert!(r_ff.2.min_cut_verified && r_ek.2.min_cut_verified && r_dn.2.min_cut_verified);

        println!(
            "  C={:>5} Mbps (MaxFlow={:>5}) | FF: {:>9.2} us ({:>5} aug) | EK: {:>6.2} us ({} aug) | Dinic: {:>6.2} us ({} aug)",
            c, r_ff.2.max_flow, r_ff.0, r_ff.2.augmentations, r_ek.0, r_ek.2.augmentations, r_dn.0, r_dn.2.augmentations
        );
        writeln!(
            patho_csv,
            "{},{},{:.2},{},{:.2},{},{:.2},{}",
            c, r_ff.2.max_flow, r_ff.0, r_ff.2.augmentations, r_ek.0, r_ek.2.augmentations, r_dn.0, r_dn.2.augmentations
        )
        .unwrap();
    }

    // ----------------------------------------------------------------------
    // SUITE 2: WSN / 5G Backhaul 2D Random Geometric Graphs
    // ----------------------------------------------------------------------
    let mut wsn_csv = File::create(report_data_dir.join("wsn_scaling.csv")).unwrap();
    writeln!(
        wsn_csv,
        "nodes,edges,dijk_us,dijk_exp,astar_us,astar_exp,bia_us,bia_exp,bf_us,bf_exp,bfs_us,bfs_exp"
    )
    .unwrap();
    println!("\n[Suite 2] WSN / 5G Backhaul 2D Random Geometric Graphs (avg over 20 far pairs):");
    for (idx, &n) in [50_usize, 150, 400, 1000].iter().enumerate() {
        let g = build_wsn_2d(n, 9100 + idx as u64);
        let e = g.edges.len();

        // Pick 20 far-apart pairs sorted by Euclidean distance
        let mut pairs = Vec::new();
        let mut candidates: Vec<(f64, usize, usize)> = Vec::new();
        for u in (0..n).step_by((n / 20).max(1)) {
            let mut best_v = 0;
            let mut best_d2 = -1.0;
            for v in 0..n {
                let dx = g.nodes[u].x - g.nodes[v].x;
                let dy = g.nodes[u].y - g.nodes[v].y;
                let d2 = dx * dx + dy * dy;
                if d2 > best_d2 {
                    best_d2 = d2;
                    best_v = v;
                }
            }
            candidates.push((best_d2, u, best_v));
        }
        candidates.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
        for &(_, u, v) in candidates.iter().take(20) {
            pairs.push((u, v));
        }

        let iters = if n <= 150 { 15 } else if n <= 400 { 7 } else { 3 };
        let (mut sum_td, mut sum_ta, mut sum_tb, mut sum_tbf, mut sum_tbfs) = (0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut sum_ed, mut sum_ea, mut sum_eb, mut sum_ebf, mut sum_ebfs) = (0usize, 0, 0, 0, 0);

        for &(s, t) in &pairs {
            let rd = bench_sp_pair(iters, || sp_dijkstra(&g, s, t).unwrap());
            let ra = bench_sp_pair(iters, || sp_astar(&g, s, t).unwrap());
            let rb = bench_sp_pair(iters, || sp_bidirectional_astar(&g, s, t).unwrap());
            let rbf = bench_sp_pair(1.max(iters / 2), || sp_bellman_ford(&g, s, t));
            let rbfs = bench_sp_pair(iters, || sp_bfs_min_hops(&g, s, t));

            assert!(rd.2.reachable, "WSN pair {s}->{t} unreachable");
            assert_eq!(rd.2.total_cost, ra.2.total_cost, "A* mismatch");
            assert_eq!(rd.2.total_cost, rb.2.total_cost, "Bi-A* mismatch");
            assert_eq!(rd.2.total_cost, rbf.2.total_cost, "BF mismatch");

            sum_td += rd.0;
            sum_ta += ra.0;
            sum_tb += rb.0;
            sum_tbf += rbf.0;
            sum_tbfs += rbfs.0;
            sum_ed += rd.2.expanded_nodes;
            sum_ea += ra.2.expanded_nodes;
            sum_eb += rb.2.expanded_nodes;
            sum_ebf += rbf.2.expanded_nodes;
            sum_ebfs += rbfs.2.expanded_nodes;
        }

        let k = pairs.len() as f64;
        let (td, ta, tb, tbf, tbfs) = (sum_td / k, sum_ta / k, sum_tb / k, sum_tbf / k, sum_tbfs / k);
        let (ed, ea, eb, ebf, ebfs) = (
            sum_ed as f64 / k,
            sum_ea as f64 / k,
            sum_eb as f64 / k,
            sum_ebf as f64 / k,
            sum_ebfs as f64 / k,
        );

        println!(
            "  N={:>4}, E={:>4} | Dijk: {:>6.1}us ({:>5.1} exp) | A*: {:>6.1}us ({:>5.1} exp) | Bi-A*: {:>6.1}us ({:>5.1} exp) | BF: {:>8.1}us | BFS: {:>5.1}us ({:>5.1} exp)",
            n, e, td, ed, ta, ea, tb, eb, tbf, tbfs, ebfs
        );
        writeln!(
            wsn_csv,
            "{},{},{:.2},{:.1},{:.2},{:.1},{:.2},{:.1},{:.2},{:.1},{:.2},{:.1}",
            n, e, td, ed, ta, ea, tb, eb, tbf, ebf, tbfs, ebfs
        )
        .unwrap();
    }

    // ----------------------------------------------------------------------
    // SUITE 3: Negative Weights (Optical Amplifier Gain -dB) & Routing Loop
    // ----------------------------------------------------------------------
    println!("\n[Suite 3] Optical Gain (-dB) Negative Weights & Routing Loop Detection:");
    let mut g3a = NetworkGraph::new(10);
    let edges_3a: &[(usize, usize, i64)] = &[
        (0, 1, 8), (1, 2, -3), (2, 3, 7), (3, 4, -4), (4, 9, 6),
        (0, 5, 11), (5, 6, 4), (6, 7, -2), (7, 8, 5), (8, 9, 3),
        (1, 5, 5), (2, 6, 6), (3, 7, 2), (6, 4, 4),
    ];
    for &(u, v, w) in edges_3a {
        g3a.add_edge(u, v, w, 10, true);
    }
    let d3a_err = sp_dijkstra(&g3a, 0, 9);
    let a3a_err = sp_astar(&g3a, 0, 9);
    let bf3a = sp_bellman_ford(&g3a, 0, 9);
    assert!(d3a_err.is_err() && a3a_err.is_err());
    assert!(bf3a.reachable && !bf3a.negative_cycle);
    println!(
        "  3A (Valid negative -dB gain, no loop): Dijkstra={:?} | A*={:?} | Bellman-Ford cost={} dB, path={:?}",
        d3a_err.err().unwrap(),
        a3a_err.err().unwrap(),
        bf3a.total_cost.unwrap(),
        bf3a.path
    );

    let mut g3b = g3a.clone();
    // Misconfigured amplifier feedback loop: 3 -> 7 -> 6 -> 3 with net sum +2 + (-6) + (-1)? Make explicit 4 -> 2 (-4) creating 2->3(7)->4(-4)->2(-4) = -1 dB
    g3b.add_edge(4, 2, -5, 10, true);
    let bf3b = sp_bellman_ford(&g3b, 0, 9);
    assert!(bf3b.negative_cycle);
    println!(
        "  3B (Misconfigured routing loop)     : Bellman-Ford negative_cycle={}, cycle_nodes={:?}",
        bf3b.negative_cycle, bf3b.cycle_nodes
    );

    println!("\nAll benchmark invariants verified! CSV exported to report/data/.");
}
