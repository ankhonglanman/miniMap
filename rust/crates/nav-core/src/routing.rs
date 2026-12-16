//! Zero-allocation Dijkstra, A*, and Bidirectional A* shortest-path solvers.

use crate::graph::CsrGraph;
use crate::heap::QuaternaryMinHeap;

const NONE_NODE: u32 = u32::MAX;
const H_SCALE: i64 = 1_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WeightMetric {
    RoadDistanceDm = 0,
    RoadDurationDs = 1,
    HaversineDm = 2,
}

impl WeightMetric {
    pub fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(WeightMetric::RoadDistanceDm),
            1 => Some(WeightMetric::RoadDurationDs),
            2 => Some(WeightMetric::HaversineDm),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            WeightMetric::RoadDistanceDm => "road_distance_m",
            WeightMetric::RoadDurationDs => "road_duration_s",
            WeightMetric::HaversineDm => "haversine_m",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RouteStats {
    pub total_cost: u32,
    pub total_dist_dm: u32,
    pub total_dur_ds: u32,
    pub total_hv_dm: u32,
    pub expanded_nodes: u32,
}

/// Reusable scratchpad for single-directional Dijkstra and A* (0 heap allocations per query).
pub struct SearchScratch {
    g_score: Vec<u32>,
    parent: Vec<u32>,
    seen_epoch: Vec<u32>,
    closed_epoch: Vec<u32>,
    current_epoch: u32,
    heap: QuaternaryMinHeap,
    pub path_buf: Vec<u32>,
}

impl SearchScratch {
    pub fn for_graph(graph: &CsrGraph) -> Self {
        let n = graph.node_count as usize;
        Self {
            g_score: vec![u32::MAX; n],
            parent: vec![NONE_NODE; n],
            seen_epoch: vec![0; n],
            closed_epoch: vec![0; n],
            current_epoch: 0,
            heap: QuaternaryMinHeap::with_capacity((n / 4).max(64)),
            path_buf: Vec::with_capacity(256),
        }
    }

    #[inline]
    fn next_epoch(&mut self) -> u32 {
        if self.current_epoch == u32::MAX - 1 {
            self.seen_epoch.fill(0);
            self.closed_epoch.fill(0);
            self.current_epoch = 1;
        } else {
            self.current_epoch += 1;
        }
        self.heap.clear();
        self.path_buf.clear();
        self.current_epoch
    }
}

/// Reusable scratchpad for Bidirectional A* (0 heap allocations per query).
pub struct BiSearchScratch {
    g_f: Vec<u32>,
    g_b: Vec<u32>,
    parent_f: Vec<u32>,
    parent_b: Vec<u32>,
    seen_f: Vec<u32>,
    seen_b: Vec<u32>,
    closed_f: Vec<u32>,
    closed_b: Vec<u32>,
    current_epoch: u32,
    heap_f: QuaternaryMinHeap,
    heap_b: QuaternaryMinHeap,
    pub path_buf: Vec<u32>,
}

impl BiSearchScratch {
    pub fn for_graph(graph: &CsrGraph) -> Self {
        let n = graph.node_count as usize;
        Self {
            g_f: vec![u32::MAX; n],
            g_b: vec![u32::MAX; n],
            parent_f: vec![NONE_NODE; n],
            parent_b: vec![NONE_NODE; n],
            seen_f: vec![0; n],
            seen_b: vec![0; n],
            closed_f: vec![0; n],
            closed_b: vec![0; n],
            current_epoch: 0,
            heap_f: QuaternaryMinHeap::with_capacity((n / 4).max(64)),
            heap_b: QuaternaryMinHeap::with_capacity((n / 4).max(64)),
            path_buf: Vec::with_capacity(256),
        }
    }

    #[inline]
    fn next_epoch(&mut self) -> u32 {
        if self.current_epoch == u32::MAX - 1 {
            self.seen_f.fill(0);
            self.seen_b.fill(0);
            self.closed_f.fill(0);
            self.closed_b.fill(0);
            self.current_epoch = 1;
        } else {
            self.current_epoch += 1;
        }
        self.heap_f.clear();
        self.heap_b.clear();
        self.path_buf.clear();
        self.current_epoch
    }
}

/// Admissible, strictly consistent equirectangular heuristic in micro-units (`1e-6` of edge cost unit).
#[inline]
pub fn heuristic_micro(graph: &CsrGraph, u: u32, v: u32, metric: WeightMetric) -> i64 {
    if u == v {
        return 0;
    }
    let ui = u as usize;
    let vi = v as usize;
    match metric {
        WeightMetric::RoadDistanceDm => {
            if graph.dist_heuristic_scale <= 0.0 {
                return 0;
            }
            let dy = (graph.snapped_lat_e7[ui] - graph.snapped_lat_e7[vi]) as f64 * graph.ky_dm;
            let dx = (graph.snapped_lon_e7[ui] - graph.snapped_lon_e7[vi]) as f64 * graph.kx_dm;
            let flat_dm = (dx * dx + dy * dy).sqrt();
            ((flat_dm * graph.dist_heuristic_scale) * (H_SCALE as f64)).floor() as i64
        }
        WeightMetric::RoadDurationDs => {
            if graph.dur_heuristic_scale <= 0.0 || graph.max_speed_dm_per_ds <= 0.0 {
                return 0;
            }
            let dy = (graph.snapped_lat_e7[ui] - graph.snapped_lat_e7[vi]) as f64 * graph.ky_dm;
            let dx = (graph.snapped_lon_e7[ui] - graph.snapped_lon_e7[vi]) as f64 * graph.kx_dm;
            let flat_ds = (dx * dx + dy * dy).sqrt() / graph.max_speed_dm_per_ds;
            ((flat_ds * graph.dur_heuristic_scale) * (H_SCALE as f64)).floor() as i64
        }
        WeightMetric::HaversineDm => {
            if graph.hv_heuristic_scale <= 0.0 {
                return 0;
            }
            let dy = (graph.lat_e7[ui] - graph.lat_e7[vi]) as f64 * graph.ky_dm;
            let dx = (graph.lon_e7[ui] - graph.lon_e7[vi]) as f64 * graph.kx_dm;
            let flat_dm = (dx * dx + dy * dy).sqrt();
            ((flat_dm * graph.hv_heuristic_scale) * (H_SCALE as f64)).floor() as i64
        }
    }
}

#[inline]
fn fwd_weights(graph: &CsrGraph, metric: WeightMetric) -> &[u32] {
    match metric {
        WeightMetric::RoadDistanceDm => &graph.fwd_dist_dm,
        WeightMetric::RoadDurationDs => &graph.fwd_dur_ds,
        WeightMetric::HaversineDm => &graph.fwd_hv_dm,
    }
}

#[inline]
fn bwd_weights(graph: &CsrGraph, metric: WeightMetric) -> &[u32] {
    match metric {
        WeightMetric::RoadDistanceDm => &graph.bwd_dist_dm,
        WeightMetric::RoadDurationDs => &graph.bwd_dur_ds,
        WeightMetric::HaversineDm => &graph.bwd_hv_dm,
    }
}

fn summarize_path(graph: &CsrGraph, path: &[u32], metric: WeightMetric, expanded: u32) -> RouteStats {
    let mut total_dist_dm = 0_u32;
    let mut total_dur_ds = 0_u32;
    let mut total_hv_dm = 0_u32;
    for w in path.windows(2) {
        let e = graph
            .find_forward_edge(w[0], w[1])
            .expect("path edge must exist in forward CSR");
        total_dist_dm += graph.fwd_dist_dm[e];
        total_dur_ds += graph.fwd_dur_ds[e];
        total_hv_dm += graph.fwd_hv_dm[e];
    }
    let total_cost = match metric {
        WeightMetric::RoadDistanceDm => total_dist_dm,
        WeightMetric::RoadDurationDs => total_dur_ds,
        WeightMetric::HaversineDm => total_hv_dm,
    };
    RouteStats {
        total_cost,
        total_dist_dm,
        total_dur_ds,
        total_hv_dm,
        expanded_nodes: expanded,
    }
}

/// Shortest path via standard Dijkstra on CSR graph (zero allocations after scratch warm-up).
pub fn dijkstra(
    graph: &CsrGraph,
    scratch: &mut SearchScratch,
    start: u32,
    goal: u32,
    metric: WeightMetric,
) -> Option<RouteStats> {
    if start >= graph.node_count || goal >= graph.node_count {
        return None;
    }
    if start == goal {
        scratch.path_buf.clear();
        scratch.path_buf.push(start);
        return Some(RouteStats {
            total_cost: 0,
            total_dist_dm: 0,
            total_dur_ds: 0,
            total_hv_dm: 0,
            expanded_nodes: 1,
        });
    }

    let epoch = scratch.next_epoch();
    let weights = fwd_weights(graph, metric);
    let mut expanded = 0_u32;

    let s = start as usize;
    scratch.seen_epoch[s] = epoch;
    scratch.g_score[s] = 0;
    scratch.parent[s] = NONE_NODE;
    scratch.heap.push(0, start);

    let mut found = false;
    while let Some((_, u)) = scratch.heap.pop() {
        let ui = u as usize;
        if scratch.closed_epoch[ui] == epoch {
            continue;
        }
        scratch.closed_epoch[ui] = epoch;
        expanded += 1;

        if u == goal {
            found = true;
            break;
        }

        let g_u = scratch.g_score[ui];
        let e_start = graph.fwd_offsets[ui] as usize;
        let e_end = graph.fwd_offsets[ui + 1] as usize;
        for e in e_start..e_end {
            let v = graph.fwd_targets[e];
            let vi = v as usize;
            if scratch.closed_epoch[vi] == epoch {
                continue;
            }
            let cand = g_u.saturating_add(weights[e]);
            if scratch.seen_epoch[vi] != epoch || cand < scratch.g_score[vi] {
                scratch.seen_epoch[vi] = epoch;
                scratch.g_score[vi] = cand;
                scratch.parent[vi] = u;
                scratch.heap.push(cand as i64, v);
            }
        }
    }

    if !found {
        return None;
    }
    let mut cur = goal;
    while cur != NONE_NODE {
        scratch.path_buf.push(cur);
        cur = scratch.parent[cur as usize];
    }
    scratch.path_buf.reverse();
    Some(summarize_path(graph, &scratch.path_buf, metric, expanded))
}

/// Shortest path via A* with strictly consistent equirectangular heuristic.
pub fn astar(
    graph: &CsrGraph,
    scratch: &mut SearchScratch,
    start: u32,
    goal: u32,
    metric: WeightMetric,
) -> Option<RouteStats> {
    if start >= graph.node_count || goal >= graph.node_count {
        return None;
    }
    if start == goal {
        scratch.path_buf.clear();
        scratch.path_buf.push(start);
        return Some(RouteStats {
            total_cost: 0,
            total_dist_dm: 0,
            total_dur_ds: 0,
            total_hv_dm: 0,
            expanded_nodes: 1,
        });
    }

    let epoch = scratch.next_epoch();
    let weights = fwd_weights(graph, metric);
    let mut expanded = 0_u32;

    let s = start as usize;
    scratch.seen_epoch[s] = epoch;
    scratch.g_score[s] = 0;
    scratch.parent[s] = NONE_NODE;
    scratch
        .heap
        .push(heuristic_micro(graph, start, goal, metric), start);

    let mut found = false;
    while let Some((_, u)) = scratch.heap.pop() {
        let ui = u as usize;
        if scratch.closed_epoch[ui] == epoch {
            continue;
        }
        scratch.closed_epoch[ui] = epoch;
        expanded += 1;

        if u == goal {
            found = true;
            break;
        }

        let g_u = scratch.g_score[ui];
        let e_start = graph.fwd_offsets[ui] as usize;
        let e_end = graph.fwd_offsets[ui + 1] as usize;
        for e in e_start..e_end {
            let v = graph.fwd_targets[e];
            let vi = v as usize;
            if scratch.closed_epoch[vi] == epoch {
                continue;
            }
            let cand = g_u.saturating_add(weights[e]);
            if scratch.seen_epoch[vi] != epoch || cand < scratch.g_score[vi] {
                scratch.seen_epoch[vi] = epoch;
                scratch.g_score[vi] = cand;
                scratch.parent[vi] = u;
                let f = (cand as i64) * H_SCALE + heuristic_micro(graph, v, goal, metric);
                scratch.heap.push(f, v);
            }
        }
    }

    if !found {
        return None;
    }
    let mut cur = goal;
    while cur != NONE_NODE {
        scratch.path_buf.push(cur);
        cur = scratch.parent[cur as usize];
    }
    scratch.path_buf.reverse();
    Some(summarize_path(graph, &scratch.path_buf, metric, expanded))
}

/// Shortest path via Bidirectional A* using consistent average potential (exact optimal termination).
pub fn bidirectional_astar(
    graph: &CsrGraph,
    scratch: &mut BiSearchScratch,
    start: u32,
    goal: u32,
    metric: WeightMetric,
) -> Option<RouteStats> {
    if start >= graph.node_count || goal >= graph.node_count {
        return None;
    }
    if start == goal {
        scratch.path_buf.clear();
        scratch.path_buf.push(start);
        return Some(RouteStats {
            total_cost: 0,
            total_dist_dm: 0,
            total_dur_ds: 0,
            total_hv_dm: 0,
            expanded_nodes: 1,
        });
    }

    let epoch = scratch.next_epoch();
    let f_weights = fwd_weights(graph, metric);
    let b_weights = bwd_weights(graph, metric);
    let mut expanded = 0_u32;

    let s = start as usize;
    let t = goal as usize;
    scratch.seen_f[s] = epoch;
    scratch.g_f[s] = 0;
    scratch.parent_f[s] = NONE_NODE;

    scratch.seen_b[t] = epoch;
    scratch.g_b[t] = 0;
    scratch.parent_b[t] = NONE_NODE;

    let h_st = heuristic_micro(graph, start, goal, metric);
    scratch.heap_f.push(h_st, start);
    scratch.heap_b.push(h_st, goal);

    let mut best_mu: u64 = u64::MAX;
    let mut meet_node: u32 = NONE_NODE;

    while let (Some(top_f), Some(top_b)) = (scratch.heap_f.peek_key(), scratch.heap_b.peek_key()) {
        if best_mu != u64::MAX && top_f.saturating_add(top_b) >= 2 * (best_mu as i64) * H_SCALE {
            break;
        }

        if top_f <= top_b {
            let (_, u) = scratch.heap_f.pop().unwrap();
            let ui = u as usize;
            if scratch.closed_f[ui] == epoch {
                continue;
            }
            scratch.closed_f[ui] = epoch;
            expanded += 1;

            if scratch.seen_b[ui] == epoch {
                let mu = scratch.g_f[ui] as u64 + scratch.g_b[ui] as u64;
                if mu < best_mu {
                    best_mu = mu;
                    meet_node = u;
                }
            }

            let g_u = scratch.g_f[ui];
            let e_start = graph.fwd_offsets[ui] as usize;
            let e_end = graph.fwd_offsets[ui + 1] as usize;
            for e in e_start..e_end {
                let v = graph.fwd_targets[e];
                let vi = v as usize;
                if scratch.closed_f[vi] == epoch {
                    continue;
                }
                let cand = g_u.saturating_add(f_weights[e]);
                if scratch.seen_f[vi] != epoch || cand < scratch.g_f[vi] {
                    scratch.seen_f[vi] = epoch;
                    scratch.g_f[vi] = cand;
                    scratch.parent_f[vi] = u;
                    if scratch.seen_b[vi] == epoch {
                        let mu = cand as u64 + scratch.g_b[vi] as u64;
                        if mu < best_mu {
                            best_mu = mu;
                            meet_node = v;
                        }
                    }
                    let pi_f = heuristic_micro(graph, v, goal, metric)
                        - heuristic_micro(graph, start, v, metric);
                    scratch.heap_f.push(2 * (cand as i64) * H_SCALE + pi_f, v);
                }
            }
        } else {
            let (_, u) = scratch.heap_b.pop().unwrap();
            let ui = u as usize;
            if scratch.closed_b[ui] == epoch {
                continue;
            }
            scratch.closed_b[ui] = epoch;
            expanded += 1;

            if scratch.seen_f[ui] == epoch {
                let mu = scratch.g_f[ui] as u64 + scratch.g_b[ui] as u64;
                if mu < best_mu {
                    best_mu = mu;
                    meet_node = u;
                }
            }

            let g_u = scratch.g_b[ui];
            let e_start = graph.bwd_offsets[ui] as usize;
            let e_end = graph.bwd_offsets[ui + 1] as usize;
            for e in e_start..e_end {
                let v = graph.bwd_sources[e];
                let vi = v as usize;
                if scratch.closed_b[vi] == epoch {
                    continue;
                }
                let cand = g_u.saturating_add(b_weights[e]);
                if scratch.seen_b[vi] != epoch || cand < scratch.g_b[vi] {
                    scratch.seen_b[vi] = epoch;
                    scratch.g_b[vi] = cand;
                    scratch.parent_b[vi] = u;
                    if scratch.seen_f[vi] == epoch {
                        let mu = scratch.g_f[vi] as u64 + cand as u64;
                        if mu < best_mu {
                            best_mu = mu;
                            meet_node = v;
                        }
                    }
                    let pi_b = heuristic_micro(graph, start, v, metric)
                        - heuristic_micro(graph, v, goal, metric);
                    scratch.heap_b.push(2 * (cand as i64) * H_SCALE + pi_b, v);
                }
            }
        }
    }

    if best_mu == u64::MAX || meet_node == NONE_NODE {
        return None;
    }

    let mut cur = meet_node;
    while cur != NONE_NODE {
        scratch.path_buf.push(cur);
        cur = scratch.parent_f[cur as usize];
    }
    scratch.path_buf.reverse();

    let mut fwd_cur = scratch.parent_b[meet_node as usize];
    while fwd_cur != NONE_NODE {
        scratch.path_buf.push(fwd_cur);
        fwd_cur = scratch.parent_b[fwd_cur as usize];
    }

    Some(summarize_path(graph, &scratch.path_buf, metric, expanded))
}
