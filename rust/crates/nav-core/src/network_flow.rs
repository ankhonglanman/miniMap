//! Pure, trace-free shortest-path and maximum-flow solvers on general networks.
//! Zero external crate dependencies; reuses `QuaternaryMinHeap`.

use std::collections::VecDeque;

use crate::heap::QuaternaryMinHeap;

const NONE_IDX: usize = usize::MAX;
const H_SCALE: i64 = 1_000_000;
const INF_COST: i64 = i64::MAX / 4;

#[derive(Debug, Clone, Copy)]
pub struct NetworkNode {
    pub id: usize,
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct NetworkEdge {
    pub u: usize,
    pub v: usize,
    pub weight: i64,
    pub capacity: i64,
    pub directed: bool,
}

#[derive(Debug, Clone)]
pub struct ShortestPathResult {
    pub reachable: bool,
    pub total_cost: Option<i64>,
    pub hops: usize,
    pub expanded_nodes: usize,
    pub relaxations: usize,
    pub negative_cycle: bool,
    pub cycle_nodes: Vec<usize>,
    pub path: Vec<usize>,
}

#[derive(Debug, Clone)]
pub struct MaxFlowResult {
    pub max_flow: i64,
    pub min_cut_capacity: i64,
    pub min_cut_verified: bool,
    pub conservation_verified: bool,
    pub augmentations: usize,
    pub phases: usize,
    pub min_cut_s_side: Vec<usize>,
    pub min_cut_edges: Vec<(usize, usize, i64)>,
    pub edge_flows: Vec<(usize, usize, i64, i64)>,
}

/// Directed edge stored inside an adjacency list (index of original edge preserved).
#[derive(Debug, Clone, Copy)]
struct AdjEdge {
    to: usize,
    weight: i64,
}

/// Residual arc used by maximum-flow solvers.
#[derive(Debug, Clone, Copy)]
pub struct ResidualArc {
    pub to: usize,
    pub rev: usize,
    pub cap: i64,
}

/// Compact graph representation supporting both shortest-path and max-flow solvers.
#[derive(Debug, Clone)]
pub struct NetworkGraph {
    pub nodes: Vec<NetworkNode>,
    pub edges: Vec<NetworkEdge>,
    fwd: Vec<Vec<AdjEdge>>,
    bwd: Vec<Vec<AdjEdge>>,
}

impl NetworkGraph {
    pub fn new(node_count: usize) -> Self {
        let nodes = (0..node_count)
            .map(|id| NetworkNode { id, x: 0.0, y: 0.0 })
            .collect();
        Self {
            nodes,
            edges: Vec::new(),
            fwd: vec![Vec::new(); node_count],
            bwd: vec![Vec::new(); node_count],
        }
    }

    pub fn set_coords(&mut self, u: usize, x: f64, y: f64) {
        if let Some(node) = self.nodes.get_mut(u) {
            node.x = x;
            node.y = y;
        }
    }

    pub fn add_edge(&mut self, u: usize, v: usize, weight: i64, capacity: i64, directed: bool) {
        assert!(u < self.nodes.len() && v < self.nodes.len(), "Node index out of bounds");
        self.edges.push(NetworkEdge {
            u,
            v,
            weight,
            capacity,
            directed,
        });
        self.fwd[u].push(AdjEdge { to: v, weight });
        self.bwd[v].push(AdjEdge { to: u, weight });
        if !directed && u != v {
            self.fwd[v].push(AdjEdge { to: u, weight });
            self.bwd[u].push(AdjEdge { to: v, weight });
        }
    }

    #[inline]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    #[inline]
    fn euclid(&self, a: usize, b: usize) -> f64 {
        let dx = self.nodes[a].x - self.nodes[b].x;
        let dy = self.nodes[a].y - self.nodes[b].y;
        (dx * dx + dy * dy).sqrt()
    }

    /// Strict graph-wide scale guaranteeing integer triangle-inequality consistency
    /// `h(u) - h(v) <= w(u, v) * H_SCALE` in fixed micro-units.
    pub fn admissible_heuristic_scale(&self) -> f64 {
        let mut min_ratio = f64::INFINITY;
        for e in &self.edges {
            if e.u == e.v {
                continue;
            }
            if e.weight <= 0 {
                return 0.0;
            }
            let d = self.euclid(e.u, e.v);
            if d > 1e-6 {
                let numer = ((e.weight as f64) * (H_SCALE as f64) - 1.0).max(0.0);
                let ratio = numer / ((H_SCALE as f64) * d);
                if ratio < min_ratio {
                    min_ratio = ratio;
                }
            }
        }
        if !min_ratio.is_finite() {
            0.0
        } else {
            min_ratio * (1.0 - 1e-12)
        }
    }

    #[inline]
    fn heuristic_micro(&self, a: usize, b: usize, scale: f64) -> i64 {
        if a == b || scale <= 0.0 {
            return 0;
        }
        let val = self.euclid(a, b) * scale * (H_SCALE as f64);
        if val >= (i64::MAX / 8) as f64 {
            i64::MAX / 8
        } else {
            val.floor() as i64
        }
    }

    fn has_negative_weight(&self) -> bool {
        self.edges.iter().any(|e| e.weight < 0)
    }
}

fn reconstruct_path(parent: &[usize], s: usize, t: usize) -> Vec<usize> {
    let mut path = Vec::new();
    let mut cur = t;
    path.push(cur);
    while cur != s {
        cur = parent[cur];
        if cur == NONE_IDX {
            return Vec::new();
        }
        path.push(cur);
    }
    path.reverse();
    path
}

/// Standard single-source Dijkstra using a 4-ary min-heap (`QuaternaryMinHeap`).
pub fn sp_dijkstra(graph: &NetworkGraph, s: usize, t: usize) -> Result<ShortestPathResult, &'static str> {
    if graph.has_negative_weight() {
        return Err("Dijkstra requires non-negative edge weights");
    }
    let n = graph.node_count();
    if s >= n || t >= n {
        return Err("Source or target node out of bounds");
    }
    if s == t {
        return Ok(ShortestPathResult {
            reachable: true,
            total_cost: Some(0),
            hops: 0,
            expanded_nodes: 1,
            relaxations: 0,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: vec![s],
        });
    }

    let mut dist = vec![INF_COST; n];
    let mut parent = vec![NONE_IDX; n];
    let mut closed = vec![false; n];
    let mut heap = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut expanded = 0usize;
    let mut relaxations = 0usize;

    dist[s] = 0;
    heap.push(0, s as u32);

    while let Some((d_u, u_u32)) = heap.pop() {
        let u = u_u32 as usize;
        if closed[u] || d_u > dist[u] {
            continue;
        }
        closed[u] = true;
        expanded += 1;
        if u == t {
            break;
        }
        for e in &graph.fwd[u] {
            if closed[e.to] {
                continue;
            }
            relaxations += 1;
            let cand = d_u.saturating_add(e.weight);
            if cand < dist[e.to] {
                dist[e.to] = cand;
                parent[e.to] = u;
                heap.push(cand, e.to as u32);
            }
        }
    }

    if dist[t] >= INF_COST {
        return Ok(ShortestPathResult {
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            relaxations,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: Vec::new(),
        });
    }

    let path = reconstruct_path(&parent, s, t);
    let hops = path.len().saturating_sub(1);
    Ok(ShortestPathResult {
        reachable: true,
        total_cost: Some(dist[t]),
        hops,
        expanded_nodes: expanded,
        relaxations,
        negative_cycle: false,
        cycle_nodes: Vec::new(),
        path,
    })
}

/// Goal-directed A* shortest-path search using consistent micro-scaled Euclidean heuristic.
pub fn sp_astar(graph: &NetworkGraph, s: usize, t: usize) -> Result<ShortestPathResult, &'static str> {
    if graph.has_negative_weight() {
        return Err("A* requires non-negative edge weights");
    }
    let n = graph.node_count();
    if s >= n || t >= n {
        return Err("Source or target node out of bounds");
    }
    if s == t {
        return Ok(ShortestPathResult {
            reachable: true,
            total_cost: Some(0),
            hops: 0,
            expanded_nodes: 1,
            relaxations: 0,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: vec![s],
        });
    }

    let scale = graph.admissible_heuristic_scale();
    let mut g_score = vec![INF_COST; n];
    let mut parent = vec![NONE_IDX; n];
    let mut closed = vec![false; n];
    let mut heap = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut expanded = 0usize;
    let mut relaxations = 0usize;

    g_score[s] = 0;
    heap.push(graph.heuristic_micro(s, t, scale), s as u32);

    while let Some((_f_u, u_u32)) = heap.pop() {
        let u = u_u32 as usize;
        if closed[u] {
            continue;
        }
        closed[u] = true;
        expanded += 1;
        if u == t {
            break;
        }
        let g_u = g_score[u];
        for e in &graph.fwd[u] {
            if closed[e.to] {
                continue;
            }
            relaxations += 1;
            let cand = g_u.saturating_add(e.weight);
            if cand < g_score[e.to] {
                g_score[e.to] = cand;
                parent[e.to] = u;
                let f_v = cand
                    .saturating_mul(H_SCALE)
                    .saturating_add(graph.heuristic_micro(e.to, t, scale));
                heap.push(f_v, e.to as u32);
            }
        }
    }

    if g_score[t] >= INF_COST {
        return Ok(ShortestPathResult {
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            relaxations,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: Vec::new(),
        });
    }

    let path = reconstruct_path(&parent, s, t);
    let hops = path.len().saturating_sub(1);
    Ok(ShortestPathResult {
        reachable: true,
        total_cost: Some(g_score[t]),
        hops,
        expanded_nodes: expanded,
        relaxations,
        negative_cycle: false,
        cycle_nodes: Vec::new(),
        path,
    })
}

/// Bidirectional A* with consistent Goldberg-Harrelson average potential function.
pub fn sp_bidirectional_astar(
    graph: &NetworkGraph,
    s: usize,
    t: usize,
) -> Result<ShortestPathResult, &'static str> {
    if graph.has_negative_weight() {
        return Err("Bidirectional A* requires non-negative edge weights");
    }
    let n = graph.node_count();
    if s >= n || t >= n {
        return Err("Source or target node out of bounds");
    }
    if s == t {
        return Ok(ShortestPathResult {
            reachable: true,
            total_cost: Some(0),
            hops: 0,
            expanded_nodes: 1,
            relaxations: 0,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: vec![s],
        });
    }

    let scale = graph.admissible_heuristic_scale();
    let mut g_f = vec![INF_COST; n];
    let mut g_b = vec![INF_COST; n];
    let mut parent_f = vec![NONE_IDX; n];
    let mut parent_b = vec![NONE_IDX; n];
    let mut closed_f = vec![false; n];
    let mut closed_b = vec![false; n];
    let mut heap_f = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut heap_b = QuaternaryMinHeap::with_capacity(n.max(16));

    g_f[s] = 0;
    g_b[t] = 0;
    let h_st = graph.heuristic_micro(s, t, scale);
    heap_f.push(h_st, s as u32);
    heap_b.push(h_st, t as u32);

    let mut best_mu: i128 = i128::MAX;
    let mut meet = NONE_IDX;
    let mut expanded = 0usize;
    let mut relaxations = 0usize;

    while let (Some(top_f), Some(top_b)) = (heap_f.peek_key(), heap_b.peek_key()) {
        if best_mu != i128::MAX {
            let lhs = (top_f as i128).saturating_add(top_b as i128);
            let rhs = 2_i128 * best_mu * (H_SCALE as i128);
            if lhs >= rhs {
                break;
            }
        }

        if top_f <= top_b {
            let (_, u_u32) = heap_f.pop().unwrap();
            let u = u_u32 as usize;
            if closed_f[u] {
                continue;
            }
            closed_f[u] = true;
            expanded += 1;

            if g_b[u] < INF_COST {
                let mu = g_f[u] as i128 + g_b[u] as i128;
                if mu < best_mu {
                    best_mu = mu;
                    meet = u;
                }
            }

            let g_u = g_f[u];
            for e in &graph.fwd[u] {
                if closed_f[e.to] {
                    continue;
                }
                relaxations += 1;
                let cand = g_u.saturating_add(e.weight);
                if cand < g_f[e.to] {
                    g_f[e.to] = cand;
                    parent_f[e.to] = u;
                    if g_b[e.to] < INF_COST {
                        let mu = cand as i128 + g_b[e.to] as i128;
                        if mu < best_mu {
                            best_mu = mu;
                            meet = e.to;
                        }
                    }
                    let pi_f = graph.heuristic_micro(e.to, t, scale)
                        - graph.heuristic_micro(s, e.to, scale);
                    let key = cand
                        .saturating_mul(2)
                        .saturating_mul(H_SCALE)
                        .saturating_add(pi_f);
                    heap_f.push(key, e.to as u32);
                }
            }
        } else {
            let (_, u_u32) = heap_b.pop().unwrap();
            let u = u_u32 as usize;
            if closed_b[u] {
                continue;
            }
            closed_b[u] = true;
            expanded += 1;

            if g_f[u] < INF_COST {
                let mu = g_f[u] as i128 + g_b[u] as i128;
                if mu < best_mu {
                    best_mu = mu;
                    meet = u;
                }
            }

            let g_u = g_b[u];
            for e in &graph.bwd[u] {
                if closed_b[e.to] {
                    continue;
                }
                relaxations += 1;
                let cand = g_u.saturating_add(e.weight);
                if cand < g_b[e.to] {
                    g_b[e.to] = cand;
                    parent_b[e.to] = u;
                    if g_f[e.to] < INF_COST {
                        let mu = g_f[e.to] as i128 + cand as i128;
                        if mu < best_mu {
                            best_mu = mu;
                            meet = e.to;
                        }
                    }
                    let pi_b = graph.heuristic_micro(s, e.to, scale)
                        - graph.heuristic_micro(e.to, t, scale);
                    let key = cand
                        .saturating_mul(2)
                        .saturating_mul(H_SCALE)
                        .saturating_add(pi_b);
                    heap_b.push(key, e.to as u32);
                }
            }
        }
    }

    if meet == NONE_IDX || best_mu == i128::MAX {
        return Ok(ShortestPathResult {
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            relaxations,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: Vec::new(),
        });
    }

    let mut path = reconstruct_path(&parent_f, s, meet);
    let mut cur = meet;
    while cur != t {
        cur = parent_b[cur];
        if cur == NONE_IDX {
            break;
        }
        path.push(cur);
    }
    let hops = path.len().saturating_sub(1);
    Ok(ShortestPathResult {
        reachable: true,
        total_cost: Some(best_mu as i64),
        hops,
        expanded_nodes: expanded,
        relaxations,
        negative_cycle: false,
        cycle_nodes: Vec::new(),
        path,
    })
}

/// Bellman-Ford solver supporting negative edge weights and negative-cycle detection.
pub fn sp_bellman_ford(graph: &NetworkGraph, s: usize, t: usize) -> ShortestPathResult {
    let n = graph.node_count();
    let mut dist = vec![INF_COST; n];
    let mut parent = vec![NONE_IDX; n];
    dist[s] = 0;

    let mut relaxations = 0usize;
    let mut expanded = 0usize;

    for _ in 0..n.saturating_sub(1) {
        let mut changed = false;
        expanded += 1;
        for u in 0..n {
            if dist[u] >= INF_COST {
                continue;
            }
            for e in &graph.fwd[u] {
                relaxations += 1;
                let cand = dist[u].saturating_add(e.weight);
                if cand < dist[e.to] {
                    dist[e.to] = cand;
                    parent[e.to] = u;
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }

    // |V|-th pass: detect negative-weight cycle reachable from source `s`.
    let mut cycle_seed = NONE_IDX;
    for u in 0..n {
        if dist[u] >= INF_COST {
            continue;
        }
        for e in &graph.fwd[u] {
            relaxations += 1;
            if dist[u].saturating_add(e.weight) < dist[e.to] {
                parent[e.to] = u;
                cycle_seed = e.to;
                break;
            }
        }
        if cycle_seed != NONE_IDX {
            break;
        }
    }

    if cycle_seed != NONE_IDX {
        let mut x = cycle_seed;
        for _ in 0..n {
            if parent[x] == NONE_IDX {
                break;
            }
            x = parent[x];
        }
        let mut cyc = vec![x];
        let mut cur = parent[x];
        while cur != NONE_IDX && cur != x && cyc.len() <= n {
            cyc.push(cur);
            cur = parent[cur];
        }
        cyc.push(x);
        cyc.reverse();
        return ShortestPathResult {
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            relaxations,
            negative_cycle: true,
            cycle_nodes: cyc,
            path: Vec::new(),
        };
    }

    if dist[t] >= INF_COST {
        return ShortestPathResult {
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            relaxations,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: Vec::new(),
        };
    }

    let path = reconstruct_path(&parent, s, t);
    let hops = path.len().saturating_sub(1);
    ShortestPathResult {
        reachable: true,
        total_cost: Some(dist[t]),
        hops,
        expanded_nodes: expanded,
        relaxations,
        negative_cycle: false,
        cycle_nodes: Vec::new(),
        path,
    }
}

/// Unweighted Breadth-First Search (minimum hop count); also accumulates actual edge weight cost.
pub fn sp_bfs_min_hops(graph: &NetworkGraph, s: usize, t: usize) -> ShortestPathResult {
    let n = graph.node_count();
    if s == t {
        return ShortestPathResult {
            reachable: true,
            total_cost: Some(0),
            hops: 0,
            expanded_nodes: 1,
            relaxations: 0,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: vec![s],
        };
    }

    let mut visited = vec![false; n];
    let mut parent = vec![NONE_IDX; n];
    let mut parent_w = vec![0_i64; n];
    let mut q = VecDeque::with_capacity(n.max(16));
    let mut expanded = 0usize;
    let mut relaxations = 0usize;

    visited[s] = true;
    q.push_back(s);

    while let Some(u) = q.pop_front() {
        expanded += 1;
        if u == t {
            break;
        }
        for e in &graph.fwd[u] {
            relaxations += 1;
            if !visited[e.to] {
                visited[e.to] = true;
                parent[e.to] = u;
                parent_w[e.to] = e.weight;
                q.push_back(e.to);
            }
        }
    }

    if !visited[t] {
        return ShortestPathResult {
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            relaxations,
            negative_cycle: false,
            cycle_nodes: Vec::new(),
            path: Vec::new(),
        };
    }

    let mut path = Vec::new();
    let mut cur = t;
    let mut total_weight = 0_i64;
    while cur != s {
        path.push(cur);
        total_weight = total_weight.saturating_add(parent_w[cur]);
        cur = parent[cur];
    }
    path.push(s);
    path.reverse();
    let hops = path.len().saturating_sub(1);
    ShortestPathResult {
        reachable: true,
        total_cost: Some(total_weight),
        hops,
        expanded_nodes: expanded,
        relaxations,
        negative_cycle: false,
        cycle_nodes: Vec::new(),
        path,
    }
}

/// Residual graph container shared across all maximum-flow algorithms.
pub struct ResidualNetwork {
    pub adj: Vec<Vec<ResidualArc>>,
    edge_pairs: Vec<Option<(usize, usize, usize, usize, bool)>>,
}

impl ResidualNetwork {
    pub fn build(graph: &NetworkGraph) -> Result<Self, &'static str> {
        let n = graph.node_count();
        let mut adj = vec![Vec::new(); n];
        let mut edge_pairs = Vec::with_capacity(graph.edges.len());

        for e in &graph.edges {
            if e.capacity < 0 {
                return Err("Negative edge capacity in flow network");
            }
            if e.u == e.v {
                edge_pairs.push(None);
                continue;
            }
            let f_pos = adj[e.u].len();
            let r_pos = adj[e.v].len();
            adj[e.u].push(ResidualArc {
                to: e.v,
                rev: r_pos,
                cap: e.capacity,
            });
            adj[e.v].push(ResidualArc {
                to: e.u,
                rev: f_pos,
                cap: if e.directed { 0 } else { e.capacity },
            });
            edge_pairs.push(Some((e.u, f_pos, e.v, r_pos, e.directed)));
        }

        Ok(Self { adj, edge_pairs })
    }

    fn push_along_parent(&mut self, parent_v: &[usize], parent_arc: &[usize], s: usize, t: usize) -> i64 {
        let mut bottleneck = i64::MAX;
        let mut cur = t;
        while cur != s {
            let pv = parent_v[cur];
            let pa = parent_arc[cur];
            bottleneck = bottleneck.min(self.adj[pv][pa].cap);
            cur = pv;
        }
        cur = t;
        while cur != s {
            let pv = parent_v[cur];
            let pa = parent_arc[cur];
            let rev = self.adj[pv][pa].rev;
            self.adj[pv][pa].cap -= bottleneck;
            self.adj[cur][rev].cap += bottleneck;
            cur = pv;
        }
        bottleneck
    }

    pub fn finalize(
        &self,
        graph: &NetworkGraph,
        s: usize,
        t: usize,
        total_flow: i64,
        augmentations: usize,
        phases: usize,
    ) -> MaxFlowResult {
        let n = graph.node_count();
        let mut net_node_balance = vec![0_i64; n];
        let mut edge_flows = Vec::with_capacity(graph.edges.len());

        for (idx, e) in graph.edges.iter().enumerate() {
            let flow = match self.edge_pairs[idx] {
                None => 0,
                Some((u, f_pos, _v, _r_pos, true)) => {
                    let f = e.capacity - self.adj[u][f_pos].cap;
                    net_node_balance[e.u] -= f;
                    net_node_balance[e.v] += f;
                    f
                }
                Some((u, f_pos, v, r_pos, false)) => {
                    let f = (self.adj[v][r_pos].cap - self.adj[u][f_pos].cap) / 2;
                    net_node_balance[e.u] -= f;
                    net_node_balance[e.v] += f;
                    f
                }
            };
            edge_flows.push((e.u, e.v, flow, e.capacity));
        }

        let conservation_verified = net_node_balance
            .iter()
            .enumerate()
            .all(|(v, &bal)| v == s || v == t || bal == 0)
            && net_node_balance[s] == -total_flow
            && net_node_balance[t] == total_flow;

        // Extract (S, T) minimum cut by BFS on residual edges with cap > 0.
        let mut reachable = vec![false; n];
        let mut q = VecDeque::with_capacity(n);
        reachable[s] = true;
        q.push_back(s);
        while let Some(u) = q.pop_front() {
            for arc in &self.adj[u] {
                if arc.cap > 0 && !reachable[arc.to] {
                    reachable[arc.to] = true;
                    q.push_back(arc.to);
                }
            }
        }

        let s_side: Vec<usize> = (0..n).filter(|&i| reachable[i]).collect();
        let mut min_cut_edges = Vec::new();
        let mut cut_cap = 0_i64;
        for e in &graph.edges {
            let crosses = if e.directed {
                reachable[e.u] && !reachable[e.v]
            } else {
                reachable[e.u] != reachable[e.v]
            };
            if crosses {
                min_cut_edges.push((e.u, e.v, e.capacity));
                cut_cap = cut_cap.saturating_add(e.capacity);
            }
        }

        MaxFlowResult {
            max_flow: total_flow,
            min_cut_capacity: cut_cap,
            min_cut_verified: total_flow == cut_cap,
            conservation_verified,
            augmentations,
            phases,
            min_cut_s_side: s_side,
            min_cut_edges,
            edge_flows,
        }
    }
}

/// Ford-Fulkerson DFS augmenting-path solver with Min-Cut extraction and verification.
pub fn mf_ford_fulkerson(graph: &NetworkGraph, s: usize, t: usize) -> Result<MaxFlowResult, &'static str> {
    let n = graph.node_count();
    if s == t || s >= n || t >= n {
        return Err("Invalid source/target for max flow");
    }
    let mut net = ResidualNetwork::build(graph)?;
    let mut total_flow = 0_i64;
    let mut augmentations = 0_usize;

    fn dfs_augment(
        u: usize,
        t: usize,
        pushed: i64,
        adj: &mut [Vec<ResidualArc>],
        visited: &mut [u32],
        epoch: u32,
    ) -> i64 {
        if u == t {
            return pushed;
        }
        visited[u] = epoch;
        for i in 0..adj[u].len() {
            let arc = adj[u][i];
            if arc.cap > 0 && visited[arc.to] != epoch {
                let tr = dfs_augment(arc.to, t, pushed.min(arc.cap), adj, visited, epoch);
                if tr > 0 {
                    adj[u][i].cap -= tr;
                    let rev = adj[u][i].rev;
                    adj[arc.to][rev].cap += tr;
                    return tr;
                }
            }
        }
        0
    }

    let mut visited = vec![0_u32; n];
    let mut epoch = 0_u32;
    loop {
        epoch = epoch.wrapping_add(1);
        if epoch == 0 {
            visited.fill(0);
            epoch = 1;
        }
        let pushed = dfs_augment(s, t, i64::MAX, &mut net.adj, &mut visited, epoch);
        if pushed == 0 {
            break;
        }
        total_flow = total_flow.saturating_add(pushed);
        augmentations += 1;
    }

    Ok(net.finalize(graph, s, t, total_flow, augmentations, augmentations))
}

/// Edmonds-Karp BFS shortest-augmenting-path solver: O(V * E^2).
pub fn mf_edmonds_karp(graph: &NetworkGraph, s: usize, t: usize) -> Result<MaxFlowResult, &'static str> {
    let n = graph.node_count();
    if s == t || s >= n || t >= n {
        return Err("Invalid source/target for max flow");
    }
    let mut net = ResidualNetwork::build(graph)?;
    let mut total_flow = 0_i64;
    let mut augmentations = 0_usize;

    let mut parent_v = vec![NONE_IDX; n];
    let mut parent_arc = vec![NONE_IDX; n];
    let mut q = VecDeque::with_capacity(n);

    loop {
        parent_v.fill(NONE_IDX);
        q.clear();
        parent_v[s] = s;
        q.push_back(s);

        while let Some(u) = q.pop_front() {
            if u == t {
                break;
            }
            for (arc_idx, arc) in net.adj[u].iter().enumerate() {
                if arc.cap > 0 && parent_v[arc.to] == NONE_IDX {
                    parent_v[arc.to] = u;
                    parent_arc[arc.to] = arc_idx;
                    q.push_back(arc.to);
                }
            }
        }

        if parent_v[t] == NONE_IDX {
            break;
        }

        let bn = net.push_along_parent(&parent_v, &parent_arc, s, t);
        total_flow = total_flow.saturating_add(bn);
        augmentations += 1;
    }

    Ok(net.finalize(graph, s, t, total_flow, augmentations, augmentations))
}

/// Dinic blocking-flow solver (BFS level graph + current-arc DFS): O(V^2 * E).
pub fn mf_dinic(graph: &NetworkGraph, s: usize, t: usize) -> Result<MaxFlowResult, &'static str> {
    let n = graph.node_count();
    if s == t || s >= n || t >= n {
        return Err("Invalid source/target for max flow");
    }
    let mut net = ResidualNetwork::build(graph)?;
    let mut level = vec![-1_i32; n];
    let mut ptr = vec![0_usize; n];
    let mut q = VecDeque::with_capacity(n);
    let mut total_flow = 0_i64;
    let mut augmentations = 0_usize;
    let mut phases = 0_usize;

    fn dfs_blocking(
        u: usize,
        t: usize,
        pushed: i64,
        adj: &mut [Vec<ResidualArc>],
        level: &[i32],
        ptr: &mut [usize],
        augmentations: &mut usize,
    ) -> i64 {
        if pushed == 0 || u == t {
            if u == t && pushed > 0 {
                *augmentations += 1;
            }
            return pushed;
        }
        while ptr[u] < adj[u].len() {
            let idx = ptr[u];
            let arc = adj[u][idx];
            if level[arc.to] == level[u] + 1 && arc.cap > 0 {
                let tr = dfs_blocking(
                    arc.to,
                    t,
                    pushed.min(arc.cap),
                    adj,
                    level,
                    ptr,
                    augmentations,
                );
                if tr > 0 {
                    adj[u][idx].cap -= tr;
                    let rev = adj[u][idx].rev;
                    adj[arc.to][rev].cap += tr;
                    return tr;
                }
            }
            ptr[u] += 1;
        }
        0
    }

    loop {
        level.fill(-1);
        q.clear();
        level[s] = 0;
        q.push_back(s);

        while let Some(u) = q.pop_front() {
            for arc in &net.adj[u] {
                if arc.cap > 0 && level[arc.to] < 0 {
                    level[arc.to] = level[u] + 1;
                    q.push_back(arc.to);
                }
            }
        }

        if level[t] < 0 {
            break;
        }

        phases += 1;
        ptr.fill(0);
        loop {
            let pushed = dfs_blocking(
                s,
                t,
                i64::MAX,
                &mut net.adj,
                &level,
                &mut ptr,
                &mut augmentations,
            );
            if pushed == 0 {
                break;
            }
            total_flow = total_flow.saturating_add(pushed);
        }
    }

    Ok(net.finalize(graph, s, t, total_flow, augmentations, phases))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::algo_demo::{DemoAlgorithm, DemoGraph};

    struct Lcg(u64);
    impl Lcg {
        fn next_u64(&mut self) -> u64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            self.0
        }
        fn range(&mut self, lo: i64, hi: i64) -> i64 {
            let span = (hi - lo + 1) as u64;
            lo + (self.next_u64() % span) as i64
        }
    }

    #[test]
    fn cross_verify_120_random_graphs_against_demo_solvers() {
        let mut rng = Lcg(20261216);
        for case_idx in 0..120 {
            let n = rng.range(4, 14) as usize;
            let m = rng.range(n as i64, (n * 3) as i64) as usize;
            let directed = case_idx % 2 == 0;
            let allow_neg = case_idx % 5 == 0 && directed;

            let mut ng = NetworkGraph::new(n);
            let mut dg = DemoGraph::new();
            let mut ids = Vec::with_capacity(n);
            for i in 0..n {
                let x = rng.range(0, 1000) as f64;
                let y = rng.range(0, 1000) as f64;
                ng.set_coords(i, x, y);
                ids.push(dg.add_vertex(&format!("N{i}"), x, y));
            }

            for _ in 0..m {
                let u = rng.range(0, (n - 1) as i64) as usize;
                let v = rng.range(0, (n - 1) as i64) as usize;
                let w = if allow_neg {
                    rng.range(-15, 60)
                } else {
                    rng.range(1, 100)
                };
                let c = rng.range(1, 50);
                ng.add_edge(u, v, w, c, directed);
                dg.add_edge(ids[u], ids[v], w, c, directed);
            }

            let s = 0;
            let t = n - 1;
            let sid = ids[s];
            let tid = ids[t];

            if !allow_neg {
                let r_d = sp_dijkstra(&ng, s, t).unwrap();
                let r_a = sp_astar(&ng, s, t).unwrap();
                let r_b = sp_bidirectional_astar(&ng, s, t).unwrap();
                let r_bf = sp_bellman_ford(&ng, s, t);
                let ref_d = dg.run_algorithm(DemoAlgorithm::Dijkstra, sid, tid);
                assert_eq!(r_d.reachable, ref_d.reachable, "case {case_idx} reachable");
                assert_eq!(r_d.total_cost, ref_d.total_cost, "case {case_idx} dijkstra cost");
                assert_eq!(r_d.total_cost, r_a.total_cost, "case {case_idx} astar cost");
                assert_eq!(r_d.total_cost, r_b.total_cost, "case {case_idx} bi_astar cost");
                assert_eq!(r_d.total_cost, r_bf.total_cost, "case {case_idx} bf cost");

                let r_bfs = sp_bfs_min_hops(&ng, s, t);
                let ref_bfs = dg.run_algorithm(DemoAlgorithm::BfsUnweighted, sid, tid);
                assert_eq!(r_bfs.reachable, ref_bfs.reachable, "case {case_idx} bfs reach");
                if r_bfs.reachable {
                    assert_eq!(r_bfs.hops, ref_bfs.hops, "case {case_idx} bfs hops");
                }
            } else {
                if ng.has_negative_weight() {
                    assert!(sp_dijkstra(&ng, s, t).is_err());
                } else {
                    assert!(sp_dijkstra(&ng, s, t).is_ok());
                }
                let r_bf = sp_bellman_ford(&ng, s, t);
                let ref_bf = dg.run_algorithm(DemoAlgorithm::BellmanFord, sid, tid);
                assert_eq!(r_bf.negative_cycle, ref_bf.negative_cycle, "case {case_idx} neg cyc");
                assert_eq!(r_bf.total_cost, ref_bf.total_cost, "case {case_idx} bf neg cost");
            }

            let f_ff = mf_ford_fulkerson(&ng, s, t).unwrap();
            let f_ek = mf_edmonds_karp(&ng, s, t).unwrap();
            let f_dn = mf_dinic(&ng, s, t).unwrap();
            let ref_ek = dg.run_algorithm(DemoAlgorithm::EdmondsKarp, sid, tid);

            assert_eq!(Some(f_ff.max_flow), ref_ek.max_flow, "case {case_idx} ff flow");
            assert_eq!(f_ff.max_flow, f_ek.max_flow, "case {case_idx} ek flow");
            assert_eq!(f_ff.max_flow, f_dn.max_flow, "case {case_idx} dinic flow");
            assert!(f_ff.min_cut_verified && f_ff.conservation_verified, "case {case_idx} ff invariants");
            assert!(f_ek.min_cut_verified && f_ek.conservation_verified, "case {case_idx} ek invariants");
            assert!(f_dn.min_cut_verified && f_dn.conservation_verified, "case {case_idx} dn invariants");
        }
    }
}
