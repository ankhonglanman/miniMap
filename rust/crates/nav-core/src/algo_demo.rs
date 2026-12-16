//! Interactive graph model, step-traced shortest-path solvers, and max-flow / min-cut solvers.

use std::collections::{HashMap, VecDeque};
use std::time::Instant;

use crate::heap::QuaternaryMinHeap;

const H_SCALE: i64 = 1_000_000;
const NONE_IDX: usize = usize::MAX;
const MAX_TRACE_STEPS: usize = 600;

#[derive(Debug, Clone)]
pub struct DemoVertex {
    pub id: u32,
    pub label: String,
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone)]
pub struct DemoEdge {
    pub id: u32,
    pub u: u32,
    pub v: u32,
    pub weight: i64,
    pub capacity: i64,
    pub directed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DemoAlgorithm {
    Dijkstra = 0,
    AStar = 1,
    BidirectionalAStar = 2,
    BellmanFord = 3,
    BfsUnweighted = 4,
    EdmondsKarp = 10,
    Dinic = 11,
    FordFulkerson = 12,
}

impl DemoAlgorithm {
    pub fn from_code(code: i32) -> Option<Self> {
        match code {
            0 => Some(Self::Dijkstra),
            1 => Some(Self::AStar),
            2 => Some(Self::BidirectionalAStar),
            3 => Some(Self::BellmanFord),
            4 => Some(Self::BfsUnweighted),
            10 => Some(Self::EdmondsKarp),
            11 => Some(Self::Dinic),
            12 => Some(Self::FordFulkerson),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Dijkstra => "Dijkstra",
            Self::AStar => "A*",
            Self::BidirectionalAStar => "A* Hai chiều",
            Self::BellmanFord => "Bellman-Ford",
            Self::BfsUnweighted => "BFS (Ít cạnh nhất)",
            Self::EdmondsKarp => "Edmonds-Karp (BFS)",
            Self::Dinic => "Dinic (Đồ thị tầng)",
            Self::FordFulkerson => "Ford-Fulkerson (DFS)",
        }
    }

    pub fn is_max_flow(self) -> bool {
        matches!(self, Self::EdmondsKarp | Self::Dinic | Self::FordFulkerson)
    }
}

#[derive(Debug, Clone, Default)]
pub struct AlgoStep {
    pub step_index: usize,
    pub kind: String,
    pub title: String,
    pub description: String,
    pub active_vertex: Option<u32>,
    pub active_edge: Option<u32>,
    pub settled: Vec<u32>,
    pub settled_backward: Vec<u32>,
    pub frontier: Vec<u32>,
    pub distances: Vec<(u32, i64)>,
    pub path_vertices: Vec<u32>,
    pub path_edges: Vec<u32>,
    pub edge_flows: Vec<(u32, i64)>,
    pub levels: Vec<(u32, i32)>,
    pub bottleneck: Option<i64>,
    pub total_flow: i64,
    pub min_cut_s_side: Vec<u32>,
    pub min_cut_edges: Vec<u32>,
}

#[derive(Debug, Clone)]
pub struct AlgoRunResult {
    pub ok: bool,
    pub algorithm_code: i32,
    pub algorithm_name: String,
    pub category: String,
    pub error: Option<String>,
    pub reachable: bool,
    pub total_cost: Option<i64>,
    pub hops: usize,
    pub expanded_nodes: usize,
    pub heuristic_scale: f64,
    pub negative_cycle: bool,
    pub path_vertices: Vec<u32>,
    pub path_edges: Vec<u32>,
    pub max_flow: Option<i64>,
    pub min_cut_capacity: Option<i64>,
    pub min_cut_verified: bool,
    pub augmentations: usize,
    pub edge_flows: Vec<(u32, i64)>,
    pub min_cut_s_side: Vec<u32>,
    pub min_cut_edges: Vec<u32>,
    pub runtime_us: f64,
    pub steps: Vec<AlgoStep>,
}

#[derive(Debug, Clone)]
struct CompactGraph<'a> {
    vertices: Vec<&'a DemoVertex>,
    edges: Vec<&'a DemoEdge>,
    id_to_idx: HashMap<u32, usize>,
    /// `(neighbor_idx, weight, edge_idx)`
    fwd: Vec<Vec<(usize, i64, usize)>>,
    /// `(prev_idx, weight, edge_idx)`
    bwd: Vec<Vec<(usize, i64, usize)>>,
}

impl<'a> CompactGraph<'a> {
    fn build(graph: &'a DemoGraph) -> Self {
        let mut vertices: Vec<&DemoVertex> = graph.vertices.iter().collect();
        vertices.sort_by_key(|v| v.id);
        let mut id_to_idx = HashMap::with_capacity(vertices.len());
        for (idx, v) in vertices.iter().enumerate() {
            id_to_idx.insert(v.id, idx);
        }

        let mut edges: Vec<&DemoEdge> = graph.edges.iter().collect();
        edges.sort_by_key(|e| e.id);

        let n = vertices.len();
        let mut fwd = vec![Vec::new(); n];
        let mut bwd = vec![Vec::new(); n];
        for (e_idx, e) in edges.iter().enumerate() {
            let Some(&ui) = id_to_idx.get(&e.u) else { continue };
            let Some(&vi) = id_to_idx.get(&e.v) else { continue };
            fwd[ui].push((vi, e.weight, e_idx));
            bwd[vi].push((ui, e.weight, e_idx));
            if !e.directed && ui != vi {
                fwd[vi].push((ui, e.weight, e_idx));
                bwd[ui].push((vi, e.weight, e_idx));
            }
        }

        Self {
            vertices,
            edges,
            id_to_idx,
            fwd,
            bwd,
        }
    }

    #[inline]
    fn euclid(&self, a: usize, b: usize) -> f64 {
        let dx = self.vertices[a].x - self.vertices[b].x;
        let dy = self.vertices[a].y - self.vertices[b].y;
        (dx * dx + dy * dy).sqrt()
    }

    /// Strict graph-wide scale guaranteeing exact integer triangle-inequality consistency
    /// `h(u) - h(v) <= w(u, v) * H_SCALE` in `QuaternaryMinHeap` micro-units.
    fn admissible_heuristic_scale(&self) -> f64 {
        let mut min_ratio = f64::INFINITY;
        for e in &self.edges {
            let ui = self.id_to_idx[&e.u];
            let vi = self.id_to_idx[&e.v];
            if ui == vi {
                continue;
            }
            if e.weight <= 0 {
                return 0.0;
            }
            let d = self.euclid(ui, vi);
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
}

#[derive(Debug, Clone, Default)]
pub struct DemoGraph {
    vertices: Vec<DemoVertex>,
    edges: Vec<DemoEdge>,
    next_vertex_id: u32,
    next_edge_id: u32,
}

impl DemoGraph {
    pub fn new() -> Self {
        Self {
            vertices: Vec::new(),
            edges: Vec::new(),
            next_vertex_id: 1,
            next_edge_id: 1,
        }
    }

    pub fn clear(&mut self) {
        self.vertices.clear();
        self.edges.clear();
        self.next_vertex_id = 1;
        self.next_edge_id = 1;
    }

    pub fn vertices(&self) -> &[DemoVertex] {
        &self.vertices
    }

    pub fn edges(&self) -> &[DemoEdge] {
        &self.edges
    }

    pub fn add_vertex(&mut self, label: &str, x: f64, y: f64) -> u32 {
        let id = self.next_vertex_id.max(1);
        self.next_vertex_id = id.saturating_add(1);
        let clean_label = if label.trim().is_empty() {
            format!("V{id}")
        } else {
            label.trim().to_string()
        };
        self.vertices.push(DemoVertex {
            id,
            label: clean_label,
            x,
            y,
        });
        id
    }

    pub fn move_vertex(&mut self, id: u32, x: f64, y: f64) -> bool {
        if let Some(v) = self.vertices.iter_mut().find(|v| v.id == id) {
            v.x = x;
            v.y = y;
            true
        } else {
            false
        }
    }

    pub fn rename_vertex(&mut self, id: u32, label: &str) -> bool {
        if let Some(v) = self.vertices.iter_mut().find(|v| v.id == id) {
            let trimmed = label.trim();
            if !trimmed.is_empty() {
                v.label = trimmed.to_string();
            }
            true
        } else {
            false
        }
    }

    pub fn remove_vertex(&mut self, id: u32) -> bool {
        let before = self.vertices.len();
        self.vertices.retain(|v| v.id != id);
        if self.vertices.len() == before {
            return false;
        }
        self.edges.retain(|e| e.u != id && e.v != id);
        true
    }

    pub fn add_edge(
        &mut self,
        u: u32,
        v: u32,
        weight: i64,
        capacity: i64,
        directed: bool,
    ) -> Option<u32> {
        if capacity < 0 {
            return None;
        }
        if !self.vertices.iter().any(|vt| vt.id == u) || !self.vertices.iter().any(|vt| vt.id == v)
        {
            return None;
        }
        let id = self.next_edge_id.max(1);
        self.next_edge_id = id.saturating_add(1);
        self.edges.push(DemoEdge {
            id,
            u,
            v,
            weight,
            capacity,
            directed,
        });
        Some(id)
    }

    pub fn update_edge(&mut self, id: u32, weight: i64, capacity: i64, directed: bool) -> bool {
        if capacity < 0 {
            return false;
        }
        if let Some(e) = self.edges.iter_mut().find(|e| e.id == id) {
            e.weight = weight;
            e.capacity = capacity;
            e.directed = directed;
            true
        } else {
            false
        }
    }

    pub fn reverse_edge(&mut self, id: u32) -> bool {
        if let Some(e) = self.edges.iter_mut().find(|e| e.id == id) {
            std::mem::swap(&mut e.u, &mut e.v);
            true
        } else {
            false
        }
    }

    pub fn remove_edge(&mut self, id: u32) -> bool {
        let before = self.edges.len();
        self.edges.retain(|e| e.id != id);
        self.edges.len() < before
    }

    pub fn run_algorithm(&self, algo: DemoAlgorithm, source_id: u32, target_id: u32) -> AlgoRunResult {
        let t0 = Instant::now();
        let cg = CompactGraph::build(self);
        let category = if algo.is_max_flow() {
            "max_flow"
        } else {
            "shortest_path"
        }
        .to_string();

        let (Some(&s), Some(&t)) = (cg.id_to_idx.get(&source_id), cg.id_to_idx.get(&target_id))
        else {
            return AlgoRunResult {
                ok: false,
                algorithm_code: algo as i32,
                algorithm_name: algo.name().to_string(),
                category,
                error: Some("Đỉnh Nguồn (S) hoặc Đích (T) không tồn tại trong đồ thị.".to_string()),
                reachable: false,
                total_cost: None,
                hops: 0,
                expanded_nodes: 0,
                heuristic_scale: 0.0,
                negative_cycle: false,
                path_vertices: Vec::new(),
                path_edges: Vec::new(),
                max_flow: None,
                min_cut_capacity: None,
                min_cut_verified: false,
                augmentations: 0,
                edge_flows: Vec::new(),
                min_cut_s_side: Vec::new(),
                min_cut_edges: Vec::new(),
                runtime_us: t0.elapsed().as_secs_f64() * 1e6,
                steps: Vec::new(),
            };
        };

        let mut res = match algo {
            DemoAlgorithm::Dijkstra => run_dijkstra(&cg, s, t),
            DemoAlgorithm::AStar => run_astar(&cg, s, t),
            DemoAlgorithm::BidirectionalAStar => run_bidirectional_astar(&cg, s, t),
            DemoAlgorithm::BellmanFord => run_bellman_ford(&cg, s, t),
            DemoAlgorithm::BfsUnweighted => run_bfs_unweighted(&cg, s, t),
            DemoAlgorithm::EdmondsKarp => run_edmonds_karp(&cg, s, t),
            DemoAlgorithm::Dinic => run_dinic(&cg, s, t),
            DemoAlgorithm::FordFulkerson => run_ford_fulkerson(&cg, s, t),
        };
        res.runtime_us = t0.elapsed().as_secs_f64() * 1e6;
        res
    }

    pub fn run_algorithm_json(&self, algo_code: i32, source_id: u32, target_id: u32) -> String {
        match DemoAlgorithm::from_code(algo_code) {
            Some(algo) => serialize_run_result(&self.run_algorithm(algo, source_id, target_id)),
            None => format!(
                "{{\"ok\":false,\"error\":\"Không hỗ trợ mã thuật toán {algo_code}\",\"steps\":[]}}"
            ),
        }
    }

    pub fn compare_all_json(&self, category_code: i32, source_id: u32, target_id: u32) -> String {
        let algos: &[DemoAlgorithm] = if category_code == 1 {
            &[
                DemoAlgorithm::EdmondsKarp,
                DemoAlgorithm::Dinic,
                DemoAlgorithm::FordFulkerson,
            ]
        } else {
            &[
                DemoAlgorithm::Dijkstra,
                DemoAlgorithm::AStar,
                DemoAlgorithm::BidirectionalAStar,
                DemoAlgorithm::BellmanFord,
                DemoAlgorithm::BfsUnweighted,
            ]
        };

        let results: Vec<AlgoRunResult> = algos
            .iter()
            .map(|&a| self.run_algorithm(a, source_id, target_id))
            .collect();

        let all_match = if category_code == 1 {
            let valid: Vec<i64> = results
                .iter()
                .filter(|r| r.ok)
                .filter_map(|r| r.max_flow)
                .collect();
            !valid.is_empty()
                && valid.len() == results.len()
                && valid.windows(2).all(|w| w[0] == w[1])
                && results.iter().all(|r| r.min_cut_verified)
        } else {
            // Optimal weighted solvers (exclude BFS min-hop if weighted optimality differs)
            let weighted: Vec<(bool, Option<i64>)> = results
                .iter()
                .filter(|r| r.algorithm_code != DemoAlgorithm::BfsUnweighted as i32 && r.ok)
                .map(|r| (r.reachable, r.total_cost))
                .collect();
            !weighted.is_empty() && weighted.windows(2).all(|w| w[0] == w[1])
        };

        let mut out = String::from("{");
        out.push_str(&format!(
            "\"category\":{},",
            escape_json(if category_code == 1 {
                "max_flow"
            } else {
                "shortest_path"
            })
        ));
        out.push_str(&format!("\"all_optimal_match\":{all_match},\"results\":["));
        for (i, r) in results.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&serialize_summary_entry(r));
        }
        out.push_str("]}");
        out
    }
}

fn error_result(algo: DemoAlgorithm, msg: &str) -> AlgoRunResult {
    AlgoRunResult {
        ok: false,
        algorithm_code: algo as i32,
        algorithm_name: algo.name().to_string(),
        category: if algo.is_max_flow() {
            "max_flow"
        } else {
            "shortest_path"
        }
        .to_string(),
        error: Some(msg.to_string()),
        reachable: false,
        total_cost: None,
        hops: 0,
        expanded_nodes: 0,
        heuristic_scale: 0.0,
        negative_cycle: false,
        path_vertices: Vec::new(),
        path_edges: Vec::new(),
        max_flow: None,
        min_cut_capacity: None,
        min_cut_verified: false,
        augmentations: 0,
        edge_flows: Vec::new(),
        min_cut_s_side: Vec::new(),
        min_cut_edges: Vec::new(),
        runtime_us: 0.0,
        steps: Vec::new(),
    }
}

fn collect_distances(cg: &CompactGraph, dist: &[i64]) -> Vec<(u32, i64)> {
    cg.vertices
        .iter()
        .enumerate()
        .filter_map(|(i, v)| {
            if dist[i] < i64::MAX / 4 {
                Some((v.id, dist[i]))
            } else {
                None
            }
        })
        .collect()
}

fn collect_flag_ids(cg: &CompactGraph, flags: &[bool]) -> Vec<u32> {
    cg.vertices
        .iter()
        .enumerate()
        .filter_map(|(i, v)| if flags[i] { Some(v.id) } else { None })
        .collect()
}

fn reconstruct_path(
    cg: &CompactGraph,
    parent_v: &[usize],
    parent_e: &[usize],
    start: usize,
    goal: usize,
) -> (Vec<u32>, Vec<u32>) {
    let mut vs = Vec::new();
    let mut es = Vec::new();
    let mut cur = goal;
    let mut guard = 0;
    while cur != NONE_IDX && guard <= cg.vertices.len() {
        vs.push(cg.vertices[cur].id);
        if cur == start {
            break;
        }
        let pe = parent_e[cur];
        if pe == NONE_IDX {
            break;
        }
        es.push(cg.edges[pe].id);
        cur = parent_v[cur];
        guard += 1;
    }
    vs.reverse();
    es.reverse();
    (vs, es)
}

fn push_step(steps: &mut Vec<AlgoStep>, mut step: AlgoStep) {
    if steps.len() >= MAX_TRACE_STEPS {
        return;
    }
    step.step_index = steps.len();
    steps.push(step);
}

fn check_non_negative_weights(cg: &CompactGraph) -> Option<String> {
    for e in &cg.edges {
        if e.weight < 0 {
            let lu = &cg.vertices[cg.id_to_idx[&e.u]].label;
            let lv = &cg.vertices[cg.id_to_idx[&e.v]].label;
            return Some(format!(
                "Phát hiện cạnh trọng số âm ({}) tại {lu} -> {lv}. Hãy dùng Bellman-Ford.",
                e.weight
            ));
        }
    }
    None
}

fn run_dijkstra(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    if let Some(err) = check_non_negative_weights(cg) {
        return error_result(DemoAlgorithm::Dijkstra, &err);
    }

    let n = cg.vertices.len();
    let inf = i64::MAX / 4;
    let mut dist = vec![inf; n];
    let mut parent_v = vec![NONE_IDX; n];
    let mut parent_e = vec![NONE_IDX; n];
    let mut closed = vec![false; n];
    let mut in_frontier = vec![false; n];
    let mut heap = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut steps = Vec::new();
    let mut expanded = 0_usize;

    dist[s] = 0;
    in_frontier[s] = true;
    heap.push(0, s as u32);

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!("Khởi tạo Dijkstra tại {}", cg.vertices[s].label),
            description: format!("Đặt d({}) = 0 và đưa vào hàng đợi ưu tiên min-heap.", cg.vertices[s].label),
            active_vertex: Some(cg.vertices[s].id),
            frontier: vec![cg.vertices[s].id],
            distances: vec![(cg.vertices[s].id, 0)],
            ..Default::default()
        },
    );

    let mut found = false;
    while let Some((d_u, u_u32)) = heap.pop() {
        let u = u_u32 as usize;
        if closed[u] {
            continue;
        }
        closed[u] = true;
        in_frontier[u] = false;
        expanded += 1;

        let u_label = &cg.vertices[u].label;
        if u == t {
            found = true;
            push_step(
                &mut steps,
                AlgoStep {
                    kind: "pop".into(),
                    title: format!("Tới đích {u_label} (d = {d_u})"),
                    description: format!("Lấy đỉnh đích {u_label} ra khỏi heap với chi phí tối ưu = {d_u}."),
                    active_vertex: Some(cg.vertices[u].id),
                    settled: collect_flag_ids(cg, &closed),
                    frontier: collect_flag_ids(cg, &in_frontier),
                    distances: collect_distances(cg, &dist),
                    ..Default::default()
                },
            );
            break;
        }

        let mut relaxed_notes = Vec::new();
        for &(v, w, e_idx) in &cg.fwd[u] {
            if closed[v] {
                continue;
            }
            let cand = dist[u].saturating_add(w);
            if cand < dist[v] {
                dist[v] = cand;
                parent_v[v] = u;
                parent_e[v] = e_idx;
                in_frontier[v] = true;
                heap.push(cand, v as u32);
                relaxed_notes.push(format!("{}={cand}", cg.vertices[v].label));
            }
        }

        let desc = if relaxed_notes.is_empty() {
            format!("Cố định {u_label} (d = {d_u}); không cải thiện thêm đỉnh kề nào.")
        } else {
            format!(
                "Cố định {u_label} (d = {d_u}); cập nhật {}.",
                relaxed_notes.join(", ")
            )
        };
        push_step(
            &mut steps,
            AlgoStep {
                kind: "pop".into(),
                title: format!("Duyệt {u_label} (d = {d_u})"),
                description: desc,
                active_vertex: Some(cg.vertices[u].id),
                active_edge: if parent_e[u] != NONE_IDX {
                    Some(cg.edges[parent_e[u]].id)
                } else {
                    None
                },
                settled: collect_flag_ids(cg, &closed),
                frontier: collect_flag_ids(cg, &in_frontier),
                distances: collect_distances(cg, &dist),
                ..Default::default()
            },
        );
    }

    let (path_vertices, path_edges) = if found {
        reconstruct_path(cg, &parent_v, &parent_e, s, t)
    } else {
        (Vec::new(), Vec::new())
    };
    let total_cost = if found { Some(dist[t]) } else { None };
    let hops = path_edges.len();

    push_step(
        &mut steps,
        AlgoStep {
            kind: "done".into(),
            title: if found {
                format!("Chi phí tối ưu = {}", dist[t])
            } else {
                "Không thể đi tới đích".into()
            },
            description: if found {
                format!(
                    "Dijkstra hoàn tất sau {expanded} lần mở rộng: chi phí = {}, qua {hops} cạnh.",
                    dist[t]
                )
            } else {
                format!(
                    "Không có đường đi từ {} tới {}.",
                    cg.vertices[s].label, cg.vertices[t].label
                )
            },
            settled: collect_flag_ids(cg, &closed),
            distances: collect_distances(cg, &dist),
            path_vertices: path_vertices.clone(),
            path_edges: path_edges.clone(),
            ..Default::default()
        },
    );

    AlgoRunResult {
        ok: true,
        algorithm_code: DemoAlgorithm::Dijkstra as i32,
        algorithm_name: DemoAlgorithm::Dijkstra.name().to_string(),
        category: "shortest_path".into(),
        error: None,
        reachable: found,
        total_cost,
        hops,
        expanded_nodes: expanded,
        heuristic_scale: 0.0,
        negative_cycle: false,
        path_vertices,
        path_edges,
        max_flow: None,
        min_cut_capacity: None,
        min_cut_verified: false,
        augmentations: 0,
        edge_flows: Vec::new(),
        min_cut_s_side: Vec::new(),
        min_cut_edges: Vec::new(),
        runtime_us: 0.0,
        steps,
    }
}

fn run_astar(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    if let Some(err) = check_non_negative_weights(cg) {
        return error_result(DemoAlgorithm::AStar, &err);
    }

    let n = cg.vertices.len();
    let inf = i64::MAX / 4;
    let scale = cg.admissible_heuristic_scale();
    let mut dist = vec![inf; n];
    let mut parent_v = vec![NONE_IDX; n];
    let mut parent_e = vec![NONE_IDX; n];
    let mut closed = vec![false; n];
    let mut in_frontier = vec![false; n];
    let mut heap = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut steps = Vec::new();
    let mut expanded = 0_usize;

    dist[s] = 0;
    in_frontier[s] = true;
    let h0 = cg.heuristic_micro(s, t, scale);
    heap.push(h0, s as u32);

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!("Khởi tạo A* tại {}", cg.vertices[s].label),
            description: format!(
                "Hệ số khả chấp = {scale:.4}; h({}) = {:.2}.",
                cg.vertices[s].label,
                h0 as f64 / H_SCALE as f64
            ),
            active_vertex: Some(cg.vertices[s].id),
            frontier: vec![cg.vertices[s].id],
            distances: vec![(cg.vertices[s].id, 0)],
            ..Default::default()
        },
    );

    let mut found = false;
    while let Some((f_u, u_u32)) = heap.pop() {
        let u = u_u32 as usize;
        if closed[u] {
            continue;
        }
        closed[u] = true;
        in_frontier[u] = false;
        expanded += 1;

        let g_u = dist[u];
        let u_label = &cg.vertices[u].label;
        if u == t {
            found = true;
            push_step(
                &mut steps,
                AlgoStep {
                    kind: "pop".into(),
                    title: format!("Tới đích {u_label} (g = {g_u})"),
                    description: format!("Lấy đỉnh đích {u_label} với tổng chi phí tối ưu = {g_u}."),
                    active_vertex: Some(cg.vertices[u].id),
                    settled: collect_flag_ids(cg, &closed),
                    frontier: collect_flag_ids(cg, &in_frontier),
                    distances: collect_distances(cg, &dist),
                    ..Default::default()
                },
            );
            break;
        }

        let mut relaxed = Vec::new();
        for &(v, w, e_idx) in &cg.fwd[u] {
            if closed[v] {
                continue;
            }
            let cand = g_u.saturating_add(w);
            if cand < dist[v] {
                dist[v] = cand;
                parent_v[v] = u;
                parent_e[v] = e_idx;
                in_frontier[v] = true;
                let hv = cg.heuristic_micro(v, t, scale);
                let f = cand.saturating_mul(H_SCALE).saturating_add(hv);
                heap.push(f, v as u32);
                relaxed.push(format!(
                    "{}(g={cand},f={:.1})",
                    cg.vertices[v].label,
                    f as f64 / H_SCALE as f64
                ));
            }
        }

        push_step(
            &mut steps,
            AlgoStep {
                kind: "pop".into(),
                title: format!(
                    "Duyệt {u_label} (g={g_u}, f={:.2})",
                    f_u as f64 / H_SCALE as f64
                ),
                description: if relaxed.is_empty() {
                    format!("Cố định {u_label}; không có đỉnh kề cải thiện.")
                } else {
                    format!("Cố định {u_label}; cập nhật {}.", relaxed.join(", "))
                },
                active_vertex: Some(cg.vertices[u].id),
                active_edge: if parent_e[u] != NONE_IDX {
                    Some(cg.edges[parent_e[u]].id)
                } else {
                    None
                },
                settled: collect_flag_ids(cg, &closed),
                frontier: collect_flag_ids(cg, &in_frontier),
                distances: collect_distances(cg, &dist),
                ..Default::default()
            },
        );
    }

    let (path_vertices, path_edges) = if found {
        reconstruct_path(cg, &parent_v, &parent_e, s, t)
    } else {
        (Vec::new(), Vec::new())
    };
    let total_cost = if found { Some(dist[t]) } else { None };
    let hops = path_edges.len();

    push_step(
        &mut steps,
        AlgoStep {
            kind: "done".into(),
            title: if found {
                format!("A* tối ưu = {}", dist[t])
            } else {
                "Không thể đi tới đích".into()
            },
            description: if found {
                format!(
                    "A* hoàn tất sau {expanded} lần mở rộng (hệ số={scale:.4}): chi phí = {}, {hops} cạnh.",
                    dist[t]
                )
            } else {
                format!(
                    "Không có đường đi từ {} tới {}.",
                    cg.vertices[s].label, cg.vertices[t].label
                )
            },
            settled: collect_flag_ids(cg, &closed),
            distances: collect_distances(cg, &dist),
            path_vertices: path_vertices.clone(),
            path_edges: path_edges.clone(),
            ..Default::default()
        },
    );

    AlgoRunResult {
        ok: true,
        algorithm_code: DemoAlgorithm::AStar as i32,
        algorithm_name: DemoAlgorithm::AStar.name().to_string(),
        category: "shortest_path".into(),
        error: None,
        reachable: found,
        total_cost,
        hops,
        expanded_nodes: expanded,
        heuristic_scale: scale,
        negative_cycle: false,
        path_vertices,
        path_edges,
        max_flow: None,
        min_cut_capacity: None,
        min_cut_verified: false,
        augmentations: 0,
        edge_flows: Vec::new(),
        min_cut_s_side: Vec::new(),
        min_cut_edges: Vec::new(),
        runtime_us: 0.0,
        steps,
    }
}

fn run_bidirectional_astar(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    if let Some(err) = check_non_negative_weights(cg) {
        return error_result(DemoAlgorithm::BidirectionalAStar, &err);
    }

    let scale = cg.admissible_heuristic_scale();
    if s == t {
        let sid = cg.vertices[s].id;
        return AlgoRunResult {
            ok: true,
            algorithm_code: DemoAlgorithm::BidirectionalAStar as i32,
            algorithm_name: DemoAlgorithm::BidirectionalAStar.name().to_string(),
            category: "shortest_path".into(),
            error: None,
            reachable: true,
            total_cost: Some(0),
            hops: 0,
            expanded_nodes: 1,
            heuristic_scale: scale,
            negative_cycle: false,
            path_vertices: vec![sid],
            path_edges: Vec::new(),
            max_flow: None,
            min_cut_capacity: None,
            min_cut_verified: false,
            augmentations: 0,
            edge_flows: Vec::new(),
            min_cut_s_side: Vec::new(),
            min_cut_edges: Vec::new(),
            runtime_us: 0.0,
            steps: vec![AlgoStep {
                step_index: 0,
                kind: "done".into(),
                title: "Nguồn trùng Đích (chi phí = 0)".into(),
                description: format!("{} -> {} có chi phí bằng 0.", cg.vertices[s].label, cg.vertices[t].label),
                settled: vec![sid],
                distances: vec![(sid, 0)],
                path_vertices: vec![sid],
                ..Default::default()
            }],
        };
    }

    let n = cg.vertices.len();
    let inf = i64::MAX / 4;
    let mut g_f = vec![inf; n];
    let mut g_b = vec![inf; n];
    let mut parent_f_v = vec![NONE_IDX; n];
    let mut parent_f_e = vec![NONE_IDX; n];
    let mut parent_b_v = vec![NONE_IDX; n];
    let mut parent_b_e = vec![NONE_IDX; n];
    let mut closed_f = vec![false; n];
    let mut closed_b = vec![false; n];
    let mut frontier = vec![false; n];
    let mut heap_f = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut heap_b = QuaternaryMinHeap::with_capacity(n.max(16));
    let mut steps = Vec::new();
    let mut expanded = 0_usize;

    g_f[s] = 0;
    g_b[t] = 0;
    frontier[s] = true;
    frontier[t] = true;

    let h_st = cg.heuristic_micro(s, t, scale);
    heap_f.push(h_st, s as u32);
    heap_b.push(h_st, t as u32);

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!(
                "Bắt đầu A* Hai chiều: {} <-> {}",
                cg.vertices[s].label, cg.vertices[t].label
            ),
            description: format!("Chạy xuôi từ {}, chạy ngược từ {}; hệ số = {scale:.4}.", cg.vertices[s].label, cg.vertices[t].label),
            frontier: vec![cg.vertices[s].id, cg.vertices[t].id],
            distances: vec![(cg.vertices[s].id, 0)],
            ..Default::default()
        },
    );

    let mut best_mu: i128 = i128::MAX;
    let mut meet_node = NONE_IDX;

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
            frontier[u] = false;
            expanded += 1;

            if g_b[u] < inf {
                let mu = g_f[u] as i128 + g_b[u] as i128;
                if mu < best_mu {
                    best_mu = mu;
                    meet_node = u;
                }
            }

            let g_u = g_f[u];
            for &(v, w, e_idx) in &cg.fwd[u] {
                if closed_f[v] {
                    continue;
                }
                let cand = g_u.saturating_add(w);
                if cand < g_f[v] {
                    g_f[v] = cand;
                    parent_f_v[v] = u;
                    parent_f_e[v] = e_idx;
                    frontier[v] = true;
                    if g_b[v] < inf {
                        let mu = cand as i128 + g_b[v] as i128;
                        if mu < best_mu {
                            best_mu = mu;
                            meet_node = v;
                        }
                    }
                    let pi_f = cg.heuristic_micro(v, t, scale) - cg.heuristic_micro(s, v, scale);
                    let key = cand
                        .saturating_mul(2)
                        .saturating_mul(H_SCALE)
                        .saturating_add(pi_f);
                    heap_f.push(key, v as u32);
                }
            }

            push_step(
                &mut steps,
                AlgoStep {
                    kind: "pop".into(),
                    title: format!("Duyệt xuôi {} (g_f={})", cg.vertices[u].label, g_u),
                    description: if best_mu < i128::MAX {
                        format!(
                            "Mở rộng chiều xuôi {}; cận trên gặp nhau tốt nhất mu = {best_mu}.",
                            cg.vertices[u].label
                        )
                    } else {
                        format!("Mở rộng chiều xuôi {}.", cg.vertices[u].label)
                    },
                    active_vertex: Some(cg.vertices[u].id),
                    settled: collect_flag_ids(cg, &closed_f),
                    settled_backward: collect_flag_ids(cg, &closed_b),
                    frontier: collect_flag_ids(cg, &frontier),
                    distances: collect_distances(cg, &g_f),
                    ..Default::default()
                },
            );
        } else {
            let (_, u_u32) = heap_b.pop().unwrap();
            let u = u_u32 as usize;
            if closed_b[u] {
                continue;
            }
            closed_b[u] = true;
            frontier[u] = false;
            expanded += 1;

            if g_f[u] < inf {
                let mu = g_f[u] as i128 + g_b[u] as i128;
                if mu < best_mu {
                    best_mu = mu;
                    meet_node = u;
                }
            }

            let g_u = g_b[u];
            for &(v, w, e_idx) in &cg.bwd[u] {
                if closed_b[v] {
                    continue;
                }
                let cand = g_u.saturating_add(w);
                if cand < g_b[v] {
                    g_b[v] = cand;
                    parent_b_v[v] = u;
                    parent_b_e[v] = e_idx;
                    frontier[v] = true;
                    if g_f[v] < inf {
                        let mu = g_f[v] as i128 + cand as i128;
                        if mu < best_mu {
                            best_mu = mu;
                            meet_node = v;
                        }
                    }
                    let pi_b = cg.heuristic_micro(s, v, scale) - cg.heuristic_micro(v, t, scale);
                    let key = cand
                        .saturating_mul(2)
                        .saturating_mul(H_SCALE)
                        .saturating_add(pi_b);
                    heap_b.push(key, v as u32);
                }
            }

            push_step(
                &mut steps,
                AlgoStep {
                    kind: "pop".into(),
                    title: format!("Duyệt ngược {} (g_b={})", cg.vertices[u].label, g_u),
                    description: if best_mu < i128::MAX {
                        format!(
                            "Mở rộng chiều ngược {}; cận trên gặp nhau tốt nhất mu = {best_mu}.",
                            cg.vertices[u].label
                        )
                    } else {
                        format!("Mở rộng chiều ngược {}.", cg.vertices[u].label)
                    },
                    active_vertex: Some(cg.vertices[u].id),
                    settled: collect_flag_ids(cg, &closed_f),
                    settled_backward: collect_flag_ids(cg, &closed_b),
                    frontier: collect_flag_ids(cg, &frontier),
                    distances: collect_distances(cg, &g_f),
                    ..Default::default()
                },
            );
        }
    }

    let found = best_mu < i128::MAX && meet_node != NONE_IDX;
    let (path_vertices, path_edges) = if found {
        let (mut vs, mut es) = reconstruct_path(cg, &parent_f_v, &parent_f_e, s, meet_node);
        let mut cur = meet_node;
        let mut guard = 0;
        while cur != t && guard <= n {
            let next_v = parent_b_v[cur];
            let next_e = parent_b_e[cur];
            if next_v == NONE_IDX || next_e == NONE_IDX {
                break;
            }
            es.push(cg.edges[next_e].id);
            vs.push(cg.vertices[next_v].id);
            cur = next_v;
            guard += 1;
        }
        (vs, es)
    } else {
        (Vec::new(), Vec::new())
    };
    let total_cost = if found { Some(best_mu as i64) } else { None };
    let hops = path_edges.len();

    push_step(
        &mut steps,
        AlgoStep {
            kind: "done".into(),
            title: if found {
                format!(
                    "Gặp nhau tại {} — chi phí = {}",
                    cg.vertices[meet_node].label, best_mu
                )
            } else {
                "Không thể đi tới đích".into()
            },
            description: if found {
                format!("A* Hai chiều gặp nhau tại {} sau tổng {expanded} lần mở rộng.", cg.vertices[meet_node].label)
            } else {
                format!("Không có đường đi từ {} tới {}.", cg.vertices[s].label, cg.vertices[t].label)
            },
            active_vertex: if found {
                Some(cg.vertices[meet_node].id)
            } else {
                None
            },
            settled: collect_flag_ids(cg, &closed_f),
            settled_backward: collect_flag_ids(cg, &closed_b),
            distances: collect_distances(cg, &g_f),
            path_vertices: path_vertices.clone(),
            path_edges: path_edges.clone(),
            ..Default::default()
        },
    );

    AlgoRunResult {
        ok: true,
        algorithm_code: DemoAlgorithm::BidirectionalAStar as i32,
        algorithm_name: DemoAlgorithm::BidirectionalAStar.name().to_string(),
        category: "shortest_path".into(),
        error: None,
        reachable: found,
        total_cost,
        hops,
        expanded_nodes: expanded,
        heuristic_scale: scale,
        negative_cycle: false,
        path_vertices,
        path_edges,
        max_flow: None,
        min_cut_capacity: None,
        min_cut_verified: false,
        augmentations: 0,
        edge_flows: Vec::new(),
        min_cut_s_side: Vec::new(),
        min_cut_edges: Vec::new(),
        runtime_us: 0.0,
        steps,
    }
}

fn run_bellman_ford(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    let n = cg.vertices.len();
    let inf = i64::MAX / 4;
    let mut dist = vec![inf; n];
    let mut parent_v = vec![NONE_IDX; n];
    let mut parent_e = vec![NONE_IDX; n];
    let mut steps = Vec::new();
    let mut expanded = 0_usize;

    dist[s] = 0;
    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!("Khởi tạo Bellman-Ford tại {}", cg.vertices[s].label),
            description: format!("Hỗ trợ cạnh âm. Thực hiện tối đa {} vòng nới lỏng.", n.saturating_sub(1)),
            active_vertex: Some(cg.vertices[s].id),
            distances: vec![(cg.vertices[s].id, 0)],
            ..Default::default()
        },
    );

    for pass in 1..n {
        let mut changed = 0_usize;
        for u in 0..n {
            if dist[u] >= inf {
                continue;
            }
            for &(v, w, e_idx) in &cg.fwd[u] {
                expanded += 1;
                let cand = dist[u].saturating_add(w);
                if cand < dist[v] {
                    dist[v] = cand;
                    parent_v[v] = u;
                    parent_e[v] = e_idx;
                    changed += 1;
                }
            }
        }
        push_step(
            &mut steps,
            AlgoStep {
                kind: "pass".into(),
                title: format!("Vòng {pass}/{}: {changed} cập nhật", n.saturating_sub(1)),
                description: if changed == 0 {
                    format!("Không có cạnh nào giảm thêm ở vòng {pass}; dừng sớm.")
                } else {
                    format!("Đã nới lỏng {changed} cạnh ở vòng {pass}.")
                },
                distances: collect_distances(cg, &dist),
                ..Default::default()
            },
        );
        if changed == 0 {
            break;
        }
    }

    // Check negative cycle reachable from source
    let mut neg_cycle_start = NONE_IDX;
    for u in 0..n {
        if dist[u] >= inf {
            continue;
        }
        for &(v, w, e_idx) in &cg.fwd[u] {
            if dist[u].saturating_add(w) < dist[v] {
                parent_v[v] = u;
                parent_e[v] = e_idx;
                neg_cycle_start = v;
                break;
            }
        }
        if neg_cycle_start != NONE_IDX {
            break;
        }
    }

    if neg_cycle_start != NONE_IDX {
        let mut y = neg_cycle_start;
        for _ in 0..n {
            if parent_v[y] == NONE_IDX {
                break;
            }
            y = parent_v[y];
        }
        let mut cyc_v = Vec::new();
        let mut cyc_e = Vec::new();
        let mut cur = y;
        for _ in 0..=n {
            cyc_v.push(cg.vertices[cur].id);
            let pe = parent_e[cur];
            if pe != NONE_IDX {
                cyc_e.push(cg.edges[pe].id);
            }
            cur = parent_v[cur];
            if cur == y || cur == NONE_IDX {
                if cur == y {
                    cyc_v.push(cg.vertices[cur].id);
                }
                break;
            }
        }
        cyc_v.reverse();
        cyc_e.reverse();

        push_step(
            &mut steps,
            AlgoStep {
                kind: "negative_cycle".into(),
                title: "Phát hiện chu trình âm!".into(),
                description: "Tồn tại chu trình tổng trọng số âm đi tới được từ Nguồn; đường đi ngắn nhất không xác định.".into(),
                distances: collect_distances(cg, &dist),
                path_vertices: cyc_v.clone(),
                path_edges: cyc_e.clone(),
                ..Default::default()
            },
        );

        return AlgoRunResult {
            ok: false,
            algorithm_code: DemoAlgorithm::BellmanFord as i32,
            algorithm_name: DemoAlgorithm::BellmanFord.name().to_string(),
            category: "shortest_path".into(),
            error: Some("Phát hiện chu trình âm đi được từ Nguồn (không có đường ngắn nhất).".into()),
            reachable: false,
            total_cost: None,
            hops: 0,
            expanded_nodes: expanded,
            heuristic_scale: 0.0,
            negative_cycle: true,
            path_vertices: cyc_v,
            path_edges: cyc_e,
            max_flow: None,
            min_cut_capacity: None,
            min_cut_verified: false,
            augmentations: 0,
            edge_flows: Vec::new(),
            min_cut_s_side: Vec::new(),
            min_cut_edges: Vec::new(),
            runtime_us: 0.0,
            steps,
        };
    }

    let found = dist[t] < inf;
    let (path_vertices, path_edges) = if found {
        reconstruct_path(cg, &parent_v, &parent_e, s, t)
    } else {
        (Vec::new(), Vec::new())
    };
    let total_cost = if found { Some(dist[t]) } else { None };
    let hops = path_edges.len();

    push_step(
        &mut steps,
        AlgoStep {
            kind: "done".into(),
            title: if found {
                format!("Bellman-Ford chi phí = {}", dist[t])
            } else {
                "Không thể đi tới đích".into()
            },
            description: if found {
                format!("Xác nhận không có chu trình âm; chi phí = {}, qua {hops} cạnh.", dist[t])
            } else {
                format!("Không có đường đi từ {} tới {}.", cg.vertices[s].label, cg.vertices[t].label)
            },
            distances: collect_distances(cg, &dist),
            path_vertices: path_vertices.clone(),
            path_edges: path_edges.clone(),
            ..Default::default()
        },
    );

    AlgoRunResult {
        ok: true,
        algorithm_code: DemoAlgorithm::BellmanFord as i32,
        algorithm_name: DemoAlgorithm::BellmanFord.name().to_string(),
        category: "shortest_path".into(),
        error: None,
        reachable: found,
        total_cost,
        hops,
        expanded_nodes: expanded,
        heuristic_scale: 0.0,
        negative_cycle: false,
        path_vertices,
        path_edges,
        max_flow: None,
        min_cut_capacity: None,
        min_cut_verified: false,
        augmentations: 0,
        edge_flows: Vec::new(),
        min_cut_s_side: Vec::new(),
        min_cut_edges: Vec::new(),
        runtime_us: 0.0,
        steps,
    }
}

fn run_bfs_unweighted(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    let n = cg.vertices.len();
    let mut visited = vec![false; n];
    let mut level = vec![-1_i32; n];
    let mut parent_v = vec![NONE_IDX; n];
    let mut parent_e = vec![NONE_IDX; n];
    let mut q = VecDeque::new();
    let mut steps = Vec::new();
    let mut expanded = 0_usize;

    visited[s] = true;
    level[s] = 0;
    q.push_back(s);

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!("BFS lớp 0 tại {}", cg.vertices[s].label),
            description: "Tìm đường đi ít cạnh nhất (bỏ qua trọng số cạnh).".into(),
            active_vertex: Some(cg.vertices[s].id),
            frontier: vec![cg.vertices[s].id],
            levels: vec![(cg.vertices[s].id, 0)],
            ..Default::default()
        },
    );

    let mut found = s == t;
    while let Some(u) = q.pop_front() {
        expanded += 1;
        if u == t {
            found = true;
            break;
        }
        let mut newly = Vec::new();
        for &(v, _, e_idx) in &cg.fwd[u] {
            if !visited[v] {
                visited[v] = true;
                level[v] = level[u] + 1;
                parent_v[v] = u;
                parent_e[v] = e_idx;
                q.push_back(v);
                newly.push(cg.vertices[v].label.clone());
                if v == t {
                    found = true;
                }
            }
        }
        let lvls: Vec<(u32, i32)> = cg
            .vertices
            .iter()
            .enumerate()
            .filter_map(|(i, v)| if level[i] >= 0 { Some((v.id, level[i])) } else { None })
            .collect();
        let frontier: Vec<u32> = q.iter().map(|&idx| cg.vertices[idx].id).collect();
        push_step(
            &mut steps,
            AlgoStep {
                kind: "wave".into(),
                title: format!("Mở rộng {} (bước {})", cg.vertices[u].label, level[u]),
                description: if newly.is_empty() {
                    format!("Đã thăm {} (bước {}); không phát hiện đỉnh mới.", cg.vertices[u].label, level[u])
                } else {
                    format!("Đã thăm {} (bước {}); phát hiện {}.", cg.vertices[u].label, level[u], newly.join(", "))
                },
                active_vertex: Some(cg.vertices[u].id),
                settled: collect_flag_ids(cg, &visited),
                frontier,
                levels: lvls,
                ..Default::default()
            },
        );
        if found && u == t {
            break;
        }
    }

    let (path_vertices, path_edges) = if found {
        reconstruct_path(cg, &parent_v, &parent_e, s, t)
    } else {
        (Vec::new(), Vec::new())
    };
    let hops = path_edges.len();
    let total_cost = if found {
        let mut sum = 0_i64;
        for &eid in &path_edges {
            if let Some(e) = cg.edges.iter().find(|e| e.id == eid) {
                sum = sum.saturating_add(e.weight);
            }
        }
        Some(sum)
    } else {
        None
    };

    let lvls: Vec<(u32, i32)> = cg
        .vertices
        .iter()
        .enumerate()
        .filter_map(|(i, v)| if level[i] >= 0 { Some((v.id, level[i])) } else { None })
        .collect();
    push_step(
        &mut steps,
        AlgoStep {
            kind: "done".into(),
            title: if found {
                format!("Ít cạnh nhất = {hops} bước (tổng w = {})", total_cost.unwrap_or(0))
            } else {
                "Không thể đi tới đích".into()
            },
            description: "BFS đảm bảo số cạnh ít nhất (tổng trọng số có thể lớn hơn Dijkstra).".into(),
            settled: collect_flag_ids(cg, &visited),
            levels: lvls,
            path_vertices: path_vertices.clone(),
            path_edges: path_edges.clone(),
            ..Default::default()
        },
    );

    AlgoRunResult {
        ok: true,
        algorithm_code: DemoAlgorithm::BfsUnweighted as i32,
        algorithm_name: DemoAlgorithm::BfsUnweighted.name().to_string(),
        category: "shortest_path".into(),
        error: None,
        reachable: found,
        total_cost,
        hops,
        expanded_nodes: expanded,
        heuristic_scale: 0.0,
        negative_cycle: false,
        path_vertices,
        path_edges,
        max_flow: None,
        min_cut_capacity: None,
        min_cut_verified: false,
        augmentations: 0,
        edge_flows: Vec::new(),
        min_cut_s_side: Vec::new(),
        min_cut_edges: Vec::new(),
        runtime_us: 0.0,
        steps,
    }
}

// ============================================================================
// Max Flow & Min-Cut Solvers
// ============================================================================

#[derive(Debug, Clone)]
struct FlowArc {
    to: usize,
    rev: usize,
    cap: i64,
    orig_edge_idx: usize,
}

struct FlowNetwork {
    adj: Vec<Vec<FlowArc>>,
    edge_pairs: Vec<Option<(usize, usize, usize, usize, bool)>>,
}

impl FlowNetwork {
    fn build(cg: &CompactGraph) -> Result<Self, String> {
        let n = cg.vertices.len();
        let mut adj = vec![Vec::new(); n];
        let mut edge_pairs = Vec::with_capacity(cg.edges.len());

        for (e_idx, e) in cg.edges.iter().enumerate() {
            if e.capacity < 0 {
                return Err(format!("Dung lượng âm trên cạnh #{}.", e.id));
            }
            let u = cg.id_to_idx[&e.u];
            let v = cg.id_to_idx[&e.v];
            if u == v {
                edge_pairs.push(None);
                continue;
            }
            let f_pos = adj[u].len();
            let r_pos = adj[v].len();
            adj[u].push(FlowArc {
                to: v,
                rev: r_pos,
                cap: e.capacity,
                orig_edge_idx: e_idx,
            });
            adj[v].push(FlowArc {
                to: u,
                rev: f_pos,
                cap: if e.directed { 0 } else { e.capacity },
                orig_edge_idx: e_idx,
            });
            edge_pairs.push(Some((u, f_pos, v, r_pos, e.directed)));
        }

        Ok(Self { adj, edge_pairs })
    }

    fn compute_edge_flows(&self, cg: &CompactGraph) -> Vec<(u32, i64)> {
        let mut out = Vec::with_capacity(cg.edges.len());
        for (e_idx, e) in cg.edges.iter().enumerate() {
            let flow = match self.edge_pairs[e_idx] {
                None => 0,
                Some((u, f_pos, _v, _r_pos, true)) => e.capacity - self.adj[u][f_pos].cap,
                Some((u, f_pos, v, r_pos, false)) => {
                    let rev_cap = self.adj[v][r_pos].cap;
                    let fwd_cap = self.adj[u][f_pos].cap;
                    (rev_cap - fwd_cap) / 2
                }
            };
            out.push((e.id, flow));
        }
        out
    }

    fn compute_min_cut(&self, cg: &CompactGraph, s: usize) -> (Vec<u32>, Vec<u32>, i64) {
        let n = cg.vertices.len();
        let mut reachable = vec![false; n];
        let mut q = VecDeque::new();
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

        let s_side: Vec<u32> = cg
            .vertices
            .iter()
            .enumerate()
            .filter_map(|(i, v)| if reachable[i] { Some(v.id) } else { None })
            .collect();

        let mut cut_edges = Vec::new();
        let mut cut_cap = 0_i64;
        for e in &cg.edges {
            let ui = cg.id_to_idx[&e.u];
            let vi = cg.id_to_idx[&e.v];
            let crosses = if e.directed {
                reachable[ui] && !reachable[vi]
            } else {
                reachable[ui] != reachable[vi]
            };
            if crosses {
                cut_edges.push(e.id);
                cut_cap = cut_cap.saturating_add(e.capacity);
            }
        }

        (s_side, cut_edges, cut_cap)
    }
}

fn push_flow_along_path(
    net: &mut FlowNetwork,
    parent_v: &[usize],
    parent_arc: &[usize],
    s: usize,
    t: usize,
    cg: &CompactGraph,
) -> (i64, Vec<u32>, Vec<u32>) {
    let mut bottleneck = i64::MAX;
    let mut cur = t;
    while cur != s {
        let pv = parent_v[cur];
        let pa = parent_arc[cur];
        bottleneck = bottleneck.min(net.adj[pv][pa].cap);
        cur = pv;
    }

    let mut p_vs = Vec::new();
    let mut p_es = Vec::new();
    cur = t;
    while cur != s {
        p_vs.push(cg.vertices[cur].id);
        let pv = parent_v[cur];
        let pa = parent_arc[cur];
        let rev = net.adj[pv][pa].rev;
        let orig_e = net.adj[pv][pa].orig_edge_idx;
        p_es.push(cg.edges[orig_e].id);
        net.adj[pv][pa].cap -= bottleneck;
        net.adj[cur][rev].cap += bottleneck;
        cur = pv;
    }
    p_vs.push(cg.vertices[s].id);
    p_vs.reverse();
    p_es.reverse();
    (bottleneck, p_vs, p_es)
}

fn finish_max_flow(
    algo: DemoAlgorithm,
    cg: &CompactGraph,
    net: &FlowNetwork,
    s: usize,
    total_flow: i64,
    augmentations: usize,
    expanded: usize,
    mut steps: Vec<AlgoStep>,
) -> AlgoRunResult {
    let edge_flows = net.compute_edge_flows(cg);
    let (s_side, cut_edges, cut_cap) = net.compute_min_cut(cg, s);
    let verified = total_flow == cut_cap;

    push_step(
        &mut steps,
        AlgoStep {
            kind: "min_cut".into(),
            title: format!("Luồng cực đại = {total_flow} | Lát cắt = {cut_cap}"),
            description: if verified {
                format!(
                    "{}: Kiểm chứng Luồng cực đại = Lát cắt cực tiểu = {total_flow} (qua {} cạnh cắt).",
                    algo.name(),
                    cut_edges.len()
                )
            } else {
                format!("Sai lệch luồng: flow={total_flow}, cut={cut_cap}")
            },
            edge_flows: edge_flows.clone(),
            total_flow,
            min_cut_s_side: s_side.clone(),
            min_cut_edges: cut_edges.clone(),
            ..Default::default()
        },
    );

    AlgoRunResult {
        ok: true,
        algorithm_code: algo as i32,
        algorithm_name: algo.name().to_string(),
        category: "max_flow".into(),
        error: None,
        reachable: total_flow > 0,
        total_cost: None,
        hops: 0,
        expanded_nodes: expanded,
        heuristic_scale: 0.0,
        negative_cycle: false,
        path_vertices: Vec::new(),
        path_edges: Vec::new(),
        max_flow: Some(total_flow),
        min_cut_capacity: Some(cut_cap),
        min_cut_verified: verified,
        augmentations,
        edge_flows,
        min_cut_s_side: s_side,
        min_cut_edges: cut_edges,
        runtime_us: 0.0,
        steps,
    }
}

fn run_edmonds_karp(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    if s == t {
        return error_result(
            DemoAlgorithm::EdmondsKarp,
            "Nguồn (S) và Đích (T) phải khác nhau khi tính Luồng cực đại.",
        );
    }
    let mut net = match FlowNetwork::build(cg) {
        Ok(n) => n,
        Err(e) => return error_result(DemoAlgorithm::EdmondsKarp, &e),
    };

    let n = cg.vertices.len();
    let mut steps = Vec::new();
    let mut total_flow = 0_i64;
    let mut augmentations = 0_usize;
    let mut expanded = 0_usize;

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!(
                "Khởi tạo Edmonds-Karp: {} -> {}",
                cg.vertices[s].label, cg.vertices[t].label
            ),
            description: "Tìm đường tăng luồng ít cạnh nhất trên đồ thị thặng dư bằng BFS.".into(),
            edge_flows: net.compute_edge_flows(cg),
            ..Default::default()
        },
    );

    loop {
        let mut parent_v = vec![NONE_IDX; n];
        let mut parent_arc = vec![NONE_IDX; n];
        let mut q = VecDeque::new();
        parent_v[s] = s;
        q.push_back(s);

        while let Some(u) = q.pop_front() {
            expanded += 1;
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

        let (bn, p_vs, p_es) = push_flow_along_path(&mut net, &parent_v, &parent_arc, s, t, cg);
        total_flow = total_flow.saturating_add(bn);
        augmentations += 1;

        push_step(
            &mut steps,
            AlgoStep {
                kind: "augment".into(),
                title: format!("Tăng luồng #{augmentations}: +{bn} (Tổng = {total_flow})"),
                description: format!("BFS tìm thấy đường tăng luồng qua {} cạnh với nút thắt {bn}.", p_es.len()),
                path_vertices: p_vs,
                path_edges: p_es,
                edge_flows: net.compute_edge_flows(cg),
                bottleneck: Some(bn),
                total_flow,
                ..Default::default()
            },
        );
    }

    finish_max_flow(
        DemoAlgorithm::EdmondsKarp,
        cg,
        &net,
        s,
        total_flow,
        augmentations,
        expanded,
        steps,
    )
}

fn dinic_dfs(
    u: usize,
    t: usize,
    pushed: i64,
    level: &[i32],
    iter_ptr: &mut [usize],
    net: &mut FlowNetwork,
    path_vs: &mut Vec<u32>,
    path_es: &mut Vec<u32>,
    cg: &CompactGraph,
) -> Option<i64> {
    if pushed == 0 {
        return None;
    }
    if u == t {
        return Some(pushed);
    }
    let deg = net.adj[u].len();
    while iter_ptr[u] < deg {
        let idx = iter_ptr[u];
        let to = net.adj[u][idx].to;
        let cap = net.adj[u][idx].cap;
        let rev = net.adj[u][idx].rev;
        let orig_e = net.adj[u][idx].orig_edge_idx;

        if cap > 0 && level[u] + 1 == level[to] {
            if let Some(tr) = dinic_dfs(
                to,
                t,
                pushed.min(cap),
                level,
                iter_ptr,
                net,
                path_vs,
                path_es,
                cg,
            ) {
                net.adj[u][idx].cap -= tr;
                net.adj[to][rev].cap += tr;
                path_vs.push(cg.vertices[to].id);
                path_es.push(cg.edges[orig_e].id);
                return Some(tr);
            }
        }
        iter_ptr[u] += 1;
    }
    None
}

fn run_dinic(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    if s == t {
        return error_result(
            DemoAlgorithm::Dinic,
            "Nguồn (S) và Đích (T) phải khác nhau khi tính Luồng cực đại.",
        );
    }
    let mut net = match FlowNetwork::build(cg) {
        Ok(n) => n,
        Err(e) => return error_result(DemoAlgorithm::Dinic, &e),
    };

    let n = cg.vertices.len();
    let mut steps = Vec::new();
    let mut total_flow = 0_i64;
    let mut augmentations = 0_usize;
    let mut expanded = 0_usize;
    let mut phase = 0_usize;

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!(
                "Khởi tạo Dinic: {} -> {}",
                cg.vertices[s].label, cg.vertices[t].label
            ),
            description: "Dựng đồ thị tầng bằng BFS rồi đẩy luồng chặn bằng DFS.".into(),
            edge_flows: net.compute_edge_flows(cg),
            ..Default::default()
        },
    );

    loop {
        let mut level = vec![-1_i32; n];
        let mut q = VecDeque::new();
        level[s] = 0;
        q.push_back(s);

        while let Some(u) = q.pop_front() {
            expanded += 1;
            for arc in &net.adj[u] {
                if arc.cap > 0 && level[arc.to] == -1 {
                    level[arc.to] = level[u] + 1;
                    q.push_back(arc.to);
                }
            }
        }

        if level[t] == -1 {
            break;
        }
        phase += 1;
        let lvl_pairs: Vec<(u32, i32)> = cg
            .vertices
            .iter()
            .enumerate()
            .filter_map(|(i, v)| if level[i] >= 0 { Some((v.id, level[i])) } else { None })
            .collect();

        push_step(
            &mut steps,
            AlgoStep {
                kind: "level_graph".into(),
                title: format!("Pha {phase}: Đồ thị tầng (đích mức {})", level[t]),
                description: format!(
                    "BFS dựng đồ thị tầng gồm {} đỉnh đi tới được.",
                    lvl_pairs.len()
                ),
                edge_flows: net.compute_edge_flows(cg),
                levels: lvl_pairs.clone(),
                total_flow,
                ..Default::default()
            },
        );

        let mut iter_ptr = vec![0_usize; n];
        loop {
            let mut p_vs = Vec::new();
            let mut p_es = Vec::new();
            let Some(tr) = dinic_dfs(
                s,
                t,
                i64::MAX,
                &level,
                &mut iter_ptr,
                &mut net,
                &mut p_vs,
                &mut p_es,
                cg,
            ) else {
                break;
            };
            p_vs.push(cg.vertices[s].id);
            p_vs.reverse();
            p_es.reverse();

            total_flow = total_flow.saturating_add(tr);
            augmentations += 1;
            push_step(
                &mut steps,
                AlgoStep {
                    kind: "augment".into(),
                    title: format!("Pha {phase} Đẩy #{augmentations}: +{tr} (Tổng = {total_flow})"),
                    description: format!("DFS luồng chặn đẩy thêm +{tr} trên đồ thị tầng."),
                    path_vertices: p_vs,
                    path_edges: p_es,
                    edge_flows: net.compute_edge_flows(cg),
                    levels: lvl_pairs.clone(),
                    bottleneck: Some(tr),
                    total_flow,
                    ..Default::default()
                },
            );
        }
    }

    finish_max_flow(
        DemoAlgorithm::Dinic,
        cg,
        &net,
        s,
        total_flow,
        augmentations,
        expanded,
        steps,
    )
}

fn run_ford_fulkerson(cg: &CompactGraph, s: usize, t: usize) -> AlgoRunResult {
    if s == t {
        return error_result(
            DemoAlgorithm::FordFulkerson,
            "Nguồn (S) và Đích (T) phải khác nhau khi tính Luồng cực đại.",
        );
    }
    let mut net = match FlowNetwork::build(cg) {
        Ok(n) => n,
        Err(e) => return error_result(DemoAlgorithm::FordFulkerson, &e),
    };

    let n = cg.vertices.len();
    let mut steps = Vec::new();
    let mut total_flow = 0_i64;
    let mut augmentations = 0_usize;
    let mut expanded = 0_usize;

    push_step(
        &mut steps,
        AlgoStep {
            kind: "init".into(),
            title: format!(
                "Khởi tạo Ford-Fulkerson (DFS): {} -> {}",
                cg.vertices[s].label, cg.vertices[t].label
            ),
            description: "Tìm đường tăng luồng bằng DFS ưu tiên cạnh có dung lượng dư lớn nhất.".into(),
            edge_flows: net.compute_edge_flows(cg),
            ..Default::default()
        },
    );

    const MAX_AUGMENTATIONS: usize = 50_000;
    loop {
        if augmentations >= MAX_AUGMENTATIONS {
            return error_result(
                DemoAlgorithm::FordFulkerson,
                "Vượt giới hạn lặp DFS Ford-Fulkerson; hãy dùng Edmonds-Karp hoặc Dinic.",
            );
        }

        let mut parent_v = vec![NONE_IDX; n];
        let mut parent_arc = vec![NONE_IDX; n];
        let mut stack = Vec::with_capacity(n);
        parent_v[s] = s;
        stack.push(s);

        let mut order: Vec<(i64, usize)> = Vec::new();
        while let Some(u) = stack.pop() {
            expanded += 1;
            if u == t {
                break;
            }
            order.clear();
            for (arc_idx, arc) in net.adj[u].iter().enumerate() {
                if arc.cap > 0 && parent_v[arc.to] == NONE_IDX {
                    order.push((arc.cap, arc_idx));
                }
            }
            // Push ascending so largest residual capacity is popped first by LIFO stack.
            order.sort_unstable_by(|a, b| a.0.cmp(&b.0));
            for &(_, arc_idx) in &order {
                let to = net.adj[u][arc_idx].to;
                if parent_v[to] == NONE_IDX {
                    parent_v[to] = u;
                    parent_arc[to] = arc_idx;
                    stack.push(to);
                }
            }
        }

        if parent_v[t] == NONE_IDX {
            break;
        }

        let (bn, p_vs, p_es) = push_flow_along_path(&mut net, &parent_v, &parent_arc, s, t, cg);
        total_flow = total_flow.saturating_add(bn);
        augmentations += 1;

        push_step(
            &mut steps,
            AlgoStep {
                kind: "augment".into(),
                title: format!("DFS Tăng luồng #{augmentations}: +{bn} (Tổng = {total_flow})"),
                description: format!("DFS tìm thấy đường thặng dư qua {} cạnh, nút thắt {bn}.", p_es.len()),
                path_vertices: p_vs,
                path_edges: p_es,
                edge_flows: net.compute_edge_flows(cg),
                bottleneck: Some(bn),
                total_flow,
                ..Default::default()
            },
        );
    }

    finish_max_flow(
        DemoAlgorithm::FordFulkerson,
        cg,
        &net,
        s,
        total_flow,
        augmentations,
        expanded,
        steps,
    )
}

// ============================================================================
// JSON Serialization Helpers
// ============================================================================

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

fn opt_i64_json(v: Option<i64>) -> String {
    match v {
        Some(x) => x.to_string(),
        None => "null".to_string(),
    }
}

fn opt_u32_json(v: Option<u32>) -> String {
    match v {
        Some(x) => x.to_string(),
        None => "null".to_string(),
    }
}

fn opt_str_json(v: Option<&str>) -> String {
    match v {
        Some(s) => escape_json(s),
        None => "null".to_string(),
    }
}

fn push_u32_array(out: &mut String, items: &[u32]) {
    out.push('[');
    for (i, &x) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&x.to_string());
    }
    out.push(']');
}

fn push_kv_i64_obj(out: &mut String, items: &[(u32, i64)]) {
    out.push('{');
    for (i, &(k, v)) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!("\"{k}\":{v}"));
    }
    out.push('}');
}

fn push_kv_i32_obj(out: &mut String, items: &[(u32, i32)]) {
    out.push('{');
    for (i, &(k, v)) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&format!("\"{k}\":{v}"));
    }
    out.push('}');
}

fn serialize_summary_entry(r: &AlgoRunResult) -> String {
    let mut out = String::from("{");
    out.push_str(&format!("\"ok\":{},", r.ok));
    out.push_str(&format!("\"algorithm_code\":{},", r.algorithm_code));
    out.push_str(&format!("\"algorithm_name\":{},", escape_json(&r.algorithm_name)));
    out.push_str(&format!("\"category\":{},", escape_json(&r.category)));
    out.push_str(&format!("\"error\":{},", opt_str_json(r.error.as_deref())));
    out.push_str(&format!("\"reachable\":{},", r.reachable));
    out.push_str(&format!("\"total_cost\":{},", opt_i64_json(r.total_cost)));
    out.push_str(&format!("\"hops\":{},", r.hops));
    out.push_str(&format!("\"expanded_nodes\":{},", r.expanded_nodes));
    out.push_str(&format!("\"heuristic_scale\":{:.6},", r.heuristic_scale));
    out.push_str(&format!("\"negative_cycle\":{},", r.negative_cycle));
    out.push_str(&format!("\"max_flow\":{},", opt_i64_json(r.max_flow)));
    out.push_str(&format!("\"min_cut_capacity\":{},", opt_i64_json(r.min_cut_capacity)));
    out.push_str(&format!("\"min_cut_verified\":{},", r.min_cut_verified));
    out.push_str(&format!("\"augmentations\":{},", r.augmentations));
    out.push_str(&format!("\"runtime_us\":{:.2}", r.runtime_us));
    out.push('}');
    out
}

fn serialize_run_result(r: &AlgoRunResult) -> String {
    let mut out = String::with_capacity(2048);
    out.push('{');
    out.push_str(&format!("\"ok\":{},", r.ok));
    out.push_str(&format!("\"algorithm_code\":{},", r.algorithm_code));
    out.push_str(&format!("\"algorithm_name\":{},", escape_json(&r.algorithm_name)));
    out.push_str(&format!("\"category\":{},", escape_json(&r.category)));
    out.push_str(&format!("\"error\":{},", opt_str_json(r.error.as_deref())));
    out.push_str(&format!("\"reachable\":{},", r.reachable));
    out.push_str(&format!("\"total_cost\":{},", opt_i64_json(r.total_cost)));
    out.push_str(&format!("\"hops\":{},", r.hops));
    out.push_str(&format!("\"expanded_nodes\":{},", r.expanded_nodes));
    out.push_str(&format!("\"heuristic_scale\":{:.6},", r.heuristic_scale));
    out.push_str(&format!("\"negative_cycle\":{},", r.negative_cycle));

    out.push_str("\"path_vertices\":");
    push_u32_array(&mut out, &r.path_vertices);
    out.push_str(",\"path_edges\":");
    push_u32_array(&mut out, &r.path_edges);

    out.push_str(&format!(",\"max_flow\":{},", opt_i64_json(r.max_flow)));
    out.push_str(&format!("\"min_cut_capacity\":{},", opt_i64_json(r.min_cut_capacity)));
    out.push_str(&format!("\"min_cut_verified\":{},", r.min_cut_verified));
    out.push_str(&format!("\"augmentations\":{},", r.augmentations));

    out.push_str("\"edge_flows\":");
    push_kv_i64_obj(&mut out, &r.edge_flows);
    out.push_str(",\"min_cut_s_side\":");
    push_u32_array(&mut out, &r.min_cut_s_side);
    out.push_str(",\"min_cut_edges\":");
    push_u32_array(&mut out, &r.min_cut_edges);
    out.push_str(&format!(",\"runtime_us\":{:.2},\"steps\":[", r.runtime_us));

    for (i, st) in r.steps.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push('{');
        out.push_str(&format!("\"step_index\":{},", st.step_index));
        out.push_str(&format!("\"kind\":{},", escape_json(&st.kind)));
        out.push_str(&format!("\"title\":{},", escape_json(&st.title)));
        out.push_str(&format!("\"description\":{},", escape_json(&st.description)));
        out.push_str(&format!("\"active_vertex\":{},", opt_u32_json(st.active_vertex)));
        out.push_str(&format!("\"active_edge\":{},", opt_u32_json(st.active_edge)));
        out.push_str("\"settled\":");
        push_u32_array(&mut out, &st.settled);
        out.push_str(",\"settled_backward\":");
        push_u32_array(&mut out, &st.settled_backward);
        out.push_str(",\"frontier\":");
        push_u32_array(&mut out, &st.frontier);
        out.push_str(",\"distances\":");
        push_kv_i64_obj(&mut out, &st.distances);
        out.push_str(",\"path_vertices\":");
        push_u32_array(&mut out, &st.path_vertices);
        out.push_str(",\"path_edges\":");
        push_u32_array(&mut out, &st.path_edges);
        out.push_str(",\"edge_flows\":");
        push_kv_i64_obj(&mut out, &st.edge_flows);
        out.push_str(",\"levels\":");
        push_kv_i32_obj(&mut out, &st.levels);
        out.push_str(&format!(",\"bottleneck\":{},", opt_i64_json(st.bottleneck)));
        out.push_str(&format!("\"total_flow\":{},", st.total_flow));
        out.push_str("\"min_cut_s_side\":");
        push_u32_array(&mut out, &st.min_cut_s_side);
        out.push_str(",\"min_cut_edges\":");
        push_u32_array(&mut out, &st.min_cut_edges);
        out.push('}');
    }
    out.push_str("]}");
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn next_rng(state: &mut u64) -> u64 {
        let mut x = *state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        *state = x;
        x
    }

    fn verify_path_cost(graph: &DemoGraph, s: u32, t: u32, res: &AlgoRunResult) {
        assert!(res.ok, "unexpected error: {:?}", res.error);
        if !res.reachable {
            return;
        }
        assert_eq!(res.path_vertices.first().copied(), Some(s));
        assert_eq!(res.path_vertices.last().copied(), Some(t));
        assert_eq!(res.path_vertices.len(), res.path_edges.len() + 1);

        let mut sum = 0_i64;
        for (i, &eid) in res.path_edges.iter().enumerate() {
            let u = res.path_vertices[i];
            let v = res.path_vertices[i + 1];
            let e = graph.edges().iter().find(|e| e.id == eid).expect("edge must exist");
            if e.directed {
                assert!(e.u == u && e.v == v, "directed mismatch on edge {eid}");
            } else {
                assert!((e.u == u && e.v == v) || (e.u == v && e.v == u));
            }
            sum += e.weight;
        }
        assert_eq!(Some(sum), res.total_cost);
    }

    fn verify_flow_invariants(graph: &DemoGraph, s: u32, t: u32, res: &AlgoRunResult) {
        assert!(res.ok, "flow failed: {:?}", res.error);
        assert!(res.min_cut_verified, "max flow != min cut for {}", res.algorithm_name);
        assert_eq!(res.max_flow, res.min_cut_capacity);

        let flow_map: HashMap<u32, i64> = res.edge_flows.iter().copied().collect();
        let mut balance: HashMap<u32, i64> = HashMap::new();
        for v in graph.vertices() {
            balance.insert(v.id, 0);
        }
        for e in graph.edges() {
            let f = flow_map[&e.id];
            if e.u == e.v {
                assert_eq!(f, 0);
                continue;
            }
            if e.directed {
                assert!(0 <= f && f <= e.capacity, "directed capacity violated: {f} vs {}", e.capacity);
            } else {
                assert!(f.abs() <= e.capacity, "undirected capacity violated: {f} vs {}", e.capacity);
            }
            *balance.get_mut(&e.u).unwrap() += f;
            *balance.get_mut(&e.v).unwrap() -= f;
        }
        let max_flow = res.max_flow.unwrap();
        for v in graph.vertices() {
            let b = balance[&v.id];
            if v.id == s {
                assert_eq!(b, max_flow, "source net outflow mismatch");
            } else if v.id == t {
                assert_eq!(b, -max_flow, "target net inflow mismatch");
            } else {
                assert_eq!(b, 0, "flow conservation violated at vertex {}", v.label);
            }
        }
    }

    #[test]
    fn clrs_max_flow_exact_23() {
        let mut g = DemoGraph::new();
        let s = g.add_vertex("S", 100.0, 300.0);
        let v1 = g.add_vertex("V1", 300.0, 150.0);
        let v2 = g.add_vertex("V2", 300.0, 450.0);
        let v3 = g.add_vertex("V3", 550.0, 150.0);
        let v4 = g.add_vertex("V4", 550.0, 450.0);
        let t = g.add_vertex("T", 760.0, 300.0);

        g.add_edge(s, v1, 1, 16, true);
        g.add_edge(s, v2, 1, 13, true);
        g.add_edge(v1, v2, 1, 10, true);
        g.add_edge(v2, v1, 1, 4, true);
        g.add_edge(v1, v3, 1, 12, true);
        g.add_edge(v3, v2, 1, 9, true);
        g.add_edge(v2, v4, 1, 14, true);
        g.add_edge(v4, v3, 1, 7, true);
        g.add_edge(v3, t, 1, 20, true);
        g.add_edge(v4, t, 1, 4, true);

        for algo in [
            DemoAlgorithm::EdmondsKarp,
            DemoAlgorithm::Dinic,
            DemoAlgorithm::FordFulkerson,
        ] {
            let res = g.run_algorithm(algo, s, t);
            assert_eq!(res.max_flow, Some(23));
            assert_eq!(res.min_cut_capacity, Some(23));
            verify_flow_invariants(&g, s, t, &res);
        }
    }

    #[test]
    fn negative_weight_and_negative_cycle_handling() {
        let mut g = DemoGraph::new();
        let a = g.add_vertex("A", 100.0, 200.0);
        let b = g.add_vertex("B", 300.0, 100.0);
        let c = g.add_vertex("C", 300.0, 300.0);
        let d = g.add_vertex("D", 500.0, 200.0);

        g.add_edge(a, b, 6, 10, true);
        g.add_edge(a, c, 7, 10, true);
        let e_bc = g.add_edge(b, c, 8, 10, true).unwrap();
        g.add_edge(c, b, -3, 10, true);
        g.add_edge(b, d, 5, 10, true);
        g.add_edge(c, d, 9, 10, true);

        // Dijkstra & A* must reject negative edges cleanly
        let dij = g.run_algorithm(DemoAlgorithm::Dijkstra, a, d);
        assert!(!dij.ok);
        let ast = g.run_algorithm(DemoAlgorithm::AStar, a, d);
        assert!(!ast.ok);

        // Bellman-Ford finds exact optimal cost A -> C (7) -> B (-3) -> D (5) = 9
        let bf = g.run_algorithm(DemoAlgorithm::BellmanFord, a, d);
        assert!(bf.ok && bf.reachable && !bf.negative_cycle);
        assert_eq!(bf.total_cost, Some(9));
        verify_path_cost(&g, a, d, &bf);

        // Introduce negative cycle B <-> C (-5 + -3 = -8? wait 1 + -3 = -2)
        assert!(g.update_edge(e_bc, 1, 10, true));
        let bf_cyc = g.run_algorithm(DemoAlgorithm::BellmanFord, a, d);
        assert!(!bf_cyc.ok);
        assert!(bf_cyc.negative_cycle);
        assert!(bf_cyc.path_vertices.len() >= 2);
    }

    #[test]
    fn random_graphs_120_cross_verify_shortest_path_and_max_flow() {
        let mut seed = 0x5EED_CAFE_1234_ABCD_u64;
        for case in 0..120 {
            let mut g = DemoGraph::new();
            let n = 4 + (next_rng(&mut seed) % 9) as usize;
            let mut ids = Vec::with_capacity(n);
            for i in 0..n {
                let x = 50.0 + (next_rng(&mut seed) % 800) as f64;
                let y = 50.0 + (next_rng(&mut seed) % 500) as f64;
                ids.push(g.add_vertex(&format!("N{i}"), x, y));
            }
            let m = 4 + (next_rng(&mut seed) % 24) as usize;
            for _ in 0..m {
                let ui = (next_rng(&mut seed) % n as u64) as usize;
                let vi = (next_rng(&mut seed) % n as u64) as usize;
                let w = if case % 10 == 0 && (next_rng(&mut seed) % 4 == 0) {
                    0
                } else {
                    1 + (next_rng(&mut seed) % 40) as i64
                };
                let cap = (next_rng(&mut seed) % 25) as i64;
                let dir = (next_rng(&mut seed) % 3) != 0; // mix directed and undirected
                g.add_edge(ids[ui], ids[vi], w, cap, dir);
            }

            let s = ids[0];
            let t = ids[(1 + (next_rng(&mut seed) as usize % (n - 1))) % n];

            let dij = g.run_algorithm(DemoAlgorithm::Dijkstra, s, t);
            let ast = g.run_algorithm(DemoAlgorithm::AStar, s, t);
            let bi = g.run_algorithm(DemoAlgorithm::BidirectionalAStar, s, t);
            let bf = g.run_algorithm(DemoAlgorithm::BellmanFord, s, t);
            let bfs = g.run_algorithm(DemoAlgorithm::BfsUnweighted, s, t);

            verify_path_cost(&g, s, t, &dij);
            verify_path_cost(&g, s, t, &ast);
            verify_path_cost(&g, s, t, &bi);
            verify_path_cost(&g, s, t, &bf);
            verify_path_cost(&g, s, t, &bfs);

            assert_eq!(dij.reachable, ast.reachable, "case {case} reachable mismatch");
            assert_eq!(dij.reachable, bi.reachable, "case {case} bi reachable mismatch");
            assert_eq!(dij.reachable, bf.reachable, "case {case} bf reachable mismatch");
            assert_eq!(dij.reachable, bfs.reachable, "case {case} bfs reachable mismatch");
            assert_eq!(dij.total_cost, ast.total_cost, "case {case} A* cost mismatch");
            assert_eq!(dij.total_cost, bi.total_cost, "case {case} Bi-A* cost mismatch");
            assert_eq!(dij.total_cost, bf.total_cost, "case {case} BF cost mismatch");

            if s != t {
                let ek = g.run_algorithm(DemoAlgorithm::EdmondsKarp, s, t);
                let dinic = g.run_algorithm(DemoAlgorithm::Dinic, s, t);
                let ff = g.run_algorithm(DemoAlgorithm::FordFulkerson, s, t);
                verify_flow_invariants(&g, s, t, &ek);
                verify_flow_invariants(&g, s, t, &dinic);
                verify_flow_invariants(&g, s, t, &ff);
                assert_eq!(ek.max_flow, dinic.max_flow, "case {case} dinic flow mismatch");
                assert_eq!(ek.max_flow, ff.max_flow, "case {case} FF flow mismatch");
            }
        }
    }
}
