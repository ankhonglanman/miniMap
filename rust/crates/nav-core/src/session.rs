//! Realtime navigation session managing route progress, turn instructions, and rerouting.

use std::sync::Arc;

use crate::gps::{GpsFilter, GpsFix, MapMatcher};
use crate::graph::CsrGraph;
use crate::routing::{bidirectional_astar, BiSearchScratch, WeightMetric};
use crate::spatial::{
    bearing_deg, flat_dist_m, project_point_to_segment, signed_turn_deg, SpatialGrid,
};

#[derive(Debug, Clone)]
pub struct NavStateUpdate {
    pub snapped_lat: f64,
    pub snapped_lon: f64,
    pub snapped_bearing_deg: f32,
    pub remaining_distance_m: u32,
    pub remaining_duration_s: u32,
    pub distance_to_next_turn_m: u32,
    pub next_instruction: String,
    pub is_off_route: bool,
    pub rerouted: bool,
    pub route_revision: u32,
    pub arrived: bool,
}

pub struct NavSession {
    graph: Arc<CsrGraph>,
    grid: Arc<SpatialGrid>,
    goal_node: u32,
    goal_name: String,
    metric: WeightMetric,
    route_nodes: Vec<u32>,
    route_revision: u32,
    off_route_streak: u8,
    prev_edge_idx: Option<u32>,
    filter: GpsFilter,
    matcher: MapMatcher,
    scratch: BiSearchScratch,
}

impl NavSession {
    /// Create a realtime navigation session targeting a named POI in `graph`.
    pub fn new(
        graph: Arc<CsrGraph>,
        grid: Arc<SpatialGrid>,
        goal_poi_id: &str,
        metric: WeightMetric,
    ) -> Result<Self, String> {
        let poi = graph
            .find_poi(goal_poi_id)
            .ok_or_else(|| format!("Unknown goal POI id: {goal_poi_id}"))?
            .clone();
        Ok(Self::new_to_node(graph, grid, poi.node_idx, poi.short_name, metric))
    }

    pub fn new_to_node(
        graph: Arc<CsrGraph>,
        grid: Arc<SpatialGrid>,
        goal_node: u32,
        goal_name: String,
        metric: WeightMetric,
    ) -> Self {
        let scratch = BiSearchScratch::for_graph(&graph);
        Self {
            graph,
            grid,
            goal_node,
            goal_name,
            metric,
            route_nodes: Vec::with_capacity(256),
            route_revision: 0,
            off_route_streak: 0,
            prev_edge_idx: None,
            filter: GpsFilter::new(),
            matcher: MapMatcher::new(),
            scratch,
        }
    }

    pub fn route_nodes(&self) -> &[u32] {
        &self.route_nodes
    }

    pub fn route_revision(&self) -> u32 {
        self.route_revision
    }

    /// Process a live GPS fix from the device and return updated navigation guidance.
    pub fn push_gps_fix(&mut self, fix: GpsFix) -> NavStateUpdate {
        let (smooth_lat, smooth_lon) = self.filter.smooth(fix);
        let matched = self.matcher.match_fix(
            &self.graph,
            &self.grid,
            smooth_lat,
            smooth_lon,
            fix,
            self.prev_edge_idx,
            &self.route_nodes,
        );

        let Some(m) = matched else {
            return NavStateUpdate {
                snapped_lat: smooth_lat,
                snapped_lon: smooth_lon,
                snapped_bearing_deg: fix.bearing_deg.max(0.0),
                remaining_distance_m: 0,
                remaining_duration_s: 0,
                distance_to_next_turn_m: 0,
                next_instruction: "Đang chờ tín hiệu đường...".into(),
                is_off_route: false,
                rerouted: false,
                route_revision: self.route_revision,
                arrived: false,
            };
        };

        self.prev_edge_idx = Some(m.edge_idx);
        let mut rerouted = false;
        let mut is_off_route = false;

        if self.route_nodes.is_empty() {
            let start_node = if m.t < 0.2 && fix.speed_mps < 1.0 {
                m.edge_u
            } else {
                m.edge_v
            };
            if self.compute_route_from(start_node) {
                rerouted = true;
            }
        } else {
            let dist_to_route = self.min_dist_to_active_route(m.snapped_lat, m.snapped_lon);
            let threshold_m = 30.0_f32.max(1.5 * fix.accuracy_m.max(0.0));
            if dist_to_route > threshold_m {
                self.off_route_streak = self.off_route_streak.saturating_add(1);
                is_off_route = true;
                if self.off_route_streak >= 2 {
                    if self.compute_route_from(m.edge_v) {
                        rerouted = true;
                        is_off_route = false;
                    }
                    self.off_route_streak = 0;
                }
            } else {
                self.off_route_streak = 0;
            }
        }

        let (rem_dist_m, rem_dur_s, dist_to_turn_m, next_instruction) =
            self.compute_guidance(m.snapped_lat, m.snapped_lon);

        let (goal_lat, goal_lon) = self.graph.node_lat_lon(self.goal_node);
        let direct_goal_m =
            flat_dist_m(m.snapped_lat, m.snapped_lon, goal_lat, goal_lon, self.grid.cos_lat0);
        let arrived = !self.route_nodes.is_empty() && (rem_dist_m <= 25 || direct_goal_m <= 25.0);

        let final_instruction = if arrived {
            format!("Bạn đã đến {}", self.goal_name)
        } else {
            next_instruction
        };

        NavStateUpdate {
            snapped_lat: m.snapped_lat,
            snapped_lon: m.snapped_lon,
            snapped_bearing_deg: m.seg_bearing_deg,
            remaining_distance_m: if arrived { 0 } else { rem_dist_m },
            remaining_duration_s: if arrived { 0 } else { rem_dur_s },
            distance_to_next_turn_m: if arrived { 0 } else { dist_to_turn_m },
            next_instruction: final_instruction,
            is_off_route,
            rerouted,
            route_revision: self.route_revision,
            arrived,
        }
    }

    fn compute_route_from(&mut self, start_node: u32) -> bool {
        if bidirectional_astar(
            &self.graph,
            &mut self.scratch,
            start_node,
            self.goal_node,
            self.metric,
        )
        .is_some()
        {
            self.route_nodes.clear();
            self.route_nodes.extend_from_slice(&self.scratch.path_buf);
            self.route_revision = self.route_revision.wrapping_add(1);
            true
        } else {
            false
        }
    }

    fn min_dist_to_active_route(&self, lat: f64, lon: f64) -> f32 {
        if self.route_nodes.len() == 1 {
            let (glat, glon) = self.graph.node_lat_lon(self.route_nodes[0]);
            return flat_dist_m(lat, lon, glat, glon, self.grid.cos_lat0);
        }
        let mut best = f32::INFINITY;
        for w in self.route_nodes.windows(2) {
            let (lat1, lon1) = self.graph.node_lat_lon(w[0]);
            let (lat2, lon2) = self.graph.node_lat_lon(w[1]);
            let proj = project_point_to_segment(
                lat,
                lon,
                lat1,
                lon1,
                lat2,
                lon2,
                self.grid.cos_lat0,
            );
            if proj.perp_dist_m < best {
                best = proj.perp_dist_m;
            }
        }
        best
    }

    fn compute_guidance(&self, lat: f64, lon: f64) -> (u32, u32, u32, String) {
        if self.route_nodes.len() < 2 {
            return (0, 0, 0, format!("Đi tới {}", self.goal_name));
        }

        let mut best_seg_idx = 0_usize;
        let mut best_dist = f32::INFINITY;
        let mut best_t = 0.0_f32;

        for (i, w) in self.route_nodes.windows(2).enumerate() {
            let (lat1, lon1) = self.graph.node_lat_lon(w[0]);
            let (lat2, lon2) = self.graph.node_lat_lon(w[1]);
            let proj = project_point_to_segment(
                lat,
                lon,
                lat1,
                lon1,
                lat2,
                lon2,
                self.grid.cos_lat0,
            );
            if proj.perp_dist_m < best_dist {
                best_dist = proj.perp_dist_m;
                best_seg_idx = i;
                best_t = proj.t;
            }
        }

        let seg_count = self.route_nodes.len() - 1;
        let mut rem_dist_dm = 0_u64;
        let mut rem_dur_ds = 0_u64;

        for i in best_seg_idx..seg_count {
            let u = self.route_nodes[i];
            let v = self.route_nodes[i + 1];
            let e = self.graph.find_forward_edge(u, v).unwrap();
            let d_dm = self.graph.fwd_dist_dm[e] as f64;
            let t_ds = self.graph.fwd_dur_ds[e] as f64;
            if i == best_seg_idx {
                let frac = (1.0 - best_t as f64).clamp(0.0, 1.0);
                rem_dist_dm += (d_dm * frac).round() as u64;
                rem_dur_ds += (t_ds * frac).round() as u64;
            } else {
                rem_dist_dm += d_dm as u64;
                rem_dur_ds += t_ds as u64;
            }
        }

        // Find the next meaningful turn (bearing change >= 25 deg)
        let mut dist_to_turn_dm = 0_u64;
        let mut instruction = format!("Đi thẳng tới {}", self.goal_name);
        for i in best_seg_idx..seg_count {
            let u = self.route_nodes[i];
            let v = self.route_nodes[i + 1];
            let e = self.graph.find_forward_edge(u, v).unwrap();
            let d_dm = self.graph.fwd_dist_dm[e] as f64;
            if i == best_seg_idx {
                let frac = (1.0 - best_t as f64).clamp(0.0, 1.0);
                dist_to_turn_dm += (d_dm * frac).round() as u64;
            } else {
                dist_to_turn_dm += d_dm as u64;
            }

            if i + 1 < seg_count {
                let w = self.route_nodes[i + 2];
                let (lat1, lon1) = self.graph.node_lat_lon(u);
                let (lat2, lon2) = self.graph.node_lat_lon(v);
                let (lat3, lon3) = self.graph.node_lat_lon(w);
                let b1 = bearing_deg(lat1, lon1, lat2, lon2, self.grid.cos_lat0);
                let b2 = bearing_deg(lat2, lon2, lat3, lon3, self.grid.cos_lat0);
                let turn = signed_turn_deg(b1, b2);
                if turn.abs() >= 25.0 {
                    let next_e = self.graph.find_forward_edge(v, w).unwrap();
                    let street = self.graph.street_name(self.graph.fwd_name_id[next_e]);
                    let action = if turn > 135.0 || turn < -135.0 {
                        "Quay đầu"
                    } else if turn >= 25.0 {
                        "Rẽ phải"
                    } else {
                        "Rẽ trái"
                    };
                    instruction = if street.is_empty() {
                        action.to_owned()
                    } else {
                        format!("{action} vào {street}")
                    };
                    break;
                }
            }
        }

        (
            (rem_dist_dm / 10) as u32,
            (rem_dur_ds / 10) as u32,
            (dist_to_turn_dm / 10) as u32,
            instruction,
        )
    }

    /// Export active route polyline as an RFC 7946 GeoJSON FeatureCollection string.
    pub fn route_geojson(&self) -> String {
        let mut coords = String::new();
        for (i, &nid) in self.route_nodes.iter().enumerate() {
            if i > 0 {
                coords.push(',');
            }
            let (lat, lon) = self.graph.node_lat_lon(nid);
            coords.push_str(&format!("[{lon:.7},{lat:.7}]"));
        }
        format!(
            "{{\"type\":\"FeatureCollection\",\"features\":[{{\"type\":\"Feature\",\"geometry\":{{\"type\":\"LineString\",\"coordinates\":[{coords}]}},\"properties\":{{\"route_revision\":{},\"node_count\":{}}}}}]}}",
            self.route_revision,
            self.route_nodes.len()
        )
    }
}
