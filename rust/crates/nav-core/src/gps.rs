//! Accuracy-weighted GPS smoothing and heading-aware map matching.

use crate::graph::CsrGraph;
use crate::spatial::{angle_diff_deg, project_point_to_segment, SpatialGrid};

#[derive(Debug, Clone, Copy)]
pub struct GpsFix {
    pub lat: f64,
    pub lon: f64,
    pub accuracy_m: f32,
    pub speed_mps: f32,
    pub bearing_deg: f32,
    pub timestamp_ms: i64,
}

#[derive(Debug, Clone, Copy)]
pub struct MapMatch {
    pub edge_u: u32,
    pub edge_v: u32,
    pub edge_idx: u32,
    pub snapped_lat: f64,
    pub snapped_lon: f64,
    pub perp_dist_m: f32,
    pub seg_bearing_deg: f32,
    pub t: f32,
}

#[derive(Debug, Clone, Default)]
pub struct GpsFilter {
    initialized: bool,
    lat: f64,
    lon: f64,
    last_ts_ms: i64,
}

impl GpsFilter {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.initialized = false;
    }

    /// Filter noisy GPS fixes using accuracy-adaptive exponential smoothing.
    pub fn smooth(&mut self, fix: GpsFix) -> (f64, f64) {
        if !self.initialized || (fix.timestamp_ms - self.last_ts_ms).abs() > 15_000 {
            self.initialized = true;
            self.lat = fix.lat;
            self.lon = fix.lon;
            self.last_ts_ms = fix.timestamp_ms;
            return (self.lat, self.lon);
        }

        // Higher accuracy -> larger alpha (trust fresh fix more).
        let acc = fix.accuracy_m.clamp(3.0, 60.0);
        let mut alpha = (12.0 / acc).clamp(0.25, 0.85) as f64;
        if fix.speed_mps >= 4.0 {
            alpha = alpha.max(0.65);
        }

        self.lat = alpha * fix.lat + (1.0 - alpha) * self.lat;
        self.lon = alpha * fix.lon + (1.0 - alpha) * self.lon;
        self.last_ts_ms = fix.timestamp_ms;
        (self.lat, self.lon)
    }
}

#[derive(Debug, Clone)]
pub struct MapMatcher {
    candidates: Vec<(u32, u32)>,
}

impl Default for MapMatcher {
    fn default() -> Self {
        Self::new()
    }
}

impl MapMatcher {
    pub fn new() -> Self {
        Self {
            candidates: Vec::with_capacity(64),
        }
    }

    /// Snap `(lat, lon)` to the highest-scoring road edge in `SpatialGrid`.
    pub fn match_fix(
        &mut self,
        graph: &CsrGraph,
        grid: &SpatialGrid,
        lat: f64,
        lon: f64,
        fix: GpsFix,
        prev_edge_idx: Option<u32>,
        route_nodes: &[u32],
    ) -> Option<MapMatch> {
        grid.query_candidates(lat, lon, 11, &mut self.candidates);
        if self.candidates.is_empty() {
            return None;
        }

        let use_bearing = fix.speed_mps >= 1.5 && fix.bearing_deg >= 0.0;
        let mut best_score = f32::INFINITY;
        let mut best_match: Option<MapMatch> = None;

        for &(u, e_idx) in &self.candidates {
            let v = graph.fwd_targets[e_idx as usize];
            let (lat1, lon1) = graph.node_lat_lon(u);
            let (lat2, lon2) = graph.node_lat_lon(v);
            let proj = project_point_to_segment(lat, lon, lat1, lon1, lat2, lon2, grid.cos_lat0);

            let mut score = proj.perp_dist_m;
            if use_bearing {
                let heading_err = angle_diff_deg(fix.bearing_deg, proj.bearing_deg);
                score += 0.35 * heading_err;
            }
            if prev_edge_idx == Some(e_idx) || is_edge_on_route(u, v, route_nodes) {
                score -= 10.0;
            }

            if score < best_score {
                best_score = score;
                best_match = Some(MapMatch {
                    edge_u: u,
                    edge_v: v,
                    edge_idx: e_idx,
                    snapped_lat: proj.proj_lat,
                    snapped_lon: proj.proj_lon,
                    perp_dist_m: proj.perp_dist_m,
                    seg_bearing_deg: proj.bearing_deg,
                    t: proj.t,
                });
            }
        }

        best_match
    }
}

#[inline]
fn is_edge_on_route(u: u32, v: u32, route_nodes: &[u32]) -> bool {
    route_nodes.windows(2).any(|w| w[0] == u && w[1] == v)
}
