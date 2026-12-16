//! Uniform 50m spatial grid index and local flat-Earth segment projection.

use std::f64::consts::PI;

use crate::graph::{CsrGraph, EARTH_RADIUS_M};

const CELL_SIZE_M: f64 = 50.0;

#[derive(Debug, Clone, Copy)]
pub struct SegmentProjection {
    pub proj_lat: f64,
    pub proj_lon: f64,
    pub perp_dist_m: f32,
    pub t: f32,
    pub bearing_deg: f32,
}

#[derive(Debug, Clone)]
pub struct SpatialGrid {
    min_lat: f64,
    min_lon: f64,
    cell_dlat: f64,
    cell_dlon: f64,
    rows: i32,
    cols: i32,
    pub cos_lat0: f64,
    cell_offsets: Vec<u32>,
    cell_edges: Vec<(u32, u32)>,
}

impl SpatialGrid {
    /// Build a flat CSR-backed 50m uniform grid covering all forward edges of `graph`.
    pub fn build(graph: &CsrGraph) -> Self {
        let mut min_lat = f64::INFINITY;
        let mut max_lat = f64::NEG_INFINITY;
        let mut min_lon = f64::INFINITY;
        let mut max_lon = f64::NEG_INFINITY;

        for i in 0..graph.node_count as usize {
            let lat = graph.lat_e7[i] as f64 * 1e-7;
            let lon = graph.lon_e7[i] as f64 * 1e-7;
            min_lat = min_lat.min(lat);
            max_lat = max_lat.max(lat);
            min_lon = min_lon.min(lon);
            max_lon = max_lon.max(lon);
        }

        let mid_lat_rad = ((min_lat + max_lat) * 0.5).to_radians();
        let cos_lat0 = mid_lat_rad.cos().max(0.1);
        let meters_per_deg_lat = EARTH_RADIUS_M * (PI / 180.0);
        let meters_per_deg_lon = meters_per_deg_lat * cos_lat0;

        let cell_dlat = CELL_SIZE_M / meters_per_deg_lat;
        let cell_dlon = CELL_SIZE_M / meters_per_deg_lon;

        // Add 1-cell padding around bounding box
        min_lat -= cell_dlat;
        min_lon -= cell_dlon;
        let rows = (((max_lat - min_lat) / cell_dlat).ceil() as i32 + 2).max(1);
        let cols = (((max_lon - min_lon) / cell_dlon).ceil() as i32 + 2).max(1);
        let num_cells = (rows as usize) * (cols as usize);

        let mut counts = vec![0_u32; num_cells];
        for u in 0..graph.node_count as usize {
            let lat1 = graph.lat_e7[u] as f64 * 1e-7;
            let lon1 = graph.lon_e7[u] as f64 * 1e-7;
            let e_start = graph.fwd_offsets[u] as usize;
            let e_end = graph.fwd_offsets[u + 1] as usize;
            for e in e_start..e_end {
                let v = graph.fwd_targets[e] as usize;
                let lat2 = graph.lat_e7[v] as f64 * 1e-7;
                let lon2 = graph.lon_e7[v] as f64 * 1e-7;
                let r0 = (((lat1.min(lat2) - min_lat) / cell_dlat).floor() as i32).clamp(0, rows - 1);
                let r1 = (((lat1.max(lat2) - min_lat) / cell_dlat).floor() as i32).clamp(0, rows - 1);
                let c0 = (((lon1.min(lon2) - min_lon) / cell_dlon).floor() as i32).clamp(0, cols - 1);
                let c1 = (((lon1.max(lon2) - min_lon) / cell_dlon).floor() as i32).clamp(0, cols - 1);
                for r in r0..=r1 {
                    for c in c0..=c1 {
                        counts[(r as usize) * (cols as usize) + (c as usize)] += 1;
                    }
                }
            }
        }

        let mut cell_offsets = vec![0_u32; num_cells + 1];
        for i in 0..num_cells {
            cell_offsets[i + 1] = cell_offsets[i] + counts[i];
        }
        let mut write_pos = cell_offsets[..num_cells].to_vec();
        let mut cell_edges = vec![(0_u32, 0_u32); cell_offsets[num_cells] as usize];

        for u in 0..graph.node_count as usize {
            let lat1 = graph.lat_e7[u] as f64 * 1e-7;
            let lon1 = graph.lon_e7[u] as f64 * 1e-7;
            let e_start = graph.fwd_offsets[u] as usize;
            let e_end = graph.fwd_offsets[u + 1] as usize;
            for e in e_start..e_end {
                let v = graph.fwd_targets[e] as usize;
                let lat2 = graph.lat_e7[v] as f64 * 1e-7;
                let lon2 = graph.lon_e7[v] as f64 * 1e-7;
                let r0 = (((lat1.min(lat2) - min_lat) / cell_dlat).floor() as i32).clamp(0, rows - 1);
                let r1 = (((lat1.max(lat2) - min_lat) / cell_dlat).floor() as i32).clamp(0, rows - 1);
                let c0 = (((lon1.min(lon2) - min_lon) / cell_dlon).floor() as i32).clamp(0, cols - 1);
                let c1 = (((lon1.max(lon2) - min_lon) / cell_dlon).floor() as i32).clamp(0, cols - 1);
                for r in r0..=r1 {
                    for c in c0..=c1 {
                        let cell_id = (r as usize) * (cols as usize) + (c as usize);
                        let pos = write_pos[cell_id] as usize;
                        write_pos[cell_id] += 1;
                        cell_edges[pos] = (u as u32, e as u32);
                    }
                }
            }
        }

        Self {
            min_lat,
            min_lon,
            cell_dlat,
            cell_dlon,
            rows,
            cols,
            cos_lat0,
            cell_offsets,
            cell_edges,
        }
    }

    /// Collect candidate `(u, edge_idx)` entries near `(lat, lon)` into `out` without extra heap churn.
    pub fn query_candidates(&self, lat: f64, lon: f64, max_ring: i32, out: &mut Vec<(u32, u32)>) {
        out.clear();
        let center_r = (((lat - self.min_lat) / self.cell_dlat).floor() as i32).clamp(0, self.rows - 1);
        let center_c = (((lon - self.min_lon) / self.cell_dlon).floor() as i32).clamp(0, self.cols - 1);

        let mut ring = 1_i32;
        while ring <= max_ring {
            let r0 = (center_r - ring).max(0);
            let r1 = (center_r + ring).min(self.rows - 1);
            let c0 = (center_c - ring).max(0);
            let c1 = (center_c + ring).min(self.cols - 1);

            for r in r0..=r1 {
                for c in c0..=c1 {
                    let cell_id = (r as usize) * (self.cols as usize) + (c as usize);
                    let start = self.cell_offsets[cell_id] as usize;
                    let end = self.cell_offsets[cell_id + 1] as usize;
                    out.extend_from_slice(&self.cell_edges[start..end]);
                }
            }

            if !out.is_empty() {
                out.sort_unstable();
                out.dedup();
                return;
            }
            ring += 2;
        }
    }
}

/// Project point `(lat, lon)` onto segment `(lat1, lon1) -> (lat2, lon2)` in local flat-Earth meters.
#[inline]
pub fn project_point_to_segment(
    lat: f64,
    lon: f64,
    lat1: f64,
    lon1: f64,
    lat2: f64,
    lon2: f64,
    cos_lat0: f64,
) -> SegmentProjection {
    let m_per_deg_lat = EARTH_RADIUS_M * (PI / 180.0);
    let m_per_deg_lon = m_per_deg_lat * cos_lat0;

    let ax = (lon1 - lon) * m_per_deg_lon;
    let ay = (lat1 - lat) * m_per_deg_lat;
    let bx = (lon2 - lon) * m_per_deg_lon;
    let by = (lat2 - lat) * m_per_deg_lat;

    let dx = bx - ax;
    let dy = by - ay;
    let len_sq = dx * dx + dy * dy;

    let t = if len_sq > 1e-9 {
        ((-ax * dx - ay * dy) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };

    let px = ax + t * dx;
    let py = ay + t * dy;
    let perp_dist_m = (px * px + py * py).sqrt() as f32;
    let proj_lat = lat1 + t * (lat2 - lat1);
    let proj_lon = lon1 + t * (lon2 - lon1);
    let seg_bearing = bearing_from_dx_dy(dx, dy);

    SegmentProjection {
        proj_lat,
        proj_lon,
        perp_dist_m,
        t: t as f32,
        bearing_deg: seg_bearing,
    }
}

#[inline]
pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64, cos_lat0: f64) -> f32 {
    let m_per_deg_lat = EARTH_RADIUS_M * (PI / 180.0);
    let m_per_deg_lon = m_per_deg_lat * cos_lat0;
    let dx = (lon2 - lon1) * m_per_deg_lon;
    let dy = (lat2 - lat1) * m_per_deg_lat;
    bearing_from_dx_dy(dx, dy)
}

#[inline]
fn bearing_from_dx_dy(dx: f64, dy: f64) -> f32 {
    if dx.abs() < 1e-12 && dy.abs() < 1e-12 {
        return 0.0;
    }
    let deg = dx.atan2(dy).to_degrees();
    ((deg + 360.0) % 360.0) as f32
}

#[inline]
pub fn angle_diff_deg(a: f32, b: f32) -> f32 {
    let d = (a - b).abs() % 360.0;
    if d > 180.0 {
        360.0 - d
    } else {
        d
    }
}

/// Signed turn angle in `(-180, 180]`: positive = right turn, negative = left turn.
#[inline]
pub fn signed_turn_deg(from_bearing: f32, to_bearing: f32) -> f32 {
    let mut d = (to_bearing - from_bearing) % 360.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d <= -180.0 {
        d += 360.0;
    }
    d
}

#[inline]
pub fn flat_dist_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64, cos_lat0: f64) -> f32 {
    let m_per_deg_lat = EARTH_RADIUS_M * (PI / 180.0);
    let m_per_deg_lon = m_per_deg_lat * cos_lat0;
    let dx = (lon2 - lon1) * m_per_deg_lon;
    let dy = (lat2 - lat1) * m_per_deg_lat;
    (dx * dx + dy * dy).sqrt() as f32
}
