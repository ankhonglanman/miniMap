//! Compressed Sparse Row (CSR) graph representation and `.navbin` binary codec.

use std::collections::HashMap;
use std::f64::consts::PI;
use std::fmt;
use std::fs;
use std::path::Path;

pub const NAVBIN_MAGIC: [u8; 4] = *b"NVGR";
pub const NAVBIN_VERSION: u32 = 1;
pub const FLAG_POI54_GRAPH: u32 = 1 << 0;
pub const FLAG_STREET_GRAPH: u32 = 1 << 1;
pub const WGS84_MIN_RADIUS_M: f64 = 6_335_439.0;
pub const EARTH_RADIUS_M: f64 = 6_371_000.0;

#[derive(Debug, Clone)]
pub struct PoiRecord {
    pub node_idx: u32,
    pub lat_e7: i32,
    pub lon_e7: i32,
    pub snap_distance_dm: u32,
    pub id: String,
    pub name: String,
    pub short_name: String,
    pub category: String,
    pub category_vi: String,
    pub search_key: String,
}

#[derive(Debug)]
pub enum GraphError {
    Io(std::io::Error),
    InvalidFormat(String),
}

impl fmt::Display for GraphError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GraphError::Io(e) => write!(f, "I/O error: {e}"),
            GraphError::InvalidFormat(msg) => write!(f, "Invalid .navbin format: {msg}"),
        }
    }
}

impl std::error::Error for GraphError {}

impl From<std::io::Error> for GraphError {
    fn from(value: std::io::Error) -> Self {
        GraphError::Io(value)
    }
}

/// Fold Vietnamese Unicode characters into lowercase ASCII for fast accent-insensitive search.
pub fn fold_vietnamese_ascii(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut last_space = true;
    for ch in input.chars() {
        let mapped = match ch {
            'a' | 'à' | 'á' | 'ạ' | 'ả' | 'ã' | 'â' | 'ầ' | 'ấ' | 'ậ' | 'ẩ' | 'ẫ' | 'ă'
            | 'ằ' | 'ắ' | 'ặ' | 'ẳ' | 'ẵ' | 'A' | 'À' | 'Á' | 'Ạ' | 'Ả' | 'Ã' | 'Â' | 'Ầ'
            | 'Ấ' | 'Ậ' | 'Ẩ' | 'Ẫ' | 'Ă' | 'Ằ' | 'Ắ' | 'Ặ' | 'Ẳ' | 'Ẵ' => 'a',
            'e' | 'è' | 'é' | 'ẹ' | 'ẻ' | 'ẽ' | 'ê' | 'ề' | 'ế' | 'ệ' | 'ể' | 'ễ' | 'E'
            | 'È' | 'É' | 'Ẹ' | 'Ẻ' | 'Ẽ' | 'Ê' | 'Ề' | 'Ế' | 'Ệ' | 'Ể' | 'Ễ' => 'e',
            'i' | 'ì' | 'í' | 'ị' | 'ỉ' | 'ĩ' | 'I' | 'Ì' | 'Í' | 'Ị' | 'Ỉ' | 'Ĩ' => 'i',
            'o' | 'ò' | 'ó' | 'ọ' | 'ỏ' | 'õ' | 'ô' | 'ồ' | 'ố' | 'ộ' | 'ổ' | 'ỗ' | 'ơ'
            | 'ờ' | 'ớ' | 'ợ' | 'ở' | 'ỡ' | 'O' | 'Ò' | 'Ó' | 'Ọ' | 'Ỏ' | 'Õ' | 'Ô' | 'Ồ'
            | 'Ố' | 'Ộ' | 'Ổ' | 'Ỗ' | 'Ơ' | 'Ờ' | 'Ớ' | 'Ợ' | 'Ở' | 'Ỡ' => 'o',
            'u' | 'ù' | 'ú' | 'ụ' | 'ủ' | 'ũ' | 'ư' | 'ừ' | 'ứ' | 'ự' | 'ử' | 'ữ' | 'U'
            | 'Ù' | 'Ú' | 'Ụ' | 'Ủ' | 'Ũ' | 'Ư' | 'Ừ' | 'Ứ' | 'Ự' | 'Ử' | 'Ữ' => 'u',
            'y' | 'ỳ' | 'ý' | 'ỵ' | 'ỷ' | 'ỹ' | 'Y' | 'Ỳ' | 'Ý' | 'Ỵ' | 'Ỷ' | 'Ỹ' => 'y',
            'đ' | 'Đ' => 'd',
            c if c.is_ascii_alphanumeric() => c.to_ascii_lowercase(),
            _ => {
                if !last_space {
                    out.push(' ');
                    last_space = true;
                }
                continue;
            }
        };
        out.push(mapped);
        last_space = false;
    }
    if out.ends_with(' ') {
        out.pop();
    }
    out
}

/// Standard IEEE 802.3 CRC32 checksum.
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFF_u32;
    for &b in bytes {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320_u32 & mask);
        }
    }
    !crc
}

#[derive(Debug, Clone)]
pub struct CsrGraph {
    pub flags: u32,
    pub node_count: u32,
    pub edge_count: u32,
    pub max_abs_lat_rad: f64,
    pub dist_heuristic_scale: f64,
    pub dur_heuristic_scale: f64,
    pub hv_heuristic_scale: f64,
    pub max_speed_dm_per_ds: f64,

    // Equirectangular conversion factors (decimeters per 1e-7 deg)
    pub ky_dm: f64,
    pub kx_dm: f64,

    // Node coordinates (fixed-point 1e-7 degrees)
    pub lat_e7: Vec<i32>,
    pub lon_e7: Vec<i32>,
    pub snapped_lat_e7: Vec<i32>,
    pub snapped_lon_e7: Vec<i32>,

    // Forward CSR
    pub fwd_offsets: Vec<u32>,
    pub fwd_targets: Vec<u32>,
    pub fwd_dist_dm: Vec<u32>,
    pub fwd_dur_ds: Vec<u32>,
    pub fwd_hv_dm: Vec<u32>,
    pub fwd_name_id: Vec<u16>,

    // Backward CSR (built on load for Bidirectional A*)
    pub bwd_offsets: Vec<u32>,
    pub bwd_sources: Vec<u32>,
    pub bwd_dist_dm: Vec<u32>,
    pub bwd_dur_ds: Vec<u32>,
    pub bwd_hv_dm: Vec<u32>,

    // Metadata tables
    pub street_names: Vec<String>,
    pub pois: Vec<PoiRecord>,
    pub poi_by_id: HashMap<String, usize>,
}

impl CsrGraph {
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        flags: u32,
        max_abs_lat_rad: f64,
        dist_heuristic_scale: f64,
        dur_heuristic_scale: f64,
        hv_heuristic_scale: f64,
        max_speed_dm_per_ds: f64,
        lat_e7: Vec<i32>,
        lon_e7: Vec<i32>,
        snapped_lat_e7: Vec<i32>,
        snapped_lon_e7: Vec<i32>,
        fwd_offsets: Vec<u32>,
        fwd_targets: Vec<u32>,
        fwd_dist_dm: Vec<u32>,
        fwd_dur_ds: Vec<u32>,
        fwd_hv_dm: Vec<u32>,
        fwd_name_id: Vec<u16>,
        street_names: Vec<String>,
        pois: Vec<PoiRecord>,
    ) -> Result<Self, GraphError> {
        let node_count = lat_e7.len();
        let edge_count = fwd_targets.len();
        if lon_e7.len() != node_count
            || snapped_lat_e7.len() != node_count
            || snapped_lon_e7.len() != node_count
            || fwd_offsets.len() != node_count + 1
            || fwd_dist_dm.len() != edge_count
            || fwd_dur_ds.len() != edge_count
            || fwd_hv_dm.len() != edge_count
            || fwd_name_id.len() != edge_count
        {
            return Err(GraphError::InvalidFormat("Inconsistent array lengths".into()));
        }

        let (bwd_offsets, bwd_sources, bwd_dist_dm, bwd_dur_ds, bwd_hv_dm) =
            build_backward_csr(node_count, &fwd_offsets, &fwd_targets, &fwd_dist_dm, &fwd_dur_ds, &fwd_hv_dm);

        let mut poi_by_id = HashMap::with_capacity(pois.len());
        for (idx, poi) in pois.iter().enumerate() {
            poi_by_id.insert(poi.id.clone(), idx);
        }

        let ky_dm = WGS84_MIN_RADIUS_M * (PI / 180.0) * 1e-7 * 10.0;
        let kx_dm = ky_dm * max_abs_lat_rad.cos();

        Ok(Self {
            flags,
            node_count: node_count as u32,
            edge_count: edge_count as u32,
            max_abs_lat_rad,
            dist_heuristic_scale,
            dur_heuristic_scale,
            hv_heuristic_scale,
            max_speed_dm_per_ds,
            ky_dm,
            kx_dm,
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
            bwd_offsets,
            bwd_sources,
            bwd_dist_dm,
            bwd_dur_ds,
            bwd_hv_dm,
            street_names,
            pois,
            poi_by_id,
        })
    }

    pub fn from_file<P: AsRef<Path>>(path: P) -> Result<Self, GraphError> {
        let bytes = fs::read(path)?;
        Self::from_bytes(&bytes)
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let mut payload = Vec::with_capacity(
            self.node_count as usize * 16 + self.edge_count as usize * 18 + 4096,
        );
        for &v in &self.lat_e7 {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.lon_e7 {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.snapped_lat_e7 {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.snapped_lon_e7 {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.fwd_offsets {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.fwd_targets {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.fwd_dist_dm {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.fwd_dur_ds {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.fwd_hv_dm {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for &v in &self.fwd_name_id {
            payload.extend_from_slice(&v.to_le_bytes());
        }
        for name in &self.street_names {
            write_str(&mut payload, name);
        }
        for poi in &self.pois {
            payload.extend_from_slice(&poi.node_idx.to_le_bytes());
            payload.extend_from_slice(&poi.lat_e7.to_le_bytes());
            payload.extend_from_slice(&poi.lon_e7.to_le_bytes());
            payload.extend_from_slice(&poi.snap_distance_dm.to_le_bytes());
            write_str(&mut payload, &poi.id);
            write_str(&mut payload, &poi.name);
            write_str(&mut payload, &poi.short_name);
            write_str(&mut payload, &poi.category);
            write_str(&mut payload, &poi.category_vi);
            write_str(&mut payload, &poi.search_key);
        }

        let crc = crc32_ieee(&payload);
        let mut out = Vec::with_capacity(72 + payload.len());
        out.extend_from_slice(&NAVBIN_MAGIC);
        out.extend_from_slice(&NAVBIN_VERSION.to_le_bytes());
        out.extend_from_slice(&self.flags.to_le_bytes());
        out.extend_from_slice(&self.node_count.to_le_bytes());
        out.extend_from_slice(&self.edge_count.to_le_bytes());
        out.extend_from_slice(&(self.pois.len() as u32).to_le_bytes());
        out.extend_from_slice(&(self.street_names.len() as u32).to_le_bytes());
        out.extend_from_slice(&self.max_abs_lat_rad.to_le_bytes());
        out.extend_from_slice(&self.dist_heuristic_scale.to_le_bytes());
        out.extend_from_slice(&self.dur_heuristic_scale.to_le_bytes());
        out.extend_from_slice(&self.hv_heuristic_scale.to_le_bytes());
        out.extend_from_slice(&self.max_speed_dm_per_ds.to_le_bytes());
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&payload);
        out
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, GraphError> {
        if bytes.len() < 72 {
            return Err(GraphError::InvalidFormat("File shorter than 72-byte header".into()));
        }
        if bytes[0..4] != NAVBIN_MAGIC {
            return Err(GraphError::InvalidFormat("Bad magic bytes".into()));
        }
        let mut cur = 4;
        let version = read_u32(bytes, &mut cur)?;
        if version != NAVBIN_VERSION {
            return Err(GraphError::InvalidFormat(format!("Unsupported version {version}")));
        }
        let flags = read_u32(bytes, &mut cur)?;
        let node_count = read_u32(bytes, &mut cur)? as usize;
        let edge_count = read_u32(bytes, &mut cur)? as usize;
        let poi_count = read_u32(bytes, &mut cur)? as usize;
        let street_name_count = read_u32(bytes, &mut cur)? as usize;
        let max_abs_lat_rad = read_f64(bytes, &mut cur)?;
        let dist_heuristic_scale = read_f64(bytes, &mut cur)?;
        let dur_heuristic_scale = read_f64(bytes, &mut cur)?;
        let hv_heuristic_scale = read_f64(bytes, &mut cur)?;
        let max_speed_dm_per_ds = read_f64(bytes, &mut cur)?;
        let expected_crc = read_u32(bytes, &mut cur)?;
        debug_assert_eq!(cur, 72);

        let payload = &bytes[72..];
        let actual_crc = crc32_ieee(payload);
        if actual_crc != expected_crc {
            return Err(GraphError::InvalidFormat(format!(
                "CRC32 mismatch: expected {expected_crc:#010x}, got {actual_crc:#010x}"
            )));
        }

        let mut pcur = 0;
        let lat_e7 = read_i32_vec(payload, &mut pcur, node_count)?;
        let lon_e7 = read_i32_vec(payload, &mut pcur, node_count)?;
        let snapped_lat_e7 = read_i32_vec(payload, &mut pcur, node_count)?;
        let snapped_lon_e7 = read_i32_vec(payload, &mut pcur, node_count)?;
        let fwd_offsets = read_u32_vec(payload, &mut pcur, node_count + 1)?;
        let fwd_targets = read_u32_vec(payload, &mut pcur, edge_count)?;
        let fwd_dist_dm = read_u32_vec(payload, &mut pcur, edge_count)?;
        let fwd_dur_ds = read_u32_vec(payload, &mut pcur, edge_count)?;
        let fwd_hv_dm = read_u32_vec(payload, &mut pcur, edge_count)?;
        let fwd_name_id = read_u16_vec(payload, &mut pcur, edge_count)?;

        let mut street_names = Vec::with_capacity(street_name_count);
        for _ in 0..street_name_count {
            street_names.push(read_str(payload, &mut pcur)?);
        }

        let mut pois = Vec::with_capacity(poi_count);
        for _ in 0..poi_count {
            let node_idx = read_u32(payload, &mut pcur)?;
            let lat = read_i32(payload, &mut pcur)?;
            let lon = read_i32(payload, &mut pcur)?;
            let snap_distance_dm = read_u32(payload, &mut pcur)?;
            let id = read_str(payload, &mut pcur)?;
            let name = read_str(payload, &mut pcur)?;
            let short_name = read_str(payload, &mut pcur)?;
            let category = read_str(payload, &mut pcur)?;
            let category_vi = read_str(payload, &mut pcur)?;
            let search_key = read_str(payload, &mut pcur)?;
            pois.push(PoiRecord {
                node_idx,
                lat_e7: lat,
                lon_e7: lon,
                snap_distance_dm,
                id,
                name,
                short_name,
                category,
                category_vi,
                search_key,
            });
        }

        Self::from_parts(
            flags,
            max_abs_lat_rad,
            dist_heuristic_scale,
            dur_heuristic_scale,
            hv_heuristic_scale,
            max_speed_dm_per_ds,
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
    }

    #[inline]
    pub fn find_poi(&self, poi_id: &str) -> Option<&PoiRecord> {
        self.poi_by_id.get(poi_id).map(|&idx| &self.pois[idx])
    }

    #[inline]
    pub fn street_name(&self, name_id: u16) -> &str {
        self.street_names
            .get(name_id as usize)
            .map(String::as_str)
            .unwrap_or("")
    }

    /// Accent-insensitive Vietnamese POI search.
    pub fn search_pois(&self, query: &str, limit: usize) -> Vec<&PoiRecord> {
        let q = fold_vietnamese_ascii(query);
        if q.is_empty() {
            return self.pois.iter().take(limit).collect();
        }
        let mut matches: Vec<(u8, &PoiRecord)> = Vec::new();
        for poi in &self.pois {
            let short_folded = fold_vietnamese_ascii(&poi.short_name);
            if short_folded.starts_with(&q) || poi.id.starts_with(&q) {
                matches.push((0, poi));
            } else if short_folded.contains(&q) {
                matches.push((1, poi));
            } else if poi.search_key.contains(&q) {
                matches.push((2, poi));
            }
        }
        matches.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.short_name.cmp(&b.1.short_name)));
        matches.into_iter().take(limit).map(|(_, p)| p).collect()
    }

    /// Look up the forward edge index `(u -> v)` if one exists.
    #[inline]
    pub fn find_forward_edge(&self, u: u32, v: u32) -> Option<usize> {
        let start = self.fwd_offsets[u as usize] as usize;
        let end = self.fwd_offsets[u as usize + 1] as usize;
        for e in start..end {
            if self.fwd_targets[e] == v {
                return Some(e);
            }
        }
        None
    }

    #[inline]
    pub fn node_lat_lon(&self, node: u32) -> (f64, f64) {
        (
            self.lat_e7[node as usize] as f64 * 1e-7,
            self.lon_e7[node as usize] as f64 * 1e-7,
        )
    }
}

fn build_backward_csr(
    node_count: usize,
    fwd_offsets: &[u32],
    fwd_targets: &[u32],
    fwd_dist_dm: &[u32],
    fwd_dur_ds: &[u32],
    fwd_hv_dm: &[u32],
) -> (Vec<u32>, Vec<u32>, Vec<u32>, Vec<u32>, Vec<u32>) {
    let edge_count = fwd_targets.len();
    let mut bwd_offsets = vec![0_u32; node_count + 1];
    for &t in fwd_targets {
        bwd_offsets[t as usize + 1] += 1;
    }
    for i in 0..node_count {
        bwd_offsets[i + 1] += bwd_offsets[i];
    }

    let mut write_pos = bwd_offsets[..node_count].to_vec();
    let mut bwd_sources = vec![0_u32; edge_count];
    let mut bwd_dist_dm = vec![0_u32; edge_count];
    let mut bwd_dur_ds = vec![0_u32; edge_count];
    let mut bwd_hv_dm = vec![0_u32; edge_count];

    for u in 0..node_count {
        let start = fwd_offsets[u] as usize;
        let end = fwd_offsets[u + 1] as usize;
        for e in start..end {
            let v = fwd_targets[e] as usize;
            let pos = write_pos[v] as usize;
            write_pos[v] += 1;
            bwd_sources[pos] = u as u32;
            bwd_dist_dm[pos] = fwd_dist_dm[e];
            bwd_dur_ds[pos] = fwd_dur_ds[e];
            bwd_hv_dm[pos] = fwd_hv_dm[e];
        }
    }

    (bwd_offsets, bwd_sources, bwd_dist_dm, bwd_dur_ds, bwd_hv_dm)
}

fn write_str(buf: &mut Vec<u8>, s: &str) {
    let bytes = s.as_bytes();
    let len = bytes.len().min(u16::MAX as usize) as u16;
    buf.extend_from_slice(&len.to_le_bytes());
    buf.extend_from_slice(&bytes[..len as usize]);
}

fn read_u32(bytes: &[u8], cur: &mut usize) -> Result<u32, GraphError> {
    if *cur + 4 > bytes.len() {
        return Err(GraphError::InvalidFormat("Unexpected EOF reading u32".into()));
    }
    let val = u32::from_le_bytes(bytes[*cur..*cur + 4].try_into().unwrap());
    *cur += 4;
    Ok(val)
}

fn read_i32(bytes: &[u8], cur: &mut usize) -> Result<i32, GraphError> {
    if *cur + 4 > bytes.len() {
        return Err(GraphError::InvalidFormat("Unexpected EOF reading i32".into()));
    }
    let val = i32::from_le_bytes(bytes[*cur..*cur + 4].try_into().unwrap());
    *cur += 4;
    Ok(val)
}

fn read_u16(bytes: &[u8], cur: &mut usize) -> Result<u16, GraphError> {
    if *cur + 2 > bytes.len() {
        return Err(GraphError::InvalidFormat("Unexpected EOF reading u16".into()));
    }
    let val = u16::from_le_bytes(bytes[*cur..*cur + 2].try_into().unwrap());
    *cur += 2;
    Ok(val)
}

fn read_f64(bytes: &[u8], cur: &mut usize) -> Result<f64, GraphError> {
    if *cur + 8 > bytes.len() {
        return Err(GraphError::InvalidFormat("Unexpected EOF reading f64".into()));
    }
    let val = f64::from_le_bytes(bytes[*cur..*cur + 8].try_into().unwrap());
    *cur += 8;
    Ok(val)
}

fn read_u32_vec(bytes: &[u8], cur: &mut usize, count: usize) -> Result<Vec<u32>, GraphError> {
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_u32(bytes, cur)?);
    }
    Ok(out)
}

fn read_i32_vec(bytes: &[u8], cur: &mut usize, count: usize) -> Result<Vec<i32>, GraphError> {
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_i32(bytes, cur)?);
    }
    Ok(out)
}

fn read_u16_vec(bytes: &[u8], cur: &mut usize, count: usize) -> Result<Vec<u16>, GraphError> {
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        out.push(read_u16(bytes, cur)?);
    }
    Ok(out)
}

fn read_str(bytes: &[u8], cur: &mut usize) -> Result<String, GraphError> {
    let len = read_u16(bytes, cur)? as usize;
    if *cur + len > bytes.len() {
        return Err(GraphError::InvalidFormat("Unexpected EOF reading string".into()));
    }
    let s = std::str::from_utf8(&bytes[*cur..*cur + len])
        .map_err(|_| GraphError::InvalidFormat("Invalid UTF-8 string".into()))?
        .to_owned();
    *cur += len;
    Ok(s)
}

#[cfg(test)]
mod tests {
    use super::fold_vietnamese_ascii;

    #[test]
    fn vietnamese_folding_works() {
        assert_eq!(fold_vietnamese_ascii("Phúc Đạt Tower"), "phuc dat tower");
        assert_eq!(
            fold_vietnamese_ascii("Trường Đại học Bách khoa - ĐHQG-HCM"),
            "truong dai hoc bach khoa dhqg hcm"
        );
    }
}
