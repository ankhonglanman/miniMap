//! Zero-dependency, zero-allocation navigation core for Làng Đại học & Phúc Đạt Tower.

pub mod algo_demo;
pub mod gps;
pub mod graph;
pub mod heap;
pub mod network_flow;
pub mod routing;
pub mod session;
pub mod spatial;

pub use gps::{GpsFilter, GpsFix, MapMatch, MapMatcher};
pub use graph::{fold_vietnamese_ascii, CsrGraph, GraphError, PoiRecord};
pub use heap::QuaternaryMinHeap;
pub use routing::{
    astar, bidirectional_astar, dijkstra, BiSearchScratch, RouteStats, SearchScratch, WeightMetric,
};
pub use session::{NavSession, NavStateUpdate};
pub use spatial::SpatialGrid;
