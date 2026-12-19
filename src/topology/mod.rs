//! Exact B-Rep topology, adjacency graph, source identity and result mapping.
pub mod brep_aag;
pub mod topology_features;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeAdjacencyKind {
    Convex,
    Concave,
    Smooth,
    Unknown,
}
