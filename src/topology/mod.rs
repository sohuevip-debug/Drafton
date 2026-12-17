//! Exact B-Rep topology, adjacency graph, generic graph rules and transitions.
pub mod brep_aag;
pub mod aag_rules;
pub mod aag_fold;
pub mod topology_features;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeAdjacencyKind {
    Convex,
    Concave,
    Smooth,
    Unknown,
}
