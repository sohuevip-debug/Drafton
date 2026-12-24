//! CPU-only AAGNet inference, independent of CAD kernels.
pub mod graph;
pub mod model;
pub mod features;
pub mod dataset;
pub mod metrics;
pub mod manufacturing;
pub use graph::{GraphInput, Statistics};
pub use model::{Model, Predictions, FeaturePredictions};
pub const SCHEMA_VERSION:u32=1;

pub const UPSTREAM_COMMIT: &str = "e0e36b7a12a7f01a29d7be36efc22730d293a1bd";
pub const CHECKPOINT_GIT_BLOB: &str = "cba2f05c35b83e89c757f7a7797f10de0a821355";
