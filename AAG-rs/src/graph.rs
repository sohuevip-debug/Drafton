use anyhow::{ensure, Context, Result};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

pub const FACE_ATTRS: usize = 10;
pub const EDGE_ATTRS: usize = 12;
pub const GRID_SIZE: usize = 7 * 5 * 5;

/// One solid, dense face-row ordering, directed edges in original extractor order.
/// Caller must scale geometry before extraction as in upstream. UV layout NCHW.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GraphInput {
    pub face_ids: Vec<u64>,
    pub face_attr: Vec<[f32; FACE_ATTRS]>,
    pub edge_src: Vec<usize>,
    pub edge_dst: Vec<usize>,
    pub edge_attr: Vec<[f32; EDGE_ATTRS]>,
    pub face_grid: Vec<Vec<f32>>,
}

impl GraphInput {
    pub fn validate(&self) -> Result<()> {
        let n = self.face_ids.len();
        let e = self.edge_src.len();
        ensure!(n > 0, "empty solid");
        ensure!(self.face_ids.iter().copied().collect::<HashSet<_>>().len() == n, "duplicate face IDs");
        ensure!(self.face_attr.len() == n && self.face_grid.len() == n, "face row count mismatch");
        ensure!(self.edge_dst.len() == e && self.edge_attr.len() == e, "edge row count mismatch");
        ensure!(self.edge_src.iter().chain(&self.edge_dst).all(|&i| i < n), "edge endpoint out of bounds");
        ensure!(self.face_grid.iter().all(|r| r.len() == GRID_SIZE), "invalid UV grid shape");
        ensure!(self.face_attr.iter().flatten().chain(self.edge_attr.iter().flatten()).chain(self.face_grid.iter().flatten()).all(|x| x.is_finite()), "nonfinite feature");
        Ok(())
    }

    /// Load the original extractor's graph JSON, preserving row order. Source IDs
    /// must be provided by the caller, not guessed from STEP/OCCT traversal.
    pub fn from_upstream_json(json: &str, face_ids: Vec<u64>) -> Result<Self> {
        #[derive(Deserialize)]
        struct Adjacency { num_nodes: usize, edges: [Vec<usize>; 2] }
        #[derive(Deserialize)]
        #[serde(untagged)]
        enum Scalar { Number(f32), Boolean(bool) }
        impl Scalar {fn as_f32(self)->f32{match self{Self::Number(x)=>x,Self::Boolean(x)=>if x{1.0}else{0.0}}}}
        #[derive(Deserialize)]
        struct Raw {
            graph: Adjacency,
            graph_face_attr: Vec<[Scalar; FACE_ATTRS]>,
            graph_edge_attr: Vec<[Scalar; EDGE_ATTRS]>,
            graph_face_grid: Vec<Vec<Vec<Vec<Scalar>>>>,
        }
        let raw: Raw = serde_json::from_str(json).context("upstream graph JSON")?;
        ensure!(raw.graph.num_nodes == face_ids.len(), "source face ID count mismatch");
        ensure!(raw.graph_face_grid.iter().all(|g| g.len() == 7 && g.iter().all(|c| c.len() == 5 && c.iter().all(|r| r.len() == 5))), "expected N x 7 x 5 x 5 grid");
        let [edge_src, edge_dst] = raw.graph.edges;
        let input = Self {
            face_ids, edge_src, edge_dst,
            face_attr: raw.graph_face_attr.into_iter().map(|r|r.map(Scalar::as_f32)).collect(), edge_attr: raw.graph_edge_attr.into_iter().map(|r|r.map(Scalar::as_f32)).collect(),
            face_grid: raw.graph_face_grid.into_iter().map(|g| g.into_iter().flatten().flatten().map(Scalar::as_f32).collect()).collect(),
        };
        input.validate()?;
        Ok(input)
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct Statistics {
    pub mean_face_attr: [f64; FACE_ATTRS],
    pub std_face_attr: [f64; FACE_ATTRS],
    pub mean_edge_attr: [f64; EDGE_ATTRS],
    pub std_edge_attr: [f64; EDGE_ATTRS],
}
impl Statistics {
    pub fn upstream() -> Result<Self> {
        Ok(serde_json::from_str(include_str!("../assets/attr_stat.json"))?)
    }
    pub fn standardize(&self, graph: &GraphInput) -> Result<(Vec<f32>, Vec<f32>)> {
        graph.validate()?;
        fn norm<const D: usize>(rows: &[[f32; D]], mean: &[f64; D], std: &[f64; D]) -> Result<Vec<f32>> {
            ensure!(mean.iter().all(|x| x.is_finite()) && std.iter().all(|x| x.is_finite() && *x >= 0.0), "invalid statistics");
            let out: Vec<f32> = rows.iter().flat_map(|row| (0..D).map(move |i| (((row[i] as f64 - mean[i]) as f32) as f64 / if std[i] < 1e-8 { 1.0 } else { std[i] }) as f32)).collect();
            ensure!(out.iter().all(|x| x.is_finite()), "nonfinite normalized feature");
            Ok(out)
        }
        Ok((norm(&graph.face_attr, &self.mean_face_attr, &self.std_face_attr)?, norm(&graph.edge_attr, &self.mean_edge_attr, &self.std_edge_attr)?))
    }
}
