//! Native recognition contracts shared by geometry, AAG and feature stages.
//!
//! This module is the contract-first boundary for directly porting the useful
//! Quiddity/Haecceity capabilities into Drafton's Rust/CAD-IR/AAG engine. The
//! old calls are temporary migration references and are removed as each native
//! capability reaches parity.
use cad_ir::topology::{BRepTopology, CurveGeometry, Curve2D, SurfaceGeometry, TopologyId, WireRole};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct TolerancePolicy {
    pub(crate) absolute_mm: f64,
    pub(crate) relative: f64,
    pub(crate) angular_rad: f64,
    pub(crate) parameter: f64,
    pub(crate) maximum_mm: f64,
}

impl Default for TolerancePolicy {
    fn default() -> Self {
        Self {
            absolute_mm: 1.0e-7,
            relative: 1.0e-9,
            angular_rad: 1.0e-8,
            parameter: 1.0e-9,
            maximum_mm: 1.0,
        }
    }
}

impl TolerancePolicy {
    pub(crate) fn length(self, model_length_mm: f64) -> Result<f64, QueryError> {
        if !model_length_mm.is_finite() || model_length_mm < 0.0 {
            return Err(QueryError::InvalidInput("model length is not finite"));
        }
        let value = self.absolute_mm.max(model_length_mm * self.relative);
        if !value.is_finite() || value <= 0.0 || value > self.maximum_mm {
            return Err(QueryError::ToleranceOutOfRange);
        }
        Ok(value)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PointClassification {
    Inside,
    Outside,
    On,
    Unknown,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum QueryError {
    MissingEntity(TopologyId),
    Unsupported(&'static str),
    InvalidInput(&'static str),
    NumericalFailure(&'static str),
    ToleranceOutOfRange,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BoundaryLoop {
    pub(crate) edges: Vec<TopologyId>,
    pub(crate) outer: Option<bool>,
}

/// Geometry queries consumed by native topology and machining recognizers.
/// Implementations must return an explicit error or `Unknown` when evidence is
/// unavailable. They must never turn a failed query into a zero or a default
/// plane.
pub(crate) trait GeometryQuery {
    fn face_geometry(&self, face: TopologyId) -> Result<SurfaceGeometry, QueryError>;
    fn edge_geometry(&self, edge: TopologyId) -> Result<CurveGeometry, QueryError>;
    fn face_boundary(&self, face: TopologyId) -> Result<Vec<BoundaryLoop>, QueryError>;
    fn face_normal(&self, face: TopologyId, uv: [f64; 2]) -> Result<[f64; 3], QueryError>;
    fn face_area(&self, face: TopologyId) -> Result<f64, QueryError>;
    fn edge_length(&self, edge: TopologyId) -> Result<f64, QueryError>;
    fn classify_point(&self, solid: TopologyId, point: [f64; 3]) -> Result<PointClassification, QueryError>;
    fn evaluate_curve_2d(&self, curve: &Curve2D, parameter: f64) -> Result<[f64; 2], QueryError>;
}

/// Strict CAD-IR descriptor query used by native recognizers. It publishes
/// only data present in the source B-Rep. Measurements and point classification
/// remain explicit errors until an exact query provider is attached.
pub(crate) struct CadIrGeometryQuery<'a> { pub(crate) brep: &'a BRepTopology }

impl<'a> CadIrGeometryQuery<'a> {
    fn face(&self, id: TopologyId) -> Result<&cad_ir::topology::BRepFace, QueryError> { self.brep.faces.iter().find(|face| face.id == id).ok_or(QueryError::MissingEntity(id)) }
    fn edge(&self, id: TopologyId) -> Result<&cad_ir::topology::BRepEdge, QueryError> { self.brep.edges.iter().find(|edge| edge.id == id).ok_or(QueryError::MissingEntity(id)) }
}

impl GeometryQuery for CadIrGeometryQuery<'_> {
    fn face_geometry(&self, face: TopologyId) -> Result<SurfaceGeometry, QueryError> { Ok(self.face(face)?.surface.clone()) }
    fn edge_geometry(&self, edge: TopologyId) -> Result<CurveGeometry, QueryError> { Ok(self.edge(edge)?.curve.clone()) }
    fn face_boundary(&self, face: TopologyId) -> Result<Vec<BoundaryLoop>, QueryError> {
        let source = self.face(face)?;
        let mut output = Vec::new();
        for (index, wire_id) in source.wires.iter().enumerate() {
            let wire = self.brep.wires.iter().find(|wire| wire.id == *wire_id).ok_or(QueryError::MissingEntity(*wire_id))?;
            let edges = if !wire.edge_uses.is_empty() { wire.edge_uses.iter().map(|use_| use_.edge).collect() } else { wire.edges.clone() };
            let role = source.wire_roles.get(index).copied().unwrap_or(WireRole::Unknown);
            output.push(BoundaryLoop { edges, outer: match role { WireRole::Outer => Some(true), WireRole::Inner => Some(false), WireRole::Unknown => None } });
        }
        Ok(output)
    }
    fn face_normal(&self, face: TopologyId, _uv: [f64; 2]) -> Result<[f64; 3], QueryError> {
        match self.face(face)?.surface { SurfaceGeometry::Plane { normal, .. } => Ok(normal.0), _ => Err(QueryError::Unsupported("exact surface normal query for this surface")) }
    }
    fn face_area(&self, _face: TopologyId) -> Result<f64, QueryError> { Err(QueryError::Unsupported("face area query provider not attached")) }
    fn edge_length(&self, _edge: TopologyId) -> Result<f64, QueryError> { Err(QueryError::Unsupported("edge length query provider not attached")) }
    fn classify_point(&self, _solid: TopologyId, _point: [f64; 3]) -> Result<PointClassification, QueryError> { Err(QueryError::Unsupported("solid point classification provider not attached")) }
    fn evaluate_curve_2d(&self, curve: &Curve2D, parameter: f64) -> Result<[f64; 2], QueryError> { curve.point_at_parameter(parameter).map(|point| point.0).ok_or(QueryError::NumericalFailure("2D curve evaluation failed")) }
}
