//! Unified exact geometry service shared by AI, DFM and AAG.
//!
//! One import produces one `ExactGeometryBundle` per cad-IR Document. Every
//! consumer reads the same `Solid` handles, the same verified OCCT face/edge
//! identity maps and the same capability report. XDE re-reading is a controlled
//! compatibility fallback only; it is never used to silently replace a
//! malformed CAD-IR B-Rep without identity verification.

use std::collections::HashMap;

use cad_ir::{GeometryId, attributes::AttributeOwner};
use cad_ir_consumer::ConsumedExactGeometry;
use cadrum::Solid;

use cad_ir::topology::TopologyId as IrTopologyId;

/// Where an exact OCCT shape came from. Reported verbatim in DFM/AI reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExactGeometrySource {
    /// Native BREP payload attached by the STEP importer from the same in-memory
    /// XDE solid and restored by `cad-ir-consumer`.
    CadIrBrepPayload,
    /// Canonical kernel-neutral reconstruction from the CAD-IR B-Rep.
    CadIrKernelNeutral,
    /// Controlled XDE compatibility re-read with verified identity witness.
    XdeFallback,
    /// No exact geometry: display mesh only.
    DisplayMeshOnly,
}

/// Concrete geometric queries a geometry supports. AI tasks and DFM rules must
/// check these before evaluating; missing capability means `NotEvaluated`,
/// never a fabricated risk.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GeometryCapabilities {
    pub exact_solid: bool,
    pub exact_open_shell: bool,
    pub exact_surface: bool,
    pub complete_topology: bool,
    pub partial_topology: bool,
    pub face_identity_map: bool,
    pub edge_identity_map: bool,
    pub distance_query: bool,
    pub containment_query: bool,
    pub ray_query: bool,
    pub interference_query: bool,
    pub display_mesh_only: bool,
}

impl ExactGeometrySource {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::CadIrBrepPayload => "cad_ir_brep_payload",
            Self::CadIrKernelNeutral => "cad_ir_kernel_neutral",
            Self::XdeFallback => "xde_fallback",
            Self::DisplayMeshOnly => "display_mesh_only",
        }
    }
}

impl GeometryCapabilities {
    pub fn to_json(self) -> serde_json::Value {
        serde_json::json!({
            "exact_solid": self.exact_solid,
            "exact_open_shell": self.exact_open_shell,
            "exact_surface": self.exact_surface,
            "complete_topology": self.complete_topology,
            "partial_topology": self.partial_topology,
            "face_identity_map": self.face_identity_map,
            "edge_identity_map": self.edge_identity_map,
            "distance_query": self.distance_query,
            "containment_query": self.containment_query,
            "ray_query": self.ray_query,
            "interference_query": self.interference_query,
            "display_mesh_only": self.display_mesh_only,
        })
    }

    pub const NONE: Self = Self {
        exact_solid: false,
        exact_open_shell: false,
        exact_surface: false,
        complete_topology: false,
        partial_topology: false,
        face_identity_map: false,
        edge_identity_map: false,
        distance_query: false,
        containment_query: false,
        ray_query: false,
        interference_query: false,
        display_mesh_only: true,
    };
}

/// Reason a task or rule cannot run against a geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CapabilityGap {
    MissingInput,
    InvalidGeometry,
    NotEvaluated,
    UnsupportedGeometry,
}

#[derive(Clone, Debug)]
pub struct ExactGeometryEntry {
    pub geometry_id: GeometryId,
    pub source: ExactGeometrySource,
    pub capabilities: GeometryCapabilities,
    /// Local-space exact solids; shallow handles sharing the imported OCCT TShape.
    pub solids: Vec<Solid>,
    pub occt_face_ids: HashMap<IrTopologyId, u64>,
    pub occt_edge_ids: HashMap<IrTopologyId, u64>,
    pub unit_scale_to_mm: Option<f64>,
    pub geometry_quality: String,
}

#[derive(Clone, Debug, Default)]
pub struct ExactGeometryBundle {
    pub entries: HashMap<GeometryId, ExactGeometryEntry>,
    pub solids_by_geometry: HashMap<GeometryId, Vec<Solid>>,
    pub notes: Vec<String>,
    pub cad_ir_payload_count: usize,
    pub xde_fallback_count: usize,
}

impl ExactGeometryBundle {
    /// Build one canonical bundle from the consumed scene.
    pub fn build(
        document: &cad_ir::Document,
        exact_geometries: &[ConsumedExactGeometry],
    ) -> Self {
        let mut bundle = Self::default();
        let mut xde_solids: Option<Result<HashMap<GeometryId, Solid>, String>> = None;
        let mut geometry_ids: Vec<GeometryId> = document.geometries.keys().copied().collect();
        geometry_ids.sort_by_key(|id| id.0);
        for geometry_id in geometry_ids {
            let Some(geometry) = document.geometries.get(&geometry_id) else { continue };
            let exact = exact_geometries.iter().rev().find(|e| e.geometry_id == geometry_id);
            let has_payload = has_occt_brep_payload(document, geometry_id);
            let unit_scale_to_mm = exact.and_then(|e| e.unit_scale_to_mm);
            let mut solids: Vec<Solid> = exact
                .map(|e| e.occt_solids.iter().map(Solid::shallow).collect())
                .unwrap_or_default();
            let mut source = if solids.is_empty() {
                ExactGeometrySource::DisplayMeshOnly
            } else if has_payload {
                ExactGeometrySource::CadIrBrepPayload
            } else {
                ExactGeometrySource::CadIrKernelNeutral
            };
            let mut occt_face_ids = exact.map(|e| e.occt_face_ids.clone()).unwrap_or_default();
            let mut occt_edge_ids = exact.map(|e| e.occt_edge_ids.clone()).unwrap_or_default();

            // Native XDE payloads intentionally carry no canonical face map
            // (the canonical snapshot may have rejected the shape). Derive and
            // verify the identity map against the stored STEP witness before
            // exposing any face/edge identity to AI or DFM.
            if !solids.is_empty() && occt_face_ids.is_empty() {
                if let (Some(solid), Ok(reference)) =
                    (solids.first(), crate::step_upstream::document_reference(document, geometry_id))
                {
                    if let Some(brep) = brep_of(geometry) {
                        match crate::aag_recognition::xde_solid_identity_map(brep, solid, Some(&reference)) {
                            Ok((faces, edges)) => {
                                occt_face_ids = faces;
                                occt_edge_ids = edges;
                            }
                            Err(error) => bundle.notes.push(format!(
                                "几何 {}：原生精确实体已恢复，但身份见证验证失败（{error}）；仅可作为无 FaceId 的几何使用",
                                geometry_id.0
                            )),
                        }
                    }
                }
            }

            // Controlled compatibility fallback: only when CAD-IR has no exact
            // solid, and only through a verified XDE identity witness.
            if solids.is_empty() && matches!(geometry.data, cad_ir::GeometryData::BRep(_) | cad_ir::GeometryData::Hybrid { .. }) {
                let fallback = xde_solids.get_or_insert_with(|| crate::aag_recognition::load_step_xde_solids(document));
                match fallback {
                    Ok(map) => {
                        if let Some(solid) = map.get(&geometry_id) {
                            solids.push(Solid::shallow(solid));
                            source = ExactGeometrySource::XdeFallback;
                            if let (Some(brep), Ok(reference)) =
                                (brep_of(geometry), crate::step_upstream::document_reference(document, geometry_id))
                            {
                                match crate::aag_recognition::xde_solid_identity_map(brep, solid, Some(&reference)) {
                                    Ok((faces, edges)) => {
                                        occt_face_ids = faces;
                                        occt_edge_ids = edges;
                                    }
                                    Err(error) => bundle.notes.push(format!(
                                        "几何 {}：XDE 回退身份见证验证失败（{error}）；已标记部分拓扑，不提供 FaceId 映射",
                                        geometry_id.0
                                    )),
                                }
                            }
                        }
                    }
                    Err(error) => bundle.notes.push(format!("几何 {}：XDE 回退不可用（{error}）", geometry_id.0)),
                }
            }

            let expected_faces = brep_of(geometry).map(|b| b.faces.len()).unwrap_or(0);
            let expected_edges = brep_of(geometry).map(|b| b.edges.len()).unwrap_or(0);
            let face_identity_map = expected_faces > 0 && occt_face_ids.len() == expected_faces;
            let edge_identity_map = expected_edges > 0 && occt_edge_ids.len() == expected_edges;
            let valid_solids = !solids.is_empty() && solids.iter().all(Solid::is_valid);
            let exact_solid = valid_solids && solids.len() == 1;
            let exact_open_shell = !solids.is_empty() && !valid_solids;
            let complete_topology = exact_solid && face_identity_map && edge_identity_map;
            let partial_topology = (exact_solid || exact_open_shell) && !complete_topology;
            let capabilities = GeometryCapabilities {
                exact_solid,
                exact_open_shell,
                exact_surface: exact_solid || exact_open_shell,
                complete_topology,
                partial_topology,
                face_identity_map,
                edge_identity_map,
                distance_query: exact_solid,
                containment_query: exact_solid,
                ray_query: exact_solid,
                interference_query: exact_solid,
                display_mesh_only: !exact_solid && !exact_open_shell,
            };
            let geometry_quality = if complete_topology {
                "verified_exact_solid".into()
            } else if exact_solid {
                "exact_solid_without_full_identity_map".into()
            } else if exact_open_shell {
                "exact_open_shell".into()
            } else {
                "display_mesh_only".into()
            };
            match source {
                ExactGeometrySource::CadIrBrepPayload | ExactGeometrySource::CadIrKernelNeutral => {
                    bundle.cad_ir_payload_count += 1;
                }
                ExactGeometrySource::XdeFallback => bundle.xde_fallback_count += 1,
                ExactGeometrySource::DisplayMeshOnly => {}
            }
            bundle.solids_by_geometry.insert(geometry_id, solids.clone());
            bundle.entries.insert(geometry_id, ExactGeometryEntry {
                geometry_id,
                source,
                capabilities,
                solids,
                occt_face_ids,
                occt_edge_ids,
                unit_scale_to_mm,
                geometry_quality,
            });
        }
        bundle
    }

    pub fn entry(&self, geometry_id: GeometryId) -> Option<&ExactGeometryEntry> {
        self.entries.get(&geometry_id)
    }

    pub fn capabilities(&self, geometry_id: GeometryId) -> GeometryCapabilities {
        self.entries.get(&geometry_id)
            .map(|entry| entry.capabilities)
            .unwrap_or(GeometryCapabilities::NONE)
    }

    /// Check required capabilities before running a task or rule.
    pub fn check(
        &self,
        geometry_id: GeometryId,
        exact_solid: bool,
        face_identity: bool,
        distance: bool,
        interference: bool,
    ) -> Result<(), CapabilityGap> {
        let caps = self.capabilities(geometry_id);
        if caps.display_mesh_only {
            return Err(CapabilityGap::MissingInput);
        }
        if caps.exact_open_shell && !caps.exact_solid {
            return Err(CapabilityGap::UnsupportedGeometry);
        }
        if (exact_solid && !caps.exact_solid)
            || (face_identity && !caps.face_identity_map)
            || (distance && !caps.distance_query)
            || (interference && !caps.interference_query)
        {
            return Err(CapabilityGap::UnsupportedGeometry);
        }
        Ok(())
    }

    /// Compact capability summary for DFM / AI reports.
    pub fn report(&self) -> serde_json::Value {
        let mut entries = Vec::new();
        for (id, entry) in &self.entries {
            entries.push(serde_json::json!({
                "geometry_id": id.0,
                "source": entry.source.as_str(),
                "quality": entry.geometry_quality,
                "capabilities": entry.capabilities.to_json(),
                "solid_count": entry.solids.len(),
                "face_identity_count": entry.occt_face_ids.len(),
                "edge_identity_count": entry.occt_edge_ids.len(),
            }));
        }
        serde_json::json!({
            "cad_ir_payload_geometries": self.cad_ir_payload_count,
            "xde_fallback_geometries": self.xde_fallback_count,
            "notes": self.notes,
            "geometries": entries,
        })
    }
}

fn brep_of(geometry: &cad_ir::Geometry) -> Option<&cad_ir::topology::BRepTopology> {
    match &geometry.data {
        cad_ir::GeometryData::BRep(brep) | cad_ir::GeometryData::Hybrid { brep, .. } => Some(brep),
        _ => None,
    }
}

fn has_occt_brep_payload(document: &cad_ir::Document, geometry_id: GeometryId) -> bool {
    document.native_attributes.iter()
        .filter(|set| set.owner == AttributeOwner::Geometry(geometry_id))
        .filter(|set| set.namespace == "occt.brep")
        .flat_map(|set| set.attributes.iter())
        .any(|attribute| attribute.name == "brep_bin")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_exact_geometry_is_reported_as_missing_input() {
        let bundle = ExactGeometryBundle::default();
        assert_eq!(
            bundle.check(GeometryId(1), true, true, true, true),
            Err(CapabilityGap::MissingInput)
        );
        assert_eq!(bundle.capabilities(GeometryId(1)), GeometryCapabilities::NONE);
    }

    #[test]
    fn report_separates_cad_ir_payload_and_xde_fallback_counts() {
        let mut bundle = ExactGeometryBundle::default();
        bundle.cad_ir_payload_count = 41;
        bundle.xde_fallback_count = 2;
        bundle.entries.insert(GeometryId(7), ExactGeometryEntry {
            geometry_id: GeometryId(7),
            source: ExactGeometrySource::XdeFallback,
            capabilities: GeometryCapabilities { exact_solid: true, ..GeometryCapabilities::NONE },
            solids: Vec::new(),
            occt_face_ids: HashMap::new(),
            occt_edge_ids: HashMap::new(),
            unit_scale_to_mm: Some(1.0),
            geometry_quality: "verified_exact_solid".into(),
        });
        let report = bundle.report();
        assert_eq!(report["cad_ir_payload_geometries"], 41);
        assert_eq!(report["xde_fallback_geometries"], 2);
        assert_eq!(report["geometries"][0]["source"], "xde_fallback");
    }
}
