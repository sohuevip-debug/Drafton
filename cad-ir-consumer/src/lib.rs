//! The single format-neutral consumer of cad-IR documents for Drafton.
//!
//! Parser crates must translate source semantics into cad_ir::Document.
//! This crate deliberately has no dependency on any parser or source format.

pub mod kernel_neutral_brep;
mod step_brep;
#[cfg(test)]
mod recovery_tests;

use std::{collections::{BTreeMap, HashMap, HashSet}, io::Cursor};

use cadrum::{Color, DVec3, Edge, Face, Frame, Mesh, Shell, Solid, Surface, SurfaceKind};
use cad_ir::{
    Document, GeometryData, GeometryId, MaterialId, NodeId, Property, SourceFormat, SourceId,
    Transform, UnitSystem, ValidationError,
    attributes::{AttributeOwner, NativeValue},
};
use cad_ir::products::{ComponentOccurrence, EffectiveOccurrenceState, OccurrenceId, ProductDefinitionId};
use cad_ir::relationships::{RelationshipKind, RelationshipTarget};

#[derive(Clone, Copy)]
pub enum ConsumedModelRef {
    Node {
        /// Concrete node occurrence used for selection and visibility.
        node_id: NodeId,
        /// Definition node supplying geometry when this is an expanded instance.
        definition_node_id: Option<NodeId>,
        geometry_id: GeometryId,
    },
    Occurrence {
        occurrence_id: OccurrenceId,
        definition_id: ProductDefinitionId,
        geometry_id: GeometryId,
    },
}

#[derive(Clone)]
pub struct ConsumedModel {
    pub identity: ConsumedModelRef,
    pub hierarchy: Vec<String>,
    pub hierarchy_keys: Vec<String>,
    pub name: String,
    pub visible: bool,
    pub suppressed: bool,
    pub bounds: [DVec3; 2],
    pub source_id: Option<SourceId>,
    pub node_properties: Vec<Property>,
    pub occurrence_properties: Vec<Property>,
    pub geometry_properties: Vec<Property>,
    pub definition_part_number: Option<String>,
    pub definition_description: Option<String>,
    pub mesh: Mesh,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExactGeometryKind {
    BRep,
    Hybrid,
    /// Typed kernel-neutral parametric geometry retained for OCCT reconstruction.
    Parametric,
    /// Triangle-mesh display geometry with a retained opaque OCCT B-Rep payload.
    OcctPayload,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct BRepTopologyStats {
    pub vertices: usize,
    pub edges: usize,
    pub wires: usize,
    pub loops: usize,
    pub coedges: usize,
    pub faces: usize,
    pub shells: usize,
    pub solids: usize,
    pub regions: usize,
    pub bodies: usize,
    pub compounds: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HybridMappingStats {
    pub mapped_triangles: usize,
    pub unmapped_triangles: usize,
    pub mapped_vertices: usize,
    pub unmapped_vertices: usize,
    pub mapped_edges: usize,
    pub unmapped_edges: usize,
}

/// One placed exact-geometry reference in the frontend hand-off inventory.
/// The canonical B-Rep remains owned by the retained cad_ir::Document and is
/// resolved by geometry_id; this record preserves placement and representation
/// semantics without duplicating the topology arena.
pub struct ConsumedExactGeometry {
    pub identity: ConsumedModelRef,
    pub geometry_id: GeometryId,
    /// Index into ConsumedScene::models when this exact reference produced a
    /// viewport mesh. None when exact data is retained but not displayable.
    pub viewport_model_index: Option<usize>,
    /// Whether the viewport triangle face IDs are final OCCT TShape IDs.
    /// A Hybrid source mesh has a different identity namespace.
    pub viewport_uses_occt_face_ids: bool,
    pub viewport_uses_source_mesh: bool,
    pub kind: ExactGeometryKind,
    pub world_transform: Transform,
    /// None means the document unit is unknown; callers must not assume mm.
    pub unit_scale_to_mm: Option<f64>,
    pub topology: BRepTopologyStats,
    pub hybrid_mapping: Option<HybridMappingStats>,
    /// Geometry-local OCCT solids restored by the sole IR consumer from an
    /// explicitly retained native B-Rep payload. Stored only on the first
    /// placed reference for a GeometryId. The solids are not pre-transformed:
    /// apply the world_transform of whichever placed reference is being used.
    /// Other instances share geometry_id without duplicating the B-Rep.
    /// Empty when only topology descriptors are available.
    pub occt_solids: Vec<Solid>,
    /// Open or sheet OCCT shells recovered from kernel-neutral B-Rep. These
    /// remain distinct from solids and are never promoted to closed volumes.
    pub occt_shells: Vec<Shell>,
    /// CAD-IR TopologyId to OCCT TShape ID maps. Only unambiguous identities
    /// that survive OCCT sewing are included.
    pub occt_face_ids: HashMap<cad_ir::topology::TopologyId, u64>,
    pub occt_edge_ids: HashMap<cad_ir::topology::TopologyId, u64>,
    pub occt_vertex_ids: HashMap<cad_ir::topology::TopologyId, u64>,
}

impl ConsumedExactGeometry {
    fn unique_source_id(map: &HashMap<cad_ir::topology::TopologyId,u64>, id:u64)
        -> Option<cad_ir::topology::TopologyId>
    {
        let mut candidates = map.iter().filter_map(|(source,target)| (*target == id).then_some(*source));
        let first = candidates.next()?;
        if candidates.next().is_some() { None } else { Some(first) }
    }
    pub fn source_face_from_occt(&self,id:u64)->Option<cad_ir::topology::TopologyId> {
        Self::unique_source_id(&self.occt_face_ids,id)
    }
    pub fn source_edge_from_occt(&self,id:u64)->Option<cad_ir::topology::TopologyId> {
        Self::unique_source_id(&self.occt_edge_ids,id)
    }
    pub fn source_vertex_from_occt(&self,id:u64)->Option<cad_ir::topology::TopologyId> {
        Self::unique_source_id(&self.occt_vertex_ids,id)
    }
}

pub struct ConsumedScene {
    pub source_format: SourceFormat,
    /// Units declared by the source document.
    pub units: UnitSystem,
    /// Units used by viewport meshes: millimeters when source units are known, otherwise raw/unknown.
    pub viewport_units: UnitSystem,
    pub models: Vec<ConsumedModel>,
    /// Placed B-Rep and Hybrid references for the single frontend/OCCT hand-off.
    pub exact_geometries: Vec<ConsumedExactGeometry>,
    pub diagnostics: Vec<String>,
}

/// Validate and consume a format-neutral document into Navifuse's viewport scene.
///
/// Geometry dispatch is based only on IR representation and document structure,
/// never on source format. Product occurrences are preferred when present because
/// they own placed instances and shared-definition semantics. The original
/// Document remains owned by the caller so exact B-Rep and native payloads remain
/// available to downstream OCCT and compatibility consumers.
/// Errors that must abort import because they corrupt viewport geometry.
///
/// B-Rep topology descriptor errors and hybrid topology-map errors are exact
/// geometry metadata only: real-world CATIA/Creo files routinely carry
/// incomplete or non-manifold descriptors while their display meshes stay
/// perfectly usable. The consumer never reconstructs an OCCT Solid from these
/// unverified descriptors, so their validation state is reported as a
/// diagnostic instead of rejecting the whole document.
fn is_fatal_import_error(error: &ValidationError) -> bool {
    !matches!(
        error,
        ValidationError::InvalidBRepTopology(..)
            | ValidationError::InvalidMeshTopologyMap(..)
            | ValidationError::InvalidFaceIds(..)
            | ValidationError::InvalidTopologyIdentityKey { .. }
            | ValidationError::InvalidTopologyCorrespondenceKey
    )
}

pub fn consume(document: &Document) -> Result<ConsumedScene, Vec<ValidationError>> {
    let validation_errors = match document.validate() {
        Ok(()) => Vec::new(),
        Err(errors) => errors,
    };
    let (fatal_errors, topology_warnings): (Vec<_>, Vec<_>) =
        validation_errors.into_iter().partition(is_fatal_import_error);
    if !fatal_errors.is_empty() {
        return Err(fatal_errors);
    }

    let mut scene = ConsumedScene {
        source_format: document.source.format,
        units: document.units,
        viewport_units: if document.units.convert_length(1.0, UnitSystem::Millimeter).is_some() {
            UnitSystem::Millimeter
        } else {
            UnitSystem::Unknown
        },
        models: Vec::new(),
        exact_geometries: Vec::new(),
        diagnostics: document.diagnostics.iter().map(|item| {
            format!("{:?} [{}]: {}", item.severity, item.code, item.message)
        })
        .chain(topology_warnings.into_iter().map(|error| {
            format!("Warning [ir/topology-incomplete]: {error:?}")
        }))
        .collect(),
    };

    let mut occt_solids_cache: HashMap<GeometryId, Vec<Solid>> = HashMap::new();
    let mut occt_restore_attempted: HashSet<GeometryId> = HashSet::new();
    // Cache local-space tessellation once; instances only apply their own placement.
    let mut occt_mesh_cache: HashMap<GeometryId, cadrum::Mesh> = HashMap::new();
    // One pass over relationships, then O(1) lookups per geometry/triangle.
    let indexes = ConsumerIndexes::build(document);

    if !document.occurrences.is_empty() {
        if document.nodes.values().any(|node| !node.geometries.is_empty()) {
            scene.diagnostics.push(
                concat!(
                    "Both node-tree geometry and product occurrences are present; the consumer uses ",
                    "the occurrence graph as the placed-instance authority to avoid rendering ",
                    "shared definitions twice. Node metadata remains available in the retained IR."
                )
                    .to_string(),
            );
        }
        let mut hierarchy = vec![document.source.file_name.clone()];
        let document_key = document.source.source_path.as_deref()
            .filter(|value| !value.trim().is_empty())
            .unwrap_or(&document.source.file_name);
        let mut hierarchy_keys = vec![format!("ir-document:{document_key}")];
        let roots: Vec<OccurrenceId> = document.occurrences.iter()
            .filter(|occurrence| occurrence.parent.is_none())
            .map(|occurrence| occurrence.id)
            .collect();
        for root in roots {
            visit_occurrence(
                document,
                &indexes,
                root,
                &mut hierarchy,
                &mut hierarchy_keys,
                &mut occt_solids_cache,
                &mut occt_restore_attempted,
                &mut occt_mesh_cache,
                &mut scene,
            );
        }
    } else {
        let definition_nodes: HashSet<NodeId> = document.nodes.values()
            .filter_map(|node| node.instance_of)
            .collect();
        for root in &document.roots {
            visit_node(
                document,
                &indexes,
                *root,
                &Transform::IDENTITY,
                &definition_nodes,
                &mut Vec::new(),
                &mut Vec::new(),
                &mut HashSet::new(),
                None,
                &mut occt_solids_cache,
                &mut occt_restore_attempted,
                &mut occt_mesh_cache,
                &mut scene,
            );
        }
    }

    // Retain one canonical local-space Solid set per GeometryId. Every placed
    // exact reference remains distinct, while large shared B-Reps are stored once.
    let mut assigned_exact_payloads = HashSet::new();
    for exact in &mut scene.exact_geometries {
        if assigned_exact_payloads.insert(exact.geometry_id) {
            exact.occt_solids = occt_solids_cache.remove(&exact.geometry_id).unwrap_or_default();
        }
    }

    if scene.models.is_empty() {
        let geometry_count = document.geometries.len();
        let definition_count = document.product_definitions.len();
        let occurrence_count = document.occurrences.len();
        let node_count = document.nodes.len();
        scene.diagnostics.push(format!(
            "IR consumer produced zero viewport models: {} product definitions, {} occurrences, {} legacy nodes, {} geometry records. The document parsed, but no geometry reached a usable display mesh.",
            definition_count, occurrence_count, node_count, geometry_count,
        ));
        for definition in &document.product_definitions {
            if definition.geometries.is_empty() {
                scene.diagnostics.push(format!(
                    "Product definition {:?} ('{}', {:?}) has no directly attached geometry.",
                    definition.id,
                    definition.name.as_deref().unwrap_or("unnamed"),
                    definition.kind,
                ));
            }
        }
        for (geometry_id, geometry) in &document.geometries {
            scene.diagnostics.push(format!(
                "Unconsumed geometry {:?} ('{}'): {:?}.",
                geometry_id,
                geometry.name.as_deref().unwrap_or("unnamed"),
                match &geometry.data {
                    GeometryData::TriangleMesh(_) => "TriangleMesh",
                    GeometryData::FacetedMesh { .. } => "FacetedMesh",
                    GeometryData::MorphTargetMesh { .. } => "MorphTargetMesh",
                    GeometryData::Primitive(_) => "Primitive",
                    GeometryData::FacetedSurface(_) => "FacetedSurface",
                    GeometryData::Parametric(_) => "Parametric",
                    GeometryData::BRep(_) => "BRep",
                    GeometryData::Hybrid { .. } => "Hybrid",
                },
            ));
        }
    }

    if document.units == UnitSystem::Unknown {
        scene.diagnostics.push(concat!(
            "Document length units are unknown; coordinates were passed through unchanged. ",
            "Unit-calibrated measurement and clash tolerances must not assume millimeters."
        ).to_string());
    }

    Ok(scene)
}

fn record_exact_geometry(
    document: &Document,
    geometry_id: GeometryId,
    identity: ConsumedModelRef,
    world_transform: &Transform,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    scene: &mut ConsumedScene,
) -> Option<usize> {
    let Some(geometry) = document.geometries.get(&geometry_id) else { return None; };
    let (kind, topology, hybrid_mapping) = match &geometry.data {
        GeometryData::TriangleMesh(_)
        | GeometryData::FacetedMesh { .. }
        | GeometryData::MorphTargetMesh { .. }
        | GeometryData::FacetedSurface(_) => {
            // A mesh-only representation can still carry an exact OCCT shape.
            // Do not drop that payload merely because the canonical IR topology
            // arena is absent for this geometry.
            if !has_occt_brep_attribute(document, geometry_id) {
                return None;
            }
            (ExactGeometryKind::OcctPayload, BRepTopologyStats::default(), None)
        }
        GeometryData::Primitive(_) => {
            // Point/line geometry is not a B-Rep display representation. It
            // only enters the exact-geometry hand-off if an explicit OCCT
            // payload exists alongside it.
            if !has_occt_brep_attribute(document, geometry_id) {
                return None;
            }
            (ExactGeometryKind::OcctPayload, BRepTopologyStats::default(), None)
        }
        GeometryData::Parametric(_) => (
            ExactGeometryKind::Parametric,
            BRepTopologyStats::default(),
            None,
        ),
        GeometryData::BRep(brep) => (
            ExactGeometryKind::BRep,
            BRepTopologyStats {
                vertices: brep.vertices.len(),
                edges: brep.edges.len(),
                wires: brep.wires.len(),
                loops: brep.loops.len(),
                coedges: brep.coedges.len(),
                faces: brep.faces.len(),
                shells: brep.shells.len(),
                solids: brep.solids.len(),
                regions: brep.regions.len(),
                bodies: brep.bodies.len(),
                compounds: brep.compounds.len(),
            },
            None,
        ),
        GeometryData::Hybrid {
            brep,
            triangle_face_map,
            vertex_topology_map,
            edge_topology_map,
            mesh,
        } => {
            let mapped_triangles = (0..mesh.indices.len() / 3)
                .filter(|index| triangle_face_map.get(*index).copied().flatten().is_some())
                .count();
            let mapped_vertices = (0..mesh.positions.len())
                .filter(|index| vertex_topology_map.get(*index).copied().flatten().is_some())
                .count();
            let mapped_edges = (0..mesh.edges.len())
                .filter(|index| edge_topology_map.get(*index).copied().flatten().is_some())
                .count();
            let stats = HybridMappingStats {
                mapped_triangles,
                unmapped_triangles: (0..mesh.indices.len() / 3)
                    .filter(|index| triangle_face_map.get(*index).copied().flatten().is_none())
                    .count(),
                mapped_vertices,
                unmapped_vertices: (0..mesh.positions.len())
                    .filter(|index| vertex_topology_map.get(*index).copied().flatten().is_none())
                    .count(),
                mapped_edges,
                unmapped_edges: (0..mesh.edges.len())
                    .filter(|index| edge_topology_map.get(*index).copied().flatten().is_none())
                    .count(),
            };
            (
                ExactGeometryKind::Hybrid,
                BRepTopologyStats {
                    vertices: brep.vertices.len(),
                    edges: brep.edges.len(),
                    wires: brep.wires.len(),
                    loops: brep.loops.len(),
                    coedges: brep.coedges.len(),
                    faces: brep.faces.len(),
                    shells: brep.shells.len(),
                    solids: brep.solids.len(),
                    regions: brep.regions.len(),
                    bodies: brep.bodies.len(),
                    compounds: brep.compounds.len(),
                },
                Some(stats),
            )
        }
    };

    let payload_state = occt_brep_payload(document, geometry_id);
    let mut recovered_shells = Vec::new();
    let mut recovered_face_ids = HashMap::new();
    let mut recovered_edge_ids = HashMap::new();
    let mut recovered_vertex_ids = HashMap::new();
    if matches!(kind, ExactGeometryKind::BRep | ExactGeometryKind::Hybrid) {
        if let Some(previous) = scene.exact_geometries.iter().find(|item| item.geometry_id == geometry_id) {
            recovered_shells = previous.occt_shells.clone();
            recovered_face_ids = previous.occt_face_ids.clone();
            recovered_edge_ids = previous.occt_edge_ids.clone();
            recovered_vertex_ids = previous.occt_vertex_ids.clone();
        } else if occt_restore_attempted.insert(geometry_id) {
            // A valid native payload takes precedence. Invalid bytes must
            // not prevent recovery from complete canonical B-Rep descriptors.
            let native = restore_occt_brep_payload(document, geometry_id, scene);
            if !native.is_empty() {
                occt_solids_cache.insert(geometry_id,native);
            } else {
                let source_brep = match &geometry.data {
                    GeometryData::BRep(brep) | GeometryData::Hybrid { brep, .. } => brep,
                    _ => unreachable!(),
                };
                let result = cad_ir::topology::BRepParameterFrames::from_document(document,geometry_id)
                    .and_then(|frames| kernel_neutral_brep::recover_brep_with_frames(
                        source_brep,&frames,kernel_neutral_brep::RecoveryOptions::default()));
                match result {
                    Ok(recovered) => {
                        if !recovered.solids.is_empty(){
                            occt_solids_cache.insert(geometry_id,recovered.solids);
                        }
                        recovered_shells = recovered.shells;
                        recovered_face_ids = recovered.face_ids;
                        recovered_edge_ids = recovered.edge_ids;
                        recovered_vertex_ids = recovered.vertex_ids;
                        scene.diagnostics.extend(recovered.diagnostics.into_iter().map(|message| {
                            format!("Geometry {:?} B-Rep recovery: {}",geometry_id,message)
                        }));
                    }
                    Err(reason) => scene.diagnostics.push(format!(
                        "Geometry {:?}: complete kernel-neutral B-Rep recovery rejected; original representation retained: {}",geometry_id,reason)),
                }
            }
        }
    } else if kind == ExactGeometryKind::Parametric && matches!(&payload_state, Ok(None)) {
        ensure_parametric_geometry_restored(document,geometry_id,occt_solids_cache,occt_restore_attempted,scene);
    } else {
        ensure_occt_brep_restored(document,geometry_id,occt_solids_cache,occt_restore_attempted,scene);
    }
    scene.exact_geometries.push(ConsumedExactGeometry {
        identity,
        geometry_id,
        viewport_model_index: None,
        viewport_uses_occt_face_ids: false,
        viewport_uses_source_mesh: false,
        kind,
        world_transform: *world_transform,
        unit_scale_to_mm: document.units.convert_length(1.0, UnitSystem::Millimeter),
        topology,
        hybrid_mapping,
        // Shared local-space solids are attached once after traversal.
        occt_solids: Vec::new(),
        occt_shells: recovered_shells,
        occt_face_ids: recovered_face_ids,
        occt_edge_ids: recovered_edge_ids,
        occt_vertex_ids: recovered_vertex_ids,
    });
    Some(scene.exact_geometries.len() - 1)
}

fn has_occt_brep_attribute(document: &Document, geometry_id: GeometryId) -> bool {
    document.native_attributes.iter()
        .filter(|set| set.owner == AttributeOwner::Geometry(geometry_id))
        .filter(|set| set.namespace == "occt.brep")
        .flat_map(|set| set.attributes.iter())
        .any(|attribute| attribute.name == "brep_bin")
}

/// A geometry must have exactly one non-empty byte payload. Ambiguous or
/// malformed attributes are rejected rather than silently selecting one.
fn occt_brep_payload(
    document: &Document,
    geometry_id: GeometryId,
) -> Result<Option<&[u8]>, &'static str> {
    let mut attributes = document.native_attributes.iter()
        .filter(|set| set.owner == AttributeOwner::Geometry(geometry_id))
        .filter(|set| set.namespace == "occt.brep")
        .flat_map(|set| set.attributes.iter())
        .filter(|attribute| attribute.name == "brep_bin");

    let Some(attribute) = attributes.next() else {
        return Ok(None);
    };
    if attributes.next().is_some() {
        return Err("multiple brep_bin attributes target the same geometry");
    }

    match &attribute.value {
        NativeValue::Bytes(bytes) if !bytes.is_empty() => Ok(Some(bytes.as_slice())),
        NativeValue::Bytes(_) => Err("the B-Rep byte payload is empty"),
        _ => Err("the brep_bin attribute is not a byte array"),
    }
}

/// Restore an importer-provided OCCT B-Rep payload at the consumer boundary.
/// The byte payload is opaque to cad-IR; only this single consumer interprets it.
fn restore_occt_brep_payload(
    document: &Document,
    geometry_id: GeometryId,
    scene: &mut ConsumedScene,
) -> Vec<Solid> {
    let payload = match occt_brep_payload(document, geometry_id) {
        Ok(Some(payload)) => payload,
        Ok(None) => return Vec::new(),
        Err(reason) => {
            scene.diagnostics.push(format!(
                "Geometry {:?} OCCT B-Rep payload rejected: {}.",
                geometry_id, reason
            ));
            return Vec::new();
        }
    };

    match Solid::read_brep(&mut Cursor::new(payload)) {
        Ok(solids) if !solids.is_empty() && solids.iter().all(Solid::is_valid) => solids,
        Ok(solids) => {
            scene.diagnostics.push(format!(
                "Geometry {:?} has an OCCT B-Rep payload but restoration returned {} empty/invalid solid(s); exact OCCT geometry was not attached.",
                geometry_id, solids.len()
            ));
            Vec::new()
        }
        Err(error) => {
            scene.diagnostics.push(format!(
                "Geometry {:?} OCCT B-Rep payload could not be restored: {:?}",
                geometry_id, error
            ));
            Vec::new()
        }
    }
}


/// Restore each retained OCCT B-Rep at most once per GeometryId during a
/// document-consumption pass. Instances share this local-space definition;
/// their placement transforms remain separate on ConsumedExactGeometry.
fn ensure_occt_brep_restored(
    document: &Document,
    geometry_id: GeometryId,
    cache: &mut HashMap<GeometryId, Vec<Solid>>,
    attempted: &mut HashSet<GeometryId>,
    scene: &mut ConsumedScene,
) {
    if !attempted.insert(geometry_id) {
        return;
    }
    let solids = restore_occt_brep_payload(document, geometry_id, scene);
    if !solids.is_empty() {
        cache.insert(geometry_id, solids);
    }
}

/// Reconstruct the supported kernel-neutral primitive subset into local-space
/// OCCT solids. Unsupported parameter families are retained in IR and diagnosed;
/// they are never approximated with a different primitive.
fn ensure_parametric_geometry_restored(
    document: &Document,
    geometry_id: GeometryId,
    cache: &mut HashMap<GeometryId, Vec<Solid>>,
    attempted: &mut HashSet<GeometryId>,
    scene: &mut ConsumedScene,
) {
    if !attempted.insert(geometry_id) {
        return;
    }
    let Some(geometry) = document.geometries.get(&geometry_id) else {
        return;
    };
    let GeometryData::Parametric(parametric) = &geometry.data else {
        return;
    };
    match reconstruct_parametric_solids(parametric) {
        Ok(solids) if !solids.is_empty() && solids.iter().all(Solid::is_valid) => {
            cache.insert(geometry_id, solids);
        }
        Ok(solids) => scene.diagnostics.push(format!(
            "Geometry {:?} parametric reconstruction returned {} empty/invalid OCCT solid(s).",
            geometry_id, solids.len()
        )),
        Err(reason) => scene.diagnostics.push(format!(
            "Geometry {:?} parametric definition retained in IR but not reconstructed by OCCT consumer: {}.",
            geometry_id, reason
        )),
    }
}

/// The cadrum constructors create local primitives; the IR's origin/axis and
/// local affine transform are applied before the occurrence placement.
/// Public so diagnostic examples can exercise this path per geometry.
pub fn reconstruct_parametric_solids(
    parametric: &cad_ir::ParametricGeometry,
) -> Result<Vec<Solid>, String> {
    use cad_ir::{ParametricBooleanOperation as BooleanOp, ParametricGeometryKind as Kind};

    let origin = DVec3::from_array(parametric.origin);
    if !origin.is_finite() {
        return Err("origin is non-finite".into());
    }

    let mut solids = match parametric.kind {
        Kind::Compound => {
            let mut solids = Vec::new();
            for operand in &parametric.operands {
                solids.extend(reconstruct_parametric_solids(operand)?);
            }
            if solids.is_empty() {
                return Err("Compound has no reconstructable operands".into());
            }
            solids.into_iter().map(|solid| solid.translate(origin)).collect()
        }
        Kind::Boolean => {
            if parametric.operands.len() != 2 {
                return Err("Boolean requires exactly two operands".into());
            }
            let left = reconstruct_parametric_solids(&parametric.operands[0])?;
            let right = reconstruct_parametric_solids(&parametric.operands[1])?;
            if left.is_empty() || right.is_empty() {
                return Err("Boolean operands must each produce at least one solid".into());
            }
            // Boolean operands may themselves be Compound/multi-solid results.
            // Build the DNF over all source solids without first fusing away
            // operand identity or topology history.
            let left_count = left.len();
            let right_count = right.len();
            let operands: Vec<Solid> = left.iter().chain(right.iter())
                .map(Solid::shallow).collect();
            let mut clauses = Vec::new();
            match parametric.boolean_operation {
                Some(BooleanOp::Union) => {
                    for index in 1..=left_count + right_count {
                        clauses.extend([index as i64, 0]);
                    }
                }
                Some(BooleanOp::Difference) => {
                    for left_index in 1..=left_count {
                        clauses.push(left_index as i64);
                        for right_index in 1..=right_count {
                            clauses.push(-((left_count + right_index) as i64));
                        }
                        clauses.push(0);
                    }
                }
                Some(BooleanOp::Intersection) => {
                    for left_index in 1..=left_count {
                        for right_index in 1..=right_count {
                            clauses.extend([left_index as i64, (left_count + right_index) as i64, 0]);
                        }
                    }
                }
                None => return Err("Boolean operation is missing".into()),
            }
            let result = Solid::boolean_build(&operands, &clauses)
                .map_err(|error| format!("OCCT boolean operation failed: {error}"))?;
            if result.is_empty() {
                return Err("OCCT boolean operation returned no solids".into());
            }
            result.into_iter().map(|solid| solid.translate(origin)).collect()
        }
        Kind::Box | Kind::Cylinder | Kind::Sphere | Kind::Torus | Kind::Snout
        | Kind::RectangularTorus | Kind::Pyramid | Kind::Dish
        | Kind::Extrusion | Kind::Revolution | Kind::Sweep => {
            let axis = if parametric.kind == Kind::Sphere {
                DVec3::Z
            } else {
                DVec3::from_array(parametric.axis)
                    .try_normalize()
                    .ok_or_else(|| "axis is zero or non-finite".to_string())?
            };
            let reference = if parametric.kind == Kind::Box {
                let reference = DVec3::from_array(parametric.reference_direction)
                    .try_normalize()
                    .ok_or_else(|| "reference direction is zero or non-finite".to_string())?;
                if axis.cross(reference).length_squared() <= 1.0e-16 {
                    return Err("axis and reference direction are parallel".into());
                }
                reference
            } else {
                DVec3::X
            };

            let solid = match parametric.kind {
                Kind::Box => {
                    let x = required_positive(parametric, "length_x")?;
                    let y = required_positive(parametric, "length_y")?;
                    let z = required_positive(parametric, "length_z")?;
                    Solid::cube(DVec3::ZERO, DVec3::new(x, y, z))
                        .align_z(axis, reference)
                }
                Kind::Cylinder => {
                    let radius = required_positive(parametric, "radius")?;
                    let depth = required_positive_depth(parametric)?;
                    Solid::cylinder(radius, axis * depth)
                }
                Kind::Sphere => {
                    let radius = required_positive(parametric, "radius")?;
                    Solid::sphere(radius)
                }
                Kind::Torus => {
                    let major = required_positive(parametric, "major_radius")?;
                    let minor = required_positive(parametric, "minor_radius")?;
                    let angle = parametric.parameters.get("angle").copied()
                        .or(parametric.angle_radians).unwrap_or(std::f64::consts::TAU);
                    if major <= minor {
                        return Err("Torus requires major_radius > minor_radius".into());
                    }
                    if !angle.is_finite() || (angle - std::f64::consts::TAU).abs() > 1.0e-6 {
                        return Err("partial Torus is not supported by cadrum's exact torus primitive".into());
                    }
                    Solid::torus(major, minor, axis)
                }
                Kind::Snout => {
                    let bottom = required_nonnegative(parametric, "bottom_radius")?;
                    let top = required_nonnegative(parametric, "top_radius")?;
                    let depth = required_positive_depth(parametric)?;
                    let offsets = ["offset_x", "offset_y", "bottom_shear_x", "bottom_shear_y", "top_shear_x", "top_shear_y"];
                    if offsets.iter().any(|name| parametric.parameters.get(*name).is_some_and(|value| value.abs() > 1.0e-10)) {
                        return Err("offset/sheared Snout requires loft reconstruction and is not approximated as a cone".into());
                    }
                    if bottom.max(top) <= 0.0 {
                        return Err("Snout radii are both zero".into());
                    }
                    Solid::cone(bottom, top, axis * depth)
                }
                Kind::RectangularTorus => {
                    let inner = required_positive(parametric, "inner_radius")?;
                    let outer = required_positive(parametric, "outer_radius")?;
                    let depth = required_positive_depth(parametric)?;
                    if outer <= inner {
                        return Err("RectangularTorus requires outer_radius > inner_radius".into());
                    }
                    // Exact rectangular radial section revolved around the axis.
                    let radial = perpendicular_reference(axis, DVec3::X)?;
                    let z = depth * 0.5;
                    let points = [
                        radial * inner - axis * z, radial * outer - axis * z,
                        radial * outer + axis * z, radial * inner + axis * z,
                    ];
                    let angle = parametric.angle_radians
                        .or_else(|| parametric.parameters.get("angle").copied())
                        .unwrap_or(std::f64::consts::TAU);
                    if !angle.is_finite() || angle <= 0.0 || angle > std::f64::consts::TAU + 1.0e-8 {
                        return Err("RectangularTorus angle must be in (0, 2π]".into());
                    }
                    let edges = Edge::polygon(&points).map_err(|e| format!("RectangularTorus profile: {e}"))?;
                    Solid::revolve(&edges, DVec3::ZERO, axis, angle)
                        .map_err(|e| format!("RectangularTorus revolve: {e}"))?
                }
                Kind::Pyramid => {
                    let bottom_x = required_positive(parametric, "bottom_x")?;
                    let bottom_y = required_positive(parametric, "bottom_y")?;
                    let top_x = required_nonnegative(parametric, "top_x")?;
                    let top_y = required_nonnegative(parametric, "top_y")?;
                    let height = required_positive(parametric, "height")?;
                    let radial = perpendicular_reference(axis, DVec3::X)?;
                    let side = axis.cross(radial).normalize();
                    if top_x <= 1.0e-12 && top_y <= 1.0e-12 {
                        pyramid_apex_solid(bottom_x, bottom_y, height, axis, radial, side)?
                    } else if top_x > 1.0e-12 && top_y > 1.0e-12 {
                        let bottom = rectangle_profile(bottom_x, bottom_y, DVec3::ZERO, radial, side)?;
                        let top = rectangle_profile(top_x, top_y, axis * height, radial, side)?;
                        Solid::loft([bottom.as_slice(), top.as_slice()], true)
                            .map_err(|e| format!("Pyramid frustum loft: {e}"))?
                    } else {
                        pyramid_ridge_solid(
                            bottom_x, bottom_y, top_x, top_y, height, axis, radial, side,
                        )?
                    }
                }
                Kind::Dish => {
                    let radius = required_positive(parametric, "base_radius")?;
                    let depth = required_positive_depth(parametric)?;
                    // Circular-arc meridian of a spherical cap, closed by its base.
                    let sphere_radius = (radius * radius + depth * depth) / (2.0 * depth);
                    let center_z = depth - sphere_radius;
                    let start_angle = (-center_z).atan2(radius);
                    let mid_angle = (start_angle + std::f64::consts::FRAC_PI_2) * 0.5;
                    let radial = perpendicular_reference(axis, DVec3::X)?;
                    let base = radial * radius;
                    let apex = axis * depth;
                    let mid = radial * (sphere_radius * mid_angle.cos())
                        + axis * (center_z + sphere_radius * mid_angle.sin());
                    let arc = Edge::arc_3pts(base, mid, apex)
                        .map_err(|e| format!("Dish spherical profile arc: {e}"))?;
                    let closing = Edge::line(apex, base)
                        .map_err(|e| format!("Dish profile closure: {e}"))?;
                    Solid::revolve([&arc, &closing], DVec3::ZERO, axis, std::f64::consts::TAU)
                        .map_err(|e| format!("Dish revolve: {e}"))?
                }
                Kind::Extrusion => {
                    let depth = required_positive_depth(parametric)?;
                    let profile = parametric.profile.as_ref()
                        .ok_or_else(|| "Extrusion profile is missing".to_string())?;
                    let x_axis = perpendicular_reference(axis, DVec3::X)?;
                    let y_axis = axis.cross(x_axis).normalize();
                    let edges = profile_edges(profile, DVec3::ZERO, x_axis, y_axis)?;
                    Solid::extrude(&edges, axis * depth)
                        .map_err(|e| format!("Extrusion: {e}"))?
                }
                Kind::Revolution => {
                    let angle = parametric.angle_radians
                        .ok_or_else(|| "Revolution angle is missing".to_string())?;
                    if !angle.is_finite() || angle <= 0.0 || angle > std::f64::consts::TAU + 1.0e-8 {
                        return Err("Revolution angle must be in (0, 2π]".into());
                    }
                    let profile = parametric.profile.as_ref()
                        .ok_or_else(|| "Revolution profile is missing".to_string())?;
                    let radial = perpendicular_reference(axis, DVec3::X)?;
                    let edges = profile_edges(profile, DVec3::ZERO, radial, axis)?;
                    Solid::revolve(&edges, DVec3::ZERO, axis, angle)
                        .map_err(|e| format!("Revolution: {e}"))?
                }
                Kind::Sweep => {
                    let profile = parametric.profile.as_ref()
                        .ok_or_else(|| "Sweep profile is missing".to_string())?;
                    let path: Vec<DVec3> = parametric.path.iter()
                        .map(|point| DVec3::from_array(*point))
                        .collect();
                    if path.len() < 2 || path.iter().any(|point| !point.is_finite()) {
                        return Err("Sweep path must contain at least two finite points".into());
                    }
                    let tangent = (path[1] - path[0]).try_normalize()
                        .ok_or_else(|| "Sweep path has a zero-length first segment".to_string())?;
                    let up = DVec3::from_array(parametric.reference_direction)
                        .try_normalize()
                        .ok_or_else(|| "Sweep reference direction is zero".to_string())?;
                    let y_axis = (up - tangent * up.dot(tangent)).try_normalize()
                        .ok_or_else(|| "Sweep reference direction is parallel to the initial path tangent".to_string())?;
                    // Frame::Up keeps the supplied direction as the profile's
                    // binormal/up axis; the profile X axis is therefore up × tangent.
                    let x_axis = y_axis.cross(tangent).try_normalize()
                        .ok_or_else(|| "Sweep profile frame is degenerate".to_string())?;
                    let profile_origin = path[0];
                    let outer_edges = profile_loop_edges(
                        &profile.outer, &profile.outer_segments,
                        profile_origin, x_axis, y_axis, "outer",
                    )?;
                    let spine: Vec<Edge> = path.windows(2).map(|segment|
                        Edge::line(segment[0], segment[1]).map_err(|e| format!("Sweep spine edge: {e}"))
                    ).collect::<Result<_, _>>()?;
                    let outer = Solid::sweep(&outer_edges, &spine, Frame::Up(up))
                        .map_err(|e| format!("Sweep outer profile: {e}"))?;
                    if profile.voids.is_empty() {
                        outer
                    } else {
                        let mut operands = vec![outer];
                        for (index, points) in profile.voids.iter().enumerate() {
                            let segments = profile.void_segments.get(index)
                                .ok_or_else(|| format!("Sweep void {index} has no segment list"))?;
                            let void_edges = profile_loop_edges(
                                points, segments, profile_origin, x_axis, y_axis,
                                &format!("void {index}"),
                            )?;
                            operands.push(Solid::sweep(&void_edges, &spine, Frame::Up(up))
                                .map_err(|e| format!("Sweep void {index}: {e}"))?);
                        }
                        let mut clauses = vec![1];
                        clauses.extend((2..=operands.len()).map(|index| -(index as i64)));
                        clauses.push(0);
                        let cut = Solid::boolean_build(&operands, &clauses)
                            .map_err(|e| format!("Sweep profile void subtraction: {e}"))?;
                        if cut.is_empty() {
                            return Err("Sweep profile void subtraction returned no solids".into());
                        }
                        if cut.len() == 1 {
                            cut.into_iter().next().expect("length checked")
                        } else {
                            return Err(format!("Sweep profile void subtraction produced {} separate solids", cut.len()));
                        }
                    }
                }
                _ => unreachable!("parametric kind handled above"),
            };
            vec![solid.translate(origin)]
        }
    };

    for solid in &mut solids {
        let transformed = apply_parametric_transform(solid.shallow(), &parametric.transform)?;
        *solid = transformed;
    }
    Ok(solids)
}

fn required_positive(
    parametric: &cad_ir::ParametricGeometry,
    name: &str,
) -> Result<f64, String> {
    let value = *parametric.parameters.get(name)
        .ok_or_else(|| format!("{:?} is missing {name}", parametric.kind))?;
    if !value.is_finite() || value <= 0.0 {
        return Err(format!("{:?} parameter {name} must be finite and positive", parametric.kind));
    }
    Ok(value)
}

fn required_nonnegative(
    parametric: &cad_ir::ParametricGeometry,
    name: &str,
) -> Result<f64, String> {
    let value = *parametric.parameters.get(name)
        .ok_or_else(|| format!("{:?} is missing {name}", parametric.kind))?;
    if !value.is_finite() || value < 0.0 {
        return Err(format!("{:?} parameter {name} must be finite and nonnegative", parametric.kind));
    }
    Ok(value)
}

fn required_positive_depth(
    parametric: &cad_ir::ParametricGeometry,
) -> Result<f64, String> {
    let depth = parametric.depth
        .ok_or_else(|| format!("{:?} depth is missing", parametric.kind))?;
    if !depth.is_finite() || depth <= 0.0 {
        return Err(format!("{:?} depth must be finite and positive", parametric.kind));
    }
    Ok(depth)
}

fn planar_polygon_face(points: &[DVec3], label: &str) -> Result<Face, String> {
    if points.len() < 3 {
        return Err(format!("{label} needs at least three vertices"));
    }
    let edges = Edge::polygon(points.iter())
        .map_err(|e| format!("{label} edges: {e}"))?;
    let normal = (points[1] - points[0]).cross(points[2] - points[0])
        .try_normalize().ok_or_else(|| format!("{label} is degenerate"))?;
    let x_axis = (points[1] - points[0]).try_normalize()
        .ok_or_else(|| format!("{label} has a zero-length first edge"))?;
    Face::face(
        &Surface { origin: points[0], axis_z: normal, axis_x: x_axis, kind: SurfaceKind::Plane },
        &edges,
    ).map_err(|e| format!("{label}: {e}"))
}

fn pyramid_ridge_solid(
    bottom_x: f64,
    bottom_y: f64,
    top_x: f64,
    top_y: f64,
    height: f64,
    axis: DVec3,
    x_axis: DVec3,
    y_axis: DVec3,
) -> Result<Solid, String> {
    let bottom = [
        -x_axis * (bottom_x * 0.5) - y_axis * (bottom_y * 0.5),
        x_axis * (bottom_x * 0.5) - y_axis * (bottom_y * 0.5),
        x_axis * (bottom_x * 0.5) + y_axis * (bottom_y * 0.5),
        -x_axis * (bottom_x * 0.5) + y_axis * (bottom_y * 0.5),
    ];
    let top_center = axis * height;
    let top = if top_x <= 1.0e-12 {
        [top_center - y_axis * (top_y * 0.5), top_center + y_axis * (top_y * 0.5)]
    } else {
        [top_center - x_axis * (top_x * 0.5), top_center + x_axis * (top_x * 0.5)]
    };
    let polygons: Vec<Vec<DVec3>> = if top_x <= 1.0e-12 {
        vec![
            vec![bottom[0], bottom[3], bottom[2], bottom[1]],
            vec![bottom[0], bottom[1], top[1]],
            vec![bottom[2], bottom[3], top[0]],
            vec![bottom[3], bottom[0], top[0], top[1]],
            vec![bottom[1], bottom[2], top[1], top[0]],
        ]
    } else {
        vec![
            vec![bottom[0], bottom[3], bottom[2], bottom[1]],
            vec![bottom[0], bottom[1], top[1], top[0]],
            vec![bottom[2], bottom[3], top[0], top[1]],
            vec![bottom[3], bottom[0], top[0]],
            vec![bottom[1], bottom[2], top[1]],
        ]
    };
    let faces: Vec<Face> = polygons.iter().enumerate()
        .map(|(index, polygon)| planar_polygon_face(polygon, &format!("Pyramid ridge face {index}")))
        .collect::<Result<_, _>>()?;
    Solid::sew(&faces, Edge::precision_distance() * 10.0)
        .map_err(|e| format!("Pyramid ridge sewing: {e}"))
}

fn pyramid_apex_solid(
    width: f64,
    depth: f64,
    height: f64,
    axis: DVec3,
    x_axis: DVec3,
    y_axis: DVec3,
) -> Result<Solid, String> {
    let base = [
        -x_axis * (width * 0.5) - y_axis * (depth * 0.5),
        x_axis * (width * 0.5) - y_axis * (depth * 0.5),
        x_axis * (width * 0.5) + y_axis * (depth * 0.5),
        -x_axis * (width * 0.5) + y_axis * (depth * 0.5),
    ];
    let apex = axis * height;
    let base_edges = Edge::polygon([base[0], base[3], base[2], base[1]].iter())
        .map_err(|e| format!("Pyramid base edges: {e}"))?;
    let base_face = Face::face(
        &Surface { origin: DVec3::ZERO, axis_z: -axis, axis_x: x_axis, kind: SurfaceKind::Plane },
        &base_edges,
    ).map_err(|e| format!("Pyramid base face: {e}"))?;
    let mut faces = vec![base_face];
    for index in 0..4 {
        let a = base[index];
        let b = base[(index + 1) % 4];
        let edges = Edge::polygon([a, b, apex].iter())
            .map_err(|e| format!("Pyramid side {index} edges: {e}"))?;
        let normal = (b - a).cross(apex - a).try_normalize()
            .ok_or_else(|| format!("Pyramid side {index} is degenerate"))?;
        let face = Face::face(
            &Surface { origin: a, axis_z: normal, axis_x: (b - a).normalize(), kind: SurfaceKind::Plane },
            &edges,
        ).map_err(|e| format!("Pyramid side {index} face: {e}"))?;
        faces.push(face);
    }
    Solid::sew(&faces, Edge::precision_distance() * 10.0)
        .map_err(|e| format!("Pyramid apex sewing: {e}"))
}

fn perpendicular_reference(axis: DVec3, hint: DVec3) -> Result<DVec3, String> {
    let axis = axis.try_normalize().ok_or_else(|| "axis is zero".to_string())?;
    let projected = hint - axis * hint.dot(axis);
    if let Some(reference) = projected.try_normalize() { return Ok(reference); }
    let fallback = if axis.dot(DVec3::Y).abs() < 0.9 { DVec3::Y } else { DVec3::Z };
    (fallback - axis * fallback.dot(axis)).try_normalize()
        .ok_or_else(|| "cannot construct a stable perpendicular reference direction".to_string())
}

fn rectangle_profile(
    width: f64, height: f64, center: DVec3, x_axis: DVec3, y_axis: DVec3,
) -> Result<Vec<Edge>, String> {
    if !width.is_finite() || !height.is_finite() || width <= 0.0 || height <= 0.0
        || !center.is_finite() || !x_axis.is_finite() || !y_axis.is_finite()
        || x_axis.cross(y_axis).length_squared() <= 1.0e-16
    { return Err("rectangle profile dimensions or frame are invalid".into()); }
    let points = [
        center - x_axis * (width * 0.5) - y_axis * (height * 0.5),
        center + x_axis * (width * 0.5) - y_axis * (height * 0.5),
        center + x_axis * (width * 0.5) + y_axis * (height * 0.5),
        center - x_axis * (width * 0.5) + y_axis * (height * 0.5),
    ];
    Edge::polygon(&points).map_err(|e| format!("rectangle profile: {e}"))
}

/// Build one or more closed profile loops. Segment Arc indices mean
/// [start, through-point, end], matching cad-IR's three-point arc contract.
fn profile_edges(
    profile: &cad_ir::ParametricProfile,
    origin: DVec3,
    x_axis: DVec3,
    y_axis: DVec3,
) -> Result<Vec<Edge>, String> {
    let mut result = profile_loop_edges(
        &profile.outer, &profile.outer_segments, origin, x_axis, y_axis, "outer",
    )?;
    for (index, points) in profile.voids.iter().enumerate() {
        let segments = profile.void_segments.get(index)
            .ok_or_else(|| format!("profile void {index} has no segment list"))?;
        result.extend(profile_loop_edges(
            points, segments, origin, x_axis, y_axis, &format!("void {index}"),
        )?);
    }
    Ok(result)
}

fn profile_loop_edges(
    points: &[[f64; 2]],
    segments: &[cad_ir::ParametricCurveSegment],
    origin: DVec3,
    x_axis: DVec3,
    y_axis: DVec3,
    label: &str,
) -> Result<Vec<Edge>, String> {
    let to_world = |index: usize| -> Result<DVec3, String> {
        let point = points.get(index)
            .ok_or_else(|| format!("{label} profile segment index {index} is out of range"))?;
        if !point.iter().all(|value| value.is_finite()) {
            return Err(format!("{label} profile contains a non-finite point"));
        }
        Ok(origin + x_axis * point[0] + y_axis * point[1])
    };
    if segments.is_empty() {
        let mapped: Vec<DVec3> = (0..points.len())
            .map(to_world).collect::<Result<_, _>>()?;
        if mapped.len() < 3 {
            return Err(format!("{label} polygon profile needs at least three points"));
        }
        return Edge::polygon(&mapped).map_err(|e| format!("{label} profile polygon: {e}"));
    }
    let mut edges = Vec::with_capacity(segments.len());
    for segment in segments {
        let edge = match segment {
            cad_ir::ParametricCurveSegment::Line(indices) => {
                Edge::line(to_world(indices[0])?, to_world(indices[1])?)
                    .map_err(|e| format!("{label} profile line: {e}"))?
            }
            cad_ir::ParametricCurveSegment::Arc(indices) => {
                Edge::arc_3pts(to_world(indices[0])?, to_world(indices[1])?, to_world(indices[2])?)
                    .map_err(|e| format!("{label} profile arc: {e}"))?
            }
        };
        edges.push(edge);
    }
    Ok(edges)
}

/// cadrum exposes rigid transforms and uniform scaling, not arbitrary affine
/// deformation. Reject shear, non-uniform scale, and reflection instead of
/// silently changing the parametric shape.
fn apply_parametric_transform(
    solid: Solid,
    transform: &Transform,
) -> Result<Solid, String> {
    if !transform.is_affine() {
        return Err("local transform is not a finite affine matrix".into());
    }
    let matrix = transform.matrix;
    let columns = [
        DVec3::new(matrix[0], matrix[1], matrix[2]),
        DVec3::new(matrix[4], matrix[5], matrix[6]),
        DVec3::new(matrix[8], matrix[9], matrix[10]),
    ];
    let scales = columns.map(DVec3::length);
    if scales.iter().any(|scale| !scale.is_finite() || *scale <= 1.0e-12) {
        return Err("local transform has a singular linear component".into());
    }
    let scale = (scales[0] + scales[1] + scales[2]) / 3.0;
    if scales.iter().any(|value| (*value - scale).abs() > scale * 1.0e-8) {
        return Err("non-uniform local scale is not supported by cadrum Solid transforms".into());
    }
    let basis = [columns[0] / scale, columns[1] / scale, columns[2] / scale];
    if basis[0].dot(basis[1]).abs() > 1.0e-8
        || basis[0].dot(basis[2]).abs() > 1.0e-8
        || basis[1].dot(basis[2]).abs() > 1.0e-8
    {
        return Err("local transform contains shear".into());
    }
    let rotation_matrix = cadrum::DMat3::from_cols(basis[0], basis[1], basis[2]);
    if rotation_matrix.determinant() <= 0.0 {
        return Err("reflected local transforms are not supported for parametric reconstruction".into());
    }
    let mut result = if (scale - 1.0).abs() > 1.0e-10 {
        solid.scale(DVec3::ZERO, scale)
    } else {
        solid
    };
    let (rotation_axis, rotation_angle) = cadrum::DQuat::from_mat3(&rotation_matrix).to_axis_angle();
    if rotation_angle.abs() > 1.0e-10 {
        result = result.rotate(DVec3::ZERO, rotation_axis, rotation_angle);
    }
    result = result.translate(DVec3::new(matrix[12], matrix[13], matrix[14]));
    Ok(result)
}

fn linear_to_srgb(value: f32) -> f32 {
    let value = value.clamp(0.0, 1.0);
    if value <= 0.003_130_8 {
        value * 12.92
    } else {
        1.055 * value.powf(1.0 / 2.4) - 0.055
    }
}

/// PDMS RVM exports frequently have no COLR table at all. In that case the
/// material code resolves through the standard PDMS palette, where code 1 is
/// "Black" (0x000000). BBH(2).rvm, for example, assigns material 1 to every
/// one of its 12k+ groups. Keeping that literal value in the viewport renders
/// the whole plant as an unreadable silhouette. The IR material stays faithful
/// to the source; only the viewport color is lifted to an engineering grey.
///
/// The lift must be applied in the shader's linear input space, and the
/// viewport framebuffer is plain Unorm (egui-wgpu uses Rgba8Unorm, not sRGB),
/// so the WGSL `fs_main` writes the lit linear value straight to the screen
/// with no gamma encoding. With ambient ~0.58 and the 0.08/0.92 mix floor,
/// a lift of 0.115 ends up near 0.11 on screen (~28/255) and still reads black.
/// ~0.55 lands around 100-140/255 depending on face orientation: a visible
/// neutral grey that keeps shape shading, matching how bright RVM materials
/// already display.
fn viewport_color(document: &Document, linear: [f32; 3]) -> [f32; 3] {
    if document.source.format == SourceFormat::Rvm
        && linear.iter().all(|channel| *channel <= 0.015)
    {
        return [0.52, 0.55, 0.60];
    }
    linear
}

/// Relationship lookups used by the viewport consumer.
///
/// RVM emits one `GeometryRepresentation` and often one `MaterialAssociation`
/// per primitive. Scanning `document.relationships` once per geometry (or once
/// per triangle) turned bbh(2).rvm's 55k geometries / ~110k relationships into
/// billions of comparisons and kept the loader busy for many minutes. Build
/// those lookups once per consume() instead.
struct ConsumerIndexes {
    /// Native/parametric geometry IDs with a real display mesh partner.
    display_tessellation_partners: HashSet<GeometryId>,
    material_by_node: HashMap<NodeId, MaterialId>,
    material_by_geometry: HashMap<GeometryId, MaterialId>,
    material_by_source: HashMap<String, MaterialId>,
    /// glTF linear vertex-color arrays keyed by geometry, built once in `build`.
    /// Scanning all 83k native attribute sets per materialized mesh is O(n^2).
    vertex_color_by_geometry: HashMap<GeometryId, Vec<f64>>,
    occurrence_positions: HashMap<OccurrenceId, usize>,
    definition_positions: HashMap<ProductDefinitionId, usize>,
    children_by_occurrence: HashMap<OccurrenceId, Vec<OccurrenceId>>,
}

fn source_key(source: &SourceId) -> String {
    format!("{}\u{0}{}", source.namespace, source.value)
}

impl ConsumerIndexes {
    fn build(document: &Document) -> Self {
        let mut indexes = Self {
            display_tessellation_partners: HashSet::new(),
            material_by_node: HashMap::new(),
            material_by_geometry: HashMap::new(),
            material_by_source: HashMap::new(),
            vertex_color_by_geometry: HashMap::new(),
            occurrence_positions: HashMap::new(),
            definition_positions: HashMap::new(),
            children_by_occurrence: HashMap::new(),
        };
        for (position, occurrence) in document.occurrences.iter().enumerate() {
            indexes.occurrence_positions.insert(occurrence.id, position);
            if let Some(parent) = occurrence.parent {
                indexes.children_by_occurrence.entry(parent)
                    .or_default()
                    .push(occurrence.id);
            }
        }
        for (position, definition) in document.product_definitions.iter().enumerate() {
            indexes.definition_positions.insert(definition.id, position);
        }
        for relationship in &document.relationships {
            match relationship.kind {
                RelationshipKind::GeometryRepresentation => {
                    let native = relationship.endpoints.iter().find_map(|endpoint| {
                        if endpoint.role == "native_definition" {
                            match endpoint.target {
                                RelationshipTarget::Geometry(id) => Some(id),
                                _ => None,
                            }
                        } else {
                            None
                        }
                    });
                    let has_display_mesh = relationship.endpoints.iter().any(|endpoint| {
                        endpoint.role == "display_tessellation"
                            && match endpoint.target {
                                RelationshipTarget::Geometry(id) => document.geometries.get(&id)
                                    .is_some_and(|geometry| geometry.data.mesh().is_some()),
                                _ => false,
                            }
                    });
                    if let Some(native) = native {
                        if has_display_mesh {
                            indexes.display_tessellation_partners.insert(native);
                        }
                    }
                }
                RelationshipKind::MaterialAssociation => {
                    let material = relationship.endpoints.iter().find_map(|endpoint| {
                        match endpoint.target {
                            RelationshipTarget::Material(id) => Some(id),
                            _ => None,
                        }
                    });
                    if let Some(material) = material {
                        for endpoint in &relationship.endpoints {
                            match endpoint.target {
                                RelationshipTarget::Node(id) => {
                                    indexes.material_by_node.insert(id, material);
                                }
                                RelationshipTarget::Geometry(id) => {
                                    indexes.material_by_geometry.insert(id, material);
                                }
                                RelationshipTarget::Source(ref source) => {
                                    indexes.material_by_source.insert(source_key(source), material);
                                }
                                _ => {}
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        // Build the glTF vertex-color lookup once. The former per-mesh scan over
        // all native attribute sets turned bbh(2).nwc's 83k attributes x 59k
        // meshes into billions of comparisons.
        for set in &document.native_attributes {
            if set.namespace != "gltf.geometry.vertex_attributes" {
                continue;
            }
            let AttributeOwner::Geometry(geometry_id) = set.owner else {
                continue;
            };
            if let Some(attribute) = set.attributes.iter()
                .find(|attribute| attribute.name == "color[0].rgba")
            {
                if let NativeValue::FloatArray(values) = &attribute.value {
                    indexes.vertex_color_by_geometry.insert(geometry_id, values.clone());
                }
            }
        }
        indexes
    }
}

/// True when a Parametric geometry is only the exact/native representation of
/// another geometry that already carries a display tessellation. Rendering both
/// would draw every primitive twice; the tessellation stays authoritative for
/// the viewport while the parametric copy remains available for exact export.
fn has_display_tessellation_partner(indexes: &ConsumerIndexes, geometry_id: GeometryId) -> bool {
    indexes.display_tessellation_partners.contains(&geometry_id)
}

fn materialize_mesh(
    document: &Document,
    indexes: &ConsumerIndexes,
    geometry_id: GeometryId,
    world_transform: &Transform,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
    material_for_triangle: impl Fn(usize) -> Option<MaterialId>,
) -> Option<(Mesh, [DVec3; 2])> {
    let Some(geometry) = document.geometries.get(&geometry_id) else {
        return None;
    };
    let Some(source_mesh) = geometry.data.mesh().filter(|mesh|
        !mesh.positions.is_empty() && (!mesh.indices.is_empty() || !mesh.edges.is_empty()))
    else {
        // A parametric record that has an explicit display tessellation is the
        // exact definition of an already-visible mesh. Do not reconstruct and
        // render it a second time (double geometry / oversized OCCT artefacts).
        if matches!(geometry.data, GeometryData::Parametric(_))
            && has_display_tessellation_partner(indexes, geometry_id)
        {
            return None;
        }
        if let Some(mesh) = materialize_exact_geometry_mesh(
            document, geometry_id, world_transform, occt_solids_cache,
            occt_restore_attempted, occt_mesh_cache, scene, &material_for_triangle,
        ) {
            return Some(mesh);
        }
        scene.diagnostics.push(format!(
            concat!(
                "Geometry {:?} ('{}') contains B-Rep or parametric geometry without a usable display tessellation; ",
                "the exact IR representation is retained. A valid occt.brep/brep_bin payload is ",
                "tessellated here when available."
            ),
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        return None;
    };
    let Some(mesh) = source_mesh.transformed(world_transform) else {
        scene.diagnostics.push(format!(
            concat!(
                "Geometry {:?} ('{}') was skipped because its accumulated placement ",
                "is singular or cannot be applied safely."
            ),
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        return None;
    };
    if mesh.positions.is_empty() || (mesh.indices.is_empty() && mesh.edges.is_empty()) {
        scene.diagnostics.push(format!(
            "Geometry {:?} ('{}') has no displayable triangles or line edges.",
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        return None;
    }

    // Navifuse's coordination and measurement APIs use millimeters. Convert
    // known document units once at the consumer boundary; for Unknown, retain
    // raw coordinates and keep unit-calibrated operations disabled upstream.
    let coordinate_scale = document.units
        .convert_length(1.0, UnitSystem::Millimeter)
        .unwrap_or(1.0);
    let vertices: Vec<DVec3> = mesh.positions.iter()
        .map(|point| DVec3::new(
            point[0] * coordinate_scale,
            point[1] * coordinate_scale,
            point[2] * coordinate_scale,
        ))
        .collect();
    let (min, max) = vertices.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(min, max), point| (min.min(*point), max.max(*point)),
    );
    let triangle_count = mesh.indices.len() / 3;
    let face_ids = if mesh.source_face_ids.len() == triangle_count {
        mesh.source_face_ids.clone()
    } else {
        scene.diagnostics.push(format!(
            concat!(
                "Geometry {:?} ('{}') has no complete source-face identity map; ",
                "temporary triangle IDs are used for viewport picking only."
            ),
            geometry_id,
            geometry.name.as_deref().unwrap_or("unnamed"),
        ));
        (0..triangle_count as u64).collect()
    };

    // glTF PBR factors and vertex colors are linear-light values. The
    // cadrum viewport Color is converted from sRGB by the renderer, so encode
    // linear material/vertex results to sRGB exactly once at this boundary.
    let vertex_colors = indexes.vertex_color_by_geometry.get(&geometry_id)
        .filter(|values| values.len() == mesh.positions.len() * 4
            && values.iter().all(|value| value.is_finite()));
    let mut colormap = HashMap::new();
    for triangle_index in 0..triangle_count {
        let base_color = material_for_triangle(triangle_index)
            .and_then(|id| document.materials.get(&id))
            .map(|material| material.base_color)
            .unwrap_or([1.0, 1.0, 1.0, 1.0]);
        let mut linear = [base_color[0], base_color[1], base_color[2]];
        if let Some(colors) = vertex_colors {
            let indices = &mesh.indices[triangle_index * 3..triangle_index * 3 + 3];
            for channel in 0..3 {
                let average = indices.iter().map(|index| colors[*index as usize * 4 + channel]).sum::<f64>() / 3.0;
                linear[channel] *= average as f32;
            }
        }
        let linear = viewport_color(document, linear);
        let face_id = face_ids[triangle_index];
        colormap.insert(face_id, Color {
            r: linear_to_srgb(linear[0]),
            g: linear_to_srgb(linear[1]),
            b: linear_to_srgb(linear[2]),
        });
    }

    let mut edges = Vec::with_capacity(mesh.edges.len() * 2);
    for edge in &mesh.edges {
        if let (Some(start), Some(end)) = (
            vertices.get(edge.start as usize),
            vertices.get(edge.end as usize),
        ) {
            if !edges.is_empty() {
                edges.push(DVec3::NAN);
            }
            edges.push(*start);
            edges.push(*end);
        }
    }

    let normals = mesh.normals.iter()
        .map(|normal| DVec3::new(normal[0], normal[1], normal[2]))
        .collect();
    Some((
        Mesh {
            vertices,
            normals,
            indices: mesh.indices.iter().map(|index| *index as usize).collect(),
            face_ids,
            colormap,
            edges,
        },
        [min, max],
    ))
}



/// Tessellate a restored exact OCCT or reconstructed parametric solid at the single consumer boundary.
/// The returned mesh is transformed into world coordinates and millimeters,
/// matching the ordinary IR mesh path. The source B-Rep remains unmodified.
fn materialize_exact_geometry_mesh(
    document: &Document,
    geometry_id: GeometryId,
    world_transform: &Transform,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    _occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
    material_for_triangle: &impl Fn(usize) -> Option<MaterialId>,
) -> Option<(Mesh, [DVec3; 2])> {
    if !occt_mesh_cache.contains_key(&geometry_id) {
        if let Some(solids) = occt_solids_cache.get(&geometry_id) {
            let source = match Solid::mesh(solids.iter(), cadrum::Tessellation { deflection_linear: 0.0005, deflection_angular: 0.10, relative_linear: true }) {
                Ok(mesh) => mesh,
                Err(error) => {
                    scene.diagnostics.push(format!("Geometry {:?} OCCT tessellation failed: {:?}",geometry_id,error));
                    return None;
                }
            };
            if source.indices.is_empty() || source.vertices.is_empty()
                || source.indices.len()%3 != 0
                || source.face_ids.len() != source.indices.len()/3
                || source.normals.len() != source.vertices.len()
            {
                scene.diagnostics.push(format!("Geometry {:?} OCCT tessellation returned inconsistent buffers.",geometry_id));
                return None;
            }
            occt_mesh_cache.insert(geometry_id,source);
        } else {
            // No complete exact volume: use only the explicit IR display
            // tessellator. The generated IDs are not OCCT topology IDs.
            let data = &document.geometries.get(&geometry_id)?.data;
            let brep = match data {
                GeometryData::BRep(brep) | GeometryData::Hybrid{brep,..} => brep,
                _ => return None,
            };
            let Some(tessellated) = cad_ir::brep_tessellate::tessellate_brep(
                brep,&cad_ir::brep_tessellate::TessellationOptions::default()) else {
                scene.diagnostics.push(format!(
                    "Geometry {:?}: kernel-neutral B-Rep display tessellation failed; no viewport mesh was produced.",
                    geometry_id,
                ));
                return None;
            };
            let tri_count=tessellated.indices.len()/3;
            let vertices=tessellated.positions.iter().map(|p|DVec3::from_array(*p)).collect::<Vec<_>>();
            let normals=tessellated.normals.iter().map(|n|DVec3::from_array(*n)).collect::<Vec<_>>();
            let indices_are_valid = tessellated.indices.len()%3==0
                && tessellated.indices.iter().all(|index|(*index as usize)<vertices.len());
            if vertices.is_empty() || normals.len()!=vertices.len() || tri_count==0 || !indices_are_valid {
                scene.diagnostics.push(format!(
                    "Geometry {:?}: kernel-neutral B-Rep tessellation returned unusable buffers ({} vertices, {} normals, {} indices); geometry was not submitted to the viewport.",
                    geometry_id, vertices.len(), normals.len(), tessellated.indices.len(),
                ));
                return None;
            }
            occt_mesh_cache.insert(geometry_id,cadrum::Mesh {
                vertices,normals,
                indices:tessellated.indices.iter().map(|i|*i as usize).collect(),
                face_ids:(0..tri_count as u64).collect(),
                colormap:HashMap::new(),edges:Vec::new(),
            });
            scene.diagnostics.push(format!("Geometry {:?}: approximate IR display tessellation, not recovered OCCT topology.",geometry_id));
        }
    }
    let Some(source) = occt_mesh_cache.get(&geometry_id) else {
        return None;
    };

    let matrix = world_transform.matrix;
    let coordinate_scale = document.units
        .convert_length(1.0, UnitSystem::Millimeter)
        .unwrap_or(1.0);
    let transform_point = |point: DVec3| -> Option<DVec3> {
        let x = matrix[0] * point.x + matrix[4] * point.y + matrix[8] * point.z + matrix[12];
        let y = matrix[1] * point.x + matrix[5] * point.y + matrix[9] * point.z + matrix[13];
        let z = matrix[2] * point.x + matrix[6] * point.y + matrix[10] * point.z + matrix[14];
        let value = DVec3::new(x * coordinate_scale, y * coordinate_scale, z * coordinate_scale);
        (value.is_finite()).then_some(value)
    };
    // Inverse-transpose of the affine 3x3 linear block, so normals remain
    // correct under non-uniform scale as well as rigid placement.
    let a = matrix[0]; let b = matrix[4]; let c = matrix[8];
    let d = matrix[1]; let e = matrix[5]; let f = matrix[9];
    let g = matrix[2]; let h = matrix[6]; let i = matrix[10];
    let c00 = e * i - f * h; let c01 = f * g - d * i; let c02 = d * h - e * g;
    let c10 = c * h - b * i; let c11 = a * i - c * g; let c12 = b * g - a * h;
    let c20 = b * f - c * e; let c21 = c * d - a * f; let c22 = a * e - b * d;
    let determinant = a * c00 + b * c01 + c * c02;
    if !determinant.is_finite() || determinant.abs() <= f64::EPSILON {
        scene.diagnostics.push(format!(
            "Geometry {:?} exact solid has a singular world transform; mesh display was skipped.",
            geometry_id
        ));
        return None;
    }
    let transform_normal = |normal: DVec3| -> Option<DVec3> {
        let value = DVec3::new(
            (c00 * normal.x + c01 * normal.y + c02 * normal.z) / determinant,
            (c10 * normal.x + c11 * normal.y + c12 * normal.z) / determinant,
            (c20 * normal.x + c21 * normal.y + c22 * normal.z) / determinant,
        ).normalize_or_zero();
        (value.is_finite() && value.length_squared() > 0.0).then_some(value)
    };

    let vertices: Vec<DVec3> = source.vertices.iter().filter_map(|point| transform_point(*point)).collect();
    if vertices.len() != source.vertices.len() {
        scene.diagnostics.push(format!(
            "Geometry {:?} OCCT B-Rep produced non-finite transformed vertices.",
            geometry_id
        ));
        return None;
    }
    let normals: Vec<DVec3> = source.normals.iter().filter_map(|normal| transform_normal(*normal)).collect();
    if normals.len() != source.normals.len() {
        scene.diagnostics.push(format!(
            "Geometry {:?} OCCT B-Rep produced invalid transformed normals.",
            geometry_id
        ));
        return None;
    }
    let (min, max) = vertices.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(min, max), point| (min.min(*point), max.max(*point)),
    );
    let mut colormap = source.colormap.clone();
    for (triangle_index, face_id) in source.face_ids.iter().enumerate() {
        if let Some(material) = material_for_triangle(triangle_index)
            .and_then(|id| document.materials.get(&id))
        {
            let linear = viewport_color(
                document,
                [material.base_color[0], material.base_color[1], material.base_color[2]],
            );
            colormap.insert(*face_id, Color {
                r: linear_to_srgb(linear[0]),
                g: linear_to_srgb(linear[1]),
                b: linear_to_srgb(linear[2]),
            });
        }
    }
    let edges = source.edges.iter().map(|point| {
        if point.is_finite() { transform_point(*point).unwrap_or(DVec3::NAN) } else { DVec3::NAN }
    }).collect();
    Some((
        Mesh {
            vertices,
            normals,
            indices: if determinant < 0.0 {
                source.indices.chunks_exact(3)
                    .flat_map(|triangle| [triangle[0], triangle[2], triangle[1]])
                    .collect()
            } else {
                source.indices.clone()
            },
            face_ids: source.face_ids.clone(),
            colormap,
            edges,
        },
        [min, max],
    ))
}


/// Compose occurrence transforms even when every participating unit is Unknown.
/// This preserves relative placement in the source's native coordinate system
/// without guessing a physical unit. Mixed known/unknown units remain unresolved.
/// O(1) occurrence lookup via the prebuilt position index.
/// The cad-IR `Document::occurrence_*` helpers linearly scan `occurrences` on
/// every ancestor hop; with 70k+ occurrences (e.g. bbh(2).nwc) that quadratic
/// behavior pinned a loader thread for minutes. These local variants reuse
/// `ConsumerIndexes` so each ancestor hop is constant time.
fn occurrence_by_id<'a>(
    document: &'a Document,
    indexes: &ConsumerIndexes,
    id: OccurrenceId,
) -> Option<&'a ComponentOccurrence> {
    let position = *indexes.occurrence_positions.get(&id)?;
    document.occurrences.get(position)
}

/// Walk the ancestor chain (leaf -> root) with O(1) lookups.
fn occurrence_chain<'a>(
    document: &'a Document,
    indexes: &ConsumerIndexes,
    id: OccurrenceId,
) -> Option<Vec<&'a ComponentOccurrence>> {
    let mut chain = Vec::new();
    let mut visited = HashSet::new();
    let mut cursor = Some(id);
    while let Some(current) = cursor {
        if !visited.insert(current) {
            return None;
        }
        let occurrence = occurrence_by_id(document, indexes, current)?;
        chain.push(occurrence);
        cursor = occurrence.parent;
    }
    Some(chain)
}

/// O(1)-indexed equivalent of `Document::occurrence_effective_state`.
fn occurrence_effective_state_fast(
    document: &Document,
    indexes: &ConsumerIndexes,
    id: OccurrenceId,
) -> Option<EffectiveOccurrenceState> {
    let chain = occurrence_chain(document, indexes, id)?;
    let mut state = EffectiveOccurrenceState { visible: true, suppressed: false };
    for occurrence in chain.into_iter().rev() {
        state.visible &= occurrence.visible.unwrap_or(true);
        state.suppressed |= occurrence.suppressed.unwrap_or(false);
    }
    Some(state)
}

/// O(1)-indexed equivalent of `Document::occurrence_effective_properties`.
fn occurrence_effective_properties_fast(
    document: &Document,
    indexes: &ConsumerIndexes,
    id: OccurrenceId,
) -> Option<BTreeMap<String, Property>> {
    let chain = occurrence_chain(document, indexes, id)?;
    let mut effective = BTreeMap::new();
    for occurrence in chain.into_iter().rev() {
        for property in &occurrence.properties {
            effective.insert(property.name.clone(), property.clone());
        }
    }
    Some(effective)
}

/// Product-definition units via index instead of a linear `find`.
fn definition_units_fast(
    document: &Document,
    indexes: &ConsumerIndexes,
    id: ProductDefinitionId,
) -> Option<UnitSystem> {
    let position = *indexes.definition_positions.get(&id)?;
    let definition = document.product_definitions.get(position)?;
    Some(definition.units.unwrap_or(document.units))
}

/// Nearest occurrence-level material override along the ancestry, O(1) indexed.
/// Mirrors `Document::occurrence_effective_material_override` but reuses the
/// prebuilt occurrence index (the original scans all occurrences per hop).
fn occurrence_effective_material_override_fast(
    document: &Document,
    indexes: &ConsumerIndexes,
    id: OccurrenceId,
) -> Option<Option<MaterialId>> {
    let chain = occurrence_chain(document, indexes, id)?;
    for occurrence in chain.into_iter().rev() {
        if occurrence.material_override.is_some() {
            return Some(occurrence.material_override);
        }
    }
    Some(None)
}

/// O(1) equivalent of `Document::resolve_occurrence_triangle_material`.
/// `Document`'s version linearly scans occurrences, product definitions, and
/// the ancestry for every single triangle; on meshes with tens of thousands of
/// triangles that dominates consume() time. Passing in the already-resolved
/// definition and effective override avoids all repeated scans.
fn resolve_triangle_material_fast(
    document: &Document,
    definition: &cad_ir::products::ProductDefinition,
    effective_override: Option<MaterialId>,
    geometry_id: GeometryId,
    triangle_index: usize,
) -> Option<MaterialId> {
    let geometry = document.geometries.get(&geometry_id)?;
    let mesh = geometry.data.mesh()?;
    let subentity = mesh.triangle_materials.get(triangle_index).copied().flatten();
    let material = subentity
        .or(effective_override)
        .or(geometry.material)
        .or(definition.material)?;
    document.materials.contains_key(&material).then_some(material)
}

fn occurrence_world_transform_preserving_native_units(
    document: &Document,
    indexes: &ConsumerIndexes,
    occurrence_id: OccurrenceId,
) -> Option<Transform> {
    let chain = occurrence_chain(document, indexes, occurrence_id)?;
    if chain.iter().any(|occurrence| !occurrence.transform.is_affine()) {
        return None;
    }

    let mut world = Transform::IDENTITY;
    for occurrence in chain.iter().rev() {
        let child_units = definition_units_fast(document, indexes, occurrence.definition)?;
        let parent_units = match occurrence.parent {
            Some(parent_id) => {
                let parent = occurrence_by_id(document, indexes, parent_id)?;
                definition_units_fast(document, indexes, parent.definition)?
            }
            None => document.units,
        };
        let unit_scale = if child_units == UnitSystem::Unknown && parent_units == UnitSystem::Unknown {
            1.0
        } else {
            child_units.convert_length(1.0, parent_units)?
        };
        let mut local = occurrence.transform;
        for column in 0..3 {
            for row in 0..3 {
                local.matrix[column * 4 + row] *= unit_scale;
            }
        }
        if !local.is_affine() {
            return None;
        }
        world = world.compose(&local);
        if !world.is_affine() {
            return None;
        }
    }
    Some(world)
}

fn material_association_for_node(indexes: &ConsumerIndexes, node_id: NodeId) -> Option<MaterialId> {
    indexes.material_by_node.get(&node_id).copied()
}

fn material_association_for_geometry(indexes: &ConsumerIndexes, geometry_id: GeometryId) -> Option<MaterialId> {
    indexes.material_by_geometry.get(&geometry_id).copied()
}

fn material_association_for_source(
    indexes: &ConsumerIndexes,
    source_id: Option<&SourceId>,
) -> Option<MaterialId> {
    source_id.and_then(|source| indexes.material_by_source.get(&source_key(source)).copied())
}

fn visit_node(
    document: &Document,
    indexes: &ConsumerIndexes,
    node_id: NodeId,
    parent_transform: &Transform,
    definition_nodes: &HashSet<NodeId>,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    active_definitions: &mut HashSet<NodeId>,
    instance_owner: Option<NodeId>,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
) {
    if instance_owner.is_none() && definition_nodes.contains(&node_id) {
        // Definition nodes are not independent placed geometry. They are
        // materialized only through the concrete instance that references them.
        return;
    }
    let Some(node) = document.nodes.get(&node_id) else {
        scene.diagnostics.push(format!("IR node {:?} disappeared after validation", node_id));
        return;
    };
    let world_transform = parent_transform.compose(&node.transform);
    hierarchy.push(node.name.clone());
    hierarchy_keys.push(node.source_id.as_ref().map_or_else(
        || format!("ir-node:{}", node_id.0),
        |source| format!("{}:{}", source.namespace, source.value),
    ));

    let display_node_id = instance_owner.unwrap_or(node_id);
    let display_node = document.nodes.get(&display_node_id).unwrap_or(node);

    for geometry_id in &node.geometries {
        let Some(geometry) = document.geometries.get(geometry_id) else { continue; };
        let exact_geometry_index = record_exact_geometry(
            document,
            *geometry_id,
            ConsumedModelRef::Node {
                node_id: display_node_id,
                definition_node_id: instance_owner.map(|_| node_id),
                geometry_id: *geometry_id,
            },
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            scene,
        );
        let Some((mesh, bounds)) = materialize_mesh(
            document,
            indexes,
            *geometry_id,
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            occt_mesh_cache,
            scene,
            |triangle| {
                geometry.data.mesh()
                    .and_then(|data| data.triangle_materials.get(triangle).copied().flatten())
                    .or(geometry.material)
                    .or_else(|| material_association_for_node(indexes, display_node_id))
                    .or_else(|| material_association_for_node(indexes, node_id))
                    .or_else(|| material_association_for_geometry(indexes, *geometry_id))
                    .or_else(|| material_association_for_source(indexes, geometry.source_id.as_ref()))
            },
        ) else { continue; };

        let viewport_model_index = scene.models.len();
        scene.models.push(ConsumedModel {
            identity: ConsumedModelRef::Node {
                node_id: display_node_id,
                definition_node_id: instance_owner.map(|_| node_id),
                geometry_id: *geometry_id,
            },
            hierarchy: hierarchy.clone(),
            hierarchy_keys: hierarchy_keys.clone(),
            name: geometry.name.clone().unwrap_or_else(|| node.name.clone()),
            visible: true,
            suppressed: false,
            bounds,
            source_id: geometry.source_id.clone()
                .or_else(|| node.source_id.clone())
                .or_else(|| display_node.source_id.clone()),
            node_properties: display_node.properties.clone(),
            occurrence_properties: Vec::new(),
            geometry_properties: geometry.properties.clone(),
            definition_part_number: None,
            definition_description: None,
            mesh,
        });
        if let Some(exact_index) = exact_geometry_index {
            let exact = &mut scene.exact_geometries[exact_index];
            exact.viewport_model_index = Some(viewport_model_index);
            exact.viewport_uses_source_mesh = geometry.data.mesh().is_some_and(|mesh|
                !mesh.positions.is_empty() && (!mesh.indices.is_empty() || !mesh.edges.is_empty()));
            exact.viewport_uses_occt_face_ids = !exact.viewport_uses_source_mesh
                && occt_solids_cache.contains_key(&exact.geometry_id);
        }
    }

    // Legacy node-level reusable definitions are still part of the common IR
    // contract. Expand them at the concrete occurrence transform while keeping
    // the occurrence node as the selectable identity.
    if let Some(definition_id) = node.instance_of {
        if active_definitions.insert(definition_id) {
            visit_node(
                document,
                indexes,
                definition_id,
                &world_transform,
                definition_nodes,
                hierarchy,
                hierarchy_keys,
                active_definitions,
                Some(display_node_id),
                occt_solids_cache,
                occt_restore_attempted,
                occt_mesh_cache,
                scene,
            );
            active_definitions.remove(&definition_id);
        } else {
            scene.diagnostics.push(format!(
                "Node instance cycle detected at {:?} -> {:?}; recursive expansion stopped.",
                node_id, definition_id,
            ));
        }
    }

    for child in &node.children {
        visit_node(
            document,
            indexes,
            *child,
            &world_transform,
            definition_nodes,
            hierarchy,
            hierarchy_keys,
            active_definitions,
            instance_owner,
            occt_solids_cache,
            occt_restore_attempted,
            occt_mesh_cache,
            scene,
        );
    }
    hierarchy.pop();
    hierarchy_keys.pop();
}

fn visit_occurrence(
    document: &Document,
    indexes: &ConsumerIndexes,
    occurrence_id: OccurrenceId,
    hierarchy: &mut Vec<String>,
    hierarchy_keys: &mut Vec<String>,
    occt_solids_cache: &mut HashMap<GeometryId, Vec<Solid>>,
    occt_restore_attempted: &mut HashSet<GeometryId>,
    occt_mesh_cache: &mut HashMap<GeometryId, cadrum::Mesh>,
    scene: &mut ConsumedScene,
) {
    let Some(occurrence) = indexes.occurrence_positions.get(&occurrence_id)
        .and_then(|position| document.occurrences.get(*position))
    else {
        scene.diagnostics.push(format!("IR occurrence {:?} disappeared after validation", occurrence_id));
        return;
    };
    let Some(state) = occurrence_effective_state_fast(document, indexes, occurrence_id) else {
        scene.diagnostics.push(format!("IR occurrence {:?} has no resolvable effective state", occurrence_id));
        return;
    };
    let effective_visible = state.visible && !state.suppressed;
    let Some(definition) = indexes.definition_positions.get(&occurrence.definition)
        .and_then(|position| document.product_definitions.get(*position))
    else {
        return;
    };
    let Some(world_transform) = occurrence_world_transform_preserving_native_units(document, indexes, occurrence_id) else {
        scene.diagnostics.push(format!(
            concat!(
                "Occurrence {:?} ('{}') was not displayed because its unit conversion or world placement is unresolved. ",
                "Set compatible document/definition units and affine transforms in the parser-to-IR adapter."
            ),
            occurrence_id,
            occurrence.name.as_deref().or(definition.name.as_deref()).unwrap_or("unnamed"),
        ));
        return;
    };

    let label = occurrence.name.clone()
        .or_else(|| definition.name.clone())
        .unwrap_or_else(|| format!("Occurrence {}", occurrence_id.0));
    hierarchy.push(label);
    hierarchy_keys.push(occurrence.source_id.as_ref().map_or_else(
        || format!("ir-occurrence:{}", occurrence_id.0),
        |source| format!("{}:{}", source.namespace, source.value),
    ));

    let occurrence_properties = occurrence_effective_properties_fast(document, indexes, occurrence_id)
        .map(|properties| properties.into_values().collect::<Vec<_>>())
        .unwrap_or_default();
    // Resolve the ancestry material override once per occurrence, not once per
    // triangle. The original Document helper rescanned all occurrences on every
    // triangle material lookup.
    let effective_material_override = occurrence_effective_material_override_fast(
        document, indexes, occurrence_id,
    ).flatten();

    for geometry_id in &definition.geometries {
        let Some(geometry) = document.geometries.get(geometry_id) else { continue; };
        let exact_geometry_index = record_exact_geometry(
            document,
            *geometry_id,
            ConsumedModelRef::Occurrence {
                occurrence_id,
                definition_id: definition.id,
                geometry_id: *geometry_id,
            },
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            scene,
        );
        let Some((mesh, bounds)) = materialize_mesh(
            document,
            indexes,
            *geometry_id,
            &world_transform,
            occt_solids_cache,
            occt_restore_attempted,
            occt_mesh_cache,
            scene,
            |triangle| resolve_triangle_material_fast(
                document, definition, effective_material_override,
                *geometry_id, triangle,
            )
                .or_else(|| material_association_for_source(indexes, occurrence.source_id.as_ref()))
                .or_else(|| material_association_for_source(indexes, definition.source_id.as_ref()))
                .or_else(|| material_association_for_geometry(indexes, *geometry_id))
                .or_else(|| material_association_for_source(indexes, geometry.source_id.as_ref())),
        ) else { continue; };

        let viewport_model_index = scene.models.len();
        scene.models.push(ConsumedModel {
            identity: ConsumedModelRef::Occurrence {
                occurrence_id,
                definition_id: definition.id,
                geometry_id: *geometry_id,
            },
            hierarchy: hierarchy.clone(),
            hierarchy_keys: hierarchy_keys.clone(),
            name: geometry.name.clone()
                .or_else(|| occurrence.name.clone())
                .or_else(|| definition.name.clone())
                .unwrap_or_else(|| format!("Geometry {}", geometry_id.0)),
            visible: effective_visible,
            suppressed: state.suppressed,
            bounds,
            source_id: occurrence.source_id.clone()
                .or_else(|| definition.source_id.clone())
                .or_else(|| geometry.source_id.clone()),
            node_properties: Vec::new(),
            occurrence_properties: occurrence_properties.clone(),
            geometry_properties: geometry.properties.clone(),
            definition_part_number: definition.part_number.clone(),
            definition_description: definition.description.clone(),
            mesh,
        });
        if let Some(exact_index) = exact_geometry_index {
            let exact = &mut scene.exact_geometries[exact_index];
            exact.viewport_model_index = Some(viewport_model_index);
            exact.viewport_uses_source_mesh = geometry.data.mesh().is_some_and(|mesh|
                !mesh.positions.is_empty() && (!mesh.indices.is_empty() || !mesh.edges.is_empty()));
            exact.viewport_uses_occt_face_ids = !exact.viewport_uses_source_mesh
                && occt_solids_cache.contains_key(&exact.geometry_id);
        }
    }

    let children: Vec<OccurrenceId> = indexes.children_by_occurrence
        .get(&occurrence_id)
        .cloned()
        .unwrap_or_default();
    for child in children {
        visit_occurrence(
            document, indexes, child, hierarchy, hierarchy_keys,
            occt_solids_cache, occt_restore_attempted, occt_mesh_cache, scene,
        );
    }

    hierarchy.pop();
    hierarchy_keys.pop();
}


#[cfg(test)]
mod occurrence_viewport_transform_tests {
    use super::*;
    use cad_ir::{
        GeometryData, MeshQuality, ProductDefinitionKind, SourceDocument, TriangleMesh,
    };
    use cad_ir::import::DocumentBuilder;

    fn translation(x: f64, y: f64, z: f64) -> Transform {
        Transform::from_column_major([
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            x, y, z, 1.0,
        ])
    }

    #[test]
    fn nested_rotated_occurrence_places_local_mesh_once_in_document_space() {
        let source = cad_ir::SourceDocument {
            format: cad_ir::SourceFormat::InventorIam,
            file_name: "nested-placement.iam".into(),
            source_path: None,
            source_version: None,
        };
        let mut builder = DocumentBuilder::new(source);
        builder.set_units(UnitSystem::Millimeter);

        let root_definition = builder.add_definition(
            ProductDefinitionKind::Assembly, Some("root".into()), None,
        ).unwrap();
        let subassembly_definition = builder.add_definition(
            ProductDefinitionKind::Assembly, Some("subassembly".into()), None,
        ).unwrap();
        let part_definition = builder.add_definition(
            ProductDefinitionKind::Part, Some("part".into()), None,
        ).unwrap();

        let geometry = builder.add_geometry(
            Some("triangle".into()),
            None,
            GeometryData::TriangleMesh(TriangleMesh {
                positions: vec![[2.0, 3.0, 4.0], [3.0, 3.0, 4.0], [2.0, 4.0, 4.0]],
                normals: vec![[0.0, 0.0, 1.0]; 3],
                indices: vec![0, 1, 2],
                source_face_ids: vec![7],
                triangle_materials: vec![None],
                edges: Vec::new(),
                quality: MeshQuality::default(),
                lods: Vec::new(),
            }),
        ).unwrap();
        builder.attach_geometry(part_definition, geometry).unwrap();

        let root = builder.add_root_occurrence(
            root_definition, Some("root".into()), Transform::IDENTITY, None,
        ).unwrap();
        let parent = Transform::from_column_major([
            0.0, 1.0, 0.0, 0.0,
            -1.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            100.0, 20.0, 0.0, 1.0,
        ]);
        let subassembly = builder.add_child_occurrence(
            root, subassembly_definition, Some("rotated subassembly".into()), parent, None,
        ).unwrap();
        builder.add_child_occurrence(
            subassembly, part_definition, Some("translated part".into()),
            translation(30.0, 0.0, 5.0), None,
        ).unwrap();

        let document = builder.finish_validated().unwrap();
        let scene = consume(&document).unwrap();
        assert_eq!(scene.models.len(), 1);
        let actual = scene.models[0].mesh.vertices[0];
        let expected = DVec3::new(97.0, 52.0, 9.0);
        assert!(
            actual.distance(expected) < 1.0e-9,
            "nested placement was not composed exactly once: actual={actual:?}, expected={expected:?}",
        );
        assert!(scene.models[0].bounds[0].distance(DVec3::new(96.0, 52.0, 9.0)) < 1.0e-9);
        assert!(scene.models[0].bounds[1].distance(DVec3::new(97.0, 53.0, 9.0)) < 1.0e-9);
    }

    #[test]
    fn repeated_definition_keeps_independent_instance_positions() {
        let source = SourceDocument {
            format: SourceFormat::InventorIam,
            file_name: "repeated.iam".into(),
            source_path: None,
            source_version: None,
        };
        let mut builder = DocumentBuilder::new(source);
        builder.set_units(UnitSystem::Millimeter);
        let root_definition = builder.add_definition(ProductDefinitionKind::Assembly, None, None).unwrap();
        let part_definition = builder.add_definition(ProductDefinitionKind::Part, None, None).unwrap();
        let geometry = builder.add_geometry(
            None, None,
            GeometryData::TriangleMesh(TriangleMesh {
                positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                normals: vec![[0.0, 0.0, 1.0]; 3],
                indices: vec![0, 1, 2],
                source_face_ids: vec![1],
                triangle_materials: vec![None],
                edges: Vec::new(),
                quality: MeshQuality::default(),
                lods: Vec::new(),
            }),
        ).unwrap();
        builder.attach_geometry(part_definition, geometry).unwrap();
        let root = builder.add_root_occurrence(root_definition, None, Transform::IDENTITY, None).unwrap();
        builder.add_child_occurrence(root, part_definition, Some("left".into()), translation(10.0, 0.0, 0.0), None).unwrap();
        builder.add_child_occurrence(root, part_definition, Some("right".into()), translation(40.0, 0.0, 0.0), None).unwrap();

        let document = builder.finish_validated().unwrap();
        let scene = consume(&document).unwrap();
        assert_eq!(scene.models.len(), 2);
        let mut x_positions = scene.models.iter().map(|model| model.mesh.vertices[0].x).collect::<Vec<_>>();
        x_positions.sort_by(f64::total_cmp);
        assert_eq!(x_positions, vec![10.0, 40.0]);
    }
}
