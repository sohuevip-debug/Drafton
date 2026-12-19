//! STEP/XDE -> CAD-IR assembly adapter.
//!
//! Geometry is stored once per XDE definition in definition-local coordinates;
//! occurrence placement and hierarchy are represented separately in the IR.
//! Recognition therefore never has to infer a component from a run-wide OCCT
//! Face ID. Unsupported B-Rep carriers are reported per definition, not guessed.
use std::{collections::HashMap, fs::File, path::Path, time::Instant};

use cad_ir::{
    Document, Geometry, GeometryData, GeometryId, SourceDocument, SourceFormat, TriangleMesh, MeshQuality,
    Transform, UnitSystem,
    products::{ComponentOccurrence, OccurrenceId, ProductDefinition,
        ProductDefinitionId, ProductDefinitionKind},
};
use cadrum::Solid;

fn tessellated_mesh(solid: &Solid) -> Result<TriangleMesh, String> {
    // The previous 0.0005 mm absolute edge chord was unnecessarily tight
    // for the initial viewport mesh and dominated STEP open time on large files.
    // Keep exact B-Rep untouched; use a display-only tessellation tolerance.
    let mesh = Solid::mesh(std::iter::once(solid), cadrum::Tessellation {
        deflection_linear: 0.20,
        deflection_angular: 0.35,
        relative_linear: true,
    }).map_err(|error| format!("OCCT STEP tessellation failed: {error:?}"))?;
    let indices = mesh.indices.iter().map(|index| u32::try_from(*index)
        .map_err(|_| "STEP mesh index exceeds CAD-IR u32 range".to_string()))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(TriangleMesh {
        positions: mesh.vertices.iter().map(|point| point.to_array()).collect(),
        normals: mesh.normals.iter().map(|normal| normal.to_array()).collect(),
        indices,
        source_face_ids: mesh.face_ids.clone(),
        triangle_materials: vec![None; mesh.face_ids.len()],
        edges: Vec::new(),
        quality: MeshQuality::UNKNOWN,
        lods: Vec::new(),
    })
}

pub fn import_step(path: &Path) -> Result<Document, String> {
    let import_started = Instant::now();
    let mut file = File::open(path).map_err(|error| format!("STEP 文件打开失败：{error}"))?;
    let xde_started = Instant::now();
    let xde = Solid::read_step_assembly_instances(&mut file)
        .map_err(|error| format!("STEP/XDE Definition-Occurrence 解析失败：{error:?}"))?;
    let xde_elapsed = xde_started.elapsed();
    if xde.nodes.is_empty() {
        return Err("STEP/XDE 没有装配节点。".into());
    }

    let file_name = path.file_name().and_then(|name| name.to_str())
        .unwrap_or("STEP 文档").to_string();
    let mut document = Document::new(SourceDocument {
        format: SourceFormat::Unknown,
        file_name,
        source_path: Some(path.to_string_lossy().into_owned()),
        source_version: Some("STEP/XDE".into()),
    });
    document.units = UnitSystem::Millimeter;

    let mut definition_ids = HashMap::<usize, ProductDefinitionId>::new();
    let mut next_definition_id = 1_u64;
    let mut next_geometry_id = 1_u64;
    let mut snapshot_elapsed = std::time::Duration::ZERO;
    let mut mesh_elapsed = std::time::Duration::ZERO;
    let mut snapshot_count = 0usize;
    let mut mesh_count = 0usize;
    let mut mesh_triangles = 0usize;

    // Preserve the independent occurrence placements before converting them
    // to parent-local IR matrices. The original STEP engine uses these world
    // placements to distinguish otherwise identical part definitions.
    let mut definition_placements=HashMap::<usize,Vec<cadrum::DMat4>>::new();
    for node in &xde.nodes {
        if let Some(id)=node.definition_id {
            definition_placements.entry(id).or_default().push(node.transform);
        }
    }

    // Convert each unique XDE part definition exactly once. Geometry and face
    // identities are definition-local; repeated occurrences share these IDs.
    for definition in &xde.definitions {
        let definition_id = ProductDefinitionId(next_definition_id);
        next_definition_id = next_definition_id.checked_add(1)
            .ok_or("product-definition ID space exhausted")?;
        definition_ids.insert(definition.id, definition_id);

        let mut product = ProductDefinition::new(definition_id, ProductDefinitionKind::Part);
        product.name = Some(definition.name.clone());
        product.source_id = Some(cad_ir::SourceId {
            namespace: "step.xde.definition".into(),
            value: definition.id.to_string(),
        });
        for (solid_index, solid) in definition.solids.iter().enumerate() {
            let snapshot_started = Instant::now();
            let snapshot_result = crate::step_snapshot::extract(solid);
            snapshot_elapsed += snapshot_started.elapsed();
            snapshot_count += 1;
            match snapshot_result {
                Ok(snapshot) => {
                    let identity_reference=crate::step_upstream::definition_reference(&snapshot,definition.id,solid_index,definition.solids.len(),
                        definition_placements.get(&definition.id).map(Vec::as_slice).unwrap_or_default());
                    // Keep the exact CAD-IR topology and a display mesh together.
                    // Triangle face IDs are mapped through the verified native-face
                    // bijection from this same local Definition solid.
                    let mesh_started = Instant::now();
                    let mesh_result = tessellated_mesh(solid);
                    mesh_elapsed += mesh_started.elapsed();
                    mesh_count += 1;
                    let data = match mesh_result {
                        Ok(mesh) => {
                            mesh_triangles += mesh.indices.len() / 3;
                            let reverse_faces: HashMap<u64, cad_ir::topology::TopologyId> =
                                snapshot.faces.iter().map(|(source, native)| (*native, *source)).collect();
                            let triangle_face_map = mesh.source_face_ids.iter()
                                .map(|native| reverse_faces.get(native).copied()).collect();
                            let vertex_count = mesh.positions.len();
                            GeometryData::Hybrid {
                                mesh,
                                brep: snapshot.brep,
                                triangle_face_map,
                                vertex_topology_map: vec![None; vertex_count],
                                edge_topology_map: Vec::new(),
                            }
                        }
                        Err(mesh_error) => {
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.definition_mesh_unavailable".into(),
                                message: format!("Definition {} / solid {}: B-Rep retained but display tessellation failed: {}", definition.id, solid_index + 1, mesh_error),
                                source_id: None,
                            });
                            GeometryData::BRep(snapshot.brep)
                        }
                    };
                    let geometry_id = GeometryId(next_geometry_id);
                    next_geometry_id = next_geometry_id.checked_add(1)
                        .ok_or("geometry ID space exhausted")?;
                    document.geometries.insert(geometry_id, Geometry {
                        source_id: Some(cad_ir::SourceId {
                            namespace: "step.xde.geometry".into(),
                            value: format!("{}:{solid_index}", definition.id),
                        }),
                        material: None,
                        name: Some(format!("{} / Solid {}", definition.name, solid_index + 1)),
                        data,
                        properties: Vec::new(),
                    });
                    let frame_attributes=snapshot.frames.to_attributes(geometry_id,document.source.format.clone());
                    if !frame_attributes.attributes.is_empty(){document.native_attributes.push(frame_attributes);}
                    crate::step_upstream::store_reference(&mut document,geometry_id,identity_reference);
                    product.geometries.push(geometry_id);
                }
                Err(error) => {
                    // Keep the component visible even when the current exact
                    // topology bridge cannot yet express a NURBS/degenerate case.
                    // Mesh fallback is display-only and is never sent to B-Rep
                    // feature recognition.
                    let mesh_started = Instant::now();
                    let mesh_result = tessellated_mesh(solid);
                    mesh_elapsed += mesh_started.elapsed();
                    mesh_count += 1;
                    match mesh_result {
                        Ok(mesh) => {
                            mesh_triangles += mesh.indices.len() / 3;
                            let geometry_id = GeometryId(next_geometry_id);
                            next_geometry_id = next_geometry_id.checked_add(1)
                                .ok_or("geometry ID space exhausted")?;
                            document.geometries.insert(geometry_id, Geometry {
                                source_id: Some(cad_ir::SourceId {
                                    namespace: "step.xde.display-mesh".into(),
                                    value: format!("{}:{solid_index}", definition.id),
                                }),
                                material: None,
                                name: Some(format!("{} / Solid {} (display mesh only)", definition.name, solid_index + 1)),
                                data: GeometryData::TriangleMesh(mesh),
                                properties: Vec::new(),
                            });
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.definition_brep_unavailable".into(),
                                message: format!(
                                    "Definition {} ('{}'), solid {}: native B-Rep extraction failed; retained display mesh only: {}",
                                    definition.id, definition.name, solid_index + 1, error
                                ),
                                source_id: Some(cad_ir::SourceId {
                                    namespace: "step.xde.geometry".into(),
                                    value: format!("{}:{solid_index}", definition.id),
                                }),
                            });
                            product.geometries.push(geometry_id);
                        }
                        Err(mesh_error) => {
                            document.diagnostics.push(cad_ir::Diagnostic {
                                severity: cad_ir::DiagnosticSeverity::Warning,
                                code: "step.definition_geometry_unavailable".into(),
                                message: format!(
                                    "Definition {} ('{}'), solid {}: B-Rep bridge failed ({}) and display meshing failed ({})",
                                    definition.id, definition.name, solid_index + 1, error, mesh_error
                                ),
                                source_id: None,
                            });
                        }
                    }
                }
            }
        }
        document.product_definitions.push(product);
    }

    // Each XDE assembly node becomes one CAD-IR occurrence. Part occurrences
    // reference the shared product definition; assembly nodes get their own
    // structural definition. XDE matrices are world transforms, so convert
    // them to parent-relative transforms before storing them in the IR.
    let mut occurrence_ids = Vec::with_capacity(xde.nodes.len());
    let mut world_transforms: Vec<cadrum::DMat4> = Vec::with_capacity(xde.nodes.len());
    let mut occurrence_definition_ids = Vec::with_capacity(xde.nodes.len());

    for (index, node) in xde.nodes.iter().enumerate() {
        let definition_id = if let Some(source_definition_id) = node.definition_id {
            *definition_ids.get(&source_definition_id)
                .ok_or_else(|| format!("XDE node {index} references missing definition {source_definition_id}"))?
        } else {
            let id = ProductDefinitionId(next_definition_id);
            next_definition_id = next_definition_id.checked_add(1)
                .ok_or("product-definition ID space exhausted")?;
            let kind = if node.is_assembly { ProductDefinitionKind::Assembly } else { ProductDefinitionKind::Object };
            let mut product = ProductDefinition::new(id, kind);
            product.name = Some(node.name.clone());
            product.source_id = Some(cad_ir::SourceId {
                namespace: "step.xde.structural-definition".into(),
                value: index.to_string(),
            });
            document.product_definitions.push(product);
            id
        };

        let occurrence_id = OccurrenceId(index as u64 + 1);
        let world = node.transform;
        if !world.is_finite() {
            return Err(format!("XDE occurrence {index} has a non-finite transform"));
        }
        let relative = if let Some(parent) = node.parent {
            let parent_world = *world_transforms.get(parent)
                .ok_or_else(|| format!("XDE occurrence {index} has invalid parent {parent}"))?;
            parent_world.inverse() * world
        } else {
            world
        };
        if !relative.is_finite() {
            return Err(format!("XDE occurrence {index} has an invalid parent-relative transform"));
        }

        let mut occurrence = ComponentOccurrence::new(occurrence_id, definition_id);
        occurrence.parent = node.parent.map(|parent| OccurrenceId(parent as u64 + 1));
        occurrence.transform = Transform::from_column_major(relative.to_cols_array());
        occurrence.name = Some(node.name.clone());
        occurrence.source_id = Some(cad_ir::SourceId {
            namespace: "step.xde.occurrence".into(),
            value: index.to_string(),
        });
        document.occurrences.push(occurrence);
        occurrence_ids.push(occurrence_id);
        world_transforms.push(world);
        occurrence_definition_ids.push(definition_id);
    }

    for (occurrence_id, definition_id) in occurrence_ids.into_iter().zip(occurrence_definition_ids) {
        let definition = document.product_definitions.iter_mut()
            .find(|definition| definition.id == definition_id)
            .ok_or_else(|| format!("missing product definition {:?}", definition_id))?;
        definition.occurrences.push(occurrence_id);
    }

    // The single format-neutral Consumer performs the authoritative full
    // Document validation immediately after this adapter returns. Validating
    // here as well repeated the entire topology walk for every imported STEP.
    document.diagnostics.push(cad_ir::Diagnostic {
        severity: cad_ir::DiagnosticSeverity::Info,
        code: "step.import.performance".into(),
        message: format!(
            "STEP import timing: XDE={:.3}s; B-Rep snapshots={} / {:.3}s; tessellations={} / {:.3}s / {} triangles; total={:.3}s",
            xde_elapsed.as_secs_f64(), snapshot_count, snapshot_elapsed.as_secs_f64(),
            mesh_count, mesh_elapsed.as_secs_f64(), mesh_triangles,
            import_started.elapsed().as_secs_f64()
        ),
        source_id: None,
    });
    Ok(document)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn definition_display_mesh_preserves_triangle_face_identity() {
        let solid = Solid::cube(cadrum::DVec3::ZERO, cadrum::DVec3::splat(2.0));
        let mesh = tessellated_mesh(&solid).expect("cube should tessellate");
        assert!(!mesh.positions.is_empty());
        assert_eq!(mesh.positions.len(), mesh.normals.len());
        assert_eq!(mesh.indices.len() % 3, 0);
        assert_eq!(mesh.source_face_ids.len(), mesh.indices.len() / 3);
        assert_eq!(mesh.triangle_materials.len(), mesh.indices.len() / 3);
        assert!(mesh.indices.iter().all(|index| (*index as usize) < mesh.positions.len()));
    }
}
