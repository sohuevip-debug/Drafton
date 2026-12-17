//! Independent OCCT machining evidence. No Quiddity or Haecceity types here.
//! A cylindrical wall is not yet a complete hole or turned profile.
use std::collections::{HashMap, HashSet};
use cad_ir::topology::{BRepTopology, SurfaceGeometry, TopologyId};
use crate::feature_recognition::SupportingEvidenceRecord;

pub fn cylindrical_evidence(
    brep: &BRepTopology,
    solids: &[cadrum::Solid],
    face_ids: &HashMap<TopologyId, u64>,
    scale: f64,
) -> Result<Vec<SupportingEvidenceRecord>, String> {
    if !scale.is_finite() || scale <= 0.0 { return Err("Native machining requires known units".into()); }
    let mut reverse = HashMap::new();
    for (&id, &native) in face_ids {
        if reverse.insert(native,id).is_some() { return Err("Ambiguous native Face identity".into()); }
    }
    let source_faces: HashMap<_,_> = brep.faces.iter().enumerate().map(|(i,f)|(f.id,(i,f))).collect();
    let mut seen = HashSet::new();
    let mut records = Vec::new();
    for solid in solids {
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([solid], &mut payload)
            .map_err(|e| format!("Native machining serialization: {e:?}"))?;
        let (count, segments) = occt_hlr::recognize_cylindrical_segments(&payload)?;
        let faces: Vec<_> = solid.iter_face().collect();
        if count != faces.len() { return Err("Native machining Face traversal mismatch".into()); }
        for segment in segments {
            let native_face = faces.get(segment.face_index).ok_or("Native cylinder source out of range")?;
            let id = *reverse.get(&native_face.id()).ok_or("Native cylinder has no CAD-IR Face ID")?;
            let &(index, source) = source_faces.get(&id).ok_or("Native cylinder source absent from CAD-IR")?;
            let SurfaceGeometry::Cylinder { radius, .. } = &source.surface else {
                return Err("Native cylinder source type mismatch".into());
            };
            let tolerance = source.tolerance.max(segment.tolerance).max(1.0e-7);
            if !radius.is_finite() || (*radius-segment.radius).abs() > tolerance*4.0
                || !seen.insert(id) { return Err("Native cylinder radius or identity mismatch".into()); }
            let family = match segment.kind {
                occt_hlr::CylindricalKind::BoreWall => "native_bore_wall",
                occt_hlr::CylindricalKind::ShaftWall => "native_shaft_wall",
            };
            let diameter=2.0*segment.radius*scale;
            let length=segment.length*scale;
            let center=segment.center.map(|v|v*scale);
            let tolerance_mm=tolerance*scale;
            if !diameter.is_finite() || !length.is_finite() || !tolerance_mm.is_finite()
                || center.iter().any(|v|!v.is_finite()) {
                return Err("Native cylinder unit conversion overflow".into());
            }
            let record = serde_json::json!({
                "backend": "OCCT",
                "diameter_mm": diameter,
                "axial_span_mm": length,
                "axis": segment.axis,
                "center_mm": center,
                "tolerance_mm": tolerance_mm,
                "scope": "full cylindrical wall; end conditions not classified"
            });
            records.push(SupportingEvidenceRecord {
                evidence_index: records.len(), family_record_index: records.iter()
                    .filter(|r: &&SupportingEvidenceRecord|r.family==family).count(),
                family:family.into(), record, defining_face_indices:vec![index],
                constituent_face_indices:Vec::new(), host_face_indices:Vec::new(),
                instance_face_group_indices:Vec::new(), defining_faces:vec![id],
                constituent_faces:Vec::new(), host_faces:Vec::new(), instance_face_groups:Vec::new(),
            });
        }
    }
    Ok(records)
}
