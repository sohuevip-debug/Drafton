//! Independent OCCT machining evidence. No Quiddity or Haecceity types here.
//! End evidence promotes only simple through/flat-bottom blind bore candidates.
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
    if source_faces.len() != brep.faces.len() { return Err("Duplicate CAD-IR Face ID".into()); }
    let mut seen = HashSet::new();
    let mut records = Vec::new();
    let mut family_counts = [0usize;2];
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
            let SurfaceGeometry::Cylinder { origin, axis, radius } = &source.surface else {
                return Err("Native cylinder source type mismatch".into());
            };
            if !source.tolerance.is_finite() || source.tolerance < 0.0 {
                return Err("Invalid source cylinder tolerance".into());
            }
            let tolerance = source.tolerance.max(segment.tolerance).max(1.0e-7);
            // Verify the analytic carrier independently of the traversal ordinal.
            if !cylinder_carrier_matches(origin.0, axis.0, *radius, &segment, tolerance)
                || !seen.insert(id) { return Err("Native cylinder carrier or identity mismatch".into()); }
            let (family, family_slot) = match segment.kind {
                occt_hlr::CylindricalKind::BoreWall => ("native_bore_wall", 0),
                occt_hlr::CylindricalKind::ShaftWall => ("native_shaft_wall", 1),
            };
            let diameter=2.0*segment.radius*scale;
            let length=segment.length*scale;
            let center=segment.center.map(|v|v*scale);
            let tolerance_mm=tolerance*scale;
            if !diameter.is_finite() || diameter <= 0.0 || !length.is_finite() || length <= 0.0 || !tolerance_mm.is_finite() || tolerance_mm <= 0.0
                || center.iter().any(|v|!v.is_finite()) {
                return Err("Native cylinder unit conversion overflow".into());
            }
            let end_label = |end| match end {
                occt_hlr::CylinderEnd::Unknown => "unknown",
                occt_hlr::CylinderEnd::Open => "open",
                occt_hlr::CylinderEnd::FlatCap => "flat_cap",
            };
            let bore_kind = match segment.bore_kind() {
                occt_hlr::BoreKind::Through => "through",
                occt_hlr::BoreKind::FlatBlind => "flat_blind",
                occt_hlr::BoreKind::Unresolved => "unresolved",
            };
            let record = serde_json::json!({
                "backend": "OCCT",
                "diameter_mm": diameter,
                "axial_span_mm": length,
                "axis": segment.axis,
                "center_mm": center,
                "tolerance_mm": tolerance_mm,
                "end_conditions": segment.ends.map(end_label),
                "bore_kind": bore_kind,
                "scope": "independent OCCT wall and conservative bore end evidence"
            });
            records.push(SupportingEvidenceRecord {
                evidence_index: records.len(), family_record_index: family_counts[family_slot],
                family:family.into(), record, defining_face_indices:vec![index],
                constituent_face_indices:Vec::new(), host_face_indices:Vec::new(),
                instance_face_group_indices:Vec::new(), defining_faces:vec![id],
                constituent_faces:Vec::new(), host_faces:Vec::new(), instance_face_groups:Vec::new(),
            });
            family_counts[family_slot] += 1;
        }
    }
    Ok(records)
}

fn dot(a: [f64;3], b: [f64;3]) -> f64 {
    a.iter().zip(b).map(|(x,y)| x*y).sum()
}

fn cylinder_carrier_matches(
    origin: [f64;3], axis: [f64;3], radius: f64,
    native: &occt_hlr::CylindricalSegment, tol: f64,
) -> bool {
    if !radius.is_finite() || radius <= 0.0 || !tol.is_finite() || tol <= 0.0
        || origin.iter().chain(axis.iter()).any(|v| !v.is_finite())
        || (radius-native.radius).abs() > tol*4.0 { return false; }
    let length=dot(axis,axis).sqrt();
    if !length.is_finite() || length <= 1.0e-12 { return false; }
    let unit=axis.map(|v|v/length);
    if (dot(unit,native.axis).abs()-1.0).abs()>1.0e-8 { return false; }
    let offset=std::array::from_fn::<_,3,_>(|i|native.center[i]-origin[i]);
    let axial=dot(offset,unit);
    let radial=std::array::from_fn::<_,3,_>(|i|offset[i]-axial*unit[i]);
    dot(radial,radial).sqrt() <= tol*4.0
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cylinder_identity_checks_axis_line_not_only_radius() {
        let segment=occt_hlr::CylindricalSegment {
            face_index:0,kind:occt_hlr::CylindricalKind::BoreWall,radius:3.0,
            length:10.0,axis:[0.0,0.0,1.0],center:[5.0,6.0,7.0],tolerance:1.0e-7,
            ends:[occt_hlr::CylinderEnd::Unknown;2],
        };
        assert!(cylinder_carrier_matches([5.0,6.0,100.0],[0.0,0.0,-1.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.1,6.0,7.0],[0.0,0.0,1.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[1.0,0.0,0.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[0.0,0.0,1.0],4.0,&segment,1.0e-7));
    }
}
