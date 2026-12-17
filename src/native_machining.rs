//! Independent OCCT machining evidence. No Quiddity or Haecceity types here.
//! End evidence promotes only simple through/flat-bottom blind bore candidates.
use std::collections::{HashMap, HashSet};
use cad_ir::topology::{BRepTopology, CurveGeometry, SurfaceGeometry, TopologyId};
use occt_hlr::{CylinderEnd, CylindricalKind, CylindricalSegment};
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
    let mut profile_count=0;
    for solid in solids {
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([solid], &mut payload)
            .map_err(|e| format!("Native machining serialization: {e:?}"))?;
        let (count, segments) = occt_hlr::recognize_cylindrical_segments(&payload)?;
        let faces: Vec<_> = solid.iter_face().collect();
        if count != faces.len() { return Err("Native machining Face traversal mismatch".into()); }
        let mut mapped=Vec::new();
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
                "interior_clear_sampled": segment.interior_clear,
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
            if segment.kind==CylindricalKind::BoreWall && segment.interior_clear {
                mapped.push(MappedBore { id, index, segment, tolerance });
            }
        }
        // Never combine candidates from different OCCT solids or occurrences.
        for profile in stepped_profiles(brep, &mapped) {
            let ids: Vec<_>=profile.order.iter().map(|&(i,_)|mapped[i].id).collect();
            let indices: Vec<_>=profile.order.iter().map(|&(i,_)|mapped[i].index).collect();
            let shoulder_indices: Vec<_>=profile.shoulders.iter().filter_map(|id|source_faces.get(id).map(|&(i,_)|i)).collect();
            let stages: Vec<_>=profile.order.iter().map(|&(i,entry)| {
                let b=&mapped[i];
                serde_json::json!({"diameter_mm":2.0*b.segment.radius*scale,
                    "length_mm":b.segment.length*scale,"entry_mm":endpoint(&b.segment,entry).map(|v|v*scale),
                    "face_id":b.id.0})
            }).collect();
            let span=profile.order.iter().map(|&(i,_)|mapped[i].segment.length*scale).sum::<f64>();
            let &(i,entry)=profile.order.first().expect("profile has stages");
            let axis=mapped[i].segment.axis.map(|v|if entry==0 {v} else {-v});
            let family=if profile.counterbore {"native_counterbore"} else {"native_stepped_bore"};
            records.push(SupportingEvidenceRecord {
                evidence_index:records.len(), family_record_index:profile_count,
                family:family.into(),
                record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":profile.kind,
                    "diameter_mm":2.0*mapped[i].segment.radius*scale,"axial_span_mm":span,
                    "axis":axis,"stages":stages,"shoulder_face_ids":profile.shoulders.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "scope":"topology-linked annular shoulders; sampled clearance"}),
                defining_face_indices:indices, constituent_face_indices:shoulder_indices,
                host_face_indices:Vec::new(), instance_face_group_indices:Vec::new(),
                defining_faces:ids, constituent_faces:profile.shoulders, host_faces:Vec::new(), instance_face_groups:Vec::new(),
            });
            profile_count+=1;
        }
    }
    Ok(records)
}

struct MappedBore {
    id:TopologyId,
    index:usize,
    segment:CylindricalSegment,
    tolerance:f64,
}

#[derive(Clone, Debug)]
struct BoreProfile {
    // Each tuple is a cylinder index and the endpoint entered during traversal.
    order:Vec<(usize,usize)>,
    shoulders:Vec<TopologyId>,
    kind:&'static str,
    counterbore:bool,
}

fn endpoint(s:&CylindricalSegment,end:usize)->[f64;3] {
    let factor=if end==0 {-0.5} else {0.5};
    std::array::from_fn(|i|s.center[i]+factor*s.length*s.axis[i])
}
fn sub(a:[f64;3],b:[f64;3])->[f64;3] { std::array::from_fn(|i|a[i]-b[i]) }
fn norm(v:[f64;3])->f64 { dot(v,v).sqrt() }
fn parallel(a:[f64;3],b:[f64;3])->bool {
    let lengths=norm(a)*norm(b);
    lengths.is_finite() && lengths>1.0e-12 && (dot(a,b).abs()/lengths-1.0).abs()<=1.0e-8
}

// One link must be supported by a real planar annulus, with two full circular
// rims shared by the two distinct bore walls. Spatial proximity is insufficient.
fn stepped_profiles(brep:&BRepTopology,bores:&[MappedBore])->Vec<BoreProfile> {
    let by_id:HashMap<_,_>=bores.iter().enumerate().map(|(i,b)|(b.id,i)).collect();
    let edges:HashMap<_,_>=brep.edges.iter().map(|e|(e.id,e)).collect();
    let wires:HashMap<_,_>=brep.wires.iter().map(|w|(w.id,w)).collect();
    let incidence:HashMap<_,_>=brep.edge_incidence().into_iter().map(|e|(e.edge,e.faces)).collect();
    let mut links=Vec::new();
    for face in &brep.faces {
        let SurfaceGeometry::Plane {origin,normal}=&face.surface else {continue};
        if face.wires.len()!=2 || face.wires[0]==face.wires[1] ||
            !face.tolerance.is_finite() || face.tolerance<0.0 {continue;}
        let rim=|wire_id:TopologyId|->Option<(usize,usize)> {
            let wire=*wires.get(&wire_id)?;
            if !wire.is_closed || wire.edges.len()!=1 {return None;}
            let edge=*edges.get(&wire.edges[0])?;
            let CurveGeometry::Circle {center,axis,radius}=&edge.curve else {return None;};
            if !edge.is_closed || !edge.tolerance.is_finite() || edge.tolerance<0.0
                || !radius.is_finite() || *radius<=0.0 || !parallel(axis.0,normal.0) {return None;}
            let adjacent=incidence.get(&edge.id)?;
            if adjacent.len()!=2 || !adjacent.contains(&face.id) {return None;}
            let other=*adjacent.iter().find(|&&id|id!=face.id)?;
            let i=*by_id.get(&other)?;
            let b=&bores[i];
            let tol=b.tolerance.max(face.tolerance).max(edge.tolerance)*4.0;
            if !tol.is_finite() || tol>=b.segment.radius*0.02 ||
                (*radius-b.segment.radius).abs()>tol || !parallel(axis.0,b.segment.axis) ||
                ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()>1.0e-6 {
                return None;
            }
            let normal_len=norm(normal.0);
            if !normal_len.is_finite() || normal_len<=1.0e-12 ||
                dot(sub(center.0,origin.0),normal.0).abs()/normal_len>tol {return None;}
            let valid:Vec<_>=(0..2).filter(|&end|b.segment.ends[end]==CylinderEnd::Unknown &&
                norm(sub(endpoint(&b.segment,end),center.0))<=tol).collect();
            if valid.len()!=1 {return None;}
            Some((i,valid[0]))
        };
        let (Some(a),Some(b))=(rim(face.wires[0]),rim(face.wires[1])) else {continue;};
        if a.0==b.0 {continue;}
        let x=&bores[a.0]; let y=&bores[b.0];
        let tol=x.tolerance.max(y.tolerance).max(face.tolerance)*4.0;
        let ax=x.segment.axis.map(|v|if a.1==0 {-v}else{v});
        let ay=y.segment.axis.map(|v|if b.1==0 {-v}else{v});
        if dot(ax,ay)>-1.0+1.0e-8 ||
            norm(sub(endpoint(&x.segment,a.1),endpoint(&y.segment,b.1)))>tol ||
            (x.segment.radius-y.segment.radius).abs()<=tol {continue;}
        links.push((a,b,face.id));
    }
    assemble_profiles(bores,&links)
}

fn assemble_profiles(bores:&[MappedBore],links:&[((usize,usize),(usize,usize),TopologyId)])->Vec<BoreProfile> {
    type End=(usize,usize);
    let mut graph:HashMap<End,Vec<(End,TopologyId)>>=HashMap::new();
    for &(a,b,face) in links {
        graph.entry(a).or_default().push((b,face));
        graph.entry(b).or_default().push((a,face));
    }
    let mut used=HashSet::new();
    let mut results=Vec::new();
    for (i,bore) in bores.iter().enumerate() {
        for entry in 0..2 {
            if used.contains(&i) || bore.segment.ends[entry]!=CylinderEnd::Open ||
                graph.contains_key(&(i,entry)) {continue;}
            let mut order=Vec::new();
            let mut shoulders=Vec::new();
            let mut visited=HashSet::new();
            let mut current=(i,entry);
            let terminal=loop {
                if !visited.insert(current.0) || used.contains(&current.0) {break None;}
                order.push(current);
                let exit=(current.0,1-current.1);
                match graph.get(&exit) {
                    None=>break Some(bores[exit.0].segment.ends[exit.1]),
                    Some(next) if next.len()==1 && bores[exit.0].segment.ends[exit.1]==CylinderEnd::Unknown=>{
                        let (target,face)=next[0];
                        if graph.get(&target).map_or(0,Vec::len)!=1 ||
                            bores[target.0].segment.ends[target.1]!=CylinderEnd::Unknown {break None;}
                        shoulders.push(face);
                        current=target;
                    }
                    _=>break None,
                }
            };
            if order.len()<2 || shoulders.len()+1!=order.len() {continue;}
            let kind=match terminal {
                Some(CylinderEnd::Open)=>"stepped_through",
                Some(CylinderEnd::FlatCap)=>"stepped_blind",
                _=>continue,
            };
            // For a through profile, report from the larger entrance when unique.
            if kind=="stepped_through" && bores[order[0].0].segment.radius <
                bores[order.last().unwrap().0].segment.radius {
                order.reverse(); for item in &mut order {item.1=1-item.1;}
                shoulders.reverse();
            }
            let counterbore=order.len()==2 && bores[order[0].0].segment.radius >
                bores[order[1].0].segment.radius;
            used.extend(order.iter().map(|&(i,_)|i));
            results.push(BoreProfile{order,shoulders,kind,counterbore});
        }
    }
    results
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
            ends:[occt_hlr::CylinderEnd::Unknown;2],interior_clear:true,
        };
        assert!(cylinder_carrier_matches([5.0,6.0,100.0],[0.0,0.0,-1.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.1,6.0,7.0],[0.0,0.0,1.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[1.0,0.0,0.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[0.0,0.0,1.0],4.0,&segment,1.0e-7));
    }
}
