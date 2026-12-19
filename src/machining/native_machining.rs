//! Independent OCCT machining evidence. No Quiddity or Haecceity types here.
//! End evidence promotes only simple through/flat-bottom blind bore candidates.
use std::collections::{HashMap, HashSet};
use cad_ir::topology::{BRepTopology, CurveGeometry, Orientation, SurfaceGeometry, TopologyId, WireRole};
use occt_hlr::{CylinderEnd, CylindricalKind, CylindricalSegment};
use crate::machining::evidence::SupportingEvidenceRecord;
use crate::topology::brep_aag::{BrepAag,EdgeTopology};
use crate::machining::revolved_profile::{self,Stage,Shape,Side,Terminal,Joint};

#[allow(dead_code)] // Retained compatibility or diagnostic interface.
pub fn cylindrical_evidence(
    brep: &BRepTopology,
    solids: &[cadrum::Solid],
    face_ids: &HashMap<TopologyId, u64>,
    scale: f64,
) -> Result<Vec<SupportingEvidenceRecord>, String> {
    let graph=BrepAag::build(brep)?;
    cylindrical_evidence_with_aag(brep,&graph,solids,face_ids,scale)
}
pub fn cylindrical_evidence_with_aag(brep:&BRepTopology,graph:&BrepAag,solids:&[cadrum::Solid],
    face_ids:&HashMap<TopologyId,u64>,scale:f64)->Result<Vec<SupportingEvidenceRecord>,String>{
    if !scale.is_finite() || scale <= 0.0 { return Err("Native machining requires known units".into()); }
    let mut reverse = HashMap::new();
    for (&id, &native) in face_ids {
        if reverse.insert(native,id).is_some() { return Err("Ambiguous native Face identity".into()); }
    }
    let source_face=|id:TopologyId|graph.face_index(id).zip(graph.face(brep,id));
    let mut seen = HashSet::new();
    let mut records = Vec::new();
    let mut family_counts = [0usize;2];
    let mut profile_counts=[0usize;2];
    let mut cone_counts=[0usize;3];
    let mut shaft_count=0usize;
    let mut groove_count=0usize;
    let mut taper_count=0usize;
    let mut v_groove_count=0usize;
    let mut round_groove_counts=[0usize;2];
    let mut mixed_profile_counts=[0usize;2];
    for solid in solids {
        let mut payload = Vec::new();
        cadrum::Solid::write_brep([solid], &mut payload)
            .map_err(|e| format!("Native machining serialization: {e:?}"))?;
        let (count, segments) = occt_hlr::recognize_cylindrical_segments(&payload)?;
        let faces: Vec<_> = solid.iter_face().collect();
        if count != faces.len() { return Err("Native machining Face traversal mismatch".into()); }
        let mut mapped=Vec::new();
        let mut shafts=Vec::new();
        let solid_faces:HashSet<_>=faces.iter().filter_map(|f|reverse.get(&f.id()).copied()).collect();
        let mut flat_bottoms=HashMap::<TopologyId,TopologyId>::new();
        for mut segment in segments {
            let native_face = faces.get(segment.face_index).ok_or("Native cylinder source out of range")?;
            let id = *reverse.get(&native_face.id()).ok_or("Native cylinder has no CAD-IR Face ID")?;
            let (index, source) = source_face(id).ok_or("Native cylinder source absent from CAD-IR")?;
            if graph.has_ambiguous_boundary(id){continue;}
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
            // A material-side flat-cap claim is not sufficient for ownership.
            // Resolve the exact terminal disk before publishing a blind hole.
            let mut bottom=None;
            if segment.kind==CylindricalKind::BoreWall&&segment.interior_clear {
                if segment.ends==[CylinderEnd::FlatCap;2]{
                    // A closed cavity is not an accessible flat blind hole.
                    segment.ends=[CylinderEnd::Unknown;2];
                }
                for end in 0..2 {
                    if segment.ends[end]!=CylinderEnd::FlatCap{continue;}
                    let cap=verified_bore_bottom(brep,graph,id,&segment,end,tolerance,&solid_faces);
                    if let Some(cap)=cap{
                        if segment.ends[1-end]!=CylinderEnd::FlatCap{
                            bottom=Some(cap);
                        }
                    }else{segment.ends[end]=CylinderEnd::Unknown;}
                }
                if let Some(cap)=bottom{flat_bottoms.insert(id,cap);}
            }
            let bottom_indices=bottom.map(|id|graph.face_index(id).ok_or("missing bore bottom index")).transpose()?;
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
                "bottom_face_id": bottom.map(|id|id.0),
                "interior_clear_sampled": segment.interior_clear,
                "scope": "independent OCCT wall and conservative bore end evidence"
            });
            records.push(SupportingEvidenceRecord {
                evidence_index: records.len(), family_record_index: family_counts[family_slot],
                family:family.into(), record, defining_face_indices:vec![index],
                constituent_face_indices:bottom_indices.into_iter().collect(), host_face_indices:Vec::new(),
                instance_face_group_indices:Vec::new(), defining_faces:vec![id],
                constituent_faces:bottom.into_iter().collect(), host_faces:Vec::new(), instance_face_groups:Vec::new(),
            });
            family_counts[family_slot] += 1;
            // Publish only a complete simple cone/cylinder combination with
            // independent CAD-IR shared-rim and cone-carrier confirmation.
            if let Some((end,cone))=simple_conical_combination(&segment) {
                let cone_face=faces.get(cone.face_index).ok_or("Native cone source out of range")?;
                let cone_id=*reverse.get(&cone_face.id()).ok_or("Native cone has no CAD-IR Face ID")?;
                let (cone_index,cone_source)=source_face(cone_id).ok_or("Missing CAD-IR cone source")?;
                if conical_identity_matches(brep,graph,id,cone_id,&segment,end,&cone,cone_source.tolerance,tolerance) {
                    let (family,slot,kind)=match cone.kind {
                        occt_hlr::ConicalEndKind::PointedBottom=>("native_conical_blind",0,"conical_blind"),
                        occt_hlr::ConicalEndKind::WideningEntry=>("native_countersink",1,"countersink"),
                    };
                    let total=(segment.length+cone.length)*scale;
                    let cone_depth=cone.length*scale;
                    let mouth_radius=if slot==1 {cone.far_radius} else {segment.radius};
                    let mouth_diameter=2.0*mouth_radius*scale;
                    let angle=cone.included_angle.to_degrees();
                    if [total,cone_depth,mouth_diameter,angle].iter().all(|v|v.is_finite()&&*v>0.0) {
                        records.push(SupportingEvidenceRecord {
                            evidence_index:records.len(),family_record_index:cone_counts[slot],family:family.into(),
                            record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":kind,
                                "diameter_mm":diameter,"axial_span_mm":total,"cylindrical_depth_mm":length,
                                "cone_depth_mm":cone_depth,"included_angle_deg":angle,"mouth_diameter_mm":mouth_diameter,
                                "cylinder_face_id":id.0,"cone_face_id":cone_id.0,
                                "opposite_end":end_label(segment.ends[1-end]),
                                "bottom_face_id":bottom.map(|id|id.0),
                                "scope":"simple cone/cylinder combination; sampled interior and entry clearance"}),
                            defining_face_indices:vec![index,cone_index],constituent_face_indices:bottom_indices.into_iter().collect(),
                            host_face_indices:Vec::new(),instance_face_group_indices:Vec::new(),
                            defining_faces:vec![id,cone_id],constituent_faces:bottom.into_iter().collect(),host_faces:Vec::new(),
                            instance_face_groups:Vec::new(),
                        });
                        cone_counts[slot]+=1;
                    }
                }
            }
            // Both cone ends can be present on one drilling: a widening mouth
            // and a pointed bottom. Verify both source carriers before publishing.
            if let Some((entry,tip))=dual_conical_combination(&segment) {
                let mouth=segment.cones[entry].unwrap();
                let bottom=segment.cones[tip].unwrap();
                let mut resolved=Vec::new();
                for (end,cone) in [(entry,mouth),(tip,bottom)] {
                    let Some(native)=faces.get(cone.face_index) else {continue;};
                    let Some(&cone_id)=reverse.get(&native.id()) else {continue;};
                    let Some((cone_index,source))=source_face(cone_id) else {continue;};
                    if cone_id!=id && conical_identity_matches(brep,graph,id,cone_id,&segment,end,&cone,source.tolerance,tolerance) {
                        resolved.push((cone_id,cone_index));
                    }
                }
                if resolved.len()==2 && resolved[0].0!=resolved[1].0 {
                    let total=(segment.length+mouth.length+bottom.length)*scale;
                    let mouth_diameter=2.0*mouth.far_radius*scale;
                    let mouth_depth=mouth.length*scale;
                    let bottom_depth=bottom.length*scale;
                    let axis=segment.axis.map(|v|if entry==0 {v}else{-v});
                    let entry_point=endpoint(&segment,entry);
                    let location=std::array::from_fn::<_,3,_>(|i|(entry_point[i]-axis[i]*mouth.length)*scale);
                    if [total,mouth_diameter,mouth_depth,bottom_depth].iter().all(|v|v.is_finite()&&*v>0.0)
                        && location.iter().all(|v|v.is_finite()) {
                        records.push(SupportingEvidenceRecord {
                            evidence_index:records.len(),family_record_index:cone_counts[2],
                            family:"native_countersunk_drill_blind".into(),
                            record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":"countersunk_drill_blind",
                                "diameter_mm":diameter,"axial_span_mm":total,"cylindrical_depth_mm":length,
                                "cone_depth_mm":mouth_depth,"included_angle_deg":mouth.included_angle.to_degrees(),
                                "mouth_diameter_mm":mouth_diameter,"bottom_depth_mm":bottom_depth,
                                "bottom_angle_deg":bottom.included_angle.to_degrees(),"axis":axis,"entry_mm":location,
                                "scope":"widening mouth and pointed bottom; sampled clearance; machining intent not inferred"}),
                            defining_face_indices:vec![index,resolved[0].1,resolved[1].1],
                            constituent_face_indices:Vec::new(),host_face_indices:Vec::new(),instance_face_group_indices:Vec::new(),
                            defining_faces:vec![id,resolved[0].0,resolved[1].0],constituent_faces:Vec::new(),
                            host_faces:Vec::new(),instance_face_groups:Vec::new(),
                        });
                        cone_counts[2]+=1;
                    }
                }
            }
            if segment.kind==CylindricalKind::BoreWall && segment.interior_clear {
                mapped.push(MappedBore { id, index, segment, tolerance });
            } else if segment.kind==CylindricalKind::ShaftWall {
                shafts.push(MappedBore { id,index,segment,tolerance });
            }
        }
        // A second pass only when an unclassified cylindrical face remains.
        // Complete bore/shaft evidence retains its existing stricter contract.
        if graph.source()==crate::topology::brep_aag::DihedralSource::Occt&&
            solid_faces.iter().any(|id|!seen.contains(id)&&graph.nodes().get(id).is_some_and(|n|
                n.surface==crate::topology::brep_aag::SurfaceKind::Cylinder)){
            let (count,partial)=occt_hlr::recognize_partial_bore_walls(&payload)?;
            if count!=faces.len(){return Err("Partial bore Face traversal mismatch".into());}
            for wall in partial{
                let native=faces.get(wall.face_index).ok_or("Partial bore source out of range")?;
                let id=*reverse.get(&native.id()).ok_or("Partial bore has no CAD-IR Face ID")?;
                if seen.contains(&id)||graph.has_ambiguous_boundary(id){continue;}
                let (index,source)=source_face(id).ok_or("Partial bore source missing")?;
                let SurfaceGeometry::Cylinder{origin,axis,radius}=&source.surface else{return Err("Partial bore carrier type mismatch".into());};
                let tol=source.tolerance.max(wall.tolerance).max(1e-7);
                let axis_norm=norm(axis.0);
                if !axis_norm.is_finite()||axis_norm<=1e-14||!tol.is_finite()||source.tolerance<0.||
                    (*radius-wall.radius).abs()>4.*tol{continue;}
                let axis=axis.0.map(|v|v/axis_norm);
                let d=sub(wall.center,origin.0);
                let off=sub(d,axis.map(|v|v*dot(d,axis)));
                if !parallel(axis,wall.axis)||norm(off)>4.*tol{continue;}
                let (diameter,span,tolerance)=(2.*wall.radius*scale,wall.axial_bounds_span*scale,tol*scale);
                let center=wall.center.map(|v|v*scale);
                if [diameter,span,tolerance].iter().any(|v|!v.is_finite()||*v<=0.)||
                    center.iter().any(|v|!v.is_finite()){continue;}
                records.push(SupportingEvidenceRecord{evidence_index:records.len(),family_record_index:records.len(),
                    family:"native_partial_bore_wall_candidate".into(),record:serde_json::json!({
                        "carrier_diameter_mm":diameter,"axial_bounds_span_mm":span,
                        "angular_bounds_span_rad":wall.angular_bounds_span,"axis":wall.axis,"center_mm":center,
                        "tolerance_mm":tolerance,"interior_trim_samples":wall.samples,"automation_eligible":false,
                        "scope":"sampled inward cylindrical wall; bounds are not full coverage, bore depth or end evidence"}),
                    defining_face_indices:vec![index],constituent_face_indices:Vec::new(),host_face_indices:Vec::new(),
                    instance_face_group_indices:Vec::new(),defining_faces:vec![id],constituent_faces:Vec::new(),
                    host_faces:Vec::new(),instance_face_groups:Vec::new()});
            }
        }
        // Never combine candidates from different OCCT solids or occurrences.
        for profile in assemble_profiles(&mapped,&annular_links(brep,graph,&mapped).into_iter()
            .filter(|(_,_,id)|solid_faces.contains(id)).collect::<Vec<_>>()) {
            let ids: Vec<_>=profile.order.iter().map(|&(i,_)|mapped[i].id).collect();
            let indices: Vec<_>=profile.order.iter().map(|&(i,_)|mapped[i].index).collect();
            let bottom=if profile.kind=="stepped_blind"{
                let Some(&(last,_))=profile.order.last()else{continue;};
                let Some(&cap)=flat_bottoms.get(&mapped[last].id)else{continue;};
                Some(cap)
            }else{None};
            let mut parts=profile.shoulders.clone();
            parts.extend(bottom);
            let Some(part_indices)=parts.iter().map(|id|graph.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
            let stages: Vec<_>=profile.order.iter().map(|&(i,entry)| {
                let b=&mapped[i];
                serde_json::json!({"diameter_mm":2.0*b.segment.radius*scale,
                    "length_mm":b.segment.length*scale,"entry_mm":endpoint(&b.segment,entry).map(|v|v*scale),
                    "face_id":b.id.0})
            }).collect();
            let span=profile.order.iter().map(|&(i,_)|mapped[i].segment.length*scale).sum::<f64>();
            let &(i,entry)=profile.order.first().expect("profile has stages");
            let axis=mapped[i].segment.axis.map(|v|if entry==0 {v} else {-v});
            if !span.is_finite() || span<=0.0 ||
                profile.order.iter().any(|&(i,end)|endpoint(&mapped[i].segment,end).iter().any(|v|!(v*scale).is_finite())) {
                continue;
            }
            let (family,slot)=if profile.counterbore {("native_counterbore",0)} else {("native_stepped_bore",1)};
            records.push(SupportingEvidenceRecord {
                evidence_index:records.len(), family_record_index:profile_counts[slot],
                family:family.into(),
                record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":profile.kind,
                    "diameter_mm":2.0*mapped[i].segment.radius*scale,"axial_span_mm":span,
                    "axis":axis,"stages":stages,"shoulder_face_ids":profile.shoulders.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "bottom_face_id":bottom.map(|id|id.0),
                    "scope":"topology-linked annular shoulders; sampled clearance"}),
                defining_face_indices:indices, constituent_face_indices:part_indices,
                host_face_indices:Vec::new(), instance_face_group_indices:Vec::new(),
                defining_faces:ids, constituent_faces:parts, host_faces:Vec::new(), instance_face_groups:Vec::new(),
            });
            profile_counts[slot]+=1;
        }
        let mut external_stages:Vec<_>=shafts.iter().map(|s|profile_cylinder(s,Side::External)).collect();
        let mut internal_stages:Vec<_>=mapped.iter().map(|s|profile_cylinder(s,Side::Internal)).collect();
        // External profiles are deliberately separate from inward bore chains.
        // A capped stepped exterior is a geometric description, not proof that
        // the complete solid was produced by turning.
        // Only solids containing a conical carrier need the additional native pass.
        if !shafts.is_empty() && brep.faces.iter().any(|f|solid_faces.contains(&f.id)&&matches!(&f.surface,SurfaceGeometry::Cone{..})) {
            let (cone_count,frusta)=occt_hlr::recognize_external_frusta(&payload)?;
            if cone_count!=faces.len() {return Err("Native frustum Face traversal mismatch".into());}
            let mut tapers=Vec::new();
            for cone in frusta {
                let Some(native)=faces.get(cone.face_index) else{continue;};
                let Some(&id)=reverse.get(&native.id()) else{continue;};
                let Some((index,source))=source_face(id) else{continue;};
                let Some(taper)=verify_external_frustum(brep,graph,id,index,source.tolerance,cone,&shafts,&solid_faces) else{continue;};
                if taper.shaft_ends.iter().any(Option::is_some) {
                    let support:Vec<_>=taper.shaft_ends.iter().flatten().map(|&(i,_)|shafts[i].id).collect();
                    let support_indices=taper.shaft_ends.iter().flatten().map(|&(i,_)|shafts[i].index).collect();
                    let a=2.0*taper.cone.radii[0]*scale;
                    let b=2.0*taper.cone.radii[1]*scale;
                    let length=taper.cone.length*scale;
                    let ratio=(a-b).abs()/length;
                    if [a,b,length,ratio].iter().all(|v|v.is_finite()&&*v>0.0) {
                        records.push(SupportingEvidenceRecord{
                            evidence_index:records.len(),family_record_index:taper_count,family:"native_external_taper".into(),
                            record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":"external_taper",
                                "diameter_mm":a.max(b),"small_diameter_mm":a.min(b),"axial_span_mm":length,
                                "taper_ratio":ratio,"taper_angle_deg":taper.cone.included_angle.to_degrees(),
                                "axis":taper.cone.axis,"scope":"exterior conical transition; chamfer or taper machining purpose not inferred"}),
                            defining_face_indices:vec![index],constituent_face_indices:Vec::new(),
                            host_face_indices:support_indices,instance_face_group_indices:Vec::new(),
                            defining_faces:vec![id],constituent_faces:Vec::new(),host_faces:support,instance_face_groups:Vec::new(),
                        });
                        taper_count+=1;
                    }
                }
                external_stages.push(Stage{face:id,side:Side::External,shape:Shape::Cone,
                    ends:[taper.cone.endpoint(0),taper.cone.endpoint(1)],radii:taper.cone.radii,
                    tolerance:taper.tolerance.max(taper.cone.tolerance),terminal:[Terminal::Unknown;2]});
                tapers.push(taper);
            }
            for (a,b) in v_groove_pairs(&tapers,&shafts) {
                let x=&tapers[a];let y=&tapers[b];
                let (xi,yi)=(x.large_end(),y.large_end());
                let Some((si,_))=x.shaft_ends[xi] else{continue;};
                let Some((ti,_))=y.shaft_ends[yi] else{continue;};
                let flank=(x.cone.radii[xi]+y.cone.radii[yi])*scale;
                let root=(x.cone.radii[1-xi]+y.cone.radii[1-yi])*scale;
                let length=(x.cone.length+y.cone.length)*scale;
                let depth=(flank-root)*0.5;
                if [flank,root,length,depth].iter().any(|v|!v.is_finite()||*v<=0.0){continue;}
                records.push(SupportingEvidenceRecord{
                    evidence_index:records.len(),family_record_index:v_groove_count,family:"native_v_annular_recess".into(),
                    record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":"v_annular_recess",
                        "diameter_mm":root,"axial_span_mm":length,"flank_diameter_mm":flank,"radial_depth_mm":depth,
                        "groove_angle_deg":v_groove_angle_deg(&x.cone,&y.cone),
                        "scope":"two full conical flanks sharing one root rim; sampled material-side evidence"}),
                    defining_face_indices:vec![x.index,y.index],constituent_face_indices:Vec::new(),
                    host_face_indices:vec![shafts[si].index,shafts[ti].index],instance_face_group_indices:Vec::new(),
                    defining_faces:vec![x.id,y.id],constituent_faces:Vec::new(),host_faces:vec![shafts[si].id,shafts[ti].id],instance_face_groups:Vec::new(),
                });
                v_groove_count+=1;
            }
        }
        if (!shafts.is_empty()||!mapped.is_empty()) && brep.faces.iter().any(|f|solid_faces.contains(&f.id)&&matches!(&f.surface,SurfaceGeometry::Torus{..})){
            let (count,rounds)=occt_hlr::recognize_round_recesses(&payload)?;
            if count!=faces.len(){return Err("Native round recess Face traversal mismatch".into());}
            for groove in rounds{
                let Some(native)=faces.get(groove.face_index)else{continue;};
                let Some(&id)=reverse.get(&native.id())else{continue;};
                let Some((index,source))=source_face(id)else{continue;};
                let (walls,slot,family,kind)=match groove.side{
                    occt_hlr::RoundRecessSide::External=>(&shafts,0,"native_round_annular_recess","round_annular_recess"),
                    occt_hlr::RoundRecessSide::Internal=>(&mapped,1,"native_internal_round_recess","internal_round_recess"),
                };
                let Some(hosts)=verify_round_recess(brep,graph,id,index,source.tolerance,&groove,walls,&solid_faces)else{continue;};
                let diameter=2.0*groove.root_radius*scale;
                let flank=2.0*groove.flank_radius*scale;
                let width=groove.width*scale;
                let depth=groove.depth()*scale;
                let radius=groove.minor_radius*scale;
                if [diameter,flank,width,depth,radius].iter().any(|v|!v.is_finite()||*v<=0.0){continue;}
                records.push(SupportingEvidenceRecord{
                    evidence_index:records.len(),family_record_index:round_groove_counts[slot],family:family.into(),
                    record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":kind,
                        "diameter_mm":diameter,"axial_span_mm":width,"flank_diameter_mm":flank,
                        "radial_depth_mm":depth,"groove_radius_mm":radius,"axis":groove.axis,
                        "material_side":if slot==0 {"external"}else{"internal"},
                        "scope":"symmetric concave torus trim with two full shared cylindrical rims; sampled material-side evidence; access and machining intent not inferred"}),
                    defining_face_indices:vec![index],constituent_face_indices:Vec::new(),
                    host_face_indices:hosts.iter().map(|&i|walls[i].index).collect(),instance_face_group_indices:Vec::new(),
                    defining_faces:vec![id],constituent_faces:Vec::new(),host_faces:hosts.iter().map(|&i|walls[i].id).collect(),instance_face_groups:Vec::new(),
                });
                let stage=Stage{face:id,side:if slot==0{Side::External}else{Side::Internal},
                    shape:Shape::Round{root:groove.root_radius,minor:groove.minor_radius},
                    ends:[groove.endpoint(0),groove.endpoint(1)],radii:[groove.flank_radius;2],
                    tolerance:source.tolerance.max(groove.tolerance).max(1.0e-7),terminal:[Terminal::Unknown;2]};
                if slot==0{external_stages.push(stage);}else{internal_stages.push(stage);}
                round_groove_counts[slot]+=1;
            }
        }
        let links=annular_links(brep,graph,&shafts).into_iter()
            .filter(|(_,_,id)|solid_faces.contains(id)).collect::<Vec<_>>();
        let caps=shaft_caps(brep,graph,&shafts,&solid_faces);
        for (&(i,end),ids) in &caps{
            if ids.len()==1&&i<shafts.len()&&end<2{external_stages[i].terminal[end]=Terminal::Disk(ids[0]);}
        }
        let inner_links=annular_links(brep,graph,&mapped).into_iter()
            .filter(|(_,_,id)|solid_faces.contains(id)).collect::<Vec<_>>();
        for (slot,stages,connections) in [(0,&external_stages,&links),(1,&internal_stages,&inner_links)]{
            for profile in revolved_profile::assemble(brep,graph,stages,connections){
                if let Some(record)=mixed_profile_record(graph,stages,&profile,&flat_bottoms,scale,records.len(),mixed_profile_counts[slot]){
                    records.push(record);mixed_profile_counts[slot]+=1;
                }
            }
        }
        for profile in assemble_shafts(&shafts,&links,&caps) {
            let (i,entry)=profile.order[0];
            let axis=shafts[i].segment.axis.map(|v|if entry==0 {v}else{-v});
            let span=profile.order.iter().map(|&(i,_)|shafts[i].segment.length*scale).sum::<f64>();
            if !span.is_finite() || span<=0.0 ||
                profile.order.iter().any(|&(i,e)|endpoint(&shafts[i].segment,e).iter().any(|v|!(v*scale).is_finite())) {continue;}
            let stages:Vec<_>=profile.order.iter().map(|&(i,e)|{
                let s=&shafts[i];
                serde_json::json!({"diameter_mm":2.0*s.segment.radius*scale,
                    "length_mm":s.segment.length*scale,"entry_mm":endpoint(&s.segment,e).map(|v|v*scale),"face_id":s.id.0})
            }).collect();
            let ids:Vec<_>=profile.order.iter().map(|&(i,_)|shafts[i].id).collect();
            let indices:Vec<_>=profile.order.iter().map(|&(i,_)|shafts[i].index).collect();
            let mut support=profile.shoulders.clone();
            support.extend(profile.caps);
            let support_indices=support.iter().filter_map(|id|graph.face_index(*id)).collect();
            records.push(SupportingEvidenceRecord{
                evidence_index:records.len(),family_record_index:shaft_count,family:"native_stepped_shaft".into(),
                record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":"stepped_shaft",
                    "diameter_mm":profile.order.iter().map(|&(i,_)|2.0*shafts[i].segment.radius*scale).fold(0.0_f64,f64::max),
                    "axial_span_mm":span,"axis":axis,"stages":stages,
                    "shoulder_face_ids":profile.shoulders.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "cap_face_ids":profile.caps.map(|id|id.0),
                    "scope":"capped external cylindrical profile; manufacturing intent and internal solidity not inferred"}),
                defining_face_indices:indices,constituent_face_indices:support_indices,
                host_face_indices:Vec::new(),instance_face_group_indices:Vec::new(),
                defining_faces:ids,constituent_faces:support,host_faces:Vec::new(),instance_face_groups:Vec::new(),
            });
            shaft_count+=1;
            // A local reduced-diameter ring with matching flanks is a groove-like
            // geometric recess, not a proof of retaining-ring or tool intent.
            for j in groove_positions(&shafts,&profile) {
                let a=&shafts[profile.order[j-1].0];
                let g=&shafts[profile.order[j].0];
                let b=&shafts[profile.order[j+1].0];
                let shoulder_ids=vec![profile.shoulders[j-1],profile.shoulders[j]];
                let shoulder_indices=shoulder_ids.iter().filter_map(|id|graph.face_index(*id)).collect();
                let radial_depth=((a.segment.radius+b.segment.radius)*0.5-g.segment.radius)*scale;
                if !radial_depth.is_finite()||radial_depth<=0.0 {continue;}
                records.push(SupportingEvidenceRecord{
                    evidence_index:records.len(),family_record_index:groove_count,family:"native_annular_recess".into(),
                    record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":"annular_recess",
                        "diameter_mm":2.0*g.segment.radius*scale,"axial_span_mm":g.segment.length*scale,
                        "flank_diameter_mm":(a.segment.radius+b.segment.radius)*scale,
                        "radial_depth_mm":radial_depth,"axis":axis,
                        "scope":"rectangular annular recess geometry; function not inferred"}),
                    defining_face_indices:vec![g.index],constituent_face_indices:shoulder_indices,
                    host_face_indices:vec![a.index,b.index],instance_face_group_indices:Vec::new(),
                    defining_faces:vec![g.id],constituent_faces:shoulder_ids,host_faces:vec![a.id,b.id],instance_face_groups:Vec::new(),
                });
                groove_count+=1;
            }
        }
    }
    Ok(records)
}

fn profile_cylinder(s:&MappedBore,side:Side)->Stage{
    let terminal=std::array::from_fn(|i|{
        if side==Side::External||s.segment.cones[i].is_some(){return Terminal::Unknown;}
        match s.segment.ends[i]{
            CylinderEnd::Open=>Terminal::Open,CylinderEnd::FlatCap=>Terminal::FlatBottom,CylinderEnd::Unknown=>Terminal::Unknown,
        }
    });
    Stage{face:s.id,side,shape:Shape::Cylinder,ends:[endpoint(&s.segment,0),endpoint(&s.segment,1)],
        radii:[s.segment.radius;2],tolerance:s.tolerance,terminal}
}
fn mixed_profile_record(graph:&BrepAag,stages:&[Stage],p:&revolved_profile::Profile,flat_bottoms:&HashMap<TopologyId,TopologyId>,scale:f64,
    evidence_index:usize,family_record_index:usize)->Option<SupportingEvidenceRecord>{
    let side=stages[p.order.first()?.0].side;
    let mut ids=Vec::new();let mut rows=Vec::new();
    for &(i,e) in &p.order{
        let s=stages.get(i)?;
        let entry=s.ends[e].map(|v|v*scale);let exit=s.ends[1-e].map(|v|v*scale);
        let diameter=[2.0*s.radii[e]*scale,2.0*s.radii[1-e]*scale];
        let length=norm(sub(s.ends[e],s.ends[1-e]))*scale;
        if entry.iter().chain(exit.iter()).any(|v|!v.is_finite())||
            diameter.iter().chain([length].iter()).any(|v|!v.is_finite()||*v<=0.0){return None;}
        let (kind,root,minor)=match s.shape{
            Shape::Cylinder=>("cylinder",None,None),Shape::Cone=>("cone",None,None),
            Shape::Round{root,minor}=>("round_recess",Some(2.0*root*scale),Some(minor*scale)),
        };
        if root.into_iter().chain(minor).any(|v|!v.is_finite()||v<=0.0){return None;}
        ids.push(s.face);rows.push(serde_json::json!({"kind":kind,"face_id":s.face.0,
            "entry_mm":entry,"exit_mm":exit,"diameter_mm":diameter[0],"exit_diameter_mm":diameter[1],
            "length_mm":length,"root_diameter_mm":root,"groove_radius_mm":minor}));
    }
    let shoulders:Vec<_>=p.joints.iter().filter_map(|j|match j{Joint::Shoulder(id)=>Some(*id),_=>None}).collect();
    let caps:Vec<_>=p.terminals.iter().filter_map(|t|match t{Terminal::Disk(id)=>Some(*id),_=>None}).collect();
    let bottom=if side==Side::Internal&&p.terminals[1]==Terminal::FlatBottom{
        let &(last,_)=p.order.last()?;
        Some(*flat_bottoms.get(&stages.get(last)?.face)?)
    }else{None};
    let mut parts=shoulders.clone();parts.extend(caps.iter().copied());parts.extend(bottom);
    let distinct:HashSet<_>=ids.iter().chain(&parts).copied().collect();
    if distinct.len()!=ids.len()+parts.len(){return None;}
    let indices=ids.iter().map(|id|graph.face_index(*id)).collect::<Option<Vec<_>>>()?;
    let part_indices=parts.iter().map(|id|graph.face_index(*id)).collect::<Option<Vec<_>>>()?;
    let labels=p.terminals.map(|t|match t{Terminal::Disk(_)=>"disk",Terminal::Open=>"open",
        Terminal::FlatBottom=>"flat_bottom",Terminal::Unknown=>"unknown"});
    let range=p.diameter_range.map(|v|v*scale);let span=p.length*scale;
    if range.iter().chain([span].iter()).any(|v|!v.is_finite()||*v<=0.0){return None;}
    let family=if side==Side::External{"native_mixed_external_profile"}else{"native_mixed_internal_profile"};
    Some(SupportingEvidenceRecord{evidence_index,family_record_index,family:family.into(),
        record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":if side==Side::External{"mixed_external_profile"}else{"mixed_internal_profile"},
            "diameter_mm":range[1],"small_diameter_mm":range[0],"axial_span_mm":span,"axis":p.axis,
            "stages":rows,"end_conditions":labels,"shoulder_face_ids":shoulders.iter().map(|id|id.0).collect::<Vec<_>>(),
            "cap_face_ids":caps.iter().map(|id|id.0).collect::<Vec<_>>(),
            "bottom_face_id":bottom.map(|id|id.0),
            "joints":p.joints.iter().map(|j|match j{Joint::Rim(id)=>serde_json::json!({"kind":"rim","edge_id":id.0}),
                Joint::Shoulder(id)=>serde_json::json!({"kind":"shoulder","face_id":id.0})}).collect::<Vec<_>>(),
            "scope":"verified axial chain of native material-side stages; not whole-solid rotational symmetry or machining intent"}),
        defining_face_indices:indices,constituent_face_indices:part_indices,host_face_indices:Vec::new(),instance_face_group_indices:Vec::new(),
        defining_faces:ids,constituent_faces:parts,host_faces:Vec::new(),instance_face_groups:Vec::new()})
}
fn simple_conical_combination(s:&CylindricalSegment)->Option<(usize,occt_hlr::ConicalEnd)> {
    if s.kind!=CylindricalKind::BoreWall || !s.interior_clear {return None;}
    let (end,cone)=match s.cones {
        [Some(c),None]=>(0,c),[None,Some(c)]=>(1,c),_=>return None,
    };
    match (cone.kind,s.ends[1-end]) {
        (occt_hlr::ConicalEndKind::PointedBottom,CylinderEnd::Open)|
        (occt_hlr::ConicalEndKind::WideningEntry,CylinderEnd::Open|CylinderEnd::FlatCap)=>Some((end,cone)),
        _=>None,
    }
}

fn dual_conical_combination(s:&CylindricalSegment)->Option<(usize,usize)> {
    use occt_hlr::ConicalEndKind::*;
    if s.kind!=CylindricalKind::BoreWall || !s.interior_clear || s.ends!=[CylinderEnd::Unknown;2] {return None;}
    let [Some(a),Some(b)]=s.cones else {return None;};
    if a.face_index==b.face_index {return None;}
    match (a.kind,b.kind) {
        (WideningEntry,PointedBottom)=>Some((0,1)),
        (PointedBottom,WideningEntry)=>Some((1,0)),
        _=>None,
    }
}

// Validate the native cone's dimensions against its declared end role.
fn conical_dimensions_match(radius:f64,cone:&occt_hlr::ConicalEnd,tol:f64)->bool{
    if !radius.is_finite()||radius<=0.0||!tol.is_finite()||tol<=0.0||
        !cone.length.is_finite()||cone.length<=tol||
        !cone.far_radius.is_finite()||cone.far_radius<0.0||
        !cone.included_angle.is_finite()||cone.included_angle<=0.0||
        cone.included_angle>=std::f64::consts::PI{return false;}
    let rise=match cone.kind{
        occt_hlr::ConicalEndKind::PointedBottom if cone.far_radius<=tol=>radius-cone.far_radius,
        occt_hlr::ConicalEndKind::WideningEntry=>cone.far_radius-radius,
        _=>return false,
    };
    let expected=cone.length*(cone.included_angle*0.5).tan();
    rise.is_finite()&&rise>tol&&expected.is_finite()&&(rise-expected).abs()<=tol
}

fn conical_identity_matches(brep:&BRepTopology,graph:&BrepAag,cylinder:TopologyId,cone_id:TopologyId,
    s:&CylindricalSegment,end:usize,cone:&occt_hlr::ConicalEnd,cone_tol:f64,tol:f64)->bool {
    if end>1 || cylinder==cone_id || !cone_tol.is_finite()||cone_tol<0.0 || !tol.is_finite() || tol<=0.0 {return false;}
    let tol=tol.max(cone_tol)*4.0;
    if !tol.is_finite()||tol>=s.radius*0.02||!conical_dimensions_match(s.radius,cone,tol){return false;}
    let Some(face)=graph.face(brep,cone_id) else{return false;};
    let SurfaceGeometry::Cone{origin,axis,semi_angle,..}=&face.surface else{return false;};
    if !semi_angle.is_finite()||!cone.included_angle.is_finite()||
        cone.included_angle<=0.0||cone.included_angle>=std::f64::consts::PI||
        (semi_angle.abs()*2.0-cone.included_angle).abs()>1.0e-6||
        !parallel(axis.0,s.axis)||origin.0.iter().any(|v|!v.is_finite()){return false;}
    let center=endpoint(s,end);
    let delta=sub(origin.0,center);
    let axial=dot(delta,s.axis);
    let radial=std::array::from_fn(|i|delta[i]-axial*s.axis[i]);
    if norm(radial)>tol{return false;}
    if graph.has_ambiguous_boundary(cylinder)||graph.has_ambiguous_boundary(cone_id){return false;}
    let shared=graph.shared_edges(cylinder,cone_id);
    if shared.len()!=1{return false;}
    if !graph.edges().get(&shared[0]).is_some_and(|e|e.topology==EdgeTopology::Manifold){return false;}
    let Some(edge)=graph.edge(brep,shared[0]) else{return false;};
    let CurveGeometry::Circle{center:rim,axis:rim_axis,radius, ..}=&edge.curve else{return false;};
    edge.is_closed&&edge.tolerance.is_finite()&&edge.tolerance>=0.0&&edge.tolerance<=tol&&
        edge.range.start.is_finite()&&edge.range.end.is_finite()&&
        ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()<=1.0e-6&&
        radius.is_finite()&&(*radius-s.radius).abs()<=tol&&parallel(rim_axis.0,s.axis)&&
        norm(sub(rim.0,center))<=tol
}

fn verify_round_recess(brep:&BRepTopology,graph:&BrepAag,id:TopologyId,index:usize,source_tol:f64,
    groove:&occt_hlr::RoundRecess,shafts:&[MappedBore],solid_faces:&HashSet<TopologyId>)->Option<[usize;2]>{
    if !source_tol.is_finite()||source_tol<0.0||!solid_faces.contains(&id){return None;}
    let tol=source_tol.max(groove.tolerance)*4.0;
    if !tol.is_finite()||tol>=groove.root_radius.min(groove.flank_radius).min(groove.width).min(groove.depth())*0.02{return None;}
    let expected=match groove.side{
        occt_hlr::RoundRecessSide::External=>CylindricalKind::ShaftWall,
        occt_hlr::RoundRecessSide::Internal=>CylindricalKind::BoreWall,
    };
    let face=brep.faces.get(index)?;
    if face.id!=id{return None;}
    let SurfaceGeometry::Torus{center,axis,major_radius,minor_radius}=&face.surface else{return None;};
    if !major_radius.is_finite()||!minor_radius.is_finite()||
        (*major_radius-groove.major_radius).abs()>tol||(*minor_radius-groove.minor_radius).abs()>tol||
        !parallel(axis.0,groove.axis)||center.0.iter().any(|v|!v.is_finite())||
        norm(sub(center.0,groove.center))>tol{return None;}
    let mut hosts=[None;2];let mut seams=0;
    for &edge_id in graph.face_edges(id){
        let inc=graph.edges().get(&edge_id)?;
        let edge=graph.edge(brep,edge_id)?;
        if inc.topology==EdgeTopology::Seam{
            // A torus seam is normally a meridian circle, not an axial rim.
            // It must not be mistaken for an unshared groove boundary.
            seams+=1;
            if seams>1{return None;}
            if let CurveGeometry::Circle{axis,..}=&edge.curve{
                if parallel(axis.0,groove.axis){return None;}
            }else{return None;}
            continue;
        }
        if inc.topology!=EdgeTopology::Manifold{return None;}
        let CurveGeometry::Circle{center,axis,radius, ..}=&edge.curve else{return None;};
        if !edge.is_closed||!edge.tolerance.is_finite()||edge.tolerance<0.0||edge.tolerance>tol||
            !edge.range.start.is_finite()||!edge.range.end.is_finite()||
            ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()>1.0e-6||
            !radius.is_finite()||(*radius-groove.flank_radius).abs()>tol||
            !parallel(axis.0,groove.axis)||center.0.iter().any(|v|!v.is_finite()){return None;}
        let ends:Vec<_>=(0..2).filter(|&e|norm(sub(center.0,groove.endpoint(e)))<=tol).collect();
        if ends.len()!=1{return None;}
        let e=ends[0];let other=*inc.faces.iter().find(|&&f|f!=id)?;
        if !solid_faces.contains(&other)||hosts[e].is_some(){return None;}
        let (i,s)=shafts.iter().enumerate().find(|(_,s)|s.id==other)?;
        let t=tol.max(s.tolerance*4.0);
        if !t.is_finite()||t>=s.segment.radius.min(s.segment.length)*0.02||
            s.segment.kind!=expected||(expected==CylindricalKind::BoreWall&&!s.segment.interior_clear)||
            !parallel(s.segment.axis,groove.axis)||
            (s.segment.radius-groove.flank_radius).abs()>t{return None;}
        let outward=groove.axis.map(|v|if e==0{-v}else{v});
        let matching:Vec<_>=(0..2).filter(|&j|{
            let shaft_out=s.segment.axis.map(|v|if j==0{-v}else{v});
            norm(sub(endpoint(&s.segment,j),groove.endpoint(e)))<=t&&dot(outward,shaft_out)< -1.0+1.0e-8
        }).collect();
        if matching.len()!=1{return None;}
        hosts[e]=Some(i);
    }
    let a=hosts[0]?;let b=hosts[1]?;
    if a==b{return None;}
    Some([a,b])
}

struct VerifiedFrustum {
    id:TopologyId,
    index:usize,
    cone:occt_hlr::ExternalFrustum,
    rims:[TopologyId;2],
    neighbors:[TopologyId;2],
    shaft_ends:[Option<(usize,usize)>;2],
    tolerance:f64,
}
impl VerifiedFrustum {
    fn large_end(&self)->usize {if self.cone.radii[1]>self.cone.radii[0] {1} else {0}}
}
fn verify_external_frustum(brep:&BRepTopology,graph:&BrepAag,id:TopologyId,index:usize,source_tol:f64,
    cone:occt_hlr::ExternalFrustum,shafts:&[MappedBore],solid_faces:&HashSet<TopologyId>)->Option<VerifiedFrustum>{
    if !source_tol.is_finite()||source_tol<0.0{return None;}
    let tol=source_tol.max(cone.tolerance)*4.0;
    if !tol.is_finite()||tol>=cone.radii[0].min(cone.radii[1]).min(cone.length)*0.02{return None;}
    let face=brep.faces.get(index)?;
    if face.id!=id{return None;}
    let SurfaceGeometry::Cone{origin,axis,semi_angle,..}=&face.surface else{return None;};
    if !semi_angle.is_finite()||(semi_angle.abs()*2.0-cone.included_angle).abs()>1.0e-6||
        !parallel(axis.0,cone.axis)||origin.0.iter().any(|v|!v.is_finite()){return None;}
    let offset=sub(origin.0,cone.start);
    let axial=dot(offset,cone.axis);
    let radial=std::array::from_fn(|i|offset[i]-axial*cone.axis[i]);
    if norm(radial)>tol{return None;}
    let mut rims=[None;2];
    let mut neighbors=[None;2];
    let mut seam_count=0;
    for &edge_id in graph.face_edges(id){
        let inc=graph.edges().get(&edge_id)?;
        let edge=graph.edge(brep,edge_id)?;
        // A seam belongs to only one distinct face. Other boundary edges must
        // be the two exact full circular rims, each with a single neighbor.
        if inc.topology==EdgeTopology::Seam{
            seam_count+=1;
            if seam_count>1 || matches!(&edge.curve,CurveGeometry::Circle{..}) {return None;}
            continue;
        }
        if inc.topology!=EdgeTopology::Manifold{return None;}
        let CurveGeometry::Circle{center,axis,radius, ..}=&edge.curve else{return None;};
        if !edge.is_closed||!edge.tolerance.is_finite()||edge.tolerance<0.0||edge.tolerance>tol||
            !edge.range.start.is_finite()||!edge.range.end.is_finite()||
            ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()>1.0e-6||
            !radius.is_finite()||!parallel(axis.0,cone.axis)||center.0.iter().any(|v|!v.is_finite()){return None;}
        let candidates:Vec<_>=(0..2).filter(|&e|(*radius-cone.radii[e]).abs()<=tol&&
            norm(sub(center.0,cone.endpoint(e)))<=tol).collect();
        if candidates.len()!=1{return None;}
        let e=candidates[0];
        let neighbor=*inc.faces.iter().find(|&&f|f!=id)?;
        if !solid_faces.contains(&neighbor)||rims[e].is_some(){return None;}
        rims[e]=Some(edge.id);neighbors[e]=Some(neighbor);
    }
    let rims=[rims[0]?,rims[1]?];
    let neighbors=[neighbors[0]?,neighbors[1]?];
    if rims[0]==rims[1]||neighbors[0]==neighbors[1]{return None;}
    let mut shaft_ends=[None;2];
    for e in 0..2 {
        if let Some((i,s))=shafts.iter().enumerate().find(|(_,s)|s.id==neighbors[e]) {
            let t=tol.max(s.tolerance*4.0);
            if !t.is_finite()||t>=s.segment.radius.min(s.segment.length)*0.02||
                s.segment.kind!=CylindricalKind::ShaftWall||!parallel(s.segment.axis,cone.axis)||
                (s.segment.radius-cone.radii[e]).abs()>t{return None;}
            let cone_out=cone.axis.map(|v|if e==0{-v}else{v});
            let ends:Vec<_>=(0..2).filter(|&j|{
                let shaft_out=s.segment.axis.map(|v|if j==0{-v}else{v});
                norm(sub(endpoint(&s.segment,j),cone.endpoint(e)))<=t&&dot(cone_out,shaft_out)< -1.0+1.0e-8
            }).collect();
            if ends.len()!=1{return None;}
            shaft_ends[e]=Some((i,ends[0]));
        }
    }
    Some(VerifiedFrustum{id,index,cone,rims,neighbors,shaft_ends,tolerance:tol})
}

fn v_groove_angle_deg(a:&occt_hlr::ExternalFrustum,b:&occt_hlr::ExternalFrustum)->f64 {
    180.0-(a.included_angle+b.included_angle).to_degrees()*0.5
}

fn v_groove_pairs(tapers:&[VerifiedFrustum],shafts:&[MappedBore])->Vec<(usize,usize)>{
    let by_id:HashMap<_,_>=tapers.iter().enumerate().map(|(i,t)|(t.id,i)).collect();
    let mut out=Vec::new();
    for (i,a) in tapers.iter().enumerate(){
        let ae=a.large_end();let ar=1-ae;
        let Some(&j)=by_id.get(&a.neighbors[ar]) else{continue;};
        if j<=i{continue;}
        let b=&tapers[j];let be=b.large_end();let br=1-be;
        let (Some((si,_)),Some((ti,_)))=(a.shaft_ends[ae],b.shaft_ends[be]) else{continue;};
        if si==ti||si>=shafts.len()||ti>=shafts.len()||b.neighbors[br]!=a.id||
            shafts[si].segment.kind!=CylindricalKind::ShaftWall||shafts[ti].segment.kind!=CylindricalKind::ShaftWall||
            !v_groove_angle_deg(&a.cone,&b.cone).is_finite()||
            a.rims[ar]!=b.rims[br]||a.shaft_ends[ar].is_some()||b.shaft_ends[br].is_some(){continue;}
        let tol=a.tolerance.max(b.tolerance).max(shafts[si].tolerance*4.0).max(shafts[ti].tolerance*4.0);
        let x=a.cone.axis.map(|v|if ar==0{-v}else{v});
        let y=b.cone.axis.map(|v|if br==0{-v}else{v});
        if !tol.is_finite()||tol>=a.cone.radii[ar].min(b.cone.radii[br])*0.02||
            (a.cone.radii[ar]-b.cone.radii[br]).abs()>tol||
            (a.cone.radii[ae]-b.cone.radii[be]).abs()>tol||
            norm(sub(a.cone.endpoint(ar),b.cone.endpoint(br)))>tol||
            dot(x,y)>-1.0+1.0e-8{continue;}
        out.push((i,j));
    }
    out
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

/// Kernel-neutral cylindrical evidence for formats imported through cad-IR.
///
/// OCCT-backed evidence samples the solid's material side. That input is
/// unavailable on STEP-free paths, so this producer publishes only the
/// analytic carrier and the axial span provable from coaxial circular
/// boundaries. End conditions stay unresolved: no blind/through claim is made
/// without native clearance evidence. Family (bore vs shaft) follows the
/// source face orientation against the outward radial parameterisation.
pub fn neutral_cylindrical_evidence(
    brep: &BRepTopology,
    graph: &BrepAag,
    scale: f64,
) -> Result<Vec<SupportingEvidenceRecord>, String> {
    if !scale.is_finite() || scale <= 0.0 {
        return Err("Neutral machining requires known units".into());
    }
    let mut records: Vec<SupportingEvidenceRecord> = Vec::new();
    for face in &brep.faces {
        let SurfaceGeometry::Cylinder { origin, axis, radius } = &face.surface else { continue };
        let Some(index) = graph.face_index(face.id) else { continue };
        if graph.has_ambiguous_boundary(face.id) { continue; }
        if !face.tolerance.is_finite() || face.tolerance < 0.0 { continue; }
        let axis_unit = norm(axis.0);
        if !axis_unit.is_finite() || (axis_unit - 1.0).abs() > 1.0e-8 { continue; }
        let mut axial_positions = Vec::new();
        for edge_id in graph.face_edges(face.id) {
            let Some(edge) = brep.edges.iter().find(|item| item.id == *edge_id) else { continue };
            let CurveGeometry::Circle { center, axis: circle_axis, .. } = &edge.curve else { continue };
            if !parallel(axis.0, circle_axis.0) { continue; }
            let position = dot(center.0, axis.0);
            if position.is_finite() { axial_positions.push(position); }
        }
        if axial_positions.len() < 2 { continue; }
        let minimum = axial_positions.iter().copied().fold(f64::INFINITY, f64::min);
        let maximum = axial_positions.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let diameter = 2.0 * radius * scale;
        let axial_span = (maximum - minimum) * scale;
        let tolerance_mm = face.tolerance.max(1.0e-7) * scale;
        if !diameter.is_finite() || diameter <= 0.0
            || !axial_span.is_finite() || axial_span <= 1.0e-9
            || !tolerance_mm.is_finite() || tolerance_mm <= 0.0 { continue; }
        // The cylinder's parametric normal points radially outward. A Reversed
        // face turns it toward the axis: the material-side normal of a bore
        // wall. A Forward face is an external shaft wall.
        let family = if face.orientation == Orientation::Reversed {
            "native_bore_wall"
        } else {
            "native_shaft_wall"
        };
        let center: [f64; 3] = std::array::from_fn(|i| origin.0[i] * scale);
        let record = serde_json::json!({
            "backend": "cad-IR-neutral",
            "diameter_mm": diameter,
            "axial_span_mm": axial_span,
            "axis": axis.0,
            "center_mm": center,
            "tolerance_mm": tolerance_mm,
            "end_conditions": ["unknown", "unknown"],
            "bore_kind": "unresolved",
            "scope": "kernel-neutral analytic carrier; no OCCT native clearance evidence"
        });
        records.push(SupportingEvidenceRecord {
            evidence_index: records.len(),
            family_record_index: records.iter().filter(|item| item.family == family).count(),
            family: family.into(),
            record,
            defining_face_indices: vec![index],
            constituent_face_indices: Vec::new(),
            host_face_indices: Vec::new(),
            instance_face_group_indices: Vec::new(),
            defining_faces: vec![face.id],
            constituent_faces: Vec::new(),
            host_faces: Vec::new(),
            instance_face_groups: Vec::new(),
        });
    }
    Ok(records)
}

// One link must be supported by a real planar annulus, with two full circular
// rims shared by the two distinct bore walls. Spatial proximity is insufficient.
#[cfg(test)]
fn stepped_profiles(brep:&BRepTopology,bores:&[MappedBore])->Vec<BoreProfile> {
    let Ok(graph)=BrepAag::index(brep)else{return Vec::new();};
    assemble_profiles(bores,&annular_links(brep,&graph,bores))
}

type ProfileEnd=(usize,usize);
type ProfileLink=(ProfileEnd,ProfileEnd,TopologyId);

fn annular_links(brep:&BRepTopology,graph:&BrepAag,bores:&[MappedBore])->Vec<ProfileLink> {
    let by_id:HashMap<_,_>=bores.iter().enumerate().map(|(i,b)|(b.id,i)).collect();
    let mut links=Vec::new();
    for face in &brep.faces {
        if graph.has_ambiguous_boundary(face.id){continue;}
        let SurfaceGeometry::Plane {origin,normal}=&face.surface else {continue};
        if face.wires.len()!=2 || face.wires[0]==face.wires[1] || face.wire_roles.len()!=2 ||
            !face.tolerance.is_finite() || face.tolerance<0.0 ||
            origin.0.iter().chain(normal.0.iter()).any(|v|!v.is_finite()) {continue;}
        let outer=match (&face.wire_roles[0],&face.wire_roles[1]) {
            (WireRole::Outer,WireRole::Inner)=>0,
            (WireRole::Inner,WireRole::Outer)=>1,
            _=>continue,
        };
        let rim=|wire_id:TopologyId|->Option<(usize,usize)> {
            let wire=graph.wire(brep,wire_id)?;
            if !wire.is_closed || wire.edges.len()!=1 {return None;}
            let edge=graph.edge(brep,wire.edges[0])?;
            let CurveGeometry::Circle {center,axis,radius,..}=&edge.curve else {return None;};
            if !edge.is_closed || !edge.tolerance.is_finite() || edge.tolerance<0.0
                || !radius.is_finite() || *radius<=0.0 || !parallel(axis.0,normal.0)
                || !edge.range.start.is_finite() || !edge.range.end.is_finite()
                || center.0.iter().any(|v|!v.is_finite()) {return None;}
            let adjacent=graph.edge_faces(edge.id);
            if graph.edges().get(&edge.id)?.topology!=EdgeTopology::Manifold||adjacent.len()!=2 || !adjacent.contains(&face.id) {return None;}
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
            let valid:Vec<_>=(0..2).filter(|&end|b.segment.ends[end]==CylinderEnd::Unknown && b.segment.cones[end].is_none() &&
                norm(sub(endpoint(&b.segment,end),center.0))<=tol).collect();
            if valid.len()!=1 {return None;}
            Some((i,valid[0]))
        };
        let (Some(a),Some(b))=(rim(face.wires[0]),rim(face.wires[1])) else {continue;};
        if a.0==b.0 {continue;}
        let x=&bores[a.0]; let y=&bores[b.0];
        if x.segment.kind!=y.segment.kind || !parallel(x.segment.axis,y.segment.axis) {continue;}
        let tol=x.tolerance.max(y.tolerance).max(face.tolerance)*4.0;
        let ax=x.segment.axis.map(|v|if a.1==0 {-v}else{v});
        let ay=y.segment.axis.map(|v|if b.1==0 {-v}else{v});
        let (r_outer,r_inner)=if outer==0 {(x.segment.radius,y.segment.radius)} else {(y.segment.radius,x.segment.radius)};
        if !tol.is_finite() || tol>=r_inner*0.02 || dot(ax,ay)>-1.0+1.0e-8 ||
            norm(sub(endpoint(&x.segment,a.1),endpoint(&y.segment,b.1)))>tol ||
            r_outer-r_inner<=tol {continue;}
        links.push((a,b,face.id));
    }
    links
}

// A terminal disk must be an actual one-rim planar face, not a shoulder,
// annular tube end, partial face, or coincident but disconnected plane.
// A flat blind bottom is a unique planar disk on the native cylinder's
// terminal circle, not an annular shoulder or a nearby coincident plane.
fn verified_bore_bottom(b:&BRepTopology,g:&BrepAag,id:TopologyId,s:&CylindricalSegment,
    end:usize,tolerance:f64,solid_faces:&HashSet<TopologyId>)->Option<TopologyId>{
    if end>1||s.kind!=CylindricalKind::BoreWall||!s.interior_clear||
        s.ends[end]!=CylinderEnd::FlatCap||s.cones[end].is_some()||
        !solid_faces.contains(&id)||g.has_ambiguous_boundary(id){return None;}
    let mut matches=Vec::new();
    for &edge_id in g.face_edges(id){
        let Some(attr)=g.edges().get(&edge_id)else{continue;};
        if attr.topology!=EdgeTopology::Manifold||attr.faces.len()!=2{continue;}
        let Some(&other)=attr.faces.iter().find(|&&f|f!=id)else{continue;};
        if !solid_faces.contains(&other)||g.has_ambiguous_boundary(other){continue;}
        let Some(face)=g.face(b,other)else{continue;};
        let SurfaceGeometry::Plane{origin,normal}=&face.surface else{continue;};
        if face.wires.len()!=1||!matches!(face.wire_roles.as_slice(),[WireRole::Outer])||
            !face.tolerance.is_finite()||face.tolerance<0.0||
            origin.0.iter().any(|v|!v.is_finite()){continue;}
        let Some(wire)=g.wire(b,face.wires[0])else{continue;};
        if !wire.is_closed||wire.edges.as_slice()!=[edge_id]{continue;}
        let Some(edge)=g.edge(b,edge_id)else{continue;};
        let CurveGeometry::Circle{center,axis,radius, ..}=&edge.curve else{continue;};
        let t=tolerance.max(face.tolerance).max(edge.tolerance)*4.0;
        if !edge.tolerance.is_finite()||edge.tolerance<0.0||!t.is_finite()||t<=0.0||
            t>=s.radius.min(s.length)*0.02||!edge.is_closed||
            !edge.range.start.is_finite()||!edge.range.end.is_finite()||
            ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()>1e-6||
            !radius.is_finite()||(*radius-s.radius).abs()>t||
            !parallel(axis.0,s.axis)||!parallel(normal.0,s.axis)||
            center.0.iter().any(|v|!v.is_finite())||
            norm(sub(center.0,endpoint(s,end)))>t||
            dot(sub(center.0,origin.0),normal.0).abs()/norm(normal.0)>t{continue;}
        if g.source()==crate::topology::brep_aag::DihedralSource::Occt&&
            g.dihedrals().get(&edge_id)!=Some(&crate::topology::EdgeAdjacencyKind::Concave){continue;}
        matches.push(other);
    }
    if matches.len()==1{Some(matches[0])}else{None}
}

fn shaft_caps(brep:&BRepTopology,graph:&BrepAag, shafts:&[MappedBore], solid_faces:&HashSet<TopologyId>)
    ->HashMap<ProfileEnd,Vec<TopologyId>> {
    let by_id:HashMap<_,_>=shafts.iter().enumerate().map(|(i,s)|(s.id,i)).collect();
    let mut caps:HashMap<ProfileEnd,Vec<TopologyId>>=HashMap::new();
    for face in &brep.faces {
        if graph.has_ambiguous_boundary(face.id)||!solid_faces.contains(&face.id)||face.wires.len()!=1||!matches!(face.wire_roles.as_slice(),[WireRole::Outer])||
            !face.tolerance.is_finite()||face.tolerance<0.0 {continue;}
        let SurfaceGeometry::Plane{origin,normal}=&face.surface else{continue;};
        if origin.0.iter().chain(normal.0.iter()).any(|v|!v.is_finite()){continue;}
        let Some(wire)=graph.wire(brep,face.wires[0]) else{continue;};
        if !wire.is_closed||wire.edges.len()!=1 {continue;}
        let Some(edge)=graph.edge(brep,wire.edges[0]) else{continue;};
        let CurveGeometry::Circle{center,axis,radius, ..}=&edge.curve else{continue;};
        if !edge.is_closed||!edge.tolerance.is_finite()||edge.tolerance<0.0||
            !edge.range.start.is_finite()||!edge.range.end.is_finite()||
            ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()>1.0e-6||
            !radius.is_finite()||*radius<=0.0||center.0.iter().any(|v|!v.is_finite()) {continue;}
        let adj=graph.edge_faces(edge.id);
        if !graph.edges().get(&edge.id).is_some_and(|e|e.topology==EdgeTopology::Manifold){continue;}
        if adj.len()!=2||!adj.contains(&face.id){continue;}
        let Some(other)=adj.iter().find(|&&id|id!=face.id) else{continue;};
        let Some(&i)=by_id.get(other) else{continue;};
        let s=&shafts[i];
        let tol=s.tolerance.max(edge.tolerance).max(face.tolerance)*4.0;
        if s.segment.kind!=CylindricalKind::ShaftWall || !tol.is_finite()||
            tol>=s.segment.radius.min(s.segment.length)*0.02||
            (*radius-s.segment.radius).abs()>tol||!parallel(axis.0,normal.0)||!parallel(axis.0,s.segment.axis)||
            dot(sub(center.0,origin.0),normal.0).abs()/norm(normal.0)>tol {continue;}
        let ends:Vec<_>=(0..2).filter(|&e|norm(sub(center.0,endpoint(&s.segment,e)))<=tol).collect();
        if ends.len()==1 {caps.entry((i,ends[0])).or_default().push(face.id);}
    }
    caps
}

#[derive(Debug)]
struct ShaftProfile {
    order:Vec<ProfileEnd>,
    shoulders:Vec<TopologyId>,
    caps:[TopologyId;2],
}

fn assemble_shafts(shafts:&[MappedBore],links:&[ProfileLink],caps:&HashMap<ProfileEnd,Vec<TopologyId>>)->Vec<ShaftProfile> {
    let mut graph:HashMap<ProfileEnd,Vec<(ProfileEnd,TopologyId)>>=HashMap::new();
    for &(a,b,face) in links {
        if a.0>=shafts.len()||b.0>=shafts.len()||a.1>1||b.1>1||a.0==b.0 {continue;}
        graph.entry(a).or_default().push((b,face));
        graph.entry(b).or_default().push((a,face));
    }
    let single_cap=|end:&ProfileEnd|caps.get(end).filter(|v|v.len()==1).map(|v|v[0]);
    let mut used=HashSet::new();
    let mut result=Vec::new();
    for i in 0..shafts.len() {
        for entry in 0..2 {
            if used.contains(&i)||graph.contains_key(&(i,entry)) {continue;}
            let Some(first_cap)=single_cap(&(i,entry)) else{continue;};
            let mut order=Vec::new();
            let mut shoulders=Vec::new();
            let mut visited=HashSet::new();
            let mut current=(i,entry);
            let terminal=loop {
                if shafts[current.0].segment.kind!=CylindricalKind::ShaftWall||
                    used.contains(&current.0)||!visited.insert(current.0) {break None;}
                order.push(current);
                let exit=(current.0,1-current.1);
                match graph.get(&exit) {
                    None=>break single_cap(&exit),
                    Some(next) if next.len()==1&&!caps.contains_key(&exit)=>{
                        let (target,face)=next[0];
                        if graph.get(&target).map_or(0,Vec::len)!=1||caps.contains_key(&target)||
                            shoulders.contains(&face) {break None;}
                        shoulders.push(face);current=target;
                    }
                    _=>break None,
                }
            };
            let Some(last_cap)=terminal else{continue;};
            if order.len()<2||first_cap==last_cap||shoulders.len()+1!=order.len()||
                shoulders.contains(&first_cap)||shoulders.contains(&last_cap){continue;}
            let mut end_caps=[first_cap,last_cap];
            // Canonical direction by endpoint coordinates, independent of input traversal order.
            let first=endpoint(&shafts[order[0].0].segment,order[0].1);
            let &(last,e)=order.last().unwrap();
            let last=endpoint(&shafts[last].segment,1-e);
            let reverse=first.iter().zip(last.iter()).find_map(|(a,b)|{
                let cmp=a.total_cmp(b);
                (cmp!=std::cmp::Ordering::Equal).then_some(cmp==std::cmp::Ordering::Greater)
            }).unwrap_or(false);
            if reverse {order.reverse();for item in &mut order {item.1=1-item.1;}shoulders.reverse();end_caps.reverse();}
            used.extend(order.iter().map(|&(i,_)|i));
            result.push(ShaftProfile{order,shoulders,caps:end_caps});
        }
    }
    result
}

fn groove_positions(shafts:&[MappedBore],profile:&ShaftProfile)->Vec<usize> {
    (1..profile.order.len().saturating_sub(1)).filter(|&j|{
        let a=&shafts[profile.order[j-1].0];
        let g=&shafts[profile.order[j].0];
        let b=&shafts[profile.order[j+1].0];
        let tol=a.tolerance.max(g.tolerance).max(b.tolerance)*4.0;
        let r=g.segment.radius;
        tol.is_finite()&&tol<r*0.02&&(a.segment.radius-b.segment.radius).abs()<=tol&&
            a.segment.radius-r>tol&&b.segment.radius-r>tol&&g.segment.length>tol*2.0
    }).collect()
}

// Revalidate the geometric joint even when the link has already passed
// the annular topology search. Do not turn a partial or misindexed wall
// into a complete stepped bore.
fn bore_shoulder_compatible(a:&MappedBore,e:usize,b:&MappedBore,f:usize)->bool{
    let (x,y)=(&a.segment,&b.segment);
    if e>1||f>1||a.id==b.id||x.kind!=CylindricalKind::BoreWall||y.kind!=CylindricalKind::BoreWall||
        !x.interior_clear||!y.interior_clear||x.cones[e].is_some()||y.cones[f].is_some(){return false;}
    if !a.tolerance.is_finite()||a.tolerance<=0.0||!b.tolerance.is_finite()||b.tolerance<=0.0||
        [x.radius,y.radius,x.length,y.length].iter().any(|v|!v.is_finite()||*v<=0.0)||
        x.axis.iter().chain(y.axis.iter()).chain(x.center.iter()).chain(y.center.iter()).any(|v|!v.is_finite()){return false;}
    let t=a.tolerance.max(b.tolerance)*4.0;
    if !t.is_finite()||t>=x.radius.min(y.radius).min(x.length).min(y.length)*0.02||
        (norm(x.axis)-1.0).abs()>1e-8||(norm(y.axis)-1.0).abs()>1e-8{return false;}
    let ax=x.axis.map(|v|if e==0{-v}else{v});
    let ay=y.axis.map(|v|if f==0{-v}else{v});
    dot(ax,ay)<=-1.0+1e-8&&(x.radius-y.radius).abs()>t&&
        norm(sub(endpoint(x,e),endpoint(y,f)))<=t
}

fn assemble_profiles(bores:&[MappedBore],links:&[((usize,usize),(usize,usize),TopologyId)])->Vec<BoreProfile> {
    type End=(usize,usize);
    if bores.iter().map(|b|b.id).collect::<HashSet<_>>().len()!=bores.len(){return Vec::new();}
    let mut graph:HashMap<End,Vec<(End,TopologyId)>>=HashMap::new();
    for &(a,b,face) in links {
        if a.0>=bores.len() || b.0>=bores.len() || a.1>1 || b.1>1 || a.0==b.0 {continue;}
        graph.entry(a).or_default().push((b,face));
        graph.entry(b).or_default().push((a,face));
    }
    let mut used=HashSet::new();
    let mut results=Vec::new();
    for (i,bore) in bores.iter().enumerate() {
        for entry in 0..2 {
            if used.contains(&i) || bore.segment.ends[entry]!=CylinderEnd::Open ||
                graph.contains_key(&(i,entry)) || bore.segment.cones[entry].is_some() {continue;}
            let mut order=Vec::new();
            let mut shoulders=Vec::new();
            let mut visited=HashSet::new();
            let mut current=(i,entry);
            let terminal=loop {
                let stage=&bores[current.0].segment;
                if stage.kind!=CylindricalKind::BoreWall||!stage.interior_clear||
                    !stage.radius.is_finite()||stage.radius<=0.0||
                    !stage.length.is_finite()||stage.length<=0.0||
                    !bores[current.0].tolerance.is_finite()||bores[current.0].tolerance<=0.0||
                    (norm(stage.axis)-1.0).abs()>1e-8||
                    stage.axis.iter().chain(stage.center.iter()).any(|v|!v.is_finite())||
                    !visited.insert(current.0)||used.contains(&current.0) {break None;}
                order.push(current);
                let exit=(current.0,1-current.1);
                match graph.get(&exit) {
                    None=>break if stage.cones[exit.1].is_none(){Some(stage.ends[exit.1])}else{None},
                    Some(next) if next.len()==1 && bores[exit.0].segment.ends[exit.1]==CylinderEnd::Unknown=>{
                        let (target,face)=next[0];
                        if graph.get(&target).map_or(0,Vec::len)!=1 ||
                            bores[target.0].segment.ends[target.1]!=CylinderEnd::Unknown ||
                            shoulders.contains(&face) || !bore_shoulder_compatible(&bores[exit.0],exit.1,&bores[target.0],target.1) {break None;}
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
            let first=&bores[order[0].0];
            let &(last_i,last_entry)=order.last().unwrap();
            let last=&bores[last_i];
            let equal=(first.segment.radius-last.segment.radius).abs()<=4.0*first.tolerance.max(last.tolerance);
            let p=endpoint(&first.segment,order[0].1);
            let q=endpoint(&last.segment,1-last_entry);
            let reverse_equal=p.iter().zip(q).find_map(|(x,y)|{
                let cmp=x.total_cmp(&y);
                (cmp!=std::cmp::Ordering::Equal).then_some(cmp==std::cmp::Ordering::Greater)
            }).unwrap_or(false);
            if kind=="stepped_through" && ((!equal&&first.segment.radius<last.segment.radius)||(equal&&reverse_equal)) {
                order.reverse(); for item in &mut order {item.1=1-item.1;}
                shoulders.reverse();
            }
            let origin=endpoint(&bores[order[0].0].segment,order[0].1);
            let axis=bores[order[0].0].segment.axis.map(|v|if order[0].1==0{v}else{-v});
            let mut prior=0.0_f64;let mut prior_tol=0.0_f64;
            if !order.iter().all(|&(i,e)|{
                let b=&bores[i];let t=4.0*b.tolerance;
                if (dot(b.segment.axis,axis).abs()-1.0).abs()>1e-8{return false;}
                let a=sub(endpoint(&b.segment,e),origin);let c=sub(endpoint(&b.segment,1-e),origin);
                let za=dot(a,axis);let zc=dot(c,axis);
                let radial=|v:[f64;3],z:f64|norm(std::array::from_fn(|k|v[k]-z*axis[k]));
                let ok=t.is_finite()&&t<b.segment.radius*0.02&&za.is_finite()&&zc.is_finite()&&zc-za>t&&
                    (za-prior).abs()<=t.max(prior_tol)&&radial(a,za)<=t&&radial(c,zc)<=t;
                prior=zc;prior_tol=t;ok
            }){continue;}
            // An enlarged cylindrical entry is counterbore-like geometry, not
            // proof of a particular machining operation or screw standard.
            let counterbore=order.len()==2 && bores[order[0].0].segment.radius - bores[order[1].0].segment.radius >
                4.0*bores[order[0].0].tolerance.max(bores[order[1].0].tolerance);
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
        || !native.radius.is_finite() || native.radius <= 0.0
        || !native.length.is_finite() || native.length <= 0.0
        || !native.tolerance.is_finite() || native.tolerance < 0.0
        || origin.iter().chain(axis.iter()).chain(native.axis.iter()).chain(native.center.iter()).any(|v| !v.is_finite())
        || !(tol*4.0).is_finite()
        || (radius-native.radius).abs() > tol*4.0 { return false; }
    // Endpoint and radial computations rely on a normalized native axis.
    if (norm(native.axis)-1.0).abs()>1.0e-8 {return false;}
    let length=dot(axis,axis).sqrt();
    if !length.is_finite() || length <= 1.0e-12 { return false; }
    let unit=axis.map(|v|v/length);
    if (dot(unit,native.axis).abs()-1.0).abs()>1.0e-8 { return false; }
    let offset=std::array::from_fn::<_,3,_>(|i|native.center[i]-origin[i]);
    let axial=dot(offset,unit);
    let radial=std::array::from_fn::<_,3,_>(|i|offset[i]-axial*unit[i]);
    if norm(radial) > tol*4.0 { return false; }
    // A center-only check accepts tilted cylinders whose axes intersect at
    // the midpoint. Verify both ends against the source carrier as well.
    (0..2).all(|end| {
        let delta=sub(endpoint(native,end),origin);
        let axial=dot(delta,unit);
        let radial=std::array::from_fn(|i|delta[i]-axial*unit[i]);
        norm(radial)<=tol*4.0
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn bore(id:u64,radius:f64,z:f64,axis_z:f64,ends:[CylinderEnd;2])->MappedBore {
        MappedBore{id:TopologyId(id),index:id as usize,tolerance:1.0e-7,
            segment:CylindricalSegment{face_index:id as usize,kind:CylindricalKind::BoreWall,
                radius,length:5.0,axis:[0.0,0.0,axis_z],center:[0.0,0.0,z],
                tolerance:1.0e-7,ends,interior_clear:true,cones:[None;2]}}
    }

    fn shaft(id:u64,radius:f64,z:f64,axis_z:f64)->MappedBore {
        let mut s=bore(id,radius,z,axis_z,[CylinderEnd::Unknown;2]);
        s.segment.kind=CylindricalKind::ShaftWall;
        s.segment.interior_clear=false;
        s
    }

    fn groove_fixture()->([MappedBore;2],[VerifiedFrustum;2]) {
        let shafts=[shaft(1,4.0,2.5,1.0),shaft(2,4.0,11.5,1.0)];
        let a=VerifiedFrustum{id:TopologyId(3),index:3,
            cone:occt_hlr::ExternalFrustum{face_index:3,radii:[4.0,2.0],length:2.0,
                axis:[0.0,0.0,1.0],start:[0.0,0.0,5.0],tolerance:1.0e-7,
                included_angle:std::f64::consts::FRAC_PI_2},
            rims:[TopologyId(10),TopologyId(11)],neighbors:[TopologyId(1),TopologyId(4)],
            shaft_ends:[Some((0,1)),None],tolerance:4.0e-7};
        let b=VerifiedFrustum{id:TopologyId(4),index:4,
            cone:occt_hlr::ExternalFrustum{face_index:4,radii:[2.0,4.0],length:2.0,
                axis:[0.0,0.0,1.0],start:[0.0,0.0,7.0],tolerance:1.0e-7,
                included_angle:std::f64::consts::FRAC_PI_2},
            rims:[TopologyId(11),TopologyId(12)],neighbors:[TopologyId(3),TopologyId(2)],
            shaft_ends:[None,Some((1,0))],tolerance:4.0e-7};
        (shafts,[a,b])
    }

    #[test]
    fn v_recess_joins_two_cones_at_the_same_root_rim() {
        let (shafts,tapers)=groove_fixture();
        assert_eq!(v_groove_pairs(&tapers,&shafts),vec![(0,1)]);
        assert!((v_groove_angle_deg(&tapers[0].cone,&tapers[1].cone)-90.0).abs()<1.0e-9);
        let mut reversed=tapers;
        let b=&mut reversed[1];
        b.cone.start=[0.0,0.0,9.0];b.cone.axis=[0.0,0.0,-1.0];
        b.cone.radii.reverse();b.rims.reverse();b.neighbors.reverse();b.shaft_ends.reverse();
        assert_eq!(v_groove_pairs(&reversed,&shafts),vec![(0,1)]);
    }

    #[test]
    fn v_recess_rejects_wrong_rim_offset_and_unequal_flanks() {
        let (shafts,mut tapers)=groove_fixture();
        tapers[1].rims[0]=TopologyId(99);
        assert!(v_groove_pairs(&tapers,&shafts).is_empty());
        tapers[1].rims[0]=TopologyId(11);
        tapers[1].cone.start[0]=0.1;
        assert!(v_groove_pairs(&tapers,&shafts).is_empty());
        tapers[1].cone.start[0]=0.0;
        tapers[1].cone.radii[1]=3.0;
        assert!(v_groove_pairs(&tapers,&shafts).is_empty());
    }

    #[test]
    fn v_recess_rejects_missing_or_reused_outer_shaft() {
        let (shafts,mut tapers)=groove_fixture();
        tapers[1].shaft_ends[1]=None;
        assert!(v_groove_pairs(&tapers,&shafts).is_empty());
        tapers[1].shaft_ends[1]=Some((0,0));
        assert!(v_groove_pairs(&tapers,&shafts).is_empty());
    }

    #[test]
    fn stepped_shaft_with_reversed_axis_and_real_caps() {
        let shafts=[shaft(1,4.0,2.5,1.0),shaft(2,2.0,7.5,-1.0)];
        let links=[((0,1),(1,1),TopologyId(10))];
        let caps=HashMap::from([((0,0),vec![TopologyId(11)]),((1,0),vec![TopologyId(12)])]);
        let p=assemble_shafts(&shafts,&links,&caps);
        assert_eq!(p.len(),1);
        assert_eq!(p[0].order,vec![(0,0),(1,1)]);
        assert_eq!(p[0].caps,[TopologyId(11),TopologyId(12)]);
        assert_eq!(p[0].shoulders,vec![TopologyId(10)]);
        assert!(groove_positions(&shafts,&p[0]).is_empty());
    }

    #[test]
    fn shaft_rejects_disconnected_missing_cap_and_branch() {
        let shafts=[shaft(1,4.0,2.5,1.0),shaft(2,2.0,7.5,1.0),shaft(3,3.0,7.5,1.0)];
        let caps=HashMap::from([((0,0),vec![TopologyId(11)]),((1,1),vec![TopologyId(12)]),
            ((2,1),vec![TopologyId(13)])]);
        let links=[((0,1),(1,0),TopologyId(10)),((0,1),(2,0),TopologyId(14))];
        assert!(assemble_shafts(&shafts,&[],&caps).is_empty());
        assert!(assemble_shafts(&shafts,&links,&caps).is_empty());
        let mut missing=caps.clone();missing.remove(&(1,1));
        assert!(assemble_shafts(&shafts,&links[..1],&missing).is_empty());
        let mut ambiguous=caps.clone();ambiguous.get_mut(&(1,1)).unwrap().push(TopologyId(15));
        assert!(assemble_shafts(&shafts,&links[..1],&ambiguous).is_empty());
    }

    #[test]
    fn rectangular_annular_recess_requires_matching_larger_flanks() {
        let mut shafts=[shaft(1,4.0,2.5,1.0),shaft(2,2.0,7.5,1.0),shaft(3,4.0,12.5,1.0)];
        let links=[((0,1),(1,0),TopologyId(10)),((1,1),(2,0),TopologyId(11))];
        let caps=HashMap::from([((0,0),vec![TopologyId(12)]),((2,1),vec![TopologyId(13)])]);
        let p=assemble_shafts(&shafts,&links,&caps);
        assert_eq!(p.len(),1);
        assert_eq!(groove_positions(&shafts,&p[0]),vec![1]);
        shafts[2].segment.radius=3.0;
        assert!(groove_positions(&shafts,&p[0]).is_empty());
        shafts[2].segment.radius=4.0;
        shafts[1].segment.radius=5.0;
        assert!(groove_positions(&shafts,&p[0]).is_empty());
    }

    #[test]
    fn shaft_cannot_include_an_inward_bore_wall() {
        let shafts=[shaft(1,4.0,2.5,1.0),bore(2,2.0,7.5,1.0,[CylinderEnd::Unknown;2])];
        let links=[((0,1),(1,0),TopologyId(10))];
        let caps=HashMap::from([((0,0),vec![TopologyId(11)]),((1,1),vec![TopologyId(12)])]);
        assert!(assemble_shafts(&shafts,&links,&caps).is_empty());
    }

    #[test]
    fn through_counterbore_is_one_profile_even_with_reversed_axis() {
        use CylinderEnd::*;
        let bores=[bore(1,2.0,2.5,1.0,[Open,Unknown]),
            bore(2,4.0,7.5,-1.0,[Open,Unknown])];
        let profiles=assemble_profiles(&bores,&[((0,1),(1,1),TopologyId(10))]);
        assert_eq!(profiles.len(),1);
        assert_eq!(profiles[0].order,vec![(1,0),(0,1)]);
        assert_eq!(profiles[0].kind,"stepped_through");
        assert!(profiles[0].counterbore);
    }

    #[test]
    fn coaxial_but_disconnected_bores_do_not_merge() {
        use CylinderEnd::*;
        let bores=[bore(1,2.0,2.5,1.0,[Open,Unknown]),
            bore(2,4.0,7.5,1.0,[Unknown,Open])];
        assert!(assemble_profiles(&bores,&[]).is_empty());
    }

    #[test]
    fn branched_or_unresolved_profile_is_not_promoted() {
        use CylinderEnd::*;
        let bores=[bore(1,4.0,2.5,1.0,[Open,Unknown]),
            bore(2,2.0,7.5,1.0,[Unknown,FlatCap]),
            bore(3,3.0,7.5,1.0,[Unknown,FlatCap])];
        let links=[((0,1),(1,0),TopologyId(10)),((0,1),(2,0),TopologyId(11))];
        assert!(assemble_profiles(&bores,&links).is_empty());
        let unresolved=[bore(1,4.0,2.5,1.0,[Open,Unknown]),
            bore(2,2.0,7.5,1.0,[Unknown,Unknown])];
        assert!(assemble_profiles(&unresolved,&links[..1]).is_empty());
    }

    #[test]
    fn stepped_bore_rejects_misaligned_or_nonempty_joint(){
        use CylinderEnd::*;
        let mut bores=[bore(1,4.0,2.5,1.0,[Open,Unknown]),
            bore(2,2.0,7.5,1.0,[Unknown,FlatCap])];
        let links=[((0,1),(1,0),TopologyId(10))];
        assert_eq!(assemble_profiles(&bores,&links).len(),1);
        bores[1].segment.center[0]=0.1;
        assert!(assemble_profiles(&bores,&links).is_empty());
        bores[1].segment.center[0]=0.0;
        bores[1].segment.interior_clear=false;
        assert!(assemble_profiles(&bores,&links).is_empty());
        bores[1].segment.interior_clear=true;
        bores[1].segment.radius=4.0;
        assert!(assemble_profiles(&bores,&links).is_empty());
    }

    #[test]
    fn blind_profile_preserves_entry_and_bottom() {
        use CylinderEnd::*;
        let bores=[bore(1,4.0,2.5,1.0,[Open,Unknown]),
            bore(2,2.0,7.5,1.0,[Unknown,FlatCap])];
        let p=assemble_profiles(&bores,&[((0,1),(1,0),TopologyId(10))]);
        assert_eq!(p.len(),1);
        assert_eq!(p[0].kind,"stepped_blind");
        assert_eq!(p[0].order,vec![(0,0),(1,0)]);
        assert_eq!(p[0].shoulders,vec![TopologyId(10)]);
    }

    #[test]
    fn round_recess_requires_two_distinct_coaxial_shaft_rims() {
        use cad_ir::topology::{BRepEdge,BRepFace,BRepVertex,BRepWire,Direction3,Orientation,ParameterRange,Point3};
        let mut shafts=[shaft(1,5.0,2.5,1.0),shaft(2,5.0,9.5,-1.0)];
        let groove=occt_hlr::RoundRecess{side:occt_hlr::RoundRecessSide::External,face_index:2,major_radius:5.0,minor_radius:1.0,
            flank_radius:5.0,root_radius:4.0,width:2.0,axis:[0.0,0.0,1.0],center:[0.0,0.0,6.0],tolerance:1.0e-7};
        let make_edge=|id:u64,z:f64|BRepEdge{
            id:TopologyId(id),vertices:vec![TopologyId(id+100)],
            curve:CurveGeometry::Circle{center:Point3([0.0,0.0,z]),axis:Direction3([0.0,0.0,1.0]),radius:5.0, ref_dir: None},
            range:ParameterRange{start:0.0,end:std::f64::consts::TAU},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:true,
        };
        let make_wire=|id:u64,e:u64|BRepWire{id:TopologyId(id),edges:vec![TopologyId(e)],edge_uses:Vec::new(),is_closed:true};
        let make_face=|id:u64,w:Vec<TopologyId>,surface:SurfaceGeometry|BRepFace{
            id:TopologyId(id),wire_roles:vec![WireRole::Outer;w.len()],wires:w,edge_curves:Vec::new(),uv_bounds:None,
            u_periodic:true,v_periodic:false,surface,orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None,
        };
        let cylinder=||SurfaceGeometry::Cylinder{origin:Point3([0.0,0.0,0.0]),axis:Direction3([0.0,0.0,1.0]),radius:5.0};
        let mut brep=BRepTopology{
            vertices:vec![BRepVertex{id:TopologyId(120),point:Point3([5.0,0.0,5.0]),tolerance:1.0e-7},
                BRepVertex{id:TopologyId(121),point:Point3([5.0,0.0,7.0]),tolerance:1.0e-7}],
            edges:vec![make_edge(20,5.0),make_edge(21,7.0)],
            wires:vec![make_wire(30,20),make_wire(31,21)],
            faces:vec![make_face(1,vec![TopologyId(30)],cylinder()),
                make_face(2,vec![TopologyId(31)],cylinder()),
                make_face(3,vec![TopologyId(30),TopologyId(31)],SurfaceGeometry::Torus{
                    center:Point3([0.0,0.0,6.0]),axis:Direction3([0.0,0.0,1.0]),major_radius:5.0,minor_radius:1.0})],
            loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),
            bodies:Vec::new(),compounds:Vec::new(),
        };
        let all=HashSet::from([TopologyId(1),TopologyId(2),TopologyId(3)]);
        let verify=|brep:&BRepTopology,shafts:&[MappedBore],solid:&HashSet<TopologyId>|
            BrepAag::index(brep).ok().and_then(|graph|verify_round_recess(brep,&graph,TopologyId(3),2,1.0e-7,&groove,shafts,solid));
        assert_eq!(verify(&brep,&shafts,&all),Some([0,1]));
        shafts[1].segment.center[0]=0.1;
        assert!(verify(&brep,&shafts,&all).is_none(),"off-axis shaft");
        shafts[1].segment.center[0]=0.0;
        shafts[1].segment.kind=CylindricalKind::BoreWall;
        assert!(verify(&brep,&shafts,&all).is_none(),"inward material wall");
        shafts[1].segment.kind=CylindricalKind::ShaftWall;
        let mut inner=groove.clone();
        inner.side=occt_hlr::RoundRecessSide::Internal;
        inner.root_radius=6.0;
        assert!(verify_round_recess(&brep,&BrepAag::index(&brep).unwrap(),TopologyId(3),2,1.0e-7,&inner,&shafts,&all).is_none(),
            "outer walls cannot host an inner groove");
        for s in &mut shafts {
            s.segment.kind=CylindricalKind::BoreWall;
            s.segment.interior_clear=true;
        }
        assert_eq!(verify_round_recess(&brep,&BrepAag::index(&brep).unwrap(),TopologyId(3),2,1.0e-7,&inner,&shafts,&all),Some([0,1]));
        shafts[1].segment.interior_clear=false;
        assert!(verify_round_recess(&brep,&BrepAag::index(&brep).unwrap(),TopologyId(3),2,1.0e-7,&inner,&shafts,&all).is_none(),"unverified bore clearance");
        for s in &mut shafts {
            s.segment.kind=CylindricalKind::ShaftWall;
            s.segment.interior_clear=false;
        }
        assert!(verify(&brep,&shafts,&HashSet::from([TopologyId(1),TopologyId(3)])).is_none(),"different solid");
        brep.faces[2].wires.pop();
        assert!(verify(&brep,&shafts,&all).is_none(),"missing shared rim");
    }

    #[test]
    fn flat_bore_bottom_requires_unique_disk_at_native_end(){
        use cad_ir::topology::{BRepEdge,BRepFace,BRepVertex,BRepWire,Direction3,Orientation,ParameterRange,Point3};
        use CylinderEnd::*;
        let wall=bore(1,2.0,2.5,1.0,[Open,FlatCap]);
        let edge=BRepEdge{id:TopologyId(20),vertices:vec![TopologyId(120)],
            curve:CurveGeometry::Circle{center:Point3([0.,0.,5.]),axis:Direction3([0.,0.,1.]),radius:2., ref_dir: None},
            range:ParameterRange{start:0.,end:std::f64::consts::TAU},orientation:Orientation::Forward,
            tolerance:1e-7,is_closed:true};
        let face=|id,surface|BRepFace{id:TopologyId(id),wires:vec![TopologyId(30)],wire_roles:vec![WireRole::Outer],
            edge_curves:Vec::new(),uv_bounds:None,u_periodic:false,v_periodic:false,surface,
            orientation:Orientation::Forward,tolerance:1e-7,material_index:None};
        let mut b=BRepTopology{
            vertices:vec![BRepVertex{id:TopologyId(120),point:Point3([2.,0.,5.]),tolerance:1e-7}],
            edges:vec![edge],wires:vec![BRepWire{id:TopologyId(30),edges:vec![TopologyId(20)],edge_uses:Vec::new(),is_closed:true}],
            faces:vec![face(1,SurfaceGeometry::Cylinder{origin:Point3([0.;3]),axis:Direction3([0.,0.,1.]),radius:2.}),
                face(2,SurfaceGeometry::Plane{origin:Point3([0.,0.,5.]),normal:Direction3([0.,0.,1.])})],
            loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),
            bodies:Vec::new(),compounds:Vec::new()};
        let all=HashSet::from([TopologyId(1),TopologyId(2)]);
        let check=|b:&BRepTopology,end,solid:&HashSet<TopologyId>|BrepAag::index(b).ok().and_then(|g|
            verified_bore_bottom(b,&g,wall.id,&wall.segment,end,wall.tolerance,solid));
        assert_eq!(check(&b,1,&all),Some(TopologyId(2)));
        assert_eq!(check(&b,0,&all),None);
        assert_eq!(check(&b,1,&HashSet::from([TopologyId(1)])),None);
        b.faces[1].surface=SurfaceGeometry::Plane{origin:Point3([0.,0.,6.]),normal:Direction3([0.,0.,1.])};
        assert_eq!(check(&b,1,&all),None);
    }

    #[test]
    fn annular_shoulder_requires_shared_rims_and_correct_wire_roles() {
        use cad_ir::topology::{BRepEdge,BRepFace,BRepVertex,BRepWire,Direction3,Orientation,ParameterRange,Point3};
        use CylinderEnd::*;
        let bores=[bore(1,4.0,2.5,1.0,[Open,Unknown]),
            bore(2,2.0,7.5,1.0,[Unknown,FlatCap])];
        let make_edge=|id:u64,r:f64|BRepEdge{
            id:TopologyId(id),vertices:vec![TopologyId(id+100)],
            curve:CurveGeometry::Circle{center:Point3([0.0,0.0,5.0]),axis:Direction3([0.0,0.0,1.0]),radius:r, ref_dir: None},
            range:ParameterRange{start:0.0,end:std::f64::consts::TAU},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:true,
        };
        let make_wire=|id:u64,e:u64|BRepWire{id:TopologyId(id),edges:vec![TopologyId(e)],edge_uses:Vec::new(),is_closed:true};
        let make_face=|id:u64,w:Vec<TopologyId>,roles:Vec<WireRole>,surface:SurfaceGeometry|BRepFace{
            id:TopologyId(id),wires:w,wire_roles:roles,edge_curves:Vec::new(),uv_bounds:None,
            u_periodic:false,v_periodic:false,surface,orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None,
        };
        let mut brep=BRepTopology{
            vertices:vec![BRepVertex{id:TopologyId(120),point:Point3([4.0,0.0,5.0]),tolerance:1.0e-7},
                BRepVertex{id:TopologyId(121),point:Point3([2.0,0.0,5.0]),tolerance:1.0e-7}],
            edges:vec![make_edge(20,4.0),make_edge(21,2.0)],
            wires:vec![make_wire(30,20),make_wire(31,21)],
            faces:vec![make_face(1,vec![TopologyId(30)],vec![WireRole::Outer],
                SurfaceGeometry::Cylinder{origin:Point3([0.0,0.0,0.0]),axis:Direction3([0.0,0.0,1.0]),radius:4.0}),
                make_face(2,vec![TopologyId(31)],vec![WireRole::Outer],
                SurfaceGeometry::Cylinder{origin:Point3([0.0,0.0,0.0]),axis:Direction3([0.0,0.0,1.0]),radius:2.0}),
                make_face(3,vec![TopologyId(30),TopologyId(31)],vec![WireRole::Outer,WireRole::Inner],
                SurfaceGeometry::Plane{origin:Point3([0.0,0.0,5.0]),normal:Direction3([0.0,0.0,1.0])})],
            loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),
            bodies:Vec::new(),compounds:Vec::new(),
        };
        assert_eq!(stepped_profiles(&brep,&bores).len(),1);
        brep.faces[2].wire_roles.swap(0,1);
        assert!(stepped_profiles(&brep,&bores).is_empty());
        brep.faces[2].wire_roles.swap(0,1);
        brep.faces[2].wires.pop();
        assert!(stepped_profiles(&brep,&bores).is_empty());
    }

    #[test]
    fn cone_dimensions_require_consistent_depth_angle_and_radial_change(){
        use occt_hlr::{ConicalEnd,ConicalEndKind::*};
        let tip=ConicalEnd{kind:PointedBottom,face_index:2,length:3.0,
            far_radius:0.0,included_angle:std::f64::consts::FRAC_PI_2};
        let mouth=ConicalEnd{kind:WideningEntry,face_index:3,length:2.0,
            far_radius:5.0,included_angle:std::f64::consts::FRAC_PI_2};
        assert!(conical_dimensions_match(3.0,&tip,1e-6));
        assert!(conical_dimensions_match(3.0,&mouth,1e-6));
        assert!(!conical_dimensions_match(3.0,&ConicalEnd{length:2.0,..tip},1e-6));
        assert!(!conical_dimensions_match(3.0,&ConicalEnd{far_radius:1.0,..tip},1e-6));
        assert!(!conical_dimensions_match(3.0,&ConicalEnd{far_radius:2.0,..mouth},1e-6));
        assert!(!conical_dimensions_match(3.0,&ConicalEnd{included_angle:f64::NAN,..mouth},1e-6));
    }

    #[test]
    fn conical_combination_requires_a_complete_accessible_hole() {
        use occt_hlr::{ConicalEnd,ConicalEndKind};
        use CylinderEnd::*;
        let mut b=bore(1,3.0,2.5,1.0,[Open,Unknown]);
        let tip=ConicalEnd{kind:ConicalEndKind::PointedBottom,face_index:2,length:4.0,
            far_radius:0.0,included_angle:2.0*0.75_f64.atan()};
        b.segment.cones[1]=Some(tip);
        assert!(simple_conical_combination(&b.segment).is_some());
        b.segment.ends[0]=Unknown;
        assert!(simple_conical_combination(&b.segment).is_none(),"closed cavity");
        b.segment.ends[0]=FlatCap;
        assert!(simple_conical_combination(&b.segment).is_none(),"two closed ends");
        let flare=ConicalEnd{kind:ConicalEndKind::WideningEntry,face_index:3,length:2.0,
            far_radius:4.0,included_angle:2.0*0.5_f64.atan()};
        b.segment.cones[1]=Some(flare);
        assert!(simple_conical_combination(&b.segment).is_some(),"flat blind countersink");
        b.segment.interior_clear=false;
        assert!(simple_conical_combination(&b.segment).is_none(),"blocked passage");
        b.segment.interior_clear=true;
        b.segment.kind=CylindricalKind::ShaftWall;
        assert!(simple_conical_combination(&b.segment).is_none(),"external taper");
        b.segment.kind=CylindricalKind::BoreWall;
        b.segment.ends[0]=Unknown;
        b.segment.cones[0]=Some(tip);
        assert!(simple_conical_combination(&b.segment).is_none(),"complex dual-cone profile not yet supported");
    }

    #[test]
    fn dual_cone_profile_requires_one_mouth_and_one_pointed_bottom() {
        use occt_hlr::{ConicalEnd,ConicalEndKind::*};
        let mut b=bore(1,3.0,2.5,1.0,[CylinderEnd::Unknown;2]);
        let mouth=ConicalEnd{kind:WideningEntry,face_index:2,length:2.0,far_radius:5.0,included_angle:std::f64::consts::FRAC_PI_2};
        let tip=ConicalEnd{kind:PointedBottom,face_index:3,length:3.0,far_radius:0.0,included_angle:std::f64::consts::FRAC_PI_2};
        b.segment.cones=[Some(mouth),Some(tip)];
        assert_eq!(dual_conical_combination(&b.segment),Some((0,1)));
        b.segment.cones.reverse();
        assert_eq!(dual_conical_combination(&b.segment),Some((1,0)));
        b.segment.cones=[Some(tip),Some(tip)];
        assert_eq!(dual_conical_combination(&b.segment),None);
        b.segment.cones=[Some(mouth),Some(ConicalEnd{face_index:2,..tip})];
        assert_eq!(dual_conical_combination(&b.segment),None);
        b.segment.cones=[Some(mouth),Some(tip)];
        b.segment.interior_clear=false;
        assert_eq!(dual_conical_combination(&b.segment),None);
    }

    #[test]
    fn cylinder_identity_checks_axis_line_not_only_radius() {
        let segment=occt_hlr::CylindricalSegment {
            face_index:0,kind:occt_hlr::CylindricalKind::BoreWall,radius:3.0,
            length:10.0,axis:[0.0,0.0,1.0],center:[5.0,6.0,7.0],tolerance:1.0e-7,
            ends:[occt_hlr::CylinderEnd::Unknown;2],interior_clear:true,cones:[None;2],
        };
        assert!(cylinder_carrier_matches([5.0,6.0,100.0],[0.0,0.0,-1.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.1,6.0,7.0],[0.0,0.0,1.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[1.0,0.0,0.0],3.0,&segment,1.0e-7));
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[0.0,0.0,1.0],4.0,&segment,1.0e-7));
        let mut invalid=segment;
        invalid.radius=f64::NAN;
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[0.0,0.0,1.0],3.0,&invalid,1.0e-7));
        invalid.radius=3.0;
        invalid.axis=[1.0,0.0,1.0];
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[0.0,0.0,1.0],3.0,&invalid,1.0e-7));
        invalid.axis=[0.0,0.0,1.0];
        invalid.tolerance=-1.0;
        assert!(!cylinder_carrier_matches([5.0,6.0,7.0],[0.0,0.0,1.0],3.0,&invalid,1.0e-7));
    }
}
