//! Headless AAG acceptance for STEP/XDE and the native CAD-IR adapters.
//! Never infer labels from ordinals or count incomplete recognition as accuracy.
use std::{collections::{BTreeMap, BTreeSet}, fs::File, io::Write, path::Path, };
use cad_ir::{Document, GeometryData, GeometryId, UnitSystem};
use cad_ir::topology::{BRepParameterFrames, BRepTopology, TopologyId};
use cadrum::Solid;
use serde_json::{json, Value};
use crate::{NativeHlrInput, upstream_evaluation_export, verify_recovered_native_identity};
use crate::drawing_engine::classify_occt_adjacencies;
use crate::machining::legacy_quiddity;
use crate::topology::{brep_aag::{BrepAag, DihedralSource, EdgeTopology}, topology_features, EdgeAdjacencyKind};

fn audit_graph(brep: &BRepTopology, graph: &BrepAag) -> Result<(), String> {
    let source: BTreeSet<_> = brep.edge_face_uses().into_iter().map(|entry| (entry.edge, entry.face)).collect();
    let actual: BTreeSet<_> = graph.edges().iter().flat_map(|(&edge, attribute)|
        attribute.faces.iter().map(move |&face| (edge, face))).collect();
    if source != actual { return Err("source/AAG incidence mismatch".into()); }
    let expected_faces: BTreeSet<_> = brep.faces.iter().map(|face| face.id).collect();
    let expected_edges: BTreeSet<_> = brep.edges.iter().map(|edge| edge.id).collect();
    if expected_faces != graph.nodes().keys().copied().collect::<BTreeSet<_>>()
        || expected_edges != graph.edges().keys().copied().collect::<BTreeSet<_>>() {
        return Err("source/AAG identity domain mismatch".into());
    }

    // Check the index-to-source adapter, including non-recognition topology.
    for face in &brep.faces {
        if graph.face(brep,face.id).map(|f|f.id)!=Some(face.id){
            return Err(format!("Face {} lookup mismatch",face.id.0));
        }
    }
    for vertex in &brep.vertices {
        if graph.vertex(brep,vertex.id).map(|v|v.id)!=Some(vertex.id){
            return Err(format!("Vertex {} lookup mismatch",vertex.id.0));
        }
    }
    for wire in &brep.wires {
        if graph.wire(brep,wire.id).map(|w|w.id)!=Some(wire.id){
            return Err(format!("Wire {} lookup mismatch",wire.id.0));
        }
    }
    // Independently reconstruct the reliable graph from manifold incidence.
    let mut expected_pairs = BTreeMap::<(TopologyId, TopologyId), Vec<TopologyId>>::new();
    let mut adjacency: BTreeMap<_, BTreeSet<_>> = expected_faces.iter().map(|&id| (id, BTreeSet::new())).collect();
    for (&edge, attribute) in graph.edges() {
        if attribute.topology != EdgeTopology::Manifold { continue; }
        let [a, b] = attribute.faces.as_slice() else {
            return Err(format!("manifold Edge {} does not have two faces", edge.0));
        };
        let (a, b) = ((*a).min(*b), (*a).max(*b));
        expected_pairs.entry((a, b)).or_default().push(edge);
        adjacency.get_mut(&a).ok_or("missing manifold face")?.insert(b);
        adjacency.get_mut(&b).ok_or("missing manifold face")?.insert(a);
    }
    if &expected_pairs != graph.pairs() { return Err("manifold face-pair mismatch".into()); }
    let mut visited = BTreeSet::new();
    let mut used_components = BTreeSet::new();
    for &start in &expected_faces {
        if visited.contains(&start) { continue; }
        let component = *graph.components().get(&start).ok_or("missing connected component")?;
        if !used_components.insert(component) { return Err("disconnected faces share a component".into()); }
        let mut stack = vec![start];
        while let Some(face) = stack.pop() {
            if !visited.insert(face) { continue; }
            if graph.components().get(&face) != Some(&component) {
                return Err(format!("connected Face {} has a different component", face.0));
            }
            stack.extend(adjacency[&face].iter().copied());
        }
    }
    Ok(())
}

fn failure(id: u64, reason: String) -> Value {
    json!({"geometry_id": id, "structure_pass": false, "native_identity_verified": false,
        "native_adjacency_complete": false, "error": reason,
        "topology_recognition": null, "machining_recognition": null})
}

/// Report both kernels without treating a fallback as a passing Haecceity result.
fn compare_hlr(brep:&BRepTopology, scale:Option<f64>, native:Option<&NativeHlrInput>,frames:&BRepParameterFrames,mapped:Option<&crate::step_upstream::MappedStep>) -> Value {
    use crate::machining::legacy_quiddity::{BRepProjectedCurve, ProjectionView};
    use std::time::Instant;
    let Some(scale)=scale.filter(|v|v.is_finite() && *v>0.0) else {
        return json!({"status":"unavailable","error":"unknown units"});
    };
    let Some(native)=native else {
        return json!({"status":"unavailable","error":"no verified OCCT reference"});
    };
    fn stats(curves:&[BRepProjectedCurve]) -> Value {
        let mut min=[f64::INFINITY;2]; let mut max=[f64::NEG_INFINITY;2];
        let mut length=0.0;
        let mut classes=BTreeMap::<String,usize>::new();
        for c in curves {
            *classes.entry(format!("{:?}/{}",c.class,c.visible)).or_default()+=1;
            for p in &c.points { for i in 0..2 { min[i]=min[i].min(p[i]); max[i]=max[i].max(p[i]); } }
            length+=c.points.windows(2).map(|p|(p[0][0]-p[1][0]).hypot(p[0][1]-p[1][1])).sum::<f64>();
        }
        json!({"segments":curves.len(),"exact_intervals":curves.iter().filter(|c|c.exact.is_some()).count(),
            "sampled_length_mm":length,"bounds_mm":[min,max],"class_counts":classes})
    }
    let views=ProjectionView::ALL;
    let start=Instant::now();
    let upstream=match mapped{Some(m)=>crate::upstream_hlr::project_part_views(&m.brep,&m.part,&views,&[]),
        None=>crate::upstream_hlr::project_views(brep,scale,&views,frames)};
    let upstream_ms=start.elapsed().as_secs_f64()*1000.0;
    let start=Instant::now();
    let occt=crate::drawing_engine::project_occt_views_with_source(&native.solids,&native.shells,
        &native.occt_edge_ids,&native.occt_face_ids,scale,&views);
    let occt_ms=start.elapsed().as_secs_f64()*1000.0;
    let (upstream,occt)=match (upstream,occt) {
        (Ok(a),Ok(b))=>(a,b),
        (a,b)=>return json!({"status":"failed","haecceity_error":a.err(),"occt_error":b.err(),
            "haecceity_ms":upstream_ms,"occt_ms":occt_ms}),
    };
    // Match by camera rather than iteration position. Segmentation can differ
    // legitimately; compare source/visibility and class sets without claiming GT.
    if upstream.len()!=views.len() || occt.len()!=views.len() ||
        views.iter().any(|v| upstream.iter().filter(|(k,_)|k==v).count()!=1 ||
            occt.iter().filter(|(k,_)|k==v).count()!=1) {
        return json!({"status":"failed","error":"missing or duplicate HLR camera"});
    }
    let rows:Vec<_>=views.iter().map(|v|{
        let a=&upstream.iter().find(|(k,_)|k==v).unwrap().1;
        let b=&occt.iter().find(|(k,_)|k==v).unwrap().1;
        let a_keys:BTreeSet<_>=a.iter().map(|c|(c.source,c.visible)).collect();
        let b_keys:BTreeSet<_>=b.iter().map(|c|(c.source,c.visible)).collect();
        let a_class:BTreeSet<_>=a.iter().map(|c|(c.source,c.visible,format!("{:?}",c.class))).collect();
        let b_class:BTreeSet<_>=b.iter().map(|c|(c.source,c.visible,format!("{:?}",c.class))).collect();
        let a_stats=stats(a); let b_stats=stats(b);
        let bounds_delta=(|| {
            let mut delta=0.0_f64;
            for end in 0..2 { for axis in 0..2 {
                let x=a_stats["bounds_mm"][end][axis].as_f64()?;
                let y=b_stats["bounds_mm"][end][axis].as_f64()?;
                delta=delta.max((x-y).abs());
            }}
            Some(delta)
        })();
        let publication=crate::drawing_engine::preserve_native_curves(a,*v);
        let publication_pass=!a.is_empty() && publication.as_ref().is_ok_and(|(curves,_)|
            curves.len()==a.len() && curves.iter().zip(a).all(|(mapped,raw)|
                mapped.source==raw.source && mapped.view==*v &&
                mapped.source_entities.as_slice()==[raw.source] &&
                mapped.source_segments.as_slice()==[raw.id] && mapped.points==raw.points &&
                mapped.line_class.is_hidden()==!raw.visible &&
                mapped.original_segment_count==1 &&
                mapped.source_topology_ids.as_slice()==[match raw.source {
                    crate::machining::legacy_quiddity::ProjectionSource::Edge(id) |
                    crate::machining::legacy_quiddity::ProjectionSource::Face(id) => id,
                }] &&
                mapped.exact==raw.exact &&
                matches!((raw.class, mapped.line_class),
                    (crate::machining::legacy_quiddity::ProjectionCurveClass::Sharp, crate::drawing_engine::DrawingLineClass::VisibleSharp | crate::drawing_engine::DrawingLineClass::HiddenSharp) |
                    (crate::machining::legacy_quiddity::ProjectionCurveClass::Smooth, crate::drawing_engine::DrawingLineClass::VisibleSmooth | crate::drawing_engine::DrawingLineClass::HiddenSmooth) |
                    (crate::machining::legacy_quiddity::ProjectionCurveClass::Outline, crate::drawing_engine::DrawingLineClass::VisibleOutline | crate::drawing_engine::DrawingLineClass::HiddenOutline) |
                    (crate::machining::legacy_quiddity::ProjectionCurveClass::Other, crate::drawing_engine::DrawingLineClass::VisibleOther | crate::drawing_engine::DrawingLineClass::HiddenOther))));
        json!({"view":v.label(),"haecceity":a_stats,"occt":b_stats,
            "native_publication_preserved":publication_pass,
            "native_publication_error":publication.err(),
            "reference_nonempty":!b.is_empty(),
            "source_visibility_agreement":!a.is_empty() && !b.is_empty() && a_keys==b_keys,
            "source_class_agreement":!a.is_empty() && !b.is_empty() && a_class==b_class,
            "matched_source_visibility_count":a_keys.intersection(&b_keys).count(),
            "max_absolute_bounds_delta_mm":bounds_delta,
            "haecceity_only_source_visibility":a_keys.difference(&b_keys).map(|v|format!("{v:?}")).collect::<Vec<_>>(),
            "occt_only_source_visibility":b_keys.difference(&a_keys).map(|v|format!("{v:?}")).collect::<Vec<_>>(),
            "haecceity_only_source_class":a_class.difference(&b_class).map(|v|format!("{v:?}")).collect::<Vec<_>>(),
            "occt_only_source_class":b_class.difference(&a_class).map(|v|format!("{v:?}")).collect::<Vec<_>>()})
    }).collect();
    // Deterministic midpoint cut in source coordinates, if source vertices span Y.
    let mut lo=f64::INFINITY;let mut hi=f64::NEG_INFINITY;
    for v in &brep.vertices {lo=lo.min(v.point.0[1]);hi=hi.max(v.point.0[1]);}
    let section=if lo.is_finite() && hi.is_finite() && hi>lo {
        let origin=[0.,lo+(hi-lo)*0.5,0.];let normal=[0.,-1.,0.];
        let section=match mapped{Some(m)=>crate::upstream_hlr::project_part_section(&m.brep,&m.part,1.0,ProjectionView::Front,origin,normal),
            None=>crate::upstream_hlr::project_section(brep,scale,ProjectionView::Front,origin,normal,frames)};
        match section {
            Ok((curves,contours)) if !curves.is_empty() && !contours.is_empty() => {
                match crate::drawing_engine::preserve_native_curves(&curves,ProjectionView::Front) {
                    Ok((published,_))=> {
                        let contour_count=contours.len();
                        match crate::upstream_hlr::section_view_points(ProjectionView::Front, &contours)
                            .and_then(|paths| crate::drawing_engine::prepare_section_contours(paths, 1e-5)) {
                            Ok(cut)=>json!({"status":"available","projection":stats(&curves),
                                "contour_count":contour_count,"native_publication_count":published.len(),
                                "closed_loop_count":cut.closed_loops.len(),
                                "hatch_certified":cut.hatch_refusal.is_none() && !cut.closed_loops.is_empty(),
                                "hatch_refusal":cut.hatch_refusal}),
                            Err(e)=>json!({"status":"failed","error":e}),
                        }
                    },
                    Err(e)=>json!({"status":"failed","error":e}),
                }
            }
            Ok(_)=>json!({"status":"failed","error":"empty section projection or contour set"}),
            Err(e)=>json!({"status":"failed","error":e}),
        }
    } else {json!({"status":"unavailable","reason":"no finite Y span"})};
    json!({"status":"compared","haecceity_ms":upstream_ms,"occt_ms":occt_ms,
        "native_publication_preserved":rows.iter().all(|r|r["native_publication_preserved"]==true),
        "all_source_visibility_agreement":rows.iter().all(|r|r["source_visibility_agreement"]==true),
        "all_source_class_agreement":rows.iter().all(|r|r["source_class_agreement"]==true),
        "all_reference_nonempty":rows.iter().all(|r|r["reference_nonempty"]==true),
        "views":rows,"section":section,"accuracy_pass":null})
}

fn geometry(
    id: GeometryId, brep: &BRepTopology, scale: Option<f64>, compare_projection: bool, frames:&BRepParameterFrames, mapped:Option<&crate::step_upstream::MappedStep>,
    get_native: impl FnOnce() -> Result<NativeHlrInput, String>,
) -> Value {
    let (mut graph, isolation_report) = match BrepAag::build_isolated_components(brep) {
        Ok(value) => value,
        Err(reason) => {
            let mut row = failure(id.0, reason);
            row["structural_errors"] = json!(brep.validate_incidence().err()
                .unwrap_or_default().iter().map(|error| format!("{error:?}")).collect::<Vec<_>>());
            row["machining_recognition"] = json!({"status":"skipped_unisolatable_topology","feature_count":0,"metrics":null});
            return row;
        }
    };
    if !isolation_report.is_empty() {
        let errors=brep.validate_incidence().err().unwrap_or_default();
        let topology: Vec<topology_features::TopoGeomFeature> = Vec::new();
        let mut counts=BTreeMap::<String,usize>::new();
        let features:Vec<_>=topology.iter().map(|feature|{
            let class=format!("{:?}",feature.kind);
            *counts.entry(class.clone()).or_default()+=1;
            json!({"class":class,"entity_kind":feature.entity_kind,"entity_id":feature.entity_id.0,
                "related_ids":feature.related_entity_ids.iter().map(|id|id.0).collect::<Vec<_>>(),
                "detail":feature.detail})
        }).collect();
        let valid_faces=graph.nodes().len();
        let total_faces=brep.faces.len();
        let excluded_faces=total_faces.saturating_sub(valid_faces);
        return json!({
            "geometry_id":id.0,"structure_pass":false,"partial_analysis":true,
            "native_identity_verified":false,"native_adjacency_complete":false,
            "source_face_count":total_faces,"valid_face_count":valid_faces,"excluded_face_count":excluded_faces,
            "invalid_face_coverage":if total_faces>0 {excluded_faces as f64/total_faces as f64} else {1.0},
            "connected_components":graph.components().values().copied().collect::<BTreeSet<_>>().len(),
            "structural_errors":errors.iter().map(|error|format!("{error:?}")).collect::<Vec<_>>(),
            "isolation_diagnostics":isolation_report,
            "topology_recognition":{"status":"skipped_incomplete_source","feature_count":features.len(),
                "class_counts":counts,"features":features,
                "metrics":{"precision":null,"recall":null,"f1":null,"face_iou":null}},
            "machining_recognition":{"status":"skipped_incomplete_topology","feature_count":0,
                "reason":"Incomplete source B-Rep is not eligible for machining recognition",
                "metrics":{"precision":null,"recall":null,"f1":null,"face_iou":null}},
            "accuracy_metrics":null
        });
    }
    if let Err(error) = audit_graph(brep, &graph) { return failure(id.0, error); }
    let coverage = brep.parametric_trim_report();
    let strict_errors = brep.validate().err().unwrap_or_default();
    let strict_findings: Vec<_> = strict_errors.iter().map(|error| format!("{error:?}")).collect();

    let mut diagnostics = Vec::new();
    let native = get_native().and_then(|native| {
        verify_recovered_native_identity(brep, &native)?;
        Ok(native)
    });
    let native = match native {
        Ok(native) => Some(native),
        Err(reason) => { diagnostics.push(format!("native identity/recovery: {reason}")); None }
    };
    let mut native_complete = false;
    if let Some(native) = &native {
        match classify_occt_adjacencies(&native.solids, &native.shells, &native.occt_edge_ids) {
            Ok(values) if values.len() == graph.edges().len()
                && graph.edges().keys().all(|key| values.contains_key(key)) => {
                graph.set_dihedrals(&values, DihedralSource::Occt);
                native_complete = true;
            }
            Ok(_) => diagnostics.push("native edge classification coverage is incomplete".into()),
            Err(reason) => diagnostics.push(format!("native edge classification: {reason}")),
        }
    }

    let recognition = scale.filter(|v| v.is_finite() && *v > 0.0).and_then(|scale| {
        let result=match mapped{Some(m)=>legacy_quiddity::recognize_mapped_part(&m.brep,&m.graph,&m.part,1.0,
            vec!["Original STEP reader; independently verified source IDs".into()]),
            None=>legacy_quiddity::recognize_brep_with_frames(brep,&graph,scale,None,frames)};
        match result {
            Ok(result) => { diagnostics.extend(result.diagnostics.iter().cloned()); Some(result) },
            Err(error) => { diagnostics.push(error); None }
        }
    });
    let machining = recognition.as_ref().map(|result| {
        let mut export = upstream_evaluation_export(result, id);
        if let Some(step) = mapped {
            match legacy_quiddity::step_feature_inventory(step, id, result) {
                Ok(inventory) => export["step_feature_inventory"] = inventory,
                Err(reason) => {
                    diagnostics.push(format!("STEP 特征身份映射：{reason}"));
                    export["step_feature_inventory_error"] = json!(reason);
                    export["complete"] = json!(false);
                }
            }
        }
        export
    }).unwrap_or(Value::Null);
    let topology = recognition.map(|result|result.topo_features).unwrap_or_default();
    let mut topology_counts = BTreeMap::<String, usize>::new();
    let topology_features: Vec<_> = topology.iter().map(|feature| {
        let class = format!("{:?}", feature.kind);
        *topology_counts.entry(class.clone()).or_default() += 1;
        json!({"class": class, "entity_kind": feature.entity_kind, "entity_id": feature.entity_id.0,
            "related_ids": feature.related_entity_ids.iter().map(|id| id.0).collect::<Vec<_>>(),
            "detail": feature.detail})
    }).collect();
    let mut edge_counts = BTreeMap::<String, usize>::new();
    for attribute in graph.edges().values() {
        *edge_counts.entry(format!("{:?}", attribute.topology)).or_default() += 1;
    }
    let mut dihedral_counts = BTreeMap::<String, usize>::new();
    if native_complete {
        for kind in graph.dihedrals().values() {
            *dihedral_counts.entry(format!("{kind:?}")).or_default() += 1;
        }
    }
    let unknown_manifold: Vec<_> = graph.edges().iter().filter_map(|(&id, edge)| {
        (edge.topology == EdgeTopology::Manifold &&
            graph.dihedrals().get(&id).copied().unwrap_or(EdgeAdjacencyKind::Unknown) == EdgeAdjacencyKind::Unknown)
            .then_some(id.0)
    }).collect();
    let source_face_ids: Vec<_> = graph.nodes().keys().map(|id| id.0).collect();
    let source_edge_ids: Vec<_> = graph.edges().keys().map(|id| id.0).collect();
    let native_face_pairs = native.as_ref().map(|model| {
        graph.nodes().keys().map(|id| json!({"source_id":id.0,"occt_session_id":model.occt_face_ids[id]}))
            .collect::<Vec<_>>()
    });
    let native_edge_pairs = native.as_ref().map(|model| {
        graph.edges().keys().map(|id| json!({"source_id":id.0,"occt_session_id":model.occt_edge_ids[id]}))
            .collect::<Vec<_>>()
    });
    json!({
        "geometry_id": id.0, "structure_pass": true, "native_identity_verified": native.is_some(),
        "step_source_identity": mapped.map(|m|m.source_map()),
        "hlr_comparison": if compare_projection { compare_hlr(brep,scale,native.as_ref(),frames,mapped) } else { Value::Null },
        "native_adjacency_complete": native_complete,
        "faces": source_face_ids, "edges": source_edge_ids,
        "native_face_identity_session_only": native_face_pairs,
        "native_edge_identity_session_only": native_edge_pairs,
        "edge_topology_counts": edge_counts, "dihedral_counts": dihedral_counts,
        "source_trim_diagnostics": {
            "faces_without_one_closed_outer":graph.nodes().iter().filter_map(|(id,f)|(!f.trim.has_one_closed_outer()).then_some(id.0)).collect::<Vec<_>>(),
            "faces_with_ambiguous_boundary":graph.nodes().keys().filter(|&&id|graph.has_ambiguous_boundary(id)).map(|id|id.0).collect::<Vec<_>>(),
            "maximum_face_tolerance":graph.nodes().values().map(|f|f.tolerance).filter(|t|t.is_finite()).fold(0.0_f64,f64::max),
            "closed_edge_count":graph.edges().values().filter(|e|e.closed).count(),
        },
        "unknown_manifold_edge_ids": unknown_manifold,
        "connected_components": graph.components().values().copied().collect::<BTreeSet<_>>().len(),
        "face_pairs": graph.pairs().iter().map(|(&(a,b), edges)| json!({"a":a.0,"b":b.0,
            "edge_ids":edges.iter().map(|id|id.0).collect::<Vec<_>>() })).collect::<Vec<_>>(),
        "uv": {"coedge_uses":coverage.coedge_uses,"evaluable":coverage.evaluable,"missing":coverage.missing,
            "unavailable":coverage.unavailable,"invalid":coverage.invalid,"faces_without_explicit_loops":coverage.faces_without_explicit_loops,
            "strict_validation_findings":strict_findings},
        "topology_recognition": {"status":if topology_features.is_empty() {"unavailable"} else {"mapped_upstream"},"feature_count":topology_features.len(),"class_counts":topology_counts,"features":topology_features,
            "metrics":{"precision":null,"recall":null,"f1":null,"face_iou":null}},
        "machining_recognition": {"status":if machining.is_null() {"skipped_or_failed_upstream"} else if machining["complete"].as_bool()==Some(true) {"complete"} else {"incomplete_upstream"},
            "feature_count":machining.get("features").and_then(Value::as_array).map_or(0,|items|items.len()),
            "result":machining,"metrics":{"precision":null,"recall":null,"f1":null,"face_iou":null}},
        "diagnostics": diagnostics,
        "accuracy_metrics": null
    })
}

fn recover(document: &Document, id: GeometryId, brep: &BRepTopology) -> Result<NativeHlrInput, String> {
    let frames = BRepParameterFrames::from_document(document, id)?;
    let recovered = cad_ir_consumer::kernel_neutral_brep::recover_brep_with_frames(
        brep, &frames, cad_ir_consumer::kernel_neutral_brep::RecoveryOptions::default())?;
    Ok(NativeHlrInput { solids: recovered.solids, shells: recovered.shells,
        occt_face_ids: recovered.face_ids, occt_edge_ids: recovered.edge_ids })
}

fn audit_case(path: &Path, compare_projection:bool) -> Result<Vec<Value>, String> {
    let extension = path.extension().and_then(|s| s.to_str()).unwrap_or("").to_ascii_lowercase();
    if extension == "stp" || extension == "step" {
        let mut file = File::open(path).map_err(|e| e.to_string())?;
        let xde = Solid::read_step_assembly_instances(&mut file).map_err(|e| format!("STEP/XDE: {e:?}"))?;
        let mut engine=crate::step_upstream::StepEngine::open(path,true)?;
        let mut definition_placements=std::collections::HashMap::<usize,Vec<cadrum::DMat4>>::new();
        for node in &xde.nodes {
            if let Some(id)=node.definition_id {
                definition_placements.entry(id).or_default().push(node.transform);
            }
        }
        let mut rows = Vec::new();
        let mut next_id = 1_u64;
        for definition in &xde.definitions {
            for (solid_index, solid) in definition.solids.iter().enumerate() {
                let id = GeometryId(next_id);
                next_id += 1;
                let mut row = match crate::step_snapshot::extract(solid) {
                    Ok(snapshot) => match engine.map(&snapshot.brep,&crate::step_upstream::definition_reference(&snapshot,definition.id,solid_index,definition.solids.len(),
                        definition_placements.get(&definition.id).map(Vec::as_slice).unwrap_or_default())){
                        Ok(mapped)=>geometry(id, &snapshot.brep, Some(1.0), compare_projection, &snapshot.frames, Some(&mapped), || Ok(NativeHlrInput {
                            solids: vec![solid.shallow()], shells: vec![],
                            occt_face_ids: snapshot.faces.clone(), occt_edge_ids: snapshot.edges.clone(),
                        })),
                        Err(error)=>failure(id.0,error),
                    },
                    Err(error) => failure(id.0, error),
                };
                row["step_definition_id"] = json!(definition.id);
                row["step_solid_index"] = json!(solid_index);
                row["step_occurrence_count"]=json!(definition_placements.get(&definition.id).map_or(0,Vec::len));
                rows.push(row);
            }
        }
        return Ok(rows);
    }

    let document = match extension.as_str() {
        "sldprt" | "sldasm" => cad_ir::adapters::solidworks::import_solidworks_file(path)
            .map_err(|e| format!("SolidWorks: {e}"))?,
        "ipt" | "iam" => cad_ir::adapters::inventor::read_file_document(path)
            .map_err(|e| format!("Inventor: {e}"))?,
        _ => return Err(format!("unsupported format: {extension}")),
    };
    let scale = document.units.convert_length(1.0, UnitSystem::Millimeter);
    let mut entries: Vec<_> = document.geometries.iter().collect();
    entries.sort_by_key(|(id, _)| id.0);
    Ok(entries.into_iter().map(|(&id, source)| {
        let (GeometryData::BRep(brep) | GeometryData::Hybrid { brep, .. }) = &source.data else {
            return failure(id.0, "no exact B-Rep; mesh/faceted recognition prohibited".into());
        };
        let frames=match BRepParameterFrames::from_document(&document,id) {Ok(f)=>f,Err(error)=>return failure(id.0,error)};
        geometry(id, brep, scale, compare_projection, &frames, None, || recover(&document, id, brep))
    }).collect())
}

pub(crate) fn run(manifest: &Path, output: &Path, compare_projection:bool) -> Result<(), String> {
    if output.exists() { return Err("audit output already exists; choose a fresh path".into()); }
    let data: Value = serde_json::from_slice(&std::fs::read(manifest).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    let cases = data.get("cases").and_then(Value::as_array).ok_or("expected cases array")?;
    if cases.is_empty() { return Err("no cases".into()); }
    let base = manifest.parent().unwrap_or_else(|| Path::new("."));
    let mut seen = BTreeSet::new();
    let mut jobs = Vec::new();
    for case in cases {
        let id = case.get("case_id").and_then(Value::as_str).filter(|id| !id.is_empty()).ok_or("missing case_id")?;
        if !seen.insert(id) { return Err(format!("duplicate case_id: {id}")); }
        let path = case.get("path").and_then(Value::as_str).ok_or("missing path")?;
        jobs.push((id, base.join(path)));
    }
    let mut reports = Vec::new();
    let (mut total, mut passed, mut native_verified, mut native_adjacency) = (0usize, 0usize, 0usize, 0usize);
    let mut failed_cases = 0usize;
    let mut hlr_compared=0usize;
    let mut hlr_preserved=0usize;
    let mut hlr_source_agreement=0usize;
    let mut hlr_class_agreement=0usize;
    let mut hlr_reference_nonempty=0usize;
    let mut hlr_section_hatch_certified=0usize;
    let (mut recognized,mut recognized_topology,mut step_total,mut step_placement_verified,mut step_recognized)=(0usize,0usize,0usize,0usize,0usize);
    let mut failed_recognition_cases=0usize;
    for (case_id, path) in jobs {
        let is_step=path.extension().and_then(|s|s.to_str()).is_some_and(|s|s.eq_ignore_ascii_case("step")||s.eq_ignore_ascii_case("stp"));
        match audit_case(&path, compare_projection) {
            Ok(rows) if !rows.is_empty() => {
                let structure_pass = rows.iter().all(|row| row["structure_pass"].as_bool() == Some(true));
                if !structure_pass { failed_cases += 1; }
                total += rows.len();
                hlr_compared += rows.iter().filter(|row|row["hlr_comparison"]["status"]=="compared" && row["hlr_comparison"]["section"]["status"]=="available").count();
                hlr_preserved += rows.iter().filter(|r|r["hlr_comparison"]["native_publication_preserved"]==true).count();
                hlr_source_agreement += rows.iter().filter(|r|r["hlr_comparison"]["all_source_visibility_agreement"]==true).count();
                hlr_class_agreement += rows.iter().filter(|r|r["hlr_comparison"]["all_source_class_agreement"]==true).count();
                hlr_reference_nonempty += rows.iter().filter(|r|r["hlr_comparison"]["all_reference_nonempty"]==true).count();
                hlr_section_hatch_certified += rows.iter().filter(|r|r["hlr_comparison"]["section"]["hatch_certified"]==true).count();
                passed += rows.iter().filter(|row| row["structure_pass"].as_bool() == Some(true)).count();
                native_verified += rows.iter().filter(|row| row["native_identity_verified"].as_bool() == Some(true)).count();
                native_adjacency += rows.iter().filter(|row| row["native_adjacency_complete"].as_bool() == Some(true)).count();
                let machining_count=rows.iter().filter(|r|r["machining_recognition"]["status"]=="complete").count();
                let topology_count=rows.iter().filter(|r|r["topology_recognition"]["status"]=="mapped_upstream").count();
                recognized+=machining_count;
                recognized_topology+=topology_count;
                let mut placements_complete=true;
                if is_step {
                    step_total+=rows.len();
                    let count=rows.iter().filter(|r|r["step_source_identity"]["definition_placements_verified"].as_bool()==Some(true)).count();
                    step_placement_verified+=count;
                    step_recognized+=machining_count;
                    placements_complete=count==rows.len();
                }
                let recognition_complete=machining_count==rows.len()&&topology_count==rows.len()&&placements_complete;
                if !recognition_complete{failed_recognition_cases+=1;}
                reports.push(json!({"case_id":case_id,"path":path,"structure_pass":structure_pass,
                    "recognition_complete":recognition_complete,"machining_complete_count":machining_count,
                    "topology_mapped_count":topology_count,"geometries":rows}));
            }
            Ok(_) => {
                failed_cases += 1;
                failed_recognition_cases+=1;
                reports.push(json!({"case_id":case_id,"path":path,"structure_pass":false,"error":"no geometry definitions"}));
            }
            Err(error) => {
                failed_cases += 1;
                failed_recognition_cases+=1;
                reports.push(json!({"case_id":case_id,"path":path,"structure_pass":false,"error":error}));
            }
        }
    }
    let result = json!({"schema":"drafton.aag-audit.v1","geometry_total":total,"structure_passed":passed,
        "native_identity_verified":native_verified,"native_adjacency_complete":native_adjacency,
        "failed_cases":failed_cases,
        "recognition_failed_cases":failed_recognition_cases,
        "machining_complete":recognized,"topology_mapped":recognized_topology,
        "step_geometry_total":step_total,"step_definition_placements_verified":step_placement_verified,
        "step_machining_complete":step_recognized,
        "all_recognition_complete":total>0&&failed_recognition_cases==0&&recognized==total&&recognized_topology==total,
        "hlr_comparison_requested":compare_projection,"hlr_and_section_available":hlr_compared,
        "all_hlr_available":compare_projection && total>0 && failed_cases==0 && hlr_compared==total,
        "hlr_native_publication_preserved":hlr_preserved,
        "hlr_source_visibility_agreement":hlr_source_agreement,
        "hlr_source_class_agreement":hlr_class_agreement,
        "hlr_reference_nonempty":hlr_reference_nonempty,
        "hlr_section_hatch_certified":hlr_section_hatch_certified,
        "all_hlr_section_hatch_certified":compare_projection && total>0 && failed_cases==0 && hlr_section_hatch_certified==total,
        "all_hlr_source_visibility_agreement":compare_projection && total>0 && failed_cases==0 && hlr_source_agreement==total,
        "all_hlr_source_class_agreement":compare_projection && total>0 && failed_cases==0 && hlr_class_agreement==total,
        "all_hlr_reference_nonempty":compare_projection && total>0 && failed_cases==0 && hlr_reference_nonempty==total,
        "all_hlr_native_publication_preserved":compare_projection && total>0 && failed_cases==0 && hlr_preserved==total,
        "occt_hlr_removal_ready":false,
        "failure_coverage":if total>0 {(total.saturating_sub(passed)) as f64/total as f64} else {1.0},
        "all_structure_pass":total>0 && failed_cases==0 && passed==total,
        "all_native_adjacency_complete":total>0 && failed_cases==0 && native_adjacency==total,
        "accuracy_metrics":null,"cases":reports});
    let mut file = std::fs::OpenOptions::new().write(true).create_new(true).open(output).map_err(|e| e.to_string())?;
    serde_json::to_writer_pretty(&mut file, &result).map_err(|e| e.to_string())?;
    file.flush().map_err(|e| e.to_string())?;
    if failed_cases == 0 && failed_recognition_cases==0 && passed == total && native_adjacency == total && total > 0 && (!compare_projection || (hlr_compared==total && hlr_preserved==total && hlr_reference_nonempty==total)) { Ok(()) }
    else { Err("AAG structure, recognition, native evidence or requested HLR comparison incomplete; inspect audit JSON".into()) }
}
