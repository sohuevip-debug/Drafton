#![cfg_attr(target_os = "windows", windows_subsystem = "windows")]
use cadrum::{DVec3, Mesh, Solid};
use eframe::egui::{self, Color32, PaintCallbackInfo, Pos2, Rect, Sense, Vec2};
use egui_wgpu::{Callback, CallbackResources, CallbackTrait};
use std::f64::consts::{FRAC_PI_2, PI};
use std::fs::File;
use std::io::Cursor;
use std::path::PathBuf;
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use cad_ir::{Document, PropertyValue, UnitSystem};
mod topology;
mod machining;
mod drawing_engine;
mod drawing_sheet;
mod drawing_workspace;
mod drawing_document;
mod drawing_export;
mod drawing_review;
mod drawing_spec;
mod drawing_manual;
mod drawing_requirements;
mod native_pmi;
mod native_feature_notes;
mod upstream_hlr;
mod step_snapshot;
mod step_upstream;
mod step_ir_import;
mod face_alignment;
mod aag_audit;
mod aag_recognition;
mod native_recognition;
mod native_feature_document;
mod dfm;
mod ai;
mod exact_geometry;
mod tolerance_export;

use topology::{brep_aag, topology_features};
use machining::legacy_quiddity;
use legacy_quiddity::{
    BRepProjectedCurve, DrawingAnnotationCandidate, FeatureCategory, ProjectionSource, ProjectionView, RecognizedFeature,
};
use drawing_engine::{DrawingLineClass, DrawingTolerance, DrawingView};
use drawing_sheet::{Paper, SheetInput, SheetOptions, SheetScale};
use cad_ir_consumer::{
    consume as consume_ir_document, ConsumedExactGeometry, ConsumedModelRef, ConsumedScene,
};

/// Apply an IR placed-instance transform to a local OCCT solid for STEP export.
/// STEP output is millimetre-based here; unsupported affine transforms are rejected
/// instead of silently exporting local-space or distorted geometry.
fn draw_projection_preview(ui: &mut egui::Ui, projection: &ModelProjectionView) {
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    {
        let mut include = |point: [f64; 2]| {
            for axis in 0..2 {
                min[axis] = min[axis].min(point[axis]);
                max[axis] = max[axis].max(point[axis]);
            }
        };
        for curve in &projection.curves {
            for point in &curve.points { include(*point); }
        }
        for annotation in &projection.annotations {
            include(annotation.anchor);
            for point in &annotation.geometry { include(*point); }
        }
    }
    if !min.iter().chain(max.iter()).all(|value| value.is_finite()) {
        ui.label("当前视图没有可绘制的投影曲线或标注候选。");
        return;
    }
    let width = (max[0] - min[0]).max(1.0e-6);
    let height = (max[1] - min[1]).max(1.0e-6);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(320.0, 190.0), Sense::hover());
    let painter = ui.painter_at(rect);
    let margin = 14.0;
    let scale = ((rect.width() - margin * 2.0) / width as f32)
        .min((rect.height() - margin * 2.0) / height as f32);
    let center = [(min[0] + max[0]) * 0.5, (min[1] + max[1]) * 0.5];
    let map = |point: [f64; 2]| -> Pos2 {
        Pos2::new(
            rect.center().x + ((point[0] - center[0]) as f32) * scale,
            rect.center().y - ((point[1] - center[1]) as f32) * scale,
        )
    };
    painter.text(
        rect.left_top() + Vec2::splat(6.0),
        egui::Align2::LEFT_TOP,
        projection.view.label(),
        egui::FontId::proportional(12.0),
        Color32::DARK_GRAY,
    );
    for curve in &projection.drawing.curves {
        let color = match curve.line_class {
            DrawingLineClass::VisibleOutline => Color32::from_gray(25),
            DrawingLineClass::VisibleSharp => Color32::from_gray(55),
            DrawingLineClass::VisibleSmooth => Color32::from_gray(95),
            DrawingLineClass::VisibleOther => Color32::from_gray(65),
            DrawingLineClass::HiddenOutline
            | DrawingLineClass::HiddenSharp
            | DrawingLineClass::HiddenSmooth
            | DrawingLineClass::HiddenOther => Color32::from_gray(175),
        };
        let dash = curve.line_class.is_hidden();
        for (segment_index, pair) in curve.points.windows(2).enumerate() {
            if dash && segment_index % 2 == 1 { continue; }
            painter.line_segment([map(pair[0]), map(pair[1])], egui::Stroke::new(1.0, color));
        }
    }
    for annotation in &projection.annotations {
        let color = Color32::from_rgb(30, 110, 210);
        for pair in annotation.geometry.chunks_exact(2) {
            painter.line_segment([map(pair[0]), map(pair[1])], egui::Stroke::new(1.1, color));
        }
        if !annotation.text.is_empty() {
            painter.text(
                map(annotation.anchor),
                egui::Align2::LEFT_TOP,
                &annotation.text,
                egui::FontId::proportional(10.0),
                color,
            );
        }
    }
}

fn project_geometry_views(
    brep: &cad_ir::topology::BRepTopology,
    unit_scale_to_mm: f64,
    geometry_id: cad_ir::GeometryId,
    native: Option<&NativeHlrInput>,
    diagnostics: &mut Vec<String>,
    frames:&cad_ir::topology::BRepParameterFrames,
    mapped:Option<&step_upstream::MappedStep>,
) -> Vec<ModelProjectionView> {
    let views = ProjectionView::ALL;
    let primary=if let Some(mapped)=mapped{
        upstream_hlr::project_part_views(&mapped.brep,&mapped.part,&views,&[])
    }else{upstream_hlr::project_views(brep,unit_scale_to_mm,&views,frames)};
    let (backend, result) = match primary {
        Ok(result) => ("Haecceity", Ok(result)),
        Err(error) => {
            diagnostics.push(format!("Geometry {}：Haecceity HLR 拒绝输入：{error}", geometry_id.0));
            let Some(native) = native else { return Vec::new(); };
            ("OCCT fallback", drawing_engine::project_occt_views_with_source(
                &native.solids, &native.shells, &native.occt_edge_ids,
                &native.occt_face_ids, unit_scale_to_mm, &views,
            ))
        }
    };
    match result {
        Ok(projected) => projected.into_iter()
            .map(|(view, curves)| {
                let publication = if backend == "Haecceity" {
                    drawing_engine::preserve_native_curves(&curves, view)
                } else {
                    drawing_engine::clean_curves(curves.clone(), view, DrawingTolerance::default())
                };
                let (cleaned, mut drawing_diagnostics) = match publication {
                    Ok(result) => result,
                    Err(error) => {
                        diagnostics.push(format!("Geometry {} / {}：投影曲线发布失败：{error}", geometry_id.0, view.label()));
                        (Vec::new(), drawing_engine::DrawingDiagnostics::default())
                    }
                };
                // Ordinary native HLR comprises independent visibility intervals,
                // not a single planar boundary. Do not reconstruct artificial loops.
                // The actual section boundary is handled only by the section exporter.
                let (closed_loops, open_chains, branched_nodes) =if backend=="Haecceity"{
                    (Vec::new(),0,0)
                }else{
                    match drawing_engine::find_closed_loops(&cleaned, DrawingTolerance::default().endpoint_mm) {
                        Ok(result) => result,
                        Err(error) => {
                            diagnostics.push(format!("Geometry {} / {}：EdgeWalker 失败：{error}", geometry_id.0, view.label()));
                            (Vec::new(), 0, 0)
                        }
                    }
                };
                drawing_diagnostics.messages.push(format!("HLR backend: {backend}; exact intervals: {}/{}", curves.iter().filter(|c|c.exact.is_some()).count(), curves.len()));
                drawing_diagnostics.closed_loops = closed_loops.len();
                drawing_diagnostics.open_chains = open_chains;
                drawing_diagnostics.branched_nodes = branched_nodes;
                if branched_nodes > 0 {
                    drawing_diagnostics.messages.push(format!("存在 {branched_nodes} 个分叉节点；未强制闭合。"));
                }
                let drawing = DrawingView {
                    view: Some(view),
                    curves: cleaned,
                    closed_loops,
                    diagnostics: drawing_diagnostics,
                };
                ModelProjectionView { view, curves, drawing, annotations: Vec::new() }
            })
            .collect(),
        Err(error) => {
            diagnostics.push(format!("Geometry {}：备用 OCCT HLR 失败：{error}", geometry_id.0));
            Vec::new()
        }
    }
}

fn place_ir_solid_for_step(solid: &Solid, exact: &ConsumedExactGeometry) -> Result<Solid, String> {
    let unit_scale = exact.unit_scale_to_mm
        .filter(|value| value.is_finite() && *value > 0.0)
        .ok_or_else(|| format!("Geometry {:?} has unknown/invalid units; STEP export would require guessing.", exact.geometry_id))?;
    let matrix = cadrum::DMat4::from_scale(cadrum::DVec3::splat(unit_scale))
        * cadrum::DMat4::from_cols_array(&exact.world_transform.matrix);
    if !matrix.is_finite() {
        return Err(format!("Geometry {:?} has a non-finite placement matrix.", exact.geometry_id));
    }
    let (scale, rotation, translation) = matrix.to_scale_rotation_translation();
    if !scale.is_finite() || !rotation.is_finite() || !translation.is_finite() || scale.min_element() <= 0.0 {
        return Err(format!("Geometry {:?} has a reflected or invalid affine placement; STEP export was stopped.", exact.geometry_id));
    }
    let tolerance = scale.abs().max_element().max(1.0) * 1.0e-9;
    if (scale.x - scale.y).abs() > tolerance || (scale.x - scale.z).abs() > tolerance {
        return Err(format!("Geometry {:?} uses non-uniform scale; cadrum Solid cannot safely represent it for STEP export.", exact.geometry_id));
    }
    let recomposed = cadrum::DMat4::from_scale_rotation_translation(scale, rotation, translation);
    let original = matrix.to_cols_array();
    let rebuilt = recomposed.to_cols_array();
    // Check the linear block independently of translation: a very distant
    // instance must not make a sheared basis look numerically acceptable.
    let linear_error = [0usize, 1, 2, 4, 5, 6, 8, 9, 10].iter()
        .map(|index| (original[*index] - rebuilt[*index]).abs())
        .fold(0.0_f64, f64::max);
    let linear_magnitude = [0usize, 1, 2, 4, 5, 6, 8, 9, 10].iter()
        .map(|index| original[*index].abs())
        .fold(1.0_f64, f64::max);
    let affine_error = (original[3].abs()).max(original[7].abs())
        .max(original[11].abs()).max((original[15] - 1.0).abs());
    if linear_error > 1.0e-9 * linear_magnitude || affine_error > 1.0e-10 {
        return Err(format!("Geometry {:?} has shear or a non-decomposable affine placement; STEP export was stopped.", exact.geometry_id));
    }
    let mut placed = if (scale.x - 1.0).abs() > 1.0e-12 {
        solid.scale(DVec3::ZERO, scale.x)
    } else { solid.clone() };
    let (axis, angle) = rotation.to_axis_angle();
    if angle.abs() > 1.0e-12 { placed = placed.rotate(DVec3::ZERO, axis, angle); }
    if translation.length_squared() > 1.0e-24 { placed = placed.translate(translation); }
    Ok(placed)
}

fn startup_log(message: &str) {
    use std::io::Write;
    let path = std::env::temp_dir().join("Drafton-startup.log");
    if let Ok(mut file) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(file, "[{}] {}", chrono_free_timestamp(), message);
    }
}

fn chrono_free_timestamp() -> String {
    // Wall-clock timestamps make startup logs easier to correlate with Windows events.
    format!("{:?}", std::time::SystemTime::now())
}

#[cfg(target_os = "windows")]
fn show_startup_error(message: &str) {
    let title: Vec<u16> = "Drafton 启动失败".encode_utf16().chain(std::iter::once(0)).collect();
    let body: Vec<u16> = message.encode_utf16().chain(std::iter::once(0)).collect();
    #[link(name = "user32")]
    unsafe extern "system" {
        fn MessageBoxW(
            hwnd: *mut std::ffi::c_void,
            text: *const u16,
            caption: *const u16,
            kind: u32,
        ) -> i32;
    }
    unsafe {
        MessageBoxW(std::ptr::null_mut(), body.as_ptr(), title.as_ptr(), 0x10);
    }
}

// Evaluation uses the same upstream result as the interactive viewport.
pub(crate) fn upstream_evaluation_export(recognition: &legacy_quiddity::BRepRecognition,
    geometry_id: cad_ir::GeometryId) -> serde_json::Value {
    let features: Vec<_> = recognition.features.iter().map(|f| serde_json::json!({
        "family": f.family, "evidence_index": f.native_recognition_id.is_none().then_some(f.evidence_index),
        "adapter_record_index": f.evidence_index,
        "native_recognition_id": f.native_recognition_id,
        "native_recognition_member_ids": f.native_recognition_member_ids,
        "family_record_index": f.family_record_index,
        "defining_face_indices": f.defining_face_indices,
        "constituent_face_indices": f.constituent_face_indices,
        "host_face_indices": f.host_face_indices,
        "instance_face_group_indices": f.instance_face_group_indices,
        "defining_edge_indices":f.defining_edge_indices,
        "defining_edges":f.defining_edges.iter().map(|id|id.0).collect::<Vec<_>>(),
        "defining_faces": f.defining_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
        "constituent_faces": f.constituent_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
        "host_faces": f.host_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
        "instance_face_groups": f.instance_face_groups.iter().map(|g|g.iter().map(|id|id.0).collect::<Vec<_>>()).collect::<Vec<_>>(),
        "parameters": f.parameters,
        "native_member_evidence_indices": f.native_member_evidence_indices,
        "relations":f.relations.iter().map(|r|serde_json::json!({"kind":format!("{:?}",r.kind),
            "related_evidence_indices":r.related_feature_indices.iter().filter_map(|i|recognition.features.get(*i).and_then(|f|f.native_recognition_id.is_none().then_some(f.evidence_index))).collect::<Vec<_>>(),
            "related_native_recognition_ids":r.related_feature_indices.iter().filter_map(|i|recognition.features.get(*i).and_then(|f|f.native_recognition_id.as_deref())).collect::<Vec<_>>() })).collect::<Vec<_>>(),
    })).collect();
    let support:Vec<_>=recognition.supporting_evidence.iter().map(|f|serde_json::json!({
        "family":f.family,"evidence_index":f.evidence_index,"family_record_index":f.family_record_index,
        "record":f.record,"defining_face_indices":f.defining_face_indices,
        "constituent_face_indices":f.constituent_face_indices,"host_face_indices":f.host_face_indices,
        "instance_face_group_indices":f.instance_face_group_indices,
        "defining_faces":f.defining_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
        "constituent_faces":f.constituent_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
        "host_faces":f.host_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
        "instance_face_groups":f.instance_face_groups.iter().map(|g|g.iter().map(|id|id.0).collect::<Vec<_>>()).collect::<Vec<_>>(),
    })).collect();
    let topology:Vec<_>=recognition.topo_features.iter().map(|f|serde_json::json!({
        "kind":format!("{:?}",f.kind),"entity_id":f.entity_id.0,"entity_kind":f.entity_kind,
        "related_entity_ids":f.related_entity_ids.iter().map(|id|id.0).collect::<Vec<_>>(),
    })).collect();
    serde_json::json!({"schema":"drafton.quiddity-inventory.v1","engine":"quiddity",
        "geometry_id":geometry_id.0,"complete":recognition.original_inventory_parity.is_some() && recognition.recognizer_failure_count==0
            && recognition.native_supplemental_parity.as_ref().and_then(|r|r.get("complete")).and_then(serde_json::Value::as_bool)==Some(true),
        "evidence_complete":recognition.original_inventory_parity.as_ref().and_then(|r|r["original_recognizer_failure_count"].as_u64())==Some(0),
        "original_inventory_parity":recognition.original_inventory_parity,
        "native_supplemental_parity": recognition.native_supplemental_parity,
        "native_supplemental_publication_complete": recognition.native_supplemental_parity.as_ref().and_then(|r|r.get("complete")).and_then(serde_json::Value::as_bool).unwrap_or(false),
        "original_inventory_parity_verified":recognition.original_inventory_parity.is_some(),
        "features":features,"supporting_evidence":support,"topology_features":topology,
        "candidate_count":recognition.candidate_count,
        "rejected_candidate_count":recognition.rejected_candidate_count,
        "recognizer_failure_count":recognition.recognizer_failure_count,
        "topology_feature_count": recognition.topo_features.len(),
        "native_geometry_relation_coverage":serde_json::json!({
            "evaluated":recognition.topology.native_relations_evaluated,
            "eligible_faces":recognition.topology.native_relation_eligible_faces,
            "candidate_pairs":recognition.topology.native_relation_candidate_pairs,
            "checked_pairs":recognition.topology.native_relation_checked_pairs,
            "skipped_groups":recognition.topology.native_relation_skipped_groups,
            "published_relations":recognition.topology.native_relation_count,
            "complete":recognition.topology.native_relations_evaluated && recognition.topology.native_relation_skipped_groups==0}),
        "diagnostics":recognition.diagnostics})
}

// The manifest reports every input, including import/identity failures.
// No window, GPU resource or projection pipeline is initialized.
// Check namespaces without depending on native or source traversal order.
fn verify_native_identity(
    source:impl IntoIterator<Item=cad_ir::topology::TopologyId>,
    mapping:&std::collections::HashMap<cad_ir::topology::TopologyId,u64>,
    observed:impl IntoIterator<Item=u64>,
)->Result<(),String>{
    use std::collections::BTreeSet;
    let source:BTreeSet<_>=source.into_iter().collect();
    if source.is_empty()||mapping.keys().copied().collect::<BTreeSet<_>>()!=source{
        return Err("source identities missing or unexpected".into());
    }
    let targets:BTreeSet<_>=mapping.values().copied().collect();
    if targets.len()!=mapping.len(){return Err("ambiguous native identity".into());}
    let mut native=BTreeSet::new();
    for id in observed{if !native.insert(id){return Err("repeated native identity".into());}}
    if native!=targets{return Err("native identities missing or unexpected".into());}
    Ok(())
}

#[cfg(test)]
#[test]
fn evaluation_identity_rejects_missing_duplicate_and_foreign_ids(){
    use cad_ir::topology::TopologyId;
    use std::collections::HashMap;
    let source=[TopologyId(5),TopologyId(8)];
    let good=HashMap::from([(source[0],80),(source[1],50)]);
    assert!(verify_native_identity(source,&good,[50,80]).is_ok());
    assert!(verify_native_identity(source,&good,[80,50]).is_ok());
    assert!(verify_native_identity(source,&good,[50,50]).is_err());
    assert!(verify_native_identity(source,&good,[50,90]).is_err());
    assert!(verify_native_identity(source,&good,[50]).is_err());
    let bad=HashMap::from([(source[0],80),(source[1],80)]);
    assert!(verify_native_identity(source,&bad,[80]).is_err());
    let bad=HashMap::from([(source[0],80),(TopologyId(9),50)]);
    assert!(verify_native_identity(source,&bad,[50,80]).is_err());
}

/// Verify a recovered kernel model against its source B-Rep before using
/// OCCT identities for adjacency, HLR, highlighting or manufacturing evidence.
fn verify_recovered_native_identity(
    brep: &cad_ir::topology::BRepTopology,
    native: &NativeHlrInput,
) -> Result<(), String> {
    use std::collections::BTreeSet;
    let mut faces = BTreeSet::new();
    let mut edges = BTreeSet::new();
    for solid in &native.solids {
        for face in solid.iter_face() {
            if !faces.insert(face.id()) { return Err("repeated native solid Face".into()); }
        }
        for edge in solid.iter_edge() {
            if !edges.insert(edge.id()) { return Err("repeated native solid Edge".into()); }
        }
    }
    for shell in &native.shells {
        let mut shell_edges = BTreeSet::new();
        for face in shell.iter_face() {
            if !faces.insert(face.id()) { return Err("repeated native shell Face".into()); }
            shell_edges.extend(face.iter_edge().map(|edge| edge.id()));
        }
        for id in shell_edges {
            if !edges.insert(id) { return Err("repeated native shell Edge".into()); }
        }
    }
    verify_native_identity(brep.faces.iter().map(|face| face.id), &native.occt_face_ids, faces)
        .map_err(|error| format!("Face: {error}"))?;
    verify_native_identity(brep.edges.iter().map(|edge| edge.id), &native.occt_edge_ids, edges)
        .map_err(|error| format!("Edge: {error}"))?;
    Ok(())
}

/// Import a non-STEP CAD format through cad-IR and run the same B-Rep
/// topology/feature pipeline used by the GUI. Native OCCT face/edge evidence is
/// unavailable for these formats, so AAG dihedrals are classified by the
/// legacy Quiddity bridge from the kernel-neutral B-Rep itself. The resulting
/// inventory uses the same schema as the STEP path; `evidence_tier` records the
/// reduced provenance so callers never mistake it for OCCT-native evidence.
fn evaluate_ir_document(
    path:&std::path::Path,
    id:&str,
)->Result<serde_json::Value,String>{
    let document=cad_ir::formats::import_document(path)
        .map_err(|error|format!("cad-IR 导入失败：{error}"))?;
    let scale=document.units.convert_length(1.0,UnitSystem::Millimeter)
        .ok_or("源长度单位无法转换为毫米，拒绝按猜测单位识别")?;
    let mut breps:Vec<(cad_ir::GeometryId,&cad_ir::topology::BRepTopology)>=Vec::new();
    for (gid,geometry) in &document.geometries {
        match &geometry.data {
            cad_ir::GeometryData::BRep(brep)|cad_ir::GeometryData::Hybrid{brep,..}=>breps.push((*gid,brep)),
            _=>{},
        }
    }
    if breps.is_empty(){return Err("文档中没有可用于拓扑识别的解析 B-Rep（仅 Mesh/参数化几何）".into());}
    // Batch evaluation targets one reusable geometry definition per case,
    // mirroring the single-solid boundary of the STEP path.
    breps.sort_by_key(|(gid,_)|gid.0);
    let (gid,brep)=breps[0];
    let (graph,isolation)=brep_aag::BrepAag::build_isolated_components(brep)?;
    let diagnostics:Vec<String>=isolation.into_iter()
        .map(|detail|format!("AAG 隔离诊断：{detail}")).collect();
    if !diagnostics.is_empty(){
        let detail=diagnostics.join("；");
        return Err(format!("源 B-Rep 拓扑不完整（{}）；按 fail-closed 规则不发布部分特征",
            if detail.chars().count()>500{format!("{}…",detail.chars().take(500).collect::<String>())}else{detail}));
    }
    // Classify convex/concave/tangent dihedrals from the neutral B-Rep via the
    // legacy Quiddity bridge (DihedralSource::Legacy), never fabricating OCCT IDs.
    let frames=cad_ir::topology::BRepParameterFrames::from_document(&document,gid)?;
    let recognition=legacy_quiddity::recognize_brep_with_frames(brep,&graph,scale,None,&frames)?;
    let mut export=upstream_evaluation_export(&recognition,gid);
    export["case_id"]=serde_json::json!(id);
    export["source_native_face_bijection"]=serde_json::json!(false);
    export["source_native_edge_bijection"]=serde_json::json!(false);
    export["evidence_tier"]=serde_json::json!("haecceity-quiddity");
    export["source_format"]=serde_json::json!(format!("{:?}",document.source.format));
    export["topology_feature_count"]=serde_json::json!(recognition.topo_features.len());
    export["geometry_count"]=serde_json::json!(breps.len());
    export["dataset_face_alignment_verified"]=serde_json::json!(false);
    export["diagnostics"]=serde_json::json!(recognition.diagnostics);
    Ok(export)
}

/// Headless verification of the definition-sheet batch pipeline: loads STEP
/// solids through the same OCCT/XDE reader, maps each definition to the
/// original Haecceity Part, projects HLR views and builds one sheet per
/// definition (with projection-only fallback when native planning is unavailable).
fn batch_draw_check(step: &std::path::Path, out: &std::path::Path) -> Result<(), String> {
    let mut file = File::open(step).map_err(|e| format!("文件打开失败：{e}"))?;
    let assembly = Solid::read_step_assembly(&mut file).map_err(|e| format!("STEP/XDE 解析失败：{e:?}"))?;
    let solids: Vec<Solid> = assembly.solids.into_iter().map(|(_, solid)| solid).collect();
    if solids.is_empty() { return Err("STEP 文件中没有可用实体".into()); }
    std::fs::create_dir_all(out).map_err(|e| format!("创建输出目录失败：{e}"))?;
    let mut options = SheetOptions::drawing_defaults();
    // Optional headless knobs so the dimension-scheme / hole-table extras can
    // be exercised by the batch regression without the GUI.
    let scheme_env = std::env::var("DRAFTON_DRAW_SCHEME").ok().and_then(|v| drawing_spec::normalize_scheme(&v));
    let hole_env = std::env::var("DRAFTON_HOLE_TABLE").ok().and_then(|v| drawing_spec::normalize_hole_table(&v));
    if let Some(scheme) = &scheme_env { options.dimension_scheme = scheme.clone(); }
    if let Some(hole_table) = &hole_env { options.hole_table = hole_table.clone(); }
    let mut plain = options.clone();
    plain.annotations = false;
    plain.feature_reference_notes = false;
    plain.centerlines = scheme_env.is_some() || hole_env.is_some();
    let mut engine = step_upstream::StepEngine::open(step, false)?;
    let mut session = drawing_requirements::PartSession::new();
    let mut report = String::new();
    let mut review_log = String::new();
    let mut review_items = Vec::new();
    let (mut ok, mut fallback, mut fail) = (0usize, 0usize, 0usize);
    let (mut r_incomplete, mut r_decision, mut r_readability, mut r_advisory) = (0usize, 0usize, 0usize, 0usize);
    for (index, solid) in solids.iter().enumerate() {
        let id = cad_ir::GeometryId(index as u64 + 1);
        let title = format!("几何 {:03}", index + 1);
        let result = (|| -> Result<(drawing_workspace::Page, Option<String>), String> {
            let snapshot = step_snapshot::extract(solid).map_err(|e| format!("快照失败：{e}"))?;
            let mapped = engine.map(&snapshot.brep, &step_upstream::reference(&snapshot))?;
            let mut diagnostics = Vec::new();
            let views = project_geometry_views(&snapshot.brep, 1.0, id, None, &mut diagnostics, &snapshot.frames, Some(&mapped));
            if views.iter().all(|view| view.drawing.curves.is_empty()) {
                return Err(format!("无投影曲线：{}", diagnostics.join("; ")));
            }
            let inputs: Vec<_> = views.iter().map(|projection| {
                let backend = projection.drawing.diagnostics.messages.iter().find_map(|msg|
                    msg.strip_prefix("HLR backend: ").and_then(|s| s.split(';').next())).unwrap_or("未验证");
                SheetInput { view: projection.view, drawing: &projection.drawing, annotations: &[], backend, section: None }
            }).collect();
            let planned = (|| -> Result<drawing_workspace::Page, String> {
                let (inventory, _, _) = session.with_part(None, Some(solid), Some(step), id,
                    |brep, part| drawing_requirements::requirement_inventory(brep, part, id))?;
                drawing_sheet::preview_planned_sheet(&inputs, &options, &title, None, id.0, inventory)
            })();
            match planned {
                Ok(page) => Ok((page, None)),
                Err(reason) => drawing_sheet::preview_projection_sheet(&inputs, &plain, &title)
                    .map(|page| (page, Some(reason))),
            }
        })();
        match result {
            Ok((page, warning)) => {
                let review = drawing_review::review_sheet(&page, &options, &title);
                if let Some(reason) = warning {
                    fallback += 1;
                    report.push_str(&format!("{title}: FALLBACK {reason} | 检查：{}\n", review.summary_line()));
                } else {
                    ok += 1;
                    report.push_str(&format!("{title}: OK {} | 检查：{}\n", page.annotation_summary, review.summary_line()));
                }
                let prims = page.export_primitives(&[], 3.5, &[]);
                std::fs::write(out.join(format!("sheet_{:03}.svg", index + 1)), &page.svg).map_err(|e| format!("写入 SVG 失败：{e}"))?;
                std::fs::write(out.join(format!("sheet_{:03}.pdf", index + 1)), drawing_export::to_pdf(&prims)).map_err(|e| format!("写入 PDF 失败：{e}"))?;
                std::fs::write(out.join(format!("sheet_{:03}.dxf", index + 1)), drawing_export::to_dxf(&prims)).map_err(|e| format!("写入 DXF 失败：{e}"))?;
                r_incomplete += review.count(drawing_review::ReviewSeverity::Incomplete);
                r_decision += review.count(drawing_review::ReviewSeverity::Decision);
                r_readability += review.count(drawing_review::ReviewSeverity::Readability);
                r_advisory += review.count(drawing_review::ReviewSeverity::Advisory);
                review_log.push_str(&review.to_text(&title));
                review_log.push('\n');
                review_items.push(serde_json::json!({"sheet": format!("sheet_{:03}", index + 1), "title": title, "review": review.to_json()}));
            }
            Err(error) => {
                fail += 1;
                report.push_str(&format!("{title}: FAIL {error}\n"));
            }
        }
    }
    report.push_str(&format!("REVIEW incomplete={r_incomplete} decision={r_decision} readability={r_readability} advisory={r_advisory}\n"));
    report.push_str(&format!("TOTAL ok={ok} fallback={fallback} fail={fail}\n"));
    std::fs::write(out.join("report.txt"), &report).map_err(|e| e.to_string())?;
    std::fs::write(out.join("review.txt"), &review_log).map_err(|e| e.to_string())?;
    let acceptance = serde_json::json!({"schema":"drafton.batch-acceptance.v1","sheets":review_items.len(),"review_counts":{"incomplete":r_incomplete,"decision":r_decision,"readability":r_readability,"advisory":r_advisory},"items":review_items});
    std::fs::write(out.join("report.json"), serde_json::to_vec_pretty(&acceptance).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
    println!("{report}");
    Ok(())
}

fn evaluate_batch(manifest:&std::path::Path,output:&std::path::Path)->Result<(),String>{
    use std::collections::BTreeSet;
    let data:serde_json::Value=serde_json::from_slice(&std::fs::read(manifest).map_err(|e|e.to_string())?)
        .map_err(|e|e.to_string())?;
    let cases=data.get("cases").and_then(|v|v.as_array()).ok_or("expected cases array")?;
    if cases.is_empty(){return Err("empty batch".into());}
    let mut ids=BTreeSet::new();let mut jobs=Vec::new();
    for c in cases{
        let id=c.get("case_id").and_then(|v|v.as_str()).ok_or("missing case_id")?;
        if id.is_empty()||!id.bytes().all(|b|b.is_ascii_alphanumeric()||b==b'-'||b==b'_')||!ids.insert(id.to_ascii_lowercase()){
            return Err("invalid or duplicate case_id".into());
        }
        // "path" is the format-neutral field; "step" is kept for backward
        // compatibility with existing MFInstSeg manifests.
        let path=c.get("path").or_else(||c.get("step")).and_then(|v|v.as_str())
            .ok_or("missing path (or step) field")?;
        let base=manifest.parent().unwrap_or_else(||std::path::Path::new("."));
        let reference=match c.get("face_signatures"){
            Some(v)=>Some(base.join(v.as_str().ok_or("invalid face_signatures path")?)),None=>None,
        };
        jobs.push((id,base.join(path),reference));
    }
    std::fs::create_dir_all(output).map_err(|e|e.to_string())?;
    // Require a fresh output directory so previous inventories or alignments
    // cannot be mistaken for results of this run after an extraction failure.
    if std::fs::read_dir(output).map_err(|e|e.to_string())?.next().is_some(){
        return Err("evaluation output directory must be empty".into());
    }
    let mut rows=Vec::new();let mut all_complete=true;
    for (id,path,reference) in jobs{
        let result=(||->Result<serde_json::Value,String>{
            let is_step=path.extension().and_then(|s|s.to_str())
                .is_some_and(|s|s.eq_ignore_ascii_case("step")||s.eq_ignore_ascii_case("stp"));
            if !is_step {
                return evaluate_ir_document(&path,id);
            }
            let mut file=File::open(&path).map_err(|e|e.to_string())?;
            let mut assembly=Solid::read_step_assembly(&mut file).map_err(|e|format!("STEP: {e:?}"))?;
            if assembly.solids.len()!=1{return Err("expected a single STEP solid".into());}
            let (_,solid)=assembly.solids.pop().ok_or("missing STEP solid")?;
            let snapshot=step_snapshot::extract(&solid)?;
            let gid=cad_ir::GeometryId(1);
            // OCCT STEP reader uses millimetres. The snapshot was verified
            // against the same native entity, without cloning or tessellation.
            let scale=1.;
            let brep=&snapshot.brep;
            let graph=brep_aag::BrepAag::build(brep)?;
            verify_native_identity(graph.nodes().keys().copied(),&snapshot.faces,
                solid.iter_face().map(|face|face.id()))?;
            verify_native_identity(graph.edges().keys().copied(),&snapshot.edges,
                solid.iter_edge().map(|edge|edge.id()))?;
            let mut engine=step_upstream::StepEngine::open(&path,false)?;
            let mapped=engine.map(brep,&step_upstream::reference(&snapshot))?;
            let recognition=legacy_quiddity::recognize_mapped_part(&mapped.brep,&mapped.graph,&mapped.part,scale,
                vec!["Original Haecceity STEP reader; independently verified source IDs".into()])?;
            let mut export=upstream_evaluation_export(&recognition,gid);
            export["native_recognition_reference"]=legacy_quiddity::native_recognition_reference(&mapped.part,&recognition);
            match legacy_quiddity::step_feature_inventory(&mapped, gid, &recognition) {
                Ok(inventory) => export["step_feature_inventory"] = inventory,
                Err(reason) => {
                    export["step_feature_inventory_error"] = serde_json::json!(reason);
                    export["complete"] = serde_json::json!(false);
                }
            }
            export["case_id"]=serde_json::json!(id);
            export["source_native_face_bijection"]=serde_json::json!(true);
            export["source_native_edge_bijection"]=serde_json::json!(true);
            export["evidence_tier"]=serde_json::json!("haecceity-original-step-quiddity");
            export["source_format"]=serde_json::json!("Step");
            export["geometry_count"]=serde_json::json!(1);
            export["step_face_signatures"]=serde_json::json!(snapshot.signatures);
            export["step_source_identity"]=mapped.source_map();
            export["original_step_edge_bijection"]=serde_json::json!(mapped.part.edges.len()==mapped.brep.edges.len());
            export["native_only_pole_edge_count"]=serde_json::json!(mapped.brep.edges.len()-mapped.part.edges.len());
            // Complete means the adapter also passed the raw Evidence inventory audit.
            // This is mapping parity, not ground-truth machining accuracy.
            export["original_inventory_parity_verified"]=serde_json::json!(recognition.original_inventory_parity.is_some());
            export["dataset_face_alignment_verified"]=serde_json::json!(false);
            export["diagnostics"]=serde_json::json!(recognition.diagnostics);
            Ok(export)
        })();
        match result{
            Ok(mut export)=>{
                let alignment_required=reference.is_some();
                let mut alignment_file=None;let mut alignment_error=None;
                if let Some(reference)=reference{
                    let alignment=(||->Result<serde_json::Value,String>{
                        if export["step_face_signatures"].is_null(){
                            return Err("face_signatures 对齐依赖 STEP 原生面签名；非 STEP 格式（cad-IR 拓扑导入）暂不支持数据集标签面独立对齐".into());
                        }
                        let reference:serde_json::Value=serde_json::from_slice(&std::fs::read(reference).map_err(|e|e.to_string())?)
                            .map_err(|e|e.to_string())?;
                        face_alignment::align(&export["step_face_signatures"],&reference,id,1,2_000_000)
                    })();
                    match alignment{
                        Ok(value)=>{
                            let name=format!("{id}.alignment.json");
                            std::fs::write(output.join(&name),serde_json::to_vec_pretty(&value).map_err(|e|e.to_string())?)
                                .map_err(|e|e.to_string())?;
                            alignment_file=Some(name);
                            export["dataset_face_alignment_verified"]=serde_json::json!(true);
                            // Bind the verified mapping to this inventory, not only to a sidecar.
                            export["dataset_face_alignment"]=value;
                        }
                        Err(error)=>{alignment_error=Some(error);all_complete=false;}
                    }
                }
                let file=format!("{id}.inventory.json");
                let recognition_complete=export["complete"].as_bool()==Some(true);
                let complete=recognition_complete&&(!alignment_required||alignment_file.is_some());
                export["batch_case_complete"]=serde_json::json!(complete);
                std::fs::write(output.join(&file),serde_json::to_vec_pretty(&export).map_err(|e|e.to_string())?)
                    .map_err(|e|e.to_string())?;
                all_complete&=complete;
                rows.push(serde_json::json!({"case_id":id,"inventory":file,"complete":complete,
                    "recognition_complete":recognition_complete,"alignment_required":alignment_required,
                    "alignment":alignment_file,"alignment_error":alignment_error,
                    "dataset_face_alignment_verified":export["dataset_face_alignment_verified"]}));
            }
            Err(error)=>{
                all_complete=false;
                rows.push(serde_json::json!({"case_id":id,"complete":false,"recognition_complete":false,
                    "dataset_face_alignment_verified":false,"error":error}));
            }
        }
    }
    let report=serde_json::json!({"schema":"drafton.batch-recognition.v1","all_complete":all_complete,"cases":rows});
    std::fs::write(output.join("batch-report.json"),serde_json::to_vec_pretty(&report).map_err(|e|e.to_string())?)
        .map_err(|e|e.to_string())?;
    if all_complete{Ok(())}else{Err("one or more samples incomplete; see batch-report.json".into())}
}

/// Headless timing probe for the STEP -> CAD-IR -> viewport staging pipeline.
/// Mirrors the work `open_step` performs (minus GPU upload) so open-time
/// regressions can be attributed to a phase without launching the window.
fn run_step_ir_bench(path: &std::path::Path) -> Result<(), String> {
    let started = Instant::now();
    let document = step_ir_import::import_step(path)?;
    let import_elapsed = started.elapsed();
    for diagnostic in &document.diagnostics {
        if diagnostic.code == "step.import.performance" {
            println!("{}", diagnostic.message);
        }
    }
    let consume_started = Instant::now();
    let scene = consume_ir_document(&document).map_err(|errors| format!("consume failed: {errors:#?}"))?;
    let consume_elapsed = consume_started.elapsed();
    let triangles: usize = scene.models.iter().map(|model| model.mesh.indices.len() / 3).sum();
    println!(
        "IR bench: models={} geometries={} triangles={triangles} import={:.3}s consume={:.3}s",
        scene.models.len(),
        document.geometries.len(),
        import_elapsed.as_secs_f64(),
        consume_elapsed.as_secs_f64()
    );
    let staging_started = Instant::now();
    let empty = std::collections::HashSet::new();
    let mut vertex_bytes = 0usize;
    let mut staged_triangles = 0usize;
    for (index, model) in scene.models.iter().enumerate() {
        let (triangles, lines) = MyCadApp::build_model_vertices(
            &model.mesh, index, Some(0), None, &empty, None, &[], None, None, false,
        );
        staged_triangles += triangles.len() / 3;
        vertex_bytes += (triangles.len() + lines.len()) * std::mem::size_of::<GpuVertex>();
    }
    println!(
        "IR bench: viewport staging={:.3}s staged_triangles={staged_triangles} gpu_vertex_bytes={}MB",
        staging_started.elapsed().as_secs_f64(),
        vertex_bytes / (1024 * 1024)
    );
    Ok(())
}

fn main() -> eframe::Result<()> {
    let args:Vec<_>=std::env::args_os().collect();
    if args.get(1).is_some_and(|v| v == "--tolerance-export" || v == "--tolerance-interference") {
        let result = if args[1] == "--tolerance-export" {
            tolerance_export::run_cli(&args)
        } else {
            tolerance_export::run_interference_cli(&args)
        };
        if let Err(error) = result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v| v == "--step-ir-bench") {
        let result = if args.len() == 3 {
            run_step_ir_bench(std::path::Path::new(&args[2]))
        } else {
            Err("usage: drafton --step-ir-bench model.step".into())
        };
        if let Err(error) = result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v| v=="--audit-aag" || v=="--audit-hlr") {
        let result=if args.len()==4 {
            aag_audit::run(std::path::Path::new(&args[2]), std::path::Path::new(&args[3]), args[1]=="--audit-hlr")
        } else { Err("usage: drafton --audit-aag|--audit-hlr manifest.json output.json".into()) };
        if let Err(error)=result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v|v=="--batch-draw-check"){
        let result=if args.len()==4{
            batch_draw_check(std::path::Path::new(&args[2]),std::path::Path::new(&args[3]))
        }else{Err("usage: drafton --batch-draw-check model.step output-directory".into())};
        if let Err(error)=result{eprintln!("{error}");std::process::exit(1);}
        return Ok(());
    }
    if args.get(1).is_some_and(|v|v=="--evaluate-batch"){
        let result=if args.len()==4{
            evaluate_batch(std::path::Path::new(&args[2]),std::path::Path::new(&args[3]))
        }else{Err("usage: drafton --evaluate-batch manifest.json output-directory".into())};
        if let Err(error)=result{eprintln!("{error}");std::process::exit(1);}
        return Ok(());
    }
    if args.get(1).is_some_and(|v| v == "--aag-recognize") {
        let result = if args.len() == 3 || args.len() == 4 {
            aag_recognition::run_cli(
                std::path::Path::new(&args[2]),
                args.get(3).map(|value| std::path::Path::new(value)),
            )
        } else {
            Err("usage: drafton --aag-recognize model.step [output.json]".into())
        };
        if let Err(error) = result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v| v == "--dfm-report") {
        // Headless DFM acceptance run: STEP/XDE -> cad-IR -> consumer -> DFM-rs -> JSON report.
        let result = dfm::run_cli(&args);
        if let Err(error) = result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v| v == "--ai-report") {
        // Headless AI acceptance run: STEP -> cad-IR -> consumer -> process-gnn -> JSON report.
        let result = ai::run_cli(&args);
        if let Err(error) = result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v| v == "--ai-model-check") {
        let result = ai::run_model_check_cli(&args);
        if let Err(error) = result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    std::panic::set_hook(Box::new(|panic| {
        let location = panic.location()
            .map(|value| format!("{}:{}:{}", value.file(), value.line(), value.column()))
            .unwrap_or_else(|| "unknown".into());
        let thread = std::thread::current();
        let backtrace = std::backtrace::Backtrace::force_capture();
        let details = format!("程序发生 panic：{panic}\n位置：{location}\n线程：{thread:#?}\n\n回溯：\n{backtrace}");
        // Persist the full report next to the executable and in the temp dir;
        // startup_log may itself fail when the working directory is unwritable.
        let log_text = format!("{}\n==== Drafton panic report ====\n{}\n", chrono_free_timestamp(), details);
        for path in [
            std::env::current_exe().ok().and_then(|exe| exe.parent().map(|dir| dir.join("drafton-panic.log"))),
            Some(std::env::temp_dir().join("drafton-panic.log")),
        ].into_iter().flatten() {
            let _ = std::fs::write(&path, &log_text);
        }
        startup_log(&details);
        #[cfg(target_os = "windows")]
        show_startup_error(&format!("程序发生内部错误，详情已写入日志 drafton-panic.log\n\n{panic}"));
    }));
    startup_log("Drafton process started; initializing eframe/wgpu window.");

    let viewport = egui::ViewportBuilder::default()
        .with_title("Drafton")
        .with_inner_size([1500.0, 920.0])
        .with_min_inner_size([1100.0, 700.0])
        .with_visible(true);
    // Use the transparent N mark as the window icon (title-bar / taskbar glyph).
    let viewport = match eframe::icon_data::from_png_bytes(include_bytes!("../assets/drafton_icon.png")) {
        Ok(icon) => viewport.with_icon(std::sync::Arc::new(icon)),
        Err(_) => viewport,
    };
    let options = eframe::NativeOptions {
        viewport,
        depth_buffer: 32,
        multisampling: 4,
        ..Default::default()
    };

    match eframe::run_native(
        "Drafton",
        options,
        Box::new(|cc| {
            startup_log("Native window created; initializing Drafton application and GPU resources.");
            let mut app = MyCadApp::new(cc);
            let args: Vec<_> = std::env::args_os().collect();
            if args.get(1).is_some_and(|v| v == "--render-test") {
                let model = args.get(2).expect("--render-test requires model path");
                let output = args.get(3).expect("--render-test requires output directory");
                let dir = PathBuf::from(output);
                std::fs::create_dir_all(&dir).expect("create screenshot directory");
                app.capture_dir = Some(dir);
                app.show_grid = false;
                app.open_model_path(PathBuf::from(model));
            }
            Ok(Box::new(app))
        }),
    ) {
        Ok(()) => {
            startup_log("Drafton closed normally.");
            Ok(())
        }
        Err(error) => {
            let details = format!("eframe/wgpu 启动失败：{error}");
            startup_log(&details);
            #[cfg(target_os = "windows")]
            show_startup_error(&details);
            Err(error)
        }
    }
}

struct ModelItem {
    hierarchy: Vec<String>,
    hierarchy_keys: Vec<String>,
    name: String,
    solid: Option<Solid>,
    visible: bool,
    suppressed: bool,
    bounds: [DVec3; 2],
    volume: f64,
    area: f64,
}

#[derive(Default)]
struct ModelTreeNode {
    name: String,
    identity_path: Vec<String>,
    children: Vec<ModelTreeNode>,
    child_lookup: std::collections::HashMap<String, usize>,
    direct_model_indices: Vec<usize>,
    model_indices: Vec<usize>,
}

enum ModelTreeAction {
    SetVisibility(Vec<usize>, bool),
    Select(usize),
    SelectGroup(Vec<usize>),
    Focus(usize),
}

fn build_model_tree(models: &[ModelItem]) -> ModelTreeNode {
    let mut root = ModelTreeNode { name: "文档".into(), ..Default::default() };
    for (model_index, model) in models.iter().enumerate() {
        let mut node = &mut root;
        for (segment_index, part) in model.hierarchy.iter().enumerate().filter(|(_, part)| !part.is_empty()) {
            let key = model.hierarchy_keys.get(segment_index).map(String::as_str).unwrap_or(part);
            let index = if let Some(&index) = node.child_lookup.get(key) {
                index
            } else {
                let mut identity_path = node.identity_path.clone();
                identity_path.push(key.to_string());
                node.children.push(ModelTreeNode {
                    name: part.clone(),
                    identity_path,
                    ..Default::default()
                });
                let index = node.children.len() - 1;
                node.child_lookup.insert(key.to_string(), index);
                index
            };
            node = &mut node.children[index];
        }
        node.direct_model_indices.push(model_index);
    }
    fn collect_indices(node: &mut ModelTreeNode) {
        node.model_indices.clone_from(&node.direct_model_indices);
        for child in &mut node.children {
            collect_indices(child);
            node.model_indices.extend(child.model_indices.iter().copied());
        }
    }
    collect_indices(&mut root);
    root
}

fn tree_node_matches(node: &ModelTreeNode, models: &[ModelItem], needle: &str) -> bool {
    let needle = needle.to_lowercase();
    node.name.to_lowercase().contains(&needle)
        || node.direct_model_indices.iter().any(|&index| {
            models.get(index).is_some_and(|model| {
                model.name.to_lowercase().contains(&needle)
                    || model.hierarchy.iter().any(|part| part.to_lowercase().contains(&needle))
            })
        })
        || node.children.iter().any(|child| tree_node_matches(child, models, &needle))
}

fn draw_model_tree_node(
    ui: &mut egui::Ui,
    node: &ModelTreeNode,
    models: &[ModelItem],
    selected_model: Option<usize>,
    filter: &str,
    actions: &mut Vec<ModelTreeAction>,
) {
    const TREE_ROW_H: f32 = 16.0;
    for child in &node.children {
        if !filter.is_empty() && !tree_node_matches(child, models, filter) {
            continue;
        }
        let controllable_indices: Vec<usize> = child.model_indices.iter().copied()
            .filter(|&index| models.get(index).is_some_and(|model| !model.suppressed))
            .collect();
        let all_visible = !controllable_indices.is_empty()
            && controllable_indices.iter().all(|&index| models.get(index).is_some_and(|model| model.visible));
        let mut visible = all_visible;
        let row_width = ui.available_width().max(1.0);
        // Dense, fixed-height rows keep large assemblies from pushing the
        // viewport away: 16 px rows, 8 px indent and a 14 px arrow column.
        // Big groups (e.g. a 181-solid COMPOUND) start collapsed.
        let default_open = child.identity_path.len() <= 1 && child.model_indices.len() <= 40;
        let id = ui.make_persistent_id(("model_tree_node", child.identity_path.clone()));
        let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, default_open);
        if !filter.is_empty() && !state.is_open() {
            state.set_open(true);
        }
        let mut header_response = None;
        ui.scope(|row_ui| {
            row_ui.set_width(row_width);
            row_ui.set_max_width(row_width);
            row_ui.set_min_width(0.0);
            row_ui.spacing_mut().item_spacing = Vec2::new(2.0, 0.0);
            row_ui.spacing_mut().interact_size.y = TREE_ROW_H;
            let response = row_ui.horizontal(|row_ui| {
                row_ui.set_max_width(row_width);
                let (arrow_rect, arrow_response) = row_ui.allocate_exact_size(Vec2::splat(14.0), Sense::click());
                let arrow = if state.is_open() { "▾" } else { "▸" };
                row_ui.painter().text(
                    arrow_rect.center(), egui::Align2::CENTER_CENTER, arrow,
                    egui::FontId::proportional(10.0), row_ui.visuals().weak_text_color(),
                );
                let arrow_response = arrow_response.on_hover_text("展开/折叠");
                if arrow_response.clicked() {
                    state.toggle(row_ui);
                }
                let visibility = row_ui.add_enabled(
                    !controllable_indices.is_empty(),
                    egui::Checkbox::new(&mut visible, ""),
                ).on_hover_text("显示/隐藏此组及其全部可控制子零件；源文件中已抑制的实例保持隐藏");
                if visibility.changed() {
                    actions.push(ModelTreeAction::SetVisibility(controllable_indices.clone(), visible));
                }
                let available = row_ui.available_width().max(1.0);
                let label = egui::RichText::new(child.name.clone()).size(11.0);
                let header = row_ui.add_sized(
                    [available, TREE_ROW_H],
                    egui::Label::new(label).truncate().sense(Sense::click()),
                ).on_hover_text(format!("{}\n{} 个构件；单击选择并展开/折叠", child.name, child.model_indices.len()));
                if header.clicked() {
                    actions.push(ModelTreeAction::SelectGroup(controllable_indices.clone()));
                    state.toggle(row_ui);
                }
                header
            });
            header_response = Some(response.response);
        });
        if state.is_open() {
            if let Some(header_response) = header_response {
                state.show_body_indented(&header_response, ui, |ui| {
                    ui.spacing_mut().item_spacing = Vec2::new(2.0, 0.0);
                    ui.spacing_mut().interact_size.y = TREE_ROW_H;
                    ui.spacing_mut().indent = 8.0;
                    draw_model_tree_node(ui, child, models, selected_model, filter, actions);
                });
            }
        }
    }
    for &index in &node.direct_model_indices {
        let Some(model) = models.get(index) else { continue };
        let mut visible = model.visible;
        if !filter.is_empty()
            && !model.name.to_lowercase().contains(&filter.to_lowercase())
            && !model.hierarchy.iter().any(|part| part.to_lowercase().contains(&filter.to_lowercase()))
        {
            continue;
        }
        let row_width = ui.available_width().max(1.0);
        ui.scope(|row_ui| {
            row_ui.set_width(row_width);
            row_ui.set_max_width(row_width);
            row_ui.set_min_width(0.0);
            row_ui.spacing_mut().item_spacing = Vec2::new(2.0, 0.0);
            row_ui.spacing_mut().interact_size.y = TREE_ROW_H;
            row_ui.horizontal(|row_ui| {
                row_ui.set_max_width(row_width);
                row_ui.add_space(14.0);
                let visibility = row_ui.add_enabled(
                    !model.suppressed,
                    egui::Checkbox::new(&mut visible, ""),
                ).on_hover_text(if model.suppressed { "源文件中已抑制的实例" } else { "显示/隐藏此构件" });
                if visibility.changed() {
                    actions.push(ModelTreeAction::SetVisibility(vec![index], visible));
                }
                let label_width = row_ui.available_width().max(1.0);
                let label = egui::RichText::new(format!("◇ {}", model.name))
                    .size(11.0)
                    .color(if selected_model == Some(index) {
                        Color32::from_rgb(120, 190, 245)
                    } else {
                        row_ui.visuals().text_color()
                    });
                let response = row_ui.add_sized(
                    [label_width, TREE_ROW_H],
                    egui::Label::new(label).truncate().sense(egui::Sense::click()),
                ).on_hover_text(format!("{}\n层级：{}\n单击选择；双击定位到此构件", model.name, model.hierarchy.join(" / ")));
                if response.clicked() {
                    actions.push(ModelTreeAction::Select(index));
                }
                if response.double_clicked() {
                    actions.push(ModelTreeAction::Focus(index));
                }
            });
        });
    }
}

struct ModelMetrics {
    hierarchy: Vec<String>,
    hierarchy_keys: Vec<String>,
    name: String,
    bounds: [DVec3; 2],
    volume: f64,
    area: f64,
}

#[derive(Clone, Copy)]
struct FaceInfo {
    area: f64,
    center: DVec3,
    /// Face IDs are only unique within one OCCT Solid; duplicate IDs across
    /// solids must not be presented as an unambiguous topology hit.
    ambiguous: bool,
}

#[derive(Clone, Debug)]
struct ModelRecognizedFeature {
    model_index: usize,
    geometry_id: Option<cad_ir::GeometryId>,
    feature: RecognizedFeature,
}

/// Identity is scoped to the current document and recognition publication.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum FeatureEvidenceIdentity {
    Original { evidence_index: usize, family: String, family_record_index: usize },
    Native { recognition_id: String, family: String },
}

#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct FeatureIdentity {
    model_index: usize,
    geometry_id: cad_ir::GeometryId,
    evidence: FeatureEvidenceIdentity,
}

impl ModelRecognizedFeature {
    fn identity(&self) -> Option<FeatureIdentity> {
        let evidence = match self.feature.native_recognition_id.as_ref() {
            Some(id) if !id.is_empty() => FeatureEvidenceIdentity::Native {
                recognition_id: id.clone(), family: self.feature.family.clone(),
            },
            Some(_) => return None,
            None => FeatureEvidenceIdentity::Original {
                evidence_index: self.feature.evidence_index,
                family: self.feature.family.clone(),
                family_record_index: self.feature.family_record_index,
            },
        };
        Some(FeatureIdentity { model_index: self.model_index, geometry_id: self.geometry_id?, evidence })
    }
}

fn unique_feature_identity_index(results: &[ModelRecognizedFeature], identity: &FeatureIdentity) -> Option<usize> {
    let mut matches = results.iter().enumerate().filter(|(_, item)| item.identity().as_ref() == Some(identity));
    let (index, _) = matches.next()?;
    if matches.next().is_some() { None } else { Some(index) }
}

/// Relation indices are local to a single recognition publication, not global IDs.
/// Never allow a malformed record to link into another definition or occurrence.
fn rebase_feature_relations(feature: &mut RecognizedFeature, base: usize, count: usize) {
    for relation in &mut feature.relations {
        relation.related_feature_indices.retain(|index| *index < count && base.checked_add(*index).is_some());
        for index in &mut relation.related_feature_indices {
            *index += base;
        }
        relation.related_feature_indices.sort_unstable();
        relation.related_feature_indices.dedup();
    }
}

struct NativeHlrInput {
    solids: Vec<Solid>,
    shells: Vec<cadrum::Shell>,
    occt_face_ids: std::collections::HashMap<cad_ir::topology::TopologyId, u64>,
    occt_edge_ids: std::collections::HashMap<cad_ir::topology::TopologyId, u64>,
}

#[derive(Clone, Debug)]
struct ModelProjectionView {
    view: ProjectionView,
    /// Original HLR curves retained for topology-origin annotation generation.
    curves: Vec<BRepProjectedCurve>,
    /// Drawing-ready curves after tolerance cleanup and EdgeWalker analysis.
    drawing: DrawingView,
    annotations: Vec<DrawingAnnotationCandidate>,
}

#[derive(Clone, Debug)]
struct ModelGeometryTopology {
    model_index: usize,
    geometry_id: Option<cad_ir::GeometryId>,
    summary: legacy_quiddity::GeometryTopologySummary,
    aag: Option<Arc<brep_aag::BrepAag>>,
    topo_features: Vec<topology_features::TopoGeomFeature>,
    supporting_evidence: Arc<Vec<legacy_quiddity::SupportingEvidenceRecord>>,
    step_feature_inventory: Option<Arc<serde_json::Value>>,
    projection_views: Arc<Vec<ModelProjectionView>>,
    candidate_count: usize,
    rejected_candidate_count: usize,
    recognizer_failure_count: usize,
    // Native direct STEP rendering retains the exact same OCCT solids used for tessellation.
    native_face_ids: std::collections::HashMap<cad_ir::topology::TopologyId, u64>,
    native_edge_ids: std::collections::HashMap<cad_ir::topology::TopologyId, u64>,
}

enum FeatureRecognitionMessage {
    Progress {
        done: usize,
        total: usize,
        label: String,
        elapsed: Duration,
    },
    Completed {
        results: Vec<ModelRecognizedFeature>,
        topology_results: Vec<ModelGeometryTopology>,
        diagnostics: Vec<String>,
        elapsed: Duration,
    },
}

/// One AAG-rs AI feature prediction bound to a placed viewport model.
#[derive(Clone, Debug)]
struct ModelAagFeature {
    model_index: usize,
    geometry_id: Option<cad_ir::GeometryId>,
    feature: aag_recognition::AagFeature,
}

struct AagPreparedJob {
    index: usize,
    geometry_id: cad_ir::GeometryId,
    model_indices: Vec<usize>,
    /// `None` when the consumer could not restore an exact solid; the worker
    /// resolves it via XDE re-read or CAD-IR kernel-neutral recovery.
    solid: Option<Solid>,
    occt_face_ids: std::collections::HashMap<cad_ir::topology::TopologyId, u64>,
    occt_edge_ids: std::collections::HashMap<cad_ir::topology::TopologyId, u64>,
}

enum AagRecognitionMessage {
    Progress {
        done: usize,
        total: usize,
        label: String,
        elapsed: Duration,
    },
    Completed {
        features: Vec<ModelAagFeature>,
        geometries: Vec<aag_recognition::AagGeometryResult>,
        diagnostics: Vec<String>,
        elapsed: Duration,
    },
}

enum StepLoadMessage {
    Progress {
        phase: String,
        done: usize,
        total: usize,
        elapsed: Duration,
    },
    Metadata {
        metrics: Vec<ModelMetrics>,
        step_parse: Duration,
    },
    MeshBatch {
        meshes: Vec<Mesh>,
        model_vertices: Vec<(Vec<GpuVertex>, Vec<GpuVertex>)>,
    },
    FaceDetails {
        details: Vec<std::collections::HashMap<u64, FaceInfo>>,
        volume_area: Vec<(f64, f64)>,
    },
    Completed {
        solids: Vec<Solid>,
        brep: Vec<u8>,
        brep_serialize: Duration,
        mesh_and_staging: Duration,
        elapsed: Duration,
    },
    Imported {
        document: Document,
        scene: ConsumedScene,
        elapsed: Duration,
    },
    Failed(String),
}

#[derive(Clone, Copy)]
struct Camera {
    target: DVec3,
    distance: f64,
    yaw: f64,
    pitch: f64,
    orthographic: bool,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            target: DVec3::ZERO,
            distance: 260.0,
            yaw: 0.78,
            pitch: 0.55,
            orthographic: true,
        }
    }
}

impl Camera {
    fn direction(self) -> DVec3 {
        DVec3::new(
            self.pitch.cos() * self.yaw.cos(),
            self.pitch.cos() * self.yaw.sin(),
            self.pitch.sin(),
        )
        .normalize()
    }

    fn matrices(self, aspect: f64, model_radius: f64) -> (cadrum::DMat4, cadrum::DMat4) {
        let direction = self.direction();
        let eye = self.target + direction * self.distance;
        let up = if direction.dot(DVec3::Z).abs() > 0.985 {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let forward = (self.target - eye).normalize();
        let right = forward.cross(up).normalize();
        let camera_up = right.cross(forward);
        let view = cadrum::DMat4::from_cols_array(&[
            right.x, camera_up.x, -forward.x, 0.0,
            right.y, camera_up.y, -forward.y, 0.0,
            right.z, camera_up.z, -forward.z, 0.0,
            -right.dot(eye), -camera_up.dot(eye), forward.dot(eye), 1.0,
        ]);
        let near = (model_radius * 0.0005).max(0.001);
        let far = (self.distance + model_radius * 20.0).max(near * 100.0);
        let f = 1.0 / (45.0_f64.to_radians() * 0.5).tan();
        let projection = if self.orthographic {
            // CAD-friendly orthographic projection: zoom is controlled by camera distance.
            let half_height = (self.distance * 0.38).max(model_radius * 0.015).max(0.001);
            cadrum::DMat4::from_cols_array(&[
                1.0 / (half_height * aspect.max(0.01)), 0.0, 0.0, 0.0,
                0.0, 1.0 / half_height, 0.0, 0.0,
                0.0, 0.0, 1.0 / (near - far), 0.0,
                0.0, 0.0, near / (near - far), 1.0,
            ])
        } else {
            cadrum::DMat4::from_cols_array(&[
                f / aspect.max(0.01), 0.0, 0.0, 0.0,
                0.0, f, 0.0, 0.0,
                0.0, 0.0, far / (near - far), -1.0,
                0.0, 0.0, (near * far) / (near - far), 0.0,
            ])
        };
        (projection * view, view)
    }
}

const VERTEX_ATTRIBUTES: [wgpu::VertexAttribute; 3] =
    wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4];
const VERTEX_BUFFER_LAYOUT: [Option<wgpu::VertexBufferLayout<'static>>; 1] =
    [Some(wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<GpuVertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &VERTEX_ATTRIBUTES,
    })];

const EDGE_ATTRIBUTES: [wgpu::VertexAttribute; 6] =
    wgpu::vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4];
const EDGE_BUFFER_LAYOUT: [Option<wgpu::VertexBufferLayout<'static>>; 1] =
    [Some(wgpu::VertexBufferLayout {
        array_stride: (2 * std::mem::size_of::<GpuVertex>()) as u64,
        step_mode: wgpu::VertexStepMode::Instance,
        attributes: &EDGE_ATTRIBUTES,
    })];

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct GpuVertex {
    world_position: [f32; 4],
    color: [f32; 4],
    normal: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct CameraUniform {
    view_projection: [[f32; 4]; 4],
    inverse_view_projection: [[f32; 4]; 4],
    camera_position: [f32; 4],
    viewport: [f32; 4],
    view_direction: [f32; 4],
    section_min: [f32; 4],
    section_max: [f32; 4],
}

struct GpuVertexBufferChunk {
    buffer: wgpu::Buffer,
    capacity: u64,
    vertex_count: u32,
}

impl GpuVertexBufferChunk {
    fn new(device: &wgpu::Device) -> Self {
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("Drafton vertex chunk"),
            size: 4,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self { buffer, capacity: 4, vertex_count: 0 }
    }

    fn update(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        vertices: &[GpuVertex],
        label: &'static str,
        max_chunk_bytes: u64,
    ) {
        let bytes = bytemuck::cast_slice(vertices);
        let required = bytes.len() as u64;
        debug_assert!(required <= max_chunk_bytes);
        if required > self.capacity {
            const ALLOCATION_GRANULARITY: u64 = 64 * 1024;
            let grown = required.div_ceil(ALLOCATION_GRANULARITY) * ALLOCATION_GRANULARITY;
            self.capacity = grown.min(max_chunk_bytes).max(required);
            self.buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: self.capacity,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        if !bytes.is_empty() {
            queue.write_buffer(&self.buffer, 0, bytes);
        }
        self.vertex_count = vertices.len() as u32;
    }
}

struct ModelRenderBuffer {
    triangle_chunks: Vec<GpuVertexBufferChunk>,
    line_chunks: Vec<GpuVertexBufferChunk>,
}

impl ModelRenderBuffer {
    fn new() -> Self {
        Self { triangle_chunks: Vec::new(), line_chunks: Vec::new() }
    }

    fn update(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        triangles: &[GpuVertex],
        lines: &[GpuVertex],
    ) {
        const TARGET_CHUNK_BYTES: u64 = 64 * 1024 * 1024;
        const ALIGNMENT_BYTES: u64 = 64 * 1024;
        let adapter_limit = device.limits().max_buffer_size;
        let available = adapter_limit.min(TARGET_CHUNK_BYTES);
        let max_chunk_bytes = (available / ALIGNMENT_BYTES * ALIGNMENT_BYTES)
            .max(available.min(ALIGNMENT_BYTES));
        let vertex_bytes = std::mem::size_of::<GpuVertex>() as u64;
        let max_vertices = (max_chunk_bytes / vertex_bytes) as usize;
        let triangle_chunk_vertices = (max_vertices / 3 * 3).max(3);
        let line_chunk_vertices = (max_vertices / 2 * 2).max(2);

        Self::update_chunks(device, queue, &mut self.triangle_chunks, triangles,
            triangle_chunk_vertices, max_chunk_bytes, "Drafton solid vertices");
        Self::update_chunks(device, queue, &mut self.line_chunks, lines,
            line_chunk_vertices, max_chunk_bytes, "Drafton solid edge vertices");
    }

    fn update_chunks(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        chunks: &mut Vec<GpuVertexBufferChunk>,
        vertices: &[GpuVertex],
        vertices_per_chunk: usize,
        max_chunk_bytes: u64,
        label: &'static str,
    ) {
        let required_chunks = vertices.len().div_ceil(vertices_per_chunk);
        chunks.truncate(required_chunks);
        while chunks.len() < required_chunks {
            chunks.push(GpuVertexBufferChunk::new(device));
        }
        for (chunk, slice) in chunks.iter_mut().zip(vertices.chunks(vertices_per_chunk)) {
            chunk.update(device, queue, slice, label, max_chunk_bytes);
        }
    }
}

struct RenderBuffers {
    triangle_pipeline: wgpu::RenderPipeline,
    fallback_triangle_pipeline: wgpu::RenderPipeline,
    depth_prepass_pipeline: wgpu::RenderPipeline,
    ao_depth: Option<(wgpu::Texture, wgpu::TextureView, [u32; 2])>,
    ao_layout: wgpu::BindGroupLayout,
    ao_group: Option<wgpu::BindGroup>,
    line_pipeline: wgpu::RenderPipeline,
    grid_pipeline: wgpu::RenderPipeline,
    camera_bind_group: wgpu::BindGroup,
    camera_buffer: wgpu::Buffer,
    batch_buffers: Vec<Option<ModelRenderBuffer>>,
    upload_cursor: usize,
    grid_buffer: wgpu::Buffer,
    grid_capacity: u64,
    grid_count: u32,
}

impl RenderBuffers {
    fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("Drafton CAD viewport shader"),
            source: wgpu::ShaderSource::Wgsl(
                r#"
struct VertexOut {
    @builtin(position) position: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) world_position: vec3<f32>,
    @location(3) highlighted: f32,
};

struct Camera {
    view_projection: mat4x4<f32>,
    inverse_view_projection: mat4x4<f32>,
    camera_position: vec4<f32>,
    viewport: vec4<f32>,
    view_direction: vec4<f32>,
    section_min: vec4<f32>,
    section_max: vec4<f32>,
};
@group(0) @binding(0) var<uniform> camera: Camera;

@vertex
fn vs_main(
    @location(0) world_position: vec4<f32>,
    @location(1) color: vec4<f32>,
    @location(2) normal: vec4<f32>
) -> VertexOut {
    var out: VertexOut;
    out.position = camera.view_projection * world_position;
    out.color = color;
    out.normal = normal.xyz;
    out.highlighted = normal.w;
    out.world_position = world_position.xyz;
    return out;
}

// Expand each existing pair of edge vertices into a screen-space quad.
@vertex
fn vs_edge(
    @builtin(vertex_index) vertex: u32,
    @location(0) start: vec4<f32>,
    @location(1) color: vec4<f32>,
    @location(2) adjacent_a: vec4<f32>,
    @location(3) finish: vec4<f32>,
    @location(5) adjacent_b: vec4<f32>
) -> VertexOut {
    var out: VertexOut;
    out.color = color;
    let wire = camera.viewport.w == 1.0 || camera.viewport.w == 3.0;
    if wire && color.r < 0.2 {
        out.color = vec4<f32>(select(vec3<f32>(0.52, 0.65, 0.78), vec3<f32>(0.045, 0.07, 0.11), camera.viewport.w == 3.0), color.a);
    }
    out.normal = vec3<f32>(0.0);
    out.highlighted = 0.0;
    out.world_position = vec3<f32>(0.0);
    // Generated smooth-surface silhouette candidates carry two face normals.
    // Authored topology edges have zero flags and remain visible.
    if adjacent_a.w > 2.5 && !wire {
        out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return out;
    }
    if !wire && adjacent_a.w > 0.5 && adjacent_a.w < 2.5 {
        let midpoint = (start.xyz + finish.xyz) * 0.5;
        let eye = select(camera.camera_position.xyz - midpoint,
                         camera.view_direction.xyz, camera.view_direction.w > 0.5);
        if dot(adjacent_a.xyz, eye) * dot(adjacent_b.xyz, eye) >= 0.0 {
            out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
            return out;
        }
    }
    var a = camera.view_projection * start;
    var b = camera.view_projection * finish;
    // Clip against the near plane before perspective division.
    if a.z < 0.0 && b.z < 0.0 {
        out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return out;
    }
    if a.z < 0.0 { a = mix(a, b, -a.z / (b.z - a.z)); }
    if b.z < 0.0 { b = mix(b, a, -b.z / (a.z - b.z)); }
    if min(a.w, b.w) <= 0.000001 {
        out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return out;
    }
    let size = max(camera.viewport.xy, vec2<f32>(1.0));
    let delta = (b.xy / b.w - a.xy / a.w) * size;
    let len = length(delta);
    if len < 0.00001 {
        out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        return out;
    }
    let perpendicular = vec2<f32>(-delta.y, delta.x) / len;
    let at_end = vertex == 2u || vertex == 4u || vertex == 5u;
    let side = select(-1.0, 1.0, vertex == 1u || vertex == 2u || vertex == 4u);
    var p = select(a, b, at_end);
    // Extend ends by half the stroke width to cover joins between segments.
    let tangent = delta / len;
    let cap = select(-1.0, 1.0, at_end);
    let offset = (perpendicular * side + tangent * cap) * camera.viewport.z / size * p.w;
    p = vec4<f32>(p.xy + offset, max(0.0, p.z - 0.0000005 * p.w), p.w);
    out.position = p;
    out.world_position = mix(start.xyz, finish.xyz, select(0.0, 1.0, at_end));
    return out;
}

fn encode_output(linear: vec3<f32>) -> vec3<f32> {
    let c = clamp(linear, vec3<f32>(0.0), vec3<f32>(1.0));
    if camera_output_is_srgb() { return c; }
    return select(1.055 * pow(c, vec3<f32>(1.0 / 2.4)) - 0.055,
                  12.92 * c, c <= vec3<f32>(0.0031308));
}
fn camera_output_is_srgb() -> bool { return TARGET_IS_SRGB; }

@group(1) @binding(0) var ao_depth: texture_depth_2d;

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    // Derivatives must be evaluated before the non-uniform clipping discard.
    let lower = in.world_position - camera.section_min.xyz;
    let upper = camera.section_max.xyz - in.world_position;
    let plane_distance = min(lower, upper);
    let pixel_width = max(fwidth(in.world_position), vec3<f32>(0.000001));
    if camera.section_min.w > 0.5 {
        if any(plane_distance < vec3<f32>(0.0)) { discard; }
        let edge = plane_distance / pixel_width;
        if length(in.normal) > 0.001 && min(edge.x,min(edge.y,edge.z)) < 1.15 {
            return vec4<f32>(encode_output(vec3<f32>(0.92,0.34,0.08)),1.0);
        }
    }
    return shade(in, 1.0);
}

fn reconstruct_position(pixel: vec2<i32>, dims: vec2<i32>, depth: f32) -> vec3<f32> {
    let uv = (vec2<f32>(pixel) + vec2<f32>(0.5)) / vec2<f32>(dims);
    let ndc = vec2<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    let world = camera.inverse_view_projection * vec4<f32>(ndc, depth, 1.0);
    return world.xyz / world.w;
}

@fragment
fn fs_ao(in: VertexOut) -> @location(0) vec4<f32> {
    let clip = camera.view_projection * vec4<f32>(in.world_position, 1.0);
    let ndc = clip.xyz / clip.w;
    let dims = vec2<i32>(textureDimensions(ao_depth));
    let pixel = clamp(vec2<i32>((ndc.xy * vec2<f32>(0.5, -0.5) + vec2<f32>(0.5)) * vec2<f32>(dims)), vec2<i32>(0), dims - vec2<i32>(1));
    let center = textureLoad(ao_depth, clamp(pixel, vec2<i32>(0), dims - vec2<i32>(1)), 0);
    if center >= 1.0 || length(in.normal) < 0.001 {
        return shade(in, 1.0);
    }
    let origin = in.world_position;
    let n0 = normalize(in.normal);
    let eye = select(camera.camera_position.xyz - origin, camera.view_direction.xyz, camera.view_direction.w > 0.5);
    let normal = select(-n0, n0, dot(n0, eye) >= 0.0);
    let neighbor = pixel + vec2<i32>(1, 0);
    let pixel_scale = max(length(reconstruct_position(neighbor, dims, center) -
                                 reconstruct_position(pixel, dims, center)), 0.000001);
    let radius = pixel_scale * 12.0;
    // Reject MSAA edge fragments whose single-sample depth belongs to another surface.
    if length(reconstruct_position(pixel, dims, center) - origin) > radius * 0.5 {
        return shade(in, 1.0);
    }
    var occlusion = 0.0;
    var weight = 0.0;
    for (var i = 0u; i < 8u; i += 1u) {
        let angle = f32(i) * 0.78539816;
        let direction = vec2<f32>(cos(angle), sin(angle));
        for (var ring = 1u; ring <= 3u; ring += 1u) {
            let q = pixel + vec2<i32>(round(direction * f32(ring) * 3.0));
            if all(q >= vec2<i32>(0)) && all(q < dims) {
                let d = textureLoad(ao_depth, q, 0);
                if d < 1.0 {
                    let delta = reconstruct_position(q, dims, d) - origin;
                    let distance = length(delta);
                    let horizon = dot(normal, delta) / max(distance, 0.000001);
                    let w = 1.0 - smoothstep(radius * 0.25, radius, distance);
                    let bias = smoothstep(pixel_scale * 0.5, pixel_scale * 1.5, distance);
                    let radial_weight = 1.0 / f32(ring);
                    occlusion += smoothstep(0.08, 0.65, horizon) * w * bias * radial_weight;
                }
                weight += 1.0 / f32(ring);
            }
        }
    }
    // Fade AO at depth discontinuities to avoid dark halos on silhouettes.
    var continuity = 0.0;
    for (var k = 0u; k < 4u; k += 1u) {
        let axis = vec2<i32>(select(0, 1, k == 0u) - select(0, 1, k == 1u), select(0, 1, k == 2u) - select(0, 1, k == 3u));
        let q = clamp(pixel + axis, vec2<i32>(0), dims - vec2<i32>(1));
        let d = textureLoad(ao_depth, q, 0);
        if d < 1.0 {
            let separation = length(reconstruct_position(q, dims, d) - origin);
            continuity += 1.0 - smoothstep(pixel_scale * 2.0, pixel_scale * 5.0, separation);
        }
    }
    let ao = clamp(1.0 - 0.65 * occlusion / max(weight, 1.0) * continuity * 0.25, 0.35, 1.0);
    return shade(in, ao);
}

fn shade(in: VertexOut, ao: f32) -> vec4<f32> {
    // Lines and grid vertices carry a zero normal and keep their authored color.
    let normal_length = length(in.normal);
    if normal_length < 0.001 {
        return vec4<f32>(encode_output(in.color.rgb), in.color.a);
    }

    // Camera-relative studio lighting, stable while orbiting the model.
    let view_delta = camera.camera_position.xyz - in.world_position;
    let view_dir = select(view_delta / max(length(view_delta), 0.00001), camera.view_direction.xyz, camera.view_direction.w > 0.5);
    let n0 = normalize(in.normal);
    let n = select(-n0, n0, dot(n0, view_dir) >= 0.0);
    // Use a single camera frame for the entire model, matching Camera::matrices.
    let axis = camera.view_direction.xyz;
    let reference_up = select(vec3<f32>(0.0, 0.0, 1.0),
                              vec3<f32>(0.0, 1.0, 0.0),
                              abs(axis.z) > 0.985);
    let right = normalize(cross(reference_up, axis));
    let up = cross(axis, right);
    let light_dir = normalize(axis * 0.85 - right * 0.48 + up * 0.65);
    let fill_dir = normalize(axis * 0.55 + right * 0.75 + up * 0.15);
    let diffuse = max(dot(n, light_dir), 0.0);
    let fill = max(dot(n, fill_dir), 0.0);
    let half_vector = normalize(light_dir + view_dir);
    // HOOP-style studio finish: neutral cement grey with a crisp specular
    // sheen. The light tone comes from the material finish, not from raising
    // ambient light (which would flatten the shading).
    let specular = pow(max(dot(n, half_vector), 0.0), 24.0)
                   * 0.30 * diffuse;
    let free = camera.viewport.w == 2.0;
    let illumination = select(0.43 * ao + 0.43 * diffuse + 0.14 * fill, 0.60 * ao + 0.28 * diffuse + 0.12 * fill, free);
    // Material colors are linear; the render target handles its own encoding.
    let base = mix(vec3<f32>(0.035), clamp(in.color.rgb, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(0.965));
    // Cement grey is a light, near-neutral finish. Pull every material toward
    // that tone while keeping a little of the authored hue so parts remain
    // distinguishable; the highlight above supplies the gloss.
    let cement = vec3<f32>(0.90, 0.905, 0.895);
    let material = mix(base, cement, select(0.78, 0.0, in.highlighted > 0.5));
    let lit = clamp(material * illumination + vec3<f32>(specular * select(0.65, 0.35, free)),
                    vec3<f32>(0.0), vec3<f32>(1.0));
    return vec4<f32>(encode_output(lit), in.color.a);
}
"#.replace("TARGET_IS_SRGB", if target_format.is_srgb() { "true" } else { "false" }).into(),
            ),
        });

        let camera_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("Drafton camera uniform layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let camera_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("Drafton camera uniform buffer"),
            size: std::mem::size_of::<CameraUniform>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let camera_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("Drafton camera uniform bind group"),
            layout: &camera_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: camera_buffer.as_entire_binding(),
            }],
        });
        let ao_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("Drafton AO depth sampling layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            }],
        });
        let shaded_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("Drafton AO shaded layout"),
            bind_group_layouts: &[Some(&camera_layout), Some(&ao_layout)],
            immediate_size: 0,
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("Drafton viewport pipeline layout"),
            bind_group_layouts: &[Some(&camera_layout)],
            immediate_size: 0,
        });

        let make_vertex_state = || wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_main"),
            compilation_options: Default::default(),
            buffers: &VERTEX_BUFFER_LAYOUT,
        };
        let depth = Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: Some(true),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: Default::default(),
            bias: Default::default(),
        });
        let fallback_triangle_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("Drafton shaded fallback pipeline"),
            layout: Some(&layout),
            vertex: make_vertex_state(),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth.clone(),
            multisample: wgpu::MultisampleState { count: 4, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        let triangle_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("Drafton shaded solid pipeline"),
            layout: Some(&shaded_layout),
            vertex: make_vertex_state(),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth,
            multisample: wgpu::MultisampleState { count: 4, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_ao"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        // Single-sample depth prepass for future screen-space sampling.
        // Keep it independent of the egui multisampled depth attachment.
        let depth_prepass_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("Drafton screen-space depth prepass"),
            layout: Some(&layout),
            vertex: make_vertex_state(),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState::default(),
            fragment: None,
            multiview_mask: None,
            cache: None,
        });

        let line_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("Drafton topology edge pipeline"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                entry_point: Some("vs_edge"),
                buffers: &EDGE_BUFFER_LAYOUT,
                ..make_vertex_state()
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                // Keep the existing conservative shader depth offset.
                // The edge vertex shader applies a small clip-space offset.
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState { count: 4, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        let grid_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("Drafton unbiased grid pipeline"),
            layout: Some(&layout),
            vertex: make_vertex_state(),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                // wgpu forbids depth bias for LineList topology.
                // Keep depth testing enabled; use zero bias for topology edges.
                bias: wgpu::DepthBiasState::default(),
            }),
            multisample: wgpu::MultisampleState { count: 4, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: target_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });

        let grid_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("Drafton grid and axis vertices"),
            size: 4,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        Self {
            triangle_pipeline,
            fallback_triangle_pipeline,
            depth_prepass_pipeline,
            ao_depth: None,
            ao_layout,
            ao_group: None,
            line_pipeline,
            grid_pipeline,
            camera_bind_group,
            camera_buffer,
            batch_buffers: Vec::new(),
            upload_cursor: 0,
            grid_buffer,
            grid_capacity: 4,
            grid_count: 0,
        }
    }

    fn ensure_ao_depth(&mut self, device: &wgpu::Device, size: [u32; 2]) {
        let limit = device.limits().max_texture_dimension_2d;
        let size = [size[0].clamp(1, limit), size[1].clamp(1, limit)];
        if self.ao_depth.as_ref().is_some_and(|(_, _, old)| *old == size) {
            return;
        }
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("Drafton sampleable viewport depth"),
            size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        self.ao_group = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("Drafton AO depth sampling group"),
            layout: &self.ao_layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&view) }],
        }));
        self.ao_depth = Some((texture, view, size));
    }

    fn upload(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        buffer: &mut wgpu::Buffer,
        capacity: &mut u64,
        vertices: &[GpuVertex],
        label: &'static str,
    ) -> bool {
        if vertices.is_empty() {
            return true;
        }
        let bytes = bytemuck::cast_slice(vertices);
        let required = bytes.len() as u64;
        let max_buffer_size = device.limits().max_buffer_size;
        if required > max_buffer_size {
            return false;
        }
        if required > *capacity {
            const ALLOCATION_GRANULARITY: u64 = 64 * 1024;
            *capacity = (required.div_ceil(ALLOCATION_GRANULARITY) * ALLOCATION_GRANULARITY)
                .min(max_buffer_size)
                .max(required);
            *buffer = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: *capacity,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        queue.write_buffer(buffer, 0, bytes);
        true
    }

    fn update(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        models: &[(Vec<GpuVertex>, Vec<GpuVertex>)],
        dirty_models: &mut [bool],
        grid: Option<&[GpuVertex]>,
    ) -> bool {
        const UPLOAD_BUDGET_BYTES: usize = 16 * 1024 * 1024;
        const MAX_BATCHES_PER_FRAME: usize = 128;
        const MODELS_PER_DRAW_BATCH: usize = 32;
        let model_count = models.len();
        let batch_count = (model_count + MODELS_PER_DRAW_BATCH - 1) / MODELS_PER_DRAW_BATCH;
        self.batch_buffers.truncate(batch_count);
        self.batch_buffers.resize_with(batch_count, || None);

        // Merge adjacent solids into a shared GPU buffer. Visibility and selection
        // remain per-solid in the CPU cache; only the affected 32-solid batch is
        // rebuilt. This cuts draw calls from O(solids) to O(solids / 32).
        if batch_count == 0 {
            self.upload_cursor = 0;
        } else {
            let start = self.upload_cursor % batch_count;
            let mut uploaded_bytes = 0usize;
            let mut uploaded_batches = 0usize;
            for offset in 0..batch_count {
                let batch_index = (start + offset) % batch_count;
                let first = batch_index * MODELS_PER_DRAW_BATCH;
                let end = (first + MODELS_PER_DRAW_BATCH).min(model_count);
                if !dirty_models[first..end].iter().any(|dirty| *dirty) {
                    continue;
                }

                let triangle_count: usize = models[first..end].iter().map(|m| m.0.len()).sum();
                let line_count: usize = models[first..end].iter().map(|m| m.1.len()).sum();
                let bytes = (triangle_count + line_count)
                    .saturating_mul(std::mem::size_of::<GpuVertex>());
                if uploaded_batches > 0
                    && (uploaded_batches >= MAX_BATCHES_PER_FRAME
                        || uploaded_bytes.saturating_add(bytes) > UPLOAD_BUDGET_BYTES)
                {
                    self.upload_cursor = batch_index;
                    break;
                }

                let mut triangles = Vec::with_capacity(triangle_count);
                let mut lines = Vec::with_capacity(line_count);
                for (model_triangles, model_lines) in &models[first..end] {
                    triangles.extend_from_slice(model_triangles);
                    lines.extend_from_slice(model_lines);
                }
                let buffer = self.batch_buffers[batch_index]
                    .get_or_insert_with(ModelRenderBuffer::new);
                buffer.update(device, queue, &triangles, &lines);
                dirty_models[first..end].fill(false);
                uploaded_bytes = uploaded_bytes.saturating_add(bytes);
                uploaded_batches += 1;
                self.upload_cursor = (batch_index + 1) % batch_count;
            }
        }
        if let Some(grid) = grid {
            if grid.is_empty() {
                // An empty upload means the user disabled the grid. Clear the draw
                // count explicitly; retaining the previous count leaves stale lines.
                self.grid_count = 0;
            } else {
                if Self::upload(device, queue, &mut self.grid_buffer, &mut self.grid_capacity, grid, "Drafton grid vertices") {
                    self.grid_count = grid.len() as u32;
                } else {
                    self.grid_count = 0;
                }
            }
        }
        dirty_models.iter().any(|dirty| *dirty)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum DisplayMode {
    Shaded,
    ShadedWithEdges,
    FreeShaded,
    Wireframe,
}

struct ViewportCallback {
    buffers: Arc<Mutex<RenderBuffers>>,
    display_mode: DisplayMode,
    depth_size: [u32; 2],
    section_active: bool,
}

impl CallbackTrait for ViewportCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        _queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        _resources: &mut CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if !self.section_active && matches!(self.display_mode, DisplayMode::ShadedWithEdges | DisplayMode::FreeShaded) {
            if let Ok(mut buffers) = self.buffers.lock() {
                buffers.ensure_ao_depth(device, self.depth_size);
                if let Some((_, view, _)) = &buffers.ao_depth {
                    let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("Drafton viewport depth prepass"),
                        color_attachments: &[],
                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                            view,
                            depth_ops: Some(wgpu::Operations {
                                load: wgpu::LoadOp::Clear(1.0),
                                store: wgpu::StoreOp::Store,
                            }),
                            stencil_ops: None,
                        }),
                        ..Default::default()
                    });
                    pass.set_pipeline(&buffers.depth_prepass_pipeline);
                    pass.set_bind_group(0, &buffers.camera_bind_group, &[]);
                    for batch in buffers.batch_buffers.iter().flatten() {
                        for chunk in &batch.triangle_chunks {
                            if chunk.vertex_count > 0 {
                                pass.set_vertex_buffer(0, chunk.buffer.slice(..));
                                pass.draw(0..chunk.vertex_count, 0..1);
                            }
                        }
                    }
                }
            }
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        _resources: &CallbackResources,
    ) {
        let Ok(buffers) = self.buffers.lock() else { return };
        render_pass.set_bind_group(0, &buffers.camera_bind_group, &[]);
        if self.display_mode != DisplayMode::Wireframe {
            if let Some(ao_group) = buffers.ao_group.as_ref().filter(|_| !self.section_active && self.display_mode != DisplayMode::Shaded) {
                render_pass.set_pipeline(&buffers.triangle_pipeline);
                render_pass.set_bind_group(1, ao_group, &[]);
            } else {
                render_pass.set_pipeline(&buffers.fallback_triangle_pipeline);
            }
            for batch in buffers.batch_buffers.iter().flatten() {
                for chunk in &batch.triangle_chunks {
                    if chunk.vertex_count > 0 {
                        render_pass.set_vertex_buffer(0, chunk.buffer.slice(..));
                        render_pass.draw(0..chunk.vertex_count, 0..1);
                    }
                }
            }
        }
        if matches!(self.display_mode, DisplayMode::ShadedWithEdges | DisplayMode::Wireframe) {
            render_pass.set_pipeline(&buffers.line_pipeline);
            for batch in buffers.batch_buffers.iter().flatten() {
                for chunk in &batch.line_chunks {
                    if chunk.vertex_count >= 2 {
                        render_pass.set_vertex_buffer(0, chunk.buffer.slice(..));
                        render_pass.draw(0..6, 0..chunk.vertex_count / 2);
                    }
                }
            }
        }
        if buffers.grid_count > 0 && !self.section_active && self.display_mode != DisplayMode::Shaded {
            render_pass.set_pipeline(&buffers.grid_pipeline);
            render_pass.set_vertex_buffer(0, buffers.grid_buffer.slice(..));
            render_pass.draw(0..buffers.grid_count, 0..1);
        }
    }
}

/// Progress events from the background definition-sheet batch job.
enum BatchSheetEvent {
    Page {
        done: usize,
        total: usize,
        title: String,
        geometry: cad_ir::GeometryId,
        page: drawing_workspace::Page,
        warning: Option<String>,
    },
    Finished {
        total: usize,
        pages: usize,
        errors: Vec<String>,
    },
}

struct MyCadApp {
    models: Vec<ModelItem>,
    model_tree_cache: Option<ModelTreeNode>,
    tree_filter: String,
    meshes: Vec<Mesh>,
    total_triangles: usize,
    visible_triangles: usize,
    visible_model_count: usize,
    model_vertex_cache: Vec<(Vec<GpuVertex>, Vec<GpuVertex>)>,
    face_details_by_model: Vec<std::collections::HashMap<u64, FaceInfo>>,
    source_brep: Option<Arc<Vec<u8>>>,
    /// Retain the validated source-neutral document for properties, topology and future OCCT consumers.
    ir_document: Option<Arc<Document>>,
    ir_model_refs: Vec<ConsumedModelRef>,
    /// All exact OCCT solids bound to each placed viewport model, in geometry-local coordinates.
    /// ModelItem::solid remains the primary-solid compatibility handle; this collection prevents
    /// additional solids in a multi-solid GeometryId from being discarded by the frontend.
    ir_model_solids: Vec<Vec<Solid>>,
    /// Canonical geometry-local solids; export resolves by GeometryId so a viewport
    /// model containing several geometries never exports the combined set repeatedly.
    ir_solids_by_geometry: std::collections::HashMap<cad_ir::GeometryId, Vec<Solid>>,
    /// Placed B-Rep/Hybrid references emitted by the single IR consumer.
    /// Exact topology itself remains in ir_document and is resolved by GeometryId.
    ir_exact_geometries: Vec<ConsumedExactGeometry>,
    /// One canonical exact-geometry service shared by AI, DFM and AAG.
    ir_exact_bundle: exact_geometry::ExactGeometryBundle,
    feature_results: Vec<ModelRecognizedFeature>,
    geometry_topology_results: Vec<ModelGeometryTopology>,
    aag_document: Option<Arc<Document>>,
    feature_diagnostics: Vec<String>,
    feature_status: String,
    feature_running: bool,
    feature_receiver: Option<mpsc::Receiver<FeatureRecognitionMessage>>,
    /// AAG-rs AI recognition results (third engine; independent of Quiddity results).
    aag_features: Vec<ModelAagFeature>,
    aag_geometry_results: Vec<aag_recognition::AagGeometryResult>,
    aag_diagnostics: Vec<String>,
    aag_status: String,
    aag_running: bool,
    aag_receiver: Option<mpsc::Receiver<AagRecognitionMessage>>,
    aag_ai_document: Option<Arc<Document>>,
    selected_aag_feature: Option<usize>,
    show_aag_window: bool,
    tree_highlight_models: std::collections::HashSet<usize>,
    feature_highlight_models: std::collections::HashSet<usize>,
    /// Exact viewport triangle ordinals, scoped to each placed model.
    feature_highlight_triangles: std::collections::HashMap<usize, std::collections::HashSet<usize>>,
    /// Exact OCCT TShape edge IDs highlighted as overlaid 3D polylines.
    feature_highlight_edge_ids: std::collections::HashMap<(usize, cad_ir::GeometryId), std::collections::HashSet<u64>>,
    active_feature_category: Option<FeatureCategory>,
    selected_feature_result: Option<usize>,
    selected_topology_entity: Option<(usize, cad_ir::topology::TopologyId, String)>,
    dirty_models: Vec<bool>,
    gpu_dirty_models: Vec<bool>,
    grid_dirty: bool,
    selected_model: Option<usize>,
    selected_face: Option<u64>,
    selected_edge: Option<usize>,
    /// Per-model color overrides from the migrated Appearance Profiler: (model index, 0xAARRGGBB).
    edge_selection_mode: bool,
    current_file: Option<PathBuf>,
    log: Vec<String>,
    status: String,
    camera: Camera,
    capture_dir: Option<PathBuf>,
    capture_stage: usize,
    capture_wait: u32,
    capture_pending: bool,
    section_box: Option<([f64; 3], [f64; 3])>,
    explode: f64,
    show_grid: bool,
    display_mode: DisplayMode,
    render_dirty: bool,
    geometry_dirty: bool,
    last_aspect: f32,
    last_viewport_size: Vec2,
    last_viewport_mode: DisplayMode,
    gpu_device: wgpu::Device,
    gpu_queue: wgpu::Queue,
    gpu_buffers: Arc<Mutex<RenderBuffers>>,
    pending_load: Option<mpsc::Receiver<StepLoadMessage>>,
    loading_path: Option<PathBuf>,
    loading_started: Option<Instant>,
    /// Last time the loader thread delivered a message; timeout is inactivity-based.
    loading_last_activity: Option<Instant>,
    /// Human-readable phase from the loader (e.g. "解析 STEP/XDE" or "转换 B-Rep 与网格 12/1726").
    loading_progress: Option<String>,
    show_console: bool,
    /// 帮助弹窗（帮助页 → 帮助）.
    show_help_dialog: bool,
    /// 关于弹窗（帮助页 → 关于）.
    show_about_dialog: bool,
    ribbon_tab: usize,
    drawing_options: SheetOptions,
    drawing_workspace: drawing_workspace::Workspace,
    /// True while the central area showed a drawing sheet instead of the 3D viewport.
    was_in_drawing: bool,
    sheet_receiver: Option<mpsc::Receiver<Result<(String,cad_ir::GeometryId,drawing_workspace::Page),String>>>,
    batch_sheet_receiver: Option<mpsc::Receiver<BatchSheetEvent>>,
    section_axis: usize,
    section_offset_mm: f64,
    drawing_job_receiver: Option<mpsc::Receiver<Result<String,String>>>,
    projection_receiver: Option<mpsc::Receiver<Result<(u64,usize,drawing_workspace::ProjectionSide,ProjectionView,Option<([f64;3],[f64;3])>,String,drawing_workspace::Page),String>>>,
    theme: usize,
    /// Center-viewport popup with the full B-Rep recognition result details.
    show_recognition_window: bool,
    /// Center-viewport popup with all drawing-style settings (replaces the old tab).
    show_drawing_style: bool,
    /// Format used by "导出当前" (svg / pdf / dxf / png).
    export_format: String,
    /// Phase 7: DFM-rs analysis state, rule manager and 3D overlay colours.
    dfm: dfm::DfmState,
    /// AI 评估预测（多模型注册表/运行时、面级工艺结果与着色）。
    ai: ai::AiState,
}

impl MyCadApp {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        startup_log("MyCadApp::new entered.");
        apply_cad_theme(&cc.egui_ctx, 0);
        // PNG 解码加载器：帮助/关于弹窗内嵌图片所需。
        egui_extras::install_image_loaders(&cc.egui_ctx);
        let render_state = cc.wgpu_render_state.as_ref().unwrap_or_else(|| {
            panic!("Drafton 未获得 eframe wgpu 渲染设备；请检查显卡驱动和图形后端。")
        });
        startup_log("eframe wgpu render state acquired; creating CAD render pipelines.");
        let gpu_buffers = Arc::new(Mutex::new(RenderBuffers::new(
            &render_state.device,
            render_state.target_format,
        )));

        let mut app = Self {
            models: Vec::new(),
            model_tree_cache: None,
            tree_filter: String::new(),
            meshes: Vec::new(),
            total_triangles: 0,
            visible_triangles: 0,
            visible_model_count: 0,
            model_vertex_cache: Vec::new(),
            face_details_by_model: Vec::new(),
            source_brep: None,
            ir_document: None,
            ir_model_refs: Vec::new(),
            ir_model_solids: Vec::new(),
            ir_solids_by_geometry: std::collections::HashMap::new(),
            ir_exact_geometries: Vec::new(),
            ir_exact_bundle: exact_geometry::ExactGeometryBundle::default(),
            feature_results: Vec::new(),
            geometry_topology_results: Vec::new(),
            aag_document: None,
            feature_diagnostics: Vec::new(),
            feature_status: "尚未执行 B-Rep 特征识别".into(),
            feature_running: false,
            feature_receiver: None,
            aag_features: Vec::new(),
            aag_geometry_results: Vec::new(),
            aag_diagnostics: Vec::new(),
            aag_status: "尚未执行 AAG-rs AI 识别".into(),
            aag_running: false,
            aag_receiver: None,
            aag_ai_document: None,
            selected_aag_feature: None,
            show_aag_window: false,
            tree_highlight_models: std::collections::HashSet::new(),
            feature_highlight_models: std::collections::HashSet::new(),
            feature_highlight_triangles: std::collections::HashMap::new(),
            feature_highlight_edge_ids: std::collections::HashMap::new(),
            active_feature_category: None,
            selected_feature_result: None,
            selected_topology_entity: None,
            dirty_models: Vec::new(),
            gpu_dirty_models: Vec::new(),
            grid_dirty: true,
            selected_model: None,
            selected_face: None,
            selected_edge: None,
            edge_selection_mode: false,
            current_file: None,
            log: vec!["Drafton Rust CAD application started.".into()],
            status: "就绪".into(),
            camera: Camera::default(),
            capture_dir: None,
            capture_stage: 0,
            capture_wait: 0,
            capture_pending: false,
            section_box: None,
            explode: 0.0,
            show_grid: false,
            display_mode: DisplayMode::ShadedWithEdges,
            render_dirty: true,
            geometry_dirty: true,
            last_aspect: 1.0,
            last_viewport_size: Vec2::ZERO,
            last_viewport_mode: DisplayMode::ShadedWithEdges,
            gpu_device: render_state.device.clone(),
            gpu_queue: render_state.queue.clone(),
            gpu_buffers,
            pending_load: None,
            loading_path: None,
            loading_started: None,
            loading_last_activity: None,
            loading_progress: None,
            show_console: false,
            show_help_dialog: false,
            show_about_dialog: false,
            ribbon_tab: 0,
            dfm: dfm::DfmState::default(),
            ai: ai::AiState::default(),
            drawing_options: SheetOptions::drawing_defaults(),
            drawing_workspace: drawing_workspace::Workspace::default(),
            was_in_drawing: false,
            sheet_receiver: None,
            batch_sheet_receiver: None,
            section_axis: 1,
            section_offset_mm: 0.0,
            drawing_job_receiver: None,
            projection_receiver: None,
            theme: 0,
            show_recognition_window: false,
            show_drawing_style: false,
            export_format: "svg".into(),
        };
        startup_log("GPU pipelines initialized; empty CAD workspace is ready.");
        // Optional: start on a specific ribbon page (0..=5) for UI verification.
        if let Ok(tab) = std::env::var("DRAFTON_RIBBON_TAB") {
            if let Ok(index) = tab.trim().parse::<usize>() { app.ribbon_tab = index.min(7); }
        }
        app.status = "就绪：请打开模型文件".into();
        app
    }

    fn mark_model_dirty(&mut self, index: usize) {
        if index < self.dirty_models.len() {
            self.dirty_models[index] = true;
        }
        if index < self.gpu_dirty_models.len() {
            self.gpu_dirty_models[index] = true;
        }
    }

    fn mark_all_models_dirty(&mut self) {
        self.dirty_models.resize(self.meshes.len(), true);
        self.dirty_models.fill(true);
        self.gpu_dirty_models.resize(self.meshes.len(), true);
        self.gpu_dirty_models.fill(true);
    }

    fn select_tree_models(&mut self, indices: &[usize]) {
        let next: std::collections::HashSet<_> = indices.iter().copied()
            .filter(|&index| self.models.get(index).is_some_and(|model| model.visible && !model.suppressed))
            .collect();
        if next.is_empty() { return; }
        let mut changed = self.tree_highlight_models.clone();
        changed.extend(self.feature_highlight_models.iter().copied());
        changed.extend(self.feature_highlight_triangles.keys().copied());
        changed.extend(self.feature_highlight_edge_ids.keys().map(|(index, _)| *index));
        changed.extend(self.selected_model);
        changed.extend(next.iter().copied());
        self.tree_highlight_models = next;
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.selected_model = indices.iter().copied().find(|index| self.tree_highlight_models.contains(index));
        self.selected_face = None;
        self.selected_edge = None;
        for index in changed { self.mark_model_dirty(index); }
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!("已选择并高亮 {} 个可见构件", self.tree_highlight_models.len());
    }

    fn log(&mut self, message: impl Into<String>) {
        self.log.push(message.into());
        if self.log.len() > 500 {
            self.log.remove(0);
        }
    }

    fn selected_drawing_topology(&self) -> Result<&ModelGeometryTopology,String> {
        let model_index=self.selected_model.ok_or("请先在结构树选择一个构件")?;
        if let Some((index,_,_))=self.selected_topology_entity.as_ref() {
            if let Some(topology)=self.geometry_topology_results.get(*index).filter(|t|t.model_index==model_index){
                return Ok(topology);
            }
        }
        if let Some(item)=self.selected_feature_result.and_then(|i|self.feature_results.get(i)).filter(|item|item.model_index==model_index){
            let mut candidates=self.geometry_topology_results.iter().filter(|t|t.model_index==model_index&&t.geometry_id==item.geometry_id);
            if let Some(topology)=candidates.next(){
                if candidates.next().is_none(){return Ok(topology);}
            }
        }
        let mut candidates=self.geometry_topology_results.iter().filter(|t|t.model_index==model_index);
        let topology=candidates.next().ok_or("当前构件尚无 B-Rep 识别结果；请先执行识别")?;
        if candidates.next().is_some(){return Err("请在右侧拓扑属性中选择具体几何体".into());}
        Ok(topology)
    }

    fn can_export_selected_drawing(&self)->bool {
        self.selected_drawing_topology().is_ok_and(|topology| {
            let required=if self.drawing_options.isometric{&ProjectionView::ALL[..]}else{&ProjectionView::ORTHOGRAPHIC[..]};
            required.iter().all(|kind|topology.projection_views.iter().any(|v|v.view==*kind&&!v.drawing.curves.is_empty()))
        })
    }

    fn create_projection_sheet(&mut self,ctx:&egui::Context,options:SheetOptions){
        if self.pending_load.is_some()||self.feature_running||self.sheet_receiver.is_some()||self.batch_sheet_receiver.is_some()||self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){self.status="模型、识别或图纸任务正在执行".into();return;}
        if options.has_native_annotations(){
            self.create_native_sheet(ctx,options);return;
        }
        let result=(||->Result<_,String>{
            let topology=self.selected_drawing_topology()?;
            let title=self.models.get(topology.model_index).map_or("构件",|m|m.name.as_str()).to_owned();
            let inputs:Vec<_>=topology.projection_views.iter().map(|p|{
                let backend=p.drawing.diagnostics.messages.iter().find_map(|msg|
                    msg.strip_prefix("HLR backend: ").and_then(|s|s.split(';').next())).unwrap_or("未验证");
                SheetInput{view:p.view,drawing:&p.drawing,annotations:&[],backend,section:None}
            }).collect();
            let page=drawing_sheet::preview_projection_sheet(&inputs,&options,&title)?;
            Ok((title,topology.geometry_id,page))
        })();
        match result{
            Ok((title,geometry,page))=>{
                let sheet_options=options.clone();
                self.drawing_workspace.add_with_options(title,geometry,page,&sheet_options);
                self.status="已建立二维投影图纸（尚未附加自动标注）".into();
            },
            Err(error)=>self.status=error,
        }
    }

    fn create_native_sheet(&mut self,ctx:&egui::Context,options:SheetOptions){
        let prepared=(||->Result<_,String>{
            let topology=self.selected_drawing_topology()?;
            if topology.recognizer_failure_count!=0{return Err("原版识别不完整，不能生成自动标注图纸".into());}
            let geometry=topology.geometry_id.ok_or("几何身份缺失")?;
            for p in topology.projection_views.iter(){
                let backend=p.drawing.diagnostics.messages.iter().find_map(|msg|
                    msg.strip_prefix("HLR backend: ").and_then(|s|s.split(';').next())).unwrap_or("未验证");
                if backend!="Haecceity"{return Err("备用投影不能绑定原版尺寸".into());}
            }
            Ok((geometry,topology.model_index,topology.projection_views.clone()))
        })();
        let (geometry,model_index,views)=match prepared{Ok(v)=>v,Err(e)=>{self.status=e;return;}};
        let document=self.ir_document.clone();
        let solid=self.models.get(model_index).and_then(|m|m.solid.clone());
        let title=self.models.get(model_index).map_or_else(||"构件".into(),|m|m.name.clone());
        let source=self.current_file.clone();
        let (tx,rx)=mpsc::channel();
        self.sheet_receiver=Some(rx);
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-native-sheet".into()).spawn(move||{
            let result=(||->Result<_,String>{
                let (inventory,_,_)=drawing_requirements::with_part(document.as_deref(),solid.as_ref(),source.as_deref(),geometry,
                    |brep,part|drawing_requirements::requirement_inventory(brep,part,geometry))?;
                let inputs:Vec<_>=views.iter().map(|p|SheetInput{view:p.view,drawing:&p.drawing,annotations:&[],backend:"Haecceity",section:None}).collect();
                let page=drawing_sheet::preview_planned_sheet(&inputs,&options,&title,None,geometry.0,inventory)?;
                Ok((title,geometry,page))
            })();
            let _=tx.send(result);ctx.request_repaint();
        });
        match worker{Ok(_)=>self.status="正在生成原版 PMI 图纸".into(),Err(e)=>{self.sheet_receiver=None;self.status=format!("无法启动图纸任务：{e}");}}
    }

    /// Batch only the existing analysed definition geometry, not occurrences.
    /// Every definition with projected HLR curves gets its own sheet. Native
    /// annotations are used when Quiddity evidence is complete; otherwise the
    /// sheet falls back to HLR-only projection instead of failing the batch.
    fn create_batch_sheets(&mut self,ctx:&egui::Context){
        if self.pending_load.is_some()||self.feature_running||self.sheet_receiver.is_some()||self.batch_sheet_receiver.is_some()||self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){
            self.status="模型、识别或图纸任务正在执行".into();return;
        }
        let mut seen=std::collections::BTreeSet::new();
        let mut jobs=Vec::new();
        let mut errors=Vec::new();
        let options=self.drawing_options.clone();
        let include_plan=options.has_native_annotations();
        for topology in &self.geometry_topology_results{
            let Some(id)=topology.geometry_id else{errors.push(format!("构件 {} 缺少定义几何身份",topology.model_index));continue;};
            if !seen.insert(id.0){continue;}
            let title=self.models.get(topology.model_index).map_or_else(||format!("Geometry {}",id.0),|m|m.name.clone());
            let has_curves=topology.projection_views.iter().any(|view|!view.drawing.curves.is_empty());
            if !has_curves{
                errors.push(format!("{title}：没有可用投影视图"));
                continue;
            }
            let solid=self.models.get(topology.model_index).and_then(|m|m.solid.clone());
            jobs.push((title,id,topology.projection_views.clone(),solid,topology.recognizer_failure_count==0));
        }
        if jobs.is_empty(){self.status=format!("没有可出图的已识别定义；{}",errors.join("；"));return;}
        let total=jobs.len()+errors.len();
        let document=self.ir_document.clone();
        let source=self.current_file.clone();
        let (tx,rx)=mpsc::channel();
        self.batch_sheet_receiver=Some(rx);
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-batch-sheets".into()).spawn(move||{
            let mut session=drawing_requirements::PartSession::new();
            let mut plain_options=options.clone();
            plain_options.annotations=false;
            plain_options.feature_reference_notes=false;
            plain_options.centerlines=false;
            let mut pages=0usize;
            let mut done=errors.len();
            for (title,id,views,solid,recognition_complete) in jobs{
                done+=1;
                let result=(||->Result<(drawing_workspace::Page,Option<String>),String>{
                    let inputs:Vec<_>=views.iter().map(|p|{
                        let backend=p.drawing.diagnostics.messages.iter().find_map(|msg|
                            msg.strip_prefix("HLR backend: ").and_then(|s|s.split(';').next())).unwrap_or("未验证");
                        SheetInput{view:p.view,drawing:&p.drawing,annotations:&[],backend,section:None}
                    }).collect();
                    if !include_plan{return drawing_sheet::preview_projection_sheet(&inputs,&options,&title).map(|page|(page,None));}
                    if !recognition_complete{
                        return drawing_sheet::preview_projection_sheet(&inputs,&plain_options,&title)
                            .map(|page|(page,Some("原版识别不完整，已仅生成投影视图".into())));
                    }
                    let planned=(||->Result<drawing_workspace::Page,String>{
                        let (inventory,_,_)=session.with_part(document.as_deref(),solid.as_ref(),source.as_deref(),id,
                            |brep,part|drawing_requirements::requirement_inventory(brep,part,id))?;
                        drawing_sheet::preview_planned_sheet(&inputs,&options,&title,None,id.0,inventory)
                    })();
                    match planned{
                        Ok(page)=>Ok((page,None)),
                        Err(reason)=>{
                            drawing_sheet::preview_projection_sheet(&inputs,&plain_options,&title)
                                .map(|page|(page,Some(format!("原版标注不可用（{reason}），已仅生成投影视图"))))
                        }
                    }
                })();
                match result{
                    Ok((page,warning))=>{
                        pages+=1;
                        let _=tx.send(BatchSheetEvent::Page{done,total,title,geometry:id,page,warning});
                    }
                    Err(e)=>errors.push(format!("{title} ({}): {e}",id.0)),
                }
                ctx.request_repaint();
            }
            let _=tx.send(BatchSheetEvent::Finished{total,pages,errors});
            ctx.request_repaint();
        });
        match worker{Ok(_)=>self.status=format!("正在批量生成 {total} 项定义图纸（后台执行）"),Err(e)=>{self.batch_sheet_receiver=None;self.status=format!("无法启动批量出图：{e}");}}
    }

    fn poll_batch_sheets(&mut self,ctx:&egui::Context){
        loop{
            let Some(rx)=self.batch_sheet_receiver.as_ref()else{return;};
            match rx.try_recv(){
                Ok(BatchSheetEvent::Page{done,total,title,geometry,page,warning})=>{
                    let options=self.drawing_options.clone();
                    self.drawing_workspace.add_with_options(title.clone(),Some(geometry),page,&options);
                    self.status=match warning{
                        Some(reason)=>format!("批量出图 {done}/{total}：{title}（{reason}）"),
                        None=>format!("批量出图 {done}/{total}：{title}"),
                    };
                },
                Ok(BatchSheetEvent::Finished{total,pages,errors})=>{
                    self.batch_sheet_receiver=None;
                    self.status=format!("批量出图完成：成功 {pages}/{total}；失败 {} 项。{}",errors.len(),errors.join("；"));
                    self.log(self.status.clone());
                    ctx.request_repaint();
                    return;
                },
                Err(mpsc::TryRecvError::Empty)=>{ctx.request_repaint_after(Duration::from_millis(100));return;},
                Err(mpsc::TryRecvError::Disconnected)=>{self.batch_sheet_receiver=None;self.status="批量出图任务异常结束".into();return;}
            }
        }
    }

    fn poll_sheet(&mut self,ctx:&egui::Context){
        let Some(rx)=self.sheet_receiver.as_ref()else{return;};
        match rx.try_recv(){
            Ok(result)=>{
                self.sheet_receiver=None;
                match result{
                    Ok((title,geometry,page))=>{self.status=if page.annotation_summary.is_empty(){"工程图已建立".into()}else{format!("工程图已建立 · {}",page.annotation_summary)};let options=self.drawing_options.clone();self.drawing_workspace.add_with_options(title,Some(geometry),page,&options);},
                    Err(e)=>self.status=e,
                }
            },
            Err(mpsc::TryRecvError::Empty)=>ctx.request_repaint_after(Duration::from_millis(100)),
            Err(mpsc::TryRecvError::Disconnected)=>{self.sheet_receiver=None;self.status="图纸任务异常结束".into();}
        }
    }

    fn poll_projection_view(&mut self,ctx:&egui::Context){
        let Some(rx)=self.projection_receiver.as_ref() else {return;};
        match rx.try_recv(){
            Ok(result)=>{
                self.projection_receiver=None;
                match result{
                    Ok((sheet_id,base,side,kind,camera,label,page))=>{
                        match self.drawing_workspace.append_projection_view(sheet_id,base,side,kind,camera,label.clone(),page){
                            Ok(index)=>{self.status=format!("已生成关联投影视图 · {label}（视图 {}）",index+1);self.log(self.status.clone());}
                            Err(error)=>self.status=error,
                        }
                    }
                    Err(error)=>self.status=error,
                }
            }
            Err(mpsc::TryRecvError::Empty)=>ctx.request_repaint_after(Duration::from_millis(100)),
            Err(mpsc::TryRecvError::Disconnected)=>{self.projection_receiver=None;self.status="关联投影任务异常结束".into();}
        }
    }

    /// Create a single-view sheet for one basic view (six orthographic
    /// directions, isometric, or the current 3D viewport camera direction).
    fn create_basic_view(&mut self,ctx:&egui::Context,kind:ProjectionView,custom:Option<([f64;3],[f64;3])>){
        if self.pending_load.is_some()||self.feature_running||self.sheet_receiver.is_some()||self.batch_sheet_receiver.is_some()||self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){self.status="模型、识别或图纸任务正在执行".into();return;}
        let (model_index,geometry_id,projection_views)=match self.selected_drawing_topology(){
            Ok(topology)=>{
                let Some(geometry_id)=topology.geometry_id else {self.status="几何身份缺失".into();return;};
                (topology.model_index,geometry_id,topology.projection_views.clone())
            }
            Err(error)=>{self.status=error;return;}
        };
        let title=self.models.get(model_index).map_or_else(||"构件".into(),|model|model.name.clone());
        let label=if kind==ProjectionView::Custom{"当前视图".to_owned()}else{kind.label().to_owned()};
        let mut options=self.drawing_options.clone();
        options.annotations=false;options.feature_reference_notes=false;options.centerlines=false;
        options.isometric=kind==ProjectionView::Isometric;
        if kind!=ProjectionView::Custom{
            if let Some(projection)=projection_views.iter().find(|projection|projection.view==kind&&!projection.drawing.curves.is_empty()){
                let backend=projection.drawing.diagnostics.messages.iter().find_map(|msg|
                    msg.strip_prefix("HLR backend: ").and_then(|s|s.split(';').next())).unwrap_or("未验证");
                let input=drawing_sheet::ViewSheetInput{kind,label:label.clone(),drawing:&projection.drawing,backend};
                match drawing_sheet::preview_views_sheet(&[input],&options,&title){
                    Ok(page)=>{
                        let options_for_sheet=options.clone();
                        self.drawing_workspace.add_with_options(title,Some(geometry_id),page,&options_for_sheet);
                        self.status=format!("已建立单视图图纸 · {label}");
                    }
                    Err(error)=>self.status=error,
                }
                return;
            }
        }
        let document=self.ir_document.clone();
        let solid=self.models.get(model_index).and_then(|model|model.solid.clone());
        let source_path=self.current_file.clone();
        let pending_status=format!("正在生成基本视图 · {label}");
        let (tx,rx)=mpsc::channel();
        self.sheet_receiver=Some(rx);
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-basic-view".into()).spawn(move||{
            let result=(||->Result<(String,cad_ir::GeometryId,drawing_workspace::Page),String>{
                let drawing=drawing_requirements::with_part(document.as_deref(),solid.as_ref(),source_path.as_deref(),geometry_id,|brep,part|{
                    let curves=match custom{
                        Some((toward,up))=>upstream_hlr::project_part_custom_view(brep,part,toward,up)?,
                        None=>upstream_hlr::project_part_views(brep,part,&[kind],&[])?.into_iter().next().map(|(_,curves)|curves).ok_or("投影未返回曲线")?,
                    };
                    let (curves,mut diagnostics)=drawing_engine::preserve_native_curves(&curves,kind)?;
                    diagnostics.messages.push(format!("HLR backend: Haecceity; basic view {label}"));
                    Ok(DrawingView{view:Some(kind),curves,diagnostics,..Default::default()})
                })?;
                let input=drawing_sheet::ViewSheetInput{kind,label:label.clone(),drawing:&drawing,backend:"Haecceity"};
                let page=drawing_sheet::preview_views_sheet(&[input],&options,&title)?;
                Ok((format!("{title} · {label}"),geometry_id,page))
            })();
            let _=tx.send(result);
            ctx.request_repaint();
        });
        match worker{
            Ok(_)=>self.status=pending_status,
            Err(error)=>{self.sheet_receiver=None;self.status=format!("无法启动视图任务：{error}");}
        }
    }

    /// Create an associated projection view on the active sheet from an
    /// existing base view and a paper-space side, using the original Haecceity
    /// projection in the derived 3D direction.
    fn create_associated_projection(&mut self,ctx:&egui::Context,sheet_id:u64,base:usize,side:drawing_workspace::ProjectionSide){
        if self.pending_load.is_some()||self.feature_running||self.sheet_receiver.is_some()||self.batch_sheet_receiver.is_some()||self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){self.status="模型、识别或图纸任务正在执行".into();return;}
        let Some((geometry,base_view,title,mut options))=self.drawing_workspace.projection_base(sheet_id,base) else {self.status="基础视图已不存在".into();return;};
        let Some(geometry_id)=geometry else {self.status="当前图纸缺少三维几何来源，无法生成关联投影".into();return;};
        let first_angle=options.first_angle;
        let (kind,camera)=associated_projection_kind(&base_view,side,first_angle);
        let label=if kind==ProjectionView::Custom{"关联投影".to_owned()}else{kind.label().to_owned()};
        options.annotations=false;options.feature_reference_notes=false;options.centerlines=false;
        options.isometric=kind==ProjectionView::Isometric;
        let topology=self.geometry_topology_results.iter().find(|topology|topology.geometry_id==Some(geometry_id)).cloned();
        if let Some(topology)=&topology{
            if kind!=ProjectionView::Custom{
                if let Some(projection)=topology.projection_views.iter().find(|projection|projection.view==kind&&!projection.drawing.curves.is_empty()){
                    let backend=projection.drawing.diagnostics.messages.iter().find_map(|msg|
                        msg.strip_prefix("HLR backend: ").and_then(|s|s.split(';').next())).unwrap_or("未验证");
                    let input=drawing_sheet::ViewSheetInput{kind,label:label.clone(),drawing:&projection.drawing,backend};
                    match drawing_sheet::preview_views_sheet(&[input],&options,&title){
                        Ok(page)=>{
                            match self.drawing_workspace.append_projection_view(sheet_id,base,side,kind,camera,label.clone(),page){
                                Ok(index)=>self.status=format!("已生成关联投影视图 · {label}（视图 {}）",index+1),
                                Err(error)=>self.status=error,
                            }
                        }
                        Err(error)=>self.status=error,
                    }
                    return;
                }
            }
        }
        let document=self.ir_document.clone();
        let solid=topology.as_ref().and_then(|topology|self.models.get(topology.model_index)).and_then(|model|model.solid.clone());
        let source_path=self.current_file.clone();
        let pending_status=format!("正在生成关联投影视图 · {label}");
        let (tx,rx)=mpsc::channel();
        self.projection_receiver=Some(rx);
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-associated-projection".into()).spawn(move||{
            let result=(||->Result<(u64,usize,drawing_workspace::ProjectionSide,ProjectionView,Option<([f64;3],[f64;3])>,String,drawing_workspace::Page),String>{
                let drawing=drawing_requirements::with_part(document.as_deref(),solid.as_ref(),source_path.as_deref(),geometry_id,|brep,part|{
                    let curves=match camera{
                        Some((toward,up))=>upstream_hlr::project_part_custom_view(brep,part,toward,up)?,
                        None=>upstream_hlr::project_part_views(brep,part,&[kind],&[])?.into_iter().next().map(|(_,curves)|curves).ok_or("投影未返回曲线")?,
                    };
                    let (curves,mut diagnostics)=drawing_engine::preserve_native_curves(&curves,kind)?;
                    diagnostics.messages.push(format!("HLR backend: Haecceity; associated view {label}"));
                    Ok(DrawingView{view:Some(kind),curves,diagnostics,..Default::default()})
                })?;
                let input=drawing_sheet::ViewSheetInput{kind,label:label.clone(),drawing:&drawing,backend:"Haecceity"};
                let page=drawing_sheet::preview_views_sheet(&[input],&options,&title)?;
                Ok((sheet_id,base,side,kind,camera,label,page))
            })();
            let _=tx.send(result);
            ctx.request_repaint();
        });
        match worker{
            Ok(_)=>self.status=pending_status,
            Err(error)=>{self.projection_receiver=None;self.status=format!("无法启动关联投影任务：{error}");}
        }
    }

    fn export_selected_drawing(&mut self, ctx:&egui::Context) {
        if self.pending_load.is_some()||self.feature_running||self.sheet_receiver.is_some()||self.batch_sheet_receiver.is_some()||self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){self.status="已有模型、识别或出图任务正在执行".into();return;}
        let include_plan=self.drawing_options.has_native_annotations();
        let result=(||->Result<(Option<String>,usize,Option<cad_ir::GeometryId>,Arc<Vec<ModelProjectionView>>),String>{
            let topology=self.selected_drawing_topology()?;
            if include_plan&&(topology.recognizer_failure_count!=0||topology.geometry_id.is_none()){
                return Err("原版识别不完整或几何身份缺失；不能附加尺寸规划。可选择仅导出投影。".into());
            }
            let title=self.models.get(topology.model_index).map_or("构件",|model|model.name.as_str());
            let inputs:Vec<_>=topology.projection_views.iter().map(|projection|{
                let backend=projection.drawing.diagnostics.messages.iter().find_map(|msg|
                    msg.strip_prefix("HLR backend: ").and_then(|s|s.split(';').next())).unwrap_or("未验证");
                SheetInput{view:projection.view,drawing:&projection.drawing,annotations:&[],backend,section:None}
            }).collect();
            let svg=if include_plan {
                if inputs.iter().any(|input|input.backend!="Haecceity") {return Err("备用 OCCT 投影不能绑定原版尺寸规划".into());}
                None
            }else{Some(drawing_sheet::export_svg(&inputs,&self.drawing_options,title,None)?)};
            Ok((svg,topology.model_index,topology.geometry_id,topology.projection_views.clone()))
        })();
        let (svg,model_index,geometry_id,projection_views)=match result{Ok(result)=>result,Err(error)=>{self.status=error;return;}};
        let label=geometry_id.map_or_else(||"selected".into(),|id|id.0.to_string());
        let Some(path)=rfd::FileDialog::new().add_filter("SVG 工程图",&["svg"])
            .set_file_name(&format!("geometry_{label}.svg")).save_file()else{return;};
        if let Some(svg)=svg {
            self.status=match std::fs::write(&path,svg){
                Ok(())=>format!("工程图投影已导出（未放置自动尺寸）：{}",path.display()),
                Err(error)=>format!("写入 SVG 失败：{error}"),
            };
            return;
        }
        let Some(geometry_id)=geometry_id else{self.status="几何身份缺失".into();return;};
        let document=self.ir_document.clone();
        let solid=self.models.get(model_index).and_then(|model|model.solid.clone());
        let source_path=self.current_file.clone();
        let options=self.drawing_options.clone();
        let title=self.models.get(model_index).map_or_else(||"构件".into(),|model|model.name.clone());
        let (sender,receiver)=mpsc::channel();
        self.drawing_job_receiver=Some(receiver);
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-native-drawing-plan".into()).spawn(move||{
            let result=(||->Result<String,String>{
                let (inventory,_,_)=drawing_requirements::with_part(document.as_deref(),solid.as_ref(),source_path.as_deref(),geometry_id,
                    |brep,part|drawing_requirements::requirement_inventory(brep,part,geometry_id))?;
                let inputs:Vec<_>=projection_views.iter().map(|p|SheetInput{view:p.view,drawing:&p.drawing,annotations:&[],backend:"Haecceity",section:None}).collect();
                let page=drawing_sheet::preview_planned_sheet(&inputs,&options,&title,None,geometry_id.0,inventory)?;
                std::fs::write(&path,&page.svg).map_err(|e|format!("写入 SVG 失败：{e}"))?;
                Ok(format!("{} · {}",page.annotation_summary,path.display()))
            })();
            let _=sender.send(result);
            ctx.request_repaint();
        });
        match worker{
            Ok(_)=>self.status="正在调用 Quiddity 原版尺寸规划…".into(),
            Err(error)=>{self.drawing_job_receiver=None;self.status=format!("无法启动尺寸规划线程：{error}");}
        }
    }

    fn start_section_export(&mut self,ctx:&egui::Context,create_sheet:bool) {
        if self.pending_load.is_some()||self.feature_running||self.sheet_receiver.is_some()||self.batch_sheet_receiver.is_some()||self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){self.status="已有出图任务正在执行".into();return;}
        let (model_index,geometry_id)=match self.selected_drawing_topology(){
            Ok(t) if (self.drawing_options.annotations||self.drawing_options.centerlines)&&t.recognizer_failure_count!=0=>{self.status="原版识别不完整；取消自动尺寸和中心线后可单独导出剖视图".into();return;},
            Ok(t)=>match t.geometry_id{Some(id)=>(t.model_index,id),None=>{self.status="几何身份不可用".into();return;}},
            Err(error)=>{self.status=error;return;}
        };
        if !self.section_offset_mm.is_finite(){self.status="剖切偏移必须是有限数值".into();return;}
        let (view,axis)=match self.section_axis {
            0=>(ProjectionView::Right,[1.,0.,0.]),1=>(ProjectionView::Front,[0.,1.,0.]),_=>(ProjectionView::Top,[0.,0.,1.]),
        };
        // Haecceity keeps the positive-normal half; the viewer must be on
        // the removed side. Keep the coordinate offset independent of that sign.
        let normal=view.camera().0.map(|v|-v);
        let offset=self.section_offset_mm;
        let document=self.ir_document.clone();
        let solid=self.models.get(model_index).and_then(|model|model.solid.clone());
        let source_path=self.current_file.clone();
        let title=self.models.get(model_index).map_or_else(||"构件".into(),|m|m.name.clone());
        let options=self.drawing_options.clone();
        let path=if create_sheet{None}else{
            let Some(path)=rfd::FileDialog::new().add_filter("SVG 剖视图",&["svg"])
                .set_file_name(&format!("geometry_{}_section.svg",geometry_id.0)).save_file()else{return;};
            Some(path)
        };
        let (sender,receiver)=mpsc::channel();
        let (sheet_tx,sheet_rx)=mpsc::channel();
        if create_sheet{self.sheet_receiver=Some(sheet_rx);}else{self.drawing_job_receiver=Some(receiver);}
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-haecceity-section".into()).spawn(move||{
            let result=(||->Result<(String,drawing_workspace::Page),String>{
                let (curves,contours,inventory)=drawing_requirements::with_part(document.as_deref(),solid.as_ref(),source_path.as_deref(),geometry_id,
                    |brep,part|{
                        let origin=axis.map(|v|v*offset);
                        let (curves,contours)=upstream_hlr::project_part_section(brep,part,1.0,view,origin,normal)?;
                        let inventory=if options.annotations||options.centerlines{
                            let context=native_pmi::SectionContext{view,origin,normal,curves:&curves};
                            Some(drawing_requirements::section_requirement_inventory(brep,part,geometry_id,&context)?.0)
                        }else{None};
                        Ok((curves,contours,inventory))
                    })?;
                if contours.is_empty(){return Err("原版 Haecceity 没有返回剖切轮廓；请调整局部坐标偏移".into());}
                let contour_points=upstream_hlr::section_view_points(view,&contours)?;
                let section=drawing_engine::prepare_section_contours(contour_points,DrawingTolerance::default().endpoint_mm)?;
                let (curves,mut diagnostics)=drawing_engine::preserve_native_curves(&curves,view)?;
                diagnostics.messages.push(format!("HLR backend: Haecceity; section contours: {}",contours.len()));
                let drawing=DrawingView{view:Some(view),curves,diagnostics,..Default::default()};
                let input=[SheetInput{view,drawing:&drawing,annotations:&[],backend:"Haecceity",section:Some(&section)}];
                let label=format!("剖视 A-A · 局部 {} = {:.3} mm",match view{ProjectionView::Right=>"X",ProjectionView::Front=>"Y",_=>"Z"},offset);
                let page=if let Some(report)=inventory{
                    drawing_sheet::preview_planned_sheet(&input,&options,&title,Some(&label),geometry_id.0,report)?
                }else{drawing_sheet::preview_sheet(&input,&options,&title,Some(&label),&[],&[])?};
                if let Some(path)=&path{std::fs::write(path,&page.svg).map_err(|e|format!("写入剖视图失败：{e}"))?;}
                let hatch=if !options.hatch{"未启用剖面线".into()}else if let Some(reason)=&section.hatch_refusal{format!("只绘制轮廓，未填充：{reason}")}else{format!("{} 个闭环已按奇偶规则填充",section.closed_loops.len())};
                Ok((format!("Haecceity 剖视图（{} 条原版剖切轮廓；{}）{}",contours.len(),hatch,page.annotation_summary),page))
            })();
            if create_sheet{
                let _=sheet_tx.send(result.map(|(_,page)|(format!("{title} · 剖视 A-A"),geometry_id,page)));
            }else{
                let _=sender.send(result.map(|(message,_)|message));
            }
            ctx.request_repaint();
        });
        match worker{
            Ok(_)=>self.status="正在调用 Haecceity 原版剖切…".into(),
            Err(error)=>{self.drawing_job_receiver=None;self.sheet_receiver=None;self.status=format!("无法启动剖切线程：{error}");}
        }
    }

    fn start_dimension_requirement_export(&mut self,ctx:&egui::Context){
        if self.drawing_job_receiver.is_some()||self.projection_receiver.is_some(){self.status="已有出图任务正在执行".into();return;}
        let (model_index,geometry_id)=match self.selected_drawing_topology(){
            Ok(t) if t.recognizer_failure_count==0=>match t.geometry_id{
                Some(id)=>(t.model_index,id),None=>{self.status="几何身份不可用".into();return;}
            },
            Ok(_)=>{self.status="原版识别不完整，拒绝生成尺寸规划".into();return;},
            Err(error)=>{self.status=error;return;}
        };
        let document=self.ir_document.clone();
        let solid=self.models.get(model_index).and_then(|model|model.solid.clone());
        let source_path=self.current_file.clone();
        let Some(path)=rfd::FileDialog::new().add_filter("Quiddity 原版尺寸规划",&["json"])
            .set_file_name(&format!("geometry_{}_dimensions.json",geometry_id.0)).save_file()else{return;};
        let (sender,receiver)=mpsc::channel();
        self.drawing_job_receiver=Some(receiver);
        let ctx=ctx.clone();
        let worker=thread::Builder::new().name("drafton-quiddity-dimension-plan".into()).spawn(move||{
            let result=(||->Result<String,String>{
                let (inventory,required,conveyed)=drawing_requirements::with_part(document.as_deref(),solid.as_ref(),source_path.as_deref(),geometry_id,
                    |brep,part|drawing_requirements::requirement_inventory(brep,part,geometry_id))?;
                let json=serde_json::to_vec_pretty(&inventory).map_err(|e|format!("序列化尺寸规划失败：{e}"))?;
                std::fs::write(&path,json).map_err(|e|format!("写入尺寸规划失败：{e}"))?;
                Ok(format!("Quiddity 原版尺寸规划已导出：{} 项要求 / {} 项已表达或延后：{}",required,conveyed,path.display()))
            })();
            let _=sender.send(result);
            ctx.request_repaint();
        });
        match worker{
            Ok(_)=>self.status="正在调用 Quiddity 原版尺寸规划…".into(),
            Err(error)=>{self.drawing_job_receiver=None;self.status=format!("启动尺寸规划失败：{error}");}
        }
    }

    fn poll_drawing_job(&mut self,ctx:&egui::Context){
        let Some(receiver)=self.drawing_job_receiver.as_ref() else{return;};
        match receiver.try_recv(){
            Ok(result)=>{self.drawing_job_receiver=None;self.status=result.unwrap_or_else(|error|format!("出图任务失败：{error}"));self.log(self.status.clone());}
            Err(mpsc::TryRecvError::Empty)=>ctx.request_repaint_after(Duration::from_millis(100)),
            Err(mpsc::TryRecvError::Disconnected)=>{self.drawing_job_receiver=None;self.status="出图任务线程异常结束".into();}
        }
    }

    /// Extracts grid lines from loaded models whose name/class contains "Grid",
    /// using each model's world bounds as an axis line.


    /// Add one appearance profiler rule from the task-panel editor (条件/颜色/透明度).



    /// Projects the loaded models into search nodes for set/appearance evaluation.








    /// Starts/stops collecting viewport points for point/polyline measurements.







    /// 打开：仅 OCCT STEP 路线。只接受 STEP/STP，直接走内核 STEP 加载器。
    fn open_step(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("STEP 模型", &["step", "stp"])
            .pick_file()
        else { return; };
        self.open_model_path(path);
    }

    /// 导入：统一 cad-IR 路线，覆盖全部 10 种格式族。
    fn import_file(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("CAD 模型（STEP/XDE + cad-IR 统一导入）", &[
                "rvm", "nwd", "nwc", "rvt", "vue", "glb", "gltf",
                "step", "stp", "catpart", "catproduct", "prt", "asm", "ipt", "iam", "sldprt", "sldasm",
            ])
            .pick_file()
        else { return; };
        self.open_model_path(path);
    }

    fn is_interchange_path(path: &PathBuf) -> bool {
        path.extension()
            .and_then(|value| value.to_str())
            .is_some_and(|value| matches!(
                value.to_ascii_lowercase().as_str(),
                "rvt" | "rvm" | "rwd" | "nwd" | "nwc" | "vue" | "glb" | "gltf"
                    | "step" | "stp" | "ipt" | "iam" | "sldprt" | "sldasm"
                    | "catpart" | "catproduct" | "prt" | "asm"
            ))
    }

    fn capture_regression(&mut self, ctx: &egui::Context) {
        let Some(dir) = self.capture_dir.clone() else { return; };
        const NAMES: [&str; 6] = ["01_shaded", "02_shaded_edges", "03_free_shaded", "04_wireframe", "05_section", "06_exploded"];
        if self.capture_pending {
            if dir.join(format!("{}.ppm", NAMES[self.capture_stage])).is_file() {
                self.capture_stage += 1;
                self.capture_pending = false;
                self.capture_wait = 0;
                if self.capture_stage == NAMES.len() {
                    std::fs::write(dir.join("complete.txt"), "6 screenshots captured").expect("write completion marker");
                    self.capture_dir = None;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    return;
                }
            }
        } else if self.pending_load.is_none() && !self.meshes.is_empty() {
            if self.capture_wait == 0 {
                self.section_box = None;
                self.explode = 0.0;
                self.display_mode = match self.capture_stage {
                    0 => DisplayMode::Shaded, 1 => DisplayMode::ShadedWithEdges,
                    2 => DisplayMode::FreeShaded, 3 => DisplayMode::Wireframe,
                    _ => DisplayMode::ShadedWithEdges,
                };
                if self.capture_stage == 4 {
                    self.section_box = self.model_bounds().map(|(a,b)| ([a.x,a.y,a.z],[(a.x+b.x)*0.5,b.y,b.z]));
                }
                if self.capture_stage == 5 { self.explode = 1.0; }
                self.mark_all_models_dirty();
                self.fit_all();
                self.capture_wait = 1;
            } else if !self.render_dirty && !self.geometry_dirty {
                self.capture_wait += 1;
                if self.capture_wait >= 4 {
                    let path = dir.join(format!("{}.ppm", NAMES[self.capture_stage]));
                    ctx.request_screenshot(move |image| {
                        use std::io::Write as _;
                        let temp = path.with_extension("tmp");
                        let mut file = std::io::BufWriter::new(std::fs::File::create(&temp).expect("create screenshot"));
                        write!(file, "P6\n{} {}\n255\n", image.resolution()[0], image.resolution()[1]).expect("write screenshot header");
                        let rgb: Vec<u8> = image.pixels().iter().flat_map(|p| [p.r(),p.g(),p.b()]).collect();
                        file.write_all(&rgb).expect("write screenshot pixels");
                        file.flush().expect("flush screenshot");
                        drop(file);
                        std::fs::rename(temp, path).expect("publish screenshot");
                    });
                    self.capture_pending = true;
                }
            }
        }
        ctx.request_repaint();
    }

    fn open_model_path(&mut self, path: PathBuf) {
        if self.pending_load.is_some() {
            let elapsed = self.loading_started.map(|t| t.elapsed().as_secs_f32()).unwrap_or(0.0);
            self.status = format!(
                "正在加载 {}（已 {:.0}s），完成后才能打开下一个模型",
                self.loading_path.as_ref().map_or("上一文件".into(), |p| p.display().to_string()),
                elapsed
            );
            self.log(self.status.clone());
            return;
        }
        self.current_file = Some(path.clone());
        self.drawing_workspace = drawing_workspace::Workspace::default();
        self.sheet_receiver=None;
        self.batch_sheet_receiver=None;
        // Release the previous document's exact B-Rep, OCCT solids and payload
        // references before the next loader thread starts. Holding two full
        // IR documents doubles peak memory and the second OCCT restore can
        // abort the process under that pressure. Viewport meshes stay for
        // display; exact geometry is rebuilt from the incoming file.
        self.ir_document = None;
        self.ir_model_refs.clear();
        self.ir_model_solids.clear();
        self.ir_solids_by_geometry.clear();
        self.ir_exact_geometries.clear();
        self.ir_exact_bundle = exact_geometry::ExactGeometryBundle::default();
        if Self::is_interchange_path(&path) {
            self.open_interchange(path);
            return;
        }

        let worker_path = path.clone();
        let (sender, receiver) = mpsc::channel();
        thread::Builder::new()
            .name("mycad-step-loader".into())
            .spawn(move || {
                const BATCH_SIZE: usize = 12;
                let started = Instant::now();
                let result = (|| -> Result<(), String> {
                    let mut file = File::open(&worker_path)
                        .map_err(|e| format!("文件打开失败：{e}"))?;
                    let phase_started = Instant::now();
                    let assembly = Solid::read_step_assembly(&mut file)
                        .map_err(|e| format!("STEP/XDE 解析失败：{e:?}"))?;
                    let step_parse = phase_started.elapsed();
                    if assembly.solids.is_empty() {
                        return Err("STEP 文件中没有可用实体".to_string());
                    }

                    // Convert XDE parent indices into stable display paths. Geometry
                    // stays per-solid, while repeated instances keep separate source nodes.
                    let document_name = worker_path.file_name()
                        .and_then(|name| name.to_str())
                        .unwrap_or("STEP 文档")
                        .to_string();
                    let mut solids = Vec::with_capacity(assembly.solids.len());
                    let mut metrics = Vec::with_capacity(assembly.solids.len());
                    for (solid_index, (node_index, solid)) in assembly.solids.into_iter().enumerate() {
                        let mut path_indices = Vec::new();
                        let mut current = Some(node_index);
                        while let Some(index) = current {
                            let node = assembly.nodes.get(index)
                                .ok_or_else(|| format!("STEP 装配树节点索引越界：{index}"))?;
                            path_indices.push(index);
                            current = node.parent;
                        }
                        path_indices.reverse();
                        let mut hierarchy = vec![document_name.clone()];
                        let mut hierarchy_keys = vec!["step-document".to_string()];
                        for index in path_indices {
                            let node = &assembly.nodes[index];
                            hierarchy.push(node.name.clone());
                            hierarchy_keys.push(format!("step-node:{index}"));
                        }
                        metrics.push(ModelMetrics {
                            hierarchy,
                            hierarchy_keys,
                            name: format!("几何 {:03}", solid_index + 1),
                            bounds: solid.bounding_box(),
                            volume: 0.0,
                            area: 0.0,
                        });
                        solids.push(solid);
                    }
                    sender.send(StepLoadMessage::Metadata {
                        metrics,
                        step_parse,
                    }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;

                    // Tessellate in small batches. The UI can render each completed
                    // batch while the worker continues processing the rest.
                    let mesh_started = Instant::now();
                    let mut batch_meshes = Vec::with_capacity(BATCH_SIZE);
                    let mut batch_vertices = Vec::with_capacity(BATCH_SIZE);
                    for (index, solid) in solids.iter().enumerate() {
                        let mesh = Solid::mesh(std::iter::once(solid), cadrum::Tessellation { deflection_linear: 0.20, deflection_angular: 0.35, relative_linear: true })
                            .map_err(|e| format!("实体 {} 网格生成失败：{e:?}", index + 1))?;
                        let vertices = Self::build_model_vertices(&mesh, index, Some(0), None, &std::collections::HashSet::new(), None, &[], None, None, false);
                        batch_meshes.push(mesh);
                        batch_vertices.push(vertices);
                        if batch_meshes.len() >= BATCH_SIZE {
                            sender.send(StepLoadMessage::MeshBatch {
                                meshes: std::mem::take(&mut batch_meshes),
                                model_vertices: std::mem::replace(
                                    &mut batch_vertices,
                                    Vec::with_capacity(BATCH_SIZE),
                                ),
                            }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;
                        }
                    }
                    if !batch_meshes.is_empty() {
                        sender.send(StepLoadMessage::MeshBatch {
                            meshes: batch_meshes,
                            model_vertices: batch_vertices,
                        }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;
                    }
                    let mesh_and_staging = mesh_started.elapsed();

                    // Face area/center queries are deferred until after the first
                    // geometry batches have been sent, so expensive topology detail
                    // extraction no longer blocks the first visible model.
                    let mut face_details_by_model = Vec::with_capacity(solids.len());
                    let mut volume_area = Vec::with_capacity(solids.len());
                    for solid in &solids {
                        face_details_by_model.push(solid.iter_face().map(|face| (face.id(), FaceInfo {
                            area: face.area(),
                            center: face.center(),
                            ambiguous: false,
                        })).collect());
                        volume_area.push((solid.volume(), solid.area()));
                    }
                    sender.send(StepLoadMessage::FaceDetails {
                        details: face_details_by_model,
                        volume_area,
                    }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;

                    // BREP serialization is intentionally after the first visible
                    // geometry batches; it no longer delays first paint.
                    let phase_started = Instant::now();
                    let mut brep = Vec::new();
                    Solid::write_brep(solids.iter(), &mut brep)
                        .map_err(|e| format!("中间 BREP 生成失败：{e:?}"))?;
                    let brep_serialize = phase_started.elapsed();
                    sender.send(StepLoadMessage::Completed {
                        solids,
                        brep,
                        brep_serialize,
                        mesh_and_staging,
                        elapsed: started.elapsed(),
                    }).map_err(|_| "模型窗口已关闭，停止加载".to_string())?;
                    Ok(())
                })();
                if let Err(error) = result {
                    let _ = sender.send(StepLoadMessage::Failed(error));
                }
            })
            .expect("failed to start STEP loading thread");

        self.pending_load = Some(receiver);
        self.loading_path = Some(path.clone());
        self.loading_started = Some(Instant::now());
        self.loading_last_activity = Some(Instant::now());
        self.loading_progress = None;
        self.status = format!("正在后台读取 STEP 并生成网格：{}", path.display());
        self.log(self.status.clone());
    }

    fn open_interchange(&mut self, path: PathBuf) {
        let worker_path = path.clone();
        let (sender, receiver) = mpsc::channel();
        thread::Builder::new()
            .name("mycad-interchange-loader".into())
            .spawn(move || {
                let started = Instant::now();
                let result = (|| -> Result<(Document, ConsumedScene), String> {
                    // STEP enters CAD-IR through XDE: local definitions and placed
                    // occurrences are converted separately. Other formats continue
                    // through the central CAD-IR format registry.
                    let is_step = worker_path.extension().and_then(|value| value.to_str())
                        .is_some_and(|value| matches!(value.to_ascii_lowercase().as_str(), "step" | "stp"));
                    let document = if is_step {
                        let progress_sender = sender.clone();
                        let progress_started = started;
                        step_ir_import::import_step_with_progress(&worker_path, move |phase, done, total| {
                            // Throttle: one progress message per few solids is enough for
                            // the status line; 1726 individual messages would just flood
                            // the UI channel.
                            if total == 0 || done == 0 || done == total || done % 8 == 0 {
                                let _ = progress_sender.send(StepLoadMessage::Progress {
                                    phase: phase.to_string(),
                                    done,
                                    total,
                                    elapsed: progress_started.elapsed(),
                                });
                            }
                        })
                    } else {
                        cad_ir::formats::import_document(&worker_path)
                            .map_err(|error| format!("导入失败：{error}"))
                    }.map_err(|error| format!("导入失败：{error}"))?;

                    let scene = consume_ir_document(&document)
                        .map_err(|errors| format!("cad-IR Document 验证失败：{errors:#?}"))?;
                    Ok((document, scene))
                })();

                match result {
                    Ok((document, scene)) => {
                        let _ = sender.send(StepLoadMessage::Imported {
                            document,
                            scene,
                            elapsed: started.elapsed(),
                        });
                    }
                    Err(error) => {
                        let _ = sender.send(StepLoadMessage::Failed(error));
                    }
                }
            })
            .expect("failed to start interchange loading thread");

        self.pending_load = Some(receiver);
        self.loading_path = Some(path.clone());
        self.loading_started = Some(Instant::now());
        self.loading_last_activity = Some(Instant::now());
        self.loading_progress = None;
        self.status = format!("正在后台解析并统一为 cad-IR Document：{}", path.display());
        self.log(self.status.clone());
    }

    /// Applies one consumed IR scene to the app state (models, meshes, GPU staging).
    /// Split out of the message pump so it can run under catch_unwind.
    fn apply_interchange_import(
        &mut self,
        document: Document,
        scene: cad_ir_consumer::ConsumedScene,
        elapsed: Duration,
        ctx: &egui::Context,
    ) {
        self.reset_feature_recognition();
        let ConsumedScene {
            models: consumed_models,
            exact_geometries,
            diagnostics,
            source_format,
            units,
            viewport_units,
        } = scene;
        let mut imported_models = Vec::with_capacity(consumed_models.len());
        let mut meshes = Vec::with_capacity(consumed_models.len());
        let mut ir_model_refs = Vec::with_capacity(consumed_models.len());
        let mut vertex_cache = Vec::with_capacity(consumed_models.len());
        let mut total_triangles = 0usize;

        for imported in consumed_models.into_iter() {
            total_triangles += imported.mesh.indices.len() / 3;
            ir_model_refs.push(imported.identity);
            // Vertex caches are NOT built here: eagerly converting thousands of
            // meshes in one frame freezes the UI for seconds at import-complete.
            // Placeholder entries plus dirty flags let rebuild_gpu_scene build
            // them across frames under its per-frame budget.
            vertex_cache.push((Vec::new(), Vec::new()));
            imported_models.push(ModelItem {
                hierarchy: imported.hierarchy,
                hierarchy_keys: imported.hierarchy_keys,
                name: imported.name,
                solid: None,
                visible: imported.visible,
                suppressed: imported.suppressed,
                bounds: imported.bounds,
                volume: 0.0,
                area: 0.0,
            });
            meshes.push(imported.mesh);
        }

        self.section_box = None;
        self.explode = 0.0;
        self.models = imported_models;
        self.model_tree_cache = None;
        self.meshes = meshes;
        self.model_vertex_cache = vertex_cache;
        self.face_details_by_model.clear();
        self.source_brep = None;
        // One canonical exact-geometry service for AI, DFM and AAG: identity
        // verification, capability assessment and XDE fallback happen once.
        let exact_bundle = exact_geometry::ExactGeometryBundle::build(&document, &exact_geometries);
        self.ir_document = Some(Arc::new(document));
        self.ir_model_refs = ir_model_refs;
        let exact_brep_count = exact_geometries.iter()
            .filter(|item| item.kind == cad_ir_consumer::ExactGeometryKind::BRep)
            .count();
        let exact_hybrid_count = exact_geometries.iter()
            .filter(|item| item.kind == cad_ir_consumer::ExactGeometryKind::Hybrid)
            .count();
        let exact_parametric_count = exact_geometries.iter()
            .filter(|item| item.kind == cad_ir_consumer::ExactGeometryKind::Parametric)
            .count();
        let exact_occt_payload_count = exact_geometries.iter()
            .filter(|item| item.kind == cad_ir_consumer::ExactGeometryKind::OcctPayload)
            .count();
        let restored_occt_solids = exact_geometries.iter()
            .map(|item| item.occt_solids.len())
            .sum::<usize>();
        for note in &exact_bundle.notes {
            self.log(format!("精确几何服务：{note}"));
        }
        self.ir_exact_geometries = exact_geometries;
        self.ir_exact_bundle = exact_bundle;

        // Bind restored OCCT solids to their placed viewport models.
        // A shared GeometryId stores its local-space solids only once
        // in the consumer output; resolve that canonical set for every
        // placed occurrence without duplicating ownership in the IR.
        let solids_by_geometry = self.ir_exact_bundle.solids_by_geometry.clone();
        self.face_details_by_model = vec![std::collections::HashMap::new(); self.models.len()];
        self.ir_model_solids = vec![Vec::new(); self.models.len()];
        self.ir_solids_by_geometry = solids_by_geometry.iter()
            .map(|(id,solids)| (*id,solids.iter().map(Solid::shallow).collect()))
            .collect();
        let mut bound_geometry_ids = std::collections::HashMap::<usize, std::collections::HashSet<_>>::new();
        for exact in &self.ir_exact_geometries {
            let Some(model_index) = exact.viewport_model_index else { continue };
            let Some(solids) = solids_by_geometry.get(&exact.geometry_id) else { continue };
            if solids.is_empty() || self.models.get(model_index).is_none() {
                continue;
            }
            // A viewport model can reference more than one exact GeometryId.
            // Bind every distinct geometry's solids instead of replacing the
            // collection on each iteration; repeated references to the same
            // GeometryId do not duplicate its definition solids.
            let seen = bound_geometry_ids.entry(model_index).or_default();
            if !seen.insert(exact.geometry_id) {
                continue;
            }
            self.ir_model_solids[model_index].extend(solids.iter().map(Solid::shallow));
        }
        for model_index in 0..self.models.len() {
            let Some(primary_solid) = self.ir_model_solids[model_index].first().map(Solid::shallow) else {
                continue;
            };
            // Keep the legacy single-solid handle for existing tools while
            // making the complete, de-duplicated set authoritative.
            self.models[model_index].solid = Some(primary_solid);
            let mut face_details = std::collections::HashMap::new();
            for solid in &self.ir_model_solids[model_index] {
                for face in solid.iter_face() {
                    let info = FaceInfo {
                        area: face.area(),
                        center: face.center(),
                        ambiguous: false,
                    };
                    face_details.entry(face.id()).and_modify(|existing: &mut FaceInfo| {
                        existing.ambiguous = true;
                    }).or_insert(info);
                }
            }
            self.face_details_by_model[model_index] = face_details;
        }
        let exact_topology_faces = self.ir_exact_geometries.iter()
            .map(|item| item.topology.faces).sum::<usize>();
        let hybrid_mapped_triangles = self.ir_exact_geometries.iter()
            .filter_map(|item| item.hybrid_mapping)
            .map(|mapping| mapping.mapped_triangles).sum::<usize>();
        // Vertex caches arrive empty (see loop above); mark every model CPU-dirty
        // so rebuild_gpu_scene converts them to GPU vertices across frames.
        // GPU dirty flags are intentionally NOT set here: rebuild_gpu_scene sets
        // them per model only after its CPU vertices exist. Otherwise the GPU
        // uploader consumes the whole model list on the first frame, uploads the
        // still-empty batches, clears their dirty flags, and those models never
        // reach the viewport even after their vertices are built later.
        self.dirty_models = vec![true; self.meshes.len()];
        self.gpu_dirty_models = vec![false; self.meshes.len()];
        self.total_triangles = total_triangles;
        self.visible_triangles = self.models.iter().zip(self.meshes.iter())
            .filter(|(model, _)| model.visible)
            .map(|(_, mesh)| mesh.indices.len() / 3)
            .sum();
        self.visible_model_count = self.models.iter().filter(|model| model.visible).count();
        self.selected_model = (!self.models.is_empty()).then_some(0);
        self.selected_face = None;
        self.selected_edge = None;
        self.current_file = self.loading_path.clone();
        self.fit_all();
        let path = self.loading_path.take();
        self.loading_started = None;
        self.pending_load = None;
        self.status = if self.models.is_empty() {
            "文件已解析，但没有生成可显示网格；请查看运行日志中的 Parser / IR Consumer 诊断".into()
        } else {
            format!(
                "cad-IR 消费完成：{} 个网格 / {} 个三角形",
                self.models.len(), self.total_triangles
            )
        };
        self.log(format!(
            "统一 IR 导入完成：格式 {:?}，源单位 {:?} → 场景单位 {:?}，{} 个网格、{} 个三角形、{} 个 B-Rep、{} 个 Hybrid 引用、{} 个 Parametric 定义、{} 个网格+OCCT 载荷引用、{} 个精确面、{} 个 Hybrid 已映射三角形、{} 个 OCCT B-Rep 实体已恢复，用时 {:.2}s | {}",
            source_format,
            units,
            viewport_units,
            self.models.len(),
            self.total_triangles,
            exact_brep_count,
            exact_hybrid_count,
            exact_parametric_count,
            exact_occt_payload_count,
            exact_topology_faces,
            hybrid_mapped_triangles,
            restored_occt_solids,
            elapsed.as_secs_f32(),
            path.as_ref().map_or_else(|| "未知文件".into(), |value| value.display().to_string())
        ));
        if !diagnostics.is_empty() {
            self.log(format!("IR Consumer / Parser 诊断：{} 条（未静默丢弃）", diagnostics.len()));
            for diagnostic in diagnostics.iter().take(24) {
                self.log(format!("  {diagnostic}"));
            }
            if diagnostics.len() > 24 {
                self.log(format!("  另有 {} 条诊断未展开", diagnostics.len() - 24));
            }
        }
        ctx.request_repaint();
    }


    fn reset_feature_recognition(&mut self) {
        self.aag_document=None;
        self.feature_receiver = None;
        self.feature_running = false;
        self.feature_results.clear();
        self.geometry_topology_results.clear();
        self.feature_diagnostics.clear();
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.feature_status = "尚未执行 B-Rep 特征识别".into();
        self.aag_ai_document = None;
        self.aag_receiver = None;
        self.aag_running = false;
        self.aag_features.clear();
        self.aag_geometry_results.clear();
        self.aag_diagnostics.clear();
        self.aag_status = "尚未执行 AAG-rs AI 识别".into();
        self.selected_aag_feature = None;
        self.show_aag_window = false;
        self.dfm_reset_document_state();
        self.ai_reset_document_state();
    }

    fn start_feature_recognition(&mut self) {
        if self.feature_running || self.aag_running {
            return;
        }
        let Some(document) = self.ir_document.clone() else {
            self.start_step_feature_recognition();
            return;
        };

        let mut models_by_geometry = std::collections::HashMap::<cad_ir::GeometryId, Vec<usize>>::new();
        for (model_index, identity) in self.ir_model_refs.iter().enumerate() {
            let geometry_id = match identity {
                ConsumedModelRef::Node { geometry_id, .. }
                | ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
            };
            models_by_geometry.entry(geometry_id).or_default().push(model_index);
        }
        if models_by_geometry.is_empty() {
            self.feature_status = "当前文档没有可映射的 CAD-IR 构件实例。".into();
            self.status = self.feature_status.clone();
            return;
        }

        // Recognition is deterministic for an unchanged document. When every
        // geometry already has a complete result, reuse it instead of paying
        // for the STEP re-read / HLR / recogniser pipeline a second time.
        if self.aag_ai_document.as_ref().is_some_and(|old| Arc::ptr_eq(old, &document)) {
            let complete = models_by_geometry.keys().all(|geometry_id| {
                self.geometry_topology_results.iter().any(|item| {
                    item.geometry_id == Some(*geometry_id)
                        && item.recognizer_failure_count == 0
                        && !item.projection_views.is_empty()
                })
            });
            if complete && !self.geometry_topology_results.is_empty() {
                self.feature_status = format!(
                    "识别结果已是最新：{} 个构件、拓扑几何 {} 项、加工特征 {} 项（未重复识别；打开新模型后自动重新识别）。",
                    self.geometry_topology_results.len(),
                    self.geometry_topology_results.iter().map(|item| item.topo_features.len()).sum::<usize>(),
                    self.feature_results.len(),
                );
                self.status = self.feature_status.clone();
                return;
            }
        }

        let unit_scales: std::collections::HashMap<_, _> = self.ir_exact_geometries.iter()
            .map(|exact| (exact.geometry_id, exact.unit_scale_to_mm))
            .collect();
        let mut native_hlr_inputs = std::collections::HashMap::<cad_ir::GeometryId, NativeHlrInput>::new();
        for exact in &self.ir_exact_geometries {
            if (exact.occt_solids.is_empty() && exact.occt_shells.is_empty()) || exact.occt_face_ids.is_empty() {
                continue;
            }
            native_hlr_inputs.entry(exact.geometry_id).or_insert_with(|| NativeHlrInput {
                solids: exact.occt_solids.iter().map(Solid::shallow).collect(),
                shells: exact.occt_shells.clone(),
                occt_edge_ids: exact.occt_edge_ids.clone(),
                occt_face_ids: exact.occt_face_ids.clone(),
            });
        }
        let document_scale = document.units.convert_length(1.0, UnitSystem::Millimeter);
        let mut jobs: Vec<_> = models_by_geometry.into_iter().map(|(geometry_id, models)| {
            let scale = unit_scales.get(&geometry_id).copied().flatten().or(document_scale);
            (geometry_id, models, scale)
        }).collect();
        jobs.sort_by_key(|(geometry_id, _, _)| geometry_id.0);
        let cached_aags: std::collections::HashMap<_, _> = if self.aag_document.as_ref().is_some_and(|old| Arc::ptr_eq(old, &document)) {
            self.geometry_topology_results.iter().filter_map(|r| Some((r.geometry_id?, r.aag.clone()?))).collect()
        } else { std::collections::HashMap::new() };
        self.aag_document = Some(document.clone());

        self.feature_results.clear();
        self.geometry_topology_results.clear();
        self.feature_diagnostics.clear();
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.feature_running = true;
        self.feature_status = format!("正在准备 {} 个唯一几何定义（仅对 B-Rep 执行识别）…", jobs.len());
        self.status = self.feature_status.clone();
        self.log(self.feature_status.clone());

        let (sender, receiver) = mpsc::channel();
        self.feature_receiver = Some(receiver);
        let worker = thread::Builder::new()
            .name("drafton-brep-feature-recognition".into())
            .spawn(move || {
                let started = Instant::now();
                let mut diagnostics: Vec<String> = document.diagnostics.iter()
                    .filter(|diagnostic| diagnostic.code == "step.definition_brep_unavailable"
                        || diagnostic.code == "step.definition_geometry_unavailable")
                    .map(|diagnostic| format!("CAD-IR STEP 导入：{}", diagnostic.message))
                    .collect();
                // Phase 1 (sequential): AAG build/reuse, parameter frames and
                // STEP identity mapping. StepEngine is stateful, so mapping
                // stays on this thread; the heavy HLR + recognition work is
                // moved to the parallel phase below.
                let is_step = document.source.source_version.as_deref() == Some("STEP/XDE");
                let engine_started = Instant::now();
                let mut step_engine = if is_step {
                    Some(document.source.source_path.as_deref().ok_or("STEP source path missing".to_string())
                        .and_then(|p| step_upstream::StepEngine::open(std::path::Path::new(p), true)))
                } else { None };
                let engine_elapsed = engine_started.elapsed();
                let prepare_started = Instant::now();
                let mut topology_results: Vec<ModelGeometryTopology> = Vec::new();
                struct PreparedJob<'a> {
                    index: usize,
                    geometry_id: cad_ir::GeometryId,
                    model_indices: Vec<usize>,
                    unit_scale: f64,
                    brep: &'a cad_ir::topology::BRepTopology,
                    graph: Arc<brep_aag::BrepAag>,
                    frames: cad_ir::topology::BRepParameterFrames,
                    mapped: Option<step_upstream::MappedStep>,
                    native_hlr: Option<NativeHlrInput>,
                }
                let mut prepared: Vec<PreparedJob> = Vec::new();
                for (geometry_id, model_indices, unit_scale) in jobs {
                    let Some(geometry) = document.geometries.get(&geometry_id) else {
                        diagnostics.push(format!("Geometry {}：CAD-IR 文档中不存在该几何定义。", geometry_id.0));
                        continue;
                    };
                    let brep = match &geometry.data {
                        cad_ir::GeometryData::BRep(brep)
                        | cad_ir::GeometryData::Hybrid { brep, .. } => brep,
                        _ => {
                            diagnostics.push(format!(
                                "Geometry {}：不是解析 B-Rep（Mesh/Faceted/Parametric），按要求跳过。",
                                geometry_id.0
                            ));
                            continue;
                        }
                    };
                    let (mut graph, isolation_diagnostics, topology_incomplete) = if let Some(cached) = cached_aags.get(&geometry_id).filter(|cached|
                        brep.validate_incidence().is_ok() && cached.nodes().len() == brep.faces.len()
                        && brep.faces.iter().all(|face| cached.nodes().contains_key(&face.id))
                        && cached.edges().len() == brep.edges.len()
                        && brep.edges.iter().all(|edge| cached.edges().contains_key(&edge.id))) {
                        (cached.clone(), Vec::new(), false)
                    } else {
                        match brep_aag::BrepAag::build_isolated_components(brep) {
                            Ok((graph, report)) => {
                                let incomplete = !report.is_empty();
                                (Arc::new(graph), report, incomplete)
                            }
                            Err(error) => {
                                diagnostics.push(format!("Geometry {}：AAG 无法安全隔离拓扑错误：{error}", geometry_id.0));
                                continue;
                            }
                        }
                    };
                    for detail in isolation_diagnostics {
                        diagnostics.push(format!("Geometry {}：{}", geometry_id.0, detail));
                    }
                    if topology_incomplete {
                        let topo_features = Vec::new();
                        let summary = legacy_quiddity::summarize_aag_topology(brep, &graph);
                        diagnostics.push(format!(
                            "Geometry {}：部分 B-Rep 拓扑分析完成；有效 Face={}，有效 Edge={}，几何拓扑特征={}；加工特征识别=跳过（源拓扑不完整，禁止不完整输入进入加工识别）。",
                            geometry_id.0, graph.nodes().len(), graph.edges().values().filter(|edge| !edge.faces.is_empty()).count(), topo_features.len()
                        ));
                        for model_index in model_indices {
                            topology_results.push(ModelGeometryTopology {
                                model_index, geometry_id: Some(geometry_id), aag: Some(graph.clone()),
                                summary: summary.clone(), topo_features: topo_features.clone(),
                                supporting_evidence: Arc::new(Vec::new()), step_feature_inventory: None, candidate_count: 0,
                                rejected_candidate_count: 0, projection_views: Arc::new(Vec::new()),
                                recognizer_failure_count: 1,
                                native_face_ids: Default::default(), native_edge_ids: Default::default(),
                            });
                        }
                        continue;
                    }
                    let uv = brep.parametric_trim_report();
                    let components = graph.components().values().copied()
                        .collect::<std::collections::BTreeSet<_>>().len();
                    let manifold = graph.edges().values().filter(|edge|
                        edge.topology == brep_aag::EdgeTopology::Manifold).count();
                    let questionable = graph.edges().values().filter(|edge| matches!(edge.topology,
                        brep_aag::EdgeTopology::NonManifold | brep_aag::EdgeTopology::Ambiguous)).count();
                    diagnostics.push(format!(
                        "Geometry {}：AAG 结构通过；Face={} Edge={} 流形共享边={} 歧义/非流形边={} 连通分量={}；UV 显式 CoEdge={} 缺失={} 不可求值={} 仅 Wire 的 Face={}（UV 覆盖不代表精确重建通过）",
                        geometry_id.0, graph.nodes().len(), graph.edges().len(), manifold, questionable, components,
                        uv.coedge_uses, uv.missing, uv.unavailable, uv.faces_without_explicit_loops));
                    let Some(unit_scale) = unit_scale else {
                        if graph.source() != brep_aag::DihedralSource::Unclassified {
                            Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(), brep_aag::DihedralSource::Unclassified);
                        }
                        let summary = legacy_quiddity::summarize_aag_topology(brep, &graph);
                        let topo_features = Vec::new();
                        for model_index in model_indices {
                            topology_results.push(ModelGeometryTopology {
                                model_index,
                                geometry_id: Some(geometry_id),
                                aag: Some(graph.clone()),
                                summary: summary.clone(),
                                topo_features: topo_features.clone(),
                                supporting_evidence: Arc::new(Vec::new()),
                                step_feature_inventory: None,
                                candidate_count: 0,
                                rejected_candidate_count: 0,
                                projection_views: Arc::new(Vec::new()),
                                recognizer_failure_count: 1,
                                native_face_ids: Default::default(),
                                native_edge_ids: Default::default(),
                            });
                        }
                        diagnostics.push(format!(
                            "Geometry {}：长度单位未知；仅保留拓扑结构统计；凸/凹/相切及加工尺寸判定需要可信单位与公差，已保留为未定。",
                            geometry_id.0
                        ));
                        continue;
                    };
                    let native_hlr = native_hlr_inputs.get(&geometry_id).and_then(|native| {
                        match verify_recovered_native_identity(brep, native) {
                            Ok(()) => Some(NativeHlrInput {
                                solids: native.solids.iter().map(Solid::shallow).collect(),
                                shells: native.shells.clone(),
                                occt_edge_ids: native.occt_edge_ids.clone(),
                                occt_face_ids: native.occt_face_ids.clone(),
                            }),
                            Err(error) => {
                                diagnostics.push(format!("Geometry {}：OCCT 原始 Face/Edge 身份核验失败：{error}；停用 OCCT 备用投影，继续 Haecceity 投影及识别", geometry_id.0));
                                None
                            }
                        }
                    });
                    if native_hlr.is_none() {
                        if graph.source() == brep_aag::DihedralSource::Occt {
                            Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(), brep_aag::DihedralSource::Unclassified);
                        }
                        diagnostics.push(format!("Geometry {}：无完整核验的 OCCT Face/Edge 映射；OCCT 备用投影与原生 ID 高亮不可用；继续尝试 Haecceity 投影及识别", geometry_id.0));
                    }
                    let frames = match cad_ir::topology::BRepParameterFrames::from_document(&document, geometry_id) {
                        Ok(frames) => frames,
                        Err(error) if is_step => {
                            diagnostics.push(format!("Geometry {}: neutral parameter metadata unavailable ({error}); original STEP Part owns its parameters", geometry_id.0));
                            cad_ir::topology::BRepParameterFrames::default()
                        }
                        Err(error) => { diagnostics.push(format!("Geometry {}: invalid source parameter metadata: {error}", geometry_id.0)); continue; }
                    };
                    let mapped = if let Some(engine) = &mut step_engine {
                        let result = match engine {
                            Ok(engine) => step_upstream::document_reference(&document, geometry_id)
                                .and_then(|reference| engine.map(brep, &reference)),
                            Err(error) => Err(error.clone()),
                        };
                        match result {
                            Ok(mapped) => Some(mapped),
                            Err(error) => {
                                diagnostics.push(format!("Geometry {}：原版 STEP 身份核验失败：{error}", geometry_id.0));
                                // A refused mapping is a failed recognition job, not
                                // a zero-feature success or an omitted occurrence.
                                if graph.source() != brep_aag::DihedralSource::Unclassified {
                                    Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(), brep_aag::DihedralSource::Unclassified);
                                }
                                let summary = legacy_quiddity::summarize_aag_topology(brep, &graph);
                                for model_index in model_indices {
                                    topology_results.push(ModelGeometryTopology {
                                        model_index, geometry_id: Some(geometry_id), aag: Some(graph.clone()),
                                        summary: summary.clone(), topo_features: Vec::new(),
                                        supporting_evidence: Arc::new(Vec::new()), step_feature_inventory: None, candidate_count: 0,
                                        rejected_candidate_count: 0, projection_views: Arc::new(Vec::new()),
                                        recognizer_failure_count: 1,
                                        native_face_ids: Default::default(), native_edge_ids: Default::default(),
                                    });
                                }
                                continue;
                            }
                        }
                    } else { None };
                    let index = prepared.len();
                    prepared.push(PreparedJob {
                        index, geometry_id, model_indices, unit_scale, brep, graph, frames, mapped, native_hlr,
                    });
                }
                let prepare_elapsed = prepare_started.elapsed();
                let total = prepared.len();
                let worker_count = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4)
                    .clamp(1, 8).min(total.max(1));
                // Phase 2 (parallel): HLR projection + feature recognition per
                // geometry, bounded by the machine's CPU count.
                let queue = Mutex::new(prepared.into_iter().collect::<std::collections::VecDeque<_>>());
                let outcomes: Mutex<Vec<Option<(Vec<ModelRecognizedFeature>, Vec<ModelGeometryTopology>, Vec<String>)>>> =
                    Mutex::new((0..total).map(|_| None).collect());
                let completed = std::sync::atomic::AtomicUsize::new(0);
                let parallel_started = Instant::now();
                thread::scope(|scope| {
                    for _ in 0..worker_count {
                        scope.spawn(|| {
                            loop {
                                let Some(job) = queue.lock().expect("recognition queue poisoned").pop_front() else { break; };
                                let mut local_diagnostics: Vec<String> = Vec::new();
                                let projection_views = Arc::new(project_geometry_views(
                                    job.brep, job.unit_scale, job.geometry_id, job.native_hlr.as_ref(),
                                    &mut local_diagnostics, &job.frames, job.mapped.as_ref(),
                                ));
                                let mut graph = job.graph;
                                let mut local_results: Vec<ModelRecognizedFeature> = Vec::new();
                                let recognition = match &job.mapped {
                                    Some(mapped) => legacy_quiddity::recognize_mapped_part(&mapped.brep, &mapped.graph, &mapped.part, 1.0,
                                        vec!["Original Haecceity STEP reader; independently verified source IDs".into()]),
                                    None => legacy_quiddity::recognize_brep_with_frames(job.brep, &graph, job.unit_scale, None, &job.frames),
                                };
                                let mut job_topologies: Vec<ModelGeometryTopology> = Vec::new();
                                match recognition {
                                    Ok(recognition) => {
                                        let step_feature_inventory = job.mapped.as_ref().and_then(|step| {
                                            match legacy_quiddity::step_feature_inventory(step, job.geometry_id, &recognition) {
                                                Ok(inventory) => Some(Arc::new(inventory)),
                                                Err(reason) => {
                                                    local_diagnostics.push(format!("Geometry {} STEP 原版特征清单：{reason}", job.geometry_id.0));
                                                    None
                                                }
                                            }
                                        });
                                        Arc::make_mut(&mut graph).set_dihedrals(&recognition.edge_adjacencies, brep_aag::DihedralSource::Legacy);
                                        let topo_features = recognition.topo_features;
                                        let geometry_topology_feature_count = topo_features.len();
                                        local_diagnostics.extend(recognition.diagnostics.iter().cloned().map(|message| {
                                            format!("Geometry {}：{message}", job.geometry_id.0)
                                        }));
                                        local_diagnostics.push(format!(
                                            "Geometry {}：识别统计分流——几何拓扑特征={} 项；加工特征={} 项；候选={}，拒绝={}，识别器失败={}。两类结果独立计数，不合并计算准确率。",
                                            job.geometry_id.0, geometry_topology_feature_count, recognition.features.len(),
                                            recognition.candidate_count, recognition.rejected_candidate_count, recognition.recognizer_failure_count
                                        ));
                                        let summary = recognition.topology;
                                        let supporting_evidence = Arc::new(recognition.supporting_evidence.clone());
                                        let feature_count = recognition.features.len();
                                        for &model_index in &job.model_indices {
                                            job_topologies.push(ModelGeometryTopology {
                                                model_index,
                                                geometry_id: Some(job.geometry_id),
                                                aag: Some(graph.clone()),
                                                summary: summary.clone(),
                                                topo_features: topo_features.clone(),
                                                supporting_evidence: supporting_evidence.clone(),
                                                step_feature_inventory: step_feature_inventory.clone(),
                                                projection_views: projection_views.clone(),
                                                candidate_count: recognition.candidate_count,
                                                rejected_candidate_count: recognition.rejected_candidate_count,
                                                recognizer_failure_count: recognition.recognizer_failure_count,
                                                native_face_ids: Default::default(),
                                                native_edge_ids: Default::default(),
                                            });
                                            let feature_base = local_results.len();
                                            for feature in &recognition.features {
                                                let mut feature = feature.clone();
                                                rebase_feature_relations(&mut feature, feature_base, feature_count);
                                                local_results.push(ModelRecognizedFeature {
                                                    model_index,
                                                    geometry_id: Some(job.geometry_id),
                                                    feature,
                                                });
                                            }
                                        }
                                    }
                                    Err(error) => {
                                        local_diagnostics.push(format!("Geometry {}：{error}", job.geometry_id.0));
                                        let summary = legacy_quiddity::summarize_aag_topology(job.brep, &graph);
                                        for &model_index in &job.model_indices {
                                            job_topologies.push(ModelGeometryTopology {
                                                model_index,
                                                geometry_id: Some(job.geometry_id),
                                                aag: Some(graph.clone()),
                                                summary: summary.clone(),
                                                topo_features: Vec::new(),
                                                supporting_evidence: Arc::new(Vec::new()),
                                                step_feature_inventory: None,
                                                projection_views: projection_views.clone(),
                                                candidate_count: 0,
                                                rejected_candidate_count: 0,
                                                recognizer_failure_count: 1,
                                                native_face_ids: Default::default(),
                                                native_edge_ids: Default::default(),
                                            });
                                        }
                                    }
                                }
                                outcomes.lock().expect("recognition outcomes poisoned")[job.index] =
                                    Some((local_results, job_topologies, local_diagnostics));
                                let done = completed.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                                let _ = sender.send(FeatureRecognitionMessage::Progress {
                                    done, total, label: format!("Geometry {}", job.geometry_id.0), elapsed: started.elapsed(),
                                });
                            }
                        });
                    }
                });
                let parallel_elapsed = parallel_started.elapsed();
                let mut results: Vec<ModelRecognizedFeature> = Vec::new();
                for slot in outcomes.into_inner().expect("recognition outcomes poisoned") {
                    if let Some((mut job_results, job_topologies, job_diagnostics)) = slot {
                        results.append(&mut job_results);
                        topology_results.extend(job_topologies);
                        diagnostics.extend(job_diagnostics);
                    }
                }
                let elapsed = started.elapsed();
                diagnostics.push(format!(
                    "识别耗时：STEP/Haecceity 重读 {:.2}s；准备（AAG/参数/映射）{:.2}s；并行识别与投影 {:.2}s（{} 线程，{} 个几何）；合计 {:.2}s。",
                    engine_elapsed.as_secs_f64(), prepare_elapsed.as_secs_f64(), parallel_elapsed.as_secs_f64(),
                    worker_count, total, elapsed.as_secs_f64()
                ));
                let _ = sender.send(FeatureRecognitionMessage::Completed {
                    results,
                    topology_results,
                    diagnostics,
                    elapsed,
                });
            });

        if let Err(error) = worker {
            self.feature_receiver = None;
            self.feature_running = false;
            self.feature_status = format!("无法启动特征识别线程：{error}");
            self.status = self.feature_status.clone();
            self.log(self.feature_status.clone());
        }
    }

    fn start_step_feature_recognition(&mut self) {
        if self.pending_load.is_some() {
            self.feature_status = "模型仍在加载，请等待加载完成后再执行特征识别。".into();
            self.status = self.feature_status.clone();
            return;
        }
        if self.models.is_empty() {
            self.feature_status = "当前没有已加载的模型。".into();
            self.status = self.feature_status.clone();
            return;
        }
        let Some(path) = self.current_file.clone() else {
            self.feature_status = "请先打开一个 STEP B-Rep 文件，或通过“导入”载入 CAD-IR B-Rep。".into();
            self.status = self.feature_status.clone();
            return;
        };
        let lower = path.to_string_lossy().to_ascii_lowercase();
        let is_step = lower.ends_with(".step") || lower.ends_with(".stp")
            || lower.ends_with(".step.gz") || lower.ends_with(".stp.gz");
        if !is_step {
            self.feature_status = "当前模型没有 CAD-IR B-Rep；原生直接打开模式仅支持 STEP。其他格式请使用“导入”保留 CAD-IR B-Rep。".into();
            self.status = self.feature_status.clone();
            return;
        }
        self.feature_results.clear();
        self.geometry_topology_results.clear();
        self.feature_diagnostics.clear();
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.feature_running = true;
        self.feature_status = "正在提取 STEP 原生 B-Rep，构建 AAG 并执行拓扑几何分析…".into();
        self.status = self.feature_status.clone();

        let solids: Vec<_> = self.models.iter().map(|model| model.solid.clone()).collect();
        let (sender, receiver) = mpsc::channel();
        self.feature_receiver = Some(receiver);
        let worker = thread::Builder::new()
            .name("drafton-step-native-brep-analysis".into())
            .spawn(move || {
                let started = Instant::now();
                let mut results = Vec::new();
                let mut topology_results = Vec::new();
                let mut diagnostics = Vec::new();

                let analysis = (|| -> Result<(), String> {
                    if !solids.iter().any(Option::is_some) {
                        return Err("STEP 中没有可用的原生 B-Rep Solid".into());
                    }
                    let mut engine=step_upstream::StepEngine::open(&path,false)?;
                    for (solid_index, solid) in solids.into_iter().enumerate() {
                        let Some(solid) = solid else { continue };
                        let solid_result = (|| -> Result<(), String> {
                    let snapshot = step_snapshot::extract(&solid)
                        .map_err(|error| format!("原生拓扑快照提取失败：{error}"))?;
                    let geometry_id = cad_ir::GeometryId(solid_index as u64 + 1);
                    let brep = &snapshot.brep;
                    let mut graph = brep_aag::BrepAag::build(brep)
                        .map_err(|error| format!("B-Rep AAG 构建失败：{error}"))?;
                    verify_native_identity(
                        graph.nodes().keys().copied(),
                        &snapshot.faces,
                        solid.iter_face().map(|face| face.id()),
                    ).map_err(|error| format!("Face 原生身份核验失败：{error}"))?;
                    verify_native_identity(
                        graph.edges().keys().copied(),
                        &snapshot.edges,
                        solid.iter_edge().map(|edge| edge.id()),
                    ).map_err(|error| format!("Edge 原生身份核验失败：{error}"))?;

                    let mapped=engine.map(brep,&step_upstream::reference(&snapshot))?;
                    let native = NativeHlrInput {
                        solids: vec![solid],
                        shells: Vec::new(),
                        occt_face_ids: snapshot.faces,
                        occt_edge_ids: snapshot.edges,
                    };
                    let mut topo_features = Vec::new();
                    let mut summary = legacy_quiddity::summarize_aag_topology(brep, &graph);
                    let projection_views = project_geometry_views(
                        brep, 1.0, geometry_id, Some(&native), &mut diagnostics,&snapshot.frames,Some(&mapped),
                    );
                    let recognition = legacy_quiddity::recognize_mapped_part(
                        &mapped.brep,&mapped.graph,&mapped.part,1.0,
                        vec!["Original Haecceity STEP reader; independently verified source IDs".into()],
                    );
                    let projection_views = Arc::new(projection_views);
                    let mut step_feature_inventory = None;
                    let (supporting_evidence, candidate_count, rejected_count, failure_count) =
                        match recognition {
                            Ok(mut recognition) => {
                                match legacy_quiddity::step_feature_inventory(&mapped, geometry_id, &recognition) {
                                    Ok(inventory) => step_feature_inventory = Some(Arc::new(inventory)),
                                    Err(reason) => diagnostics.push(format!("STEP 原版特征清单：{reason}")),
                                }
                                topo_features = recognition.topo_features;
                                summary = recognition.topology;
                                graph.set_dihedrals(&recognition.edge_adjacencies, brep_aag::DihedralSource::Legacy);
                                let feature_count = recognition.features.len();
                                for feature in &mut recognition.features {
                                    rebase_feature_relations(feature, results.len(), feature_count);
                                }
                                diagnostics.extend(recognition.diagnostics.iter().cloned());
                                for feature in recognition.features {
                                    results.push(ModelRecognizedFeature {
                                        model_index: solid_index,
                                        geometry_id: Some(geometry_id),
                                        feature,
                                    });
                                }
                                (
                                    Arc::new(recognition.supporting_evidence),
                                    recognition.candidate_count,
                                    recognition.rejected_candidate_count,
                                    recognition.recognizer_failure_count,
                                )
                            }
                            Err(error) => {
                                diagnostics.push(format!("加工特征识别未完成（不影响已完成的原生拓扑分析）：{error}"));
                                (Arc::new(Vec::new()), 0, 0, 1)
                            }
                        };

                    topology_results.push(ModelGeometryTopology {
                        model_index: solid_index,
                        geometry_id: Some(geometry_id),
                        aag: Some(Arc::new(graph)),
                        summary,
                        topo_features,
                        supporting_evidence,
                        step_feature_inventory,
                        projection_views,
                        candidate_count,
                        rejected_candidate_count: rejected_count,
                        recognizer_failure_count: failure_count,
                        native_face_ids: native.occt_face_ids,
                        native_edge_ids: native.occt_edge_ids,
                    });
                            Ok(())
                        })();
                        if let Err(error) = solid_result {
                            diagnostics.push(format!("STEP 第 {} 个 Solid 原生 B-Rep 分析失败：{error}", solid_index + 1));
                        }
                    }
                    Ok(())
                })();

                if let Err(error) = analysis {
                    diagnostics.push(format!("STEP 原生 B-Rep 分析失败：{error}"));
                }
                let _ = sender.send(FeatureRecognitionMessage::Completed {
                    results,
                    topology_results,
                    diagnostics,
                    elapsed: started.elapsed(),
                });
            });
        if let Err(error) = worker {
            self.feature_receiver = None;
            self.feature_running = false;
            self.feature_status = format!("无法启动 STEP 原生 B-Rep 分析线程：{error}");
            self.status = self.feature_status.clone();
            self.log(self.feature_status.clone());
        }
    }

    fn poll_feature_recognition(&mut self, ctx: &egui::Context) {
        let received = match self.feature_receiver.as_ref() {
            Some(receiver) => receiver.try_recv(),
            None => return,
        };
        match received {
            Ok(FeatureRecognitionMessage::Progress { done, total, label, elapsed }) => {
                self.feature_status = format!(
                    "正在并行识别 {done}/{total}（{label}，已用 {:.1}s）…",
                    elapsed.as_secs_f32()
                );
                self.status = self.feature_status.clone();
                ctx.request_repaint_after(Duration::from_millis(40));
            }
            Ok(FeatureRecognitionMessage::Completed { results, topology_results, diagnostics, elapsed }) => {
                self.feature_receiver = None;
                self.feature_running = false;
                self.feature_results = results;
                self.geometry_topology_results = topology_results;
                self.feature_diagnostics = diagnostics;
                let mut identities = std::collections::HashSet::new();
                let mut duplicate_count = 0;
                let mut missing_count = 0;
                for item in &self.feature_results {
                    match item.identity() {
                        Some(identity) => { if !identities.insert(identity) { duplicate_count += 1; } },
                        None => missing_count += 1,
                    }
                }
                if duplicate_count > 0 || missing_count > 0 {
                    self.feature_diagnostics.push(format!("特征证据身份诊断：重复记录 {duplicate_count}，缺失身份 {missing_count}；不合并原始识别结果"));
                }
                self.active_feature_category = None;
                self.tree_highlight_models.clear();
                self.feature_highlight_models.clear();
                self.feature_highlight_triangles.clear();
                self.feature_highlight_edge_ids.clear();
                self.selected_face = None;
                self.selected_edge = None;
                self.selected_feature_result = None;
                self.selected_topology_entity = None;
                let component_count = self.feature_results.iter().map(|item| item.model_index)
                    .collect::<std::collections::HashSet<_>>().len();
                self.highlight_recognition_results();
                let feature_count = self.feature_results.len();
                let analysed_components = self.geometry_topology_results.len();
                let topo_feature_count: usize = self.geometry_topology_results.iter()
                    .map(|item| item.topo_features.len()).sum();
                self.feature_status = if analysed_components == 0 {
                    let cause = self.feature_diagnostics.first().map(String::as_str)
                        .unwrap_or("没有任何 STEP 原生 B-Rep 构件进入分析管线");
                    format!(
                        "B-Rep 分析失败：0 个有效构件、0 项可溯源实体（{:.2}s）。首条诊断：{}",
                        elapsed.as_secs_f32(), cause
                    )
                } else if feature_count == 0 {
                    format!(
                        "B-Rep 拓扑分析完成：{} 个构件、{} 项拓扑几何结果；没有发现已验证的加工特征（{:.2}s）。",
                        analysed_components, topo_feature_count, elapsed.as_secs_f32()
                    )
                } else {
                    format!(
                        "分析 {} 个 B-Rep 构件；拓扑几何 {} 项，加工特征 {} 项，覆盖 {} 个构件（{:.2}s）。",
                        analysed_components, topo_feature_count, feature_count, component_count, elapsed.as_secs_f32()
                    )
                };
                let failed = self.geometry_topology_results.iter().filter(|item|item.recognizer_failure_count>0).count();
                self.feature_status.push_str(&format!(" Quiddity 识别失败构件 {} 个；精确高亮 {} 个三角面、{} 条边；仅整件定位 {} 个构件。", failed, self.feature_highlight_triangles.values().map(|ids| ids.len()).sum::<usize>(), self.feature_highlight_edge_ids.values().map(|ids| ids.len()).sum::<usize>(), self.feature_highlight_models.len()));
                self.status = self.feature_status.clone();
                self.log(self.feature_status.clone());
                let diagnostics_to_log: Vec<String> =
                    self.feature_diagnostics.iter().take(20).cloned().collect();
                for diagnostic in diagnostics_to_log {
                    self.log(format!("特征识别诊断：{diagnostic}"));
                }
                if self.feature_diagnostics.len() > 20 {
                    self.log(format!("另有 {} 条特征识别诊断未展开。", self.feature_diagnostics.len() - 20));
                }
                if let Some(timing) = self.feature_diagnostics.iter().rev().find(|line| line.starts_with("识别耗时：")) {
                    self.log(timing.clone());
                }
                self.mark_all_models_dirty();
                self.geometry_dirty = true;
                self.render_dirty = true;
                ctx.request_repaint();
            }
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(Duration::from_millis(80));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.feature_receiver = None;
                self.feature_running = false;
                self.feature_status = "特征识别线程异常退出；没有应用不完整结果。".into();
                self.status = self.feature_status.clone();
                self.log(self.feature_status.clone());
                ctx.request_repaint();
            }
        }
    }

    /// Run AAG-rs (AAGNet MFInstSeg) as Drafton's independent third recognition
    /// engine. Input is the upstream gAAG graph extracted from the exact OCCT
    /// solid; every predicted face maps back to the CAD-IR TopologyId (original
    /// Face ID) and its native OCCT face ID. Quiddity results are untouched.
    fn start_aag_recognition(&mut self) {
        if self.aag_running || self.feature_running {
            return;
        }
        let Some(document) = self.ir_document.clone() else {
            self.aag_status = "AAG-rs 需要 CAD-IR B-Rep 文档；请先打开 STEP 或导入含精确 B-Rep 的模型。".into();
            self.status = self.aag_status.clone();
            return;
        };
        let mut models_by_geometry = std::collections::HashMap::<cad_ir::GeometryId, Vec<usize>>::new();
        for (model_index, identity) in self.ir_model_refs.iter().enumerate() {
            let geometry_id = match identity {
                ConsumedModelRef::Node { geometry_id, .. }
                | ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
            };
            models_by_geometry.entry(geometry_id).or_default().push(model_index);
        }
        if models_by_geometry.is_empty() {
            self.aag_status = "当前文档没有可映射的 CAD-IR 构件实例。".into();
            self.status = self.aag_status.clone();
            return;
        }
        if self.aag_ai_document.as_ref().is_some_and(|old| Arc::ptr_eq(old, &document))
            && !self.aag_geometry_results.is_empty()
            && models_by_geometry.keys().all(|geometry_id| {
                self.aag_geometry_results.iter().any(|item| item.geometry_id == *geometry_id)
            })
        {
            self.aag_status = format!(
                "AAG-rs 结果已是最新：{} 个几何定义、{} 项 AI 特征（未重复推理）。",
                self.aag_geometry_results.len(), self.aag_features.len(),
            );
            self.status = self.aag_status.clone();
            return;
        }

        let mut diagnostics = Vec::<String>::new();
        let mut jobs = Vec::<AagPreparedJob>::new();
        let mut geometry_ids = models_by_geometry.into_iter().collect::<Vec<_>>();
        geometry_ids.sort_by_key(|(geometry_id, _)| geometry_id.0);
        for (geometry_id, model_indices) in geometry_ids {
            let Some(geometry) = document.geometries.get(&geometry_id) else {
                diagnostics.push(format!("Geometry {}：CAD-IR 文档中不存在该几何定义。", geometry_id.0));
                continue;
            };
            if !matches!(&geometry.data, cad_ir::GeometryData::BRep(_) | cad_ir::GeometryData::Hybrid { .. }) {
                let reason = document.diagnostics.iter().find_map(|diagnostic| {
                    let related = match (diagnostic.source_id.as_ref(), geometry.source_id.as_ref()) {
                        (Some(a), Some(b)) => a.value == b.value
                            && (a.namespace == b.namespace
                                || (a.namespace.starts_with("step.xde.")
                                    && b.namespace.starts_with("step.xde."))),
                        (None, _) => true,
                        _ => false,
                    };
                    (related && (diagnostic.code == "step.definition_brep_unavailable"
                        || diagnostic.code == "step.definition_geometry_unavailable"))
                        .then(|| diagnostic.message.clone())
                });
                diagnostics.push(format!(
                    "Geometry {}：不是解析 B-Rep，AAG-rs 跳过（无法映射原始 Face ID）。{}",
                    geometry_id.0,
                    reason.map(|message| format!("导入诊断：{message}")).unwrap_or_default()
                ));
                continue;
            }
            let exact = self.ir_exact_geometries.iter().find(|item|
                item.geometry_id == geometry_id && !item.occt_solids.is_empty());
            let (solid, occt_face_ids, occt_edge_ids) = match exact {
                Some(exact) if exact.occt_solids.len() == 1 => (
                    Some(Solid::shallow(&exact.occt_solids[0])),
                    exact.occt_face_ids.clone(),
                    exact.occt_edge_ids.clone(),
                ),
                Some(exact) => {
                    diagnostics.push(format!(
                        "Geometry {}：包含 {} 个 OCCT 实体；AAG-rs 单实体模型按几何定义跳过（未拆分，未猜测）。",
                        geometry_id.0, exact.occt_solids.len()
                    ));
                    continue;
                }
                None => (None, Default::default(), Default::default()),
            };
            let index = jobs.len();
            jobs.push(AagPreparedJob {
                index,
                geometry_id,
                model_indices,
                solid,
                occt_face_ids,
                occt_edge_ids,
            });
        }
        if jobs.is_empty() {
            self.aag_features.clear();
            self.aag_geometry_results.clear();
            self.aag_diagnostics = diagnostics;
            self.aag_ai_document = Some(document);
            self.aag_status = format!(
                "AAG-rs 未执行推理：没有可用的单实体精确 B-Rep 几何。{}",
                self.aag_diagnostics.first().map(String::as_str).unwrap_or("")
            );
            self.status = self.aag_status.clone();
            self.log(self.aag_status.clone());
            return;
        }

        self.aag_features.clear();
        self.aag_geometry_results.clear();
        self.aag_diagnostics.clear();
        self.selected_aag_feature = None;
        self.aag_ai_document = Some(document.clone());
        self.aag_running = true;
        self.aag_status = format!("正在准备 AAG-rs 推理：{} 个唯一几何定义（AAGNet MFInstSeg）…", jobs.len());
        self.status = self.aag_status.clone();
        self.log(self.aag_status.clone());
        let total = jobs.len();
        let (sender, receiver) = mpsc::channel();
        self.aag_receiver = Some(receiver);
        let worker = thread::Builder::new()
            .name("drafton-aag-recognition".into())
            .spawn(move || {
                let started = Instant::now();
                let mut diagnostics = diagnostics;
                let engine = match aag_recognition::AagEngine::load() {
                    Ok(engine) => engine,
                    Err(error) => {
                        let _ = sender.send(AagRecognitionMessage::Completed {
                            features: Vec::new(),
                            geometries: Vec::new(),
                            diagnostics: vec![error],
                            elapsed: started.elapsed(),
                        });
                        return;
                    }
                };
                let worker_count = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4)
                    .clamp(1, 8).min(total.max(1));
                // Resolve jobs whose exact solid was not restored by the consumer.
                let needs_fallback = jobs.iter().any(|job| job.solid.is_none());
                let xde_solids = if needs_fallback {
                    match aag_recognition::load_step_xde_solids(&document) {
                        Ok(map) => map,
                        Err(error) => {
                            diagnostics.push(format!("XDE 重读精确实体不可用：{error}"));
                            Default::default()
                        }
                    }
                } else {
                    Default::default()
                };
                let mut resolved_jobs = Vec::with_capacity(jobs.len());
                for mut job in jobs {
                    if job.solid.is_some() {
                        resolved_jobs.push(job);
                        continue;
                    }
                    let Some(geometry) = document.geometries.get(&job.geometry_id) else {
                        resolved_jobs.push(job);
                        continue;
                    };
                    let brep = match &geometry.data {
                        cad_ir::GeometryData::BRep(brep)
                        | cad_ir::GeometryData::Hybrid { brep, .. } => brep,
                        _ => { resolved_jobs.push(job); continue; }
                    };
                    let witness = crate::step_upstream::document_reference(&document, job.geometry_id).ok();
                    if let Some(solid) = xde_solids.get(&job.geometry_id) {
                        let solid = Solid::shallow(solid);
                        match aag_recognition::xde_solid_identity_map(brep, &solid, witness.as_ref()) {
                            Ok((face_ids, edge_ids)) => {
                                diagnostics.push(format!(
                                    "Geometry {}：consume 未恢复 OCCT 实体，已通过 XDE 重读并按 STEP 身份见证恢复 Face/Edge 映射。",
                                    job.geometry_id.0
                                ));
                                job.solid = Some(solid);
                                job.occt_face_ids = face_ids;
                                job.occt_edge_ids = edge_ids;
                                resolved_jobs.push(job);
                                continue;
                            }
                            Err(error) => diagnostics.push(format!(
                                "Geometry {}：XDE 重读实体身份映射被拒绝：{error}",
                                job.geometry_id.0
                            )),
                        }
                    }
                    match aag_recognition::recover_kernel_neutral_solid(&document, job.geometry_id, brep) {
                        Ok(recovered) => {
                            diagnostics.push(format!(
                                "Geometry {}：consume 未恢复 OCCT 实体，已通过 CAD-IR 中性 B-Rep 恢复。",
                                job.geometry_id.0
                            ));
                            job.solid = Some(recovered.solid);
                            job.occt_face_ids = recovered.occt_face_ids;
                            job.occt_edge_ids = recovered.occt_edge_ids;
                        }
                        Err(error) => diagnostics.push(format!(
                            "Geometry {}：无可用精确 OCCT 实体（XDE 重读与 CAD-IR 中性恢复均失败）：{error}",
                            job.geometry_id.0
                        )),
                    }
                    resolved_jobs.push(job);
                }
                let jobs = resolved_jobs;
                let queue = Mutex::new(jobs.into_iter().collect::<std::collections::VecDeque<_>>());
                let outcomes: Mutex<Vec<Option<(Vec<ModelAagFeature>, Option<aag_recognition::AagGeometryResult>, Vec<String>)>>> =
                    Mutex::new((0..total).map(|_| None).collect());
                let completed = std::sync::atomic::AtomicUsize::new(0);
                thread::scope(|scope| {
                    for _ in 0..worker_count {
                        scope.spawn(|| {
                            loop {
                                let Some(job) = queue.lock().unwrap().pop_front() else { break };
                                let mut local_diagnostics = Vec::new();
                                let mut local_features = Vec::new();
                                let mut local_result = None;
                                let outcome = (|| -> Result<(), String> {
                                    let geometry = document.geometries.get(&job.geometry_id)
                                        .ok_or_else(|| format!("Geometry {}：CAD-IR 文档中不存在该几何定义", job.geometry_id.0))?;
                                    let brep = match &geometry.data {
                                        cad_ir::GeometryData::BRep(brep)
                                        | cad_ir::GeometryData::Hybrid { brep, .. } => brep,
                                        _ => return Err(format!("Geometry {}：不是解析 B-Rep", job.geometry_id.0)),
                                    };
                                    let job_solid = job.solid.as_ref().ok_or_else(||
                                        format!("Geometry {}：没有可用的精确 OCCT 实体，AAG-rs 未推理", job.geometry_id.0))?;
                                    let native = NativeHlrInput {
                                        solids: vec![Solid::shallow(job_solid)],
                                        shells: Vec::new(),
                                        occt_face_ids: job.occt_face_ids.clone(),
                                        occt_edge_ids: job.occt_edge_ids.clone(),
                                    };
                                    let face_ids = match verify_recovered_native_identity(brep, &native) {
                                        Ok(()) => job.occt_face_ids.clone(),
                                        Err(error) => {
                                            local_diagnostics.push(format!(
                                                "Geometry {}：OCCT Face 身份核验失败（{error}）；AAG 输出仍以 CAD-IR TopologyId 无损映射，仅不附带 OCCT 原生面号",
                                                job.geometry_id.0
                                            ));
                                            Default::default()
                                        }
                                    };
                                    let witness = crate::step_upstream::document_reference(&document, job.geometry_id).ok();
                                    let result = engine.recognize(job.geometry_id, brep, job_solid, &face_ids, witness.as_ref())?;
                                    for model_index in &job.model_indices {
                                        for feature in &result.features {
                                            local_features.push(ModelAagFeature {
                                                model_index: *model_index,
                                                geometry_id: Some(job.geometry_id),
                                                feature: feature.clone(),
                                            });
                                        }
                                    }
                                    local_result = Some(result);
                                    Ok(())
                                })();
                                if let Err(error) = outcome {
                                    local_diagnostics.push(format!("Geometry {}：{error}", job.geometry_id.0));
                                }
                                let done = completed.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                                let _ = sender.send(AagRecognitionMessage::Progress {
                                    done, total,
                                    label: format!("Geometry {}", job.geometry_id.0),
                                    elapsed: started.elapsed(),
                                });
                                outcomes.lock().unwrap()[job.index] = Some((local_features, local_result, local_diagnostics));
                            }
                        });
                    }
                });
                let mut features = Vec::new();
                let mut geometries = Vec::new();
                for slot in outcomes.into_inner().unwrap().into_iter().flatten() {
                    let (local_features, local_result, local_diagnostics) = slot;
                    features.extend(local_features);
                    if let Some(result) = local_result { geometries.push(result); }
                    diagnostics.extend(local_diagnostics);
                }
                let _ = sender.send(AagRecognitionMessage::Completed {
                    features, geometries, diagnostics, elapsed: started.elapsed(),
                });
            });
        if let Err(error) = worker {
            self.aag_receiver = None;
            self.aag_running = false;
            self.aag_status = format!("无法启动 AAG-rs 识别线程：{error}");
            self.status = self.aag_status.clone();
            self.log(self.aag_status.clone());
        }
    }

    fn poll_aag_recognition(&mut self, ctx: &egui::Context) {
        let received = match self.aag_receiver.as_ref() {
            Some(receiver) => receiver.try_recv(),
            None => return,
        };
        match received {
            Ok(AagRecognitionMessage::Progress { done, total, label, elapsed }) => {
                self.aag_status = format!(
                    "AAG-rs 正在推理 {done}/{total}（{label}，已用 {:.1}s）…",
                    elapsed.as_secs_f32()
                );
                self.status = self.aag_status.clone();
                ctx.request_repaint_after(Duration::from_millis(40));
            }
            Ok(AagRecognitionMessage::Completed { features, geometries, diagnostics, elapsed }) => {
                self.aag_receiver = None;
                self.aag_running = false;
                self.aag_features = features;
                self.aag_geometry_results = geometries;
                self.aag_diagnostics = diagnostics;
                self.selected_aag_feature = None;
                let feature_count = self.aag_features.len();
                let geometry_count = self.aag_geometry_results.len();
                let face_total: usize = self.aag_geometry_results.iter().map(|item| item.face_count).sum();
                let edge_total: usize = self.aag_geometry_results.iter().map(|item| item.directed_edge_count).sum();
                let class_total = self.aag_geometry_results.iter()
                    .map(|item| item.class_counts.iter().filter(|&&count| count > 0).count()).max().unwrap_or(0);
                self.aag_status = if geometry_count == 0 {
                    format!(
                        "AAG-rs 推理未产生结果（{:.2}s）。首条诊断：{}",
                        elapsed.as_secs_f32(),
                        self.aag_diagnostics.first().map(String::as_str).unwrap_or("无诊断信息")
                    )
                } else {
                    format!(
                        "AAG-rs 完成：{} 个几何定义、{} 项 AI 特征（每件最多 {} 类命中）；gAAG 输入 {} 面 / {} 条有向边，已全部映射回原始 Face ID / TopologyId（{:.2}s）。",
                        geometry_count, feature_count, class_total, face_total, edge_total, elapsed.as_secs_f32()
                    )
                };
                self.status = self.aag_status.clone();
                self.log(self.aag_status.clone());
                let aag_diagnostics_to_log: Vec<String> = self.aag_diagnostics.iter().take(20).cloned().collect();
                for diagnostic in aag_diagnostics_to_log {
                    self.log(format!("AAG-rs 诊断：{diagnostic}"));
                }
                self.mark_all_models_dirty();
                self.geometry_dirty = true;
                self.render_dirty = true;
                ctx.request_repaint();
            }
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(Duration::from_millis(80));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.aag_receiver = None;
                self.aag_running = false;
                self.aag_status = "AAG-rs 识别线程异常退出；没有应用不完整结果。".into();
                self.status = self.aag_status.clone();
                self.log(self.aag_status.clone());
                ctx.request_repaint();
            }
        }
    }

    /// Highlight one AAG-rs feature and show its original Face IDs in the status bar.
    fn select_aag_feature(&mut self, index: usize) {
        let Some(item) = self.aag_features.get(index).cloned() else { return };
        let model_index = item.model_index;
        let model_name = self.models.get(model_index)
            .map(|model| model.name.clone())
            .unwrap_or_else(|| format!("构件 {}", model_index + 1));
        let face_ids = self.resolve_highlight_triangles(model_index, item.geometry_id, item.feature.faces.iter().copied());
        let bottom_ids = self.resolve_highlight_triangles(model_index, item.geometry_id, item.feature.bottom_faces.iter().copied());
        self.selected_model = Some(model_index);
        self.selected_face = None;
        self.selected_edge = None;
        self.selected_feature_result = None;
        self.selected_aag_feature = Some(index);
        self.selected_topology_entity = None;
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        if face_ids.is_empty() && bottom_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            let mut combined = face_ids.clone();
            combined.extend(bottom_ids.iter().copied());
            self.feature_highlight_triangles.insert(model_index, combined);
        }
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        let face_list = item.feature.faces.iter().map(|id| id.0.to_string()).collect::<Vec<_>>().join(", ");
        self.status = format!(
            "AAG-rs 已定位 {} 的 AI 特征 {}（{}，{} 个面，{} 个底面）：TopologyId [{}]；高亮 {} 个三角面",
            model_name,
            item.feature.label_zh(),
            item.feature.class_name,
            item.feature.faces.len(),
            item.feature.bottom_faces.len(),
            face_list,
            self.feature_highlight_triangles.get(&model_index).map_or(0, |ids| ids.len()),
        );
    }

    /// Highlight every AAG-rs feature of one MFInstSeg class across all models.
    fn highlight_aag_class(&mut self, class_id: usize) {
        let matches: Vec<(usize, Option<cad_ir::GeometryId>, Vec<cad_ir::topology::TopologyId>)> = self.aag_features.iter()
            .filter(|item| item.feature.class_id == class_id)
            .map(|item| (item.model_index, item.geometry_id, item.feature.faces.clone()))
            .collect();
        self.selected_face = None;
        self.selected_edge = None;
        self.selected_feature_result = None;
        self.selected_aag_feature = None;
        self.selected_topology_entity = None;
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        if matches.is_empty() {
            self.mark_all_models_dirty();
            self.geometry_dirty = true;
            self.render_dirty = true;
            self.status = format!("AAG-rs {}（{}）：当前没有对应 AI 特征。", aag_recognition::class_label_zh(class_id), aag_recognition::CLASS_NAMES[class_id]);
            return;
        }
        let mut total_triangles = 0usize;
        for (model_index, geometry_id, faces) in &matches {
            let triangles = self.resolve_highlight_triangles(*model_index, *geometry_id, faces.iter().copied());
            if triangles.is_empty() {
                self.feature_highlight_models.insert(*model_index);
            } else {
                total_triangles += triangles.len();
                self.feature_highlight_triangles.entry(*model_index).or_default().extend(triangles);
            }
        }
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index));
        self.selected_model = matches.first().map(|item| item.0);
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "AAG-rs 已高亮 {} 类（{}）：{} 项 AI 特征，{} 个三角面",
            aag_recognition::class_label_zh(class_id),
            aag_recognition::CLASS_NAMES[class_id],
            matches.len(),
            total_triangles,
        );
    }

    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    fn set_feature_category_highlight(&mut self, category: FeatureCategory) {
        self.tree_highlight_models.clear();
        self.selected_face = None;
        self.selected_edge = None;
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        if self.feature_results.is_empty() && self.geometry_topology_results.is_empty() {
            self.feature_status = "请先执行“识别 B-Rep”。".into();
            self.status = self.feature_status.clone();
            return;
        }
        if self.active_feature_category == Some(category) {
            self.active_feature_category = None;
            self.feature_highlight_models = self.feature_results.iter()
                .map(|item| item.model_index).collect();
        } else {
            self.active_feature_category = Some(category);
            self.feature_highlight_models = if category == FeatureCategory::GeometryTopology {
                self.geometry_topology_results.iter().map(|item| item.model_index).collect()
            } else {
                self.feature_results.iter()
                    .filter(|item| item.feature.category == category)
                    .map(|item| item.model_index).collect()
            };
        }
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        let count = self.feature_highlight_models.len()
            + self.feature_highlight_triangles.len()
            + self.feature_highlight_edge_ids.keys().map(|(model_index, _)| *model_index)
                .collect::<std::collections::HashSet<_>>().len();
        self.status = format!("{}：高亮 {} 个构件/实体集合", category.label(), count);
    }

    /// Display original recognizer results without introducing any recognition rules.
    fn highlight_recognition_results(&mut self) {
        type SourceIds = std::collections::HashSet<cad_ir::topology::TopologyId>;
        let mut groups = std::collections::HashMap::<(usize, Option<cad_ir::GeometryId>), (SourceIds, SourceIds)>::new();
        let mut machining_models = std::collections::HashSet::new();
        for item in &self.feature_results {
            machining_models.insert(item.model_index);
            let (faces, edges) = groups.entry((item.model_index, item.geometry_id)).or_default();
            faces.extend(item.feature.defining_faces.iter().chain(item.feature.constituent_faces.iter())
                .chain(item.feature.instance_face_groups.iter().flatten()).copied());
            edges.extend(item.feature.defining_edges.iter().chain(item.feature.boundary_edges.iter()).copied());
        }
        // If no machining feature was found, show the original topology results instead.
        for item in &self.geometry_topology_results {
            if item.topo_features.is_empty() || machining_models.contains(&item.model_index) { continue; }
            let (faces, edges) = groups.entry((item.model_index, item.geometry_id)).or_default();
            for feature in &item.topo_features {
                match feature.entity_kind {
                    "Face" => { faces.insert(feature.entity_id); }
                    "Edge" => { edges.insert(feature.entity_id); }
                    _ => {}
                }
            }
        }
        for ((index, geometry_id), (source_faces, source_edges)) in groups {
            let faces = self.resolve_highlight_triangles(index, geometry_id, source_faces);
            let edges = self.resolve_highlight_edge_ids(index, geometry_id, source_edges);
            if faces.is_empty() && edges.is_empty() { self.feature_highlight_models.insert(index); }
            if !faces.is_empty() { self.feature_highlight_triangles.entry(index).or_default().extend(faces); }
            if !edges.is_empty() {
                if let Some(id) = geometry_id { self.feature_highlight_edge_ids.entry((index, id)).or_default().extend(edges); }
            }
        }
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index)
            && !self.feature_highlight_edge_ids.keys().any(|(model, _)| model == index));
        self.ensure_highlight_display_mode();
    }

    fn ensure_highlight_display_mode(&mut self) {
        if !self.feature_highlight_edge_ids.is_empty()
            || (!self.feature_highlight_triangles.is_empty() && self.display_mode == DisplayMode::Wireframe) {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
    }

    /// Highlight every accepted machining feature belonging to one Quiddity family.
    /// The mapping is always resolved through the exact CAD-IR GeometryId and TopologyId.
    fn set_feature_family_highlight(&mut self, family: &str) {
        self.selected_face = None;
        self.selected_edge = None;
        let matches = self.feature_results.iter()
            .filter(|item| legacy_quiddity::machining_selector_matches(family, &item.feature.family, &item.feature.parameters))
            .map(|item| (
                item.model_index,
                item.geometry_id,
                item.feature.defining_faces.iter()
                    .chain(item.feature.constituent_faces.iter())
                    .chain(item.feature.instance_face_groups.iter().flatten())
                    .copied().collect::<Vec<_>>(),
                item.feature.defining_edges.iter()
                    .chain(item.feature.boundary_edges.iter())
                    .copied().collect::<Vec<_>>(),
            ))
            .collect::<Vec<_>>();
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.active_feature_category = None;
        if matches.is_empty() {
            self.mark_all_models_dirty();
            self.geometry_dirty = true;
            self.render_dirty = true;
            self.status = format!("{}：当前没有通过验证的识别结果。", legacy_quiddity::family_label(family));
            return;
        }
        self.active_feature_category = Some(FeatureCategory::from_family(family));
        let mut face_count = 0usize;
        let mut edge_count = 0usize;
        for (model_index, geometry_id, source_faces, source_edges) in matches.iter() {
            let face_ids = self.resolve_highlight_triangles(*model_index, *geometry_id, source_faces.iter().copied());
            let edge_ids = self.resolve_highlight_edge_ids(*model_index, *geometry_id, source_edges.iter().copied());
            face_count += face_ids.len();
            edge_count += edge_ids.len();
            let has_exact_ids = !face_ids.is_empty() || !edge_ids.is_empty();
            if !face_ids.is_empty() {
                self.feature_highlight_triangles.entry(*model_index).or_default().extend(face_ids);
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = geometry_id {
                    self.feature_highlight_edge_ids.entry((*model_index, *geometry_id)).or_default().extend(edge_ids);
                }
                self.display_mode = DisplayMode::ShadedWithEdges;
            }
            if !has_exact_ids {
                self.feature_highlight_models.insert(*model_index);
            }
        }
        if self.feature_highlight_triangles.is_empty() && self.feature_highlight_edge_ids.is_empty() {
            self.feature_highlight_models.extend(matches.iter().map(|item| item.0));
        }
        self.selected_model = matches.first().map(|item| item.0);
        // A mapped entity must remain distinguishable from a whole-model fallback.
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index)
            && !self.feature_highlight_edge_ids.keys().any(|(model, _)| model == index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "{}：{} 项结果，覆盖 {} 个构件，精确高亮 {} 个三角面、{} 条 Edge",
            legacy_quiddity::family_label(family),
            matches.len(),
            matches.iter().map(|item| item.0).collect::<std::collections::HashSet<_>>().len(),
            face_count,
            edge_count,
        );
    }

    /// Highlight all topology entities of one exact topology/geometry class.
    fn set_topology_kind_highlight(&mut self, kind: topology_features::TopoGeomFeatureKind) {
        self.selected_face = None;
        self.selected_edge = None;
        let matches = self.geometry_topology_results.iter()
            .flat_map(|topology| topology.topo_features.iter().map(move |feature| (
                topology.model_index,
                topology.geometry_id,
                feature,
            )))
            .filter(|(_, _, feature)| feature.kind == kind)
            .map(|(model_index, geometry_id, feature)| (
                model_index,
                geometry_id,
                feature.entity_kind,
                feature.entity_id,
                feature.related_entity_ids.clone(),
            ))
            .collect::<Vec<_>>();
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.active_feature_category = None;
        if matches.is_empty() {
            self.mark_all_models_dirty();
            self.geometry_dirty = true;
            self.render_dirty = true;
            self.status = format!("{}：当前没有拓扑识别结果。", kind.label());
            return;
        }
        self.active_feature_category = Some(FeatureCategory::GeometryTopology);
        let mut face_count = 0usize;
        let mut edge_count = 0usize;
        for (model_index, geometry_id, entity_kind, entity_id, related_ids) in &matches {
            let source_ids = std::iter::once(*entity_id).chain(related_ids.iter().copied());
            match *entity_kind {
                "Face" => {
                    let ids = self.resolve_highlight_triangles(*model_index, *geometry_id, source_ids);
                    face_count += ids.len();
                    if !ids.is_empty() {
                        self.feature_highlight_triangles.entry(*model_index).or_default().extend(ids);
                    } else {
                        self.feature_highlight_models.insert(*model_index);
                    }
                }
                "Edge" => {
                    let ids = self.resolve_highlight_edge_ids(*model_index, *geometry_id, source_ids);
                    edge_count += ids.len();
                    if !ids.is_empty() {
                        if let Some(geometry_id) = geometry_id {
                            self.feature_highlight_edge_ids.entry((*model_index, *geometry_id)).or_default().extend(ids);
                        }
                    } else {
                        let faces = self.resolve_highlight_triangles(*model_index, *geometry_id, related_ids.iter().copied());
                        if faces.is_empty() { self.feature_highlight_models.insert(*model_index); }
                        else { face_count += faces.len(); self.feature_highlight_triangles.entry(*model_index).or_default().extend(faces); }
                    }
                }
                _ => {
                    let faces = self.resolve_highlight_triangles(*model_index, *geometry_id, related_ids.iter().copied());
                    if faces.is_empty() { self.feature_highlight_models.insert(*model_index); }
                    else { face_count += faces.len(); self.feature_highlight_triangles.entry(*model_index).or_default().extend(faces); }
                }
            }
        }
        if edge_count > 0 {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        self.selected_model = matches.first().map(|item| item.0);
        // A mapped entity must remain distinguishable from a whole-model fallback.
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index)
            && !self.feature_highlight_edge_ids.keys().any(|(model, _)| model == index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "{}：{} 项拓扑结果，覆盖 {} 个构件，精确高亮 {} 个三角面、{} 条 Edge",
            kind.label(),
            matches.len(),
            matches.iter().map(|item| item.0).collect::<std::collections::HashSet<_>>().len(),
            face_count,
            edge_count,
        );
    }

    fn clear_feature_highlights(&mut self) {
        let mut changed = std::mem::take(&mut self.tree_highlight_models);
        changed.extend(self.feature_highlight_models.drain());
        changed.extend(self.feature_highlight_triangles.keys().copied());
        changed.extend(self.feature_highlight_edge_ids.keys().map(|(index, _)| *index));
        changed.extend(self.selected_model);
        self.selected_face = None;
        self.selected_edge = None;
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_aag_feature = None;
        self.selected_topology_entity = None;
        for index in changed { self.mark_model_dirty(index); }
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = "已清除特征识别高亮".into();
    }

    fn source_triangle_highlights(
        triangle_face_map: &[Option<cad_ir::topology::TopologyId>],
        triangle_count: usize,
        source_ids: &std::collections::HashSet<cad_ir::topology::TopologyId>,
    ) -> std::collections::HashSet<usize> {
        if triangle_face_map.len() != triangle_count {
            return std::collections::HashSet::new();
        }
        triangle_face_map.iter().enumerate()
            .filter_map(|(triangle, id)| id.filter(|id| source_ids.contains(id)).map(|_| triangle))
            .collect()
    }

    fn resolve_highlight_triangles(
        &self,
        model_index: usize,
        geometry_id: Option<cad_ir::GeometryId>,
        source_face_ids: impl IntoIterator<Item = cad_ir::topology::TopologyId>,
    ) -> std::collections::HashSet<usize> {
        let Some(geometry_id) = geometry_id else { return std::collections::HashSet::new() };
        let Some(mesh) = self.meshes.get(model_index) else { return std::collections::HashSet::new() };
        let source_ids: std::collections::HashSet<_> = source_face_ids.into_iter().collect();
        let triangle_count = mesh.indices.len() / 3;
        if self.ir_document.is_none() {
            let Some(mapping) = self.geometry_topology_results.iter().find(|item|
                item.model_index == model_index && item.geometry_id == Some(geometry_id)) else {
                return std::collections::HashSet::new();
            };
            if mesh.face_ids.len() != triangle_count { return std::collections::HashSet::new(); }
            let native_ids: std::collections::HashSet<_> = source_ids.iter()
                .filter_map(|id| mapping.native_face_ids.get(id).copied()).collect();
            return mesh.face_ids.iter().enumerate()
                .filter_map(|(triangle, id)| native_ids.contains(id).then_some(triangle)).collect();
        }
        let Some(exact) = self.ir_exact_geometries.iter().find(|exact| {
            exact.geometry_id == geometry_id && exact.viewport_model_index == Some(model_index)
        }) else { return std::collections::HashSet::new() };
        if exact.viewport_uses_source_mesh {
            if let Some(geometry) = self.ir_document.as_deref().and_then(|doc| doc.geometries.get(&geometry_id)) {
                if let cad_ir::GeometryData::Hybrid { triangle_face_map, .. } = &geometry.data {
                    return Self::source_triangle_highlights(triangle_face_map, triangle_count, &source_ids);
                }
            }
            return std::collections::HashSet::new();
        }
        if !exact.viewport_uses_occt_face_ids || mesh.face_ids.len() != triangle_count {
            return std::collections::HashSet::new();
        }
        let Some(mapping) = self.ir_exact_geometries.iter().find(|exact| {
            exact.geometry_id == geometry_id && !exact.occt_face_ids.is_empty()
        }) else { return std::collections::HashSet::new() };
        let native_ids: std::collections::HashSet<_> = source_ids.iter()
            .filter_map(|source_id| mapping.occt_face_ids.get(source_id).copied())
            .collect();
        mesh.face_ids.iter().enumerate()
            .filter_map(|(triangle, id)| native_ids.contains(id).then_some(triangle))
            .collect()
    }

    fn resolve_highlight_edge_ids(
        &self,
        model_index: usize,
        geometry_id: Option<cad_ir::GeometryId>,
        source_edge_ids: impl IntoIterator<Item = cad_ir::topology::TopologyId>,
    ) -> std::collections::HashSet<u64> {
        let Some(geometry_id) = geometry_id else { return std::collections::HashSet::new() };
        if self.ir_document.is_none() {
            let Some(mapping) = self.geometry_topology_results.iter().find(|item|
                item.model_index == model_index && item.geometry_id == Some(geometry_id)) else {
                return std::collections::HashSet::new();
            };
            return source_edge_ids.into_iter().filter_map(|id| mapping.native_edge_ids.get(&id).copied()).collect();
        }
        let has_restored_topology = self.ir_exact_geometries.iter().any(|exact| {
            exact.geometry_id == geometry_id
                && (!exact.occt_solids.is_empty() || !exact.occt_shells.is_empty())
        });
        if !has_restored_topology {
            return std::collections::HashSet::new();
        }
        let has_viewport_ref = self.ir_exact_geometries.iter().any(|exact| {
            exact.geometry_id == geometry_id && exact.viewport_model_index == Some(model_index)
        });
        if !has_viewport_ref {
            return std::collections::HashSet::new();
        }
        let Some(mapping) = self.ir_exact_geometries.iter().find(|exact| {
            exact.geometry_id == geometry_id && !exact.occt_edge_ids.is_empty()
        }) else { return std::collections::HashSet::new() };
        source_edge_ids.into_iter()
            .filter_map(|source_id| mapping.occt_edge_ids.get(&source_id).copied())
            .collect()
    }

    fn select_feature_result(&mut self, index: usize) {
        let Some(item) = self.feature_results.get(index).cloned() else { return };
        let model_index = item.model_index;
        let model_name = self.models.get(model_index)
            .map(|model| model.name.clone())
            .unwrap_or_else(|| format!("构件 {}", model_index + 1));
        let source_faces = item.feature.defining_faces.iter()
            .chain(item.feature.constituent_faces.iter())
            .chain(item.feature.instance_face_groups.iter().flatten())
            .copied();
        let face_ids = self.resolve_highlight_triangles(model_index, item.geometry_id, source_faces);
        let source_edges = item.feature.defining_edges.iter()
            .chain(item.feature.boundary_edges.iter()).copied();
        let edge_ids = self.resolve_highlight_edge_ids(model_index, item.geometry_id, source_edges);

        self.selected_model = Some(model_index);
        self.selected_face = None;
        self.selected_edge = None;
        self.active_feature_category = Some(item.feature.category);
        self.selected_feature_result = Some(index);
        let source_entity = item.feature.defining_faces.first().copied()
            .or_else(|| item.feature.constituent_faces.first().copied())
            .or_else(|| item.feature.instance_face_groups.iter().find_map(|group| group.first().copied()))
            .map(|id| (id, "Face"))
            .or_else(|| item.feature.defining_edges.first().or_else(|| item.feature.boundary_edges.first()).copied().map(|id| (id, "Edge")));
        self.selected_topology_entity = source_entity.and_then(|(entity_id, kind)| {
            let mut matches = self.geometry_topology_results.iter().enumerate().filter(|(_, topology)| {
                topology.model_index == model_index && topology.geometry_id == item.geometry_id
            });
            let (topology_index, topology) = matches.next()?;
            if matches.next().is_some() { return None; }
            let known = match kind {
                "Face" => topology.native_face_ids.contains_key(&entity_id),
                "Edge" => topology.native_edge_ids.contains_key(&entity_id),
                _ => false,
            } || topology.topo_features.iter().any(|f| f.entity_kind == kind && f.entity_id == entity_id);
            known.then(|| (topology_index, entity_id, kind.to_owned()))
        });

        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        if !edge_ids.is_empty() {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        if face_ids.is_empty() && edge_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            if !face_ids.is_empty() {
                self.feature_highlight_triangles.insert(model_index, face_ids.clone());
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = item.geometry_id {
                    self.feature_highlight_edge_ids.insert((model_index, geometry_id), edge_ids.clone());
                }
            }
        }
        // A mapped entity must remain distinguishable from a whole-model fallback.
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index)
            && !self.feature_highlight_edge_ids.keys().any(|(model, _)| model == index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = if !face_ids.is_empty() || !edge_ids.is_empty() {
            format!(
                "已定位 {} 的{}特征（{}）：精确高亮 {} 个三角面、{} 条 Edge",
                model_name,
                item.feature.category.label(),
                legacy_quiddity::family_label(&item.feature.family),
                face_ids.len(),
                edge_ids.len(),
            )
        } else {
            format!(
                "已定位 {} 的{}特征（{}）；当前没有可用的精确 Face/Edge 映射，暂以构件高亮代替",
                model_name,
                item.feature.category.label(),
                legacy_quiddity::family_label(&item.feature.family),
            )
        };
    }

    fn select_topology_feature(&mut self, topology_index: usize, feature_index: usize) {
        let Some(topology) = self.geometry_topology_results.get(topology_index) else { return };
        let model_index = topology.model_index;
        let geometry_id = topology.geometry_id;
        let Some(feature) = topology.topo_features.get(feature_index).cloned() else { return };
        let model_name = self.models.get(model_index)
            .map(|model| model.name.clone())
            .unwrap_or_else(|| format!("构件 {}", model_index + 1));

        let edge_ids = if feature.entity_kind == "Edge" {
            self.resolve_highlight_edge_ids(model_index, geometry_id, std::iter::once(feature.entity_id))
        } else {
            std::collections::HashSet::new()
        };
        let source_faces = match feature.entity_kind {
            "Face" => vec![feature.entity_id],
            "Edge" | "Loop" => feature.related_entity_ids.iter().copied().filter(|id| {
                topology.topo_features.iter().any(|f| f.entity_kind == "Face" && f.entity_id == *id)
                    && !topology.topo_features.iter().any(|f| f.entity_kind != "Face" && f.entity_id == *id)
            }).collect(),
            _ => Vec::new(),
        };
        let face_ids = self.resolve_highlight_triangles(model_index, geometry_id, source_faces);
        let mut linked_features = self.feature_results.iter().enumerate().filter(|(_, item)| {
            item.model_index == model_index
                && item.geometry_id == geometry_id
                && match feature.entity_kind {
                    "Face" => item.feature.defining_faces.contains(&feature.entity_id)
                        || item.feature.constituent_faces.contains(&feature.entity_id)
                        || item.feature.instance_face_groups.iter().any(|group| group.contains(&feature.entity_id)),
                    "Edge" => item.feature.defining_edges.contains(&feature.entity_id)
                        || item.feature.boundary_edges.contains(&feature.entity_id),
                    _ => false,
                }
        });
        let linked_feature = linked_features.next().map(|(index, _)| index);
        let linked_feature = if linked_features.next().is_none() { linked_feature } else { None };

        self.selected_model = Some(model_index);
        self.selected_face = None;
        self.selected_edge = None;
        self.active_feature_category = linked_feature
            .and_then(|index| self.feature_results.get(index).map(|item| item.feature.category));
        self.selected_feature_result = linked_feature;
        self.selected_topology_entity = Some((topology_index, feature.entity_id, feature.entity_kind.to_string()));
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        if !edge_ids.is_empty() {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        if edge_ids.is_empty() && face_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            if !face_ids.is_empty() {
                self.feature_highlight_triangles.insert(model_index, face_ids.clone());
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = geometry_id {
                    self.feature_highlight_edge_ids.insert((model_index, geometry_id), edge_ids.clone());
                }
            }
        }
        // A mapped entity must remain distinguishable from a whole-model fallback.
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index)
            && !self.feature_highlight_edge_ids.keys().any(|(model, _)| model == index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = if !edge_ids.is_empty() || !face_ids.is_empty() {
            format!(
                "已定位 {}：{} #{}；关联加工特征 {} 项，精确高亮 {} 个三角面、{} 条 Edge",
                model_name,
                feature.kind.label(),
                feature.entity_id.0,
                if linked_feature.is_some() { 1 } else { 0 },
                face_ids.len(),
                edge_ids.len(),
            )
        } else {
            format!(
                "已定位 {}：{} #{}；没有可用的精确实体映射，暂以构件高亮代替",
                model_name, feature.kind.label(), feature.entity_id.0,
            )
        };
    }

    /// Resolve a viewport face through existing certified native maps.
    /// Mesh segment indices are not source Edge IDs; do not cast them.
    /// Locate an explicitly selected typed topology entity without re-recognition.
    fn locate_selected_feature_in_sheet(&mut self) {
        let Some(item)=self.selected_feature_result.and_then(|i|self.feature_results.get(i)) else{return};
        if self.selected_model!=Some(item.model_index){
            self.status="加工特征与当前构件不一致".into();return;
        }
        let Some(geometry)=item.geometry_id else{
            self.status="加工特征缺少稳定几何身份".into();return;
        };
        let sources:Vec<_>=item.feature.defining_faces.iter()
            .chain(&item.feature.constituent_faces)
            .chain(item.feature.instance_face_groups.iter().flatten())
            .copied().map(ProjectionSource::Face)
            .chain(item.feature.defining_edges.iter().chain(&item.feature.boundary_edges)
                .copied().map(ProjectionSource::Edge)).collect();
        // Host faces are context, not the recognized material claim.
        let mut unique=Vec::new();
        for source in sources{if !unique.contains(&source){unique.push(source);}}
        let matched=self.drawing_workspace.locate_feature_sources(geometry,&unique);
        self.status=if matched==0{
            "现有图纸没有该加工特征的直接投影记录".into()
        }else{
            format!("已定位加工特征的直接投影：{matched}/{} 项原始拓扑；未投影部分不推断",unique.len())
        };
    }

    fn locate_selected_topology_in_sheet(&mut self) {
        let Some((index,id,kind))=self.selected_topology_entity.as_ref() else{return};
        let Some(topology)=self.geometry_topology_results.get(*index) else{return};
        if Some(topology.model_index)!=self.selected_model{
            self.status="拓扑选择与当前构件不一致".into();return;
        }
        let Some(geometry)=topology.geometry_id else{
            self.status="当前拓扑缺少稳定几何身份".into();return;
        };
        let source=match kind.as_str(){
            "Face"=>ProjectionSource::Face(*id),
            "Edge"=>ProjectionSource::Edge(*id),
            _=>{self.status="当前拓扑类型没有直接投影身份".into();return;}
        };
        if self.drawing_workspace.locate_source(geometry,source){
            self.status="已定位工程图中的原始拓扑投影".into();
        }else{
            self.status="现有图纸没有该拓扑的直接投影记录".into();
        }
    }

    fn locate_selected_face_in_sheet(&mut self){
        let Some(model)=self.selected_model else{return};
        let Some(face)=self.selected_face else{return};
        let mut candidates=self.geometry_topology_results.iter().filter(|t|t.model_index==model);
        let Some(topology)=candidates.next()else{self.status="当前构件没有拓扑识别记录".into();return};
        if candidates.next().is_some(){self.status="当前构件对应多个几何，拒绝猜测图纸关联".into();return;}
        let Some(geometry)=topology.geometry_id else{self.status="当前构件缺少稳定几何身份".into();return};
        let mut ids=std::collections::BTreeSet::new();
        if self.ir_document.is_none(){
            ids.extend(topology.native_face_ids.iter().filter_map(|(&id,&native)|(native==face).then_some(id)));
        }else{
            for exact in self.ir_exact_geometries.iter().filter(|e|e.geometry_id==geometry&&e.viewport_model_index==Some(model)){
                if exact.viewport_uses_occt_face_ids{
                    ids.extend(exact.source_face_from_occt(face));
                }else if exact.viewport_uses_source_mesh{
                    if let Some(cad_ir::GeometryData::Hybrid{triangle_face_map,..})=self.ir_document.as_deref().and_then(|doc|doc.geometries.get(&geometry)).map(|g|&g.data){
                        if let Some(mesh)=self.meshes.get(model){
                            let triangle_count=mesh.indices.len()/3;
                            if mesh.indices.len()%3!=0||mesh.face_ids.len()!=triangle_count||triangle_face_map.len()!=triangle_count{
                                self.status="网格三角面与原始面映射数量不一致".into();return;
                            }
                            for (i,_) in mesh.face_ids.iter().enumerate().filter(|(_,id)|**id==face){
                                let Some(Some(source))=triangle_face_map.get(i)else{self.status="网格面映射不完整".into();return};
                                ids.insert(*source);
                            }
                        }
                    }
                }
            }
        }
        if ids.len()!=1{self.status="三维面没有唯一原始拓扑身份".into();return;}
        let source=ProjectionSource::Face(*ids.iter().next().unwrap());
        if self.drawing_workspace.locate_source(geometry,source){self.status="已定位工程图中的原始面投影".into();}
        else{self.status="现有 Sheet 没有该面的直接投影记录".into();}
    }

    fn select_projection_source(
        &mut self,
        topology_index: usize,
        source: ProjectionSource,
    ) {
        let Some(topology) = self.geometry_topology_results.get(topology_index) else { return };
        let model_index = topology.model_index;
        let geometry_id = topology.geometry_id;
        let source_id = match source {
            ProjectionSource::Edge(id) | ProjectionSource::Face(id) => id,
        };
        let model_name = self.models.get(model_index)
            .map(|model| model.name.clone())
            .unwrap_or_else(|| format!("构件 {}", model_index + 1));
        let edge_ids = match source {
            ProjectionSource::Edge(id) => self.resolve_highlight_edge_ids(
                model_index, geometry_id, std::iter::once(id),
            ),
            ProjectionSource::Face(_) => std::collections::HashSet::new(),
        };
        let source_faces = match source {
            ProjectionSource::Face(id) => vec![id],
            ProjectionSource::Edge(id) => topology.topo_features.iter()
                .find(|feature| feature.entity_kind == "Edge" && feature.entity_id == id)
                .map(|feature| feature.related_entity_ids.iter().copied().filter(|id| {
                    topology.topo_features.iter().any(|f| f.entity_kind == "Face" && f.entity_id == *id)
                        && !topology.topo_features.iter().any(|f| f.entity_kind != "Face" && f.entity_id == *id)
                }).collect())
                .unwrap_or_default(),
        };
        let face_ids = self.resolve_highlight_triangles(model_index, geometry_id, source_faces);
        let mut linked_features = self.feature_results.iter().enumerate().filter(|(_, item)| {
            item.model_index == model_index
                && item.geometry_id == geometry_id
                && (
                    match source{
                        ProjectionSource::Face(id)=>item.feature.defining_faces.contains(&id)
                            ||item.feature.constituent_faces.contains(&id)
                            ||item.feature.instance_face_groups.iter().any(|group|group.contains(&id)),
                        ProjectionSource::Edge(id)=>item.feature.defining_edges.contains(&id)||item.feature.boundary_edges.contains(&id),
                    }
                )
        });
        let linked_feature = linked_features.next().map(|(index, _)| index);
        let additional_matches = linked_features.count();
        let linked_count = (if linked_feature.is_some() { 1 } else { 0 }) + additional_matches;
        let linked_feature = if linked_count == 1 { linked_feature } else { None };
        self.selected_model = Some(model_index);
        self.selected_face = None;
        self.selected_edge = None;
        self.selected_feature_result = linked_feature;
        self.active_feature_category = linked_feature
            .and_then(|index| self.feature_results.get(index).map(|item| item.feature.category));
        let source_kind = match source { ProjectionSource::Face(_) => "Face", ProjectionSource::Edge(_) => "Edge" };
        self.selected_topology_entity = Some((topology_index, source_id, source_kind.to_owned()));
        self.tree_highlight_models.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_triangles.clear();
        self.feature_highlight_edge_ids.clear();
        if !edge_ids.is_empty() {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        if edge_ids.is_empty() && face_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            if !face_ids.is_empty() {
                self.feature_highlight_triangles.insert(model_index, face_ids.clone());
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = geometry_id {
                    self.feature_highlight_edge_ids.insert((model_index, geometry_id), edge_ids.clone());
                }
            }
        }
        // A mapped entity must remain distinguishable from a whole-model fallback.
        self.feature_highlight_models.retain(|index| !self.feature_highlight_triangles.contains_key(index)
            && !self.feature_highlight_edge_ids.keys().any(|(model, _)| model == index));
        self.ensure_highlight_display_mode();
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "{} 投影曲线来源 {} #{}；关联加工特征 {} 项，精确高亮 {} 个三角面、{} 条 Edge",
            model_name,
            match source { ProjectionSource::Edge(_) => "Edge", ProjectionSource::Face(_) => "Face" },
            source_id.0,
            linked_count,
            face_ids.len(),
            edge_ids.len(),
        );
    }

    /// Compact right-sidebar summary for recognition; the full evidence tree is
    /// shown in the centred "识别结果" window so it no longer floods the sidebar.
    fn draw_feature_recognition_results(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new("B-Rep 特征识别")
            .default_open(true)
            .show(ui, |ui| {
                if self.feature_running {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(egui::RichText::new(&self.feature_status).small());
                    });
                } else if !self.feature_results.is_empty() || !self.geometry_topology_results.is_empty() {
                    let global_count = self.feature_results.len();
                    let global_models = self.feature_results.iter()
                        .map(|item| item.model_index).collect::<std::collections::HashSet<_>>().len();
                    ui.label(format!("加工特征：{global_count} 项 / {global_models} 个构件；几何拓扑：{} 个 B-Rep 构件", self.geometry_topology_results.len()));
                } else if !self.feature_status.is_empty() {
                    ui.label(egui::RichText::new(&self.feature_status).weak().small());
                } else {
                    ui.label(egui::RichText::new("尚无识别结果。请在“拓扑识别 / 加工识别”工具栏中启动识别。").weak().small());
                }
                if ui.button("打开识别结果窗口").on_hover_text("在中心视口弹窗中查看拓扑、HLR 投影与加工特征证据").clicked() {
                    self.show_recognition_window = true;
                }
                ui.separator();
                ui.label(egui::RichText::new("AAG-rs AI 识别（第三套引擎）").strong().small());
                if self.aag_running {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(egui::RichText::new(&self.aag_status).small());
                    });
                } else if !self.aag_features.is_empty() {
                    let models = self.aag_features.iter().map(|item| item.model_index)
                        .collect::<std::collections::HashSet<_>>().len();
                    ui.label(format!("AI 特征：{} 项 / {} 个构件；几何定义 {}", self.aag_features.len(), models, self.aag_geometry_results.len()));
                } else if !self.aag_status.is_empty() {
                    ui.label(egui::RichText::new(&self.aag_status).weak().small());
                }
                ui.horizontal(|ui| {
                    if ui.button("打开 AAG 结果窗口").clicked() { self.show_aag_window = true; }
                    if ui.button(if self.aag_running { "推理中…" } else { "运行 AAG 识别" }).clicked() {
                        self.start_aag_recognition();
                    }
                });
            });
    }

    /// Centred window hosting the full recognition evidence tree.
    fn draw_recognition_window(&mut self, ctx: &egui::Context) {
        if !self.show_recognition_window { return; }
        let mut open = self.show_recognition_window;
        let screen = ctx.content_rect();
        let width = (screen.width() * 0.72).clamp(720.0, 1180.0);
        let height = (screen.height() * 0.72).clamp(460.0, 840.0);
        egui::Window::new("识别结果")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(screen.center())
            .default_size([width, height])
            .show(ctx, |ui| {
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    self.draw_feature_recognition_details(ui);
                });
            });
        self.show_recognition_window = open;
    }

    /// Centred window for the AAG-rs AI recognition engine (independent of Quiddity results).
    fn draw_aag_window(&mut self, ctx: &egui::Context) {
        if !self.show_aag_window { return; }
        let mut open = self.show_aag_window;
        let screen = ctx.content_rect();
        let width = (screen.width() * 0.70).clamp(700.0, 1120.0);
        let height = (screen.height() * 0.70).clamp(440.0, 820.0);
        let mut selected: Option<usize> = None;
        let mut clear = false;
        let mut export_status: Option<String> = None;
        egui::Window::new("AAG-rs AI 识别结果")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(screen.center())
            .default_size([width, height])
            .show(ctx, |ui| {
                ui.label(egui::RichText::new(
                    "第三套识别引擎：AAG-rs / AAGNet MFInstSeg。输入为从精确 OCCT 实体复现的上游 gAAG 特征图（单位盒缩放、10 面属性、12 边属性、7×5×5 UV 网格、有向面邻接）；输出面集合全部映射回 CAD-IR 原始 Face ID（TopologyId）与 OCCT 原生面号；不修改已恢复的 B-Rep，也不覆盖 Quiddity / Haecceity 结果。"
                ).weak().small());
                ui.horizontal(|ui| {
                    if self.aag_running { ui.spinner(); }
                    ui.label(&self.aag_status);
                    if ui.small_button("清除高亮").clicked() { clear = true; }
                    if ui.small_button("重新推理").clicked() { self.start_aag_recognition(); }
                });
                if !self.aag_diagnostics.is_empty() {
                    egui::CollapsingHeader::new(format!("AAG-rs 诊断（{} 条）", self.aag_diagnostics.len()))
                        .default_open(false)
                        .show(ui, |ui| {
                            for diagnostic in &self.aag_diagnostics {
                                ui.label(egui::RichText::new(diagnostic).small());
                            }
                        });
                }
                ui.separator();
                if self.aag_features.is_empty() && !self.aag_running {
                    ui.label(egui::RichText::new("尚无 AAG-rs 推理结果。请在“加工识别”页点击“AAG 识别”。").weak().small());
                }
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    for result in &self.aag_geometry_results {
                        egui::CollapsingHeader::new(format!(
                            "Geometry {} · {} 面 / {} 条有向边 · {} 项 AI 特征（{:.2}s）",
                            result.geometry_id.0, result.face_count, result.directed_edge_count,
                            result.features.len(), result.elapsed_seconds
                        )).default_open(true).show(ui, |ui| {
                            ui.label(egui::RichText::new(format!("权重：{}", result.checkpoint)).weak().small());
                            ui.horizontal_wrapped(|ui| {
                                let mut any = false;
                                for class_id in 0..aag_recognition::CLASS_NAMES.len() {
                                    let count = result.class_counts[class_id];
                                    if count > 0 {
                                        any = true;
                                        ui.label(egui::RichText::new(format!(
                                            "{}（{}）×{}",
                                            aag_recognition::class_label_zh(class_id),
                                            aag_recognition::CLASS_NAMES[class_id],
                                            count
                                        )).small());
                                    }
                                }
                                if !any {
                                    ui.label(egui::RichText::new("AAGNet 未预测出任何加工特征（仅毛坯/背景）。").weak().small());
                                }
                            });
                            ui.label(egui::RichText::new(format!(
                                "Face 身份表 {} 行：与 gAAG 输入行顺序一致（TopologyId ↔ OCCT 原生面号）。",
                                result.face_identity.len()
                            )).weak().small());
                            if ui.small_button("导出该几何 AAG 记录 JSON（含原始 Face ID 与 gAAG 输入）").clicked() {
                                let name = format!("AAG-geometry-{}.json", result.geometry_id.0);
                                if let Some(path) = rfd::FileDialog::new().add_filter("JSON", &["json"]).set_file_name(name).save_file() {
                                    let bytes = serde_json::to_vec_pretty(&result.export_json()).map_err(|error| error.to_string());
                                    export_status = Some(match bytes.and_then(|bytes| std::fs::write(&path, bytes).map_err(|error| error.to_string())) {
                                        Ok(()) => format!("AAG 记录已导出：{}", path.display()),
                                        Err(error) => format!("AAG 记录导出失败：{error}"),
                                    });
                                }
                            }
                            for (feature_index, item) in self.aag_features.iter().enumerate() {
                                if item.geometry_id != Some(result.geometry_id) { continue; }
                                let face_ids = item.feature.faces.iter().map(|id| id.0.to_string()).collect::<Vec<_>>();
                                let preview = if face_ids.len() > 8 {
                                    format!("{}, … +{}", face_ids[..8].join(", "), face_ids.len() - 8)
                                } else {
                                    face_ids.join(", ")
                                };
                                let native_preview = item.feature.native_face_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(", ");
                                let hover = format!(
                                    "TopologyId（原始 Face ID）：[{}]\nOCCT 原生面号：[{}]\n底面 TopologyId：[{}]",
                                    face_ids.join(", "),
                                    native_preview,
                                    item.feature.bottom_faces.iter().map(|id| id.0.to_string()).collect::<Vec<_>>().join(", "),
                                );
                                let label = format!(
                                    "{} · {} · {} 面 / {} 底面 · Face ID: {}",
                                    item.feature.label_zh(), item.feature.class_name,
                                    item.feature.faces.len(), item.feature.bottom_faces.len(), preview
                                );
                                let selected_now = self.selected_aag_feature == Some(feature_index);
                                if ui.selectable_label(selected_now, label).on_hover_text(hover).clicked() {
                                    selected = Some(feature_index);
                                }
                            }
                        });
                    }
                });
            });
        self.show_aag_window = open;
        if clear { self.clear_feature_highlights(); }
        if let Some(index) = selected { self.select_aag_feature(index); }
        if let Some(status) = export_status {
            self.status = status.clone();
            self.log(status);
        }
    }

    /// Centred "出图样式" window: frame, page, title block, view display,
    /// annotation style, dimension scheme, line types and drafting presets.
    fn drawing_style_window(&mut self, ctx: &egui::Context) {
        if !self.show_drawing_style { return; }
        let mut open = self.show_drawing_style;
        let screen = ctx.content_rect();
        let width = (screen.width() * 0.62).clamp(680.0, 980.0);
        let height = (screen.height() * 0.74).clamp(480.0, 860.0);
        egui::Window::new("出图样式")
            .open(&mut open)
            .collapsible(false)
            .resizable(true)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(screen.center())
            .default_size([width, height])
            .show(ctx, |ui| {
                ui.label(egui::RichText::new("图框、页面、标题栏、视图显示、标注样式、尺寸方案、线型与制图预设；设置后执行 工程图 → 自动出图 / 批量出图 生效，样式随图纸保存。").weak().small());
                ui.separator();
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    ui.columns(2, |cols| {
                        let left = &mut cols[0];
                        left.spacing_mut().item_spacing = Vec2::new(6.0, 5.0);
                        egui::CollapsingHeader::new("图框与页面").default_open(true).show(left, |ui| {
                            ui.label(egui::RichText::new("图框模板（新建图纸时生效）").strong().size(11.5));
                            for name in ["Drafton default", "GB/T 企业图框", "ISO 图框", "ASME 图框"] {
                                ui.radio_value(&mut self.drawing_options.template, name.to_string(), name);
                            }
                            ui.checkbox(&mut self.drawing_options.frame, "显示图框");
                            ui.checkbox(&mut self.drawing_options.title_block, "显示标题栏");
                            if ui.button("应用到当前图纸").clicked() {
                                let template = self.drawing_options.template.clone();
                                let frame = self.drawing_options.frame;
                                let title_block = self.drawing_options.title_block;
                                if let Some(sheet) = self.drawing_workspace.active_sheet_mut() {
                                    sheet.template_name = template;
                                    sheet.template_frame = frame;
                                    sheet.template_title_block = title_block;
                                }
                            }
                            ui.separator();
                            ui.label(egui::RichText::new("页面设置").strong().size(11.5));
                            ui.horizontal(|ui| {
                                ui.label("图幅");
                                egui::ComboBox::from_id_salt("drawing_paper").selected_text(self.drawing_options.paper.label()).width(110.0).show_ui(ui, |ui| {
                                    for paper in Paper::ALL { ui.selectable_value(&mut self.drawing_options.paper, paper, paper.label()); }
                                });
                                ui.checkbox(&mut self.drawing_options.landscape, "横向");
                            });
                            ui.horizontal(|ui| {
                                ui.label("比例");
                                egui::ComboBox::from_id_salt("drawing_scale").selected_text(self.drawing_options.scale.label()).width(110.0).show_ui(ui, |ui| {
                                    for scale in SheetScale::ALL { ui.selectable_value(&mut self.drawing_options.scale, scale, scale.label()); }
                                });
                            });
                            ui.horizontal(|ui| {
                                ui.label("投影法");
                                ui.radio_value(&mut self.drawing_options.first_angle, true, "第一角法");
                                ui.radio_value(&mut self.drawing_options.first_angle, false, "第三角法");
                            });
                            ui.checkbox(&mut self.drawing_options.frame, "显示图框及标题栏");
                            ui.add(egui::Slider::new(&mut self.drawing_options.binding_margin_mm, 5.0..=40.0).text("装订边 mm"));
                            ui.add(egui::Slider::new(&mut self.drawing_options.frame_margin_mm, 5.0..=30.0).text("其余留边 mm"));
                            ui.add(egui::Slider::new(&mut self.drawing_options.frame_line_mm, 0.18..=1.0).text("图框线宽 mm"));
                        });
                        egui::CollapsingHeader::new("标题栏字段").default_open(false).show(left, |ui| {
                            ui.label(egui::RichText::new("新建图纸时写入标题栏").weak().small());
                            ui.horizontal(|ui| { ui.label("图号"); ui.text_edit_singleline(&mut self.drawing_options.drawing_number); });
                            ui.horizontal(|ui| { ui.label("制图人"); ui.text_edit_singleline(&mut self.drawing_options.author); });
                            ui.horizontal(|ui| { ui.label("审核人"); ui.text_edit_singleline(&mut self.drawing_options.checker); });
                            ui.horizontal(|ui| { ui.label("材料"); ui.text_edit_singleline(&mut self.drawing_options.material); });
                            ui.horizontal(|ui| { ui.label("版本"); ui.text_edit_singleline(&mut self.drawing_options.revision); });
                        });
                        egui::CollapsingHeader::new("视图显示").default_open(false).show(left, |ui| {
                            ui.checkbox(&mut self.drawing_options.hidden, "隐藏线");
                            ui.checkbox(&mut self.drawing_options.smooth, "光顺边");
                            ui.checkbox(&mut self.drawing_options.centerlines, "中心线/中心标记");
                            ui.separator();
                            ui.label(egui::RichText::new("视图省略（views.iso/side/omit）").weak().small());
                            ui.checkbox(&mut self.drawing_options.isometric, "包含等轴测视图");
                            for (label, text) in [("右视图", "省略右视图（侧视图）"), ("俯视图", "省略俯视图")] {
                                let omit = &mut self.drawing_options.omit_views;
                                let mut on = omit.iter().any(|item| item == label);
                                if ui.checkbox(&mut on, text).changed() {
                                    if on {
                                        if !omit.iter().any(|item| item == label) { omit.push(label.to_string()); }
                                    } else {
                                        omit.retain(|item| item != label);
                                    }
                                }
                            }
                        });
                        egui::CollapsingHeader::new("线型设置").default_open(false).show(left, |ui| {
                            ui.add(egui::Slider::new(&mut self.drawing_options.hidden_dash_mm, 1.0..=10.0).text("隐藏线划长 mm"));
                            ui.add(egui::Slider::new(&mut self.drawing_options.hidden_gap_mm, 0.5..=5.0).text("隐藏线间隔 mm"));
                            ui.add(egui::Slider::new(&mut self.drawing_options.hatch_spacing_mm, 1.0..=10.0).text("剖面线间距 mm"));
                            ui.add(egui::Slider::new(&mut self.drawing_options.hatch_angle_deg, 0.0..=180.0).text("剖面线角度 °"));
                        });

                        let right = &mut cols[1];
                        right.spacing_mut().item_spacing = Vec2::new(6.0, 5.0);
                        egui::CollapsingHeader::new("标注样式").default_open(true).show(right, |ui| {
                            let options = &mut self.drawing_options;
                            let style = &mut options.style;
                            ui.label(egui::RichText::new("【尺寸】").strong().size(11.5));
                            ui.checkbox(&mut options.annotations, "启用自动尺寸标注");
                            ui.add(egui::Slider::new(&mut options.annotation_text_mm, 1.5..=10.0).text("字高 mm"));
                            ui.add(egui::Slider::new(&mut style.dimension_decimals, 0..=4).text("小数位"));
                            ui.checkbox(&mut style.dimension_trim_zeros, "去掉末尾多余的 0");
                            ui.checkbox(&mut style.reference_parens, "参考尺寸加括号（代替 REF）");
                            ui.add(egui::Slider::new(&mut options.annotation_stroke_mm, 0.09..=0.5).text("标注线宽 mm"));
                            ui.add(egui::Slider::new(&mut options.outline_mm, 0.18..=1.0).text("轮廓线宽 mm"));
                            ui.add(egui::Slider::new(&mut options.thin_mm, 0.09..=0.5).text("细线宽 mm"));
                            ui.separator();
                            ui.label(egui::RichText::new("【引出序号】按 BOM 行编号，引线指向首个视图").weak().small());
                            ui.checkbox(&mut style.balloon_enabled, "启用引出序号");
                            ui.add(egui::Slider::new(&mut style.balloon_diameter_mm, 5.0..=16.0).text("圆环直径 mm"));
                            ui.add(egui::Slider::new(&mut style.balloon_text_mm, 2.0..=6.0).text("序号字高 mm"));
                            ui.add(egui::Slider::new(&mut style.balloon_leader_mm, 3.0..=30.0).text("引线长度 mm"));
                            ui.separator();
                            ui.label(egui::RichText::new("【BOM 表】").weak().small());
                            ui.checkbox(&mut style.bom_enabled, "启用 BOM 明细表");
                            egui::ComboBox::from_id_salt("bom_corner").selected_text(format!("{}角", style.bom_corner.label())).show_ui(ui, |ui| {
                                for corner in drawing_sheet::BomCorner::ALL { ui.selectable_value(&mut style.bom_corner, corner, format!("{}角", corner.label())); }
                            });
                            ui.add(egui::Slider::new(&mut style.bom_row_height_mm, 5.0..=12.0).text("行高 mm"));
                            ui.add(egui::Slider::new(&mut style.bom_text_mm, 2.0..=5.0).text("表字高 mm"));
                            ui.label(egui::RichText::new("明细行（每行：名称,数量,材料,备注；留空自动一行）").weak().small());
                            ui.add(egui::TextEdit::multiline(&mut style.bom_rows).desired_rows(3).desired_width(f32::INFINITY).hint_text("法兰,1,45 钢,锻件"));
                            ui.separator();
                            ui.label(egui::RichText::new("【公差】一般公差注记（如 GB/T 1804-m）").weak().small());
                            ui.text_edit_singleline(&mut style.general_tolerance);
                            ui.label(egui::RichText::new("【配合】配合注记（如 GB/T 1800.2）").weak().small());
                            ui.text_edit_singleline(&mut style.fit_note);
                            ui.separator();
                            ui.label(egui::RichText::new("【粗糙度】其余表面（标题栏上方标注）").weak().small());
                            ui.checkbox(&mut style.roughness_enabled, "启用其余表面粗糙度");
                            ui.add(egui::Slider::new(&mut style.roughness_ra, 0.05..=50.0).logarithmic(true).text("Ra µm"));
                            ui.checkbox(&mut style.roughness_remove_material, "去除材料（否则为不去除材料）");
                        });
                        egui::CollapsingHeader::new("尺寸方案").default_open(false).show(right, |ui| {
                            ui.label(egui::RichText::new("附加线性尺寸方案（基于已验证的孔中心与视图范围）").weak().small());
                            for (value, label) in [("auto", "自动：仅原版 PMI"), ("baseline", "基线尺寸：自最小边起算"), ("chain", "链式尺寸：相邻连续")] {
                                ui.radio_value(&mut self.drawing_options.dimension_scheme, value.to_string(), label);
                            }
                            ui.separator();
                            ui.label(egui::RichText::new("孔表（列出已验证孔的 X / Y / 直径）").weak().small());
                            for (value, label) in [("auto", "自动（孔数 > 12 时生成）"), ("always", "始终生成"), ("off", "关闭")] {
                                ui.radio_value(&mut self.drawing_options.hole_table, value.to_string(), label);
                            }
                        });
                        egui::CollapsingHeader::new("制图预设与 Spec").default_open(false).show(right, |ui| {
                            ui.label(egui::RichText::new("仅预置线宽、字高与投影法；标准符合性需另行核验").weak().small());
                            ui.horizontal(|ui| {
                                if ui.button("GB/T 风格").clicked() { apply_drawing_preset(&mut self.drawing_options, 0); }
                                if ui.button("ISO 风格").clicked() { apply_drawing_preset(&mut self.drawing_options, 1); }
                                if ui.button("ASME 风格").clicked() { apply_drawing_preset(&mut self.drawing_options, 2); }
                            });
                            ui.horizontal(|ui| {
                                ui.radio_value(&mut self.drawing_options.first_angle, true, "第一角法");
                                ui.radio_value(&mut self.drawing_options.first_angle, false, "第三角法");
                            });
                            ui.checkbox(&mut self.drawing_options.allow_reference_backend, "允许 OCCT 备用结果导出");
                            ui.separator();
                            ui.label(egui::RichText::new("Spec 配置（JSON：图幅/比例/标题栏/公差/视图省略/尺寸方案/标注样式）").weak().small());
                            ui.horizontal(|ui| {
                                if ui.button("载入 Spec JSON…").clicked() {
                                    if let Some(path) = rfd::FileDialog::new().add_filter("Drafton Spec", &["json"]).pick_file() {
                                        self.status = match drawing_spec::DrawingSpec::load(&path) {
                                            Ok(spec) => {
                                                spec.apply(&mut self.drawing_options);
                                                format!("已载入 Spec：{}（{}）", path.display(), if spec.name.is_empty() { "未命名" } else { spec.name.as_str() })
                                            }
                                            Err(error) => error,
                                        };
                                    }
                                }
                                if ui.button("导出当前设置为 Spec…").clicked() {
                                    if let Some(path) = rfd::FileDialog::new().add_filter("Drafton Spec", &["json"]).set_file_name("drafton.spec.json").save_file() {
                                        self.status = match drawing_spec::DrawingSpec::default().save(&self.drawing_options, &path) {
                                            Ok(()) => format!("已导出 Spec：{}", path.display()),
                                            Err(error) => error,
                                        };
                                    }
                                }
                            });
                        });
                    });
                });
            });
        self.show_drawing_style = open;
    }

    fn draw_feature_recognition_details(&mut self, ui: &mut egui::Ui) {
        let mut selected_result = None;
        let mut selected_related_result = None;
        let mut selected_topology_feature = None;
        let mut selected_projection_source = None;
        let mut clear_highlights = false;
        let mut inventory_export_status = None;
        egui::CollapsingHeader::new("B-Rep 特征识别")
            .default_open(true)
            .show(ui, |ui| {
                ui.label(egui::RichText::new("仅识别精确 B-Rep（CAD-IR BRep/Hybrid、STEP）；Mesh-only / Faceted-only 几何跳过；加工参数统一为 mm。").weak().small());
                ui.horizontal(|ui| {
                    if self.feature_running {
                        ui.spinner();
                    }
                    ui.label(&self.feature_status);
                    if ui.small_button("清除高亮").clicked() {
                        clear_highlights = true;
                    }
                });
                if !self.feature_results.is_empty() || !self.geometry_topology_results.is_empty() {
                    let global_count = self.feature_results.len();
                    let global_models = self.feature_results.iter()
                        .map(|item| item.model_index).collect::<std::collections::HashSet<_>>().len();
                    ui.label(format!("加工特征：{global_count} 项 / {global_models} 个构件；几何拓扑分析：{} 个 B-Rep 构件", self.geometry_topology_results.len()));
                    ui.horizontal_wrapped(|ui| {
                        for category in FeatureCategory::ALL {
                            let (components, features) = if category == FeatureCategory::GeometryTopology {
                                (self.geometry_topology_results.len(), 0)
                            } else {
                                let matching: Vec<_> = self.feature_results.iter()
                                    .filter(|item| item.feature.category == category).collect();
                                let components = matching.iter().map(|item| item.model_index)
                                    .collect::<std::collections::HashSet<_>>().len();
                                (components, matching.len())
                            };
                            if components > 0 {
                                let label = if category == FeatureCategory::GeometryTopology {
                                    format!("{} {}件", category.label(), components)
                                } else {
                                    format!("{} {}件/{}项", category.label(), components, features)
                                };
                                ui.label(egui::RichText::new(label).small());
                            }
                        }
                    });
                    if let Some(selected_model) = self.selected_model {
                        let topology_items: Vec<_> = self.geometry_topology_results.iter().enumerate()
                            .filter(|(_, item)| item.model_index == selected_model)
                            .collect();
                        if topology_items.is_empty() {
                            ui.label(egui::RichText::new("当前构件没有可用的精确 B-Rep 拓扑；Mesh-only 几何已跳过。").weak());
                        }
                        for (topology_index, topology) in topology_items {
                            egui::CollapsingHeader::new(format!(
                                "几何与拓扑特征 · Geometry {}",
                                topology.geometry_id.map_or_else(|| "STEP".into(), |id| id.0.to_string())
                            )).default_open(true).show(ui, |ui| {
                                draw_geometry_topology_summary(
                                    ui,
                                    &topology.summary,
                                    topology.candidate_count,
                                    topology.rejected_candidate_count,
                                    topology.recognizer_failure_count,
                                );
                                if let Some(graph)=&topology.aag{
                                    let source=match graph.source(){
                                        brep_aag::DihedralSource::Occt=>"OCCT 原生",
                                        brep_aag::DihedralSource::Legacy=>"Haecceity",
                                        brep_aag::DihedralSource::Unclassified=>"未分类",
                                    };
                                    ui.label(format!("共享 AAG：{} 个节点 / {} 条面间连接；二面角来源：{}",graph.nodes().len(),graph.pairs().len(),source));
                                }
                                ui.label("识别来源：Haecceity / Quiddity 原版；未由原版报告的关系不推断。");
                                if let Some(inventory) = &topology.step_feature_inventory {
                                    ui.collapsing("STEP 原版特征清单", |ui| {
                                        let count = |key: &str| inventory.get(key).and_then(serde_json::Value::as_array).map_or(0, |rows| rows.len());
                                        ui.label(format!("原版记录 {} 项 · 面归属 {} 项 · 同规格孔集合 {} 组", count("features"), count("face_accounting"), count("hole_sets")));
                                        if let Some(families) = inventory["family_counts"].as_object() {
                                            for (family, counts) in families {
                                                ui.label(format!("{}：已验证 {} / 未证实 {} / 拒绝 {}", legacy_quiddity::family_label(family), counts["verified"], counts["unproved"], counts["refused"]));
                                            }
                                        }
                                        if ui.button("导出 STEP 特征清单 JSON").clicked() {
                                            let name = format!("STEP-geometry-{}.json", topology.geometry_id.map_or(0, |id| id.0));
                                            if let Some(path) = rfd::FileDialog::new().add_filter("JSON", &["json"]).set_file_name(name).save_file() {
                                                let result = serde_json::to_vec_pretty(inventory.as_ref()).map_err(|error| error.to_string())
                                                    .and_then(|bytes| std::fs::write(&path, bytes).map_err(|error| error.to_string()));
                                                inventory_export_status = Some(match result {
                                                    Ok(()) => format!("STEP 原版特征清单已导出：{}", path.display()),
                                                    Err(error) => format!("STEP 特征清单导出失败：{error}"),
                                                });
                                            }
                                        }
                                    });
                                }
                                if !topology.projection_views.is_empty() {
                                    ui.separator();
                                    ui.collapsing(format!("HLR · Drawing Engine · {} 个视图", topology.projection_views.len()), |ui| {
                                        for projection in topology.projection_views.iter() {
                                            let edge_count = projection.curves.iter()
                                                .filter(|curve| matches!(curve.source, ProjectionSource::Edge(_))).count();
                                            let face_count = projection.curves.len() - edge_count;
                                            let visible_count = projection.curves.iter().filter(|curve| curve.visible).count();
                                            let outline_count = projection.drawing.curves.iter()
                                                .filter(|curve| curve.line_class == DrawingLineClass::VisibleOutline).count();
                                            let sharp_count = projection.drawing.curves.iter()
                                                .filter(|curve| curve.line_class == DrawingLineClass::VisibleSharp).count();
                                            let smooth_count = projection.drawing.curves.iter()
                                                .filter(|curve| curve.line_class == DrawingLineClass::VisibleSmooth).count();
                                            let hidden_count = projection.drawing.curves.iter()
                                                .filter(|curve| curve.line_class.is_hidden()).count();
                                            ui.collapsing(format!(
                                                "{}：{} 条原始曲线 / {} 条出图曲线（{} Edge / {} Face，{} 可见 / {} 隐藏）",
                                                projection.view.label(),
                                                projection.curves.len(),
                                                projection.drawing.curves.len(),
                                                edge_count,
                                                face_count,
                                                visible_count,
                                                projection.curves.len() - visible_count,
                                            ), |ui| {
                                                draw_projection_preview(ui, projection);
                                                let native=projection.drawing.diagnostics.messages.iter().any(|s|s.starts_with("HLR backend: Haecceity;"));
                                                let details=if native{
                                                    format!("原版轮廓 {} · 锐边 {} · 光顺 {} · 隐藏 {} · 精确区间 {}/{}",
                                                        outline_count,sharp_count,smooth_count,hidden_count,
                                                        projection.curves.iter().filter(|c|c.exact.is_some()).count(),projection.curves.len())
                                                }else{
                                                    format!("轮廓 {} · 锐边 {} · 光顺 {} · 隐藏 {} · 备用闭环 {} · 开放链 {} · 分叉节点 {} · 去重 {} · 退化清除 {} · 端点对齐 {}",
                                                        outline_count,sharp_count,smooth_count,hidden_count,
                                                        projection.drawing.diagnostics.closed_loops,projection.drawing.diagnostics.open_chains,
                                                        projection.drawing.diagnostics.branched_nodes,projection.drawing.diagnostics.removed_duplicates,
                                                        projection.drawing.diagnostics.removed_degenerate,projection.drawing.diagnostics.snapped_endpoints)
                                                };
                                                ui.label(egui::RichText::new(details).small().weak());
                                                for message in &projection.drawing.diagnostics.messages {
                                                    ui.label(egui::RichText::new(message).small().color(Color32::from_rgb(180, 120, 30)));
                                                }
                                                ui.label(egui::RichText::new("曲线保留 HLR 原始来源 TopologyId；点击来源可反向定位 3D 实体。").small().weak());
                                                for curve in projection.curves.iter().take(12) {
                                                    let (kind, id) = match curve.source {
                                                        ProjectionSource::Edge(id) => ("Edge", id),
                                                        ProjectionSource::Face(id) => ("Face", id),
                                                    };
                                                    if ui.small_button(format!(
                                                        "{} #{} · {} · {} 点 · 段 {}",
                                                        kind,
                                                        id.0,
                                                        if curve.visible { "可见" } else { "隐藏" },
                                                        curve.points.len(),
                                                        curve.segment_index + 1,
                                                    )).clicked() {
                                                        selected_projection_source = Some((topology_index, curve.source));
                                                    }
                                                }
                                                if !projection.annotations.is_empty() {
                                                    ui.separator();
                                                    ui.label(egui::RichText::new(format!("自动标注候选：{} 项", projection.annotations.len())).small().strong());
                                                    for annotation in projection.annotations.iter().take(12) {
                                                        let sources = std::iter::once(annotation.source)
                                                            .chain(annotation.related_sources.iter().copied())
                                                            .collect::<Vec<_>>();
                                                        ui.horizontal_wrapped(|ui| {
                                                            ui.label(format!(
                                                                "{} · {} · ({:.2}, {:.2}) mm",
                                                                annotation.kind.label(),
                                                                if annotation.text.is_empty() { "中心线" } else { annotation.text.as_str() },
                                                                annotation.anchor[0],
                                                                annotation.anchor[1],
                                                            ));
                                                            for source in sources {
                                                                let source_label = match source {
                                                                    ProjectionSource::Edge(id) => format!("Edge #{}", id.0),
                                                                    ProjectionSource::Face(id) => format!("Face #{}", id.0),
                                                                };
                                                                if ui.small_button(format!("定位 {source_label}")).clicked() {
                                                                    selected_projection_source = Some((topology_index, source));
                                                                }
                                                            }
                                                        });
                                                    }
                                                }
                                                if projection.curves.len() > 12 {
                                                    ui.label(egui::RichText::new(format!("另有 {} 条来源曲线未展开。", projection.curves.len() - 12)).small().weak());
                                                }
                                            });
                                        }
                                    });
                                }
                                if !topology.topo_features.is_empty() {
                                    ui.separator();
                                    ui.label(egui::RichText::new(format!("可溯源拓扑与几何关系：{} 项（点击条目精确定位）", topology.topo_features.len())).strong());
                                    for group in [
                                        "顶点与连接", "拓扑结构", "曲面类型", "曲线类型", "边界与轮廓",
                                        "面邻接与二面角", "几何关系", "过渡特征",
                                    ] {
                                        let items: Vec<_> = topology.topo_features.iter().enumerate()
                                            .filter(|(_, feature)| feature.kind.group() == group)
                                            .collect();
                                        if items.is_empty() { continue; }
                                        ui.collapsing(format!("{}（{}）", group, items.len()), |ui| {
                                            for (feature_index, feature) in items {
                                                let related = if feature.related_entity_ids.is_empty() {
                                                    String::new()
                                                } else {
                                                    format!(" ↔ {}", feature.related_entity_ids.iter()
                                                        .map(|id| id.0.to_string()).collect::<Vec<_>>().join(","))
                                                };
                                                let label = format!(
                                                    "{}  {} #{}{}",
                                                    feature.kind.label(), feature.entity_kind,
                                                    feature.entity_id.0, related,
                                                );
                                                if ui.selectable_label(
                                                    self.selected_topology_entity.as_ref().is_some_and(|(selected_index, selected_id, selected_kind)| {
                                                        *selected_index == topology_index
                                                            && *selected_id == feature.entity_id
                                                            && selected_kind.as_str() == feature.entity_kind
                                                    }),
                                                    label,
                                                ).clicked() {
                                                    selected_topology_feature = Some((topology_index, feature_index));
                                                }
                                                ui.label(egui::RichText::new(&feature.detail).small().weak());
                                            }
                                        });
                                    }
                                } else {
                                    ui.label(egui::RichText::new("当前输入路径尚未提供可溯源的 CAD-IR 拓扑实体明细。").weak().small());
                                }
                                if !topology.supporting_evidence.is_empty() {
                                    ui.separator();
                                    let legacy_count = topology.supporting_evidence.len();
                                    ui.collapsing(
                                        format!("Quiddity 辅助证据（不计入加工特征）：{} 项", legacy_count),
                                        |ui| {
                                            for evidence in topology.supporting_evidence.iter().take(32) {
                                                ui.horizontal_wrapped(|ui| {
                                                    ui.label(format!(
                                                        "{} #{}",
                                                        legacy_quiddity::family_label(&evidence.family),
                                                        evidence.family_record_index + 1,
                                                    ));
                                                    for face in evidence.defining_faces.iter().take(8) {
                                                        if ui.small_button(format!("Face #{}", face.0)).clicked() {
                                                            selected_projection_source = Some((
                                                                topology_index,
                                                                ProjectionSource::Face(*face),
                                                            ));
                                                        }
                                                    }
                                                    if evidence.defining_faces.is_empty() {
                                                        ui.label(format!(
                                                            "定义面索引：{}",
                                                            evidence.defining_face_indices.iter().take(8)
                                                                .map(|index| index.to_string()).collect::<Vec<_>>().join(", "),
                                                        ));
                                                    }
                                                });
                                                if !evidence.host_faces.is_empty() {
                                                    ui.label(egui::RichText::new(format!(
                                                        "宿主面：{}",
                                                        evidence.host_faces.iter().take(8)
                                                            .map(|face| face.0.to_string()).collect::<Vec<_>>().join(", "),
                                                    )).small().weak());
                                                }
                                            }
                                            if legacy_count > 32 {
                                                ui.label(egui::RichText::new(format!(
                                                    "另有 {} 项辅助证据未展开。",
                                                    legacy_count - 32,
                                                )).small().weak());
                                            }
                                        },
                                    );
                                }
                            });
                        }
                    }
                    if self.feature_results.is_empty() {
                        ui.label(egui::RichText::new("几何/拓扑分析已完成；没有发现通过证据验证的加工特征。").weak());
                    }
                    ui.separator();

                    let selected_model = self.selected_model;
                    for category in FeatureCategory::ALL {
                        let indices: Vec<usize> = self.feature_results.iter().enumerate()
                            .filter(|(_, item)| {
                                item.feature.category == category
                                    && selected_model.map_or(true, |model| item.model_index == model)
                            })
                            .map(|(index, _)| index)
                            .collect();
                        if indices.is_empty() {
                            continue;
                        }
                        egui::CollapsingHeader::new(format!("{} ({})", category.label(), indices.len()))
                            .default_open(self.active_feature_category == Some(category))
                            .show(ui, |ui| {
                                for index in indices {
                                    let item = &self.feature_results[index];
                                    let model_name = self.models.get(item.model_index)
                                        .map(|model| model.name.as_str()).unwrap_or("未知构件");
                                    let face_count = item.feature.defining_face_indices.len()
                                        .max(item.feature.constituent_face_indices.len())
                                        .max(item.feature.defining_faces.len())
                                        .max(item.feature.constituent_faces.len());
                                    let label = format!(
                                        "{} · {} · {} 面",
                                        legacy_quiddity::family_label(&item.feature.family),
                                        model_name,
                                        face_count,
                                    );
                                    if ui.selectable_label(
                                        self.selected_feature_result == Some(index),
                                        label,
                                    ).clicked() {
                                        selected_result = Some(index);
                                    }
                                    let face_refs = if !item.feature.defining_faces.is_empty() {
                                        item.feature.defining_faces.iter().take(8)
                                            .map(|face| face.0.to_string()).collect::<Vec<_>>()
                                    } else {
                                        item.feature.defining_face_indices.iter().take(8)
                                            .map(|face| face.to_string()).collect::<Vec<_>>()
                                    };
                                    if !face_refs.is_empty() {
                                        ui.label(egui::RichText::new(format!("定义面引用：{}", face_refs.join(", "))).small().weak());
                                    }
                                    if !item.feature.defining_edges.is_empty() {
                                        let refs = item.feature.defining_edges.iter().take(8)
                                            .map(|edge| edge.0.to_string()).collect::<Vec<_>>();
                                        ui.label(egui::RichText::new(format!("识别器定义边：{}", refs.join(", "))).small().weak());
                                    }
                                    ui.label(egui::RichText::new(format!(
                                        "识别证据：Quiddity {} · {}[{}] · 局部公差 {:.4} mm",
                                        item.feature.native_recognition_id.as_ref().map(|id|format!("recognition/6 {id}")).unwrap_or_else(|| format!("evidence/1 #{}",item.feature.evidence_index)),
                                        item.feature.family,
                                        item.feature.family_record_index,
                                        item.feature.geometry_tolerance_mm,
                                    )).small().weak());
                                    if !item.feature.host_faces.is_empty() {
                                        let refs = item.feature.host_faces.iter().take(8)
                                            .map(|face| face.0.to_string()).collect::<Vec<_>>();
                                        ui.label(egui::RichText::new(format!(
                                            "宿主/支撑面（上下文，不计入特征本体）：{}",
                                            refs.join(", "),
                                        )).small().weak());
                                    }
                                    if !item.feature.instance_face_groups.is_empty() {
                                        ui.label(egui::RichText::new(format!(
                                            "重复实例面组：{} 组",
                                            item.feature.instance_face_groups.len(),
                                        )).small().strong());
                                        for (group_index, group) in item.feature.instance_face_groups.iter().take(6).enumerate() {
                                            let refs = group.iter().take(6)
                                                .map(|face| face.0.to_string()).collect::<Vec<_>>();
                                            ui.label(egui::RichText::new(format!(
                                                "实例 {}（{}）：{} Face · {}",
                                                group_index + 1,
                                                item.feature.native_recognition_member_ids.get(group_index).map(String::as_str).unwrap_or("evidence/1"),
                                                group.len(),
                                                refs.join(", "),
                                            )).small().weak());
                                        }
                                    }
                                    if !item.feature.boundary_chains.is_empty() {
                                        ui.label(egui::RichText::new(format!("过渡边界链：{} 条", item.feature.boundary_chains.len())).small().strong());
                                        for (chain_index, chain) in item.feature.boundary_chains.iter().take(4).enumerate() {
                                            ui.label(egui::RichText::new(format!(
                                                "链 {}：{} 条 Edge · {} · {} · 未判定连接 {}",
                                                chain_index + 1,
                                                chain.edge_ids.len(),
                                                if chain.closed { "闭合" } else { "开放/未闭合" },
                                                chain.continuity.label(),
                                                chain.unknown_junction_count,
                                            )).small().weak());
                                        }
                                    }
                                    for relation in &item.feature.relations {
                                        ui.label(egui::RichText::new(format!(
                                            "{}：{} 个关联特征；{}",
                                            relation.kind.label(),
                                            relation.related_feature_indices.len(),
                                            relation.detail,
                                        )).small().weak());
                                        ui.horizontal_wrapped(|ui| {
                                            for related_index in relation.related_feature_indices.iter().take(8) {
                                                let Some(related) = self.feature_results.get(*related_index) else { continue };
                                                if related.model_index != item.model_index || related.geometry_id != item.geometry_id { continue; }
                                                let related_label = legacy_quiddity::family_label(&related.feature.family);
                                                if ui.small_button(format!("定位 {}", related_label)).clicked() {
                                                    selected_related_result = related.identity();
                                                }
                                            }
                                        });
                                    }
                                    let summary = feature_parameter_summary(&item.feature.parameters);
                                    if !summary.is_empty() {
                                        ui.label(egui::RichText::new(summary).small().weak());
                                    }
                                }
                            });
                    }
                    if selected_model.is_some() && !self.feature_results.iter()
                        .any(|item| Some(item.model_index) == selected_model)
                    {
                        ui.label(egui::RichText::new("当前构件没有识别到已验证的加工特征。").weak());
                    }
                } else if !self.feature_running && self.geometry_topology_results.is_empty() {
                    ui.label(egui::RichText::new("尚无识别结果。请在“特征识别”工具栏中启动识别。").weak());
                } else if self.feature_results.is_empty() && !self.feature_running {
                    ui.label(egui::RichText::new("几何/拓扑分析已完成，但没有发现通过证据验证的加工特征。").weak());
                }

                if !self.feature_diagnostics.is_empty() {
                    egui::CollapsingHeader::new(format!("识别诊断（{}）", self.feature_diagnostics.len()))
                        .default_open(false)
                        .show(ui, |ui| {
                            for diagnostic in self.feature_diagnostics.iter().take(40) {
                                ui.label(egui::RichText::new(diagnostic).small().weak());
                            }
                            if self.feature_diagnostics.len() > 40 {
                                ui.label(format!("其余 {} 条诊断未展开。", self.feature_diagnostics.len() - 40));
                            }
                        });
                }
            });
        if let Some(status) = inventory_export_status {
            self.status = status;
        }
        if clear_highlights {
            self.clear_feature_highlights();
        }
        if let Some(index) = selected_result {
            self.select_feature_result(index);
        }
        if let Some(identity) = selected_related_result {
            if let Some(index) = unique_feature_identity_index(&self.feature_results, &identity) {
                self.select_feature_result(index);
            } else {
                self.status = "关联特征缺少唯一证据身份，拒绝自动定位".into();
            }
        }
        if let Some((topology_index, feature_index)) = selected_topology_feature {
            self.select_topology_feature(topology_index, feature_index);
        }
        if let Some((topology_index, source)) = selected_projection_source {
            self.select_projection_source(topology_index, source);
        }
    }

    /// Apply one loader message; returns true when the load is finished
    /// (completed, failed, or consumed as an IR scene).
    fn apply_step_load_message(&mut self, message: StepLoadMessage, ctx: &egui::Context) -> bool {
        match message {
            StepLoadMessage::Progress { phase, done, total, elapsed } => {
                let label = if total == 0 {
                    phase
                } else {
                    format!("{phase} {done}/{total}")
                };
                self.status = format!("{label}（已用 {:.1}s）", elapsed.as_secs_f32());
                self.loading_progress = Some(label);
                false
            }
            StepLoadMessage::Metadata { metrics, step_parse } => {
                self.reset_feature_recognition();
                let count = metrics.len();
                self.section_box = None;
                self.explode = 0.0;
                self.models = metrics.into_iter().map(|metrics| ModelItem {
                    hierarchy: metrics.hierarchy,
                    hierarchy_keys: metrics.hierarchy_keys,
                    name: metrics.name,
                    solid: None,
                    visible: true,
                    suppressed: false,
                    bounds: metrics.bounds,
                    volume: metrics.volume,
                    area: metrics.area,
                }).collect();
                self.model_tree_cache = None;
                self.meshes.clear();
                self.model_vertex_cache.clear();
                self.face_details_by_model = Vec::new();
                self.source_brep = None;
                self.ir_document = None;
                self.ir_model_refs.clear();
                self.ir_model_solids.clear();
                self.ir_solids_by_geometry.clear();
                self.ir_exact_geometries.clear();
                self.dirty_models.clear();
                self.gpu_dirty_models.clear();
                self.total_triangles = 0;
                self.visible_triangles = 0;
                self.visible_model_count = count;
                self.selected_model = Some(0);
                self.selected_face = None;
                self.selected_edge = None;
                self.current_file = self.loading_path.clone();
                self.fit_all();
                self.status = format!("STEP 已解析，正在逐批生成网格：0 / {count}");
                self.log(format!("STEP 解析完成：{count} 个实体，用时 {:.2}s；开始渐进式显示", step_parse.as_secs_f32()));
                false
            }
            StepLoadMessage::MeshBatch { meshes, model_vertices } => {
                let first_batch = self.meshes.is_empty();
                let first_batch_elapsed = first_batch.then(|| {
                    self.loading_started.map(|started| started.elapsed())
                        .unwrap_or_default()
                });
                let batch_count = meshes.len();
                let triangles: usize = meshes.iter().map(|mesh| mesh.indices.len() / 3).sum();
                self.meshes.extend(meshes);
                self.model_vertex_cache.extend(model_vertices);
                let first_index = self.meshes.len() - batch_count;
                self.dirty_models.extend((first_index..first_index + batch_count).map(|index| self.explode > 0.0 || self.display_mode == DisplayMode::FreeShaded || self.tree_highlight_models.contains(&index)));
                self.gpu_dirty_models.extend(std::iter::repeat_n(true, batch_count));
                self.total_triangles += triangles;
                self.visible_triangles += triangles;
                self.geometry_dirty = true;
                self.render_dirty = true;
                self.status = format!(
                    "渐进式加载：已显示 {} / {} 个实体（{} 个三角形）",
                    self.meshes.len(), self.models.len(), self.total_triangles
                );
                if let Some(elapsed) = first_batch_elapsed {
                    self.log(format!(
                        "首批几何已就绪：{} 个实体、{} 个三角形，等待 {:.2}s",
                        batch_count, triangles, elapsed.as_secs_f32()
                    ));
                }
                ctx.request_repaint();
                false
            }
            StepLoadMessage::FaceDetails { details, volume_area } => {
                self.face_details_by_model = details;
                for (model, (volume, area)) in self.models.iter_mut().zip(volume_area) {
                    model.volume = volume;
                    model.area = area;
                }
                false
            }
            StepLoadMessage::Completed { solids, brep, brep_serialize, mesh_and_staging, elapsed } => {
                for (model, solid) in self.models.iter_mut().zip(solids) { model.solid = Some(solid); }
                self.source_brep = Some(Arc::new(brep));
                let path = self.loading_path.take();
                self.loading_started = None;
                self.loading_last_activity = None;
                self.loading_progress = None;
                self.pending_load = None;
                self.status = format!("模型载入完成：{} 个实体", self.models.len());
                self.log(format!(
                    "STEP 渐进加载完成：{} 个实体 | 网格+顶点 {:.2}s | BREP 序列化 {:.2}s（首屏后执行） | 后台总计 {:.2}s | {}",
                    self.models.len(),
                    mesh_and_staging.as_secs_f32(),
                    brep_serialize.as_secs_f32(),
                    elapsed.as_secs_f32(),
                    path.as_ref().map_or_else(|| "未知文件".into(), |p| p.display().to_string())
                ));
                true
            }
            StepLoadMessage::Imported { document, scene, elapsed } => {
                // One malformed payload must not take the whole window
                // down: run the scene application under catch_unwind,
                // report the failure and keep the previous model state.
                let applied = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    self.apply_interchange_import(document, scene, elapsed, ctx);
                }));
                self.loading_last_activity = None;
                self.loading_progress = None;
                if applied.is_err() {
                    self.pending_load = None;
                    self.loading_path = None;
                    self.loading_started = None;
                    self.status = "导入处理时发生内部错误（panic），已保留当前模型；详情见运行日志与 drafton-panic.log".into();
                    self.log(self.status.clone());
                    ctx.request_repaint();
                }
                true
            }
            StepLoadMessage::Failed(error) => {
                self.loading_path = None;
                self.loading_started = None;
                self.loading_last_activity = None;
                self.loading_progress = None;
                self.pending_load = None;
                self.status = error.clone();
                self.log(error);
                true
            }
        }
    }

    fn poll_step_load(&mut self, ctx: &egui::Context) {
        let Some(receiver) = self.pending_load.take() else { return };
        let mut finished = false;
        let mut processed = 0usize;
        let frame_started = Instant::now();
        loop {
            match receiver.try_recv() {
                Ok(message) => {
                    self.loading_last_activity = Some(Instant::now());
                    processed += 1;
                    if self.apply_step_load_message(message, ctx) {
                        finished = true;
                        break;
                    }
                    // Bound work per frame so a burst of batches/progress
                    // messages cannot stall painting.
                    if processed >= 64 || frame_started.elapsed() > Duration::from_millis(10) {
                        break;
                    }
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.pending_load = None;
                    self.loading_path = None;
                    self.loading_started = None;
                    self.loading_last_activity = None;
                    self.loading_progress = None;
                    self.status = "模型加载线程异常退出".into();
                    self.log(self.status.clone());
                    finished = true;
                    break;
                }
            }
        }
        if finished {
            return;
        }
        self.pending_load = Some(receiver);
        if let Some(started) = self.loading_started {
            let elapsed = started.elapsed();
            // Timeout is measured from the last message, not from the start:
            // a large STEP/XDE parse or a long tessellation wave may take
            // minutes while the worker is still making progress.
            let is_interchange = self.loading_path.as_ref()
                .is_some_and(|path| Self::is_interchange_path(path));
            let timeout = if is_interchange {
                Duration::from_secs(3600)
            } else {
                Duration::from_secs(600)
            };
            let idle = self.loading_last_activity.map(|at| at.elapsed()).unwrap_or(elapsed);
            if idle > timeout {
                self.pending_load = None;
                self.loading_path = None;
                self.loading_started = None;
                self.loading_last_activity = None;
                self.loading_progress = None;
                self.status = format!(
                    "后台加载超过 {} 秒无任何进度消息，已释放加载状态；可重新打开模型",
                    timeout.as_secs()
                );
                self.log(self.status.clone());
            } else if processed == 0 {
                self.status = match &self.loading_progress {
                    Some(label) => format!("{label}（已用 {:.1}s）", elapsed.as_secs_f32()),
                    None => format!("后台渐进加载中… {:.1}s", elapsed.as_secs_f32()),
                };
            }
        }
        let delay = if processed > 0 { Duration::from_millis(16) } else { Duration::from_millis(50) };
        ctx.request_repaint_after(delay);
    }

    /// Run a bounded, on-demand clash pass on a background thread using the
    /// selected NwcIO-compatible test type (Hard / Clearance / Duplicates /
    /// Conservative) and the configured rules. Results arrive via `poll_clash_job`;
    /// 停止 cancels the job so results are never applied.

    /// Apply finished background clash results; keep the UI responsive meanwhile.

    /// 停止: cancel the running clash job; results are discarded on arrival.

    /// Capture the current selection into clash test side A or B (A 选择 / B 选择).

    /// Build the standard discipline matrix without executing it (生成标准矩阵).

    /// Execute the stored matrix (执行) with the current views and metadata.

    /// Clear the stored matrix and groups (清空).

    /// Proximity / primary-element grouping over the enabled matrix results.

    /// Group enabled matrix results by the layer metadata of their A-side element.

    /// AABB query against a freshly built spatial index (盒查询).

    /// Spatial index statistics (索引统计).

    /// Every ray hit from the current camera (射线全部).

    /// Link TimeLiner tasks to imported geometry by name/hierarchy (自动关联).

    /// Clear every TimeLiner task attachment (清空关联).


    /// Own diff options built from the task panel parameters.

    /// Log a one-line summary of the stored diff report (差异摘要).

    /// Export the currently selected clash pair as a focused BCF viewpoint.
    /// Component GUIDs are intentionally omitted until importers provide stable identities.













    /// Export the baseline/revision difference report, mirroring NwcIO Compatibility's
    /// NwcDiffReport.SaveJson / SaveBcf. Uses the property/transform-aware diff so the
    /// exported report carries geometry, transform and property changes.



    fn save_step(&mut self) {
        if let Some(path) = self.current_file.clone() {
            self.write_step(path);
        } else {
            self.save_step_as();
        }
    }

    fn save_step_as(&mut self) {
        if self.models.is_empty() {
            self.status = "没有可保存的模型".into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("STEP 模型", &["step", "stp"])
            .set_file_name("model.step")
            .save_file()
        else {
            return;
        };
        self.write_step(path);
    }

    fn write_step(&mut self, path: PathBuf) {
        if self.pending_load.is_some() {
            self.status = "模型仍在加载，请等待加载完成后再保存".into();
            return;
        }
        if self.source_brep.is_none()
            && !self.models.is_empty()
            && self.models.iter().all(|model| model.solid.is_none())
        {
            self.status = "当前模型未完成内核几何恢复，不能保存；请重新打开原始 STEP 文件".into();
            return;
        }
        let source_brep = self.source_brep.clone();
        let ir_export = self.ir_document.is_some();
        let exact_geometries = self.ir_exact_geometries.iter()
            .filter_map(|exact| exact.viewport_model_index.map(|index| (index, exact)))
            .collect::<Vec<_>>();
        let geometry_solids = self.ir_solids_by_geometry.clone();
        let fallback_solids: Vec<Solid> = self.models.iter()
            .filter_map(|item| item.solid.as_ref().cloned())
            .collect();
        let result = File::create(&path)
            .map_err(|e| format!("无法创建文件：{e}"))
            .and_then(|mut file| {
                let restored = if let Some(brep) = source_brep {
                    let mut cursor = Cursor::new(brep.as_slice());
                    Solid::read_brep(&mut cursor)
                        .map_err(|e| format!("保存前恢复 BREP 失败：{e:?}"))?
                } else if ir_export {
                    let mut placed_solids = Vec::new();
                    for (_model_index, exact) in exact_geometries {
                        let Some(solids) = geometry_solids.get(&exact.geometry_id) else { continue };
                        for solid in solids {
                            placed_solids.push(place_ir_solid_for_step(solid, exact)?);
                        }
                    }
                    if placed_solids.is_empty() {
                        return Err("当前 IR 文档没有可导出的 OCCT 精确实体；不会用显示网格冒充 B-Rep。".into());
                    }
                    placed_solids
                } else {
                    fallback_solids
                };
                Solid::write_step(restored.iter(), &mut file, cadrum::Step::default())
                    .map_err(|e| format!("STEP 写入失败：{e:?}"))
            });
        match result {
            Ok(()) => {
                self.current_file = Some(path.clone());
                self.status = format!("保存成功：{}", path.display());
                self.log(self.status.clone());
            }
            Err(error) => {
                self.status = error.clone();
                self.log(error);
            }
        }
    }

    fn original_bounds(&self) -> Option<(DVec3, DVec3)> {
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for model in &self.models {
            min = min.min(model.bounds[0]);
            max = max.max(model.bounds[1]);
        }
        if min.is_finite() && max.is_finite() {
            Some((min, max))
        } else {
            None
        }
    }

    fn explosion_offset(&self, index: usize, bounds: Option<(DVec3,DVec3)>) -> DVec3 {
        if self.explode <= 0.0 { return DVec3::ZERO; }
        let Some((min,max)) = bounds else { return DVec3::ZERO; };
        let Some(part) = self.models.get(index) else { return DVec3::ZERO; };
        // At full explosion every part occupies its own non-overlapping cell.
        // The assembly diagonal bounds every individual part extent.
        let count = self.models.len().max(1);
        let side = (count as f64).cbrt().ceil() as usize;
        let layers = count.div_ceil(side * side);
        let pitch = (max-min).length().max(1.0) * 1.08;
        let cell = DVec3::new(
            (index % side) as f64 - (side-1) as f64 * 0.5,
            ((index / side) % side) as f64 - (side-1) as f64 * 0.5,
            (index / (side*side)) as f64 - (layers-1) as f64 * 0.5,
        );
        let original_center = (part.bounds[0]+part.bounds[1])*0.5;
        let target = (min+max)*0.5 + cell*pitch;
        (target-original_center)*self.explode
    }

    fn model_bounds(&self) -> Option<(DVec3,DVec3)> {
        let original = self.original_bounds();
        if self.explode <= 0.0 { return original; }
        let mut min = DVec3::splat(f64::INFINITY);
        let mut max = DVec3::splat(f64::NEG_INFINITY);
        for (index, part) in self.models.iter().enumerate().filter(|(_, p)| p.visible) {
            let offset = self.explosion_offset(index, original);
            min = min.min(part.bounds[0] + offset); max = max.max(part.bounds[1] + offset);
        }
        if min.is_finite() && max.is_finite() { Some((min,max)) } else { None }
    }

    fn fit_all(&mut self) {
        if let Some((min, max)) = self.model_bounds() {
            self.camera.target = (min + max) * 0.5;
            self.camera.distance = (max - min).length().max(1.0) * 2.6 / (self.last_aspect as f64).clamp(0.05, 1.0);
        } else {
            self.camera = Camera::default();
        }
        self.grid_dirty = true;
        self.geometry_dirty = true;
        self.render_dirty = true;
    }

    fn fit_selected(&mut self) {
        let Some(index) = self.selected_model else { return; };
        let Some(item) = self.models.get(index).filter(|item| item.visible) else { return; };
        let [min, max] = item.bounds;
        let offset = self.explosion_offset(index, self.original_bounds());
        let (min,max) = (min+offset,max+offset);
        self.camera.target = (min + max) * 0.5;
        self.camera.distance = (max - min).length().max(1.0) * 2.6;
        self.grid_dirty = true;
        self.geometry_dirty = true;
        self.render_dirty = true;
    }

    /// Center the camera on a reported clash cluster without implying that its
    /// contact-point bounds are a physical penetration volume.

    fn set_standard_view(&mut self, view: &str) {
        match view {
            "Top" => {
                self.camera.yaw = 0.0;
                self.camera.pitch = FRAC_PI_2 - 0.001;
            }
            "Bottom" => {
                self.camera.yaw = 0.0;
                self.camera.pitch = -FRAC_PI_2 + 0.001;
            }
            "Front" => {
                self.camera.yaw = FRAC_PI_2;
                self.camera.pitch = 0.0;
            }
            "Back" => {
                self.camera.yaw = -FRAC_PI_2;
                self.camera.pitch = 0.0;
            }
            "Left" => {
                self.camera.yaw = PI;
                self.camera.pitch = 0.0;
            }
            "Right" => {
                self.camera.yaw = 0.0;
                self.camera.pitch = 0.0;
            }
            _ => {
                self.camera.yaw = 0.78;
                self.camera.pitch = 0.55;
            }
        }
        self.render_dirty = true;
    }

    fn srgb_to_linear(value: f32) -> f32 {
        let v = value.clamp(0.0, 1.0);
        if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
    }

    fn make_vertex(point: DVec3, color: [f32; 4]) -> GpuVertex {
        GpuVertex {
            world_position: [point.x as f32, point.y as f32, point.z as f32, 1.0],
            color: [Self::srgb_to_linear(color[0]), Self::srgb_to_linear(color[1]), Self::srgb_to_linear(color[2]), color[3]],
            normal: [0.0; 4],
        }
    }

    fn make_surface_vertex(point: DVec3, color: [f32; 4], normal: DVec3) -> GpuVertex {
        GpuVertex {
            world_position: [point.x as f32, point.y as f32, point.z as f32, 1.0],
            color,
            normal: [normal.x as f32, normal.y as f32, normal.z as f32, 0.0],
        }
    }

    fn build_model_vertices(
        mesh: &Mesh,
        model_index: usize,
        selected_model: Option<usize>,
        selected_face: Option<u64>,
        highlighted_triangles: &std::collections::HashSet<usize>,
        selected_edge: Option<usize>,
        clash_triangles: &[usize],
        color_override: Option<[f32; 3]>,
        overlay_colors: Option<&std::collections::HashMap<usize, [f32; 3]>>,
        highlight_model: bool,
    ) -> (Vec<GpuVertex>, Vec<GpuVertex>) {
        let mut triangles = Vec::<GpuVertex>::with_capacity(mesh.indices.len());
        let mut lines = Vec::<GpuVertex>::with_capacity(mesh.edges.len().saturating_mul(2));
        // Smooth fallback normals within a known CAD face, never across
        // topological face boundaries. Unknown face IDs use a crease check.
        // Weld exactly coincident positions for render adjacency only. This
        // reconnects split mesh seams without merging nearby distinct features.
        let position_key = |p: DVec3| {
            let bits = |v: f64| if v == 0.0 { 0 } else { v.to_bits() };
            (bits(p.x), bits(p.y), bits(p.z))
        };
        let mut position_ids = std::collections::HashMap::new();
        let canonical: Vec<usize> = mesh.vertices.iter().enumerate().map(|(i, &p)| {
            if p.is_finite() { *position_ids.entry(position_key(p)).or_insert(i) } else { i }
        }).collect();
        let triangle_only_ids = mesh.edges.is_empty() && mesh.face_ids.len() == mesh.indices.len() / 3
            && mesh.face_ids.iter().enumerate().all(|(i, &id)| id == i as u64);
        let render_face = |triangle| {
            if triangle_only_ids { None } else { mesh.face_ids.get(triangle).copied().filter(|&id| id != 0) }
        };
        // Render adjacency does not alter CAD edge IDs or picking geometry.
        let mut silhouette_edges = std::collections::HashMap::<(usize, usize), (DVec3, DVec3, Option<u64>, Option<u64>, u32)>::new();
        let mut accumulated_normals = std::collections::HashMap::<(usize, Option<u64>), DVec3>::new();
        for (triangle, indices) in mesh.indices.chunks_exact(3).enumerate() {
            let [i0, i1, i2] = [indices[0], indices[1], indices[2]];
            if [i0, i1, i2].iter().any(|&i| i >= mesh.vertices.len()) {
                continue;
            }
            let weighted = (mesh.vertices[i1] - mesh.vertices[i0]).cross(mesh.vertices[i2] - mesh.vertices[i0]);
            if weighted.is_finite() && weighted.length_squared() > 0.0 {
                let face = render_face(triangle);
                let n = weighted.normalize_or_zero();
                for (a, b) in [(i0, i1), (i1, i2), (i2, i0)] {
                    let (a, b) = (canonical[a], canonical[b]);
                    if a == b { continue; }
                    let key = (a.min(b), a.max(b));
                    let entry = silhouette_edges.entry(key).or_insert((n, DVec3::ZERO, face, None, 0));
                    if entry.4 == 1 {
                        entry.1 = n;
                        entry.3 = face;
                    }
                    entry.4 += 1;
                }
                for index in [i0, i1, i2] {
                    *accumulated_normals.entry((canonical[index], face)).or_insert(DVec3::ZERO) += weighted;
                }
            }
        }
        for (triangle, indices) in mesh.indices.chunks_exact(3).enumerate() {
            let [i0, i1, i2] = [indices[0], indices[1], indices[2]];
            if [i0, i1, i2].iter().any(|&i| i >= mesh.vertices.len() || !mesh.vertices[i].is_finite()) {
                continue;
            }
            let face_id = mesh.face_ids.get(triangle).copied().unwrap_or(0);
            let face_key = render_face(triangle);
            let fallback_normal = (mesh.vertices[i1] - mesh.vertices[i0])
                .cross(mesh.vertices[i2] - mesh.vertices[i0])
                .normalize_or_zero();
            if !fallback_normal.is_finite() || fallback_normal.length_squared() == 0.0 {
                continue;
            }
            let mut color = mesh.colormap.get(&face_id)
                .map(|c| c.to_linear()).unwrap_or([0.78, 0.81, 0.86]);
            // Appearance Profiler override (muted: preserves shading, applies to all faces of the model).
            if let Some(tint) = color_override {
                color = tint.map(Self::srgb_to_linear);
            }
            // DFM overlay cloud map (thickness / draft / severity / undercut / tool access):
            // per-triangle sRGB colour computed by the DFM module from the analysis result.
            if let Some(overlay) = overlay_colors {
                if let Some(overlay_color) = overlay.get(&triangle) {
                    color = overlay_color.map(Self::srgb_to_linear);
                }
            }
            let highlighted = highlight_model || (selected_model == Some(model_index) && selected_face == Some(face_id))
                || highlighted_triangles.contains(&triangle);
            if highlighted {
                color = [1.0, 0.58, 0.12].map(Self::srgb_to_linear);
            }
            if clash_triangles.binary_search(&triangle).is_ok() {
                color = [1.0, 0.18, 0.72].map(Self::srgb_to_linear);
            }
            let normal_at = |index: usize| {
                let supplied = (mesh.normals.len() == mesh.vertices.len())
                    .then(|| mesh.normals.get(index).copied()).flatten()
                    .filter(|normal| normal.is_finite() && normal.length_squared() > 1.0e-12);
                let smooth = accumulated_normals.get(&(canonical[index], face_key)).copied()
                    .filter(|normal| normal.is_finite() && normal.length_squared() > 0.0)
                    .map(|normal| normal.normalize_or_zero())
                    .filter(|normal| face_key.is_some() || normal.dot(fallback_normal) >= 0.8660254);
                supplied.map(|normal| normal.normalize_or_zero())
                    .or(smooth).unwrap_or(fallback_normal)
            };
            for index in [i0, i1, i2] {
                let mut vertex = Self::make_surface_vertex(mesh.vertices[index], [color[0], color[1], color[2], 1.0], normal_at(index));
                vertex.normal[3] = if highlighted || clash_triangles.binary_search(&triangle).is_ok() { 1.0 } else { 0.0 };
                triangles.push(vertex);
            }
        }
        let mut authored_segments = std::collections::HashSet::new();
        let mut previous: Option<DVec3> = None;
        let mut edge_index = 0usize;
        for point in &mesh.edges {
            if !point.is_finite() {
                previous = None;
                continue;
            }
            if let Some(last) = previous {
                let edge_color = if selected_model == Some(model_index) && selected_edge == Some(edge_index) {
                    [1.0, 0.48, 0.08, 1.0]
                } else if highlight_model {
                    [1.0, 0.58, 0.12, 1.0]
                } else {
                    [0.12, 0.14, 0.18, 1.0]
                };
                if last != *point {
                    let mut va = Self::make_vertex(last, edge_color);
                    let mut vb = Self::make_vertex(*point, edge_color);
                    if let (Some(&a), Some(&b)) = (position_ids.get(&position_key(last)), position_ids.get(&position_key(*point))) {
                        let key = (a.min(b), a.max(b));
                        authored_segments.insert(key);
                        if let Some(&(na, nb, fa, fb, count)) = silhouette_edges.get(&key) {
                            let selected = selected_model == Some(model_index) && selected_edge == Some(edge_index);
                            // A CAD face may be tessellated coarsely: its facet normals
                            // differ even though this segment is only an internal grid
                            // edge. Keep those lines for wireframe and edge picking, but
                            // show them only at the silhouette in shaded-edge mode.
                            let within_face = fa.is_some() && fa == fb;
                            let tangent_faces = fa.is_some() && fb.is_some()
                                && na.dot(nb) >= 0.98480775;
                            if !selected && count == 2 && (within_face || tangent_faces) {
                                va.normal = [na.x as f32, na.y as f32, na.z as f32, 2.0];
                                vb.normal = [nb.x as f32, nb.y as f32, nb.z as f32, 2.0];
                            }
                        }
                    }
                    lines.extend_from_slice(&[va, vb]);
                }
                edge_index += 1;
            }
            previous = Some(*point);
        }
        // Only manifold, smooth adjacent triangles are candidates. Sharp
        // topology edges remain in the original authored edge stream.
        for ((a, b), (na, nb, fa, fb, count)) in silhouette_edges {
            // Across CAD face boundaries require a tighter tangent threshold.
            let threshold = if fa.is_some() && fb.is_some() { 0.98480775 } else { 0.93969262 };
            if authored_segments.contains(&(a, b)) {
                continue;
            }
            let line_color = if highlight_model { [1.0, 0.58, 0.12, 1.0] } else { [0.12, 0.14, 0.18, 1.0] };
            let mut va = Self::make_vertex(mesh.vertices[a], line_color);
            let mut vb = Self::make_vertex(mesh.vertices[b], line_color);
            let inside_face = count == 2 && fa.is_some() && fa == fb;
            let flag = if count != 2 || (!inside_face && na.dot(nb) < threshold) { 0.0 } else if mesh.edges.is_empty() { 1.0 } else { 3.0 };
            va.normal = [na.x as f32, na.y as f32, na.z as f32, flag];
            vb.normal = [nb.x as f32, nb.y as f32, nb.z as f32, flag];
            lines.extend_from_slice(&[va, vb]);
        }
        (triangles, lines)
    }

    fn update_camera_uniform(&self, aspect: f32, rect: Rect) {
        let radius = self.model_bounds()
            .map(|(min, max)| (max - min).length() * 0.5)
            .unwrap_or(100.0)
            .max(1.0);
        let (view_projection, _) = self.camera.matrices(aspect as f64, radius);
        let columns = view_projection.to_cols_array();
        let inverse_columns = view_projection.inverse().to_cols_array();
        let camera_position = self.camera.target + self.camera.direction() * self.camera.distance;
        let section = self.section_box.unwrap_or(([-1.0e30;3],[1.0e30;3]));
        let uniform = CameraUniform {
            section_min: [section.0[0] as f32, section.0[1] as f32, section.0[2] as f32, if self.section_box.is_some() { 1.0 } else { 0.0 }],
            section_max: [section.1[0] as f32, section.1[1] as f32, section.1[2] as f32, 0.0],
            view_projection: std::array::from_fn(|column| {
                std::array::from_fn(|row| columns[column * 4 + row] as f32)
            }),
            inverse_view_projection: std::array::from_fn(|column| {
                std::array::from_fn(|row| inverse_columns[column * 4 + row] as f32)
            }),
            camera_position: [camera_position.x as f32, camera_position.y as f32, camera_position.z as f32, 1.0],
            viewport: [rect.width().max(1.0), rect.height().max(1.0), 1.0, match self.display_mode { DisplayMode::Wireframe => if self.theme == 2 { 3.0 } else { 1.0 }, DisplayMode::FreeShaded => 2.0, _ => 0.0 }],
            view_direction: [
                self.camera.direction().x as f32,
                self.camera.direction().y as f32,
                self.camera.direction().z as f32,
                if self.camera.orthographic { 1.0 } else { 0.0 },
            ],
        };
        self.gpu_queue.write_buffer(
            &self.gpu_buffers.lock().expect("GPU buffers poisoned").camera_buffer,
            0,
            bytemuck::bytes_of(&uniform),
        );
    }

    fn automatic_part_color(index: usize) -> [f32; 3] {
        // Clear seven-hue palette (red, orange, yellow, green, cyan, blue,
        // violet) in sRGB. Successive passes through the palette shift the
        // lightness so neighbouring parts remain easy to tell apart without
        // washing the base colours out into pastel tones.
        const PALETTE: [[f32; 3]; 7] = [
            [0.90, 0.20, 0.18], // 红
            [0.98, 0.55, 0.10], // 橙
            [0.98, 0.84, 0.16], // 黄
            [0.20, 0.72, 0.32], // 绿
            [0.10, 0.78, 0.82], // 青
            [0.20, 0.45, 0.92], // 蓝
            [0.62, 0.30, 0.88], // 紫
        ];
        const LIGHTNESS_SHIFT: [f32; 4] = [0.0, 0.18, 0.34, -0.18];
        let base = PALETTE[index % PALETTE.len()];
        let shift = LIGHTNESS_SHIFT[(index / PALETTE.len()) % LIGHTNESS_SHIFT.len()];
        base.map(|channel| {
            if shift >= 0.0 {
                channel + (1.0 - channel) * shift
            } else {
                channel * (1.0 + shift)
            }
        })
    }

    fn append_feature_edge_highlights(
        &self,
        model_index: usize,
        lines: &mut Vec<GpuVertex>,
    ) {
        for ((highlight_model, geometry_id), edge_ids) in &self.feature_highlight_edge_ids {
            if *highlight_model != model_index || edge_ids.is_empty() {
                continue;
            }
            if self.ir_document.is_none() {
                if let Some(solid) = self.models.get(model_index).and_then(|model| model.solid.as_ref()) {
                    let tessellation = cadrum::Tessellation { deflection_linear: 0.001, deflection_angular: 0.12, relative_linear: true };
                    for edge in solid.iter_edge().filter(|edge| edge_ids.contains(&edge.id())) {
                        for pair in edge.approximation_segments(tessellation).windows(2) {
                            if pair[0].is_finite() && pair[1].is_finite() && pair[0].distance_squared(pair[1]) > 1.0e-24 {
                                let color = [1.0, 0.12, 0.92, 1.0];
                                lines.extend_from_slice(&[Self::make_vertex(pair[0], color), Self::make_vertex(pair[1], color)]);
                            }
                        }
                    }
                }
                continue;
            }
            let Some(exact) = self.ir_exact_geometries.iter().find(|exact| {
                exact.geometry_id == *geometry_id
                    && exact.viewport_model_index == Some(model_index)
            }) else { continue };
            let Some(canonical) = self.ir_exact_geometries.iter().find(|candidate| {
                candidate.geometry_id == *geometry_id
                    && (!candidate.occt_solids.is_empty() || !candidate.occt_shells.is_empty())
            }) else { continue };
            let unit_scale = exact.unit_scale_to_mm
                .filter(|scale| scale.is_finite() && *scale > 0.0)
                .unwrap_or(1.0);
            let transform = cadrum::DMat4::from_scale(DVec3::splat(unit_scale))
                * cadrum::DMat4::from_cols_array(&exact.world_transform.matrix);
            if !transform.is_finite() {
                continue;
            }
            let tessellation = cadrum::Tessellation {
                deflection_linear: 0.001,
                deflection_angular: 0.12,
                relative_linear: true,
            };
            let mut append_edge = |edge: &cadrum::Edge| {
                if !edge_ids.contains(&edge.id()) { return; }
                let points = edge.approximation_segments(tessellation);
                for pair in points.windows(2) {
                    let a = transform.transform_point3(pair[0]);
                    let b = transform.transform_point3(pair[1]);
                    if !a.is_finite() || !b.is_finite() || a.distance_squared(b) <= 1.0e-24 {
                        continue;
                    }
                    let color = [1.0, 0.12, 0.92, 1.0];
                    lines.extend_from_slice(&[
                        Self::make_vertex(a, color),
                        Self::make_vertex(b, color),
                    ]);
                }
            };
            for solid in &canonical.occt_solids {
                for edge in solid.iter_edge() {
                    append_edge(edge);
                }
            }
            for shell in &canonical.occt_shells {
                let mut seen = std::collections::HashSet::new();
                for face in shell.iter_face() {
                    for edge in face.iter_edge() {
                        if seen.insert(edge.id()) {
                            append_edge(edge);
                        }
                    }
                }
            }
        }
    }

    fn rebuild_gpu_scene(&mut self, rect: Rect) {
        if (self.last_viewport_mode == DisplayMode::FreeShaded) != (self.display_mode == DisplayMode::FreeShaded) {
            self.mark_all_models_dirty();
            self.geometry_dirty = true;
        }
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        self.update_camera_uniform(aspect, rect);
        self.last_viewport_size = rect.size();
        self.last_viewport_mode = self.display_mode;

        if !self.geometry_dirty {
            self.render_dirty = false;
            self.last_aspect = aspect;
            return;
        }

        if self.model_vertex_cache.len() != self.meshes.len() {
            self.model_vertex_cache = vec![(Vec::new(), Vec::new()); self.meshes.len()];
            self.dirty_models = vec![true; self.meshes.len()];
            self.gpu_dirty_models = vec![true; self.meshes.len()];
        }
        if self.dirty_models.len() != self.meshes.len() {
            self.dirty_models = vec![true; self.meshes.len()];
        }
        if self.gpu_dirty_models.len() != self.meshes.len() {
            self.gpu_dirty_models = vec![true; self.meshes.len()];
        }

        // Per-frame vertex conversion budget: on large imports thousands of
        // models become dirty at once; building them all in one frame freezes
        // the UI. Convert a bounded slice per frame and continue next frame.
        const VERTEX_BUILD_MODELS_PER_FRAME: usize = 16;
        const VERTEX_BUILD_TRIANGLE_BUDGET: usize = 100_000;
        let original_bounds = self.original_bounds();
        let mut built_models = 0usize;
        let mut built_triangles = 0usize;
        let mut build_budget_exhausted = false;
        let empty_face_highlights = std::collections::HashSet::new();
        for model_index in 0..self.meshes.len() {
            if !self.dirty_models[model_index] {
                continue;
            }
            if built_models >= VERTEX_BUILD_MODELS_PER_FRAME
                || built_triangles >= VERTEX_BUILD_TRIANGLE_BUDGET
            {
                build_budget_exhausted = true;
                break;
            }
            let mesh = &self.meshes[model_index];
            let visible = self.models.get(model_index).is_some_and(|model| model.visible);
            let (triangles, mut lines) = if visible {
                Self::build_model_vertices(
                    mesh,
                    model_index,
                    self.selected_model,
                    self.selected_face,
                    self.feature_highlight_triangles.get(&model_index)
                        .unwrap_or(&empty_face_highlights),
                    self.selected_edge,
                    &[],
                    if self.tree_highlight_models.contains(&model_index) || self.feature_highlight_models.contains(&model_index) {
                        Some([1.0, 0.58, 0.12])
                    } else {
                        (self.display_mode == DisplayMode::FreeShaded)
                            .then(|| Self::automatic_part_color(model_index))
                    },
                    if self.ai.color_overlay {
                        self.ai.triangle_colors.get(&model_index).or_else(|| self.dfm.triangle_colors.get(&model_index))
                    } else {
                        self.dfm.triangle_colors.get(&model_index)
                    },
                    self.tree_highlight_models.contains(&model_index) || self.feature_highlight_models.contains(&model_index),
                )
            } else {
                (Vec::new(), Vec::new())
            };
            if visible && self.feature_highlight_edge_ids.keys().any(|(index, _)| *index == model_index) {
                self.append_feature_edge_highlights(model_index, &mut lines);
            }
            self.model_vertex_cache[model_index] = (triangles, lines);
            let offset = self.explosion_offset(model_index, original_bounds);
            let (triangles, lines) = &mut self.model_vertex_cache[model_index];
            for vertex in triangles.iter_mut().chain(lines.iter_mut()) {
                vertex.world_position[0] += offset.x as f32;
                vertex.world_position[1] += offset.y as f32;
                vertex.world_position[2] += offset.z as f32;
            }
            built_models += 1;
            built_triangles += mesh.indices.len() / 3;
            self.dirty_models[model_index] = false;
            // The CPU cache now matches this mesh; only now is the batch safe
            // to upload. Models skipped by the budget stay GPU-clean so their
            // empty placeholder cache cannot be mistaken for finished geometry.
            self.gpu_dirty_models[model_index] = true;
        }

        let mut grid_lines = Vec::<GpuVertex>::new();
        if self.grid_dirty && self.show_grid {
            if let Some((min, max)) = self.model_bounds() {
                let span = (max - min).length().max(10.0);
                let step = nice_grid_step(span / 12.0);
                let half = span.max(100.0);
                let z = min.z - span * 0.002;
                let start_x = (self.camera.target.x - half / 2.0) / step;
                let start_y = (self.camera.target.y - half / 2.0) / step;
                let end_x = (self.camera.target.x + half / 2.0) / step;
                let end_y = (self.camera.target.y + half / 2.0) / step;
                let x0 = start_x.floor() as i64;
                let x1 = end_x.ceil() as i64;
                let y0 = start_y.floor() as i64;
                let y1 = end_y.ceil() as i64;
                let grid_color = [0.16, 0.19, 0.23, 0.8];
                for i in x0..=x1 {
                    let x = i as f64 * step;
                    for (a, b) in [
                        (DVec3::new(x, self.camera.target.y - half, z), DVec3::new(x, self.camera.target.y + half, z)),
                    ] {
                        if let (Some(a), Some(b)) = (
                            Some(Self::make_vertex(a, grid_color)),
                            Some(Self::make_vertex(b, grid_color)),
                        ) {
                            grid_lines.push(a);
                            grid_lines.push(b);
                        }
                    }
                }
                for i in y0..=y1 {
                    let y = i as f64 * step;
                    let a = DVec3::new(self.camera.target.x - half, y, z);
                    let b = DVec3::new(self.camera.target.x + half, y, z);
                    if let (Some(a), Some(b)) = (
                        Some(Self::make_vertex(a, grid_color)),
                        Some(Self::make_vertex(b, grid_color)),
                    ) {
                        grid_lines.push(a);
                        grid_lines.push(b);
                    }
                }
                let axis_len = half;
                for (axis, color) in [
                    (DVec3::X, [0.75, 0.22, 0.20, 1.0]),
                    (DVec3::Y, [0.20, 0.72, 0.35, 1.0]),
                ] {
                    let a = self.camera.target - axis * axis_len;
                    let b = self.camera.target + axis * axis_len;
                    if let (Some(a), Some(b)) = (
                        Some(Self::make_vertex(a, color)),
                        Some(Self::make_vertex(b, color)),
                    ) {
                        grid_lines.push(a);
                        grid_lines.push(b);
                    }
                }
            }
        }

        let Ok(mut buffers) = self.gpu_buffers.lock() else {
            self.status = "GPU 缓冲区锁定失败，等待下一帧重试".into();
            self.render_dirty = true;
            return;
        };
        let grid_update = self.grid_dirty.then_some(grid_lines.as_slice());
        let uploads_remaining = buffers.update(
            &self.gpu_device,
            &self.gpu_queue,
            &self.model_vertex_cache,
            &mut self.gpu_dirty_models,
            grid_update,
        );
        // dirty_models entries are cleared individually as they are built above;
        // models skipped by the budget stay dirty for the next frame.
        self.grid_dirty = false;
        self.geometry_dirty = uploads_remaining || build_budget_exhausted;
        self.render_dirty = uploads_remaining || build_budget_exhausted;
        self.last_aspect = aspect;
    }

    /// Raycasts a screen position into the scene and returns the hit point.

    fn pick_face(&self, rect: Rect, screen_pos: Pos2) -> Option<u64> {
        let model_index = self.selected_model?;
        let model = self.models.get(model_index)?;
        if !model.visible { return None; }
        let mesh = self.meshes.get(model_index)?;
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        let radius = self
            .model_bounds()
            .map(|(min, max)| (max - min).length() * 0.5)
            .unwrap_or(100.0)
            .max(1.0);
        let (view_projection, _) = self.camera.matrices(aspect as f64, radius);
        let inverse = view_projection.inverse();
        let x = ((screen_pos.x - rect.left()) / rect.width()) * 2.0 - 1.0;
        let y = 1.0 - ((screen_pos.y - rect.top()) / rect.height()) * 2.0;
        let near = inverse * cadrum::glam::DVec4::new(x as f64, y as f64, 0.0, 1.0);
        let far = inverse * cadrum::glam::DVec4::new(x as f64, y as f64, 1.0, 1.0);
        let origin = near.truncate() / near.w;
        let direction = (far.truncate() / far.w - origin).normalize();
        // Reject clicks outside the selected solid's bounds before testing every
        // triangle. This makes miss-clicks on dense STEP meshes much cheaper.
        let offset = self.explosion_offset(model_index, self.original_bounds());
        let origin = origin - offset;
        if !ray_intersects_aabb(origin, direction, model.bounds[0], model.bounds[1]) {
            return None;
        }
        let mut nearest = f64::INFINITY;
        let mut selected = None;
        for tri in 0..mesh.indices.len() / 3 {
            let a = mesh.vertices[mesh.indices[tri * 3]];
            let b = mesh.vertices[mesh.indices[tri * 3 + 1]];
            let c = mesh.vertices[mesh.indices[tri * 3 + 2]];
            if let Some(distance) = ray_triangle(origin, direction, a, b, c) {
                let hit = origin + direction * distance + offset;
                if let Some((lo,hi)) = self.section_box { if (0..3).any(|i| hit[i] < lo[i] || hit[i] > hi[i]) { continue; } }
                if distance < nearest {
                    nearest = distance;
                    selected = mesh.face_ids.get(tri).copied();
                }
            }
        }
        selected
    }

    fn pick_edge(&self, rect: Rect, screen_pos: Pos2) -> Option<usize> {
        let model_index = self.selected_model?;
        if !self.models.get(model_index)?.visible { return None; }
        let mesh = self.meshes.get(model_index)?;
        let aspect = (rect.width() / rect.height().max(1.0)).max(0.01);
        let radius = self.model_bounds()
            .map(|(min, max)| (max - min).length() * 0.5)
            .unwrap_or(100.0).max(1.0);
        let (matrix, _) = self.camera.matrices(aspect as f64, radius);
        let offset = self.explosion_offset(model_index, self.original_bounds());
        let project = |p: DVec3| -> Option<Pos2> {
            let p = p + offset;
            if let Some((lo,hi)) = self.section_box { if (0..3).any(|i| p[i] < lo[i] || p[i] > hi[i]) { return None; } }
            let clip = matrix * p.extend(1.0);
            if clip.w <= 1.0e-6 { return None; }
            let ndc = clip / clip.w;
            if ndc.z < 0.0 || ndc.z > 1.0 { return None; }
            Some(Pos2::new(
                rect.left() + ((ndc.x as f32 + 1.0) * 0.5) * rect.width(),
                rect.top() + ((1.0 - ndc.y as f32) * 0.5) * rect.height(),
            ))
        };
        let mut previous: Option<DVec3> = None;
        let mut edge_index = 0usize;
        let mut nearest = 9.0f32;
        let mut selected = None;
        for point in &mesh.edges {
            if !point.is_finite() { previous = None; continue; }
            if let Some(last) = previous {
                if let (Some(a), Some(b)) = (project(last), project(*point)) {
                    let segment = b - a;
                    let length_sq = segment.length_sq();
                    let t = if length_sq > 1.0e-6 {
                        ((screen_pos - a).dot(segment) / length_sq).clamp(0.0, 1.0)
                    } else { 0.0 };
                    let distance = screen_pos.distance(a + segment * t);
                    if distance < nearest {
                        nearest = distance;
                        selected = Some(edge_index);
                    }
                }
                edge_index += 1;
            }
            previous = Some(*point);
        }
        selected
    }

    fn draw_viewport(&mut self, ui: &mut egui::Ui) {
        let available = ui.available_size().max(Vec2::splat(80.0));
        let (rect, response) = ui.allocate_exact_size(available, Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        let viewport_fill = match self.theme {
            1 => Color32::from_rgb(15, 23, 36),
            2 => Color32::from_rgb(250, 252, 255),
            _ => Color32::from_rgb(23, 27, 33),
        };
        painter.rect_filled(rect, 2.0, viewport_fill);

        let aspect = rect.width() / rect.height().max(1.0);
        if self.explode > 0.0 && (aspect - self.last_aspect).abs() > 0.002 {
            self.last_aspect = aspect;
            self.fit_all();
        }
        if self.render_dirty || (aspect - self.last_aspect).abs() > 0.002
            || self.last_viewport_size != rect.size() || self.last_viewport_mode != self.display_mode {
            self.rebuild_gpu_scene(rect);
            if self.render_dirty {
                ui.ctx().request_repaint();
            }
        }

        painter.add(egui::Shape::Callback(Callback::new_paint_callback(
            rect,
            ViewportCallback {
                buffers: self.gpu_buffers.clone(),
                display_mode: self.display_mode,
                section_active: self.section_box.is_some(),
                depth_size: [(rect.width() * ui.ctx().pixels_per_point()).ceil() as u32, (rect.height() * ui.ctx().pixels_per_point()).ceil() as u32],
            },
        )));

        // Screen-space handles on all six faces of the world-aligned section box.
        let mut section_dragging = false;
        if let Some((mut lo, mut hi)) = self.section_box {
            let radius = self.model_bounds().map(|(a,b)| (b-a).length()*0.5).unwrap_or(100.0).max(1.0);
            let (matrix, _) = self.camera.matrices(aspect.max(0.01) as f64, radius);
            let project = |p: DVec3| -> Option<Pos2> {
                let clip = matrix * p.extend(1.0);
                if clip.w <= 1.0e-6 { return None; }
                let n = clip / clip.w;
                Some(Pos2::new(rect.left() + (n.x as f32+1.0)*0.5*rect.width(), rect.top()+(1.0-n.y as f32)*0.5*rect.height()))
            };
            let corners: [DVec3;8] = std::array::from_fn(|i| DVec3::new(if i&1==0 {lo[0]} else {hi[0]},if i&2==0 {lo[1]} else {hi[1]},if i&4==0 {lo[2]} else {hi[2]}));
            for i in 0..8 {
                for axis in 0..3 {
                    if i & (1<<axis) == 0 {
                        if let (Some(a),Some(b)) = (project(corners[i]),project(corners[i|(1<<axis)])) {
                            painter.line_segment([a,b],egui::Stroke::new(1.2,Color32::from_rgb(94,167,223)));
                        }
                    }
                }
            }
            let center = DVec3::new((lo[0]+hi[0])*0.5,(lo[1]+hi[1])*0.5,(lo[2]+hi[2])*0.5);
            for axis in 0..3 {
                for side in 0..2 {
                    let mut point = center;
                    point[axis] = if side==0 {lo[axis]} else {hi[axis]};
                    let mut next = point;
                    let step = radius*0.1;
                    next[axis] += step;
                    if let (Some(p),Some(q)) = (project(point),project(next)) {
                        if !rect.contains(p) { continue; }
                        let handle = ui.interact(Rect::from_center_size(p,Vec2::splat(20.0)),ui.scope_id().with(("section_face",axis,side)),Sense::drag());
                        let color = [Color32::from_rgb(231,99,91),Color32::from_rgb(91,200,130),Color32::from_rgb(91,158,241)][axis];
                        painter.circle_filled(p,if handle.hovered() {7.0} else {5.0},color);
                        if handle.dragged() {
                            section_dragging = true;
                            let v = q-p;
                            let delta = ui.input(|i| i.pointer.delta());
                            let amount = if v.length_sq()>1.0 { (delta.dot(v)/v.length_sq()) as f64*step } else { -delta.y as f64*radius/rect.height().max(1.0) as f64 };
                            if let Some((a,b)) = self.model_bounds() {
                                if side==0 {lo[axis]=(lo[axis]+amount).max(a[axis].min(hi[axis])).min(hi[axis]);}
                                else {hi[axis]=(hi[axis]+amount).min(b[axis].max(lo[axis])).max(lo[axis]);}
                            }
                            self.render_dirty = true;
                            ui.ctx().request_repaint();
                        }
                    }
                }
            }
            self.section_box = Some((lo,hi));
        }

        // Overlay clash-pair centroids in screen space. These are review markers,
        // not penetration vectors or exact contact-face outlines. Keep their screen
        // positions for direct marker picking below.

        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.0 {
                self.camera.distance = (self.camera.distance * (-scroll as f64 * 0.0015).exp())
                    .clamp(0.01, 1.0e12);
                self.render_dirty = true;
            }
        }

        if !section_dragging && response.dragged_by(egui::PointerButton::Primary) {
            let delta = response.drag_delta();
            self.camera.yaw -= delta.x as f64 * 0.008;
            self.camera.pitch =
                (self.camera.pitch + delta.y as f64 * 0.008).clamp(-1.565, 1.565);
            self.render_dirty = true;
        }

        if response.dragged_by(egui::PointerButton::Secondary)
            || (response.dragged() && ui.input(|i| i.pointer.button_down(egui::PointerButton::Middle)))
        {
            let delta = response.drag_delta();
            let direction = self.camera.direction();
            let world_up = if direction.dot(DVec3::Z).abs() > 0.985 {
                DVec3::Y
            } else {
                DVec3::Z
            };
            let right = direction.cross(world_up).normalize_or_zero();
            let up = right.cross(direction).normalize_or_zero();
            let scale = self.camera.distance / rect.height().max(1.0) as f64 * 1.7;
            self.camera.target += right * (-delta.x as f64 * scale) + up * (delta.y as f64 * scale);
            self.grid_dirty = true;
            self.geometry_dirty = true;
            self.render_dirty = true;
        }

        if !section_dragging && response.clicked_by(egui::PointerButton::Primary) {
            if let Some(pos) = response.interact_pointer_pos() {
                self.clear_feature_highlights();
                if self.edge_selection_mode {
                    self.selected_edge = self.pick_edge(rect, pos);
                    self.selected_face = None;
                    self.status = self.selected_edge
                        .map(|edge| format!("已选择 Edge #{edge}"))
                        .unwrap_or_else(|| "未选中拓扑边".into());
                } else {
                    self.selected_face = self.pick_face(rect, pos);
                    self.selected_edge = None;
                    self.status = self.selected_face
                        .map(|face| format!("已选择 Face #{face}"))
                        .unwrap_or_else(|| "未选中拓扑面".into());
                }
                if let Some(index) = self.selected_model { self.mark_model_dirty(index); }
                self.geometry_dirty = true;
                self.render_dirty = true;
            }
        }

        if self.models.is_empty() {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "点击「打开模型」载入模型",
                egui::FontId::proportional(18.0),
                Color32::from_rgb(190, 198, 210),
            );
            painter.text(
                rect.center() + Vec2::new(0.0, 25.0),
                egui::Align2::CENTER_CENTER,
                "左键拖动旋转  ·  滚轮缩放  ·  右键平移",
                egui::FontId::proportional(13.0),
                Color32::from_rgb(125, 137, 154),
            );
        }
        // Full interactive CAD ViewCube: six faces, twelve edges and eight corners.
        // The cube is projected using the current camera basis so its orientation
        // always reflects the model view.
        egui::Area::new(egui::Id::unique("mycad_view_cube"))
            .fixed_pos(rect.right_bottom() + Vec2::new(-132.0, -164.0))
            .order(egui::Order::Foreground)
            .show(ui.ctx(), |ui| {
                let cube_size = Vec2::new(116.0, 142.0);
                let (cube_rect, response) = ui.allocate_exact_size(cube_size, Sense::click_and_drag());
                let painter = ui.painter_at(cube_rect);
                let center = Pos2::new(cube_rect.center().x, cube_rect.top() + 58.0);
                let yaw = self.camera.yaw;
                let pitch = self.camera.pitch;
                let camera_dir = DVec3::new(pitch.cos() * yaw.cos(), pitch.cos() * yaw.sin(), pitch.sin()).normalize();
                let right = DVec3::new(-yaw.sin(), yaw.cos(), 0.0).normalize();
                let camera_up = right.cross(-camera_dir).normalize();
                let vertices = [
                    DVec3::new(-1.0,-1.0,-1.0), DVec3::new(1.0,-1.0,-1.0),
                    DVec3::new(1.0,1.0,-1.0), DVec3::new(-1.0,1.0,-1.0),
                    DVec3::new(-1.0,-1.0,1.0), DVec3::new(1.0,-1.0,1.0),
                    DVec3::new(1.0,1.0,1.0), DVec3::new(-1.0,1.0,1.0),
                ];
                let faces: [([usize; 4], DVec3, &str); 6] = [
                    ([1,2,6,5], DVec3::X, "+X"),
                    ([0,4,7,3], DVec3::NEG_X, "-X"),
                    ([3,7,6,2], DVec3::Y, "+Y"),
                    ([0,1,5,4], DVec3::NEG_Y, "-Y"),
                    ([4,5,6,7], DVec3::Z, "+Z"),
                    ([0,3,2,1], DVec3::NEG_Z, "-Z"),
                ];
                let project = |v: DVec3| -> Pos2 {
                    let scale = 31.0;
                    Pos2::new(
                        center.x + (v.dot(right) * scale) as f32,
                        center.y - (v.dot(camera_up) * scale) as f32,
                    )
                };
                let screen_vertices: Vec<Pos2> = vertices.iter().copied().map(project).collect();
                let mut visible_faces: Vec<(f64, usize, Vec<Pos2>)> = faces.iter().enumerate()
                    .filter_map(|(index, (ids, normal, _))| {
                        let facing = normal.dot(camera_dir);
                        (facing > 0.015).then(|| {
                            let depth = ids.iter().map(|i| vertices[*i].dot(camera_dir)).sum::<f64>() / 4.0;
                            (depth, index, ids.iter().map(|i| screen_vertices[*i]).collect())
                        })
                    }).collect();
                visible_faces.sort_by(|a,b| a.0.total_cmp(&b.0));
                for (_, face_index, polygon) in &visible_faces {
                    let (_, _, label) = faces[*face_index];
                    let fill = match label {
                        "+Z" => Color32::from_rgb(105, 139, 177),
                        "-Z" => Color32::from_rgb(62, 78, 96),
                        "+X" | "-X" => Color32::from_rgb(69, 105, 143),
                        _ => Color32::from_rgb(82, 119, 155),
                    };
                    painter.add(egui::Shape::convex_polygon(
                        polygon.clone(), fill,
                        egui::Stroke::new(1.4, Color32::from_rgb(205, 220, 235)),
                    ));
                    let label_center = polygon.iter().fold(Vec2::ZERO, |sum,p| sum + p.to_vec2()) / 4.0;
                    painter.text(
                        Pos2::new(label_center.x, label_center.y), egui::Align2::CENTER_CENTER,
                        label, egui::FontId::proportional(10.0), Color32::WHITE,
                    );
                }
                let edges: [(usize,usize);12] = [
                    (0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),
                    (0,4),(1,5),(2,6),(3,7),
                ];
                for (a,b) in edges {
                    let midpoint = (vertices[a] + vertices[b]) * 0.5;
                    let edge_axis = (vertices[b] - vertices[a]).normalize();
                    let adjacent_visible = faces.iter().any(|(ids, normal, _)| {
                        ids.contains(&a) && ids.contains(&b) && normal.dot(camera_dir) > 0.015
                    });
                    if adjacent_visible {
                        painter.line_segment(
                            [screen_vertices[a], screen_vertices[b]],
                            egui::Stroke::new(2.0, Color32::from_rgb(224, 233, 243)),
                        );
                    } else {
                        painter.line_segment(
                            [screen_vertices[a], screen_vertices[b]],
                            egui::Stroke::new(1.0, Color32::from_rgba_unmultiplied(140,155,172,90)),
                        );
                    }
                    let _ = (midpoint, edge_axis);
                }
                for (index, point) in screen_vertices.iter().enumerate() {
                    painter.circle_filled(*point, 3.0, Color32::from_rgb(224, 234, 245));
                    let _ = index;
                }

                // Home remains a separate icon button beneath the cube.
                let home_rect = Rect::from_min_size(
                    Pos2::new(cube_rect.center().x - 15.0, cube_rect.bottom() - 27.0),
                    Vec2::new(30.0, 25.0),
                );
                painter.rect_filled(home_rect, 5.0, Color32::from_rgb(38, 48, 62));
                painter.rect_stroke(home_rect, 5.0, egui::Stroke::new(1.0, Color32::from_rgb(111,135,161)), egui::StrokeKind::Inside);
                painter.text(home_rect.center(), egui::Align2::CENTER_CENTER, "⌂", egui::FontId::proportional(19.0), Color32::WHITE);
                let home_response = ui.interact(home_rect, egui::Id::unique("view_cube_home"), Sense::click());
                if home_response.clicked() { self.fit_all(); }

                if response.dragged() {
                    // egui's drag_motion is the per-frame delta; drag_delta is cumulative
                    // and would accelerate the camera on every frame of a long drag.
                    let delta = response.drag_motion();
                    self.camera.yaw = (self.camera.yaw - delta.x as f64 * 0.012).rem_euclid(2.0 * PI);
                    self.camera.pitch = (self.camera.pitch + delta.y as f64 * 0.012).clamp(-FRAC_PI_2 + 0.015, FRAC_PI_2 - 0.015);
                    self.render_dirty = true;
                } else if response.clicked() {
                    if let Some(pointer) = response.interact_pointer_pos() {
                        let distance = |a: Pos2, b: Pos2| (a - b).length();
                        let mut picked_direction: Option<DVec3> = None;
                        // Corner hit has priority over edge, then face.
                        if let Some((index, _)) = screen_vertices.iter().enumerate()
                            .map(|(i,p)| (i, distance(*p, pointer)))
                            .filter(|(_,d)| *d < 9.0)
                            .min_by(|a,b| a.1.total_cmp(&b.1)) {
                            picked_direction = Some(vertices[index].normalize());
                        }
                        if picked_direction.is_none() {
                            let mut nearest: Option<(f32,DVec3)> = None;
                            for (a,b) in edges {
                                let pa = screen_vertices[a];
                                let pb = screen_vertices[b];
                                let segment = pb - pa;
                                let t = ((pointer-pa).dot(segment) / segment.length_sq().max(0.001)).clamp(0.0,1.0);
                                let d = distance(pointer, pa + segment*t);
                                if d < 7.0 && nearest.as_ref().is_none_or(|(best,_)| d < *best) {
                                    let midpoint = (vertices[a] + vertices[b]) * 0.5;
                                    nearest = Some((d, midpoint.normalize()));
                                }
                            }
                            picked_direction = nearest.map(|(_,direction)| direction);
                        }
                        if picked_direction.is_none() {
                            for (face_index, (_, normal, _)) in faces.iter().enumerate() {
                                if let Some((_, _, polygon)) = visible_faces.iter().find(|(_,i,_)| *i == face_index) {
                                    let mut inside = false;
                                    let mut j = polygon.len()-1;
                                    for i in 0..polygon.len() {
                                        let pi = polygon[i];
                                        let pj = polygon[j];
                                        if ((pi.y > pointer.y) != (pj.y > pointer.y))
                                            && pointer.x < (pj.x-pi.x)*(pointer.y-pi.y)/(pj.y-pi.y) + pi.x {
                                            inside = !inside;
                                        }
                                        j = i;
                                    }
                                    if inside { picked_direction = Some(*normal); break; }
                                }
                            }
                        }
                        if let Some(direction) = picked_direction {
                            self.camera.yaw = direction.y.atan2(direction.x);
                            self.camera.pitch = direction.z.clamp(-1.0,1.0).asin();
                            self.render_dirty = true;
                        }
                    }
                }
            });
        painter.text(
            rect.left_top() + Vec2::new(12.0, 10.0),
            egui::Align2::LEFT_TOP,
            "LMB: Orbit   RMB/MMB: Pan   Wheel: Zoom",
            egui::FontId::monospace(11.0),
            Color32::from_gray(145),
        );
    }

    fn draw_properties(&self, ui: &mut egui::Ui) {
        if let Some(index) = self.selected_model.filter(|i| *i < self.models.len()) {
            let item = &self.models[index];
            ui.add(egui::Label::new(egui::RichText::new(&item.name).strong()).truncate())
                .on_hover_text(&item.name);
            let hierarchy = item.hierarchy.join("  /  ");
            ui.label(egui::RichText::new("实例路径").weak().size(10.0));
            ui.label(egui::RichText::new(&hierarchy).size(11.0))
                .on_hover_text(&hierarchy);
            if let Some(document) = self.ir_document.as_deref() {
                ui.label(egui::RichText::new(format!(
                    "cad-IR：{:?}  |  源单位：{:?}  |  场景单位：{}",
                    document.source.format,
                    document.units,
                    if document.units.convert_length(1.0, UnitSystem::Millimeter).is_some() { "mm" } else { "未知" }
                )).weak().size(10.0));

                if let Some(identity) = self.ir_model_refs.get(index) {
                    match identity {
                        ConsumedModelRef::Node { node_id, definition_node_id, .. } => {
                            if let Some(node) = document.nodes.get(node_id) {
                                if !node.properties.is_empty() {
                                    ui.separator();
                                    ui.strong("IR 实例节点属性");
                                    for property in &node.properties {
                                        ui.horizontal_wrapped(|ui| {
                                            ui.label(egui::RichText::new(&property.name).weak());
                                            ui.label(format_ir_property_value(&property.value));
                                        });
                                    }
                                }
                            }
                            if let Some(definition_id) = definition_node_id {
                                if let Some(definition) = document.nodes.get(definition_id) {
                                    if !definition.properties.is_empty() {
                                        ui.separator();
                                        ui.strong("IR 共享定义属性");
                                        for property in &definition.properties {
                                            ui.horizontal_wrapped(|ui| {
                                                ui.label(egui::RichText::new(&property.name).weak());
                                                ui.label(format_ir_property_value(&property.value));
                                            });
                                        }
                                    }
                                }
                            }
                        }
                        ConsumedModelRef::Occurrence { occurrence_id, definition_id, .. } => {
                            ui.label(egui::RichText::new(format!("Definition {}  /  Occurrence {}", definition_id.0, occurrence_id.0)).weak());
                            if let Some(definition) = document.product_definitions.iter()
                                .find(|definition| definition.id == *definition_id)
                            {
                                if let Some(part_number) = &definition.part_number {
                                    ui.label(format!("零件编号：{part_number}"));
                                }
                                if let Some(description) = &definition.description {
                                    ui.label(format!("定义说明：{description}"));
                                }
                            }
                            if let Some(properties) = document.occurrence_effective_properties(*occurrence_id) {
                                if !properties.is_empty() {
                                    ui.separator();
                                    ui.strong("IR 实例属性");
                                    for property in properties.values() {
                                        ui.horizontal_wrapped(|ui| {
                                            ui.label(egui::RichText::new(&property.name).weak());
                                            ui.label(format_ir_property_value(&property.value));
                                        });
                                    }
                                }
                            }
                        }
                    }

                    let geometry_id = match identity {
                        ConsumedModelRef::Node { geometry_id, .. }
                        | ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
                    };
                    if let Some(geometry) = document.geometries.get(&geometry_id) {
                        if !geometry.properties.is_empty() {
                            ui.separator();
                            ui.strong("IR 几何属性");
                            for property in &geometry.properties {
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(egui::RichText::new(&property.name).weak());
                                    ui.label(format_ir_property_value(&property.value));
                                });
                            }
                        }
                    }
                }
            }
            ui.separator();
            let [min, max] = item.bounds;
            let size = max - min;
            let center = (min + max) * 0.5;
            let selected_geometry = self.ir_model_refs.get(index).map(|identity| match identity {
                ConsumedModelRef::Node { geometry_id, .. }
                | ConsumedModelRef::Occurrence { geometry_id, .. } => *geometry_id,
            });
            let exact_entry = selected_geometry.and_then(|id| self.ir_exact_bundle.entries.get(&id));
            let (topology_kind, exact_volume, exact_area, geometry_source) = match exact_entry {
                Some(entry) if entry.capabilities.exact_solid => {
                    let scale = entry.unit_scale_to_mm.unwrap_or(1.0);
                    let volume: f64 = entry.solids.iter().map(|solid| solid.volume()).sum::<f64>() * scale.powi(3);
                    let area: f64 = entry.solids.iter().map(|solid| solid.area()).sum::<f64>() * scale.powi(2);
                    ("B-Rep 实体（精确）", Some(volume), Some(area), Some(entry.source.as_str()))
                }
                Some(entry) if entry.capabilities.exact_open_shell || entry.capabilities.exact_surface => {
                    let scale = entry.unit_scale_to_mm.unwrap_or(1.0);
                    let area: f64 = entry.solids.iter().map(|solid| solid.area()).sum::<f64>() * scale.powi(2);
                    ("B-Rep 开放壳（精确）", None, Some(area), Some(entry.source.as_str()))
                }
                Some(entry) => ("仅显示网格（无精确几何）", None, None, Some(entry.source.as_str())),
                None if self.ir_document.is_some() => ("仅显示网格（无精确几何）", None, None, None),
                None => ("Solid", None, None, None),
            };
            let volume = exact_volume.unwrap_or(item.volume);
            let area = exact_area.unwrap_or(item.area);
            egui::Grid::new("property_grid")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    ui.label("拓扑类型"); ui.label(topology_kind); ui.end_row();
                    ui.label("体积"); ui.label(format!("{volume:.3}")); ui.end_row();
                    ui.label("表面积"); ui.label(format!("{area:.3}")); ui.end_row();
                    ui.label("尺寸 X"); ui.label(format!("{:.3}", size.x)); ui.end_row();
                    ui.label("尺寸 Y"); ui.label(format!("{:.3}", size.y)); ui.end_row();
                    ui.label("尺寸 Z"); ui.label(format!("{:.3}", size.z)); ui.end_row();
                    ui.label("中心 X"); ui.label(format!("{:.3}", center.x)); ui.end_row();
                    ui.label("中心 Y"); ui.label(format!("{:.3}", center.y)); ui.end_row();
                    ui.label("中心 Z"); ui.label(format!("{:.3}", center.z)); ui.end_row();
                    ui.label("包围盒 X"); ui.label(format!("{:.3} ～ {:.3}", min.x, max.x)); ui.end_row();
                    ui.label("包围盒 Y"); ui.label(format!("{:.3} ～ {:.3}", min.y, max.y)); ui.end_row();
                    ui.label("包围盒 Z"); ui.label(format!("{:.3} ～ {:.3}", min.z, max.z)); ui.end_row();
                });
            if let Some(source) = geometry_source {
                ui.label(egui::RichText::new(format!("精确几何来源：{source}")).weak().size(10.0));
            }
            if let Some(edge_id) = self.selected_edge {
                ui.separator();
                ui.strong("拓扑边选择");
                ui.label(format!("Edge segment: #{edge_id}"));
                ui.label("已高亮所选网格边段");
            }
            if let Some(face_id) = self.selected_face {
                ui.separator();
                ui.strong("拓扑面选择");
                ui.label(format!("Face ID: {face_id}"));
                if let Some(face) = self.face_details_by_model.get(index).and_then(|faces| faces.get(&face_id)) {
                    if face.ambiguous {
                        ui.label("该 Face ID 在多个 Solid 中重复；当前网格 ID 无法唯一反查 OCCT 面，已隐藏可能错误的面积/中心信息");
                    } else {
                        ui.label(format!("面积: {:.3}", face.area));
                        ui.label(format!("中心: {:.3}, {:.3}, {:.3}", face.center.x, face.center.y, face.center.z));
                    }
                }
            }
        } else {
            ui.label("请选择模型树中的实体");
        }
    }
}

fn format_ir_property_value(value: &PropertyValue) -> String {
    match value {
        PropertyValue::String(value) => value.clone(),
        PropertyValue::Integer(value) => value.to_string(),
        PropertyValue::Unsigned(value) => value.to_string(),
        PropertyValue::Float(value) => format!("{value}"),
        PropertyValue::Boolean(value) => value.to_string(),
        PropertyValue::Vector3(value) => format!("{:.6}, {:.6}, {:.6}", value[0], value[1], value[2]),
        PropertyValue::Color(value) => format!(
            "RGBA({:.3}, {:.3}, {:.3}, {:.3})", value[0], value[1], value[2], value[3]
        ),
        PropertyValue::Strings(values) => values.join(", "),
        PropertyValue::Null => "—".into(),
    }
}

fn section_header(ui: &mut egui::Ui, title: &str, trailing: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::new()
        .fill(ui.visuals().faint_bg_color)
        .inner_margin(egui::Margin { left: 8, right: 8, top: 6, bottom: 6 })
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("▏").strong().color(Color32::from_rgb(222, 177, 86)));
                ui.label(egui::RichText::new(title).strong().size(13.0));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), trailing);
            });
        });
}

fn apply_cad_theme(ctx: &egui::Context, theme: usize) {
    let mut visuals = if theme == 2 { egui::Visuals::light() } else { egui::Visuals::dark() };
    // Pin the egui theme mode instead of following the OS preference: the
    // dark-industrial default must apply to panels too, not just the wgpu
    // viewport (the bug where the viewport came up dark but every panel
    // stayed white because egui was still on its Light theme slot).
    ctx.set_theme(if theme == 2 { egui::Theme::Light } else { egui::Theme::Dark });
    match theme {
        1 => {
            // Deep navy / blue-gray CAD workspace.
            visuals.panel_fill = Color32::from_rgb(20, 29, 43);
            visuals.window_fill = Color32::from_rgb(25, 37, 54);
            visuals.extreme_bg_color = Color32::from_rgb(12, 19, 31);
            visuals.faint_bg_color = Color32::from_rgb(31, 47, 67);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(24, 36, 52);
            visuals.widgets.noninteractive.fg_stroke.color = Color32::from_rgb(211, 222, 237);
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(34, 51, 72);
            visuals.widgets.inactive.fg_stroke.color = Color32::from_rgb(196, 211, 231);
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(46, 70, 98);
            visuals.widgets.active.bg_fill = Color32::from_rgb(45, 91, 135);
            visuals.selection.bg_fill = Color32::from_rgb(38, 91, 145);
            visuals.selection.stroke.color = Color32::from_rgb(125, 190, 244);
            visuals.window_stroke.color = Color32::from_rgb(54, 76, 103);
        }
        2 => {
            // Neutral engineering light theme.
            visuals.panel_fill = Color32::from_rgb(235, 239, 244);
            visuals.window_fill = Color32::from_rgb(250, 251, 253);
            visuals.extreme_bg_color = Color32::from_rgb(255, 255, 255);
            visuals.faint_bg_color = Color32::from_rgb(225, 231, 238);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(242, 245, 249);
            visuals.widgets.noninteractive.fg_stroke.color = Color32::from_rgb(45, 56, 70);
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(231, 236, 243);
            visuals.widgets.inactive.fg_stroke.color = Color32::from_rgb(48, 61, 78);
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(215, 228, 243);
            visuals.widgets.active.bg_fill = Color32::from_rgb(192, 215, 241);
            visuals.selection.bg_fill = Color32::from_rgb(190, 216, 245);
            visuals.selection.stroke.color = Color32::from_rgb(52, 112, 178);
            visuals.window_stroke.color = Color32::from_rgb(190, 199, 210);
        }
        _ => {
            // SolidCraft-inspired industrial graphite theme.
            visuals.panel_fill = Color32::from_rgb(23, 27, 34);
            visuals.window_fill = Color32::from_rgb(28, 33, 41);
            visuals.extreme_bg_color = Color32::from_rgb(17, 20, 26);
            visuals.faint_bg_color = Color32::from_rgb(34, 40, 49);
            visuals.widgets.noninteractive.bg_fill = Color32::from_rgb(27, 32, 40);
            visuals.widgets.noninteractive.fg_stroke.color = Color32::from_rgb(205, 212, 222);
            visuals.widgets.inactive.bg_fill = Color32::from_rgb(35, 42, 52);
            visuals.widgets.inactive.fg_stroke.color = Color32::from_rgb(190, 199, 212);
            visuals.widgets.hovered.bg_fill = Color32::from_rgb(48, 59, 73);
            visuals.widgets.active.bg_fill = Color32::from_rgb(56, 76, 98);
            visuals.selection.bg_fill = Color32::from_rgb(54, 83, 116);
            visuals.selection.stroke.color = Color32::from_rgb(132, 177, 224);
            visuals.window_stroke.color = Color32::from_rgb(53, 62, 75);
        }
    }
    ctx.set_visuals(visuals);
    for theme in [egui::Theme::Light, egui::Theme::Dark] {        ctx.style_mut_of(theme, |style| {
            style.spacing.item_spacing = Vec2::new(7.0, 5.0);
            style.spacing.button_padding = Vec2::new(9.0, 5.0);
        });
    }
}

/// A SolidCraft-style ribbon group: one row of large icon buttons (at most four
/// visible), no group background so the strip shares the UI color, and the
/// caption pinned at the bottom. The strip height is uniform; when the page
/// content is narrower than the viewport the panel simply shrinks (the viewport
/// moves up to fill the remaining space).
///
/// Every ribbon page must be composed from these groups. Mixing bare sliders or
/// checkboxes directly into the page-level `ui.horizontal` lets their intrinsic
/// width push the following buttons far to the right in the ribbon.
const RIBBON_GROUP_H: f32 = 78.0;
const RIBBON_BUTTON_H: f32 = 60.0;

/// Width of one ribbon button: sized to its caption (2–8 CJK glyphs) with tight
/// padding so a whole page fits on screen without horizontal scrolling.
fn ribbon_button_width(caption: &str) -> f32 {
    (caption.chars().count() as f32 * 11.5 + 18.0).clamp(54.0, 104.0)
}

/// Which part of a ribbon group is being rendered: the always-visible button
/// row, or the overflow dropdown that opens from the group caption.
#[derive(Clone, Copy, PartialEq, Eq)]
enum RibbonSection {
    Main,
    More,
}

fn ribbon_group(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    let mut add = Some(add);
    ribbon_group_impl(ui, title, false, &mut |ui, section| match section {
        RibbonSection::Main => {
            if let Some(add) = add.take() {
                add(ui);
            }
        }
        RibbonSection::More => {}
    });
}

fn ribbon_group_impl(
    ui: &mut egui::Ui,
    title: &str,
    has_more: bool,
    add: &mut dyn FnMut(&mut egui::Ui, RibbonSection),
) {
    ui.allocate_ui(egui::Vec2::new(0.0, RIBBON_GROUP_H), |ui| {
        ui.set_min_height(RIBBON_GROUP_H);
        ui.set_min_width(0.0);
        ui.spacing_mut().item_spacing = egui::vec2(2.0, 2.0);
        ui.vertical(|ui| {
            add(ui, RibbonSection::Main);
            // Caption row: pinned to the bottom. Groups with overflow commands
            // render the caption as a dropdown button.
            ui.with_layout(egui::Layout::bottom_up(egui::Align::Center), |ui| {
                if has_more {
                    ui.menu_button(
                        egui::RichText::new(format!("{title} ⌄")).size(10.5).weak(),
                        |ui| {
                            ui.spacing_mut().item_spacing = egui::vec2(2.0, 3.0);
                            add(ui, RibbonSection::More);
                        },
                    );
                } else {
                    ui.label(egui::RichText::new(title).size(10.5).weak());
                }
            });
        });
    });
}

/// A ribbon group entry rendered as a large button (same style as the 文件/视图
/// pages) whose command list opens in a bounded popup.
fn ribbon_popup_group(
    ui: &mut egui::Ui,
    title: &str,
    icon: &str,
    add: impl FnOnce(&mut egui::Ui),
) {
    ribbon_popup_button(ui, icon, title, title, add);
}

/// A flat ribbon button: transparent background, subtle hover/press feedback,
/// and a large icon line above a small caption line (icon\ntext). Single-line
/// labels render as one centred text.
fn ribbon_button(ui: &mut egui::Ui, label: &str, tip: &str) -> bool {
    ribbon_button_state(ui, label, tip, true)
}

/// Paint the shared ribbon face: one monochrome vector icon per caption (fixed
/// 22 px box, 1.7 px stroke — identical on every page: 文件/视图/拓扑识别/
/// 加工识别/工程图/帮助), plus the caption below. `icon` is only used to carry
/// the leading `✓` active marker; the glyph itself is chosen by caption so no
/// page falls back to differently-sized emoji glyphs.
fn paint_ribbon_face(ui: &egui::Ui, rect: egui::Rect, response: &egui::Response, label: &str, enabled: bool) {
    if !ui.is_rect_visible(rect) {
        return;
    }
    let visuals = ui.style().interact(&response);
    if response.is_pointer_button_down_on() {
        ui.painter().rect_filled(rect, 4.0, visuals.bg_fill);
    } else if response.hovered() {
        ui.painter().rect_filled(rect, 4.0, visuals.weak_bg_fill);
    }
    let (icon, text) = match label.split_once('\n') {
        Some((icon, text)) => (icon, text),
        None => ("", label),
    };
    let text_color = if enabled { visuals.text_color() } else { ui.visuals().weak_text_color() };
    if !icon.is_empty() {
        let center = egui::pos2(rect.center().x, rect.top() + 22.0);
        let p = ui.painter();
        let active = icon.starts_with('✓');
        let ink = if active { ui.visuals().selection.stroke.color } else { text_color };
        let s = 1.1_f32;
        let stroke = egui::Stroke::new(1.7, ink);
        if active { p.rect_filled(rect, 4.0, ui.visuals().selection.bg_fill.gamma_multiply(0.35)); }
        let q = |x: f32, y: f32| center + Vec2::new(x * s, y * s);
        let line = |a: (f32, f32), b: (f32, f32)| { p.line_segment([q(a.0, a.1), q(b.0, b.1)], stroke); };
        let poly = |pts: &[(f32, f32)]| {
            for w in pts.windows(2) { p.line_segment([q(w[0].0, w[0].1), q(w[1].0, w[1].1)], stroke); }
        };
        let rect_s = |x0: f32, y0: f32, x1: f32, y1: f32| {
            p.rect_stroke(egui::Rect::from_min_max(q(x0, y0), q(x1, y1)), 1.5, stroke, egui::StrokeKind::Middle);
        };
        let circle = |x: f32, y: f32, r: f32| { p.circle_stroke(q(x, y), r * s, stroke); };
        let arc = |cx: f32, cy: f32, r: f32, a0: f32, a1: f32, n: usize| {
            let mut prev = q(cx + r * a0.cos(), cy + r * a0.sin());
            for i in 1..=n {
                let a = a0 + (a1 - a0) * i as f32 / n as f32;
                let cur = q(cx + r * a.cos(), cy + r * a.sin());
                p.line_segment([prev, cur], stroke);
                prev = cur;
            }
        };
        let head = |x: f32, y: f32, dx: f32, dy: f32| {
            let len = (dx * dx + dy * dy).sqrt().max(1e-3);
            let (ux, uy) = (dx / len, dy / len);
            let bx = x - ux * 3.4;
            let by = y - uy * 3.4;
            p.line_segment([q(x, y), q(bx - uy * 2.6, by + ux * 2.6)], stroke);
            p.line_segment([q(x, y), q(bx + uy * 2.6, by - ux * 2.6)], stroke);
        };
        let arrow = |x0: f32, y0: f32, x1: f32, y1: f32| {
            line((x0, y0), (x1, y1));
            head(x1, y1, x1 - x0, y1 - y0);
        };
        let arc_arrow = |cx: f32, cy: f32, r: f32, a0: f32, a1: f32, n: usize| {
            arc(cx, cy, r, a0, a1, n);
            let dir = if a1 >= a0 { 1.0 } else { -1.0 };
            head(cx + r * a1.cos(), cy + r * a1.sin(), -a1.sin() * dir, a1.cos() * dir);
        };
        let cube = |fill: f32| {
            let pts = [q(0., -10.), q(9., -5.), q(9., 5.), q(0., 10.), q(-9., 5.), q(-9., -5.)];
            if fill > 0.0 { p.add(egui::Shape::convex_polygon(pts.to_vec(), ink.gamma_multiply(fill), stroke)); }
            for i in 0..6 { p.line_segment([pts[i], pts[(i + 1) % 6]], stroke); }
            for i in [1, 3, 5] { p.line_segment([center, pts[i]], stroke); }
        };
        match text {
            // 文件
            "打开" => {
                poly(&[(-10., -5.), (-4., -5.), (-1., -2.), (10., -2.), (10., 8.), (-10., 8.), (-10., -5.)]);
            }
            "导入" => {
                poly(&[(-10., -5.), (-4., -5.), (-1., -2.), (10., -2.), (10., 8.), (-10., 8.), (-10., -5.)]);
                arrow(0., -8., 0., 4.);
            }
            "保存" => {
                poly(&[(-8., -9.), (5., -9.), (9., -5.), (9., 9.), (-8., 9.), (-8., -9.)]);
                line((-5., -9.), (-5., -5.)); line((-5., -5.), (3., -5.)); line((3., -5.), (3., -9.));
                line((-4., 3.), (5., 3.)); line((-4., 3.), (-4., 9.)); line((5., 3.), (5., 9.));
            }
            "另存为" => {
                poly(&[(-10., -9.), (-1., -9.), (3., -5.), (3., 9.), (-10., 9.), (-10., -9.)]);
                line((-6., 3.), (0., 3.)); line((-6., 3.), (-6., 9.)); line((0., 3.), (0., 9.));
                arrow(6., 0., 4., 7.);
            }
            // 视图
            "正交" => {
                rect_s(-9., -8., 9., 8.);
                line((-9., 0.), (9., 0.)); line((0., -8.), (0., 8.));
            }
            "透视" => {
                poly(&[(-10., -7.), (10., -7.), (6., 7.), (-6., 7.), (-10., -7.)]);
                line((-9., 0.), (9., 0.)); line((0., -7.), (0., 7.));
            }
            "等轴测" => cube(0.0),
            "网格" => {
                for offset in [-6.0_f32, 0.0, 6.0] {
                    line((-10., offset * 0.5 - 4.), (10., offset * 0.5 + 5.));
                    line((offset, -9.), (offset, 9.));
                }
            }
            "平滑着色" => {
                p.circle_filled(center, 9.0 * s, ink.gamma_multiply(0.55));
                circle(0., 0., 9.0);
            }
            "自由着色" => {
                p.circle_filled(center, 9.0 * s, ink.gamma_multiply(0.45));
                circle(0., 0., 9.0);
                p.circle_filled(q(-3.0, -3.0), 3.0 * s, Color32::from_rgb(91, 185, 221));
            }
            "带边着色" => cube(0.25),
            "线框" => cube(0.0),
            "剖切" => {
                let corners = [q(-9., -8.), q(6., -8.), q(9., -5.), q(9., 8.), q(-6., 8.), q(-9., 5.)];
                for i in 0..6 { p.line_segment([corners[i], corners[(i + 1) % 6]], stroke); }
                p.line_segment([q(-11., 2.), q(10., -3.)], egui::Stroke::new(2.2, ink));
                p.circle_filled(q(-11., 2.), 2.0 * s, ink);
                p.circle_filled(q(10., -3.), 2.0 * s, ink);
            }
            "爆炸" => {
                for (x, y) in [(-7., -5.), (4., -7.), (-4., 5.)] {
                    let r = egui::Rect::from_min_size(q(x, y), Vec2::splat(6.0 * s));
                    p.rect_stroke(r, 1.0, stroke, egui::StrokeKind::Middle);
                }
                line((1., 1.), (9., 7.)); line((9., 7.), (5., 6.)); line((9., 7.), (7., 3.));
            }
            "清除高亮" => {
                circle(0., 0., 8.0);
                line((-5.7, 5.7), (5.7, -5.7));
            }
            // DFM 分析
            "开始分析" => {
                let pts = [q(-5., -7.), q(7., 0.), q(-5., 7.)];
                p.add(egui::Shape::convex_polygon(pts.to_vec(), ink.gamma_multiply(0.25), stroke));
                poly(&[(-5., -7.), (7., 0.), (-5., 7.), (-5., -7.)]);
            }
            "分析报告" => {
                poly(&[(-7., -9.), (3., -9.), (7., -5.), (7., 9.), (-7., 9.), (-7., -9.)]);
                line((3., -9.), (3., -5.)); line((3., -5.), (7., -5.));
                line((-4., -2.), (4., -2.)); line((-4., 2.), (4., 2.)); line((-4., 6.), (1., 6.));
            }
            "恢复内置" => {
                arc_arrow(0., 0., 8.5, -2.2, 4.2, 20);
                rect_s(-3., -3., 3., 3.);
            }
            "规则管理" => {
                circle(0., 0., 4.2);
                for i in 0..8 {
                    let a = i as f32 * std::f32::consts::FRAC_PI_4;
                    line((5.6 * a.cos(), 5.6 * a.sin()), (9.0 * a.cos(), 9.0 * a.sin()));
                }
            }
            // DFM 三维着色
            "严重等级" => {
                circle(0., 0., 8.5);
                line((0., -4.5), (0., 1.));
                p.circle_filled(q(0., 5.), 1.4 * s, ink);
            }
            "壁厚" => {
                line((-8., -5.), (8., -5.)); line((-8., 5.), (8., 5.));
                line((0., -5.), (0., 5.));
                head(0., -5., 0., -1.); head(0., 5., 0., 1.);
            }
            "拔模角" => {
                line((-8., 6.), (8., 6.));
                line((-8., 6.), (6., -6.));
                arc(-8., 6., 7.5, -0.71, 0., 8);
            }
            "倒扣区" => {
                line((-9., -3.), (9., -3.));
                poly(&[(-5., -3.), (-5., 2.), (5., 2.), (5., -3.)]);
                line((0., 2.), (0., 8.)); head(0., 8., 0., 1.);
            }
            "可达性" => {
                poly(&[(-7., -8.), (-7., 6.), (7., 6.), (7., -8.)]);
                line((0., -10.), (0., 2.)); head(0., 2., 0., 1.);
            }
            "无着色" => cube(0.0),
            // DFM 制造工艺
            "加工" => {
                line((-2.5, -10.), (-2.5, 0.)); line((2.5, -10.), (2.5, 0.));
                poly(&[(-2.5, 0.), (0., 5.), (2.5, 0.)]);
                poly(&[(-9., 5.), (9., 5.), (9., 9.), (-9., 9.), (-9., 5.)]);
            }
            "注塑" => {
                poly(&[(-9., -5.), (-3., -5.), (-3., 6.), (-9., 6.), (-9., -5.)]);
                poly(&[(3., -5.), (9., -5.), (9., 6.), (3., 6.), (3., -5.)]);
                arrow(0., -10., 0., 3.);
            }
            "钣金" => {
                poly(&[(-8., -8.), (-4.5, -8.), (-4.5, 5.), (8., 5.), (8., 8.), (-8., 8.), (-8., -8.)]);
            }
            "增材制造" => {
                poly(&[(-3., -10.), (3., -10.), (0., -5.), (-3., -10.)]);
                line((-8., 0.), (8., 0.)); line((-8., 4.), (8., 4.)); line((-8., 8.), (8., 8.));
            }
            "熔模" => {
                poly(&[(-4.5, -1.), (0., -9.), (4.5, -1.)]);
                arc(0., -1., 4.5, 0., std::f32::consts::PI, 12);
                poly(&[(-8., 5.), (-3., 5.), (-3., 8.), (3., 8.), (3., 5.), (8., 5.), (8., 9.), (-8., 9.), (-8., 5.)]);
            }
            "导出报告" => {
                poly(&[(-7., -9.), (3., -9.), (7., -5.), (7., 9.), (-7., 9.), (-7., -9.)]);
                line((3., -9.), (3., -5.)); line((3., -5.), (7., -5.));
                arrow(0., 6., 0., -4.);
            }
            // 拓扑识别 / 加工识别 / AAG-rs AI 引擎
            // AI 评估预测
            "开始评估" => {
                rect_s(-8., -8., 8., 8.);
                for x in [-4.0_f32, 0.0, 4.0] {
                    line((x, -8.), (x, -11.)); line((x, 8.), (x, 11.));
                    line((-8., x), (-11., x)); line((8., x), (11., x));
                }
                let pts = [q(-3., -4.5), q(4.5, 0.), q(-3., 4.5)];
                p.add(egui::Shape::convex_polygon(pts.to_vec(), ink.gamma_multiply(0.25), stroke));
                poly(&[(-3., -4.5), (4.5, 0.), (-3., 4.5), (-3., -4.5)]);
            }
            "模型管理" => {
                for (y, knob) in [(-6.0_f32, -3.0_f32), (0.0, 4.0), (6.0, -1.0)] {
                    line((-10., y), (10., y));
                    p.circle_filled(q(knob, y), 2.6 * s, ui.visuals().panel_fill);
                    circle(knob, y, 2.6);
                }
            }
            "工艺推荐" => {
                for (i, h) in [0.35_f32, 0.65, 1.0].iter().enumerate() {
                    let x = -8.0 + i as f32 * 6.5;
                    let top = 8.0 - 15.0 * h;
                    rect_s(x, top, x + 4.2, 8.);
                }
                poly(&[(-9., -7.), (-6.5, -9.5), (-4., -7.)]);
            }
            "面级工艺" => {
                poly(&[(-9., -7.), (9., -7.), (9., 7.), (-9., 7.), (-9., -7.)]);
                line((-9., -7.), (1., 1.)); line((9., -7.), (1., 1.));
                line((1., 1.), (1., 7.));
                p.circle_filled(q(1.0, 1.0), 2.0 * s, ink);
            }
            "工艺着色" => {
                cube(0.30);
                p.circle_filled(q(-10.0, 9.0), 2.2 * s, ink);
                p.circle_filled(q(-5.5, 10.5), 2.2 * s, ink.gamma_multiply(0.55));
                p.circle_filled(q(10.0, 9.0), 2.2 * s, ink.gamma_multiply(0.35));
            }
            "折弯评估" => {
                poly(&[(-9., 8.), (-9., 1.), (8., 1.), (8., -4.)]);
                poly(&[(-9., 1.), (-2., -3.), (8., 1.)]);
                arc(-2.0, 1.0, 5.0, 0.65, 2.2, 10);
            }
            "碰撞预测" => {
                poly(&[(-9., -2.), (-2., -8.)]);
                poly(&[(2., -8.), (9., -2.)]);
                line((-2., -8.), (2., -8.));
                circle(0., 4., 5.5);
                line((0., 1.5), (0., 4.5));
                p.circle_filled(q(0.0, 6.8), 0.9 * s, ink);
            }
            "展开评估" => {
                poly(&[(-9., -6.), (0., -6.), (0., 4.), (-9., 4.), (-9., -6.)]);
                poly(&[(0., -6.), (9., 1.), (9., -2.)]);
                arc_arrow(0.0, 4.0, 4.5, 0.2, 1.3, 8);
            }
            "CNC时间" => {
                circle(0., 0., 9.0);
                line((0., 0.), (0., -5.5)); line((0., 0.), (4.0, 2.2));
                p.circle_filled(center, 1.4 * s, ink);
            }
            "增材时间" => {
                for (i, y) in [5.0_f32, 0.5, -4.0].iter().enumerate() {
                    let w = 7.0 - i as f32 * 1.6;
                    line((-w, *y), (w, *y));
                }
                circle(5.5, 6.0, 4.5);
                line((5.5, 6.0), (5.5, 3.5)); line((5.5, 6.0), (7.5, 7.0));
            }
            "残余应力" => {
                rect_s(-9., -8., 9., 8.);
                let mut prev = q(-7.0, 0.0);
                for i in 1..=14 {
                    let x = -7.0 + i as f32 * 1.0;
                    let y = (x * 0.9).sin() * 3.2;
                    let cur = q(x, y);
                    p.line_segment([prev, cur], stroke);
                    prev = cur;
                }
                arrow(-7., -6., -7., -2.5); arrow(7., 6., 7., 2.5);
            }
            "铺粉风险" => {
                line((-9., 5.), (9., 5.));
                poly(&[(-6., 5.), (-6., 1.), (6., 1.), (6., 5.)]);
                arrow(0., 0., 0., 6.);
                line((-9., -4.), (9., -4.));
                for x in [-6.0_f32, -2.0, 2.0, 6.0] { p.circle_filled(q(x, -6.5), 1.3 * s, ink.gamma_multiply(0.6)); }
            }
            "评估结果" => {
                poly(&[(-7., -9.), (7., -9.), (7., 9.), (-7., 9.), (-7., -9.)]);
                line((-4., 1.), (-1., 4.)); line((-1., 4.), (4., -2.));
                line((-4., -4.), (4., -4.));
            }
            "结果对比" => {
                rect_s(-10., -8., -1., 8.);
                rect_s(1., -8., 10., 8.);
                line((0., -6.), (0., 6.));
                line((-8., -3.), (-3., -3.)); line((-8., 1.), (-3., 1.));
                line((3., -4.), (8., -4.)); line((3., 0.), (8., 0.)); line((3., 4.), (8., 4.));
            }
            "识别 B-Rep" | "识别中…" | "识别加工特征" | "AAG 识别" | "AAG 识别中…" | "AAG 结果" | "AI 类别" => {
                circle(-1., -1., 6.5);
                line((4., 4.), (9., 9.));
                rect_s(-3.5, -3.5, 1.5, 1.5);
            }
            "实体与结构" => cube(0.0),
            "曲面类型" => {
                poly(&[(-10., 3.), (-5., -4.), (0., 0.), (5., -5.), (10., 1.)]);
                poly(&[(-10., 8.), (-5., 1.), (0., 5.), (5., 0.), (10., 6.)]);
            }
            "曲线类型" => {
                poly(&[(-10., 5.), (-6., -4.), (-1., 2.), (4., -5.), (10., 4.)]);
            }
            "边界与轮廓" => {
                poly(&[(-9., -4.), (-4., -8.), (6., -8.), (9., -3.), (9., 5.), (2., 8.), (-6., 8.), (-9., 3.), (-9., -4.)]);
                rect_s(-3., -2., 3., 3.);
            }
            "面邻接与二面角" => {
                line((0., 0.), (9., -6.)); line((0., 0.), (9., 6.)); line((0., 0.), (-9., 0.));
                arc(0., 0., 6.0, -0.588, 0.588, 8);
            }
            "几何关系" => {
                line((-8., -6.), (8., -6.)); line((-8., 6.), (8., 6.));
                line((0., -6.), (0., 6.)); head(0., 6., 0., 1.); head(0., -6., 0., -1.);
            }
            "过渡特征" => {
                poly(&[(-9., 9.), (-9., -1.)]);
                arc(-2., -1., 7.0, std::f32::consts::PI, 1.5 * std::f32::consts::PI, 10);
                poly(&[(-2., -8.), (9., -8.)]);
            }
            "孔类" => {
                circle(0., 0., 6.0);
                line((-10., 0.), (10., 0.)); line((0., -10.), (0., 10.));
            }
            "轴类" => {
                rect_s(-9., -4., 9., 4.);
                line((-10., 0.), (10., 0.));
            }
            "槽类" => {
                line((-6., -4.), (6., -4.)); line((-6., 4.), (6., 4.));
                arc(-6., 0., 4.0, 1.5708, 4.7124, 8);
                arc(6., 0., 4.0, -1.5708, 1.5708, 8);
            }
            "型腔类" => {
                rect_s(-9., -7., 9., 7.);
                rect_s(-5., -3., 5., 3.);
            }
            "凸台/台阶" => {
                poly(&[(-9., 8.), (-9., 1.), (-3., 1.), (-3., -4.), (3., -4.), (3., -8.), (9., -8.)]);
                line((-9., 8.), (9., 8.));
            }
            "倒角/圆角" => {
                poly(&[(-4., 8.), (-4., -2.)]);
                arc(2., -2., 6.0, std::f32::consts::PI, 1.5 * std::f32::consts::PI, 10);
                poly(&[(2., -8.), (8., -8.), (8., 8.), (-4., 8.)]);
            }
            "阵列/重复" => {
                for (x, y) in [(-5., -5.), (5., -5.), (-5., 5.), (5., 5.)] {
                    p.circle_stroke(q(x, y), 2.6 * s, stroke);
                }
            }
            "薄壁/其他" => {
                poly(&[(-8., 6.), (-8., -6.), (8., -6.), (8., -3.), (-5., -3.), (-5., 3.), (8., 3.), (8., 6.), (-8., 6.)]);
            }
            // 工程图
            "新建" => {
                poly(&[(-7., -9.), (3., -9.), (7., -5.), (7., 9.), (-7., 9.), (-7., -9.)]);
                line((0., -4.), (0., 4.)); line((-4., 0.), (4., 0.));
            }
            "重置" => arc_arrow(0., 0., 8.0, -2.0, 4.1, 18),
            "撤销" => arc_arrow(0., 0., 8.0, 0.6, 3.6, 14),
            "重做" => arc_arrow(0., 0., 8.0, 2.54, -0.46, 14),
            "自动出图" => {
                rect_s(-9., -8., 9., 8.);
                p.rect_filled(egui::Rect::from_min_max(q(-4., -3.5), q(4., 3.5)), 1.5, ink);
            }
            "基本视图" => {
                rect_s(-9., -8., 9., 8.);
                rect_s(-5., -4., 5., 4.);
            }
            "投影视图" => {
                rect_s(-10., -7., -4., 7.);
                rect_s(2., -4., 9., 4.);
                arrow(-3., 0., 4.5, 0.);
            }
            "自动标注" => {
                line((-8., -2.), (-8., 8.)); line((8., -2.), (8., 8.));
                line((-8., 3.), (8., 3.));
                head(-8., 3., -1., 0.); head(8., 3., 1., 0.);
            }
            "手动标注" => {
                poly(&[(-9., 9.), (-6., 2.), (4., -8.), (8., -4.), (-2., 6.), (-9., 9.)]);
                line((-6., 2.), (-2., 6.));
            }
            "视图属性" => {
                line((-9., -6.), (9., -6.)); line((-9., 0.), (9., 0.)); line((-9., 6.), (9., 6.));
                p.circle_filled(q(-3., -6.), 2.4 * s, ink);
                p.circle_filled(q(4., 0.), 2.4 * s, ink);
                p.circle_filled(q(-1., 6.), 2.4 * s, ink);
            }
            "视图对齐" => {
                line((-9., -10.), (-9., 10.));
                rect_s(-6., -8., 3., -2.);
                rect_s(-6., 2., 8., 8.);
            }
            "导出当前" => {
                poly(&[(-8., 3.), (-8., 8.), (8., 8.), (8., 3.)]);
                arrow(0., -9., 0., 10.);
            }
            "批量导出" => {
                poly(&[(-9., 4.), (-9., 8.), (9., 8.), (9., 4.)]);
                arrow(-4.5, -8., 0., 8.);
                arrow(4.5, -8., 0., 8.);
            }
            "导出格式" => {
                line((-9., -7.), (3., -7.)); line((-9., -1.), (3., -1.)); line((-9., 5.), (3., 5.));
                arrow(7., -7., 0., 12.);
            }
            "出图样式" => {
                for i in 0..8 {
                    let a = i as f32 * std::f32::consts::FRAC_PI_4;
                    line((6.2 * a.cos(), 6.2 * a.sin()), (9.2 * a.cos(), 9.2 * a.sin()));
                }
                circle(0., 0., 4.8);
            }
            // 帮助
            "帮助" => { p.text(center, egui::Align2::CENTER_CENTER, "?", egui::FontId::proportional(20.0), ink); }
            "关于" => {
                circle(0., 0., 8.5);
                p.text(center + Vec2::new(0.0, 0.5), egui::Align2::CENTER_CENTER, "i", egui::FontId::proportional(17.0), ink);
            }
            "运行日志" => {
                for y in [-6.0_f32, 0.0, 6.0] {
                    p.circle_filled(q(-7., y), 1.3 * s, ink);
                    line((-3., y), (9., y));
                }
            }
            _ => {
                p.text(center, egui::Align2::CENTER_CENTER, icon, egui::FontId::proportional(20.0), ink);
            }
        }
        if !text.is_empty() {
            ui.painter().text(
                egui::pos2(rect.center().x, rect.bottom() - 10.5),
                egui::Align2::CENTER_CENTER, text,
                egui::FontId::proportional(11.0), text_color,
            );
        }
    } else {
        ui.painter().text(
            rect.center(), egui::Align2::CENTER_CENTER, text,
            egui::FontId::proportional(12.5), text_color,
        );
    }
}

fn ribbon_button_state(ui: &mut egui::Ui, label: &str, tip: &str, enabled: bool) -> bool {
    let caption = label.split_once('\n').map_or(label, |(_, text)| text);
    let sense = if enabled { egui::Sense::click() } else { egui::Sense::hover() };
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(ribbon_button_width(caption), RIBBON_BUTTON_H),
        sense,
    );
    paint_ribbon_face(ui, rect, &response, label, enabled);
    let response = response.on_hover_text(tip);
    if enabled { response.clicked() } else { false }
}

/// Large ribbon button with a popup menu, using the same face metric as
/// `ribbon_button` (icon above caption).
fn ribbon_popup_button(
    ui: &mut egui::Ui,
    icon: &str,
    caption: &str,
    tip: &str,
    add: impl FnOnce(&mut egui::Ui),
) {
    let label = format!("{icon}\n{caption}");
    let (rect, response) = ui.allocate_exact_size(
        egui::vec2(ribbon_button_width(caption), RIBBON_BUTTON_H),
        egui::Sense::click(),
    );
    paint_ribbon_face(ui, rect, &response, &label, true);
    let response = response.on_hover_text(tip);
    egui::Popup::menu(&response).show(|ui| {
        ui.set_min_width(224.0);
        ui.set_max_width(280.0);
        egui::ScrollArea::vertical()
            .max_height(420.0)
            .auto_shrink([false, true])
            .show(ui, |ui| add(ui));
    });
}

/// Apply a drafting-style preset (line widths, text height, projection angle).
/// This only presets Drafton options; standards conformity must be verified separately.
/// Derive the associated projection view direction from a base view and a
/// paper-space drag side. First-angle placement mirrors the viewing direction;
/// third-angle uses the drag direction directly.
fn associated_projection_kind(
    base: &drawing_workspace::ViewObject,
    side: drawing_workspace::ProjectionSide,
    first_angle: bool,
) -> (ProjectionView, Option<([f64; 3], [f64; 3])>) {
    let (x_axis, y_axis) = base.basis();
    let dir = side.vector();
    let rotation = (-base.rotation_deg).to_radians();
    let (sin, cos) = rotation.sin_cos();
    let lx = dir[0] * cos - dir[1] * sin;
    let ly = dir[0] * sin + dir[1] * cos;
    let mut toward = [
        x_axis[0] * lx + y_axis[0] * ly,
        x_axis[1] * lx + y_axis[1] * ly,
        x_axis[2] * lx + y_axis[2] * ly,
    ];
    if first_angle { toward = toward.map(|value| -value); }
    let length = (toward[0] * toward[0] + toward[1] * toward[1] + toward[2] * toward[2]).sqrt();
    if !length.is_finite() || length <= 1e-9 { return (ProjectionView::Custom, None); }
    toward = toward.map(|value| value / length);
    for kind in ProjectionView::SIX {
        let (target, _) = kind.camera();
        if target[0] * toward[0] + target[1] * toward[1] + target[2] * toward[2] > 0.999 {
            return (kind, None);
        }
    }
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let up = if dot(y_axis, toward).abs() > 0.9 { x_axis } else { y_axis };
    (ProjectionView::Custom, Some((toward, up)))
}

fn apply_drawing_preset(options: &mut SheetOptions, preset: usize) {
    match preset {
        0 => {
            options.first_angle = true;
            options.outline_mm = 0.5;
            options.thin_mm = 0.25;
            options.annotation_text_mm = 3.5;
            options.annotation_stroke_mm = 0.25;
            options.hidden_dash_mm = 3.0;
            options.hidden_gap_mm = 1.5;
            options.hatch_angle_deg = 45.0;
            options.hatch_spacing_mm = 3.0;
            options.style.dimension_decimals = 2;
            options.style.dimension_trim_zeros = true;
            options.style.general_tolerance = "GB/T 1804-m".into();
            options.style.fit_note = "GB/T 1800.2".into();
            options.style.roughness_ra = 3.2;
            options.template = "GB/T 企业图框".into();
        }
        1 => {
            options.first_angle = true;
            options.outline_mm = 0.5;
            options.thin_mm = 0.25;
            options.annotation_text_mm = 3.5;
            options.annotation_stroke_mm = 0.25;
            options.hidden_dash_mm = 4.0;
            options.hidden_gap_mm = 2.0;
            options.hatch_angle_deg = 45.0;
            options.hatch_spacing_mm = 3.0;
            options.style.dimension_decimals = 2;
            options.style.dimension_trim_zeros = true;
            options.style.general_tolerance = "ISO 2768-m".into();
            options.style.fit_note = "ISO 286-2".into();
            options.style.roughness_ra = 3.2;
            options.template = "ISO 图框".into();
        }
        _ => {
            options.first_angle = false;
            options.outline_mm = 0.6;
            options.thin_mm = 0.3;
            options.annotation_text_mm = 3.0;
            options.annotation_stroke_mm = 0.3;
            options.hidden_dash_mm = 3.0;
            options.hidden_gap_mm = 1.5;
            options.hatch_angle_deg = 45.0;
            options.hatch_spacing_mm = 3.0;
            options.style.dimension_decimals = 2;
            options.style.dimension_trim_zeros = true;
            options.style.general_tolerance = "ASME Y14.5-2018".into();
            options.style.fit_note = String::new();
            options.style.roughness_ra = 1.6;
            options.template = "ASME 图框".into();
        }
    }
}

impl eframe::App for MyCadApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // Returning from a drawing sheet (including after a batch run) must
        // rebuild the 3D GPU scene and camera uniform; otherwise the viewport
        // could be left showing an empty gray canvas.
        let drawing_active = self.drawing_workspace.active.is_some();
        if drawing_active {
            let (undo, redo) = ui.input(|i| {
                let command = i.modifiers.command || i.modifiers.ctrl;
                let undo = command && i.key_pressed(egui::Key::Z) && !i.modifiers.shift;
                let redo = command && (i.key_pressed(egui::Key::Y) || (i.modifiers.shift && i.key_pressed(egui::Key::Z)));
                (undo, redo)
            });
            if undo && self.drawing_workspace.undo() { self.status = "已撤销".into(); }
            if redo && self.drawing_workspace.redo() { self.status = "已重做".into(); }
        }
        if self.was_in_drawing && !drawing_active {
            self.gpu_dirty_models.fill(true);
            self.geometry_dirty = true;
            self.render_dirty = true;
        }
        self.was_in_drawing = drawing_active;
        self.poll_step_load(ui.ctx());
        self.poll_ai_background(ui.ctx());
        self.poll_feature_recognition(ui.ctx());
        self.poll_aag_recognition(ui.ctx());
        self.poll_drawing_job(ui.ctx());
        self.poll_sheet(ui.ctx());
        self.poll_batch_sheets(ui.ctx());
        self.poll_projection_view(ui.ctx());
        self.capture_regression(ui.ctx());
        egui::Panel::top("ribbon").resizable(false).show(ui, |ui| {
            egui::Frame::new()
                .fill(ui.visuals().panel_fill)
                .inner_margin(egui::Margin { left: 10, right: 10, top: 3, bottom: 0 })
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for (index, label) in ["文件", "视图", "拓扑识别", "加工识别", "DFM 分析", "AI 评估预测", "工程图", "帮助"].iter().enumerate() {
                            let selected = self.ribbon_tab == index;
                            let color = if selected { Color32::from_rgb(112, 177, 235) } else { ui.visuals().text_color() };
                            if ui.add_sized([104.0, 29.0],
                                egui::Button::new(egui::RichText::new(*label).size(14.0).color(color).strong())
                                    .fill(if selected { Color32::from_rgb(48, 82, 119) } else { Color32::TRANSPARENT })
                                    .stroke(egui::Stroke::NONE)
                                    .corner_radius(5.0)
                            ).clicked() { self.ribbon_tab = index; }
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            egui::ComboBox::from_id_salt("mycad_theme_selector")
                                .selected_text(["深色·工业", "深色·蓝灰", "浅色·工程"][self.theme.min(2)])
                                .width(116.0)
                                .show_ui(ui, |ui| {
                                    for (value, label) in [(0, "深色·工业"), (1, "深色·蓝灰"), (2, "浅色·工程")] {
                                        if ui.selectable_value(&mut self.theme, value, label).changed() {
                                            apply_cad_theme(ui.ctx(), self.theme);
                                            self.render_dirty = true;
                                        }
                                    }
                                });
                            ui.separator();
                            let filename = self.current_file.as_ref()
                                .and_then(|path| path.file_name())
                                .and_then(|name| name.to_str())
                                .unwrap_or("未加载文件");
                            ui.add_sized([220.0, 26.0],
                                egui::Label::new(egui::RichText::new(filename).weak().size(11.0)).truncate());

                        });
                    });
                });
            egui::Frame::new()
                .fill(ui.visuals().panel_fill)
                .inner_margin(egui::Margin { left: 12, right: 12, top: 4, bottom: 2 })
                .show(ui, |ui| {
                    egui::ScrollArea::horizontal().auto_shrink([false, false])
                        .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing = egui::vec2(4.0, 4.0);
                            // Recognition is split into two independent pages:
                            // exact B-Rep topology/geometry and semantic machining features.
                            // Only commands live here; detailed evidence stays in the properties panel.
                            // detailed parameters live in the contextual task panel on the right.
                            match self.ribbon_tab {
                                0 => {
                                    ribbon_group(ui, "文档", |ui| {
                                        ui.horizontal(|ui| {
                                            for (icon, label, action) in [
                                                ("📂", "打开", 0_u8),
                                                ("💾", "保存", 1),
                                                ("📑", "另存为", 2),
                                                ("📥", "导入", 3),
                                            ] {
                                                if ribbon_button(ui, &format!("{icon}\n{label}"), label) {
                                                    match action {
                                                        0 => self.open_step(),       // OCCT STEP 路线
                                                        1 => self.save_step(),
                                                        2 => self.save_step_as(),
                                                        _ => self.import_file(),      // cad-IR 统一路线（10 种格式）
                                                    }
                                                }
                                            }
                                        });
                                    });
                                }
                                1 => {
                                    // 视图 — projection, display style, sets.
                                    ribbon_group(ui, "投影", |ui| {
                                        ui.horizontal(|ui| {
                                            let ortho_icon = if self.camera.orthographic { "✓🧊" } else { "🧊" };
                                            if ribbon_button(ui, &format!("{ortho_icon}\n正交"), "正交投影（平行光线，无近大远小）") {
                                                self.camera.orthographic = true;
                                                self.render_dirty = true;
                                            }
                                            let persp_icon = if self.camera.orthographic { "📷" } else { "✓📷" };
                                            if ribbon_button(ui, &format!("{persp_icon}\n透视"), "透视投影（近大远小）") {
                                                self.camera.orthographic = false;
                                                self.render_dirty = true;
                                            }
                                            if ribbon_button(ui, "📐\n等轴测", "切换到等轴测视图") {
                                                self.set_standard_view("Iso");
                                            }
                                            let grid_icon = if self.show_grid { "✓▦" } else { "▦" };
                                            if ribbon_button(ui, &format!("{grid_icon}\n网格"), "显示或隐藏世界网格") {
                                                self.show_grid = !self.show_grid;
                                                self.grid_dirty = true;
                                                self.geometry_dirty = true;
                                                self.render_dirty = true;
                                            }
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "显示样式", |ui| {
                                        ui.horizontal(|ui| {
                                            for (label, base_icon, mode) in [
                                                ("平滑着色", "●", DisplayMode::Shaded),
                                                ("自由着色", "◉", DisplayMode::FreeShaded),
                                                ("带边着色", "▣", DisplayMode::ShadedWithEdges),
                                                ("线框", "▦", DisplayMode::Wireframe),
                                            ] {
                                                let icon = if self.display_mode == mode { format!("✓{base_icon}") } else { base_icon.to_string() };
                                                if ribbon_button(ui, &format!("{icon}\n{label}"), "切换显示样式") {
                                                    self.display_mode = mode;
                                                    self.render_dirty = true;
                                                }
                                            }
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "查看", |ui| {
                                        ui.horizontal(|ui| {
                                            let section_icon = if self.section_box.is_some() { "✓◫" } else { "◫" };
                                            if ribbon_button(ui, &format!("{section_icon}\n剖切"), "显示世界包围盒；拖拽六个面进行剖切") {
                                                self.section_box = if self.section_box.is_some() {
                                                    None
                                                } else {
                                                    self.model_bounds().map(|(a,b)| ([a.x,a.y,a.z],[b.x,b.y,b.z]))
                                                };
                                                self.render_dirty = true;
                                            }
                                            let explode_icon = if self.explode > 0.0 { "✓▧" } else { "▧" };
                                            if ribbon_button(ui, &format!("{explode_icon}\n爆炸"), "爆开装配；再次点击复位") {
                                                self.explode = if self.explode > 0.0 { 0.0 } else { 1.0 };
                                                self.section_box = None;
                                                self.mark_all_models_dirty();
                                                self.fit_all();
                                            }
                                        });
                                    });
                                    ui.separator();
                                }
                                2 => {
                                    // 拓扑识别：与文件/视图一致的 Ribbon 大按钮风格。
                                    ribbon_group(ui, "识别控制", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(
                                                ui,
                                                &format!("▣\n{}", if self.feature_running { "识别中…" } else { "识别 B-Rep" }),
                                                "执行精确 B-Rep 拓扑与加工特征联合分析；Mesh-only / Faceted-only 几何跳过。",
                                            ) {
                                                self.start_feature_recognition();
                                            }
                                            if ribbon_button(ui, "⌫\n清除高亮", "清除识别产生的全部模型、Face 和 Edge 高亮。") {
                                                self.clear_feature_highlights();
                                            }
                                        });
                                    });
                                    ui.separator();
                                    let topology_groups: &[(&str, &[topology_features::TopoGeomFeatureKind])] = &[
                                        ("实体与结构", &[
                                            topology_features::TopoGeomFeatureKind::Vertex,
                                            topology_features::TopoGeomFeatureKind::Shell,
                                            topology_features::TopoGeomFeatureKind::Solid,
                                            topology_features::TopoGeomFeatureKind::Region,
                                            topology_features::TopoGeomFeatureKind::Body,
                                            topology_features::TopoGeomFeatureKind::Compound,
                                        ]),
                                        ("曲面类型", &[
                                            topology_features::TopoGeomFeatureKind::PlaneFace,
                                            topology_features::TopoGeomFeatureKind::CylinderFace,
                                            topology_features::TopoGeomFeatureKind::ConeFace,
                                            topology_features::TopoGeomFeatureKind::SphereFace,
                                            topology_features::TopoGeomFeatureKind::TorusFace,
                                            topology_features::TopoGeomFeatureKind::BSplineFace,
                                            topology_features::TopoGeomFeatureKind::OtherSurfaceFace,
                                        ]),
                                        ("曲线类型", &[
                                            topology_features::TopoGeomFeatureKind::LineEdge,
                                            topology_features::TopoGeomFeatureKind::CircleEdge,
                                            topology_features::TopoGeomFeatureKind::EllipseEdge,
                                            topology_features::TopoGeomFeatureKind::BSplineEdge,
                                            topology_features::TopoGeomFeatureKind::OtherCurveEdge,
                                        ]),
                                        ("边界与轮廓", &[
                                            topology_features::TopoGeomFeatureKind::OuterLoop,
                                            topology_features::TopoGeomFeatureKind::InnerLoop,
                                            topology_features::TopoGeomFeatureKind::OpenLoop,
                                            topology_features::TopoGeomFeatureKind::ClosedWire,
                                            topology_features::TopoGeomFeatureKind::OpenWire,
                                        ]),
                                        ("面邻接与二面角", &[
                                            topology_features::TopoGeomFeatureKind::BoundaryEdge,
                                            topology_features::TopoGeomFeatureKind::SeamEdge,
                                            topology_features::TopoGeomFeatureKind::ManifoldEdge,
                                            topology_features::TopoGeomFeatureKind::NonManifoldEdge,
                                            topology_features::TopoGeomFeatureKind::ConvexEdge,
                                            topology_features::TopoGeomFeatureKind::ConcaveEdge,
                                            topology_features::TopoGeomFeatureKind::SmoothEdge,
                                            topology_features::TopoGeomFeatureKind::UnknownDihedralEdge,
                                            topology_features::TopoGeomFeatureKind::ConvexFacePair,
                                            topology_features::TopoGeomFeatureKind::ConcaveFacePair,
                                            topology_features::TopoGeomFeatureKind::SmoothFacePair,
                                            topology_features::TopoGeomFeatureKind::UnknownDihedralFacePair,
                                        ]),
                                        ("几何关系", &[
                                            topology_features::TopoGeomFeatureKind::CoaxialFaces,
                                            topology_features::TopoGeomFeatureKind::SameDiameterCoaxialFaces,
                                            topology_features::TopoGeomFeatureKind::CoplanarFaces,
                                            topology_features::TopoGeomFeatureKind::ParallelFaces,
                                            topology_features::TopoGeomFeatureKind::PerpendicularFaces,
                                            topology_features::TopoGeomFeatureKind::ParallelAxes,
                                            topology_features::TopoGeomFeatureKind::PerpendicularAxes,
                                            topology_features::TopoGeomFeatureKind::AxisParallelToPlane,
                                            topology_features::TopoGeomFeatureKind::AxisNormalToPlane,
                                        ]),
                                        ("过渡特征", &[
                                            topology_features::TopoGeomFeatureKind::VerifiedFilletFace,
                                            topology_features::TopoGeomFeatureKind::VerifiedChamferFace,
                                        ]),
                                    ];
                                    let topology_group_icons = ["◇", "▦", "⌁", "⌑", "⇄", "∥", "◌"];
                                    ribbon_group(ui, "识别类别（点击定位并高亮）", |ui| {
                                        ui.horizontal(|ui| {
                                            for (group_index, (title, kinds)) in topology_groups.iter().enumerate() {
                                                let items = kinds.iter().map(|kind| {
                                                    let count = self.geometry_topology_results.iter()
                                                        .flat_map(|result| result.topo_features.iter())
                                                        .filter(|feature| feature.kind == *kind).count();
                                                    (format!("{} ({})", kind.label(), count),
                                                     format!("{}：{} 项 B-Rep 拓扑识别结果；点击定位并高亮。", kind.label(), count))
                                                }).collect::<Vec<_>>();
                                                ribbon_popup_button(
                                                    ui,
                                                    topology_group_icons[group_index],
                                                    title,
                                                    &format!("{title}：B-Rep 拓扑识别类别（点击定位并高亮）"),
                                                    |popup| {
                                                        for (index, (label, tip)) in items.iter().enumerate() {
                                                            if popup.add_sized([208.0, 27.0],
                                                                egui::Button::new(egui::RichText::new(label).size(11.0)))
                                                                .on_hover_text(tip).clicked()
                                                            {
                                                                if let Some(kind) = kinds.get(index) {
                                                                    self.set_topology_kind_highlight(*kind);
                                                                }
                                                                popup.close();
                                                            }
                                                        }
                                                    },
                                                );
                                            }
                                        });
                                    });
                                }
                                3 => {
                                    // 加工识别：与文件/视图一致的 Ribbon 大按钮风格。
                                    ribbon_group(ui, "识别控制", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(
                                                ui,
                                                &format!("▣\n{}", if self.feature_running { "识别中…" } else { "识别加工特征" }),
                                                "运行精确 B-Rep 加工特征识别；同时生成拓扑识别结果。",
                                            ) {
                                                self.start_feature_recognition();
                                            }
                                            if ribbon_button(ui, "⌫\n清除高亮", "清除识别产生的全部模型、Face 和 Edge 高亮。") {
                                                self.clear_feature_highlights();
                                            }
                                        });
                                    });
                                    ui.separator();
                                    let machining_groups = legacy_quiddity::MACHINING_MENU_GROUPS;
                                    let machining_group_icons = ["◉", "↕", "⇆", "▤", "▥", "⌁", "▦", "◇"];
                                    ribbon_group(ui, "识别类别（点击定位并高亮）", |ui| {
                                        ui.horizontal(|ui| {
                                            for (group_index, (title, families)) in machining_groups.iter().enumerate() {
                                                let items = families.iter().map(|family| {
                                                    let count = self.feature_results.iter()
                                                        .filter(|item| legacy_quiddity::machining_selector_matches(family, &item.feature.family, &item.feature.parameters)).count();
                                                    (format!("{} ({})", legacy_quiddity::family_label(*family), count),
                                                     format!("{}：{} 项原版记录；子类可重叠，点击高亮对应记录。", legacy_quiddity::family_label(*family), count))
                                                }).collect::<Vec<_>>();
                                                ribbon_popup_button(
                                                    ui,
                                                    machining_group_icons[group_index],
                                                    title,
                                                    &format!("{title}：加工特征类别（点击定位并高亮）"),
                                                    |popup| {
                                                        for (index, (label, tip)) in items.iter().enumerate() {
                                                            if popup.add_sized([208.0, 27.0],
                                                                egui::Button::new(egui::RichText::new(label).size(11.0)))
                                                                .on_hover_text(tip).clicked()
                                                            {
                                                                if let Some(family) = families.get(index) {
                                                                    self.set_feature_family_highlight(*family);
                                                                }
                                                                popup.close();
                                                            }
                                                        }
                                                    },
                                                );
                                            }
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "AAG-rs AI 引擎（第三套识别）", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(
                                                ui,
                                                &format!("◈\n{}", if self.aag_running { "AAG 识别中…" } else { "AAG 识别" }),
                                                "运行 AAG-rs / AAGNet 几何认知推理：复现上游 gAAG 特征输入，输出映射回原始 Face ID / TopologyId；不修改 B-Rep 与 Quiddity 结果。",
                                            ) {
                                                self.start_aag_recognition();
                                            }
                                            if ribbon_button_state(
                                                ui,
                                                "▤\nAAG 结果",
                                                "打开 AAG-rs AI 识别结果窗口（特征、原始 Face ID、gAAG 输入导出）。",
                                                !self.aag_geometry_results.is_empty() || self.aag_running,
                                            ) {
                                                self.show_aag_window = true;
                                            }
                                            let ai_classes = (0..aag_recognition::CLASS_NAMES.len()).map(|class_id| {
                                                let count = self.aag_features.iter()
                                                    .filter(|item| item.feature.class_id == class_id).count();
                                                (format!("{} {} · {} ({})", if count > 0 { "●" } else { "○" }, aag_recognition::class_label_zh(class_id), aag_recognition::CLASS_NAMES[class_id], count),
                                                 format!("{}：{} 项 AAG-rs 预测；点击高亮对应 AI 特征。", aag_recognition::class_label_zh(class_id), count))
                                            }).collect::<Vec<_>>();
                                            ribbon_popup_button(
                                                ui,
                                                "✦",
                                                "AI 类别",
                                                "AAG-rs AI 识别类别（MFInstSeg 25 类；点击定位并高亮）",
                                                |popup| {
                                                    for (class_id, (label, tip)) in ai_classes.iter().enumerate() {
                                                        if popup.add_sized([232.0, 27.0],
                                                            egui::Button::new(egui::RichText::new(label).size(11.0)))
                                                            .on_hover_text(tip).clicked()
                                                        {
                                                            self.highlight_aag_class(class_id);
                                                            popup.close();
                                                        }
                                                    }
                                                },
                                            );
                                        });
                                    });
                                }
                                6 => {
                                    // 工程图：图纸管理、自动出图、自动/手动标注、视图调整与导出。
                                    let drawing_active = self.drawing_workspace.active.is_some();
                                    let has_sheets = !self.drawing_workspace.is_empty();
                                    let has_geometry = !self.geometry_topology_results.is_empty();
                                    let can_export = self.can_export_selected_drawing();

                                    ribbon_group(ui, "图纸", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(ui, "＋\n新建", "新建空白工程图图纸") {
                                                self.drawing_workspace.add_blank(&self.drawing_options);
                                                self.status = "已新建空白图纸".into();
                                            }
                                            if ribbon_button(ui, "📂\n打开", "打开工程图文档") {
                                                self.drawing_workspace.load_document();
                                                self.status = "已打开工程图文档".into();
                                            }
                                            if ribbon_button_state(ui, "💾\n保存", "保存工程图文档", has_sheets) {
                                                self.drawing_workspace.save_document();
                                                self.status = "已保存工程图文档".into();
                                            }
                                            if ribbon_button_state(ui, "↺\n重置", "重置当前工程图视图缩放、旋转和位置", drawing_active) {
                                                if self.drawing_workspace.reset_active_view() { self.status = "当前工程图视图已重置".into(); }
                                            }
                                            if ribbon_button_state(ui, "↶\n撤销", "撤销上一步编辑（Ctrl+Z）", self.drawing_workspace.can_undo()) {
                                                if self.drawing_workspace.undo() { self.status = "已撤销".into(); }
                                            }
                                            if ribbon_button_state(ui, "↷\n重做", "重做上一步撤销（Ctrl+Y）", self.drawing_workspace.can_redo()) {
                                                if self.drawing_workspace.redo() { self.status = "已重做".into(); }
                                            }
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "自动出图", |ui| {
                                        ui.horizontal(|ui| {
                                            ribbon_popup_group(ui, "自动出图", "▣", |popup| {
                                                let mut four = self.drawing_options.clone();
                                                four.isometric = true;
                                                if popup.add_enabled(can_export, egui::Button::new("四视图（主/俯/右/等轴测）")).clicked() {
                                                    self.create_projection_sheet(popup.ctx(), four); popup.close();
                                                }
                                                let mut three = self.drawing_options.clone();
                                                three.isometric = false;
                                                if popup.add_enabled(can_export, egui::Button::new("三视图（主/俯/右）")).clicked() {
                                                    self.create_projection_sheet(popup.ctx(), three); popup.close();
                                                }
                                                if popup.add_enabled(can_export, egui::Button::new("按当前标注设置出图")).clicked() {
                                                    self.create_projection_sheet(popup.ctx(), self.drawing_options.clone()); popup.close();
                                                }
                                                let mut plain = self.drawing_options.clone();
                                                plain.annotations = false; plain.feature_reference_notes = false; plain.centerlines = false;
                                                if popup.add_enabled(can_export, egui::Button::new("仅投影出图")).clicked() {
                                                    self.create_projection_sheet(popup.ctx(), plain); popup.close();
                                                }
                                                if popup.add_enabled(has_geometry, egui::Button::new("批量出图（全部定义）")).on_hover_text("为每个已识别几何定义建立一张图纸；识别不完整时自动仅投影").clicked() {
                                                    self.create_batch_sheets(popup.ctx()); popup.close();
                                                }
                                                if popup.add_enabled(has_geometry, egui::Button::new("单视图布局（主视图居中）")).clicked() {
                                                    self.create_basic_view(popup.ctx(), ProjectionView::Front, None); popup.close();
                                                }
                                            });
                                            ribbon_popup_group(ui, "基本视图", "◫", |popup| {
                                                popup.label("基本视图（单视图布局，自动比例居中）");
                                                for kind in ProjectionView::BASIC {
                                                    if popup.add_enabled(has_geometry, egui::Button::new(kind.label())).clicked() {
                                                        self.create_basic_view(popup.ctx(), kind, None); popup.close();
                                                    }
                                                }
                                                if popup.add_enabled(has_geometry, egui::Button::new("当前三维相机方向")).clicked() {
                                                    let direction = self.camera.direction();
                                                    let toward = [direction.x, direction.y, direction.z];
                                                    let up = if toward[2].abs() > 0.985 { [0., 1., 0.] } else { [0., 0., 1.] };
                                                    self.create_basic_view(popup.ctx(), ProjectionView::Custom, Some((toward, up))); popup.close();
                                                }
                                            });
                                            ribbon_popup_group(ui, "投影视图", "▥", |popup| {
                                                match self.drawing_workspace.selected_view_summary() {
                                                    Some((sheet_id, base, name)) => {
                                                        popup.label(format!("基础视图：{name}"));
                                                        for side in drawing_workspace::ProjectionSide::ALL {
                                                            if popup.add_enabled(self.projection_receiver.is_none(), egui::Button::new(format!("向{}投影", side.label()))).clicked() {
                                                                self.create_associated_projection(popup.ctx(), sheet_id, base, side); popup.close();
                                                            }
                                                        }
                                                        popup.separator();
                                                        popup.label("也可在图纸中拖动选中视图四周的箭头生成");
                                                    }
                                                    None => { popup.label("请先在图纸中选择一个二维视图"); }
                                                }
                                            });
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "标注", |ui| {
                                        ui.horizontal(|ui| {
                                            ribbon_popup_group(ui, "自动标注", "↔", |popup| {
                                                popup.checkbox(&mut self.drawing_options.annotations, "原版尺寸规划及可验证标注");
                                                popup.checkbox(&mut self.drawing_options.feature_reference_notes, "延后加工特征参考标注（普通图）");
                                                popup.checkbox(&mut self.drawing_options.centerlines, "孔中心标记、轴中心线及分布圆");
                                                popup.separator();
                                                popup.label("REF：圆角、倒角、槽、型腔、通道、凸台的原版识别值；不作为制造要求。");
                                                popup.label("材料要求、公差等级、粗糙度及加工工艺不自动推断。");
                                                popup.separator();
                                                popup.label("尺寸小数位 / 序号 / BOM / 公差 / 配合 / 粗糙度样式在 出图样式 → 标注样式 设置。");
                                                if popup.button("打开出图样式设置").clicked() {
                                                    self.show_drawing_style = true; popup.close();
                                                }
                                                popup.separator();
                                                if popup.add_enabled(self.drawing_job_receiver.is_none(), egui::Button::new("导出原版尺寸规划 JSON")).clicked() {
                                                    self.start_dimension_requirement_export(popup.ctx()); popup.close();
                                                }
                                            });
                                            if ribbon_button_state(ui, "✎\n手动标注", "打开手动标注窗口：选择标注类型后在图纸上点击放置，可拖动端点并修改文字/字高", drawing_active) {
                                                self.drawing_workspace.manual_panel_open = true;
                                            }
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "视图", |ui| {
                                        ui.horizontal(|ui| {
                                            ribbon_popup_group(ui, "视图属性", "⚙", |popup| {
                                                if let Some(sheet) = self.drawing_workspace.active_sheet_mut() {
                                                    sheet.sync_views();
                                                    if let Some(index) = sheet.selected_view.or_else(|| (sheet.views.len() == 1).then_some(0)) {
                                                        if let Some(view) = sheet.views.get_mut(index) {
                                                            popup.label(format!("选中视图：{}", view.name));
                                                            popup.horizontal(|ui| {
                                                                ui.label("比例"); ui.add(egui::DragValue::new(&mut view.scale).speed(0.05).range(0.05..=20.0));
                                                            });
                                                            popup.horizontal(|ui| {
                                                                ui.label("旋转°"); ui.add(egui::DragValue::new(&mut view.rotation_deg).speed(1.0).range(-360.0..=360.0));
                                                            });
                                                            popup.horizontal(|ui| {
                                                                ui.label("X/Y mm");
                                                                ui.add(egui::DragValue::new(&mut view.position_mm[0]).speed(0.5));
                                                                ui.add(egui::DragValue::new(&mut view.position_mm[1]).speed(0.5));
                                                            });
                                                        }
                                                        if popup.button("重置选中视图").clicked() {
                                                            sheet.reset_view(index);
                                                        }
                                                        popup.separator();
                                                        popup.label("对齐");
                                                        for align in drawing_workspace::ViewAlign::ALL {
                                                            if popup.button(align.label()).clicked() {
                                                                sheet.align_view(index, align);
                                                                popup.close();
                                                            }
                                                        }
                                                    } else {
                                                        popup.label("请在图纸中选择一个视图（或使用左侧结构树）");
                                                    }
                                                } else {
                                                    popup.label("请先切换到一张工程图图纸");
                                                }
                                            });
                                            ribbon_popup_group(ui, "视图对齐", "⇹", |popup| {
                                                let selected = self.drawing_workspace.selected_view_summary();
                                                match selected {
                                                    Some((_, _, name)) => {
                                                        popup.label(format!("对齐选中视图：{name}"));
                                                        for align in drawing_workspace::ViewAlign::ALL {
                                                            if popup.button(align.label()).clicked() {
                                                                self.drawing_workspace.align_selected_view(align);
                                                                popup.close();
                                                            }
                                                        }
                                                        if popup.button("重置选中视图").clicked() {
                                                            self.drawing_workspace.reset_selected_view();
                                                            popup.close();
                                                        }
                                                    }
                                                    None => { popup.label("请先在图纸中选择一个二维视图"); }
                                                }
                                            });
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "导出", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button_state(ui, "⇩\n导出当前", "按当前导出格式导出当前图纸", drawing_active) {
                                                let format = self.export_format.clone();
                                                self.drawing_workspace.export_active_format(&format);
                                                self.status = self.drawing_workspace.export_status.clone();
                                            }
                                            if ribbon_button_state(ui, "⇩\n批量导出", "导出全部图纸（SVG/PDF/DXF/PNG）并生成图纸检查验收报告", has_sheets) {
                                                self.drawing_workspace.export_all_sheets();
                                                self.status = self.drawing_workspace.export_status.clone();
                                            }
                                            ribbon_popup_group(ui, "导出格式", "◈", |popup| {
                                                popup.label(format!("当前导出格式：{}", self.export_format.to_uppercase()));
                                                popup.separator();
                                                for (value, label) in [("svg", "SVG 矢量图"), ("pdf", "PDF 矢量图（含中文）"), ("dxf", "DXF R12（LINE/TEXT）"), ("png", "PNG 栅格预览")] {
                                                    let selected = self.export_format == value;
                                                    let text = format!("{} {label}", if selected { "✓" } else { "　" });
                                                    if popup.add_sized([208.0, 27.0], egui::Button::new(egui::RichText::new(text).size(11.5))).clicked() {
                                                        self.export_format = value.to_string();
                                                        popup.close();
                                                    }
                                                }
                                            });
                                        });
                                    });
                                    ui.separator();
                                    ribbon_group(ui, "样式", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(ui, "⚙\n出图样式", "弹出出图样式设置窗口：图框、页面、标题栏、标注样式、尺寸方案、线型与制图预设") {
                                                self.show_drawing_style = true;
                                            }
                                        });
                                    });
                                }
                                4 => {
                                    self.dfm_ribbon(ui);
                                }
                                5 => {
                                    self.ai_ribbon(ui);
                                }
                                7 => {
                                    ribbon_group(ui, "关于", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(ui, "❓\n帮助", "帮助文档") {
                                                self.show_help_dialog = true;
                                            }
                                            if ribbon_button(ui, "💡\n关于", "关于 Drafton") {
                                                self.show_about_dialog = true;
                                            }
                                            if ribbon_button(ui, "📋\n运行日志", "显示/隐藏运行日志") {
                                                self.show_console = !self.show_console;
                                            }
                                        });
                                    });
                                }
                                _ => {}
                            }
                        });
                    });
                });
        });

        egui::Panel::bottom("status").exact_size(24.0).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("Drafton").strong());
                ui.separator();
                ui.add(egui::Label::new(egui::RichText::new(&self.status).weak()).truncate());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(format!("{} / {} 个实体可见", self.visible_model_count, self.models.len()));
                    ui.separator();
                    ui.label("单位：mm");
                });
            });
        });

        // Sheet tabs live at the bottom-left, above the status bar, like a
        // drafting sheet strip. Tabs flow left-to-right and scroll sideways.
        egui::Panel::bottom("sheet_tabs").exact_size(30.0).show(ui, |ui| {
            self.drawing_workspace.sheet_tabs(ui, &self.drawing_options);
        });

        // 帮助弹窗：暂无帮助文档，扫码寻求帮助。
        if self.show_help_dialog {
            egui::Window::new("帮助")
                .open(&mut self.show_help_dialog)
                .collapsible(false)
                .resizable(false)
                .show(ui.ctx(), |ui| {
                    ui.label("暂时没有帮助文档，寻求帮助请扫码：");
                    ui.add(
                        egui::Image::from_bytes(
                            "bytes://help_qr.png",
                            include_bytes!("../assets/help_qr.png").as_slice(),
                        )
                        .max_size(egui::vec2(280.0, 280.0)),
                    );
                });
        }

        // 关于弹窗：logo 随主题切换文字颜色（浅色黑字 / 深色白字）+ 版本号。
        if self.show_about_dialog {
            let (uri, bytes) = if self.theme == 2 {
                (
                    "bytes://about_logo_light.png",
                    include_bytes!("../assets/about_logo_light.png").as_slice(),
                )
            } else {
                (
                    "bytes://about_logo_dark.png",
                    include_bytes!("../assets/about_logo_dark.png").as_slice(),
                )
            };
            egui::Window::new("关于")
                .open(&mut self.show_about_dialog)
                .collapsible(false)
                .resizable(false)
                .show(ui.ctx(), |ui| {
                    ui.add(egui::Image::from_bytes(uri, bytes).max_size(egui::vec2(300.0, 300.0)));
                    ui.with_layout(egui::Layout::top_down(egui::Align::Center), |ui| {
                        ui.label(egui::RichText::new(format!("Drafton V{}", env!("CARGO_PKG_VERSION"))).strong());
                    });
                });
        }

        // 居中弹窗：手动标注、识别结果、出图样式（避免把大量功能挤在右侧边栏）。
        self.drawing_workspace.manual_window(ui.ctx());
        self.draw_recognition_window(ui.ctx());
        self.draw_aag_window(ui.ctx());
        self.dfm_window(ui.ctx());
        self.ai_window(ui.ctx());
        self.ai_settings_window(ui.ctx());
        self.drawing_style_window(ui.ctx());

        if self.show_console {
            egui::Panel::bottom("console").default_size(118.0).resizable(true).show(ui, |ui| {                ui.horizontal(|ui| {
                    ui.strong("运行日志");
                    if ui.small_button("清空").clicked() { self.log.clear(); }
                    if ui.small_button("关闭").clicked() { self.show_console = false; }
                });
                egui::ScrollArea::vertical().stick_to_bottom(true).show(ui, |ui| {
                    for line in &self.log {
                        ui.label(egui::RichText::new(line).monospace().size(11.0).color(Color32::from_rgb(174, 187, 203)));
                    }
                });
            });
        }

        egui::Panel::left("model_tree")
            .default_size(225.0)
            .min_size(120.0)
            .max_size(320.0)
            .resizable(true)
            .show(ui, |ui| {
                if self.drawing_workspace.active.is_some() {
                    self.drawing_workspace.tree_panel(ui);
                    return;
                }
                // Use the panel's actual width; do not constrain the splitter's content.
                ui.set_min_width(0.0);
                let panel_width = ui.available_width().max(1.0);
                ui.spacing_mut().item_spacing = Vec2::new(4.0, 1.0);
                ui.spacing_mut().indent = 8.0;
                section_header(ui, "模型树", |ui| {
                    ui.label(egui::RichText::new(self.models.len().to_string()).weak().size(10.0));
                });
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new("⌕").color(Color32::from_rgb(145, 165, 190)));
                    ui.add_sized([(panel_width - 62.0).max(36.0), 21.0],
                        egui::TextEdit::singleline(&mut self.tree_filter)
                            .hint_text("搜索零件、构件或层级…")
                            .margin(egui::Margin::symmetric(6, 3)));
                    if !self.tree_filter.is_empty() && ui.small_button("×").on_hover_text("清除搜索").clicked() {
                        self.tree_filter.clear();
                    }
                });
                ui.horizontal(|ui| {
                    if ui.small_button("全显").on_hover_text("全部显示").clicked() {
                        for model in &mut self.models {
                            model.visible = true;
                        }
                        self.visible_model_count = self.models.len();
                        self.visible_triangles = self.total_triangles;
                        self.mark_all_models_dirty();
                        self.grid_dirty = true;
                        self.geometry_dirty = true;
                        self.render_dirty = true;
                    }
                    if ui.small_button("全隐").on_hover_text("全部隐藏").clicked() {
                        for model in &mut self.models {
                            model.visible = false;
                        }
                        self.visible_model_count = 0;
                        self.visible_triangles = 0;
                        self.selected_model = None;
                        self.selected_face = None;
                        self.selected_edge = None;
                        self.mark_all_models_dirty();
                        self.grid_dirty = true;
                        self.geometry_dirty = true;
                        self.render_dirty = true;
                    }
                });
                ui.separator();
                let mut tree_actions = Vec::new();
                {
                    if self.model_tree_cache.is_none() {
                        self.model_tree_cache = Some(build_model_tree(&self.models));
                    }
                    let tree = self.model_tree_cache.as_ref().expect("model tree cache initialized");
                    egui::ScrollArea::vertical()
                        .auto_shrink([true, false])
                        .show(ui, |ui| {
                            draw_model_tree_node(ui, tree, &self.models, self.selected_model, self.tree_filter.trim(), &mut tree_actions);
                        });
                }
                for action in tree_actions {
                    match action {
                        ModelTreeAction::SetVisibility(indices, visible) => {
                            for index in indices {
                                if index >= self.models.len() || self.models[index].visible == visible {
                                    continue;
                                }
                                self.models[index].visible = visible;
                                let triangle_count = self.meshes.get(index).map_or(0, |mesh| mesh.indices.len() / 3);
                                if visible {
                                    self.visible_model_count += 1;
                                    self.visible_triangles += triangle_count;
                                } else {
                                    self.visible_model_count = self.visible_model_count.saturating_sub(1);
                                    self.visible_triangles = self.visible_triangles.saturating_sub(triangle_count);
                                }
                                self.mark_model_dirty(index);
                                if !visible { self.tree_highlight_models.remove(&index); }
                                if !visible && self.selected_model == Some(index) {
                                    self.selected_model = None;
                                    self.selected_face = None;
                                    self.selected_edge = None;
                                }
                            }
                            self.grid_dirty = true;
                            self.geometry_dirty = true;
                            self.render_dirty = true;
                        }
                        ModelTreeAction::Select(index) => self.select_tree_models(&[index]),
                        ModelTreeAction::SelectGroup(indices) => self.select_tree_models(&indices),
                        ModelTreeAction::Focus(index) if self.models.get(index).is_some_and(|model| model.visible) => {
                            self.select_tree_models(&[index]);
                            self.fit_selected();
                        }
                        ModelTreeAction::Focus(_) => {}
                    }
                }
                ui.with_layout(egui::Layout::bottom_up(egui::Align::Min), |ui| {
                    ui.separator();
                    ui.label(format!("可见实体：{} / {}", self.visible_model_count, self.models.len()));
                });
            });

        egui::Panel::right("properties")
            .default_size(290.0)
            .min_size(270.0)
            .max_size(430.0)
            .resizable(true)
            .show(ui, |ui| {
                if self.drawing_workspace.active.is_some() {
                    self.drawing_workspace.properties_panel(ui, &mut self.status);
                    return;
                }
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    egui::CollapsingHeader::new("构件属性").default_open(true).show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(if self.selected_model.is_some() { "已选择构件" } else { "未选择构件" });
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("×").on_hover_text("清除选择").clicked() {
                                    self.clear_feature_highlights();
                                    self.selected_model = None;
                                    self.status = "已清除选择".into();
                                }
                            });
                        });
                        ui.separator();
                        self.draw_properties(ui);
                        self.draw_feature_recognition_results(ui);
                        self.ai_properties_panel(ui);
                        egui::CollapsingHeader::new("IR 精确几何 / OCCT").default_open(true).show(ui, |ui| {
                            let exact = self.selected_model.and_then(|model_index| {
                                self.ir_exact_geometries.iter().find(|item| {
                                    item.viewport_model_index == Some(model_index)
                                })
                            });
                            if let Some(exact) = exact {
                                ui.label(format!("表示类型：{:?}", exact.kind));
                                ui.label(format!("Geometry ID：{}", exact.geometry_id.0));
                                ui.label(format!(
                                    "拓扑：{} 顶点 / {} 边 / {} 面 / {} 壳 / {} 实体",
                                    exact.topology.vertices,
                                    exact.topology.edges,
                                    exact.topology.faces,
                                    exact.topology.shells,
                                    exact.topology.solids,
                                ));
                                ui.label(format!(
                                    "OCCT 精确实体：{} 个已恢复 Solid / {} 个前端绑定 Solid",
                                    exact.occt_solids.len(),
                                    self.ir_model_solids.get(exact.viewport_model_index.unwrap_or(usize::MAX))
                                        .map_or(0, Vec::len)
                                ));
                                if let Some(scale) = exact.unit_scale_to_mm {
                                    ui.label(format!("源单位换算：1 单位 = {:.9} mm", scale));
                                } else {
                                    ui.label("源单位：未知（禁止假定为 mm）");
                                }
                                let matrix = exact.world_transform.matrix;
                                ui.label(format!(
                                    "实例平移：({:.3}, {:.3}, {:.3})",
                                    matrix[12], matrix[13], matrix[14]
                                ));
                                if let Some(mapping) = exact.hybrid_mapping {
                                    ui.label(format!(
                                        "Hybrid 映射：三角面 {}/{}，顶点 {}/{}，边 {}/{}",
                                        mapping.mapped_triangles,
                                        mapping.mapped_triangles + mapping.unmapped_triangles,
                                        mapping.mapped_vertices,
                                        mapping.mapped_vertices + mapping.unmapped_vertices,
                                        mapping.mapped_edges,
                                        mapping.mapped_edges + mapping.unmapped_edges,
                                    ));
                                }
                                if let Some(model_index) = exact.viewport_model_index {
                                    ui.label(format!("视口模型索引：{}", model_index));
                                    if self.selected_model == Some(model_index) {
                                        if let Some(selected_face_id) = self.selected_face {
                                            let mut mapped_topology_faces = if exact.viewport_uses_occt_face_ids {
                                                exact.source_face_from_occt(selected_face_id).into_iter().collect::<Vec<_>>()
                                            } else {
                                                Vec::new()
                                            };
                                            if exact.viewport_uses_source_mesh && mapped_topology_faces.is_empty() {
                                                if let Some(document) = self.ir_document.as_deref() {
                                                    if let Some(geometry) = document.geometries.get(&exact.geometry_id) {
                                                        if let cad_ir::GeometryData::Hybrid {
                                                            triangle_face_map, ..
                                                        } = &geometry.data
                                                        {
                                                            if let Some(viewport_mesh) = self.meshes.get(model_index) {
                                                                for (triangle_index, viewport_face_id) in viewport_mesh.face_ids.iter().enumerate() {
                                                                    if *viewport_face_id == selected_face_id {
                                                                        if let Some(Some(topology_id)) = triangle_face_map.get(triangle_index) {
                                                                            mapped_topology_faces.push(*topology_id);
                                                                        }
                                                                    }
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                            mapped_topology_faces.sort_unstable();
                                            mapped_topology_faces.dedup();
                                            if mapped_topology_faces.is_empty() {
                                                ui.label(format!(
                                                    "当前网格面 {}：没有可靠的 IR B-Rep 面映射",
                                                    selected_face_id
                                                ));
                                            } else {
                                                ui.label(format!(
                                                    "当前网格面 {} → IR B-Rep 面：{}",
                                                    selected_face_id,
                                                    mapped_topology_faces.iter()
                                                        .map(|id| id.0.to_string())
                                                        .collect::<Vec<_>>()
                                                        .join(", ")
                                                ));
                                                if let Some(document) = self.ir_document.as_deref() {
                                                    if let Some(geometry) = document.geometries.get(&exact.geometry_id) {
                                                        let brep = match &geometry.data {
                                                            cad_ir::GeometryData::BRep(brep)
                                                            | cad_ir::GeometryData::Hybrid { brep, .. } => Some(brep),
                                                            _ => None,
                                                        };
                                                        if let Some(brep) = brep {
                                                            for topology_id in &mapped_topology_faces {
                                                                if let Some(face) = brep.faces.iter().find(|face| face.id == *topology_id) {
                                                                    let surface_name = match &face.surface {
                                                                        cad_ir::topology::SurfaceGeometry::Plane { .. } => "平面",
                                                                        cad_ir::topology::SurfaceGeometry::Cylinder { .. } => "圆柱面",
                                                                        cad_ir::topology::SurfaceGeometry::Cone { .. } => "圆锥面",
                                                                        cad_ir::topology::SurfaceGeometry::Sphere { .. } => "球面",
                                                                        cad_ir::topology::SurfaceGeometry::Torus { .. } => "圆环面",
                                                                        cad_ir::topology::SurfaceGeometry::BSpline(_) => "NURBS 曲面",
                                                                        cad_ir::topology::SurfaceGeometry::Other { .. } => "其他曲面",
                                                                    };
                                                                    ui.label(format!(
                                                                        "面 {}：{}；边界环 {}；面内曲线 {}；方向 {:?}；容差 {:.6}",
                                                                        topology_id.0,
                                                                        surface_name,
                                                                        face.wires.len(),
                                                                        face.edge_curves.len(),
                                                                        face.orientation,
                                                                        face.tolerance,
                                                                    ));
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                if let Some(document) = self.ir_document.as_deref() {
                                    if let Some(geometry) = document.geometries.get(&exact.geometry_id) {
                                        match &geometry.data {
                                                cad_ir::GeometryData::BRep(brep)
                                                | cad_ir::GeometryData::Hybrid { brep, .. } => {
                                                    egui::CollapsingHeader::new(format!("IR B-Rep 面明细（{}）", brep.faces.len()))
                                                        .default_open(false)
                                                        .show(ui, |ui| {
                                                            egui::ScrollArea::vertical().max_height(180.0).show(ui, |ui| {
                                                                for face in brep.faces.iter().take(80) {
                                                                    let surface_name = match &face.surface {
                                                                        cad_ir::topology::SurfaceGeometry::Plane { .. } => "平面",
                                                                        cad_ir::topology::SurfaceGeometry::Cylinder { .. } => "圆柱面",
                                                                        cad_ir::topology::SurfaceGeometry::Cone { .. } => "圆锥面",
                                                                        cad_ir::topology::SurfaceGeometry::Sphere { .. } => "球面",
                                                                        cad_ir::topology::SurfaceGeometry::Torus { .. } => "圆环面",
                                                                        cad_ir::topology::SurfaceGeometry::BSpline(_) => "NURBS 曲面",
                                                                        cad_ir::topology::SurfaceGeometry::Other { type_name } => type_name.as_str(),
                                                                    };
                                                                    ui.label(format!(
                                                                        "Face {} | {} | wires {} | p-curves {} | {:?} | tol {:.6}（源单位）",
                                                                        face.id.0, surface_name, face.wires.len(),
                                                                        face.edge_curves.len(), face.orientation, face.tolerance
                                                                    ));
                                                                }
                                                                if brep.faces.len() > 80 {
                                                                    ui.label(format!("其余 {} 个面未展开显示", brep.faces.len() - 80));
                                                                }
                                                            });
                                                        });
                                                    egui::CollapsingHeader::new(format!("IR B-Rep 边明细（{}）", brep.edges.len()))
                                                        .default_open(false)
                                                        .show(ui, |ui| {
                                                            egui::ScrollArea::vertical().max_height(150.0).show(ui, |ui| {
                                                                for edge in brep.edges.iter().take(80) {
                                                                    let curve_name = match &edge.curve {
                                                                        cad_ir::topology::CurveGeometry::Line { .. } => "直线",
                                                                        cad_ir::topology::CurveGeometry::Circle { .. } => "圆弧",
                                                                        cad_ir::topology::CurveGeometry::Ellipse { .. } => "椭圆",
                                                                        cad_ir::topology::CurveGeometry::BSpline(_) => "NURBS 曲线",
                                                                        cad_ir::topology::CurveGeometry::Other { type_name } => type_name.as_str(),
                                                                    };
                                                                    ui.label(format!(
                                                                        "Edge {} | {} | vertices {} | range [{:.4}, {:.4}] | closed {} | tol {:.6}",
                                                                        edge.id.0, curve_name, edge.vertices.len(),
                                                                        edge.range.start, edge.range.end, edge.is_closed, edge.tolerance
                                                                    ));
                                                                }
                                                                if brep.edges.len() > 80 {
                                                                    ui.label(format!("其余 {} 条边未展开显示", brep.edges.len() - 80));
                                                                }
                                                            });
                                                        });
                                                }
                                                cad_ir::GeometryData::Parametric(parametric) => {
                                                    egui::CollapsingHeader::new("IR 参数化几何")
                                                        .default_open(false)
                                                        .show(ui, |ui| {
                                                            ui.label(format!("类型：{:?}", parametric.kind));
                                                            ui.label(format!(
                                                                "原点：{:.4}, {:.4}, {:.4}",
                                                                parametric.origin[0], parametric.origin[1], parametric.origin[2]
                                                            ));
                                                            ui.label(format!(
                                                                "轴向：{:.4}, {:.4}, {:.4}",
                                                                parametric.axis[0], parametric.axis[1], parametric.axis[2]
                                                            ));
                                                            if let Some(depth) = parametric.depth {
                                                                ui.label(format!("深度：{:.6}（源单位）", depth));
                                                            }
                                                            if let Some(angle) = parametric.angle_radians {
                                                                ui.label(format!("角度：{:.6} rad", angle));
                                                            }
                                                            for (name, value) in &parametric.parameters {
                                                                ui.label(format!("{name}：{value:.6}（源单位/参数值）"));
                                                            }
                                                            ui.label(format!("轮廓路径点：{}；扫掠路径点：{}", 
                                                                parametric.profile.as_ref().map_or(0, |profile| profile.outer.len()),
                                                                parametric.path.len()
                                                            ));
                                                        });
                                                }
                                                _ => {}
                                        }
                                    }
                                }
                            } else if self.selected_model.is_some() && self.ir_document.is_some() {
                                ui.label(egui::RichText::new(
                                    "当前构件没有独立的 B-Rep / Hybrid / Parametric 精确几何记录"
                                ).weak());
                            } else {
                                ui.label(egui::RichText::new(
                                    "选择一个由统一 IR Consumer 导入的构件以查看精确几何信息"
                                ).weak());
                            }
                        });
                    });
                });
            });

        egui::CentralPanel::default().show(ui, |ui| {
            if self.drawing_workspace.active.is_none(){
                if self.selected_feature_result.is_some(){
                    if ui.button("在工程图中定位完整加工特征").clicked(){self.locate_selected_feature_in_sheet();}
                }
                if self.selected_face.is_some(){
                    if ui.button("在工程图中定位所选面").clicked(){self.locate_selected_face_in_sheet();}
                }else if self.selected_topology_entity.as_ref().is_some_and(|(_,_,kind)|matches!(kind.as_str(),"Face"|"Edge")){
                    if ui.button("在工程图中定位所选拓扑").clicked(){self.locate_selected_topology_in_sheet();}
                }
            }
            if self.drawing_workspace.active.is_some(){
                if let Some((geometry,source))=self.drawing_workspace.selected_source(){
                    if ui.button("在三维模型中定位所选图元").clicked(){
                        // A definition sheet may describe many placed occurrences.
                        // Prefer the explicitly selected occurrence, never creation order.
                        let mut candidates=self.geometry_topology_results.iter().enumerate().filter(|(_,t)|t.geometry_id==Some(geometry));
                        let first=candidates.next().map(|(i,_)|i);
                        let index=if candidates.next().is_none(){first}else{
                            let mut selected=self.geometry_topology_results.iter().enumerate().filter(|(_,t)|t.geometry_id==Some(geometry)&&Some(t.model_index)==self.selected_model);
                            let first=selected.next().map(|(i,_)|i);
                            if selected.next().is_none(){first}else{None}
                        };
                        if let Some(index)=index{
                            let topology=&self.geometry_topology_results[index];
                            let known=match source{
                                ProjectionSource::Face(id)=>topology.native_face_ids.contains_key(&id)||topology.topo_features.iter().any(|f|f.entity_kind=="Face"&&f.entity_id==id),
                                ProjectionSource::Edge(id)=>topology.native_edge_ids.contains_key(&id)||topology.topo_features.iter().any(|f|f.entity_kind=="Edge"&&f.entity_id==id),
                            };
                            if known{self.select_projection_source(index,source);self.drawing_workspace.active=None;}
                            else{self.status="当前图元缺少已验证拓扑映射".into();}
                        }else{self.status="图纸几何身份缺失或对应多个构件，拒绝猜测三维关联".into();}
                    }
                }
                if self.drawing_workspace.active.is_some(){
                    self.drawing_workspace.draw(ui);
                    if let Some((sheet_id,base,side))=self.drawing_workspace.take_projection_request(){
                        self.create_associated_projection(ui.ctx(),sheet_id,base,side);
                    }
                }else{self.draw_viewport(ui);}
            }else{self.draw_viewport(ui);}
        });
    }
}



fn draw_geometry_topology_summary(
    ui: &mut egui::Ui,
    summary: &legacy_quiddity::GeometryTopologySummary,
    candidate_count: usize,
    rejected_candidate_count: usize,
    recognizer_failure_count: usize,
) {
    egui::Grid::new("feature_geometry_topology_summary")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            ui.label("面 / 边 / 顶点");
            ui.label(format!("{} / {} / {}", summary.face_count, summary.edge_count, summary.vertex_count));
            ui.end_row();
            ui.label("Wire / Loop / Coedge");
            ui.label(format!(
                "{} / {} / {}",
                summary.wire_count.map_or_else(|| "—".into(), |value| value.to_string()),
                summary.loop_count,
                summary.coedge_count.map_or_else(|| "—".into(), |value| value.to_string()),
            ));
            ui.end_row();
            ui.label("Shell / Solid / Region");
            ui.label(format!(
                "{} / {} / {}",
                summary.shell_count.map_or_else(|| "—".into(), |value| value.to_string()),
                summary.solid_count,
                summary.region_count.map_or_else(|| "—".into(), |value| value.to_string()),
            ));
            ui.end_row();
            ui.label("邻接面组 / 连通面区");
            ui.label(format!("{} / {}", summary.adjacency_pairs, summary.connected_face_regions));
            ui.end_row();
            ui.label("凸 / 凹 / 光滑 / 未定");
            ui.label(format!(
                "{} / {} / {} / {}",
                summary.convex_adjacencies,
                summary.concave_adjacencies,
                summary.smooth_adjacencies,
                summary.unknown_adjacencies,
            ));
            ui.end_row();
            ui.label("原版几何关系检查");
            ui.label(if summary.native_relations_evaluated {format!("{}/{} 对；{} 项关系",summary.native_relation_checked_pairs,summary.native_relation_candidate_pairs,summary.native_relation_count)} else {"未执行".into()});
            ui.end_row();
            if summary.native_relation_skipped_groups>0 {
                ui.label("几何关系覆盖");
                ui.label(format!("{} 个范围未检查",summary.native_relation_skipped_groups));
                ui.end_row();
            }
            ui.label("边界 / 非流形 / 未引用边");
            ui.label(format!(
                "{} / {} / {}",
                summary.boundary_edges,
                summary.non_manifold_edges,
                summary.unreferenced_edges,
            ));
            ui.end_row();
            ui.label("周期缝 / 歧义边");
            ui.label(format!("{} / {}",summary.seam_edges,summary.ambiguous_edges));
            ui.end_row();
            ui.label("候选 / 拒绝 / 识别器失败");
            ui.label(format!("{} / {} / {}", candidate_count, rejected_candidate_count, recognizer_failure_count));
            ui.end_row();
        });
    ui.label(egui::RichText::new("曲面类型").strong().small());
    ui.horizontal_wrapped(|ui| {
        for (label, count) in &summary.surface_counts {
            ui.label(format!("{label}: {count}"));
        }
    });
    ui.label(egui::RichText::new("边曲线类型").strong().small());
    ui.horizontal_wrapped(|ui| {
        for (label, count) in &summary.curve_counts {
            ui.label(format!("{label}: {count}"));
        }
    });
}

fn feature_parameter_summary(value: &serde_json::Value) -> String {
    let mut summary = if let Some(object) = value.as_object() {
        object.iter()
            .filter(|(key, _)| !matches!(key.as_str(), "faces" | "members" | "id" | "record_id"))
            .take(5)
            .map(|(key, value)| {
                let rendered = match value {
                    serde_json::Value::String(text) => text.clone(),
                    _ => value.to_string(),
                };
                let compact: String = rendered.chars().take(42).collect();
                format!("{key}: {compact}")
            })
            .collect::<Vec<_>>()
            .join(" · ")
    } else {
        value.to_string()
    };
    if summary.chars().count() > 180 {
        summary = summary.chars().take(177).collect::<String>() + "…";
    }
    summary
}

fn nice_grid_step(raw: f64) -> f64 {
    let power = 10.0_f64.powf(raw.max(0.001).log10().floor());
    let normalized = raw / power;
    let factor = if normalized < 2.0 {
        1.0
    } else if normalized < 5.0 {
        2.0
    } else {
        5.0
    };
    factor * power
}

fn ray_intersects_aabb(origin: DVec3, direction: DVec3, min: DVec3, max: DVec3) -> bool {
    let mut t_near: f64 = 0.0;
    let mut t_far: f64 = f64::INFINITY;
    for (o, d, lo, hi) in [
        (origin.x, direction.x, min.x, max.x),
        (origin.y, direction.y, min.y, max.y),
        (origin.z, direction.z, min.z, max.z),
    ] {
        if d.abs() < 1.0e-12 {
            if o < lo || o > hi {
                return false;
            }
            continue;
        }
        let inverse = 1.0 / d;
        let mut t1 = (lo - o) * inverse;
        let mut t2 = (hi - o) * inverse;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        t_near = t_near.max(t1);
        t_far = t_far.min(t2);
        if t_far < t_near {
            return false;
        }
    }
    t_far >= 0.0
}

fn ray_triangle(origin: DVec3, direction: DVec3, a: DVec3, b: DVec3, c: DVec3) -> Option<f64> {
    let edge1 = b - a;
    let edge2 = c - a;
    let p = direction.cross(edge2);
    let determinant = edge1.dot(p);
    if determinant.abs() < 1.0e-10 {
        return None;
    }
    let inverse = 1.0 / determinant;
    let t = origin - a;
    let u = t.dot(p) * inverse;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = t.cross(edge1);
    let v = direction.dot(q) * inverse;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let distance = edge2.dot(q) * inverse;
    (distance > 0.0).then_some(distance)
}


#[cfg(test)]
mod model_tree_tests {
    use super::*;

    fn model(hierarchy: &[&str], name: &str) -> ModelItem {
        ModelItem {
            hierarchy: hierarchy.iter().map(|part| (*part).to_string()).collect(),
            hierarchy_keys: hierarchy.iter().map(|part| (*part).to_string()).collect(),
            name: name.to_string(),
            solid: None,
            visible: true,
            suppressed: false,
            bounds: [DVec3::ZERO; 2],
            volume: 0.0,
            area: 0.0,
        }
    }

    fn model_with_keys(hierarchy: &[&str], keys: &[&str], name: &str) -> ModelItem {
        let mut item = model(hierarchy, name);
        item.hierarchy_keys = keys.iter().map(|key| (*key).to_string()).collect();
        item
    }

    #[test]
    fn model_and_feature_highlights_reach_gpu_vertices() {
        let mesh = Mesh {
            vertices: vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z],
            normals: vec![],
            indices: vec![0, 1, 2, 0, 2, 3],
            face_ids: vec![9, 9],
            colormap: Default::default(),
            edges: vec![],
        };
        let build = |highlights: &std::collections::HashSet<usize>, selected| MyCadApp::build_model_vertices(
            &mesh, 2, Some(1), None, highlights, None, &[], None, None, selected);
        let (plain, _) = build(&Default::default(), false);
        let (whole, lines) = build(&Default::default(), true);
        assert_eq!(whole.len(), 6);
        assert!(whole.iter().all(|v| v.normal[3] == 1.0 && v.color != plain[0].color));
        assert!(!lines.is_empty());
        let (precise, _) = build(&std::collections::HashSet::from([1]), false);
        assert!(precise[..3].iter().all(|v| v.normal[3] == 0.0 && v.color == plain[0].color));
        assert!(precise[3..].iter().all(|v| v.normal[3] == 1.0 && v.color == whole[0].color));
    }

    #[test]
    fn hybrid_highlight_is_scoped_to_exact_triangle_ordinals() {
        use cad_ir::topology::TopologyId;
        let wanted = std::collections::HashSet::from([TopologyId(17)]);
        let mapping = [Some(TopologyId(17)), Some(TopologyId(29)), None, Some(TopologyId(17))];
        assert_eq!(MyCadApp::source_triangle_highlights(&mapping, 4, &wanted),
            std::collections::HashSet::from([0, 3]));
        assert!(MyCadApp::source_triangle_highlights(&mapping, 3, &wanted).is_empty());
        assert!(MyCadApp::source_triangle_highlights(&mapping, 4,
            &std::collections::HashSet::from([TopologyId(99)])).is_empty());
    }

    #[test]
    fn viewport_srgb_conversion_reference_values() {
        assert_eq!(MyCadApp::srgb_to_linear(0.0), 0.0);
        assert!((MyCadApp::srgb_to_linear(1.0) - 1.0).abs() < 1.0e-6);
        assert!((MyCadApp::srgb_to_linear(0.5) - 0.21404114).abs() < 1.0e-6);
    }

    #[test]
    fn automatic_part_colors_are_stable_and_distinct() {
        let colors: Vec<_> = (0..28).map(MyCadApp::automatic_part_color).collect();
        for (i, color) in colors.iter().enumerate() {
            assert_eq!(*color, MyCadApp::automatic_part_color(i));
            assert!(color.iter().all(|v| (0.0..=1.0).contains(v)));
            if i > 0 { assert_ne!(*color, colors[i-1]); }
            for other in &colors[..i] {
                assert_ne!(*color, *other, "colour {i} duplicates an earlier part colour");
            }
        }
        // The first seven entries are the requested red/orange/yellow/green/cyan/blue/violet.
        let first = &colors[..7];
        assert!(first[0][0] > first[0][1] && first[0][0] > first[0][2]);
        assert!(first[1][0] > first[1][1] && first[1][1] > first[1][2]);
        assert!(first[2][0] > 0.9 && first[2][1] > 0.7 && first[2][2] < 0.3);
        assert!(first[3][1] > first[3][0] && first[3][1] > first[3][2]);
        assert!(first[4][1] > 0.6 && first[4][2] > 0.6 && first[4][0] < 0.3);
        assert!(first[5][2] > first[5][0] && first[5][1] > first[5][0]);
        assert!(first[6][0] > first[6][1] && first[6][2] > first[6][1]);
    }

    #[test]
    fn viewport_gpu_layout_matches_shader() {
        assert_eq!(std::mem::size_of::<GpuVertex>(), 48);
        assert_eq!(std::mem::size_of::<CameraUniform>(), 208);
        assert_eq!(EDGE_BUFFER_LAYOUT[0].as_ref().unwrap().array_stride, 96);
        assert_eq!(EDGE_ATTRIBUTES[5].offset, 80);
    }

    #[test]
    fn same_parent_duplicate_names_keep_distinct_source_nodes() {
        let models = vec![
            model_with_keys(&["plant.rvm", "Equipment"], &["file:0", "node:17"], "Geometry 1"),
            model_with_keys(&["plant.rvm", "Equipment"], &["file:0", "node:42"], "Geometry 2"),
        ];
        let tree = build_model_tree(&models);
        let document = &tree.children[0];
        assert_eq!(document.children.len(), 2);
        assert_eq!(document.children[0].name, "Equipment");
        assert_eq!(document.children[1].name, "Equipment");
        assert_eq!(document.children[0].model_indices, vec![0]);
        assert_eq!(document.children[1].model_indices, vec![1]);
        assert_ne!(
            document.children[0].identity_path,
            document.children[1].identity_path
        );
    }

    #[test]
    fn group_nodes_collect_all_descendant_models_for_visibility() {
        let models = vec![
            model(&["plant.rvm", "Unit A", "Pump"], "Geometry 1"),
            model(&["plant.rvm", "Unit A", "Pump"], "Geometry 2"),
            model(&["plant.rvm", "Unit A", "Valve"], "Geometry 3"),
            model(&["plant.rvm", "Unit B"], "Geometry 4"),
        ];
        let tree = build_model_tree(&models);
        let plant = &tree.children[0];
        let unit_a = &plant.children[0];
        assert_eq!(unit_a.model_indices, vec![0, 1, 2]);
        assert_eq!(unit_a.children[0].model_indices, vec![0, 1]);
        assert_eq!(unit_a.children[1].model_indices, vec![2]);
        assert_eq!(plant.children[1].model_indices, vec![3]);
    }

    #[test]
    fn identical_group_names_under_different_parents_remain_separate() {
        let models = vec![
            model(&["plant.rvm", "Unit A", "Pumps"], "Geometry 1"),
            model(&["plant.rvm", "Unit B", "Pumps"], "Geometry 2"),
        ];
        let tree = build_model_tree(&models);
        let plant = &tree.children[0];
        assert_eq!(plant.children.len(), 2);
        assert_eq!(plant.children[0].children[0].model_indices, vec![0]);
        assert_eq!(plant.children[1].children[0].model_indices, vec![1]);
    }

    #[test]
    fn associated_projection_maps_drag_direction_for_projection_angles() {
        let front = drawing_workspace::ViewObject::from_caption("主视图");
        use drawing_workspace::ProjectionSide;
        assert_eq!(associated_projection_kind(&front, ProjectionSide::Right, true).0, ProjectionView::Left);
        assert_eq!(associated_projection_kind(&front, ProjectionSide::Right, false).0, ProjectionView::Right);
        assert_eq!(associated_projection_kind(&front, ProjectionSide::Down, true).0, ProjectionView::Top);
        assert_eq!(associated_projection_kind(&front, ProjectionSide::Down, false).0, ProjectionView::Bottom);
        assert_eq!(associated_projection_kind(&front, ProjectionSide::Up, true).0, ProjectionView::Bottom);
        let top = drawing_workspace::ViewObject::from_caption("俯视图");
        assert_eq!(associated_projection_kind(&top, ProjectionSide::Right, false).0, ProjectionView::Right);
        assert_eq!(associated_projection_kind(&top, ProjectionSide::Down, false).0, ProjectionView::Front);
        let mut rotated = front.clone();
        rotated.rotation_deg = 90.0;
        assert_eq!(associated_projection_kind(&rotated, ProjectionSide::Up, true).0, ProjectionView::Left);
        let mut custom = front.clone();
        custom.kind = ProjectionView::Custom;
        custom.camera = Some(([1., 1., 1.], [0., 0., 1.]));
        let (kind, camera) = associated_projection_kind(&custom, ProjectionSide::Right, false);
        assert_eq!(kind, ProjectionView::Custom);
        assert!(camera.is_some());
    }
}
