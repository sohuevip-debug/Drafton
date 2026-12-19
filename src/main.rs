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
mod step_snapshot;
mod step_ir_import;
mod face_alignment;
mod aag_audit;

use topology::{brep_aag, aag_fold, aag_rules, topology_features};
use machining::{legacy_quiddity, native_machining, feature_instances, hole_patterns, planar_recess, recess_seed};
use legacy_quiddity::{
    BRepProjectedCurve, DrawingAnnotationCandidate, FeatureCategory, ProjectionSource, ProjectionView, RecognizedFeature,
};
use drawing_engine::{DrawingLineClass, DrawingSheet, DrawingTolerance, DrawingView};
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
    _brep: &cad_ir::topology::BRepTopology,
    unit_scale_to_mm: f64,
    geometry_id: cad_ir::GeometryId,
    native: Option<&NativeHlrInput>,
    diagnostics: &mut Vec<String>,
) -> Vec<ModelProjectionView> {
    let Some(native) = native else {
        diagnostics.push(format!(
            "Geometry {}：没有恢复出带 CAD-IR 拓扑映射的 OCCT 精确实体/壳体；为避免退回网格或近似投影，本轮不生成工程视图。",
            geometry_id.0
        ));
        return Vec::new();
    };
    let views = ProjectionView::ALL.to_vec();
    match drawing_engine::project_occt_views_with_source(
        &native.solids,
        &native.shells,
        &native.occt_edge_ids,
        &native.occt_face_ids,
        unit_scale_to_mm,
        &views,
    ) {
        Ok(projected) => projected.into_iter()
            .map(|(view, curves)| {
                let (cleaned, mut drawing_diagnostics) = match drawing_engine::clean_curves(
                    curves.clone(), view, DrawingTolerance::default(),
                ) {
                    Ok(result) => result,
                    Err(error) => {
                        diagnostics.push(format!("Geometry {} / {}：OCCT 投影曲线清理失败：{error}", geometry_id.0, view.label()));
                        (Vec::new(), drawing_engine::DrawingDiagnostics::default())
                    }
                };
                let (closed_loops, open_chains, branched_nodes) =
                    match drawing_engine::find_closed_loops(&cleaned, DrawingTolerance::default().endpoint_mm) {
                        Ok(result) => result,
                        Err(error) => {
                            diagnostics.push(format!("Geometry {} / {}：EdgeWalker 失败：{error}", geometry_id.0, view.label()));
                            (Vec::new(), 0, 0)
                        }
                    };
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
            diagnostics.push(format!("Geometry {}：OCCT 原生 HLR 失败：{error}", geometry_id.0));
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

// Both viewport and headless evaluation use exactly this native producer chain.
fn native_feature_pipeline(
    brep:&cad_ir::topology::BRepTopology,graph:&Arc<brep_aag::BrepAag>,
    geometry_id:cad_ir::GeometryId,unit_scale:f64,native_hlr:Option<&NativeHlrInput>,
    native_adjacency:bool,diagnostics:&mut Vec<String>,
)->(feature_instances::Inventory,Vec<machining::evidence::SupportingEvidenceRecord>,
    Vec<topology_features::TopoGeomFeature>,Option<Vec<topology_features::TopoGeomFeature>>,
    Option<Arc<aag_fold::FoldedAag>>,Vec<topology_features::TopoGeomFeature>){
    let mut producers_complete=native_adjacency&&native_hlr.is_some();
    let recess_records=match recess_seed::recess_floor_candidates(brep,&graph,
        aag_rules::SearchLimits{work:2_000_000,matches:20_000}){
        Ok(candidates)=>candidates,
        Err(error)=>{
            producers_complete=false;
            diagnostics.push(format!("Geometry {}：AAG 凹区搜索未完整完成（{error:?}），不发布部分候选。",geometry_id.0));
            Vec::new()
        }
    };
    let recess_candidates=recess_records.iter().filter_map(|c|{
            let width=c.width*unit_scale;let length=c.common_length*unit_scale;
            if !width.is_finite()||!length.is_finite()||width<=0.0||length<=0.0{return None;}
            Some(topology_features::TopoGeomFeature{
                kind:topology_features::TopoGeomFeatureKind::ParallelWallRecessCandidate,
                entity_id:c.floor,entity_kind:"Face",related_entity_ids:c.walls.to_vec(),
                detail:format!("AAG 凹区候选：双侧凹边、平行壁、同一实体及等长边界已复核；间距 {:.6} mm，连续长度 {:.6} mm；尚未判断开口、深度及槽/型腔归属",width,length),
            })
        }).collect::<Vec<_>>();
    let mut native_evidence = match native_hlr {
        Some(native) => match native_machining::cylindrical_evidence_with_aag(
            brep, &graph, &native.solids, &native.occt_face_ids, unit_scale) {
            Ok(records) => records,
            Err(error) => {
                producers_complete=false;
                diagnostics.push(format!("Geometry {}：OCCT 圆柱段识别失败：{error}", geometry_id.0));
                Vec::new()
            }
        },
        // STEP-free paths have no OCCT clearance sampling. Publish only the
        // analytic carrier provable from the neutral B-Rep, explicitly marked
        // as unresolved so callers never confuse it with native evidence.
        None => match native_machining::neutral_cylindrical_evidence(brep, &graph, unit_scale) {
            Ok(records) => records,
            Err(error) => {
                diagnostics.push(format!("Geometry {}：中性圆柱证据识别失败：{error}", geometry_id.0));
                Vec::new()
            }
        },
    };
    let mut planar_records=planar_recess::records(brep,&graph,&recess_records,unit_scale,native_evidence.len());
    planar_recess::reconcile_keyseat_hosts(&graph,&mut planar_records,&native_evidence,native_evidence.len());
    native_evidence.extend(planar_records);
    let perforated=planar_recess::perforated_pocket_records(brep,&graph,&native_evidence,unit_scale,native_evidence.len());
    native_evidence.extend(perforated);
    let rounded_records=machining::rounded_recess::records(brep,&graph,&recess_records,unit_scale,native_evidence.len());
    native_evidence.extend(rounded_records);
    // Build native folds once before the instance inventory.
    let native_topo=if native_adjacency&&graph.source()==brep_aag::DihedralSource::Occt{
        Some(topology_features::recognize_with_aag(brep,&graph))
    }else{None};
    let folded_aag=native_topo.as_ref().map(|features|
        Arc::new(aag_fold::FoldedAag::from_native_with_junctions(brep,graph.clone(),features)));
    let (folded_features,folded_records)=folded_aag.as_ref().map(|fold|
        planar_recess::folded_candidates_with_records(brep,&graph,fold,unit_scale,native_evidence.len()))
        .unwrap_or_default();
    native_evidence.extend(folded_records);
    let mut inventory=feature_instances::build(&graph,&native_evidence,&recess_records,unit_scale,500_000);
    if let Some(links)=machining::bore_links::recognize(brep,&graph,&inventory,unit_scale,500_000){
        inventory.bore_links=links;inventory.bore_links_complete=true;
    }else{
        diagnostics.push(format!("Geometry {}：孔壁联合证据搜索未完成，不发布部分结果。",geometry_id.0));
    }
    if let Some(groups)=machining::bore_links::groups(&graph,&inventory,unit_scale,500_000){
        inventory.bore_groups=groups;inventory.bore_groups_complete=true;
    }
    if let Some(contacts)=machining::bore_links::recess_contacts(brep,&graph,&inventory,unit_scale,500_000){
        inventory.bore_recess_contacts=contacts;inventory.bore_recess_contacts_complete=true;
    }
    inventory.producers_complete=producers_complete;
    inventory.resolution=Some(feature_instances::resolve(&inventory,500_000));

    (inventory,native_evidence,recess_candidates,native_topo,folded_aag,folded_features)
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
    let (mut graph,isolation)=brep_aag::BrepAag::build_isolated_components(brep)?;
    let mut diagnostics:Vec<String>=isolation.into_iter()
        .map(|detail|format!("AAG 隔离诊断：{detail}")).collect();
    if !diagnostics.is_empty(){
        let detail=diagnostics.join("；");
        return Err(format!("源 B-Rep 拓扑不完整（{}）；按 fail-closed 规则不发布部分特征",
            if detail.chars().count()>500{format!("{}…",detail.chars().take(500).collect::<String>())}else{detail}));
    }
    // Classify convex/concave/tangent dihedrals from the neutral B-Rep via the
    // legacy Quiddity bridge (DihedralSource::Legacy), never fabricating OCCT IDs.
    match legacy_quiddity::recognize_brep_with_aag(brep,&graph,scale,None) {
        Ok(recognition) => {
            graph.set_dihedrals(&recognition.edge_adjacencies,brep_aag::DihedralSource::Legacy);
            diagnostics.extend(recognition.diagnostics.iter().cloned());
        }
        Err(error) => diagnostics.push(format!("Quiddity 邻接分类不可用：{error}")),
    }
    let graph=Arc::new(graph);
    let (inventory,_native_evidence,recess_candidates,_native_topo,_folded,_folded_features)=
        native_feature_pipeline(brep,&graph,gid,scale,None,false,&mut diagnostics);
    let mut export=feature_instances::evaluation_export(&graph,&inventory,Some(gid.0));
    // On the IR path producers_complete is intentionally false (no OCCT native
    // evidence exists at all). Completeness here means every search finished and
    // produced a deterministic result; OCCT evidence provenance is reported
    // separately via evidence_tier, never folded into this flag.
    let ir_complete=inventory.relations_complete&&inventory.contacts_complete&&
        inventory.bore_links_complete&&inventory.bore_groups_complete&&
        inventory.bore_recess_contacts_complete&&
        inventory.resolution.as_ref().is_some_and(|r|r.complete);
    export["complete"]=serde_json::json!(ir_complete);
    export["case_id"]=serde_json::json!(id);
    export["source_native_face_bijection"]=serde_json::json!(false);
    export["source_native_edge_bijection"]=serde_json::json!(false);
    export["evidence_tier"]=serde_json::json!("ir-topology");
    export["source_format"]=serde_json::json!(format!("{:?}",document.source.format));
    export["geometry_count"]=serde_json::json!(breps.len());
    export["topology_feature_count"]=serde_json::json!(recess_candidates.len());
    export["dataset_face_alignment_verified"]=serde_json::json!(false);
    export["diagnostics"]=serde_json::json!(diagnostics);
    Ok(export)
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
            let mut graph=brep_aag::BrepAag::build(brep)?;
            verify_native_identity(graph.nodes().keys().copied(),&snapshot.faces,
                solid.iter_face().map(|face|face.id()))?;
            verify_native_identity(graph.edges().keys().copied(),&snapshot.edges,
                solid.iter_edge().map(|edge|edge.id()))?;
            let native=NativeHlrInput{solids:vec![solid],shells:Vec::new(),
                occt_face_ids:snapshot.faces,occt_edge_ids:snapshot.edges};
            let adjacency=drawing_engine::classify_occt_adjacencies(&native.solids,&native.shells,&native.occt_edge_ids)?;
            if graph.edges().keys().any(|id|!adjacency.contains_key(id)){
                return Err("native edge classification incomplete".into());
            }
            graph.set_dihedrals(&adjacency,brep_aag::DihedralSource::Occt);
            let graph=Arc::new(graph);let mut diagnostics=Vec::new();
            let (inventory,_,_,_,_,_)=native_feature_pipeline(brep,&graph,gid,scale,Some(&native),true,&mut diagnostics);
            let mut export=feature_instances::evaluation_export(&graph,&inventory,Some(gid.0));
            export["case_id"]=serde_json::json!(id);
            export["source_native_face_bijection"]=serde_json::json!(true);
            export["source_native_edge_bijection"]=serde_json::json!(true);
            export["evidence_tier"]=serde_json::json!("occt-native");
            export["source_format"]=serde_json::json!("Step");
            export["geometry_count"]=serde_json::json!(1);
            export["step_face_signatures"]=serde_json::json!(snapshot.signatures);
            export["dataset_face_alignment_verified"]=serde_json::json!(false);
            export["diagnostics"]=serde_json::json!(diagnostics);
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

fn main() -> eframe::Result<()> {
    let args:Vec<_>=std::env::args_os().collect();
    if args.get(1).is_some_and(|v| v=="--audit-aag") {
        let result=if args.len()==4 {
            aag_audit::run(std::path::Path::new(&args[2]), std::path::Path::new(&args[3]))
        } else { Err("usage: drafton --audit-aag manifest.json output.json".into()) };
        if let Err(error)=result { eprintln!("{error}"); std::process::exit(1); }
        return Ok(());
    }
    if args.get(1).is_some_and(|v|v=="--evaluate-batch"){
        let result=if args.len()==4{
            evaluate_batch(std::path::Path::new(&args[2]),std::path::Path::new(&args[3]))
        }else{Err("usage: drafton --evaluate-batch manifest.json output-directory".into())};
        if let Err(error)=result{eprintln!("{error}");std::process::exit(1);}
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
        // A scope constrains horizontal sizing without fixing row height. This is
        // important: expanded CollapsingHeaders must still reserve their full
        // vertical content, while long RVM names cannot widen the tree.
        let row_width = ui.available_width().max(1.0);
        ui.scope(|row_ui| {
            row_ui.set_width(row_width);
            row_ui.set_max_width(row_width);
            row_ui.set_min_width(0.0);
            row_ui.spacing_mut().item_spacing = Vec2::new(3.0, 1.0);
            row_ui.spacing_mut().indent = 10.0;
            row_ui.horizontal(|row_ui| {
                row_ui.set_max_width(row_width);
                let visibility = row_ui.add_enabled(
                    !controllable_indices.is_empty(),
                    egui::Checkbox::new(&mut visible, ""),
                ).on_hover_text("显示/隐藏此组及其全部可控制子零件；源文件中已抑制的实例保持隐藏");
                if visibility.changed() {
                    actions.push(ModelTreeAction::SetVisibility(controllable_indices.clone(), visible));
                }
                let available = row_ui.available_width().max(1.0);
                let max_chars = ((available - 28.0) / 8.0).floor().clamp(4.0, 24.0) as usize;
                let display_name: String = child.name.chars().take(max_chars).collect();
                let display_name = if child.name.chars().count() > max_chars {
                    format!("{display_name}…")
                } else {
                    display_name
                };
                let header = egui::CollapsingHeader::new(display_name)
                    .id_salt(child.identity_path.clone())
                    .default_open(child.identity_path.len() <= 1)
                    .show(row_ui, |ui| {
                        ui.set_max_width(row_width);
                        ui.set_min_width(0.0);
                        draw_model_tree_node(ui, child, models, selected_model, filter, actions)
                    });
                header.header_response.on_hover_text(&child.name);
            });
        });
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
            row_ui.horizontal(|row_ui| {
                row_ui.set_max_width(row_width);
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
                    [label_width, 18.0],
                    egui::Label::new(label).truncate().sense(egui::Sense::click()),
                ).on_hover_text(format!("{}\n单击选择；双击定位到此构件", model.name));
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
    folded_aag: Option<Arc<aag_fold::FoldedAag>>,
    native_instances: Option<Arc<feature_instances::Inventory>>,
    hole_patterns: Option<Arc<hole_patterns::Patterns>>,
    topo_features: Vec<topology_features::TopoGeomFeature>,
    supporting_evidence: Arc<Vec<legacy_quiddity::SupportingEvidenceRecord>>,
    projection_views: Arc<Vec<ModelProjectionView>>,
    candidate_count: usize,
    rejected_candidate_count: usize,
    recognizer_failure_count: usize,
}

enum FeatureRecognitionMessage {
    Completed {
        results: Vec<ModelRecognizedFeature>,
        topology_results: Vec<ModelGeometryTopology>,
        diagnostics: Vec<String>,
        elapsed: Duration,
    },
}

enum StepLoadMessage {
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
    let material = mix(base, cement, 0.78);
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
    feature_results: Vec<ModelRecognizedFeature>,
    geometry_topology_results: Vec<ModelGeometryTopology>,
    aag_document: Option<Arc<Document>>,
    feature_diagnostics: Vec<String>,
    feature_status: String,
    feature_running: bool,
    feature_receiver: Option<mpsc::Receiver<FeatureRecognitionMessage>>,
    feature_highlight_models: std::collections::HashSet<usize>,
    /// Per-model OCCT TShape face IDs to highlight; populated only through
    /// the consumer's unambiguous CAD-IR TopologyId mapping.
    feature_highlight_face_ids: std::collections::HashMap<usize, std::collections::HashSet<u64>>,
    /// Exact OCCT TShape edge IDs highlighted as overlaid 3D polylines.
    feature_highlight_edge_ids: std::collections::HashMap<(usize, cad_ir::GeometryId), std::collections::HashSet<u64>>,
    active_feature_category: Option<FeatureCategory>,
    selected_feature_result: Option<usize>,
    selected_topology_entity: Option<(usize, cad_ir::topology::TopologyId)>,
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
    show_console: bool,
    /// 帮助弹窗（帮助页 → 帮助）.
    show_help_dialog: bool,
    /// 关于弹窗（帮助页 → 关于）.
    show_about_dialog: bool,
    ribbon_tab: usize,
    theme: usize,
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
            feature_results: Vec::new(),
            geometry_topology_results: Vec::new(),
            aag_document: None,
            feature_diagnostics: Vec::new(),
            feature_status: "尚未执行 B-Rep 特征识别".into(),
            feature_running: false,
            feature_receiver: None,
            feature_highlight_models: std::collections::HashSet::new(),
            feature_highlight_face_ids: std::collections::HashMap::new(),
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
            show_console: false,
            show_help_dialog: false,
            show_about_dialog: false,
            ribbon_tab: 0,
            theme: 0,
        };
        startup_log("GPU pipelines initialized; empty CAD workspace is ready.");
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

    fn log(&mut self, message: impl Into<String>) {
        self.log.push(message.into());
        if self.log.len() > 500 {
            self.log.remove(0);
        }
    }

    fn can_export_selected_drawing(&self) -> bool {
        let Some(model_index) = self.selected_model else { return false };
        if let Some((topology_index, _)) = self.selected_topology_entity {
            if let Some(topology) = self.geometry_topology_results.get(topology_index) {
                if topology.model_index == model_index {
                    return topology.projection_views.len() == 4;
                }
            }
        }
        let candidates: Vec<_> = self.geometry_topology_results.iter()
            .filter(|topology| topology.model_index == model_index)
            .collect();
        candidates.len() == 1 && candidates[0].projection_views.len() == 4
    }

    fn selected_drawing_sheet(&self) -> Result<(DrawingSheet, Option<cad_ir::GeometryId>), String> {
        let model_index = self.selected_model
            .ok_or_else(|| "请先在模型树或视口中选择一个构件。".to_string())?;
        let selected_topology = self.selected_topology_entity
            .map(|(index, _)| index)
            .filter(|index| self.geometry_topology_results.get(*index)
                .is_some_and(|topology| topology.model_index == model_index));
        let candidates: Vec<_> = self.geometry_topology_results.iter()
            .enumerate()
            .filter(|(_, topology)| topology.model_index == model_index)
            .collect();
        let topology = if let Some(index) = selected_topology {
            self.geometry_topology_results.get(index)
                .ok_or_else(|| "当前选择的几何拓扑结果已失效，请重新选择构件。".to_string())?
        } else if candidates.len() == 1 {
            candidates[0].1
        } else if candidates.is_empty() {
            return Err("当前构件尚无 B-Rep 工程投影；请先完成拓扑识别。Mesh-only 几何不参与出图。".into());
        } else {
            return Err("当前构件包含多个几何体；请先在右侧拓扑属性中选择一个具体几何体，再出图。".into());
        };

        if topology.projection_views.len() != 4 {
            return Err(format!(
                "当前几何只有 {} 个工程视图；第一阶段要求主视、俯视、右视和等轴测全部生成。",
                topology.projection_views.len()
            ));
        }
        Ok((
            DrawingSheet {
                views: topology.projection_views.iter()
                    .map(|projection| projection.drawing.clone())
                    .collect(),
            },
            topology.geometry_id,
        ))
    }

    fn export_selected_drawing(&mut self) {
        let (sheet, geometry_id) = match self.selected_drawing_sheet() {
            Ok(result) => result,
            Err(error) => {
                self.status = error;
                return;
            }
        };
        let geometry_label = geometry_id.map_or_else(|| "selected".to_string(), |id| id.0.to_string());
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("SVG 工程图", &["svg"])
            .set_file_name(&format!("geometry_{geometry_label}.svg"))
            .save_file()
        {
            self.status = match sheet.to_svg(1600, 1100)
                .and_then(|svg| std::fs::write(&path, svg)
                    .map_err(|error| format!("写入 SVG 失败：{error}")))
            {
                Ok(()) => format!("四视图工程图已导出：{}", path.display()),
                Err(error) => error,
            };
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
                        let vertices = Self::build_model_vertices(&mesh, index, Some(0), None, &std::collections::HashSet::new(), None, &[], None, false);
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
                        step_ir_import::import_step(&worker_path)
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
        self.ir_exact_geometries = exact_geometries;

        // Bind restored OCCT solids to their placed viewport models.
        // A shared GeometryId stores its local-space solids only once
        // in the consumer output; resolve that canonical set for every
        // placed occurrence without duplicating ownership in the IR.
        let mut solids_by_geometry = std::collections::HashMap::new();
        for exact in &self.ir_exact_geometries {
            if !exact.occt_solids.is_empty() {
                solids_by_geometry
                    .entry(exact.geometry_id)
                    .or_insert_with(|| exact.occt_solids.iter().map(Solid::shallow).collect::<Vec<_>>());
            }
        }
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
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.feature_status = "尚未执行 B-Rep 特征识别".into();
    }

    fn start_feature_recognition(&mut self) {
        if self.feature_running {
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
        let cached_aags:std::collections::HashMap<_,_>=if self.aag_document.as_ref().is_some_and(|old|Arc::ptr_eq(old,&document)){
            self.geometry_topology_results.iter().filter_map(|r|Some((r.geometry_id?,r.aag.clone()?))).collect()
        }else{std::collections::HashMap::new()};
        self.aag_document=Some(document.clone());

        self.feature_results.clear();
        self.geometry_topology_results.clear();
        self.feature_diagnostics.clear();
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.feature_running = true;
        self.feature_status = format!("正在检查 {} 个唯一几何定义（仅对 B-Rep 执行识别）…", jobs.len());
        self.status = self.feature_status.clone();
        self.log(self.feature_status.clone());

        let (sender, receiver) = mpsc::channel();
        self.feature_receiver = Some(receiver);
        let worker = thread::Builder::new()
            .name("drafton-brep-feature-recognition".into())
            .spawn(move || {
                let started = Instant::now();
                let mut results = Vec::new();
                let mut topology_results = Vec::new();
                let mut diagnostics: Vec<String> = document.diagnostics.iter()
                    .filter(|diagnostic| diagnostic.code == "step.definition_brep_unavailable"
                        || diagnostic.code == "step.definition_geometry_unavailable")
                    .map(|diagnostic| format!("CAD-IR STEP 导入：{}", diagnostic.message))
                    .collect();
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
                    let (mut graph, isolation_diagnostics, topology_incomplete)=if let Some(cached)=cached_aags.get(&geometry_id).filter(|cached|
                        brep.validate_incidence().is_ok() && cached.nodes().len()==brep.faces.len()
                        && brep.faces.iter().all(|face|cached.nodes().contains_key(&face.id))
                        && cached.edges().len()==brep.edges.len()
                        && brep.edges.iter().all(|edge|cached.edges().contains_key(&edge.id))){
                        (cached.clone(),Vec::new(),false)
                    }else{
                        match brep_aag::BrepAag::build_isolated_components(brep){
                            Ok((graph,report))=>{
                                let incomplete=!report.is_empty();
                                (Arc::new(graph),report,incomplete)
                            }
                            Err(error)=>{
                                diagnostics.push(format!("Geometry {}：AAG 无法安全隔离拓扑错误：{error}",geometry_id.0));
                                continue;
                            }
                        }
                    };
                    for detail in isolation_diagnostics{
                        diagnostics.push(format!("Geometry {}：{}",geometry_id.0,detail));
                    }
                    if topology_incomplete{
                        let topo_features=topology_features::recognize_with_aag(brep,&graph);
                        let summary=legacy_quiddity::summarize_aag_topology(brep,&graph);
                        diagnostics.push(format!(
                            "Geometry {}：部分 B-Rep 拓扑分析完成；有效 Face={}，有效 Edge={}，几何拓扑特征={}；加工特征识别=跳过（源拓扑不完整，禁止不完整输入进入加工识别）。",
                            geometry_id.0,graph.nodes().len(),graph.edges().values().filter(|edge|!edge.faces.is_empty()).count(),topo_features.len()
                        ));
                        for model_index in model_indices{
                            topology_results.push(ModelGeometryTopology{
                                model_index,geometry_id:Some(geometry_id),aag:Some(graph.clone()),
                                folded_aag:None,native_instances:None,hole_patterns:None,
                                summary:summary.clone(),topo_features:topo_features.clone(),
                                supporting_evidence:Arc::new(Vec::new()),candidate_count:0,
                                rejected_candidate_count:0,projection_views:Arc::new(Vec::new()),
                                recognizer_failure_count:0,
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
                        if graph.source()!=brep_aag::DihedralSource::Unclassified{
                            Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(),brep_aag::DihedralSource::Unclassified);
                        }
                        let summary=legacy_quiddity::summarize_aag_topology(brep,&graph);
                        let topo_features=topology_features::recognize_with_aag(brep,&graph);
                        for model_index in model_indices {
                            topology_results.push(ModelGeometryTopology {
                                model_index,
                                geometry_id: Some(geometry_id),
                                    aag: Some(graph.clone()),
                                    folded_aag: None,
                                    native_instances: None,
                                    hole_patterns: None,
                                summary: summary.clone(),
                                topo_features: topo_features.clone(),
                                supporting_evidence: Arc::new(Vec::new()),
                                candidate_count: 0,
                                rejected_candidate_count: 0,
                                projection_views: Arc::new(Vec::new()),
                                recognizer_failure_count: 0,
                            });
                        }
                        diagnostics.push(format!(
                            "Geometry {}：长度单位未知；已完成拓扑图和解析几何关系分析；凸/凹/相切及加工尺寸判定需要可信单位与公差，已保留为未定。",
                            geometry_id.0
                        ));
                        continue;
                    };
                    let native_hlr = native_hlr_inputs.get(&geometry_id).and_then(|native| {
                        match verify_recovered_native_identity(brep, native) {
                            Ok(()) => Some(native),
                            Err(error) => {
                                diagnostics.push(format!("Geometry {}：OCCT 原始 Face/Edge 身份核验失败：{error}；仅保留 CAD-IR 拓扑分析", geometry_id.0));
                                None
                            }
                        }
                    });
                    if native_hlr.is_none() {
                        if graph.source() == brep_aag::DihedralSource::Occt {
                            Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(),brep_aag::DihedralSource::Unclassified);
                        }
                        diagnostics.push(format!("Geometry {}：无完整核验的 OCCT Face/Edge 映射；原生凸凹、相切及加工识别证据不可用", geometry_id.0));
                    }
                    let projection_views = project_geometry_views(
                        brep, unit_scale, geometry_id, native_hlr, &mut diagnostics,
                    );
                    let native_adjacency = if graph.source()==brep_aag::DihedralSource::Occt && native_hlr.is_some()
                        && graph.edges().iter().filter(|(_,edge)|edge.topology==brep_aag::EdgeTopology::Manifold)
                            .all(|(id,_)|graph.dihedrals().contains_key(id)) {
                        Some(graph.dihedrals().clone())
                    }else{native_hlr.and_then(|native| {
                        match drawing_engine::classify_occt_adjacencies(&native.solids, &native.shells, &native.occt_edge_ids) {
                            Ok(value) if value.len() == graph.edges().len()
                                && graph.edges().keys().all(|id| value.contains_key(id)) => Some(value),
                            Ok(_) => {
                                diagnostics.push(format!("Geometry {}：OCCT 逐边邻接覆盖不完整；拒绝原生二面角证据", geometry_id.0));
                                None
                            }
                            Err(error) => {
                                diagnostics.push(format!("Geometry {}：OCCT 逐边邻接失败：{error}", geometry_id.0));
                                None
                            }
                        }
                    })};
                    if let Some(edges)=native_adjacency.as_ref(){
                        Arc::make_mut(&mut graph).set_dihedrals(edges,brep_aag::DihedralSource::Occt);
                        use crate::topology::EdgeAdjacencyKind;
                        let counts = |kind| graph.dihedrals().values().filter(|value| **value == kind).count();
                        diagnostics.push(format!("Geometry {}：OCCT 流形边二面角；凸={} 凹={} 相切={} 未定={}",
                            geometry_id.0, counts(EdgeAdjacencyKind::Convex), counts(EdgeAdjacencyKind::Concave),
                            counts(EdgeAdjacencyKind::Smooth), counts(EdgeAdjacencyKind::Unknown)));
                    } else if graph.source()==brep_aag::DihedralSource::Occt {
                        Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(),brep_aag::DihedralSource::Unclassified);
                    }
                    // A valid incidence graph alone is not manufacturing evidence.
                    // Keep geometry recognition independent of the native machining gate.
                    if native_hlr.is_none() || native_adjacency.is_none() {
                        Arc::make_mut(&mut graph).set_dihedrals(&std::collections::BTreeMap::new(),brep_aag::DihedralSource::Unclassified);
                        let topo_features=topology_features::recognize_with_aag(brep,&graph);
                        let summary=legacy_quiddity::summarize_aag_topology(brep,&graph);
                        let projection_views=Arc::new(projection_views);
                        diagnostics.push(format!("Geometry {}：几何拓扑特征={}；加工识别未执行（缺少完整核验的原生拓扑或逐边证据），不计为零候选成功。",geometry_id.0,topo_features.len()));
                        for model_index in model_indices {
                            topology_results.push(ModelGeometryTopology{
                                model_index,geometry_id:Some(geometry_id),aag:Some(graph.clone()),
                                folded_aag:None,native_instances:None,hole_patterns:None,
                                summary:summary.clone(),topo_features:topo_features.clone(),
                                supporting_evidence:Arc::new(Vec::new()),projection_views:projection_views.clone(),
                                candidate_count:0,rejected_candidate_count:0,recognizer_failure_count:0,
                            });
                        }
                        continue;
                    }
                    let (inventory,native_evidence,recess_candidates,native_topo,folded_aag,folded_features)=
                        native_feature_pipeline(brep,&graph,geometry_id,unit_scale,native_hlr,native_adjacency.is_some(),&mut diagnostics);
                    let native_instances=Arc::new(inventory);
                    let hole_patterns=Arc::new(hole_patterns::recognize(brep,&graph,&native_instances,unit_scale));
                    if !hole_patterns.complete{
                        diagnostics.push(format!("Geometry {}：孔阵列搜索未完整完成，不发布部分阵列。",geometry_id.0));
                    }
                    if !native_instances.relations_complete{
                        diagnostics.push(format!("Geometry {}：原生实例关系搜索超限；未发布部分关系，不可用于自动标注。",geometry_id.0));
                    }
                    if !native_instances.contacts_complete{
                        diagnostics.push(format!("Geometry {}：原生实例边界接触搜索未完整完成；不发布部分接触证据。",geometry_id.0));
                    }
                    match legacy_quiddity::recognize_brep_with_aag(brep,&graph,unit_scale,native_adjacency.as_ref()) {
                        Ok(mut recognition) => {
                            let native_faces = native_evidence.iter().flat_map(|record| record.defining_faces.iter().copied())
                                .collect::<std::collections::BTreeSet<_>>();
                            if !native_faces.is_empty() {
                                let covered = recognition.features.iter().flat_map(|feature| feature.defining_faces.iter()
                                    .chain(feature.constituent_faces.iter()).copied())
                                    .filter(|id| native_faces.contains(id)).collect::<std::collections::BTreeSet<_>>();
                                diagnostics.push(format!("Geometry {}：原生识别定义面 {} 项，旧识别已接受特征覆盖其中 {} 个 Face；仅比较源面覆盖，不代表识别准确率。",
                                    geometry_id.0, native_faces.len(), covered.len()));
                            }
                            let offset = recognition.features.iter().map(|f|f.evidence_index)
                                .chain(recognition.supporting_evidence.iter().map(|r|r.evidence_index))
                                .max().map_or(0, |index|index.saturating_add(1));
                            recognition.supporting_evidence.extend(native_evidence.iter().cloned().enumerate().map(|(i,mut record)| {
                                record.evidence_index = offset.saturating_add(i);
                                record
                            }));
                            let projection_view_ids = projection_views.iter()
                                .map(|projection| projection.view)
                                .collect::<Vec<_>>();
                            let projection_inputs = projection_views.iter()
                                .map(|projection| (projection.view, projection.curves.as_slice()))
                                .collect::<Vec<_>>();
                            let mut annotations = legacy_quiddity::build_drawing_annotation_candidates(
                                &recognition.features, &projection_view_ids,
                            );
                            annotations.extend(legacy_quiddity::build_overall_dimension_candidates(
                                &projection_inputs,
                            ));
                            let mut projection_views = projection_views;
                            for projection in &mut projection_views {
                                projection.annotations = annotations.iter()
                                    .filter(|annotation| annotation.view == projection.view)
                                    .cloned().collect();
                            }
                            let projection_views = Arc::new(projection_views);
                            if native_adjacency.is_none(){Arc::make_mut(&mut graph).set_dihedrals(&recognition.edge_adjacencies,brep_aag::DihedralSource::Legacy);}
                            let mut topo_features=native_topo.clone().unwrap_or_else(||topology_features::recognize_with_aag(brep,&graph));
                            let geometry_topology_feature_count=topo_features.len();
                            if let Some(fold)=folded_aag.as_ref(){
                                topo_features.extend(fold.junctions().iter().map(aag_fold::JunctionEvidence::feature));
                                topo_features.extend(folded_features.iter().cloned());
                            }
                            topo_features.extend(recess_candidates.iter().cloned());
                            topology_features::append_verified_transitions(&mut topo_features, &recognition.features);
                            diagnostics.extend(recognition.diagnostics.iter().cloned().map(|message| {
                                format!("Geometry {}：{message}", geometry_id.0)
                            }));
                            diagnostics.push(format!(
                                "Geometry {}：识别统计分流——几何拓扑特征={} 项；加工特征={} 项；候选={}，拒绝={}，识别器失败={}。两类结果独立计数，不合并计算准确率。",
                                geometry_id.0,geometry_topology_feature_count,recognition.features.len(),
                                recognition.candidate_count,recognition.rejected_candidate_count,recognition.recognizer_failure_count
                            ));
                            let summary=legacy_quiddity::summarize_aag_topology(brep,&graph);
                            let supporting_evidence=Arc::new(recognition.supporting_evidence.clone());
                            for model_index in model_indices {
                                topology_results.push(ModelGeometryTopology {
                                    model_index,
                                    geometry_id: Some(geometry_id),
                                    aag: Some(graph.clone()),
                                    folded_aag: folded_aag.clone(),
                                    native_instances: Some(native_instances.clone()),
                                    hole_patterns: Some(hole_patterns.clone()),
                                    summary: summary.clone(),
                                    topo_features: topo_features.clone(),
                                    supporting_evidence: supporting_evidence.clone(),
                                    projection_views: projection_views.clone(),
                                    candidate_count: recognition.candidate_count,
                                    rejected_candidate_count: recognition.rejected_candidate_count,
                                    recognizer_failure_count: recognition.recognizer_failure_count,
                                });
                                let feature_base = results.len();
                                for feature in &recognition.features {
                                    let mut feature = feature.clone();
                                    for relation in &mut feature.relations {
                                        for related in &mut relation.related_feature_indices {
                                            *related += feature_base;
                                        }
                                    }
                                    results.push(ModelRecognizedFeature {
                                        model_index,
                                        geometry_id: Some(geometry_id),
                                        feature,
                                    });
                                }
                            }
                        }
                        Err(error) => {
                            let projection_views = Arc::new(projection_views);
                            diagnostics.push(format!("Geometry {}：{error}", geometry_id.0));
                            let adjacency = match native_adjacency.clone().map(Ok).unwrap_or_else(|| legacy_quiddity::classify_brep_adjacencies_with_aag(brep,&graph,unit_scale)) {
                                Ok(value) => value,
                                Err(adjacency_error) => {
                                    diagnostics.push(format!("Geometry {}：逐边二面角判定未完成：{adjacency_error}", geometry_id.0));
                                    std::collections::BTreeMap::new()
                                }
                            };
                            if native_adjacency.is_none(){Arc::make_mut(&mut graph).set_dihedrals(&adjacency,brep_aag::DihedralSource::Legacy);}
                            let mut topo_features=native_topo.clone().unwrap_or_else(||topology_features::recognize_with_aag(brep,&graph));
                            if let Some(fold)=folded_aag.as_ref(){
                                topo_features.extend(fold.junctions().iter().map(aag_fold::JunctionEvidence::feature));
                                topo_features.extend(folded_features.iter().cloned());
                            }
                            topo_features.extend(recess_candidates.iter().cloned());
                            let summary=legacy_quiddity::summarize_aag_topology(brep,&graph);
                            let native_evidence = Arc::new(native_evidence);
                            for model_index in model_indices {
                                topology_results.push(ModelGeometryTopology {
                                    model_index,
                                    geometry_id: Some(geometry_id),
                                    aag: Some(graph.clone()),
                                    folded_aag: folded_aag.clone(),
                                    native_instances: Some(native_instances.clone()),
                                    hole_patterns: Some(hole_patterns.clone()),
                                    summary: summary.clone(),
                                    topo_features: topo_features.clone(),
                                    supporting_evidence: native_evidence.clone(),
                                    projection_views: projection_views.clone(),
                                    candidate_count: 0,
                                    rejected_candidate_count: 0,
                                    recognizer_failure_count: 1,
                                });
                            }
                        }
                    }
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
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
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
                    let mut file = File::open(&path).map_err(|error| format!("STEP 文件打开失败：{error}"))?;
                    let assembly = Solid::read_step_assembly(&mut file)
                        .map_err(|error| format!("OCCT STEP B-Rep 读取失败：{error:?}"))?;
                    if assembly.solids.is_empty() {
                        return Err("STEP 中没有可用的原生 B-Rep Solid".into());
                    }
                    for (solid_index, (_, solid)) in assembly.solids.into_iter().enumerate() {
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

                    let native = NativeHlrInput {
                        solids: vec![solid],
                        shells: Vec::new(),
                        occt_face_ids: snapshot.faces,
                        occt_edge_ids: snapshot.edges,
                    };
                    let adjacency = drawing_engine::classify_occt_adjacencies(
                        &native.solids, &native.shells, &native.occt_edge_ids,
                    ).map_err(|error| format!("OCCT 原生边邻接分类失败：{error}"))?;
                    if graph.edges().keys().any(|id| !adjacency.contains_key(id)) {
                        return Err("OCCT 原生边邻接分类不完整；拒绝继续发布拓扑结果".into());
                    }
                    graph.set_dihedrals(&adjacency, brep_aag::DihedralSource::Occt);
                    let graph = Arc::new(graph);
                    let mut pipeline_diagnostics = Vec::new();
                    let (inventory, native_evidence, recess_candidates, native_topo, folded_aag, folded_features) =
                        native_feature_pipeline(
                            brep, &graph, geometry_id, 1.0, Some(&native), true,
                            &mut pipeline_diagnostics,
                        );
                    diagnostics.extend(pipeline_diagnostics);

                    let hole_patterns = Arc::new(hole_patterns::recognize(
                        brep, &graph, &Arc::new(inventory.clone()), 1.0,
                    ));
                    if !hole_patterns.complete {
                        diagnostics.push("孔阵列搜索未完整完成；未发布部分阵列。".into());
                    }
                    if !inventory.relations_complete {
                        diagnostics.push("原生实例关系搜索未完整完成；未发布部分关系。".into());
                    }

                    let mut topo_features = native_topo.unwrap_or_else(|| {
                        topology_features::recognize_with_aag(brep, &graph)
                    });
                    if let Some(fold) = folded_aag.as_ref() {
                        topo_features.extend(fold.junctions().iter().map(aag_fold::JunctionEvidence::feature));
                    }
                    topo_features.extend(folded_features);
                    topo_features.extend(recess_candidates);
                    let summary = legacy_quiddity::summarize_aag_topology(brep, &graph);
                    let projection_views = Arc::new(project_geometry_views(
                        brep, 1.0, geometry_id, Some(&native), &mut diagnostics,
                    ));

                    let recognition = legacy_quiddity::recognize_brep_with_aag(
                        brep, &graph, 1.0, Some(&adjacency),
                    );
                    let (supporting_evidence, candidate_count, rejected_count, failure_count) =
                        match recognition {
                            Ok(mut recognition) => {
                                topology_features::append_verified_transitions(
                                    &mut topo_features, &recognition.features,
                                );
                                let offset = recognition.supporting_evidence.iter()
                                    .map(|item| item.evidence_index).max()
                                    .map_or(0, |value| value.saturating_add(1));
                                recognition.supporting_evidence.extend(
                                    native_evidence.into_iter().enumerate().map(|(index, mut item)| {
                                        item.evidence_index = offset.saturating_add(index);
                                        item
                                    })
                                );
                                for feature in recognition.features {
                                    results.push(ModelRecognizedFeature {
                                        model_index: 0,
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
                                (Arc::new(native_evidence), 0, 0, 1)
                            }
                        };

                    topology_results.push(ModelGeometryTopology {
                        model_index: 0,
                        geometry_id: Some(geometry_id),
                        aag: Some(graph),
                        folded_aag,
                        native_instances: Some(Arc::new(inventory)),
                        hole_patterns: Some(hole_patterns),
                        summary,
                        topo_features,
                        supporting_evidence,
                        projection_views,
                        candidate_count,
                        rejected_candidate_count: rejected_count,
                        recognizer_failure_count: failure_count,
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
            Ok(FeatureRecognitionMessage::Completed { results, topology_results, diagnostics, elapsed }) => {
                self.feature_receiver = None;
                self.feature_running = false;
                self.feature_results = results;
                self.geometry_topology_results = topology_results;
                self.feature_diagnostics = diagnostics;
                self.active_feature_category = None;
                self.feature_highlight_models = self.feature_results.iter()
                    .map(|item| item.model_index).collect();
                let component_count = self.feature_highlight_models.len();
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
                let native_candidate_count:usize=self.geometry_topology_results.iter()
                    .filter_map(|item|item.native_instances.as_ref())
                    .map(|inventory|inventory.instances.len()).sum();
                let native_incomplete_components=self.geometry_topology_results.iter()
                    .filter_map(|item|item.native_instances.as_ref())
                    .filter(|inventory|!inventory.producers_complete||!inventory.relations_complete||
                        !inventory.resolution.as_ref().is_some_and(|resolution|resolution.complete)).count();
                self.feature_status.push_str(&format!(" 原生候选实例 {} 项（非已验证加工特征），原生识别不完整构件 {} 个。",
                    native_candidate_count,native_incomplete_components));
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

    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
    fn set_feature_category_highlight(&mut self, category: FeatureCategory) {
        self.feature_highlight_face_ids.clear();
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
            + self.feature_highlight_face_ids.len()
            + self.feature_highlight_edge_ids.keys().map(|(model_index, _)| *model_index)
                .collect::<std::collections::HashSet<_>>().len();
        self.status = format!("{}：高亮 {} 个构件/实体集合", category.label(), count);
    }

    /// Highlight every accepted machining feature belonging to one Quiddity family.
    /// The mapping is always resolved through the exact CAD-IR GeometryId and TopologyId.
    fn set_feature_family_highlight(&mut self, family: &str) {
        let matches = self.feature_results.iter()
            .filter(|item| item.feature.family == family)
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
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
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
            let face_ids = self.resolve_highlight_face_ids(*model_index, *geometry_id, source_faces.iter().copied());
            let edge_ids = self.resolve_highlight_edge_ids(*model_index, *geometry_id, source_edges.iter().copied());
            face_count += face_ids.len();
            edge_count += edge_ids.len();
            let has_exact_ids = !face_ids.is_empty() || !edge_ids.is_empty();
            if !face_ids.is_empty() {
                self.feature_highlight_face_ids.entry(*model_index).or_default().extend(face_ids);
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
        if self.feature_highlight_face_ids.is_empty() && self.feature_highlight_edge_ids.is_empty() {
            self.feature_highlight_models.extend(matches.iter().map(|item| item.0));
        }
        self.selected_model = matches.first().map(|item| item.0);
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "{}：{} 项结果，覆盖 {} 个构件，精确高亮 {} 个 Face、{} 条 Edge",
            legacy_quiddity::family_label(family),
            matches.len(),
            matches.iter().map(|item| item.0).collect::<std::collections::HashSet<_>>().len(),
            face_count,
            edge_count,
        );
    }

    /// Highlight all topology entities of one exact topology/geometry class.
    fn set_topology_kind_highlight(&mut self, kind: topology_features::TopoGeomFeatureKind) {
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
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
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
                    let ids = self.resolve_highlight_face_ids(*model_index, *geometry_id, source_ids);
                    face_count += ids.len();
                    if !ids.is_empty() {
                        self.feature_highlight_face_ids.entry(*model_index).or_default().extend(ids);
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
                        self.feature_highlight_models.insert(*model_index);
                    }
                }
                _ => { self.feature_highlight_models.insert(*model_index); }
            }
        }
        if edge_count > 0 {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        self.selected_model = matches.first().map(|item| item.0);
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "{}：{} 项拓扑结果，覆盖 {} 个构件，精确高亮 {} 个 Face、{} 条 Edge",
            kind.label(),
            matches.len(),
            matches.iter().map(|item| item.0).collect::<std::collections::HashSet<_>>().len(),
            face_count,
            edge_count,
        );
    }

    fn clear_feature_highlights(&mut self) {
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
        self.feature_highlight_edge_ids.clear();
        self.active_feature_category = None;
        self.selected_feature_result = None;
        self.selected_topology_entity = None;
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = "已清除特征识别高亮".into();
    }

    fn resolve_highlight_face_ids(
        &self,
        model_index: usize,
        geometry_id: Option<cad_ir::GeometryId>,
        source_face_ids: impl IntoIterator<Item = cad_ir::topology::TopologyId>,
    ) -> std::collections::HashSet<u64> {
        let Some(geometry_id) = geometry_id else { return std::collections::HashSet::new() };
        let has_occt_face_viewport = self.ir_exact_geometries.iter().any(|exact| {
            exact.geometry_id == geometry_id
                && exact.viewport_model_index == Some(model_index)
                && exact.viewport_uses_occt_face_ids
        });
        if !has_occt_face_viewport {
            return std::collections::HashSet::new();
        }
        let Some(mapping) = self.ir_exact_geometries.iter().find(|exact| {
            exact.geometry_id == geometry_id && !exact.occt_face_ids.is_empty()
        }) else { return std::collections::HashSet::new() };
        source_face_ids.into_iter()
            .filter_map(|source_id| mapping.occt_face_ids.get(&source_id).copied())
            .collect()
    }

    fn resolve_highlight_edge_ids(
        &self,
        model_index: usize,
        geometry_id: Option<cad_ir::GeometryId>,
        source_edge_ids: impl IntoIterator<Item = cad_ir::topology::TopologyId>,
    ) -> std::collections::HashSet<u64> {
        let Some(geometry_id) = geometry_id else { return std::collections::HashSet::new() };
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
        let face_ids = self.resolve_highlight_face_ids(model_index, item.geometry_id, source_faces);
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
            .or_else(|| item.feature.boundary_edges.first().copied());
        self.selected_topology_entity = source_entity.and_then(|entity_id| {
            self.geometry_topology_results.iter().position(|topology| {
                topology.model_index == model_index && topology.geometry_id == item.geometry_id
            }).map(|topology_index| (topology_index, entity_id))
        });

        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
        self.feature_highlight_edge_ids.clear();
        if !edge_ids.is_empty() {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        if face_ids.is_empty() && edge_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            if !face_ids.is_empty() {
                self.feature_highlight_face_ids.insert(model_index, face_ids.clone());
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = item.geometry_id {
                    self.feature_highlight_edge_ids.insert((model_index, geometry_id), edge_ids.clone());
                }
            }
        }
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = if !face_ids.is_empty() || !edge_ids.is_empty() {
            format!(
                "已定位 {} 的{}特征（{}）：精确高亮 {} 个 Face、{} 条 Edge",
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
            "Face" => std::iter::once(feature.entity_id)
                .chain(feature.related_entity_ids.iter().copied()).collect::<Vec<_>>(),
            "Edge" | "Loop" => feature.related_entity_ids.clone(),
            _ => feature.related_entity_ids.clone(),
        };
        let face_ids = self.resolve_highlight_face_ids(model_index, geometry_id, source_faces);
        let linked_feature = self.feature_results.iter().position(|item| {
            item.model_index == model_index
                && item.geometry_id == geometry_id
                && (
                    item.feature.defining_faces.contains(&feature.entity_id)
                    || item.feature.constituent_faces.contains(&feature.entity_id)
                    || item.feature.host_faces.contains(&feature.entity_id)
                    || item.feature.instance_face_groups.iter().any(|group| group.contains(&feature.entity_id))
                    || item.feature.defining_edges.contains(&feature.entity_id)
                    || item.feature.boundary_edges.contains(&feature.entity_id)
                    || feature.related_entity_ids.iter().any(|related| {
                        item.feature.defining_faces.contains(related)
                            || item.feature.constituent_faces.contains(related)
                    })
                )
        });

        self.selected_model = Some(model_index);
        self.selected_face = None;
        self.selected_edge = None;
        self.active_feature_category = linked_feature
            .and_then(|index| self.feature_results.get(index).map(|item| item.feature.category));
        self.selected_feature_result = linked_feature;
        self.selected_topology_entity = Some((topology_index, feature.entity_id));
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
        self.feature_highlight_edge_ids.clear();
        if !edge_ids.is_empty() {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        if edge_ids.is_empty() && face_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            if !face_ids.is_empty() {
                self.feature_highlight_face_ids.insert(model_index, face_ids.clone());
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = geometry_id {
                    self.feature_highlight_edge_ids.insert((model_index, geometry_id), edge_ids.clone());
                }
            }
        }
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = if !edge_ids.is_empty() || !face_ids.is_empty() {
            format!(
                "已定位 {}：{} #{}；关联加工特征 {} 项，精确高亮 {} 个 Face、{} 条 Edge",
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
                .map(|feature| feature.related_entity_ids.clone())
                .unwrap_or_default(),
        };
        let face_ids = self.resolve_highlight_face_ids(model_index, geometry_id, source_faces);
        let linked_feature = self.feature_results.iter().position(|item| {
            item.model_index == model_index
                && item.geometry_id == geometry_id
                && (
                    item.feature.defining_faces.contains(&source_id)
                    || item.feature.constituent_faces.contains(&source_id)
                    || item.feature.host_faces.contains(&source_id)
                    || item.feature.instance_face_groups.iter().any(|group| group.contains(&source_id))
                    || item.feature.defining_edges.contains(&source_id)
                    || item.feature.boundary_edges.contains(&source_id)
                )
        });
        self.selected_model = Some(model_index);
        self.selected_face = None;
        self.selected_edge = None;
        self.selected_feature_result = linked_feature;
        self.active_feature_category = linked_feature
            .and_then(|index| self.feature_results.get(index).map(|item| item.feature.category));
        self.selected_topology_entity = Some((topology_index, source_id));
        self.feature_highlight_models.clear();
        self.feature_highlight_face_ids.clear();
        self.feature_highlight_edge_ids.clear();
        if !edge_ids.is_empty() {
            self.display_mode = DisplayMode::ShadedWithEdges;
        }
        if edge_ids.is_empty() && face_ids.is_empty() {
            self.feature_highlight_models.insert(model_index);
        } else {
            if !face_ids.is_empty() {
                self.feature_highlight_face_ids.insert(model_index, face_ids.clone());
            }
            if !edge_ids.is_empty() {
                if let Some(geometry_id) = geometry_id {
                    self.feature_highlight_edge_ids.insert((model_index, geometry_id), edge_ids.clone());
                }
            }
        }
        self.mark_all_models_dirty();
        self.geometry_dirty = true;
        self.render_dirty = true;
        self.status = format!(
            "{} 投影曲线来源 {} #{}；关联加工特征 {} 项，精确高亮 {} 个 Face、{} 条 Edge",
            model_name,
            match source { ProjectionSource::Edge(_) => "Edge", ProjectionSource::Face(_) => "Face" },
            source_id.0,
            if linked_feature.is_some() { 1 } else { 0 },
            face_ids.len(),
            edge_ids.len(),
        );
    }

    fn draw_feature_recognition_results(&mut self, ui: &mut egui::Ui) {
        let mut selected_result = None;
        let mut selected_related_result = None;
        let mut selected_topology_feature = None;
        let mut selected_projection_source = None;
        let mut clear_highlights = false;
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
                                        brep_aag::DihedralSource::Legacy=>"旧识别适配",
                                        brep_aag::DihedralSource::Unclassified=>"未分类",
                                    };
                                    ui.label(format!("共享 AAG：{} 个节点 / {} 条面间连接；二面角来源：{}",graph.nodes().len(),graph.pairs().len(),source));
                                }
                                if let Some(view)=&topology.folded_aag{
                                    ui.collapsing(format!("AAG 虚拟折叠：{} 面隐藏 / {} 节点保留 / {} 推导连接",
                                        view.hidden().len(),view.visible_count(),view.bridges().len()),|ui|{
                                        ui.label(egui::RichText::new("仅识别图视图；原始 B-Rep、真实邻接、投影与尺寸均未修改。推导连接无凸凹结论。").small().weak());
                                        ui.label(format!("因歧义、冲突或证据不足拒绝 {} 组",view.rejected()));
                                        for records in view.bridges().values().flatten().take(64){
                                            let label=match records.kind{
                                                aag_fold::TransitionKind::Fillet=>"圆角",
                                                aag_fold::TransitionKind::Chamfer=>"倒角",
                                            };
                                            ui.collapsing(format!("{label}虚拟连接 Face {} ↔ {}（{} 面）",
                                                records.hosts[0].0,records.hosts[1].0,records.suppressed.len()),|ui|{
                                                ui.horizontal_wrapped(|ui|{
                                                    ui.label("支撑面：");
                                                    for face in records.hosts{
                                                        if ui.small_button(format!("Face {}",face.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Face(face)));
                                                        }
                                                    }
                                                });
                                                ui.horizontal_wrapped(|ui|{
                                                    ui.label("虚拟隐藏面：");
                                                    for &face in records.suppressed.iter().take(64){
                                                        if ui.small_button(format!("Face {}",face.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Face(face)));
                                                        }
                                                    }
                                                    if records.suppressed.len()>64{ui.label("…");}
                                                });
                                                for contact in records.host_contacts.iter().chain(records.internal_seams.iter()).chain(records.terminal_contacts.iter()).take(128){
                                                    ui.horizontal_wrapped(|ui|{
                                                        ui.label(format!("原接触 {} ↔ {}：",contact.transition.0,contact.neighbor.0));
                                                        for &edge in contact.edges.iter().take(16){
                                                            if ui.small_button(format!("Edge {}",edge.0)).clicked(){
                                                                selected_projection_source=Some((topology_index,ProjectionSource::Edge(edge)));
                                                            }
                                                        }
                                                    });
                                                }
                                                ui.label(format!("端部接触 {} 组；保留来源，不自动建立额外推导边。",records.terminal_contacts.len()));
                                            });
                                        }
                                        if view.bridges().values().map(Vec::len).sum::<usize>()>64{
                                            ui.label("仅显示前 64 组，完整记录保留在图视图中。");
                                        }
                                    });
                                }
                                if let Some(patterns)=&topology.hole_patterns{
                                    ui.collapsing(format!("原生孔阵列候选：{} 组 / {} 未定",patterns.groups.len(),patterns.skipped),|ui|{
                                        ui.label("仅完整等距几何布局；不推断 CAD 参数化阵列历史或缺失成员。");
                                        if !patterns.complete{ui.label("搜索超限或实例关系未完成；未发布部分结果。");}
                                        for pattern in patterns.groups.iter().take(128){
                                            ui.collapsing(format!("{} · {} 孔",pattern.layout.label(),pattern.members.len()),|ui|{
                                                ui.label(format!("孔径 ⌀{:.4} mm / 轴向长度 {:.4} mm",pattern.diameter,pattern.depth));
                                                match &pattern.layout{
                                                    hole_patterns::Layout::Linear{pitch}=>{ui.label(format!("间距 {pitch:.4} mm"));}
                                                    hole_patterns::Layout::Rectangular{rows,columns,pitch}=>{
                                                        ui.label(format!("{} × {}，列/行间距 {:.4} / {:.4} mm",columns,rows,pitch[0],pitch[1]));
                                                    }
                                                    hole_patterns::Layout::Circular{center,pitch_circle_diameter,angle_deg}=>{
                                                        ui.label(format!("节圆 ⌀{pitch_circle_diameter:.4} mm，角间距 {angle_deg:.4}°"));
                                                        ui.label(format!("局部圆心 ({:.4}, {:.4}, {:.4}) mm",center[0],center[1],center[2]));
                                                    }
                                                }
                                                if ui.small_button(format!("入口支撑 Face {}",pattern.host.0)).clicked(){
                                                    selected_projection_source=Some((topology_index,ProjectionSource::Face(pattern.host)));
                                                }
                                                ui.horizontal_wrapped(|ui|{
                                                    for &face in &pattern.faces{
                                                        if ui.small_button(format!("Face {}",face.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Face(face)));
                                                        }
                                                    }
                                                });
                                            });
                                        }
                                        if patterns.groups.len()>128{ui.label("仅显示前 128 组；完整结果保留在内存。");}
                                    });
                                }
                                if let Some(inventory)=&topology.native_instances{
                                    ui.collapsing(format!("原生特征实例：{} 项 / {} 重复证据 / {} 拒绝",
                                        inventory.instances.len(),inventory.duplicates,inventory.rejected),|ui|{
                                        ui.label("独立原生实例清单：不替代旧识别，不参与自动标注；共享面不等于冲突或加工顺序。");
                                        if !inventory.relations_complete{
                                            ui.label(egui::RichText::new("关系搜索超限：关系清单未完成").color(egui::Color32::YELLOW));
                                        }
                                        let mut counts=std::collections::BTreeMap::new();
                                        for v in &inventory.instances{*counts.entry(v.key.family).or_insert(0usize)+=1;}
                                        ui.horizontal_wrapped(|ui|{
                                            for (family,count) in counts{ui.label(format!("{}：{}",family.label(),count));}
                                        });
                                        if let Some(graph)=&topology.aag{
                                            if ui.button("导出原生特征评估 JSON").clicked(){
                                                if let Some(path)=rfd::FileDialog::new().add_filter("JSON",&["json"])
                                                    .set_file_name("drafton-feature-inventory.json").save_file(){
                                                    let export=feature_instances::evaluation_export(graph,inventory,topology.geometry_id.map(|id|id.0));
                                                    self.status=match serde_json::to_vec_pretty(&export){
                                                        Ok(bytes)=>match std::fs::write(&path,bytes){
                                                            Ok(())=>format!("原生特征评估已导出：{}",path.display()),
                                                            Err(e)=>format!("写入评估文件失败：{e}"),
                                                        },
                                                        Err(e)=>format!("序列化评估文件失败：{e}"),
                                                    };
                                                }
                                            }
                                        }
                                        let grades=feature_instances::evidence_grades(inventory);
                                        for (index,v) in inventory.instances.iter().enumerate().take(128){
                                            ui.collapsing(format!("#{} {} · Solid {}{}",index+1,v.key.family.label(),v.key.solid.0,
                                                if v.inconsistent_duplicate{" · 参数冲突"}else{""}),|ui|{
                                                ui.label(format!("证据分级：{}（不代表加工意图或自动标注许可）",grades[index].label()));
                                                if let Some(res)=&inventory.resolution{
                                                    if let Some(d)=res.dispositions.get(index){
                                                        ui.label(format!("归属状态：{}",d.label()));
                                                    }
                                                    if let Some(ps)=res.parents.get(index){
                                                        if !ps.is_empty(){ui.label(format!("包含父实例：{:?}",ps.iter().map(|i|i+1).collect::<Vec<_>>()));}
                                                    }
                                                }
                                                for (label,faces) in [("定义面",&v.key.defining),("组成面",&v.key.constituent),
                                                    ("支撑面",&v.key.hosts),("底面证据",&v.key.bottom)]{
                                                    ui.horizontal_wrapped(|ui|{
                                                        ui.label(label);
                                                        if faces.is_empty(){ui.label("—");}
                                                        for &id in faces.iter().take(64){
                                                            if ui.small_button(format!("Face {}",id.0)).clicked(){
                                                                selected_projection_source=Some((topology_index,ProjectionSource::Face(id)));
                                                            }
                                                        }
                                                        if faces.len()>64{ui.label("…");}
                                                    });
                                                }
                                                if v.inconsistent_duplicate{ui.label("重复记录参数不一致，禁止自动采用。");}
                                                if !v.evidence.is_empty(){ui.label(format!("原生证据序号：{:?}",v.evidence));}
                                            });
                                        }
                                        if inventory.instances.len()>128{ui.label("仅显示前 128 项；完整实例保留在内存。");}
                                        if let Some(res)=&inventory.resolution{
                                            ui.collapsing(format!("冲突分组：{} 组",res.conflicts.len()),|ui|{
                                                if !res.complete{ui.label("归属搜索未完整，禁止采用部分消解结果。");}
                                                for group in res.conflicts.iter().take(128){
                                                    ui.label(format!("成员 {:?}{}",group.members.iter().map(|i|i+1).collect::<Vec<_>>(),
                                                        if group.duplicate_parameters{" · 参数冲突"}else{""}));
                                                    ui.horizontal_wrapped(|ui|{
                                                        for &id in group.shared_faces.iter().take(32){
                                                            if ui.small_button(format!("Face {}",id.0)).clicked(){
                                                                selected_projection_source=Some((topology_index,ProjectionSource::Face(id)));
                                                            }
                                                        }
                                                    });
                                                }
                                            });
                                        }
                                        ui.collapsing(format!("实例关系：{} 项",inventory.relations.len()),|ui|{
                                            for relation in inventory.relations.iter().take(128){
                                                let label=match relation.kind{
                                                    feature_instances::RelationKind::Contains=>"组成包含",
                                                    feature_instances::RelationKind::UnresolvedOverlap=>"重叠未消解",
                                                    feature_instances::RelationKind::SharedSupport=>"共享支撑",
                                                };
                                                ui.horizontal_wrapped(|ui|{
                                                    ui.label(format!("#{} → #{}：{label}",relation.a+1,relation.b+1));
                                                    for &id in relation.shared.iter().take(16){
                                                        if ui.small_button(format!("Face {}",id.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Face(id)));
                                                        }
                                                    }
                                                });
                                            }
                                            if inventory.relations.len()>128{ui.label("仅显示前 128 项。");}
                                        });
                                        ui.collapsing(format!("原生实例边界接触：{} 组",inventory.contacts.len()),|ui|{
                                            ui.label("仅真实流形边接触；不代表加工体积相交或加工顺序。");
                                            if !inventory.contacts_complete{ui.label("接触搜索未完整完成。");}
                                            for contact in inventory.contacts.iter().take(128){
                                                ui.label(format!("#{} ↔ #{}：{} 条源边",contact.a+1,contact.b+1,contact.edges.len()));
                                                ui.horizontal_wrapped(|ui|{
                                                    for edge in contact.edges.iter().take(16){
                                                        let kind=match edge.kind{
                                                            topology::EdgeAdjacencyKind::Concave=>"凹",
                                                            topology::EdgeAdjacencyKind::Convex=>"凸",
                                                            topology::EdgeAdjacencyKind::Smooth=>"相切",
                                                            topology::EdgeAdjacencyKind::Unknown=>"未知",
                                                        };
                                                        if ui.small_button(format!("Edge {} ({kind}) · Face {} / {}",edge.edge.0,edge.faces[0].0,edge.faces[1].0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Edge(edge.edge)));
                                                        }
                                                    }
                                                });
                                            }
                                            if inventory.contacts.len()>128{ui.label("仅显示前 128 组。");}
                                        });
                                        ui.collapsing(format!("孔壁联合证据：{} 组",inventory.bore_links.len()),|ui|{
                                            ui.label("仅候选关系，不合并实例、不补造孔壁、不判断贯通或盲孔。");
                                            if !inventory.bore_links_complete{ui.label("联合搜索未完成。");}
                                            for link in inventory.bore_links.iter().take(128){
                                                use machining::bore_links::BoreLinkKind;
                                                let label=match link.kind{
                                                    BoreLinkKind::SmoothContinuation=>"同轴相切延续",
                                                    BoreLinkKind::TransverseContact=>"横向交界",
                                                    BoreLinkKind::InterruptedContinuation=>"共同截断面延续候选",
                                                };
                                                ui.horizontal_wrapped(|ui|{
                                                    ui.label(format!("#{} ↔ #{}：{label}",link.a+1,link.b+1));
                                                    if let Some(i)=link.through{ui.label(format!("截断壁 #{}",i+1));}
                                                    for &id in link.edges.iter().take(16){
                                                        if ui.small_button(format!("Edge {}",id.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Edge(id)));
                                                        }
                                                    }
                                                });
                                            }
                                            if inventory.bore_links.len()>128{ui.label("仅显示前 128 组。");}
                                        });
                                        ui.collapsing(format!("同轴壁联合区域：{} 组",inventory.bore_groups.len()),|ui|{
                                            ui.label("轴向包络并集与间断区间，仅候选，不是孔深或完整覆盖。");
                                            if !inventory.bore_groups_complete{ui.label("联合区域搜索未完成。");}
                                            for group in inventory.bore_groups.iter().take(128){
                                                ui.label(format!("成员 {:?}，截断证据 {:?}，载体直径 {:.6} mm",group.members,group.witnesses,group.diameter_mm));
                                                ui.label(format!("局部轴向包络 {:?} mm；间断 {:?} mm",group.bounds_mm,group.gaps_mm));
                                                ui.horizontal_wrapped(|ui|{
                                                    for &id in group.source_edges.iter().take(16){
                                                        if ui.small_button(format!("Edge {}",id.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Edge(id)));
                                                        }
                                                    }
                                                });
                                            }
                                        });
                                        ui.collapsing(format!("孔槽/型腔开口证据：{} 组",inventory.bore_recess_contacts.len()),|ui|{
                                            if !inventory.bore_recess_contacts_complete{ui.label("开口搜索未完成。");}
                                            for r in inventory.bore_recess_contacts.iter().take(128){
                                                let label=match r.kind{
                                                    machining::bore_links::BoreRecessKind::FloorMouth=>"槽底圆形开口",
                                                    machining::bore_links::BoreRecessKind::SideOpening=>"侧壁轴向交界",
                                                };
                                                ui.horizontal_wrapped(|ui|{
                                                    ui.label(format!("孔 #{} ↔ 凹区 #{}：{label}",r.bore+1,r.recess+1));
                                                    if ui.small_button(format!("Face {}",r.face.0)).clicked(){
                                                        selected_projection_source=Some((topology_index,ProjectionSource::Face(r.face)));
                                                    }
                                                    for &id in r.edges.iter().take(16){
                                                        if ui.small_button(format!("Edge {}",id.0)).clicked(){
                                                            selected_projection_source=Some((topology_index,ProjectionSource::Edge(id)));
                                                        }
                                                    }
                                                });
                                            }
                                        });
                                    });
                                }
                                if topology.summary.face_count > 2048 {
                                    ui.label(egui::RichText::new(
                                        "大模型性能保护：全局几何关系搜索已收敛为共享边邻接面搜索；未邻接的同轴/平行关系不在本轮枚举。",
                                    ).small().weak());
                                }
                                if !topology.projection_views.is_empty() {
                                    ui.separator();
                                    ui.collapsing(format!("OCCT 原生 HLR · Drawing Engine · {} 个视图", topology.projection_views.len()), |ui| {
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
                                                ui.label(egui::RichText::new(format!(
                                                    "轮廓 {} · 锐边 {} · 光顺 {} · 隐藏 {} · 闭环 {} · 开放链 {} · 分叉节点 {} · 去重 {} · 退化清除 {} · 端点对齐 {}",
                                                    outline_count, sharp_count, smooth_count, hidden_count,
                                                    projection.drawing.diagnostics.closed_loops,
                                                    projection.drawing.diagnostics.open_chains,
                                                    projection.drawing.diagnostics.branched_nodes,
                                                    projection.drawing.diagnostics.removed_duplicates,
                                                    projection.drawing.diagnostics.removed_degenerate,
                                                    projection.drawing.diagnostics.snapped_endpoints,
                                                )).small().weak());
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
                                                    self.selected_topology_entity.is_some_and(|(selected_index, selected_id)| {
                                                        selected_index == topology_index
                                                            && (selected_id == feature.entity_id || feature.related_entity_ids.contains(&selected_id))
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
                                    let native_count = topology.supporting_evidence.iter()
                                        .filter(|e| e.family.starts_with("native_")).count();
                                    if native_count > 0 {
                                        ui.collapsing(format!("OCCT 原生加工识别对照：{} 项（独立证据）", native_count), |ui| {
                                            for evidence in topology.supporting_evidence.iter()
                                                .filter(|e| e.family.starts_with("native_")).take(128) {
                                                ui.horizontal_wrapped(|ui| {
                                                    ui.label(format!("{} #{}", legacy_quiddity::family_label(&evidence.family), evidence.family_record_index + 1));
                                                    for face in evidence.defining_faces.iter().chain(evidence.constituent_faces.iter()) {
                                                        if ui.small_button(format!("Face #{}",face.0)).clicked() {
                                                            selected_projection_source = Some((topology_index, ProjectionSource::Face(*face)));
                                                        }
                                                    }
                                                });
                                                if let (Some(w),Some(l),Some(d))=(evidence.record.get("width_mm").and_then(|v|v.as_f64()),
                                                    evidence.record.get("axial_span_mm").and_then(|v|v.as_f64()),evidence.record.get("depth_mm").and_then(|v|v.as_f64())){
                                                    if let Some(radius)=evidence.record.get("end_radius_mm").and_then(|v|v.as_f64()){
                                                        ui.label(format!("宽 {w:.4} × 直段长 {l:.4} × 深 {d:.4} mm；圆端 R{radius:.4}（方向待复核）"));
                                                    }else{ui.label(format!("宽 {w:.4} × 长 {l:.4} × 深 {d:.4} mm"));}
                                                    if let Some(n)=evidence.record.get("open_end_count").and_then(|v|v.as_u64()){ui.label(format!("开放端：{n}"));}
                                                }
                                                if let (Some(d), Some(l)) = (evidence.record.get("diameter_mm").and_then(|v| v.as_f64()),
                                                    evidence.record.get("axial_span_mm").and_then(|v| v.as_f64())) {
                                                    let kind = match evidence.record.get("bore_kind").and_then(|v|v.as_str()) {
                                                        Some("through") => "简单通孔证据",
                                                        Some("flat_blind") => "平底盲孔证据",
                                                        Some("stepped_through") => "阶梯通孔证据",
                                                        Some("stepped_blind") => "阶梯盲孔证据",
                                                        Some("stepped_shaft") => "阶梯轴外轮廓证据",
                                                        Some("mixed_external_profile") => "混合外回转轮廓证据",
                                                        Some("mixed_internal_profile") => "混合内回转轮廓证据",
                                                        Some("open_straight_slot") => "两端开放直槽",
                                                        Some("blind_end_slot") => "单端开放直槽",
                                                        Some("rectangular_pocket") => "封闭矩形型腔",
                                                        Some("annular_recess") => "矩形环形凹槽证据",
                                                        Some("external_taper") => "外圆锥过渡证据（用途未定）",
                                                        Some("v_annular_recess") => "V 形环槽几何证据",
                                                        Some("round_annular_recess") => "外圆底环槽几何证据",
                                                        Some("internal_round_recess") => "内圆底环槽几何证据",
                                                        Some("conical_blind") => "锥底盲孔证据",
                                                        Some("countersink") => "锥形扩口证据（沉头/倒角用途未定）",
                                                        Some("countersunk_drill_blind") => "锥形扩口及锥底盲孔证据",
                                                        _ => "端部未定/轴壁",
                                                    };
                                                    ui.label(format!("⌀{d:.4} mm，轴向长度 {l:.4} mm（{kind}）"));
                                                    if let (Some(depth),Some(angle),Some(mouth))=(evidence.record.get("cone_depth_mm").and_then(|v|v.as_f64()),
                                                        evidence.record.get("included_angle_deg").and_then(|v|v.as_f64()),
                                                        evidence.record.get("mouth_diameter_mm").and_then(|v|v.as_f64())) {
                                                        ui.label(format!("锥段深度 {depth:.4} mm，夹角 {angle:.3}°，入口 ⌀{mouth:.4} mm"));
                                                    }
                                                    if let (Some(depth),Some(angle))=(evidence.record.get("bottom_depth_mm").and_then(|v|v.as_f64()),
                                                        evidence.record.get("bottom_angle_deg").and_then(|v|v.as_f64())) {
                                                        ui.label(format!("锥底深度 {depth:.4} mm，锥底夹角 {angle:.3}°"));
                                                    }
                                                    if let (Some(depth),Some(flank))=(evidence.record.get("radial_depth_mm").and_then(|v|v.as_f64()),
                                                        evidence.record.get("flank_diameter_mm").and_then(|v|v.as_f64())) {
                                                        let flank_label=if evidence.record.get("material_side").and_then(|v|v.as_str())==Some("internal") {"两侧内径"}else{"两侧外径"};
                                                        ui.label(format!("径向槽深 {depth:.4} mm，{flank_label} ⌀{flank:.4} mm"));
                                                    }
                                                    if let (Some(small),Some(ratio),Some(angle))=(evidence.record.get("small_diameter_mm").and_then(|v|v.as_f64()),
                                                        evidence.record.get("taper_ratio").and_then(|v|v.as_f64()),
                                                        evidence.record.get("taper_angle_deg").and_then(|v|v.as_f64())) {
                                                        ui.label(format!("小径 ⌀{small:.4} mm，锥度 {ratio:.6}，锥角 {angle:.3}°"));
                                                    }
                                                    if let Some(radius)=evidence.record.get("groove_radius_mm").and_then(|v|v.as_f64()) {
                                                        ui.label(format!("槽底圆弧半径 R{radius:.4} mm"));
                                                    }
                                                    if let Some(angle)=evidence.record.get("groove_angle_deg").and_then(|v|v.as_f64()) {
                                                        ui.label(format!("槽夹角 {angle:.3}°"));
                                                    }
                                                    if let Some(stages)=evidence.record.get("stages").and_then(|v|v.as_array()) {
                                                        for (index,stage) in stages.iter().enumerate() {
                                                            if let (Some(d),Some(l))=(stage.get("diameter_mm").and_then(|v|v.as_f64()),stage.get("length_mm").and_then(|v|v.as_f64())) {
                                                                let kind=stage.get("kind").and_then(|v|v.as_str());
                                                                match kind{
                                                                    Some("cone")=>{
                                                                        let end=stage.get("exit_diameter_mm").and_then(|v|v.as_f64()).unwrap_or(d);
                                                                        ui.label(format!("第 {} 段：圆锥 ⌀{d:.4} → ⌀{end:.4} × {l:.4} mm",index+1));
                                                                    }
                                                                    Some("round_recess")=>{
                                                                        let root=stage.get("root_diameter_mm").and_then(|v|v.as_f64());
                                                                        let radius=stage.get("groove_radius_mm").and_then(|v|v.as_f64());
                                                                        if let (Some(root),Some(radius))=(root,radius){
                                                                            ui.label(format!("第 {} 段：圆底槽 ⌀{d:.4} / 槽底 ⌀{root:.4} / R{radius:.4} × {l:.4} mm",index+1));
                                                                        }
                                                                    }
                                                                    _=>{ui.label(format!("第 {} 段：⌀{d:.4} × {l:.4} mm",index+1));}
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                            if native_count > 128 { ui.label(format!("另有 {} 项原生证据未展开。",native_count-128)); }
                                        });
                                    }
                                    let legacy_count = topology.supporting_evidence.len() - native_count;
                                    ui.collapsing(
                                        format!("旧识别辅助证据（不计入加工特征）：{} 项", legacy_count),
                                        |ui| {
                                            for evidence in topology.supporting_evidence.iter().filter(|e| !e.family.starts_with("native_")).take(32) {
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
                                        "识别证据：Quiddity #{} · {}[{}] · 局部公差 {:.4} mm",
                                        item.feature.evidence_index,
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
                                                "实例 {}：{} Face · {}",
                                                group_index + 1,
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
                                                let related_label = legacy_quiddity::family_label(&related.feature.family);
                                                if ui.small_button(format!("定位 {}", related_label)).clicked() {
                                                    selected_related_result = Some(*related_index);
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
        if clear_highlights {
            self.clear_feature_highlights();
        }
        if let Some(index) = selected_result {
            self.select_feature_result(index);
        }
        if let Some(index) = selected_related_result {
            self.select_feature_result(index);
        }
        if let Some((topology_index, feature_index)) = selected_topology_feature {
            self.select_topology_feature(topology_index, feature_index);
        }
        if let Some((topology_index, source)) = selected_projection_source {
            self.select_projection_source(topology_index, source);
        }
    }

    fn poll_step_load(&mut self, ctx: &egui::Context) {
        let Some(receiver) = self.pending_load.as_ref() else { return };
        match receiver.try_recv() {
            Ok(message) => {
                match message {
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
                        self.dirty_models.extend(std::iter::repeat_n(self.explode > 0.0 || self.display_mode == DisplayMode::FreeShaded, batch_count));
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
                    }
                    StepLoadMessage::FaceDetails { details, volume_area } => {
                        self.face_details_by_model = details;
                        for (model, (volume, area)) in self.models.iter_mut().zip(volume_area) {
                            model.volume = volume;
                            model.area = area;
                        }
                    }
                    StepLoadMessage::Completed { brep, brep_serialize, mesh_and_staging, elapsed } => {
                        self.source_brep = Some(Arc::new(brep));
                        let path = self.loading_path.take();
                        self.loading_started = None;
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
                    }
                    StepLoadMessage::Imported { document, scene, elapsed } => {
                        // One malformed payload must not take the whole window
                        // down: run the scene application under catch_unwind,
                        // report the failure and keep the previous model state.
                        let applied = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                            self.apply_interchange_import(document, scene, elapsed, ctx);
                        }));
                        if applied.is_err() {
                            self.pending_load = None;
                            self.loading_path = None;
                            self.loading_started = None;
                            self.status = "导入处理时发生内部错误（panic），已保留当前模型；详情见运行日志与 drafton-panic.log".into();
                            self.log(self.status.clone());
                            ctx.request_repaint();
                        }
                    }
                    StepLoadMessage::Failed(error) => {
                        self.loading_path = None;
                        self.loading_started = None;
                        self.pending_load = None;
                        self.status = error.clone();
                        self.log(error);
                    }
                }
                if self.pending_load.is_some() {
                    ctx.request_repaint_after(Duration::from_millis(16));
                }
            }
            Err(mpsc::TryRecvError::Empty) => {
                if let Some(started) = self.loading_started {
                    let elapsed = started.elapsed();
                    // A loader thread that produces no message for this long is
                    // wedged (hung parser or OCCT call). Without this bail-out
                    // pending_load stays Some forever and every further open is
                    // rejected. Interchange parsers emit exactly one message only
                    // after parse+consume finish, and large RVM files can take
                    // many minutes; applying the old 180 s STEP timeout there
                    // discarded bbh(2).rvm while its worker was still running.
                    // The orphaned thread, if it ever finishes, sends into the
                    // dropped receiver and exits harmlessly.
                    let is_interchange = self.loading_path.as_ref()
                        .is_some_and(|path| Self::is_interchange_path(path));
                    let timeout = if is_interchange {
                        Duration::from_secs(3600)
                    } else {
                        Duration::from_secs(180)
                    };
                    if elapsed > timeout {
                        self.pending_load = None;
                        self.loading_path = None;
                        self.loading_started = None;
                        self.status = format!(
                            "后台加载超过 {} 秒无任何消息，已释放加载状态；可重新打开模型",
                            timeout.as_secs()
                        );
                        self.log(self.status.clone());
                    } else {
                        self.status = format!("后台渐进加载中… {:.1}s", elapsed.as_secs_f32());
                    }
                }
                ctx.request_repaint_after(Duration::from_millis(50));
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                self.pending_load = None;
                self.loading_path = None;
                self.loading_started = None;
                self.status = "模型加载线程异常退出".into();
                self.log(self.status.clone());
            }
        }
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
        highlighted_face_ids: &std::collections::HashSet<u64>,
        selected_edge: Option<usize>,
        clash_triangles: &[usize],
        color_override: Option<[f32; 3]>,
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
            if (selected_model == Some(model_index) && selected_face == Some(face_id))
                || (selected_model == Some(model_index) && highlighted_face_ids.contains(&face_id)) {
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
            triangles.extend_from_slice(&[
                Self::make_surface_vertex(mesh.vertices[i0], [color[0], color[1], color[2], 1.0], normal_at(i0)),
                Self::make_surface_vertex(mesh.vertices[i1], [color[0], color[1], color[2], 1.0], normal_at(i1)),
                Self::make_surface_vertex(mesh.vertices[i2], [color[0], color[1], color[2], 1.0], normal_at(i2)),
            ]);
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
        // Golden-angle hue spacing, with bounded saturation and brightness.
        let h = ((index as f64 * 0.6180339887498949 + 0.57).fract() * 6.0) as f32;
        let v = [0.88_f32, 0.76, 0.94][index % 3];
        let c = v * 0.55;
        let x = c * (1.0 - (h % 2.0 - 1.0).abs());
        let rgb = match h as u32 { 0 => [c,x,0.0], 1 => [x,c,0.0], 2 => [0.0,c,x], 3 => [0.0,x,c], 4 => [x,0.0,c], _ => [c,0.0,x] };
        rgb.map(|channel| channel + v - c)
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
                    self.feature_highlight_face_ids.get(&model_index)
                        .unwrap_or(&empty_face_highlights),
                    self.selected_edge,
                    &[],
                    if self.feature_highlight_models.contains(&model_index) {
                        Some([1.0, 0.58, 0.12])
                    } else {
                        (self.display_mode == DisplayMode::FreeShaded)
                            .then(|| Self::automatic_part_color(model_index))
                    },
                    self.feature_highlight_models.contains(&model_index),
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
            let topology_kind = if self.ir_document.is_some() { "Mesh" } else { "Solid" };
            egui::Grid::new("property_grid")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    ui.label("拓扑类型"); ui.label(topology_kind); ui.end_row();
                    ui.label("体积"); ui.label(format!("{:.3}", item.volume)); ui.end_row();
                    ui.label("表面积"); ui.label(format!("{:.3}", item.area)); ui.end_row();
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
const RIBBON_GROUP_H: f32 = 76.0;
const RIBBON_BUTTON_SIZE: [f32; 2] = [72.0, 49.0];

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
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);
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

/// A compact feature-ribbon group. The item count determines the column count;
/// the grid is row-major and can never exceed three rows.
fn ribbon_compact_group(
    ui: &mut egui::Ui,
    title: &str,
    items: &[(String, String)],
    mut on_click: impl FnMut(usize),
) {
    if items.is_empty() { return; }
    let columns = items.len().div_ceil(3).max(1);
    ui.vertical(|ui| {
        ui.label(egui::RichText::new(title).size(10.5).weak());
        egui::Grid::new(("feature_ribbon_grid", title))
            .num_columns(columns)
            .spacing(Vec2::new(4.0, 3.0))
            .show(ui, |ui| {
                for (index, (label, tip)) in items.iter().enumerate() {
                    let response = ui.add_sized(
                        [108.0, 25.0],
                        egui::Button::new(egui::RichText::new(label).size(11.0)),
                    ).on_hover_text(tip);
                    if response.clicked() { on_click(index); }
                    if (index + 1) % columns == 0 { ui.end_row(); }
                }
            });
    });
}

/// A compact ribbon entry: one icon and a short group caption stay visible;
/// the complete command list is opened on demand in a bounded popup.
fn ribbon_popup_group(
    ui: &mut egui::Ui,
    title: &str,
    icon: &str,
    add: impl FnOnce(&mut egui::Ui),
) {
    ui.menu_button(
        egui::RichText::new(format!("{icon}\n{title}")).size(11.0),
        |ui| {
            ui.set_min_width(224.0);
            ui.set_max_width(280.0);
            egui::ScrollArea::vertical()
                .max_height(420.0)
                .auto_shrink([false, true])
                .show(ui, |ui| add(ui));
        },
    );
}

/// A flat ribbon button: transparent background, subtle hover/press feedback,
/// and a large icon line above a small caption line (icon\ntext). Single-line
/// labels render as one centred text. The size is uniform (SolidCraft metric).
fn ribbon_button(ui: &mut egui::Ui, label: &str, tip: &str) -> bool {
    let size = RIBBON_BUTTON_SIZE;
    let (rect, response) = ui.allocate_exact_size(egui::vec2(size[0], size[1]), egui::Sense::click());
    if ui.is_rect_visible(rect) {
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
        let text_color = visuals.text_color();
        if !icon.is_empty() {
            let center = egui::pos2(rect.center().x, rect.top() + rect.height() * 0.36);
            let p = ui.painter();
            let active = icon.starts_with('✓');
            let ink = if active { ui.visuals().selection.stroke.color } else { text_color };
            let stroke = egui::Stroke::new(1.5, ink);
            let q = |x: f32, y: f32| center + Vec2::new(x, y);
            if active { p.rect_filled(rect, 4.0, ui.visuals().selection.bg_fill.gamma_multiply(0.35)); }
            match text {
                "平滑着色" | "自由着色" => {
                    p.circle_filled(center, 9.0, ink.gamma_multiply(0.65));
                    p.circle_stroke(center, 9.0, stroke);
                    if text == "自由着色" { p.circle_filled(q(-3.0,-3.0), 3.0, Color32::from_rgb(91, 185, 221)); }
                }
                "带边着色" | "线框" | "等轴测" | "正交" | "透视" => {
                    let points = [q(0.,-10.),q(9.,-5.),q(9.,5.),q(0.,10.),q(-9.,5.),q(-9.,-5.)];
                    if text == "带边着色" { p.add(egui::Shape::convex_polygon(points.to_vec(), ink.gamma_multiply(0.25), stroke)); }
                    for i in 0..6 { p.line_segment([points[i], points[(i+1)%6]], stroke); }
                    for i in [1,3,5] { p.line_segment([center,points[i]], stroke); }
                }
                "网格" => {
                    for offset in [-6.0_f32, 0.0, 6.0] {
                        p.line_segment([q(-10.0, offset * 0.5 - 4.0), q(10.0, offset * 0.5 + 5.0)], stroke);
                        p.line_segment([q(offset, -9.0), q(offset, 9.0)], stroke);
                    }
                }
                "剖切" => {
                    let corners = [q(-9.,-8.), q(6.,-8.), q(9.,-5.), q(9.,8.), q(-6.,8.), q(-9.,5.)];
                    for i in 0..6 { p.line_segment([corners[i], corners[(i+1)%6]], stroke); }
                    p.line_segment([q(-11.,2.), q(10.,-3.)], egui::Stroke::new(2.0, ink));
                    p.circle_filled(q(-11.,2.), 2.0, ink);
                    p.circle_filled(q(10.,-3.), 2.0, ink);
                }
                "爆炸" => {
                    for (x,y) in [(-7.,-5.), (4.,-7.), (-4.,5.)] {
                        let r = egui::Rect::from_min_size(q(x,y), Vec2::splat(6.0));
                        p.rect_stroke(r, 1.0, stroke, egui::StrokeKind::Middle);
                    }
                    p.line_segment([q(1.,1.),q(9.,7.)], stroke);
                    p.line_segment([q(9.,7.),q(5.,6.)], stroke);
                    p.line_segment([q(9.,7.),q(7.,3.)], stroke);
                }
                "打开" | "导入" => {
                    p.line_segment([q(-10.,-6.),q(-3.,-6.)],stroke);
                    p.line_segment([q(-3.,-6.),q(0.,-3.)],stroke);
                    for (a,b) in [(q(0.,-3.),q(10.,-3.)),(q(10.,-3.),q(8.,8.)),(q(8.,8.),q(-10.,8.)),(q(-10.,8.),q(-10.,-6.))] { p.line_segment([a,b],stroke); }
                    if text == "导入" { p.line_segment([q(0.,-10.),q(0.,4.)],stroke); p.line_segment([q(-4.,0.),q(0.,4.)],stroke); p.line_segment([q(4.,0.),q(0.,4.)],stroke); }
                }
                "保存" | "另存为" => {
                    for (a,b) in [(q(-8.,-9.),q(5.,-9.)),(q(5.,-9.),q(9.,-5.)),(q(9.,-5.),q(9.,9.)),(q(9.,9.),q(-8.,9.)),(q(-8.,9.),q(-8.,-9.)),(q(-5.,3.),q(6.,3.)),(q(-5.,3.),q(-5.,9.)),(q(6.,3.),q(6.,9.))] { p.line_segment([a,b],stroke); }
                }
                _ => { p.text(center, egui::Align2::CENTER_CENTER, match text { "帮助" => "?", "关于" => "i", "运行日志" => "≡", _ => icon }, egui::FontId::proportional(20.0), ink); }
            }
            if !text.is_empty() {
                ui.painter().text(
                    egui::pos2(rect.center().x, rect.bottom() - 11.0),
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
    response.on_hover_text(tip).clicked()
}

impl eframe::App for MyCadApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.poll_step_load(ui.ctx());
        self.poll_feature_recognition(ui.ctx());
        self.capture_regression(ui.ctx());
        egui::Panel::top("ribbon").resizable(false).show(ui, |ui| {
            egui::Frame::new()
                .fill(ui.visuals().panel_fill)
                .inner_margin(egui::Margin { left: 10, right: 10, top: 3, bottom: 0 })
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for (index, label) in ["文件", "视图", "拓扑识别", "加工识别", "出图", "帮助"].iter().enumerate() {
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
                                    // 拓扑识别：按拓扑结构、曲面、曲线、边界、邻接、
                                    // 几何关系和过渡面分组。每组固定最多三行。
                                    let control_items = vec![
                                        (if self.feature_running { "识别中…".to_string() } else { "识别 B-Rep".to_string() },
                                         "执行精确 B-Rep 拓扑与加工特征联合分析；Mesh-only / Faceted-only 几何跳过。".to_string()),
                                        ("清除高亮".to_string(), "清除识别产生的全部模型、Face 和 Edge 高亮。".to_string()),
                                    ];
                                    ribbon_compact_group(ui, "识别控制", &control_items, |index| {
                                        match index {
                                            0 => self.start_feature_recognition(),
                                            _ => self.clear_feature_highlights(),
                                        }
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
                                        ]),
                                        ("几何关系", &[
                                            topology_features::TopoGeomFeatureKind::CoaxialFaces,
                                            topology_features::TopoGeomFeatureKind::CoplanarFaces,
                                            topology_features::TopoGeomFeatureKind::ParallelFaces,
                                            topology_features::TopoGeomFeatureKind::PerpendicularFaces,
                                            topology_features::TopoGeomFeatureKind::ParallelAxes,
                                            topology_features::TopoGeomFeatureKind::PerpendicularAxes,
                                            topology_features::TopoGeomFeatureKind::AxisParallelToPlane,
                                            topology_features::TopoGeomFeatureKind::AxisNormalToPlane,
                                        ]),
                                        ("AAG 加工候选", &[
                                            topology_features::TopoGeomFeatureKind::ParallelWallRecessCandidate,
                                        ]),
                                        ("过渡特征", &[
                                            topology_features::TopoGeomFeatureKind::FilletTransitionFace,
                                            topology_features::TopoGeomFeatureKind::ChamferTransitionFace,
                                            topology_features::TopoGeomFeatureKind::ContinuousFilletGroup,
                                            topology_features::TopoGeomFeatureKind::ContinuousChamferGroup,
                                            topology_features::TopoGeomFeatureKind::TransitionJunctionCandidate,
                                            topology_features::TopoGeomFeatureKind::VerifiedFilletFace,
                                            topology_features::TopoGeomFeatureKind::VerifiedChamferFace,
                                        ]),
                                    ];
                                    let topology_group_icons = ["◇", "▦", "⌁", "⌑", "⇄", "∥", "◉", "◌"];
                                    for (group_index, (title, kinds)) in topology_groups.iter().enumerate() {
                                        let items = kinds.iter().map(|kind| {
                                            let count = self.geometry_topology_results.iter()
                                                .flat_map(|result| result.topo_features.iter())
                                                .filter(|feature| feature.kind == *kind).count();
                                            (format!("{} ({})", kind.label(), count),
                                             format!("{}：{} 项 B-Rep 拓扑识别结果；点击定位并高亮。", kind.label(), count))
                                        }).collect::<Vec<_>>();
                                        ribbon_popup_group(ui, title, topology_group_icons[group_index], |popup| {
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
                                        });
                                    }
                                }
                                3 => {
                                    // 加工识别：每一种零件/加工特征类别独立成组；
                                    // 组内按按钮数量自动排成最多三行，不再纵向堆叠。
                                    let control_items = vec![
                                        (if self.feature_running { "识别中…".to_string() } else { "识别加工特征".to_string() },
                                         "运行精确 B-Rep 加工特征识别；同时生成拓扑识别结果。".to_string()),
                                        ("清除高亮".to_string(), "清除识别产生的全部模型、Face 和 Edge 高亮。".to_string()),
                                    ];
                                    ribbon_compact_group(ui, "识别控制", &control_items, |index| {
                                        match index {
                                            0 => self.start_feature_recognition(),
                                            _ => self.clear_feature_highlights(),
                                        }
                                    });
                                    ui.separator();

                                    let machining_groups: &[(&str, &[&str])] = &[
                                        ("孔类", &["holes", "countersinks", "double_d_bores", "circular_blind_steps", "modelled_threads"]),
                                        ("轴类", &["turned_bodies", "turned_steps", "cylindrical_profiles", "flats", "grooves", "annular_grooves", "face_grooves", "round_grooves", "tapers", "v_grooves", "helical_springs"]),
                                        ("槽类", &["slots", "oriented_slots", "rectangular_blind_slots", "round_bottom_blind_slots", "semicircular_blind_slots", "channels", "v_channels", "through_notches", "rectangular_through_notches"]),
                                        ("型腔类", &["pockets", "prismatic_pockets", "edge_open_circular_pockets", "edge_open_prismatic_recesses", "section_recesses", "section_passages", "passages", "prismatic_through_cuts", "interior_voids", "cylindrical_pockets", "cylindrical_passages", "cylindrical_channels", "cylindrical_seats"]),
                                        ("凸台/台阶", &["bosses", "polygonal_bosses", "polygonal_stock", "pads", "through_steps", "local_steps", "angled_steps", "paired_ramp_steps", "oblique_through_steps", "polygonal_oblique_through_steps", "step_levels", "risers", "gusset_ribs", "plates"]),
                                        ("倒角/圆角", &["chamfers", "oriented_chamfers", "internal_bevels", "fillets", "blends", "fillet_chains", "fillet_groups"]),
                                        ("阵列/重复", &["hole_patterns", "slot_patterns", "pocket_patterns", "circular_face_patterns", "oriented_slot_patterns", "section_recess_patterns", "repeating_radial_profiles", "gusset_rib_patterns"]),
                                        ("薄壁/其他", &["thin_wall_bodies", "sheet_metal_bodies", "freeform_surfaces"]),
                                    ];
                                    let machining_group_icons = ["◉", "↕", "⇆", "▤", "▥", "⌁", "▦", "◇"];
                                    for (group_index, (title, families)) in machining_groups.iter().enumerate() {
                                        let items = families.iter().map(|family| {
                                            let count = self.feature_results.iter()
                                                .filter(|item| item.feature.family == *family).count();
                                            (format!("{} ({})", legacy_quiddity::family_label(*family), count),
                                             format!("{}：{} 项加工特征；点击高亮该类型的全部识别结果。", legacy_quiddity::family_label(*family), count))
                                        }).collect::<Vec<_>>();
                                        ribbon_popup_group(ui, title, machining_group_icons[group_index], |popup| {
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
                                        });
                                    }
                                }
                                4 => {
                                    ribbon_group(ui, "工程视图", |ui| {
                                        ui.horizontal(|ui| {
                                            if ribbon_button(ui, "📐\n导出四视图", "将当前选中 B-Rep 几何导出为统一比例、正投影对齐的 SVG 工程图") {
                                                self.export_selected_drawing();
                                            }
                                            let available = self.can_export_selected_drawing();
                                            ui.label(egui::RichText::new(
                                                if available { "主视 · 俯视 · 右视 · 等轴测" } else { "选择已识别的 B-Rep 几何后可出图" }
                                            ).small().weak());
                                        });
                                    });
                                    ui.separator();
                                    let selected_count = self.selected_model.map_or(0, |model_index| {
                                        self.geometry_topology_results.iter()
                                            .filter(|topology| topology.model_index == model_index
                                                && topology.projection_views.len() == 4)
                                            .count()
                                    });
                                    ribbon_popup_group(ui, "状态", "ℹ", |popup| {
                                        popup.label(format!("当前构件可出图几何：{selected_count}"));
                                        popup.separator();
                                        popup.label(egui::RichText::new(
                                            "第一阶段：精确 HLR、曲线清理、闭环分析、四视图 SVG。"
                                        ).small());
                                    });
                                }
                                5 => {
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
                // Use the panel's actual width; do not constrain the splitter's content.
                ui.set_min_width(0.0);
                let panel_width = ui.available_width().max(1.0);
                ui.spacing_mut().item_spacing = Vec2::new(4.0, 3.0);
                ui.spacing_mut().indent = 10.0;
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
                        ModelTreeAction::Select(index) if self.models.get(index).is_some_and(|model| model.visible) => {
                            if let Some(previous) = self.selected_model {
                                self.mark_model_dirty(previous);
                            }
                            self.selected_model = Some(index);
                            self.mark_model_dirty(index);
                            self.selected_face = None;
                            self.selected_edge = None;
                            self.geometry_dirty = true;
                            self.render_dirty = true;
                        }
                        ModelTreeAction::Focus(index) if self.models.get(index).is_some_and(|model| model.visible) => {
                            self.selected_model = Some(index);
                            self.selected_face = None;
                            self.selected_edge = None;
                            self.fit_selected();
                        }
                        ModelTreeAction::Select(_) | ModelTreeAction::Focus(_) => {}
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
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    egui::CollapsingHeader::new("构件属性").default_open(true).show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(if self.selected_model.is_some() { "已选择构件" } else { "未选择构件" });
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("×").on_hover_text("清除选择").clicked() {
                                    self.selected_model = None;
                                    self.selected_face = None;
                                    self.selected_edge = None;
                                    self.geometry_dirty = true;
                                    self.render_dirty = true;
                                }
                            });
                        });
                        ui.separator();
                        self.draw_properties(ui);
                        self.draw_feature_recognition_results(ui);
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

        egui::CentralPanel::default().show(ui, |ui| self.draw_viewport(ui));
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
    fn viewport_srgb_conversion_reference_values() {
        assert_eq!(MyCadApp::srgb_to_linear(0.0), 0.0);
        assert!((MyCadApp::srgb_to_linear(1.0) - 1.0).abs() < 1.0e-6);
        assert!((MyCadApp::srgb_to_linear(0.5) - 0.21404114).abs() < 1.0e-6);
    }

    #[test]
    fn automatic_part_colors_are_stable_and_distinct() {
        let colors: Vec<_> = (0..24).map(MyCadApp::automatic_part_color).collect();
        for (i, color) in colors.iter().enumerate() {
            assert_eq!(*color, MyCadApp::automatic_part_color(i));
            assert!(color.iter().all(|v| (0.0..=1.0).contains(v)));
            if i > 0 { assert_ne!(*color, colors[i-1]); }
        }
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
}
