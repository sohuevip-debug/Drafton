//! Shared source-identity input for original drawing engines. No recognition,
//! dimension planning or section geometry is implemented in this module.
use std::path::Path;
use cad_ir::{Document,GeometryId,GeometryData,UnitSystem};
use cad_ir::topology::{BRepTopology,BRepParameterFrames};
use quiddity::kernel::brep::Part;
use crate::{legacy_quiddity,step_snapshot,step_upstream};

/// Reusable resolver for multi-sheet jobs. The original STEP reader is opened
/// once and its parsed definitions stay cached, so a batch over an assembly
/// does not re-parse the STEP file for every definition sheet.
pub(crate) struct PartSession {
    step: Option<(std::path::PathBuf, bool, Result<step_upstream::StepEngine, String>)>,
}
impl PartSession {
    pub(crate) fn new() -> Self {
        Self { step: None }
    }
    fn step_engine(&mut self, path: &Path, local: bool) -> Result<&mut step_upstream::StepEngine, String> {
        let reopen = match &self.step {
            Some((cached_path, cached_local, _)) => cached_path != path || *cached_local != local,
            None => true,
        };
        if reopen {
            self.step = Some((
                path.to_path_buf(),
                local,
                step_upstream::StepEngine::open(path, local),
            ));
        }
        match &mut self.step {
            Some((_, _, Ok(engine))) => Ok(engine),
            Some((_, _, Err(error))) => Err(error.clone()),
            None => Err("STEP 读取器未初始化".into()),
        }
    }
    pub(crate) fn with_part<T>(
        &mut self,
        document: Option<&Document>,
        solid: Option<&cadrum::Solid>,
        source_path: Option<&Path>,
        geometry_id: GeometryId,
        run: impl FnOnce(&BRepTopology, &Part) -> Result<T, String>,
    ) -> Result<T, String> {
        if let Some(document) = document {
            let geometry = document.geometries.get(&geometry_id).ok_or("几何定义不存在")?;
            let brep = match &geometry.data {
                GeometryData::BRep(brep) | GeometryData::Hybrid { brep, .. } => brep,
                _ => return Err("出图需要解析 B-Rep".into()),
            };
            if document.source.source_version.as_deref() == Some("STEP/XDE") {
                let path = document.source.source_path.as_deref().ok_or("STEP 源文件路径缺失")?;
                let reference = step_upstream::document_reference(document, geometry_id)?;
                let engine = self.step_engine(Path::new(path), true)?;
                let mapped = engine.map(brep, &reference)?;
                run(&mapped.brep, &mapped.part)
            } else {
                let scale = document.units.convert_length(1.0, UnitSystem::Millimeter)
                    .filter(|s| s.is_finite() && *s > 0.).ok_or("长度单位未知")?;
                let frames = BRepParameterFrames::from_document(document, geometry_id)
                    .map_err(|e| format!("B-Rep 参数帧无效：{e}"))?;
                let built = legacy_quiddity::build_haecceity_part_with_frames(brep, scale, &frames)?;
                step_upstream::validate_ordered_domain(brep, &built.part)?;
                run(brep, &built.part)
            }
        } else {
            let solid = solid.ok_or("没有原生 STEP Solid")?;
            let source_path = source_path.ok_or("STEP 源文件路径缺失")?;
            let snapshot = step_snapshot::extract(solid).map_err(|e| format!("B-Rep 快照失败：{e}"))?;
            let engine = self.step_engine(source_path, false)?;
            let mapped = engine.map(&snapshot.brep, &step_upstream::reference(&snapshot))?;
            run(&mapped.brep, &mapped.part)
        }
    }
}

/// Resolve the same original STEP Part as feature recognition, or adapt the
/// certified neutral B-Rep for other formats. The callback sees mm coordinates
/// and source topology IDs in the original kernel's ordered namespace.
pub(crate) fn with_part<T>(
    document:Option<&Document>,solid:Option<&cadrum::Solid>,source_path:Option<&Path>,
    geometry_id:GeometryId,run:impl FnOnce(&BRepTopology,&Part)->Result<T,String>,
)->Result<T,String>{
    PartSession::new().with_part(document, solid, source_path, geometry_id, run)
}

/// Shared projection publication contract for cached drawings and fresh plans.
pub(crate) fn projection_row(curve:&crate::drawing_engine::DrawingCurve)->Result<serde_json::Value,String>{
    use crate::machining::legacy_quiddity::ProjectionSource;
    let (kind,id)=match curve.source {
        ProjectionSource::Edge(id)=>("edge",id),
        ProjectionSource::Face(id)=>("face",id),
    };
    let segment=curve.source_segments.first().ok_or("原版投影片段身份缺失")?;
    if curve.source_segments.len()!=1 || segment.view!=curve.view || segment.source!=curve.source || curve.points.len()<2 ||
        curve.points.iter().flatten().any(|v|!v.is_finite()){
        return Err("原版投影片段或坐标不完整".into());
    }
    let exact=curve.exact.as_ref().map(crate::drawing_sheet::exact_metadata).transpose()?;
    Ok(serde_json::json!({
        "exact":exact,"view":curve.view.label(),"source_kind":kind,"topology_id":id.0,
        "segment_index":segment.segment_index,"hidden":curve.line_class.is_hidden(),
        "has_exact_curve":curve.exact.is_some(),"points_mm":curve.points,
        "line_class":format!("{:?}",curve.line_class)
    }))
}

pub(crate) fn verify_projection_snapshot(cached:&[serde_json::Value],inventory:&serde_json::Value)->Result<(),String>{
    let fresh=inventory["projection_index"].as_array().ok_or("尺寸规划投影索引缺失")?;
    // Compare complete rows as multisets; order alone is not identity.
    let canonical=|rows:&[serde_json::Value]|{
        let mut rows=rows.iter().map(serde_json::Value::to_string).collect::<Vec<_>>();
        rows.sort_unstable();
        rows
    };
    let unique=|rows:&[serde_json::Value]|{
        let mut seen=std::collections::BTreeSet::new();
        rows.iter().all(|row|{
            let (Some(view),Some(kind),Some(id),Some(segment))=(row["view"].as_str(),row["source_kind"].as_str(),row["topology_id"].as_u64(),row["segment_index"].as_u64())else{return false};
            matches!(kind,"face"|"edge")&&!view.is_empty()&&seen.insert((view.to_owned(),kind.to_owned(),id,segment))
        })
    };
    if cached.is_empty()||!unique(cached)||!unique(fresh)||canonical(cached)!=canonical(fresh){
        return Err("当前图纸与原版尺寸规划投影不一致；请重新导入及识别，避免关联旧拓扑。".into());
    }
    Ok(())
}

/// The native planner, including its own inferred frame and explicitly
/// conveyed/deferred dimensions, is the authority. This is a draft requirement
/// inventory, not a final manufacturable dimension/tolerance scheme.
pub(crate) fn requirement_inventory(
    brep:&BRepTopology,part:&Part,geometry_id:GeometryId,
)->Result<(serde_json::Value,usize,usize),String>{
    requirement_inventory_impl(brep,part,geometry_id,None)
}

pub(crate) fn section_requirement_inventory(
    brep:&BRepTopology,part:&Part,geometry_id:GeometryId,section:&crate::native_pmi::SectionContext<'_>,
)->Result<(serde_json::Value,usize,usize),String>{
    requirement_inventory_impl(brep,part,geometry_id,Some(section))
}

/// Bind a planner cone quantity to its original nested recognition payload.
/// The parent hole's defining faces intentionally exclude its mouth treatments.
fn native_cone_payload<'a>(
    record:&'a quiddity::recognition::Record,role:&str,stage:&[usize],nominal:f64,
)->Option<(&'a serde_json::Value,Vec<usize>,&'static str)>{
    use quiddity::recognition::EvidenceStatus;
    if record.family!="holes"||record.is_refusal()||record.evidence_status!=EvidenceStatus::Verified||
        !nominal.is_finite()||nominal<=0.{return None;}
    let (payloads,key,semantic)=match role{
        "countersink.diameter"=>(vec![record.parameters.get("csink")?],"major_diameter","major_rim_diameter_mm"),
        "countersink.angle"=>(vec![record.parameters.get("csink")?],"included_angle","included_cone_angle_deg"),
        "mouth_chamfer.size"|"far_mouth_chamfer.size"=>(record.parameters.get("mouth_chamfers")?.as_array()?.iter().collect(),"size","radial_setback_mm"),
        "mouth_chamfer.angle"|"far_mouth_chamfer.angle"=>(record.parameters.get("mouth_chamfers")?.as_array()?.iter().collect(),"angle","angle_to_exterior_plane_deg"),
        _=>return None,
    };
    let stage_set:std::collections::BTreeSet<_>=stage.iter().copied().collect();
    if stage_set.len()!=stage.len() || (!role.starts_with("countersink.")&&stage.is_empty()){return None;}
    let mut matched=Vec::new();
    for payload in payloads{
        let Some(value)=payload.get(key).and_then(serde_json::Value::as_f64)else{continue};
        if !value.is_finite()||(value-nominal).abs()>1e-7_f64.max(nominal.abs()*1e-9){continue;}
        let Some(raw)=payload.get("faces").and_then(serde_json::Value::as_array)else{continue};
        let Some(faces)=raw.iter().map(|f|usize::try_from(f.as_u64()?).ok()).collect::<Option<Vec<_>>>()else{continue};
        let face_set:std::collections::BTreeSet<_>=faces.iter().copied().collect();
        if face_set.is_empty()||face_set.len()!=faces.len()||(!stage.is_empty()&&face_set!=stage_set){continue;}
        // Multiple patches (including equivalent seats on opposite mouths)
        // retain original identities. No choice of a presentation rim here.
        matched.push((payload,faces,semantic));
    }
    if matched.len()==1{matched.pop()}else{None}
}

fn requirement_inventory_impl(
    brep:&BRepTopology,part:&Part,geometry_id:GeometryId,section:Option<&crate::native_pmi::SectionContext<'_>>,
)->Result<(serde_json::Value,usize,usize),String>{
    step_upstream::validate_ordered_domain(brep,part)?;
    if part.solids.is_empty(){return Err("开放壳体不能作为加工尺寸规划输入".into());}
    // Without a user-approved tolerance or datum, do not state an invented one.
    let mut policy=quiddity::dimensioning::Policy::default();
    policy.general_tolerance=false;
    policy.references=true;
    // Reuse the same original recogniser result for native face accounting
    // and the nested cone payloads; do not invoke a separate recogniser.
    let recognition=quiddity::correspondence::recognise(part);
    let records=quiddity::recognition::document(&recognition,part.faces.len());
    if records.complete==Some(false)||!records.failures.is_empty(){return Err("Quiddity 原版识别未完整完成；拒绝自动尺寸及中心标记，可单独导出投影".into());}
    let input=quiddity::dimensioning::Input::from_recognition_with(part,&recognition,Vec::new(),policy)?;
    let (required,conveyed)=quiddity::dimensioning::plan(&input);
    // Native PartFrame is the authority for planner-local -> source-part mm.
    let source_point=|point:[f64;3]|->Result<[f64;3],String>{
        let world=input.frame.to_world(point);
        if world.iter().any(|v|!v.is_finite()){return Err("尺寸坐标转换结果无效".into());}
        Ok(world)
    };
    if required.iter().any(|r|!r.nominal.is_finite()||r.count==0){
        return Err("Quiddity 原版尺寸规划返回无效数值或计数".into());
    }
    let faces:Vec<_>=brep.faces.iter().take(part.faces.len()).enumerate().map(|(index,face)|{
        let source=part.face_source(index);
        serde_json::json!({"index":index,"topology_id":face.id.0,
            "step_entity":source.map(|s|s.entity),"step_instance":source.map(|s|s.instance)})
    }).collect();
    let edges:Vec<_>=brep.edges.iter().take(part.edges.len()).enumerate().map(|(index,edge)|{
        let source=part.edge_source(index);
        serde_json::json!({"index":index,"topology_id":edge.id.0,
            "step_entity":source.map(|s|s.entity),"step_instance":source.map(|s|s.instance)})
    }).collect();
    // Publish native projection identities alongside the planner inventory.
    // Do not infer dimension anchors from proximity or invent feature matches.
    let views=crate::machining::legacy_quiddity::ProjectionView::ALL;
    // A section inventory describes only that original section projection.
    // Do not repeat all ordinary HLR views or reuse their visibility.
    let projections=if let Some(sec)=section{vec![(sec.view,sec.curves.to_vec())]}else{
        let projected=crate::upstream_hlr::project_part_views(brep,part,&views,&[])?;
        if projected.len()!=views.len()||views.iter().any(|v|
            projected.iter().filter(|(view,_)|view==v).count()!=1){
            return Err("尺寸规划关联缺少唯一原生投影视图".into());
        }
        projected
    };
    let face_ids:std::collections::BTreeSet<_>=brep.faces.iter().map(|f|f.id.0).collect();
    let edge_ids:std::collections::BTreeSet<_>=brep.edges.iter().map(|e|e.id.0).collect();
    let mut projection_index=Vec::new();
    for (view,curves) in projections {
        let (published,_)=crate::drawing_engine::preserve_native_curves(&curves,view)?;
        if published.is_empty(){return Err("尺寸规划关联投影为空".into());}
        for curve in published {
            use crate::machining::legacy_quiddity::ProjectionSource;
            let (kind,id)=match curve.source {
                ProjectionSource::Edge(id)=>("edge",id),
                ProjectionSource::Face(id)=>("face",id),
            };
            let known=match curve.source {
                ProjectionSource::Edge(id)=>edge_ids.contains(&id.0),
                ProjectionSource::Face(id)=>face_ids.contains(&id.0),
            };
            if !known{return Err(format!("尺寸规划投影来源不存在：{kind} {}",id.0));}
            projection_index.push(projection_row(&curve)?);
        }
    }
    // Resolve only explicit native face references, never infer an anchor from
    // feature names or nearest projected geometry. Keep endpoint roles separate.
    let incidence=part.edge_faces();
    if incidence.len()!=part.edges.len(){return Err("原生边邻接数量不一致".into());}
    let mut face_boundary=vec![Vec::new();part.faces.len()];
    for (edge,faces) in incidence.iter().enumerate(){
        for &face in faces {
            face_boundary.get_mut(face).ok_or("原生边邻接面索引越界")?
                .push(brep.edges.get(edge).ok_or("原生边邻接映射缺失")?.id.0);
        }
    }
    let bind_faces=|indices:&[usize]|->Result<serde_json::Value,String>{
        let mut ids=std::collections::BTreeSet::new();
        for &index in indices {
            if index>=part.faces.len(){return Err(format!("尺寸引用面索引越界：{index}"));}
            ids.insert(brep.faces.get(index).ok_or("尺寸引用面缺失")?.id.0);
        }
        // The native kernel supplies edge/face incidence. Include boundary
        // projections as candidates, not as certified dimension anchors.
        let boundary_ids:std::collections::BTreeSet<_>=indices.iter()
            .flat_map(|&index|face_boundary[index].iter().copied()).collect();
        let candidates:Vec<_>=projection_index.iter().filter(|row|
            row["topology_id"].as_u64().is_some_and(|id|
                (row["source_kind"]=="face" && ids.contains(&id)) ||
                (row["source_kind"]=="edge" && boundary_ids.contains(&id)))
        ).collect();
        Ok(serde_json::json!({"face_topology_ids":ids,"boundary_edge_topology_ids":boundary_ids,"projection_candidates":candidates}))
    };
    // Centre marks belong to verified hole geometry and visible exact rims,
    // independently of whether a dimension happened to obtain a layout slot.
    let mut native_hole_center_candidates=Vec::new();
    if section.is_none(){
        use quiddity::kernel::measure;
        for hole in &input.holes{
            let Some(stage)=crate::native_pmi::bore_stage(part,hole)else{continue;};
            let mut core=hole.support.faces.clone();core.sort_unstable();
            let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
            let Some(record)=found.next()else{continue;};
            if found.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{continue;}
            let Some(axis)=measure::axis(part,stage[0])else{continue;};
            if !crate::native_pmi::hole_diameter_agrees(axis.radius*2.,hole.diameter)||
                !stage.iter().all(|&f|hole.support.faces.contains(&f)&&measure::axis(part,f).is_some_and(|a|measure::coaxial(&axis,&a)&&crate::native_pmi::hole_diameter_agrees(2.*a.radius,hole.diameter))){continue;}
            native_hole_center_candidates.push(serde_json::json!({"record_id":record.id,"site_face_topology_id":brep.faces[stage[0]].id.0,
                "axis_point_mm":axis.point,"axis_direction":axis.direction,"axis_radius_mm":axis.radius,"binding":bind_faces(stage.as_ref())?}));
        }
    }
    // Use the same native camera construction as HLR, with no sheet offset.
    let project_point=|point:[f64;3]|->Result<Vec<serde_json::Value>,String>{
        let world=source_point(point)?;
        views.iter().map(|&view|{
            let (direction,up)=view.camera();
            let camera=quiddity::kernel::hlr::View::new(direction,up)
                .ok_or("尺寸投影相机无效")?;
            let xy=camera.map(world);
            if xy.iter().any(|v|!v.is_finite()){return Err("尺寸二维投影无效".into());}
            Ok(serde_json::json!({"view":view.label(),"point_mm":xy}))
        }).collect()
    };
    let bind_ends=|ends:&[quiddity::dimensioning::DepthEnd]|->Result<Vec<serde_json::Value>,String>{
        use quiddity::dimensioning::Anchor;
        ends.iter().map(|end|{
            if !end.station.is_finite(){return Err("深度端点参数无效".into());}
            let anchor=match &end.anchor {
                Anchor::Faces(indices)=>serde_json::json!({"kind":"faces","binding":bind_faces(indices)?}),
                Anchor::Edges(indices)=>{
                    let mut ids=std::collections::BTreeSet::new();
                    for &index in indices {
                        if index>=part.edges.len(){return Err(format!("深度引用边索引越界：{index}"));}
                        ids.insert(brep.edges.get(index).ok_or("深度引用边缺失")?.id.0);
                    }
                    let candidates:Vec<_>=projection_index.iter().filter(|row|
                        row["source_kind"]=="edge" && row["topology_id"].as_u64().is_some_and(|id|ids.contains(&id))
                    ).collect();
                    serde_json::json!({"kind":"edges","edge_topology_ids":ids,"projection_candidates":candidates})
                },
                Anchor::AxisPoint{point,faces}=>{
                    if point.iter().any(|v|!v.is_finite()){return Err("深度轴线端点无效".into());}
                    serde_json::json!({"kind":"axis_point","point_planner_frame":point,"point_source_mm":source_point(*point)?,"projected":project_point(*point)?,"binding":bind_faces(faces)?})
                },
                _=>return Err("未知原生深度端点类型".into()),
            };
            Ok(serde_json::json!({"station":end.station,"anchor":anchor}))
        }).collect()
    };
    let mut depth_supports=Vec::new();
    for hole in &input.holes {
        if hole.depth.is_some(){
        depth_supports.push(serde_json::json!({"feature":hole.support.feature,"role":"bore.depth",
            "nominal_mm":hole.depth,"ends":bind_ends(&hole.ends)?,"start":bind_faces(&hole.start)?,"stage":bind_faces(&hole.stage)?}));
        }
        if let Some(drill)=&hole.drill {
            depth_supports.push(serde_json::json!({"feature":hole.support.feature,"role":"threaded_drill.depth",
                "nominal_mm":drill.depth,"ends":bind_ends(&drill.ends)?,"start":bind_faces(&drill.start)?,"stage_status":"not_supplied_by_native_drill"}));
        }
        for detail in &hole.details {
            if !detail.ends.is_empty(){
                depth_supports.push(serde_json::json!({"feature":hole.support.feature,"role":detail.role,
                    "nominal":detail.nominal,"size_kind":detail.kind,"ends":bind_ends(&detail.ends)?,"start":bind_faces(&detail.start)?,"stage":bind_faces(&detail.stage)?}));
            }
        }
    }
    for feature in &input.sizes {
        if !feature.size.ends.is_empty(){
            depth_supports.push(serde_json::json!({"feature":feature.support.feature,
                "role":feature.size.role,"nominal":feature.size.nominal,"size_kind":feature.size.kind,"ends":bind_ends(&feature.size.ends)?,
                "start":bind_faces(&feature.size.start)?,"stage":bind_faces(&feature.size.stage)?}));
        }
    }
    // Use the original pattern ID and member identities. Never reconstruct
    // patterns from spacing or infer membership from projected circles.
    let mut pattern_supports=Vec::new();
    for pattern in &input.patterns {
        let mut members=Vec::new();
        for member in &pattern.members {
            let mut supports=Vec::new();
            for hole in input.holes.iter().filter(|h|&h.support.feature==member) {
                supports.push(serde_json::json!({"binding":bind_faces(&hole.support.faces)?,"carriers":bind_faces(&hole.carriers)?,"projected":project_point(hole.support.at)?}));
            }
            members.push(serde_json::json!({"feature":member,
                "status":if supports.len()==1{"unique"}else if supports.is_empty(){"unresolved"}else{"ambiguous"},
                "supports":supports}));
        }
        pattern_supports.push(serde_json::json!({"feature":pattern.id(),
            "arrangement":pattern.arrangement,"members":members}));
    }
    let mut pattern_origins=Vec::new();
    for support in quiddity::dimensioning::pattern_origins(&input) {
        pattern_origins.push(serde_json::json!({"feature":support.feature,
            "point_planner_frame":support.at,"point_source_mm":source_point(support.at)?,"projected":project_point(support.at)?,"binding":bind_faces(&support.faces)?}));
    }
    // Preserve the native tangent witness rather than substituting the cylinder axis.
    let bind_support=|support:&quiddity::dimensioning::Support|->Result<serde_json::Value,String>{
        let tangent=if let Some(t)=&support.tangent{
            if !t.radius.is_finite() || t.radius<=0. {return Err("原生切点半径无效".into());}
            serde_json::json!({"face":bind_faces(&[t.face])?,
                "radius_mm":t.radius,"point_source_mm":source_point(t.point)?,
                "projected":project_point(t.point)?,
                "axis_point_source_mm":source_point(t.axis_point)?,
                "axis_planner_frame":t.axis})
        }else{serde_json::Value::Null};
        Ok(serde_json::json!({"feature":support.feature,"body":support.body,
            "plane":support.plane,"point_planner_frame":support.at,"binding":bind_faces(&support.faces)?,
            "point_source_mm":source_point(support.at)?,"projected":project_point(support.at)?,
            "tangent":tangent}))
    };
    // Report visible evidence separately from geometric projection candidates.
    // A visible boundary does not certify that the support point lies on it.
    let visible_views=|binding:&serde_json::Value|->Vec<String>{
        binding["projection_candidates"].as_array().into_iter().flatten()
            .filter(|row|row["hidden"].as_bool()==Some(false))
            .filter_map(|row|row["view"].as_str().map(str::to_owned))
            .collect::<std::collections::BTreeSet<_>>().into_iter().collect()
    };
    let mut requirement_links=Vec::with_capacity(required.len());
    for requirement in &required {
        use quiddity::dimensioning::Kind;
        let links=match &requirement.kind {
            Kind::Location{from,to,direction,..}=>serde_json::json!({
                "from_support":bind_support(from)?,"to_support":bind_support(to)?,
                "direction_planner_frame":direction,
                "from":bind_faces(&from.faces)?,"to":bind_faces(&to.faces)?,
                "from_feature":from.feature,"to_feature":to.feature,
                "from_source_mm":source_point(from.at)?,"to_source_mm":source_point(to.at)?,
                "from_projected":project_point(from.at)?,"to_projected":project_point(to.at)?
            }),
            Kind::Size{feature,role,..}=>{
                // Match the planner's own stable feature identity, not its spelling.
                let supports:Vec<_>=input.holes.iter().map(|h|&h.support)
                    .chain(input.sizes.iter().filter(|s|&s.size.role==role).map(|s|&s.support))
                    .filter(|support|&support.feature==feature).collect();
                let mut bindings=Vec::new();
                for support in supports {
                    bindings.push(bind_support(support)?);
                }
                serde_json::json!({"feature":feature,"role":role,"supports":bindings,
                    "support_status":if bindings.is_empty(){"unresolved"}else if bindings.len()==1{"native_feature_support"}else{"ambiguous"}})
            },
            _=>serde_json::Value::Null,
        };
        // The native role binding is more specific than the whole hole
        // support: step diameters must never borrow another stage's visibility.
        // Original grouped sizes cover exact hole identities; prove each against
        // the same recognition document before publishing its stage association.
        let mut native_group_members=Vec::new();
        if records.complete!=Some(false){
            if let Some(members)=crate::native_pmi::grouped_diameter_members(part,&input,requirement){
                let mut group_valid=true;
                for (feature,stage) in members{
                    let Some(h)=input.holes.iter().find(|h|h.support.feature==feature)else{group_valid=false;break};
                    let mut core=h.support.faces.clone();core.sort_unstable();
                    let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
                    let Some(record)=found.next()else{group_valid=false;break};
                    if record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified||found.next().is_some(){
                        group_valid=false;break;
                    }
                    let binding=bind_faces(stage.as_ref())?;
                    native_group_members.push(serde_json::json!({"feature":feature,"record_id":record.id,"visible_views":visible_views(&binding),"binding":binding}));
                }
                if !group_valid{native_group_members.clear();}
            }
        }
        // Original bolt-circle grouping and centre are authoritative. Match
        // the exact verified pattern record, not a circle fitted to hole positions.
        let native_bolt_circle_binding=(||->Option<_>{
            let Kind::Size{feature,role,..}=&requirement.kind else{return None};
            if role!="bolt_circle.diameter"||native_group_members.len()<3{return None;}
            let pattern=input.patterns.iter().find(|p|p.id()==*feature)?;
            let quiddity::dimensioning::Arrangement::BoltCircle{centre,diameter}=&pattern.arrangement else{return None};
            let member_ids=native_group_members.iter().map(|r|r["record_id"].as_str()).collect::<Option<std::collections::BTreeSet<_>>>()?;
            if member_ids.len()!=native_group_members.len(){return None;}
            let mut patterns=records.records.iter().filter(|r|r.family=="hole_patterns"&&r.record_type=="BoltCircle"&&
                r.members.len()==member_ids.len()&&r.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()==member_ids);
            let record=patterns.next()?;
            if patterns.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{return None;}
            let native_diameter=record.parameters.get("diameter")?.as_f64()?;
            let native_centre=serde_json::from_value::<[f64;3]>(record.parameters.get("center")?.clone()).ok()?;
            let centre_source=source_point(*centre).ok()?;
            if !native_diameter.is_finite()||!diameter.is_finite()||
                (native_diameter-*diameter).abs()>1e-7_f64.max(diameter.abs()*1e-9)||
                native_centre.iter().any(|v|!v.is_finite())||
                quiddity::kernel::geom::norm(quiddity::kernel::geom::sub(native_centre,centre_source))>0.0001{return None;}
            Some(serde_json::json!({"pattern_id":feature,"record_id":record.id,"diameter_mm":diameter,"centre_source_mm":centre_source,
                "member_record_ids":member_ids}))
        })().unwrap_or(serde_json::Value::Null);
        if links["role"]=="bolt_circle.diameter"&&native_bolt_circle_binding.is_null(){native_group_members.clear();}
        // Keep the planner's group ID and count. Each physical member supplies
        // its own native depth endpoints or nested mouth-treatment record.
        let mut native_counted_members=Vec::new();
        if let Some(members)=crate::native_pmi::counted_size_members(&input,requirement){
            use quiddity::dimensioning::SizeKind;
            let mut valid=true;
            for (hole,member) in members{
                let Kind::Size{role,kind,..}=&member.kind else{valid=false;break;};
                let mut core=hole.support.faces.clone();core.sort_unstable();
                let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
                let Some(record)=found.next()else{valid=false;break;};
                if found.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{valid=false;break;}
                let mut row=serde_json::json!({"feature":hole.support.feature,"record_id":record.id,"requirement_id":member.id,"links":{"role":role}});
                if matches!(role.as_str(),"countersink.diameter"|"countersink.angle"|"mouth_chamfer.size"|"mouth_chamfer.angle"|"far_mouth_chamfer.size"|"far_mouth_chamfer.angle"){
                    let mut details=hole.details.iter().filter(|s|s.role==*role&&s.kind==*kind);
                    let Some(detail)=details.next()else{valid=false;break;};
                    if details.next().is_some(){valid=false;break;}
                    let Some((payload,faces,semantic))=native_cone_payload(record,role,&detail.stage,member.nominal)else{valid=false;break;};
                    if !faces.iter().all(|&i|part.faces.get(i).is_some_and(|f|matches!(&f.surface,quiddity::kernel::geom::Surface::Cone{..}))){valid=false;break;}
                    row["mode"]=serde_json::json!("cone");
                    row["native_cone_binding"]=serde_json::json!({"record_id":record.id,"native_payload":payload,"quantity":semantic,"binding":bind_faces(&faces)?});
                }else if *kind==SizeKind::Length{
                    let Some(binding)=crate::native_pmi::hole_size_binding(part,&input,&member)else{valid=false;break;};
                    if binding.ends.len()!=2{valid=false;break;}
                    let mut stage=bind_faces(binding.stage.as_ref())?;
                    stage["record_id"]=serde_json::json!(record.id);
                    row["mode"]=serde_json::json!("depth");
                    row["native_stage_binding"]=stage;
                    row["native_explicit_depth_ends"]=serde_json::json!(bind_ends(binding.ends)?);
                    row["native_depth_start_source_mm"]=serde_json::json!(source_point(binding.hole.direction.map(|v|v*binding.ends[0].station))?);
                }else{valid=false;break;}
                native_counted_members.push(row);
            }
            if !valid{native_counted_members.clear();}
        }
        let native_pattern_centre_binding=(||->Option<_>{
            use quiddity::{dimensioning::{Arrangement,PatternRole},kernel::{geom,measure}};
            let Kind::Location{from,to,direction,..}=&requirement.kind else{return None;};
            if requirement.count!=1||!matches!(&requirement.pattern,Some(PatternRole::Centre))||!from.plane||to.plane||from.faces.is_empty()||from.tangent.is_some()||to.tangent.is_some(){return None;}
            let mut patterns=input.patterns.iter().filter(|p|p.id()==to.feature);
            let pattern=patterns.next()?;
            if patterns.next().is_some(){return None;}
            let grid=match &pattern.arrangement{Arrangement::Grid=>true,Arrangement::BoltCircle{..}=>false,_=>return None};
            let cover=requirement.covers.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>();
            if cover.len()!=requirement.covers.len()||cover.len()!=pattern.members.len()||cover!=pattern.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>(){return None;}
            let origin=pattern_origins.iter().find(|p|p["feature"].as_str()==Some(to.feature.as_str()))?;
            let centre=source_point(to.at).ok()?;
            if origin["point_source_mm"]!=serde_json::json!(centre)||origin["binding"]!=links["to"]{return None;}
            let mut members=Vec::new();
            let mut ids=std::collections::BTreeSet::new();
            for id in &pattern.members{
                let hole=input.holes.iter().find(|h|h.support.feature==*id)?;
                let mut core=hole.support.faces.clone();core.sort_unstable();
                let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
                let record=found.next()?;
                if found.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified||!ids.insert(record.id.as_str()){return None;}
                let mark=native_hole_center_candidates.iter().find(|m|m["record_id"].as_str()==Some(record.id.as_str()))?;
                members.push(serde_json::json!({"feature":id,"record_id":record.id,"centre_candidate":mark}));
            }
            let mut matched=records.records.iter().filter(|r|r.family=="hole_patterns"&&(if grid{matches!(r.record_type.as_str(),"RectGrid"|"RectangularHoleSet")}else{r.record_type=="BoltCircle"})&&r.members.len()==ids.len()&&r.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()==ids);
            let record=matched.next()?;
            if matched.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{return None;}
            let axis=serde_json::from_value::<[f64;3]>(members.first()?["centre_candidate"]["axis_direction"].clone()).ok()?;
            let native_centre=serde_json::from_value::<[f64;3]>(record.parameters.get("center")?.clone()).ok()?;
            let d=geom::sub(source_point(*direction).ok()?,source_point([0.;3]).ok()?);
            if !members.iter().all(|m|serde_json::from_value::<[f64;3]>(m["centre_candidate"]["axis_direction"].clone()).ok().is_some_and(|a|measure::parallel(axis,a)))||
                geom::dot(axis,d).abs()>1e-8||geom::norm(geom::cross(geom::sub(native_centre,centre),axis))>0.0001{return None;}
            Some(serde_json::json!({"pattern_id":to.feature,"pattern_record_id":record.id,"family":record.record_type,"centre_source_mm":centre,"axis_direction":axis,"members":members,"from":links["from"],"to":links["to"]}))
        })().unwrap_or(serde_json::Value::Null);
        // Native plane-to-axis location: the planner's carried face must be
        // that verified hole's original single bore cylinder, not a nearby one.
        let native_axis_location_binding=(||->Option<_>{
            use quiddity::dimensioning::{Arrangement,PatternRole};
            let Kind::Location{from,to,..}=&requirement.kind else{return None};
            if records.complete==Some(false)||requirement.count!=1||
                !from.plane||to.plane||from.faces.len()!=1||to.faces.len()!=1||
                from.tangent.is_some()||to.tangent.is_some(){return None;}
            let verified_hole=|feature:&str|{
                let mut holes=input.holes.iter().filter(|h|h.support.feature==feature);
                let h=holes.next()?;
                if holes.next().is_some()||input.is_threaded(h){return None;}
                let mut core=h.support.faces.clone();core.sort_unstable();
                let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
                let record=found.next()?;
                if found.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{return None;}
                Some((h,record.id.as_str()))
            };
            let (h,id)=verified_hole(&to.feature)?;
            if !to.faces.iter().all(|f|crate::native_pmi::bore_stage(part,h).is_some_and(|stage|stage.contains(f))){return None;}
            let mut binding=serde_json::json!({"record_id":id,"from":links["from"],"to":links["to"]});
            match &requirement.pattern{
                None if requirement.covers.as_slice()==[to.feature.clone()]=>{},
                Some(PatternRole::FirstMember)=>{
                    // Quiddity already selected the first member. Never sort
                    // positions or recompute the pattern's first station.
                    let covered=requirement.covers.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>();
                    if covered.len()<2||covered.len()!=requirement.covers.len()||!covered.contains(to.feature.as_str()){return None;}
                    let mut patterns=input.patterns.iter().filter(|p|matches!(&p.arrangement,Arrangement::Line)&&
                        p.members.len()==covered.len()&&p.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()==covered);
                    let pattern=patterns.next()?;
                    if patterns.next().is_some(){return None;}
                    let mut members=std::collections::BTreeMap::new();
                    for feature in covered{let (_,record)=verified_hole(feature)?;members.insert(feature,record);}
                    let ids=members.values().copied().collect::<std::collections::BTreeSet<_>>();
                    if ids.len()!=members.len(){return None;}
                    let mut patterns=records.records.iter().filter(|r|r.family=="hole_patterns"&&r.record_type=="LinearArray"&&
                        r.members.len()==ids.len()&&r.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()==ids);
                    let record=patterns.next()?;
                    if patterns.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{return None;}
                    binding["first_member"]=serde_json::json!({"pattern_id":pattern.id(),"pattern_record_id":record.id,
                        "feature":to.feature,"members":members});
                },
                _=>return None,
            }
            Some(binding)
        })().unwrap_or(serde_json::Value::Null);
        // A native pitch names the actual adjacent member pair and all
        // covered members. Preserve those identities; never derive spacing
        // or membership from coordinates.
        let native_pitch=(||->Option<_>{
            use quiddity::dimensioning::PatternRole;
            let Kind::Location{from,to,..}=&requirement.kind else{return None};
            let Some(PatternRole::Pitch{intervals})=&requirement.pattern else{return None};
            if records.complete==Some(false)||requirement.count!=1||*intervals==0||
                from.plane||to.plane||from.tangent.is_some()||to.tangent.is_some()||
                from.faces.len()!=1||to.faces.len()!=1||from.feature==to.feature{return None;}
            let covered:std::collections::BTreeSet<_>=requirement.covers.iter().map(String::as_str).collect();
            if covered.len()!=requirement.covers.len()||*intervals>=covered.len()||
                !covered.contains(from.feature.as_str())||!covered.contains(to.feature.as_str()){return None;}
            let mut patterns=input.patterns.iter().filter(|p|p.members.len()==covered.len()&&
                p.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()==covered);
            let pattern=patterns.next()?;
            if patterns.next().is_some()||!matches!(&pattern.arrangement,quiddity::dimensioning::Arrangement::Grid|quiddity::dimensioning::Arrangement::Line){return None;}
            let mut ids=std::collections::BTreeMap::new();
            for feature in covered{
                let mut holes=input.holes.iter().filter(|h|h.support.feature==feature);
                let h=holes.next()?;
                if holes.next().is_some()||input.is_threaded(h){return None;}
                if feature==from.feature.as_str()&&!from.faces.iter().all(|f|crate::native_pmi::bore_stage(part,h).is_some_and(|stage|stage.contains(f))){return None;}
                if feature==to.feature.as_str()&&!to.faces.iter().all(|f|crate::native_pmi::bore_stage(part,h).is_some_and(|stage|stage.contains(f))){return None;}
                let mut core=h.support.faces.clone();core.sort_unstable();
                let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
                let record=found.next()?;
                if found.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{return None;}
                ids.insert(feature,record.id.as_str());
            }
            let member_ids=ids.values().copied().collect::<std::collections::BTreeSet<_>>();
            if member_ids.len()!=ids.len(){return None;}
            let mut native_patterns=records.records.iter().filter(|r|r.family=="hole_patterns"&&
                match &pattern.arrangement{
                    quiddity::dimensioning::Arrangement::Line=>r.record_type=="LinearArray",
                    quiddity::dimensioning::Arrangement::Grid=>matches!(r.record_type.as_str(),"RectGrid"|"RectangularHoleSet"),
                    _=>false,
                }&&r.members.len()==member_ids.len()&&r.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()==member_ids);
            let record=native_patterns.next()?;
            if native_patterns.next().is_some()||record.is_refusal()||record.evidence_status!=quiddity::recognition::EvidenceStatus::Verified{return None;}
            Some((pattern.id(),record.id.as_str(),*intervals,ids))
        })();
        let native_pitch_binding=if let Some((id,record_id,intervals,members))=native_pitch{
            serde_json::json!({"pattern_id":id,"pattern_record_id":record_id,"intervals":intervals,"members":members,
                "from":links["from"],"to":links["to"],"from_feature":links["from_feature"],"to_feature":links["to_feature"]})
        }else{serde_json::Value::Null};
        let stage_binding=match crate::native_pmi::hole_size_binding(part,&input,requirement){
            Some(binding)=>{
                let mut core=binding.hole.support.faces.clone();core.sort_unstable();
                let mut found=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
                if let Some(record)=found.next().filter(|r|!r.is_refusal()&&r.evidence_status==quiddity::recognition::EvidenceStatus::Verified){
                    if found.next().is_none(){
                        let mut bound=bind_faces(binding.stage.as_ref())?;
                        bound["record_id"]=serde_json::json!(record.id);
                        bound
                    }else{serde_json::Value::Null}
                }else{serde_json::Value::Null}
            },
            None=>match crate::native_pmi::turned_diameter_binding(&input,requirement){
                Some(faces)=>bind_faces(faces)?,None=>serde_json::Value::Null,
            },
        };
        // Nested cone quantities must be bound from the original record, not
        // from a nearby cylinder, and are kept distinct from linear PMI.
        let native_cone_binding=(||->Option<_>{
            use quiddity::dimensioning::SizeKind;
            let Kind::Size{feature,role,kind,..}=&requirement.kind else{return None};
            let expected=match role.as_str(){
                "countersink.diameter"=>SizeKind::Diameter,
                "countersink.angle"|"mouth_chamfer.angle"|"far_mouth_chamfer.angle"=>SizeKind::Angle,
                "mouth_chamfer.size"|"far_mouth_chamfer.size"=>SizeKind::Length,
                _=>return None,
            };
            if *kind!=expected||requirement.count!=1||requirement.pattern.is_some()||
                requirement.covers.iter().any(|id|id!=feature)||records.complete==Some(false){return None;}
            let mut holes=input.holes.iter().filter(|h|&h.support.feature==feature);
            let hole=holes.next()?;
            if holes.next().is_some(){return None;}
            let mut details=hole.details.iter().filter(|s|&s.role==role&&s.kind==expected);
            let detail=details.next()?;
            if details.next().is_some()||!detail.nominal.is_finite()||
                (detail.nominal-requirement.nominal).abs()>1e-7_f64.max(requirement.nominal.abs()*1e-9){return None;}
            let mut core=hole.support.faces.clone();
            core.sort_unstable();
            let mut matches=records.records.iter().filter(|r|r.family=="holes"&&r.faces==core);
            let record=matches.next()?;
            if matches.next().is_some(){return None;}
            let (payload,faces,semantic)=native_cone_payload(record,role,&detail.stage,requirement.nominal)?;
            if !faces.iter().all(|&i|part.faces.get(i).is_some_and(|f|
                matches!(&f.surface,quiddity::kernel::geom::Surface::Cone{..}))){return None;}
            Some((record.id.as_str(),payload,faces,semantic))
        })();
        let native_cone_binding=if let Some((record,payload,faces,semantic))=native_cone_binding{
            serde_json::json!({"record_id":record,"native_payload":payload,"quantity":semantic,
                "binding":bind_faces(&faces)?,"presentation_status":"native_cone_semantics_not_placed"})
        }else{serde_json::Value::Null};
        let native_stage_visible_views=visible_views(&stage_binding);
        let mut native_depth_visible_views=Vec::new();
        let mut native_depth_end_binding=serde_json::Value::Null;
        let mut native_explicit_depth_ends=serde_json::Value::Null;
        if let Some(binding)=crate::native_pmi::hole_size_binding(part,&input,requirement){
            if matches!(&requirement.kind,Kind::Size{kind:quiddity::dimensioning::SizeKind::Length,..})&&binding.ends.len()==2{
                native_explicit_depth_ends=serde_json::json!(bind_ends(binding.ends)?);
            }
            if let Some([a,b])=crate::native_pmi::depth_face_indices(&binding,requirement){
                let from=bind_faces(&[a])?;
                let to=bind_faces(&[b])?;
                let from_views=visible_views(&from);
                let to_views=visible_views(&to);
                let d=quiddity::kernel::geom::sub(source_point(binding.hole.direction)?,source_point([0.;3])?);
                for view in crate::machining::legacy_quiddity::ProjectionView::ORTHOGRAPHIC{
                    if from_views.iter().any(|v|v==view.label())&&to_views.iter().any(|v|v==view.label())&&
                        quiddity::kernel::geom::dot(view.camera().0,d).abs()<=1e-7{
                        native_depth_visible_views.push(view.label());
                    }
                }
                native_depth_end_binding=serde_json::json!({"from":from,"to":to});
            }
        }
        let from_visible=visible_views(&links["from"]);
        let to_visible=visible_views(&links["to"]);
        let common_visible:Vec<_>=from_visible.iter().filter(|v|to_visible.contains(v)).collect();
        let size_visible:Vec<String>=links["supports"].as_array().into_iter().flatten()
            .flat_map(|support|visible_views(&support["binding"]))
            .collect::<std::collections::BTreeSet<_>>().into_iter().collect();
        let candidate_status=match &requirement.kind {
            Kind::Location{..} if common_visible.is_empty()=>"no_common_visible_evidence",
            Kind::Location{..}=>"common_visible_evidence",
            Kind::Size{..} if !native_group_members.is_empty()||!native_counted_members.is_empty()=>"native_group_support",
            Kind::Size{..} if links["support_status"]=="unresolved"=>"unresolved_support",
            Kind::Size{..} if links["support_status"]=="ambiguous"=>"ambiguous_support",
            Kind::Size{..} if size_visible.is_empty()=>"no_visible_size_evidence",
            Kind::Size{..}=>"visible_size_evidence",
            _=>"unsupported_requirement",
        };
        // A location dimension can only be shown true-size in a camera
        // whose image plane contains the native measurement direction.
        // This is a drawing eligibility test, not a new recognition rule.
        let mut true_size_views=Vec::new();
        let mut nominal_consistent_views=Vec::new();
        if let Kind::Location{direction,from,to,..}=&requirement.kind {
            let origin=source_point([0.;3])?;
            let tip=source_point(*direction)?;
            let d=[tip[0]-origin[0],tip[1]-origin[1],tip[2]-origin[2]];
            let length=d.iter().map(|v|v*v).sum::<f64>().sqrt();
            if !length.is_finite() || (length-1.).abs()>1e-7 {
                return Err("原生尺寸方向不是单位向量".into());
            }
            for &view in &views {
                if view==crate::machining::legacy_quiddity::ProjectionView::Isometric {continue;}
                let (toward,up)=view.camera();
                let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("尺寸投影相机无效")?;
                let a=camera.map(origin);
                let b=camera.map(tip);
                let projected_length=(b[0]-a[0]).hypot(b[1]-a[1]);
                if (projected_length-length).abs()<=1e-7 &&
                    common_visible.iter().any(|v|v.as_str()==view.label()){
                    true_size_views.push(view.label());
                    // Compare the signed separation along the projected native
                    // measurement direction, not the Euclidean endpoint distance.
                    let p=camera.map(source_point(from.at)?);
                    let q=camera.map(source_point(to.at)?);
                    let measured=((q[0]-p[0])*(b[0]-a[0])+
                        (q[1]-p[1])*(b[1]-a[1])).abs()/projected_length;
                    let tolerance=1e-7_f64.max(requirement.nominal.abs()*1e-9);
                    if requirement.nominal>0. && measured.is_finite() && (measured-requirement.nominal).abs()<=tolerance {
                        nominal_consistent_views.push(view.label());
                    }
                }
            }
        }
        // Assign only an unambiguous eligible view. This is not an anchor
        // certificate or a sheet layout decision.
        let (selected_view,view_assignment_status)=match &requirement.kind {
            Kind::Location{..}=>match nominal_consistent_views.as_slice(){
                []=>(None,"no_eligible_view"),
                [view]=>(Some(*view),"unique_eligible_view"),
                _=>{
                    use crate::machining::legacy_quiddity::ProjectionView;
                    // Stable orthographic preference; all eligible views have
                    // already passed the native nominal and visibility checks.
                    let selected=[ProjectionView::Front,ProjectionView::Top,ProjectionView::Right]
                        .into_iter().map(|v|v.label())
                        .find(|label|nominal_consistent_views.contains(label));
                    (selected,if selected.is_some(){"preferred_eligible_view"}else{"multiple_eligible_views"})
                },
            },
            _=>(None,"not_supported"),
        };
        let start=bind_faces(&requirement.start)?;
        let start_visible=visible_views(&start);
        requirement_links.push(serde_json::json!({
            "requirement_id":requirement.id,"nominal":requirement.nominal,"count":requirement.count,"links":links,
            "start":start,"start_visible_views":start_visible,
            "from_visible_views":from_visible,"to_visible_views":to_visible,
            "common_visible_views":common_visible,"size_visible_views":size_visible,
            "native_stage_binding":stage_binding,"native_stage_visible_views":native_stage_visible_views,
            "native_cone_binding":native_cone_binding,"native_group_members":native_group_members,"native_bolt_circle_binding":native_bolt_circle_binding,"native_axis_location_binding":native_axis_location_binding,"native_pitch_binding":native_pitch_binding,
            "native_counted_members":native_counted_members,"native_pattern_centre_binding":native_pattern_centre_binding,
            "native_depth_end_binding":native_depth_end_binding,"native_depth_visible_views":native_depth_visible_views,"native_explicit_depth_ends":native_explicit_depth_ends,
            "candidate_status":candidate_status,
            "true_size_visible_views":true_size_views,
            "nominal_consistent_views":nominal_consistent_views,
            "selected_view":selected_view,"view_assignment_status":view_assignment_status,
            "anchor_status":"candidate_only"
        }));
    }
    let mut requirement_ids=std::collections::BTreeSet::new();
    if required.iter().any(|r|!requirement_ids.insert(r.id.as_str())){
        return Err("原版尺寸要求 ID 重复".into());
    }
    let unresolved_size_count=requirement_links.iter().filter(|r|r["links"]["support_status"]=="unresolved"&&r["candidate_status"]!="native_group_support").count();
    let ambiguous_size_count=requirement_links.iter().filter(|r|r["links"]["support_status"]=="ambiguous").count();
    let mut candidate_status_counts=std::collections::BTreeMap::<String,usize>::new();
    for link in &requirement_links {
        let status=link["candidate_status"].as_str().ok_or("尺寸候选状态缺失")?;
        *candidate_status_counts.entry(status.to_owned()).or_default()+=1;
    }
    // Distinguish a requirement the original planner deferred by design from
    // a requirement it established but the adapter cannot yet place.
    let mut deferred_bindings=Vec::new();
    for deferred in &input.deferred{
        deferred_bindings.push(serde_json::json!({"id":deferred.id,"family":deferred.family,
            "reason":deferred.reason,"binding":bind_faces(&deferred.faces)?}));
    }
    let reference_bindings=if section.is_none()&&records.complete!=Some(false){
        crate::native_feature_notes::bindings(part,&input,&records.records,&conveyed,&bind_faces)?
    }else{Vec::new()};
    let (native_placement,reference_placement)=crate::native_pmi::place(brep,part,&input,&required,&requirement_links,section,&reference_bindings)?;
    let reference_count=reference_placement.iter().filter(|row|row["status"]=="native_reference_placed").count();
    for (link,placement) in requirement_links.iter_mut().zip(&native_placement){
        if !link["native_cone_binding"].is_null()&&matches!(placement["status"].as_str(),Some("native_countersink_placed"|"native_mouth_chamfer_placed")){
            link["native_cone_binding"]["presentation_status"]=placement["status"].clone();
        }
    }
    let section_context=if let Some(sec)=section{
        serde_json::json!({"view":sec.view.label(),"origin_mm":sec.origin,"normal":sec.normal,
            "cut_face_topology_ids":sec.cut_face_ids()})
    }else{serde_json::Value::Null};
    let placed_count=native_placement.iter().filter(|row|crate::native_pmi::is_placed(row)).count();
    let mut placement_status_counts=std::collections::BTreeMap::<String,usize>::new();
    let mut unplaced_reason_counts=std::collections::BTreeMap::<String,usize>::new();
    for row in &native_placement{
        let status=row["status"].as_str().ok_or("原版 PMI 布局状态缺失")?;
        *placement_status_counts.entry(status.into()).or_default()+=1;
        if status=="unplaced"{
            let reason=row["reason"].as_str().filter(|s|!s.is_empty()).ok_or("未放置 PMI 缺少原因")?;
            *unplaced_reason_counts.entry(reason.into()).or_default()+=1;
        }
    }
    if placed_count+unplaced_reason_counts.values().sum::<usize>()!=required.len(){
        return Err("原版 PMI 放置与拒绝计数不一致".into());
    }
    let counts=(required.len(),conveyed.len());
    let result=serde_json::json!({
        "schema":"drafton.quiddity-dimension-requirements.v1","engine":"Quiddity 0.7.3",
        "geometry_id":geometry_id.0,"status":"draft_requirements_not_final_dimensions",
        "coordinate_space":"planner_part_frame","unit":"mm","faces":faces,"edges":edges,
        "input":input,"required":required,"conveyed":conveyed,
        "projection_index":projection_index,"requirement_links":requirement_links,"native_depth_supports":depth_supports,"native_pattern_supports":pattern_supports,"native_pattern_origins":pattern_origins,"dimension_anchor_status":if placed_count>0{"native_partial"}else{"not_resolved"},
        "native_feature_reference_bindings":reference_bindings,"native_feature_reference_placement":reference_placement,"native_feature_reference_placed_count":reference_count,"native_hole_center_candidates":native_hole_center_candidates,
        "native_pmi_placement":native_placement,"native_pmi_placed_count":placed_count,"section_context":section_context,
        "candidate_status_counts":candidate_status_counts,
        "native_pmi_status_counts":placement_status_counts,"native_pmi_unplaced_reason_counts":unplaced_reason_counts,
        "native_deferred_face_bindings":deferred_bindings,
        "unresolved_size_count":unresolved_size_count,"ambiguous_size_count":ambiguous_size_count,
    });
    // serde_json converts nonfinite floats to null; required nominals are
    // checked above; optional null metadata is intentionally retained.
    Ok((result,counts.0,counts.1))
}

#[cfg(test)]
mod tests{
    use super::*;
    #[test]
    fn nested_native_cones_keep_quantity_and_face_identity(){
        use quiddity::recognition::{Record,EvidenceStatus};
        let mut record=Record::new("holes/0".into(),"holes".into(),"HoleRecord".into(),vec![1],
            serde_json::json!({"csink":{"major_diameter":12.,"included_angle":90.,"faces":[3,4]},
                "mouth_chamfers":[{"size":0.5,"angle":45.,"faces":[5]},{"size":0.5,"angle":45.,"faces":[6]}]})
                .as_object().unwrap().clone());
        assert!(native_cone_payload(&record,"countersink.angle",&[],90.).is_none());
        record.evidence_status=EvidenceStatus::Verified;
        let (_,faces,semantic)=native_cone_payload(&record,"countersink.angle",&[],90.).unwrap();
        assert_eq!(faces,vec![3,4]);
        assert_eq!(semantic,"included_cone_angle_deg");
        assert!(native_cone_payload(&record,"countersink.angle",&[],45.).is_none());
        let (_,faces,semantic)=native_cone_payload(&record,"far_mouth_chamfer.angle",&[6],45.).unwrap();
        assert_eq!(faces,vec![6]);
        assert_eq!(semantic,"angle_to_exterior_plane_deg");
        assert!(native_cone_payload(&record,"mouth_chamfer.size",&[],0.5).is_none());
        assert!(native_cone_payload(&record,"mouth_chamfer.size",&[1],0.5).is_none());
    }
    #[test]
    fn cached_projection_must_match_native_plan(){
        let a=serde_json::json!({"view":"front","source_kind":"edge","segment_index":0,"topology_id":1,"points_mm":[[0,0],[1,0]]});
        let b=serde_json::json!({"view":"front","source_kind":"edge","segment_index":0,"topology_id":2,"points_mm":[[0,0],[0,1]]});
        let report=serde_json::json!({"projection_index":[b.clone(),a.clone()]});
        assert!(verify_projection_snapshot(&[a.clone(),b.clone()],&report).is_ok());
        assert!(verify_projection_snapshot(&[a.clone()],&report).is_err());
        let duplicate=serde_json::json!({"projection_index":[a.clone(),a.clone()]});
        assert!(verify_projection_snapshot(&[a.clone(),a.clone()],&duplicate).is_err());
        let mut stale=b;
        stale["points_mm"]=serde_json::json!([[0,0],[0,2]]);
        assert!(verify_projection_snapshot(&[a,stale],&report).is_err());
    }
    #[test]
    fn original_dimension_planner_retains_face_namespace(){
        let solid=cadrum::Solid::cube(cadrum::DVec3::ZERO,cadrum::DVec3::new(4.,6.,8.));
        let snapshot=step_snapshot::extract(&solid).unwrap();
        let built=legacy_quiddity::build_haecceity_part_with_frames(&snapshot.brep,1.,&snapshot.frames).unwrap();
        let (report,required,conveyed)=requirement_inventory(&snapshot.brep,&built.part,GeometryId(1)).unwrap();
        assert_eq!(report["faces"].as_array().unwrap().len(),built.part.faces.len());
        assert_eq!(report["required"].as_array().unwrap().len(),required);
        assert_eq!(report["conveyed"].as_array().unwrap().len(),conveyed);
        let projections=report["projection_index"].as_array().unwrap();
        assert!(!projections.is_empty());
        let mut keys=std::collections::BTreeSet::new();
        for row in projections {
            let kind=row["source_kind"].as_str().unwrap();
            let id=row["topology_id"].as_u64().unwrap();
            let view=row["view"].as_str().unwrap();
            let segment=row["segment_index"].as_u64().unwrap();
            assert!(keys.insert((view,kind,id,segment)), "duplicate projection identity");
            match kind {
                "edge"=>assert!(snapshot.brep.edges.iter().any(|e|e.id.0==id)),
                "face"=>assert!(snapshot.brep.faces.iter().any(|f|f.id.0==id)),
                _=>panic!("unknown projection source kind"),
            }
            assert!(row["hidden"].is_boolean());
            assert!(row["has_exact_curve"].is_boolean());
            assert!(row["points_mm"].as_array().is_some_and(|p|p.len()>=2));
        }
        for view in crate::machining::legacy_quiddity::ProjectionView::ALL {
            assert!(projections.iter().any(|row|row["view"].as_str()==Some(view.label())));
        }
        let placement=report["native_pmi_placement"].as_array().unwrap();
        assert_eq!(placement.len(),required);
        let placed=placement.iter().filter(|r|crate::native_pmi::is_placed(r)).count();
        assert_eq!(report["native_pmi_placed_count"].as_u64(),Some(placed as u64));
        assert_eq!(report["native_pmi_status_counts"].as_object().unwrap().values().map(|v|v.as_u64().unwrap()).sum::<u64>(),required as u64);
        assert_eq!(report["native_pmi_unplaced_reason_counts"].as_object().unwrap().values().map(|v|v.as_u64().unwrap()).sum::<u64>(),(required-placed) as u64);
        assert!(placed>0,"cube must have at least one original PMI linear placement: {placement:?}");
        for (row,req) in placement.iter().zip(report["required"].as_array().unwrap()){
            assert_eq!(row["requirement_id"],req["id"]);
            if crate::native_pmi::is_placed(row){
                assert_eq!(row["nominal"],req["nominal"]);
                assert!(row["polylines_mm"].as_array().is_some_and(|v|!v.is_empty()));
                for face in row["face_topology_ids"].as_array().unwrap(){
                    assert!(snapshot.brep.faces.iter().any(|f|Some(f.id.0)==face.as_u64()));
                }
            }else{assert_eq!(row["status"],"unplaced");}
        }
        assert_eq!(report["dimension_anchor_status"],if placed>0{"native_partial"}else{"not_resolved"});
        let links=report["requirement_links"].as_array().unwrap();
        assert_eq!(links.len(),required);
        assert!(required>0,"cube must produce native dimension requirements");
        let counts=report["candidate_status_counts"].as_object().unwrap();
        assert_eq!(counts.values().map(|v|v.as_u64().unwrap()).sum::<u64>(),required as u64);
        for link in links {
            let from=link["from_visible_views"].as_array().unwrap();
            let to=link["to_visible_views"].as_array().unwrap();
            let common=link["common_visible_views"].as_array().unwrap();
            assert!(common.iter().all(|v|from.contains(v)&&to.contains(v)));
            assert_eq!(common.len(),from.iter().filter(|v|to.contains(v)).count());
            let eligible=link["true_size_visible_views"].as_array().unwrap();
            assert!(eligible.iter().all(|v|common.contains(v)));
            let consistent=link["nominal_consistent_views"].as_array().unwrap();
            assert!(consistent.iter().all(|v|eligible.contains(v)));
            assert!(eligible.iter().all(|v|v.as_str()!=Some(crate::machining::legacy_quiddity::ProjectionView::Isometric.label())));
            match link["view_assignment_status"].as_str().unwrap(){
                "unique_eligible_view"=>{
                    assert_eq!(consistent.len(),1);
                    assert_eq!(link["selected_view"],consistent[0]);
                },
                "multiple_eligible_views"=>{assert!(consistent.len()>1);assert!(link["selected_view"].is_null());},
                "preferred_eligible_view"=>{
                    assert!(consistent.len()>1);
                    assert!(consistent.contains(&link["selected_view"]));
                },
                "no_eligible_view"|"not_supported"=>{assert!(consistent.is_empty());assert!(link["selected_view"].is_null());},
                _=>panic!("unknown view assignment status"),
            }
        }
        for (link,requirement) in links.iter().zip(report["required"].as_array().unwrap()){
            assert_eq!(link["requirement_id"],requirement["id"]);
            assert_eq!(link["nominal"],requirement["nominal"]);
            assert_eq!(link["count"],requirement["count"]);
            assert_eq!(link["anchor_status"],"candidate_only");
            for role in ["from_projected","to_projected"] {
                if link["links"].get("from").is_some(){
                    let points=link["links"][role].as_array().expect("location endpoint projections missing");
                    assert_eq!(points.len(),crate::machining::legacy_quiddity::ProjectionView::ALL.len());
                    for point in points {
                        let xy=point["point_mm"].as_array().unwrap();
                        assert_eq!(xy.len(),2);
                        assert!(xy.iter().all(|v|v.as_f64().is_some_and(f64::is_finite)));
                    }
                }
            }
        }
        for (index,face) in report["faces"].as_array().unwrap().iter().enumerate(){
            assert_eq!(face["topology_id"].as_u64(),Some(snapshot.brep.faces[index].id.0));
        }
    }
}
