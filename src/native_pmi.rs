//! Original Haecceity PMI witness/ladder adapter. No sizing or layout rules.
use cad_ir::topology::BRepTopology;
use quiddity::{dimensioning::{Input,Kind,Required,Tolerance},kernel::{brep::Part,geom,pmi,presentation}};
use crate::machining::legacy_quiddity::ProjectionView;

fn omitted(requirement:&Required,reason:&str)->serde_json::Value{
    serde_json::json!({"requirement_id":requirement.id,"status":"unplaced","reason":reason})
}

/// Only lower an unambiguous, single planar face at each end. The planner
/// owns the nominal, and Haecceity owns both witnesses and every drawn stroke.
/// Group, curved end, pattern, size, and unknown tolerance contracts stay in
/// the inventory until their native PMI feature semantics can be mapped.
pub(crate) fn place(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
)->Result<Vec<serde_json::Value>,String>{
    if required.len()!=links.len(){return Err("尺寸规划与关联记录数不一致".into());}
    let mut result=required.iter().map(|r|omitted(r,"unsupported_native_pmi_binding")).collect::<Vec<_>>();
    let mut model=pmi::PartPmi::default();
    let mut candidates=Vec::new();
    for (index,r) in required.iter().enumerate(){
        if links[index]["requirement_id"].as_str()!=Some(r.id.as_str()){
            return Err("尺寸规划关联 ID 不一致".into());
        }
        let Kind::Location{from,to,direction,..}= &r.kind else{continue};
        if r.count!=1||r.pattern.is_some()||!from.plane||!to.plane||
            from.tangent.is_some()||to.tangent.is_some()||from.faces.len()!=1||to.faces.len()!=1||
            from.feature==to.feature||from.faces[0]==to.faces[0]{continue;}
        let [a,b]=[from.faces[0],to.faces[0]];
        if [a,b].iter().any(|&i|i>=part.faces.len()||i>=brep.faces.len()){
            return Err("PMI 引用面索引越界".into());
        }
        if ![a,b].iter().all(|&i|matches!(&part.faces[i].surface,geom::Surface::Plane{..})){continue;}
        let tolerance=match &r.tolerance{
            Tolerance::Untoleranced=>pmi::DimTolerance::None,
            Tolerance::Basic=>pmi::DimTolerance::Basic,
            _=>continue,
        };
        let decimal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版 PMI 数字转换失败：{e:?}"))?;
        let ia=pmi::FeatureId(model.features.len());
        model.features.push(pmi::Feature::Items(vec![pmi::Anchor::Face(pmi::FaceIndex(a))]));
        let ib=pmi::FeatureId(model.features.len());
        model.features.push(pmi::Feature::Items(vec![pmi::Anchor::Face(pmi::FaceIndex(b))]));
        // Required::dimension_kind is the native planner's lowering contract.
        let kind=r.dimension_kind(|id|if id==from.feature.as_str(){ia}else{ib});
        let mut dimension=pmi::Dimension::new(kind,tolerance);
        dimension.nominal=Some(pmi::Value::length(decimal,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        let origin=input.frame.to_world([0.;3]);
        let dir=geom::sub(input.frame.to_world(*direction),origin);
        candidates.push((index,[a,b],dir,[input.frame.to_world(from.at),input.frame.to_world(to.at)]));
        model.dimensions.push(dimension);
    }
    if candidates.is_empty(){return Ok(result);}
    let measured=presentation::linear::measurements_for_part(part,&model);
    if measured.len()!=candidates.len(){return Err("原版 PMI 测量返回数量不一致".into());}
    let mut order=(0..candidates.len()).collect::<Vec<_>>();
    // The original ladder expects shortest dimensions first.
    order.sort_by(|&a,&b|required[candidates[a].0].nominal.total_cmp(&required[candidates[b].0].nominal));
    let mut ladder=presentation::linear::Ladder::new(part.bounds());
    for i in order{
        let (index,faces,direction,stations)=candidates[i];
        let r=&required[index];
        let Some(m)=&measured[i]else{result[index]=omitted(r,"native_measurement_unavailable");continue};
        // Cross-check against the independently published planner direction,
        // both support stations, and nominal. Never replace a native value.
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        if direction.iter().chain(m.direction.iter()).any(|v|!v.is_finite())||
            !m.length().is_finite()||(m.length()-r.nominal).abs()>tol||
            (geom::dot(m.direction,direction).abs()-1.).abs()>1e-7||
            m.feet.iter().flatten().any(|v|!v.is_finite())||
            ![0,1].iter().all(|&j|geom::dot(geom::sub(m.feet[j],stations[j]),direction).abs()<=tol){
            result[index]=omitted(r,"native_witness_disagrees_with_planner");continue;
        }
        let callout=presentation::dimension(&model.dimensions[i]);
        let placed=ladder.draw(m,&callout);
        // Select a true-size orthographic view on the same side as the
        // original annotation plane, not a mirrored or foreshortened view.
        let eligible=links[index]["nominal_consistent_views"].as_array().ok_or("尺寸视图候选缺失")?;
        let view=ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|
            eligible.iter().any(|v|v.as_str()==Some(view.label()))&&
            geom::dot(placed.placed.normal,view.camera().0)>1.-1e-8);
        let Some(view)=view else{result[index]=omitted(r,"native_annotation_plane_not_visible");continue};
        let (toward,up)=view.camera();
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("PMI 投影相机无效")?;
        let polylines=placed.placed.lines.iter().filter(|line|line.len()>=2)
            .map(|line|line.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){
            result[index]=omitted(r,"invalid_native_pmi_strokes");continue;
        }
        result[index]=serde_json::json!({
            "requirement_id":r.id,"status":"native_linear_placed","view":view.label(),
            "nominal":r.nominal,"text":presentation::dimension_text(&model.dimensions[i]),
            "face_topology_ids":faces.map(|f|brep.faces[f].id.0),
            "witnesses_mm":m.feet,"dimension_ends_mm":placed.dimension,
            "annotation_normal":placed.placed.normal,"polylines_mm":polylines,
        });
    }
    Ok(result)
}
