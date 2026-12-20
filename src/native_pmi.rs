//! Original Haecceity PMI witness/ladder adapter. No sizing or layout rules.
use cad_ir::topology::BRepTopology;
use quiddity::{dimensioning::{Input,Kind,Required,Tolerance},kernel::{brep::Part,geom,pmi,presentation}};
use crate::machining::legacy_quiddity::ProjectionView;

/// Original section projection from the very same Part. On pinned
/// Haecceity a Sharp Face origin is a cut trace; ordinary silhouettes are
/// Outline. Edge-following cuts cannot be distinguished from ordinary edges.
pub(crate) struct SectionContext<'a>{
    pub(crate) view:ProjectionView,
    pub(crate) origin:[f64;3],
    pub(crate) normal:[f64;3],
    pub(crate) curves:&'a [crate::machining::legacy_quiddity::BRepProjectedCurve],
}
impl SectionContext<'_>{
    pub(crate) fn cut_face_ids(&self)->std::collections::BTreeSet<u64>{
        use crate::machining::legacy_quiddity::{ProjectionCurveClass,ProjectionSource};
        self.curves.iter().filter_map(|c|{
            if c.id.view!=self.view||!c.visible||c.class!=ProjectionCurveClass::Sharp{return None;}
            match c.source{ProjectionSource::Face(id)=>Some(id.0),_=>None}
        }).collect()
    }
    fn valid(&self)->bool{
        self.view!=ProjectionView::Isometric&&self.origin.iter().chain(self.normal.iter()).all(|v|v.is_finite())&&
            (geom::dot(self.normal,self.view.camera().0)+1.).abs()<=1e-8&&(geom::dot(self.normal,self.normal)-1.).abs()<=1e-8
            &&self.curves.iter().all(|c|c.id.view==self.view)
    }
    fn on_plane(&self,point:[f64;3],tol:f64)->bool{
        point.iter().all(|v|v.is_finite())&&geom::dot(geom::sub(point,self.origin),self.normal).abs()<=tol
    }
}

fn omitted(requirement:&Required,reason:&str)->serde_json::Value{
    serde_json::json!({"requirement_id":requirement.id,"status":"unplaced","reason":reason})
}

/// Exact identity of the original planner's physical hole size. This is
/// only a role-to-payload binding: do not discover cylinders from geometry.
pub(crate) struct HoleSizeBinding<'a>{
    pub(crate) hole:&'a quiddity::dimensioning::Hole,
    pub(crate) stage:&'a [usize],
    pub(crate) start:&'a [usize],
    pub(crate) ends:&'a [quiddity::dimensioning::DepthEnd],
    pub(crate) nominal:f64,
}

pub(crate) fn hole_size_binding<'a>(input:&'a Input,r:&Required)->Option<HoleSizeBinding<'a>>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind,..}=&r.kind else{return None};
    if r.count!=1||r.pattern.is_some()||r.covers.iter().any(|id|id!=feature){return None;}
    let mut holes=input.holes.iter().filter(|h|&h.support.feature==feature);
    let hole=holes.next()?;
    if holes.next().is_some()||input.is_threaded(hole){return None;}
    let (stage,start,ends,nominal)=match (role.as_str(),kind){
        ("bore.diameter",SizeKind::Diameter)=>{
            let stage=if !hole.stage.is_empty(){hole.stage.as_slice()}
                else if hole.details.is_empty() && hole.carriers.is_empty(){hole.support.faces.as_slice()}
                else{return None};
            (stage,&[][..],&[][..],hole.diameter)
        },
        ("bore.depth",SizeKind::Length)=>{
            use quiddity::features::holes::Bottom;
            if matches!(hole.bottom,Bottom::Unknown|Bottom::Through){return None;}
            let (nominal,start,ends)=input.bore_depth(hole)?;
            (hole.stage.as_slice(),start,ends,nominal)
        },
        _=>{
            let mut details=hole.details.iter().filter(|s|&s.role==role&&s.kind==*kind);
            let detail=details.next()?;
            if details.next().is_some(){return None;}
            (detail.stage.as_slice(),detail.start.as_slice(),detail.ends.as_slice(),detail.nominal)
        }
    };
    let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
    if stage.is_empty()||!nominal.is_finite()||!r.nominal.is_finite()||
        (nominal-r.nominal).abs()>tol{return None;}
    if stage.iter().any(|f|!hole.support.faces.contains(f))||
        stage.iter().copied().collect::<std::collections::BTreeSet<_>>().len()!=stage.len(){return None;}
    Some(HoleSizeBinding{hole,stage,start,ends,nominal})
}

/// Native counted bore requirement members. No spacing, equality grouping or
/// drilling-count algorithm is reproduced here; the planner owns all three.
pub(crate) fn grouped_bore_members<'a>(input:&'a Input,r:&Required)->Option<Vec<(&'a str,&'a [usize])>>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind:SizeKind::Diameter,..}=&r.kind else{return None};
    let bolt_circle=role=="bolt_circle.diameter";
    if !r.nominal.is_finite()||r.nominal<=0.{return None;}
    if bolt_circle{
        if r.count!=1||!matches!(&r.pattern,Some(quiddity::dimensioning::PatternRole::Centre))||r.covers.len()<3{return None;}
    }else if role!="bore.diameter"||r.count<2||r.pattern.is_some()||r.count!=r.covers.len(){return None;}
    let ids:std::collections::BTreeSet<_>=r.covers.iter().map(String::as_str).collect();
    if ids.len()!=r.covers.len(){return None;}
    let mut patterns=input.patterns.iter().filter(|p|p.id()==*feature);
    if let Some(pattern)=patterns.next(){
        if patterns.next().is_some()||pattern.members.len()!=ids.len()||
            pattern.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()!=ids{return None;}
        if bolt_circle&&!matches!(&pattern.arrangement,quiddity::dimensioning::Arrangement::BoltCircle{diameter,..} if (*diameter-r.nominal).abs()<=1e-7_f64.max(r.nominal.abs()*1e-9)){return None;}
    }else if bolt_circle||!feature.starts_with("multiple["){return None;}
    let mut members=Vec::new();
    let mut all_faces=std::collections::BTreeSet::new();
    let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
    for id in ids{
        let mut holes=input.holes.iter().filter(|h|h.support.feature.as_str()==id);
        let h=holes.next()?;
        if holes.next().is_some()||input.is_threaded(h)||!h.diameter.is_finite()||
            (!bolt_circle&&(h.diameter-r.nominal).abs()>tol)||h.stage.is_empty()||
            h.stage.iter().any(|f|!h.support.faces.contains(f)||!all_faces.insert(*f)){return None;}
        members.push((h.support.feature.as_str(),h.stage.as_slice()));
    }
    Some(members)
}

/// Original turned-feature size support. The planner already selected the
/// constituent cylinder faces; do not expand the set by geometry matching.
pub(crate) fn turned_diameter_binding<'a>(input:&'a Input,r:&Required)->Option<&'a [usize]>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind:SizeKind::Diameter,..}=&r.kind else{return None};
    if r.count!=1||r.pattern.is_some()||role!="diameter"||
        r.covers.iter().any(|id|id!=feature){return None;}
    let mut rows=input.sizes.iter().filter(|s|&s.support.feature==feature&&
        &s.size.role==role&&s.size.kind==SizeKind::Diameter&&!s.support.plane);
    let row=rows.next()?;
    let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
    if rows.next().is_some()||!row.size.nominal.is_finite()||!r.nominal.is_finite()||
        (row.size.nominal-r.nominal).abs()>tol{return None;}
    let faces=if row.size.stage.is_empty(){row.support.faces.as_slice()}else{row.size.stage.as_slice()};
    if faces.is_empty()||faces.iter().any(|f|!row.support.faces.contains(f))||
        faces.iter().copied().collect::<std::collections::BTreeSet<_>>().len()!=faces.len(){return None;}
    Some(faces)
}

/// This first depth slice requires two explicit real planar end faces.
pub(crate) fn depth_face_indices(binding:&HoleSizeBinding<'_>,r:&Required)->Option<[usize;2]>{
    use quiddity::dimensioning::{Anchor,SizeKind};
    if !matches!(&r.kind,Kind::Size{kind:SizeKind::Length,..})||binding.ends.len()!=2||
        r.start.as_slice()!=binding.start||binding.start.is_empty(){return None;}
    let [from,to]=binding.ends else{return None};
    let (Anchor::Faces(a),Anchor::Faces(b))=(&from.anchor,&to.anchor)else{return None};
    let ([a],[b])=(a.as_slice(),b.as_slice())else{return None};
    let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
    if a==b||!binding.start.contains(a)||!from.station.is_finite()||!to.station.is_finite()||
        r.nominal<=0.||((to.station-from.station).abs()-binding.nominal).abs()>tol{return None;}
    Some([*a,*b])
}

/// Only lower an unambiguous, single planar face at each end. The planner
/// owns the nominal, and Haecceity owns both witnesses and every drawn stroke.
/// Group, curved end, pattern, other size, and unknown tolerance contracts stay in
/// the inventory until their native PMI feature semantics can be mapped.
pub(crate) fn place(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    section:Option<&SectionContext<'_>>,reference_bindings:&[serde_json::Value],
)->Result<(Vec<serde_json::Value>,Vec<serde_json::Value>),String>{
    if section.is_some_and(|s|!s.valid()){return Err("原版剖切坐标或视图不一致".into());}
    let cut_faces=section.map(SectionContext::cut_face_ids);
    if required.len()!=links.len(){return Err("尺寸规划与关联记录数不一致".into());}
    let mut result=required.iter().map(|r|omitted(r,"unsupported_native_pmi_binding")).collect::<Vec<_>>();
    let mut model=pmi::PartPmi::default();
    let mut candidates=Vec::new();
    for (index,r) in required.iter().enumerate(){
        if links[index]["requirement_id"].as_str()!=Some(r.id.as_str()){
            return Err("尺寸规划关联 ID 不一致".into());
        }
        if !links[index]["native_cone_binding"].is_null(){
            result[index]=omitted(r,"native_cone_semantics_not_placed");continue;
        }
        if section.is_some(){result[index]=omitted(r,"not_selected_for_section_pmi");continue;}
        let Kind::Location{from,to,direction,..}= &r.kind else{continue};
        let axis_location=!links[index]["native_axis_location_binding"].is_null();
        let pattern_pitch=!links[index]["native_pitch_binding"].is_null();
        if r.count!=1||(!pattern_pitch&&!axis_location&&r.pattern.is_some())||(!from.plane&&!pattern_pitch)||(!to.plane&&!axis_location&&!pattern_pitch)||
            from.tangent.is_some()||to.tangent.is_some()||from.faces.len()!=1||to.faces.len()!=1||
            from.feature==to.feature||from.faces[0]==to.faces[0]{continue;}
        let [a,b]=[from.faces[0],to.faces[0]];
        if [a,b].iter().any(|&i|i>=part.faces.len()||i>=brep.faces.len()){
            return Err("PMI 引用面索引越界".into());
        }
        let origin=input.frame.to_world([0.;3]);
        let dir=geom::sub(input.frame.to_world(*direction),origin);
        use quiddity::kernel::measure;
        if axis_location||pattern_pitch{
            // Original kernel measurement certifies the plane-to-axis
            // semantics and direction before native PMI looks for witnesses.
            let Ok(measured)=measure::between(part,&[a],&[b])else{continue};
            let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
            if measured.target!=measure::Target::Axis||!measured.distance.is_finite()||
                (measured.distance-r.nominal).abs()>tol||!measure::parallel(measured.direction,dir){continue;}
        }else if ![a,b].iter().all(|&i|measure::plane(part,i).is_some()){continue;}
        let tolerance=match &r.tolerance{
            Tolerance::Untoleranced=>pmi::DimTolerance::None,
            Tolerance::Basic if !pattern_pitch=>pmi::DimTolerance::Basic,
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
        candidates.push((index,[a,b],dir,[input.frame.to_world(from.at),input.frame.to_world(to.at)],false,axis_location,pattern_pitch));
        model.dimensions.push(dimension);
    }
    // A native size feature owns its two actual plane anchors, never a
    // cylinder extent. Use the same native measurement/ladder as locations.
    for (index,r) in required.iter().enumerate(){
        let Some(binding)=hole_size_binding(input,r)else{continue};
        let Some(faces)=depth_face_indices(&binding,r)else{continue};
        if links[index]["native_stage_binding"]["record_id"].as_str().is_none_or(str::is_empty){
            result[index]=omitted(r,"native_hole_record_not_verified");continue;
        }
        if faces.iter().chain(binding.stage.iter()).any(|&f|f>=part.faces.len()||f>=brep.faces.len()){
            return Err("原版深度面索引越界".into());
        }
        let origin=input.frame.to_world([0.;3]);
        let dir=geom::sub(input.frame.to_world(binding.hole.direction),origin);
        use quiddity::kernel::measure;
        if dir.iter().any(|v|!v.is_finite())||(geom::dot(dir,dir)-1.).abs()>1e-7||
            !faces.iter().all(|&f|measure::plane(part,f).is_some_and(|p|measure::parallel(p.normal,dir))){
            result[index]=omitted(r,"depth_end_not_native_axis_normal_plane");continue;
        }
        let Some(axis)=measure::axis(part,binding.stage[0])else{continue};
        if !measure::parallel(axis.direction,dir)||!binding.stage.iter().all(|&f|
            measure::axis(part,f).is_some_and(|other|measure::same_axis(&axis,&other))){continue;}
        if let (Some(sec),Some(cut))=(section,&cut_faces){
            let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
            if geom::dot(axis.direction,sec.normal).abs()>1e-8||!sec.on_plane(axis.point,tol)||
                !faces.iter().all(|&f|cut.contains(&brep.faces[f].id.0))||
                !binding.stage.iter().any(|&f|cut.contains(&brep.faces[f].id.0)){
                result[index]=omitted(r,"section_does_not_cut_native_axis_and_depth_faces");continue;
            }
        }
        let tolerance=match &r.tolerance{
            Tolerance::Untoleranced=>pmi::DimTolerance::None,
            Tolerance::Basic=>pmi::DimTolerance::Basic,
            _=>continue,
        };
        let feature=pmi::FeatureId(model.features.len());
        model.features.push(pmi::Feature::Items(faces.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))).collect()));
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|feature),tolerance);
        let decimal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版深度数值转换失败：{e:?}"))?;
        dimension.nominal=Some(pmi::Value::length(decimal,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        let stations=[binding.ends[0].station,binding.ends[1].station]
            .map(|station|input.frame.to_world(binding.hole.direction.map(|v|v*station)));
        candidates.push((index,faces,dir,stations,true,false,false));
        model.dimensions.push(dimension);
    }
    let measured=if candidates.is_empty(){Vec::new()}else{presentation::linear::measurements_for_part(part,&model)};
    if measured.len()!=candidates.len(){return Err("原版 PMI 测量返回数量不一致".into());}
    let mut order=(0..candidates.len()).collect::<Vec<_>>();
    // The original ladder expects shortest dimensions first.
    order.sort_by(|&a,&b|required[candidates[a].0].nominal.total_cmp(&required[candidates[b].0].nominal));
    let mut ladder=presentation::linear::Ladder::new(part.bounds());
    let mut layout=presentation::placement::Layout::new(part.bounds());
    for i in order{
        let (index,faces,direction,stations,is_depth,axis_location,pattern_pitch)=candidates[i];
        let r=&required[index];
        let Some(m)=&measured[i]else{result[index]=omitted(r,"native_measurement_unavailable");continue};
        // Cross-check against the independently published planner direction,
        // both support stations, and nominal. Never replace a native value.
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        let direct=[0,1].iter().all(|&j|geom::dot(geom::sub(m.feet[j],stations[j]),direction).abs()<=tol);
        let reverse=is_depth&&[0,1].iter().all(|&j|geom::dot(geom::sub(m.feet[j],stations[1-j]),direction).abs()<=tol);
        if direction.iter().chain(m.direction.iter()).any(|v|!v.is_finite())||
            !m.length().is_finite()||(m.length()-r.nominal).abs()>tol||
            (geom::dot(m.direction,direction).abs()-1.).abs()>1e-7||
            m.feet.iter().flatten().any(|v|!v.is_finite())||
            !(direct||reverse){
            result[index]=omitted(r,"native_witness_disagrees_with_planner");continue;
        }
        if let Some(sec)=section{
            if !m.feet.iter().all(|&p|sec.on_plane(p,tol)){
                result[index]=omitted(r,"native_depth_witnesses_not_on_selected_section");continue;
            }
        }
        if axis_location||pattern_pitch{
            let endpoints=if pattern_pitch{&[0usize,1][..]}else{&[1usize][..]};
            if endpoints.iter().any(|&j|quiddity::kernel::measure::axis(part,faces[j]).is_none_or(|axis|
                geom::norm(geom::cross(geom::sub(m.feet[j],axis.point),axis.direction))>tol)){
                result[index]=omitted(r,"native_location_witness_not_on_bore_axis");continue;
            }
        }
        let callout=if pattern_pitch{
            let Some(intervals)=links[index]["native_pitch_binding"]["intervals"].as_u64()else{continue};
            // The witness spans one actual adjacent interval, not the whole
            // pattern. Native nominal notation plus explicit pattern scope.
            presentation::label(&format!("{} PITCH ({intervals} INTERVALS)",presentation::dimension_text(&model.dimensions[i])))
        }else{presentation::dimension(&model.dimensions[i])};
        let placed=ladder.draw(m,&callout);
        // Select a true-size orthographic view on the same side as the
        // original annotation plane, not a mirrored or foreshortened view.
        let view=if let Some(sec)=section{
            (geom::dot(placed.placed.normal,sec.view.camera().0)>1.-1e-8).then_some(sec.view)
        }else{
            let eligible=links[index][if is_depth{"native_depth_visible_views"}else{"nominal_consistent_views"}].as_array().ok_or("尺寸视图候选缺失")?;
            ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|
                eligible.iter().any(|v|v.as_str()==Some(view.label()))&&
                geom::dot(placed.placed.normal,view.camera().0)>1.-1e-8)
        };
        let Some(view)=view else{
            result[index]=omitted(r,if is_depth{"native_depth_measured_requires_visible_section"}else{"native_annotation_plane_not_visible"});
            if is_depth{result[index]["native_measured_mm"]=serde_json::json!(m.length());result[index]["witnesses_mm"]=serde_json::json!(m.feet);}
            continue
        };
        if axis_location||pattern_pitch{
            let endpoints=if pattern_pitch{&[0usize,1][..]}else{&[1usize][..]};
            let camera_direction=view.camera().0;
            if endpoints.iter().any(|&j|quiddity::kernel::measure::axis(part,faces[j]).is_none_or(|axis|
                !quiddity::kernel::measure::parallel(axis.direction,camera_direction))){
                result[index]=omitted(r,"native_axis_location_not_end_on_view");continue;
            }
            let ray=quiddity::kernel::rays::RayCaster::for_faces(part,(0..part.faces.len()).collect());
            if endpoints.iter().any(|&j|ray.any_hit(m.feet[j],camera_direction,tol,part.bounds().diagonal().max(1.)*2.)!=Some(false)){
                result[index]=omitted(r,"native_location_bore_axis_occluded");continue;
            }
        }
        let (toward,up)=view.camera();
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("PMI 投影相机无效")?;
        let polylines=placed.placed.lines.iter().filter(|line|line.len()>=2)
            .map(|line|line.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){
            result[index]=omitted(r,"invalid_native_pmi_strokes");continue;
        }
        layout.reserve(&placed.placed.lines);
        result[index]=serde_json::json!({
            "requirement_id":r.id,"status":if is_depth{"native_depth_placed"}else if pattern_pitch{"native_pattern_pitch_placed"}else if axis_location{"native_axis_location_placed"}else{"native_linear_placed"},"view":view.label(),
            "nominal":r.nominal,"text":if pattern_pitch{callout.notation()}else{presentation::dimension_text(&model.dimensions[i])},
            "face_topology_ids":faces.map(|f|brep.faces[f].id.0),
            "witness_face_topology_ids":if reverse&&!direct{[brep.faces[faces[1]].id.0,brep.faces[faces[0]].id.0]}else{faces.map(|f|brep.faces[f].id.0)},
            "witnesses_mm":m.feet,"dimension_ends_mm":placed.dimension,
            "annotation_normal":placed.placed.normal,"polylines_mm":polylines,
        });
        if axis_location&&!links[index]["native_axis_location_binding"]["first_member"].is_null(){
            result[index]["first_member"]=links[index]["native_axis_location_binding"]["first_member"].clone();
        }
        if pattern_pitch{
            result[index]["pattern_id"]=links[index]["native_pitch_binding"]["pattern_id"].clone();
            result[index]["pattern_record_id"]=links[index]["native_pitch_binding"]["pattern_record_id"].clone();
            result[index]["intervals"]=links[index]["native_pitch_binding"]["intervals"].clone();
        }
        if is_depth{
            let binding=hole_size_binding(input,r).ok_or("原版深度绑定丢失")?;
            if let Some(axis)=quiddity::kernel::measure::axis(part,binding.stage[0]){
                result[index]["axis_point_mm"]=serde_json::json!(axis.point);
                result[index]["axis_direction"]=serde_json::json!(axis.direction);
                result[index]["axis_radius_mm"]=serde_json::json!(axis.radius);
            }
            result[index]["record_id"]=links[index]["native_stage_binding"]["record_id"].clone();
            result[index]["stage_face_topology_ids"]=serde_json::json!(binding.stage.iter().map(|&f|brep.faces[f].id.0).collect::<Vec<_>>());
            if section.is_some(){result[index]["section_bound"]=serde_json::json!(true);}
            if let Kind::Size{role,..}=&r.kind{result[index]["role"]=serde_json::json!(role);}
        }
    }
    if section.is_none(){
        place_bore_diameters(brep,part,input,required,links,&mut layout,&mut result)?;
        place_grouped_bore_diameters(brep,part,input,required,links,&mut layout,&mut result)?;
        place_countersink_quantities(brep,part,required,links,&mut layout,&mut result)?;
    }
    let references=if section.is_none(){crate::native_feature_notes::place(brep,part,reference_bindings,&mut layout)?}else{Vec::new()};
    Ok((result,references))
}

/// Diameter adapter: original explicitly supplied stage faces, one
/// original dimension, no grouped/pattern/thread semantics. Native measure,
/// callout site, visibility ray and presentation perform the geometry work.
fn place_bore_diameters(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],
)->Result<(),String>{
    use quiddity::dimensioning::SizeKind;
    use quiddity::kernel::{measure,rays::RayCaster};
    let mut caster=None;
    for (index,r) in required.iter().enumerate(){
        let Kind::Size{role,kind:SizeKind::Diameter,..}=&r.kind else{continue};
        let hole=hole_size_binding(input,r);
        let turned=turned_diameter_binding(input,r);
        let (faces,is_shaft)=match (hole,turned){
            (Some(binding),None) if role!="countersink.diameter"=>(binding.stage,false),
            (None,Some(faces))=>(faces,true),
            _=>continue,
        };
        if !is_shaft&&links[index]["native_stage_binding"]["record_id"].as_str().is_none_or(str::is_empty){
            result[index]=omitted(r,"native_hole_record_not_verified");continue;
        }
        if faces.iter().any(|&f|f>=part.faces.len()||f>=brep.faces.len()){
            return Err("原版直径面索引越界".into());
        }
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        let Some(axis)=measure::axis(part,faces[0])else{result[index]=omitted(r,"native_bore_axis_unavailable");continue};
        // Validate only the planner's constituents; never add a cylinder
        // because its radius or axis happens to match.
        if r.nominal<=0.||!axis.radius.is_finite()||
            (2.*axis.radius-r.nominal).abs()>tol||
            !faces.iter().all(|&f|measure::axis(part,f).is_some_and(|other|
                measure::coaxial(&axis,&other) && (2.*other.radius-r.nominal).abs()<=tol)){
            result[index]=omitted(r,"native_bore_diameter_disagrees");continue;
        }
        let tolerance=match &r.tolerance{
            Tolerance::Untoleranced=>pmi::DimTolerance::None,
            Tolerance::Basic=>pmi::DimTolerance::Basic,
            _=>continue,
        };
        let mut model=pmi::PartPmi::default();
        model.features.push(pmi::Feature::Items(faces.iter().map(|&face|pmi::Anchor::Face(pmi::FaceIndex(face))).collect()));
        let feature_id=pmi::FeatureId(0);
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|feature_id),tolerance);
        let decimal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版孔径数字转换失败：{e:?}"))?;
        dimension.nominal=Some(pmi::Value::length(decimal,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        let callout=presentation::dimension_in(&dimension,&model);
        let eligible=links[index]["native_stage_visible_views"].as_array().ok_or("原版孔径阶段视图候选缺失")?;
        let ray=caster.get_or_insert_with(||RayCaster::for_faces(part,(0..part.faces.len()).collect()));
        let extent=part.bounds().diagonal().max(1.);
        let (view,point,site_face,placed)=if is_shaft{
            // Native shaft_end confirms the original feature is external;
            // feature_site/on_feature choose the physical site and leader.
            if presentation::placement::shaft_end(part,&model,feature_id).is_none(){
                result[index]=omitted(r,"native_external_shaft_site_unavailable");continue;
            }
            let Some((point,outward,site_face))=presentation::placement::feature_site(part,&model,feature_id)else{continue};
            if !faces.contains(&site_face)||point.iter().any(|v|!v.is_finite()){continue;}
            let placed=layout.on_feature(point,outward,&callout,part.face_bounds(site_face).max_extent());
            let Some(view)=ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|
                eligible.iter().any(|v|v.as_str()==Some(view.label()))&&
                geom::dot(placed.normal,view.camera().0)>1.-1e-8)else{
                result[index]=omitted(r,"native_shaft_annotation_plane_not_visible");continue;
            };
            if ray.any_hit(point,view.camera().0,tol,extent*2.)!=Some(false){
                result[index]=omitted(r,"native_shaft_site_not_visible");continue;
            }
            (view,point,site_face,placed)
        }else{
            let mut selected=None;
            for (point,_,site_face,mouth_normal) in presentation::placement::callout_sites(part,&model,feature_id){
                let Some(normal)=mouth_normal else{continue};
                if !faces.contains(&site_face)||point.iter().any(|v|!v.is_finite())||
                    !measure::parallel(normal,axis.direction){continue;}
                let Some(view)=ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|
                    eligible.iter().any(|v|v.as_str()==Some(view.label()))&&
                    geom::dot(normal,view.camera().0)>1.-1e-8)else{continue};
                if ray.any_hit(point,normal,tol,extent*2.)!=Some(false){continue;}
                selected=Some((view,point,normal,site_face));break;
            }
            let Some((view,point,normal,site_face))=selected else{result[index]=omitted(r,"native_hole_mouth_not_visible");continue};
            let placed=layout.place(point,Some(normal),&callout);
            if geom::dot(placed.normal,view.camera().0)<1.-1e-8{
                result[index]=omitted(r,"native_diameter_annotation_plane_mismatch");continue;
            }
            (view,point,site_face,placed)
        };
        let (toward,up)=view.camera();
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("原版孔径投影相机无效")?;
        let polylines=placed.lines.iter().filter(|line|line.len()>=2)
            .map(|line|line.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){
            result[index]=omitted(r,"invalid_native_pmi_strokes");continue;
        }
        result[index]=serde_json::json!({
            "requirement_id":r.id,"status":"native_diameter_placed","view":view.label(),
            "nominal":r.nominal,"text":presentation::dimension_text(&dimension),
            "face_topology_ids":faces.iter().map(|&f|brep.faces[f].id.0).collect::<Vec<_>>(),
            "role":role,"placement_family":if is_shaft{"turned"}else{"hole"},
            "record_id":links[index]["native_stage_binding"]["record_id"].clone(),
            "site_face_topology_id":brep.faces[site_face].id.0,"site_mm":point,
            "mouth_face_topology_id":if is_shaft{None}else{Some(brep.faces[site_face].id.0)},
            "axis_point_mm":axis.point,"axis_direction":axis.direction,"axis_radius_mm":axis.radius,
            "annotation_normal":placed.normal,"polylines_mm":polylines,
        });
    }
    Ok(())
}

/// Use native PMI grouping, native mouth sites and native repeated-feature
/// notation. Every member must have its own visible mouth in the chosen view.
fn place_grouped_bore_diameters(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],
)->Result<(),String>{
    use quiddity::kernel::{measure,rays::RayCaster};
    let mut caster=None;
    for (index,r) in required.iter().enumerate(){
        let Some(members)=grouped_bore_members(input,r)else{continue};
        let bolt=&links[index]["native_bolt_circle_binding"];
        let bolt_circle=matches!(&r.kind,Kind::Size{role,..} if role=="bolt_circle.diameter");
        let circle_centre=if bolt_circle{
            let Ok(centre)=serde_json::from_value::<[f64;3]>(bolt["centre_source_mm"].clone())else{continue};
            if centre.iter().any(|v|!v.is_finite())||!bolt["diameter_mm"].as_f64().is_some_and(|d|(d-r.nominal).abs()<=1e-7_f64.max(r.nominal.abs()*1e-9)){continue;}
            Some(centre)
        }else{None};
        let Some(bindings)=links[index]["native_group_members"].as_array()else{continue};
        if bindings.len()!=members.len(){continue;}
        let tolerance=match &r.tolerance{
            Tolerance::Untoleranced=>pmi::DimTolerance::None,
            _=>continue,
        };
        let mut model=pmi::PartPmi::default();
        let mut ids=std::collections::BTreeMap::new();
        let mut axes=Vec::new();
        let mut all_ids=Vec::new();
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        let mut valid=true;
        for ((name,faces),binding) in members.iter().zip(bindings){
            if binding["feature"].as_str()!=Some(*name)||faces.iter().any(|&f|f>=part.faces.len()||f>=brep.faces.len()){
                valid=false;break;
            }
            let mapped=faces.iter().map(|&f|brep.faces[f].id.0).collect::<std::collections::BTreeSet<_>>();
            if serde_json::from_value::<std::collections::BTreeSet<u64>>(binding["binding"]["face_topology_ids"].clone()).ok().as_ref()!=Some(&mapped){
                valid=false;break;
            }
            let Some(axis)=measure::axis(part,faces[0])else{valid=false;break};
            if (!bolt_circle&&(2.*axis.radius-r.nominal).abs()>tol)||!axis.radius.is_finite()||
                !faces.iter().all(|&f|measure::axis(part,f).is_some_and(|other|
                    measure::coaxial(&axis,&other)&&(bolt_circle||(2.*other.radius-r.nominal).abs()<=tol))){
                valid=false;break;
            }
            if let Some(centre)=circle_centre{
                // Original pattern diameter is published to 2 dp. Verify
                // each native cylinder axis against the original centre and
                // diameter, never solve a new circle from the axes.
                let distance=geom::norm(geom::cross(geom::sub(centre,axis.point),axis.direction));
                if !distance.is_finite()||(2.*distance-r.nominal).abs()>0.0052{valid=false;break;}
            }
            axes.push(axis);
            all_ids.extend(mapped);
            ids.insert(*name,pmi::FeatureId(model.features.len()));
            model.features.push(pmi::Feature::Items(faces.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))).collect()));
        }
        if !valid{result[index]=omitted(r,"native_group_member_stage_disagrees");continue;}
        let Kind::Size{feature,..}=&r.kind else{continue};
        let group_id=pmi::FeatureId(model.features.len());
        let group=if let Some(pattern)=input.patterns.iter().find(|p|p.id()==*feature){
            pattern.pmi_feature(|id|ids[id])
        }else{
            pmi::Feature::Group{members:ids.values().copied().collect(),kind:pmi::GroupKind::MultipleElements}
        };
        model.features.push(group);
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|group_id),tolerance);
        let decimal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版计数孔径数值转换失败：{e:?}"))?;
        dimension.nominal=Some(pmi::Value::length(decimal,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        let callout=if bolt_circle{
            // One virtual pitch circle, not N bore diameters. The label
            // explicitly designates PCD; no physical circle is fabricated.
            presentation::label(&format!("PCD {}",presentation::dimension_text(&dimension)))
        }else{presentation::dimension_in(&dimension,&model)};
        let ray=caster.get_or_insert_with(||RayCaster::for_faces(part,(0..part.faces.len()).collect()));
        let extent=part.bounds().diagonal().max(1.);
        let mut selected=None;
        for view in ProjectionView::ORTHOGRAPHIC{
            let mut sites=Vec::new();
            for ((name,faces),(axis,binding)) in members.iter().zip(axes.iter().zip(bindings)){
                if !binding["visible_views"].as_array().is_some_and(|vs|vs.iter().any(|v|v.as_str()==Some(view.label()))){break;}
                let site=presentation::placement::callout_sites(part,&model,ids[*name]).into_iter().find_map(|(point,_,face,normal)|{
                    let normal=normal?;
                    (faces.contains(&face)&&point.iter().all(|v|v.is_finite())&&
                        measure::parallel(normal,axis.direction)&&geom::dot(normal,view.camera().0)>1.-1e-8&&
                        ray.any_hit(point,normal,tol,extent*2.)==Some(false)).then_some((point,normal,face))
                });
                let Some(site)=site else{break};
                sites.push(site);
            }
            if sites.len()==members.len(){selected=Some((view,sites));break;}
        }
        let Some((view,sites))=selected else{result[index]=omitted(r,"native_group_no_common_visible_mouths");continue};
        let (point,normal,_)=sites[0];
        let placed=layout.place(point,Some(normal),&callout);
        if geom::dot(placed.normal,view.camera().0)<1.-1e-8{continue;}
        let (toward,up)=view.camera();
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("计数孔径投影相机无效")?;
        let polylines=placed.lines.iter().filter(|line|line.len()>=2)
            .map(|line|line.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        let sites=members.iter().zip(sites).zip(&axes).map(|(((feature,_),(point,_,face)),axis)|
            serde_json::json!({"feature":feature,"site_face_topology_id":brep.faces[face].id.0,"site_mm":point,
                "axis_point_mm":axis.point,"axis_direction":axis.direction,"axis_radius_mm":axis.radius})).collect::<Vec<_>>();
        result[index]=serde_json::json!({"requirement_id":r.id,"status":if bolt_circle{"native_bolt_circle_placed"}else{"native_group_diameter_placed"},"view":view.label(),
            "nominal":r.nominal,"role":if bolt_circle{"bolt_circle.diameter"}else{"bore.diameter"},"count":r.count,"text":callout.notation(),
            "face_topology_ids":all_ids,"member_sites":sites,"polylines_mm":polylines});
        if bolt_circle{
            result[index]["pattern_id"]=bolt["pattern_id"].clone();
            result[index]["pattern_record_id"]=bolt["record_id"].clone();
            result[index]["centre_source_mm"]=bolt["centre_source_mm"].clone();
        }
    }
    Ok(())
}

/// Original countersink quantities are tied to the actual circular major
/// rim of the one verified native cone. Do not search other faces, fit a
/// circle, or infer a countersink from its angle. Multi-seat/split rims stay
/// unplaced until the native engine exposes a disambiguated seat anchor.
fn place_countersink_quantities(
    brep:&BRepTopology,part:&Part,required:&[Required],links:&[serde_json::Value],
    layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],
)->Result<(),String>{
    use quiddity::dimensioning::SizeKind;
    use quiddity::kernel::{geom::{Curve,Surface},rays::RayCaster};
    let mut caster=None;
    for (index,r) in required.iter().enumerate(){
        let Kind::Size{role,kind,..}=&r.kind else{continue};
        let semantic=match (role.as_str(),kind){
            ("countersink.diameter",SizeKind::Diameter)=>"major_rim_diameter_mm",
            ("countersink.angle",SizeKind::Angle)=>"included_cone_angle_deg",
            _=>continue,
        };
        if r.count!=1||r.pattern.is_some()||!matches!(&r.tolerance,Tolerance::Untoleranced)||!r.nominal.is_finite()||r.nominal<=0.{continue;}
        let binding=&links[index]["native_cone_binding"];
        if binding["quantity"].as_str()!=Some(semantic){continue;}
        let native=&binding["native_payload"];
        let Some(major)=native["major_diameter"].as_f64().filter(|v|v.is_finite()&&*v>0.)else{continue};
        let Some(angle)=native["included_angle"].as_f64().filter(|v|v.is_finite()&&*v>0.)else{continue};
        let nominal=if *kind==SizeKind::Diameter{major}else{angle};
        if (nominal-r.nominal).abs()>1e-7_f64.max(nominal.abs()*1e-9){continue;}
        let Ok(faces)=serde_json::from_value::<Vec<usize>>(native["faces"].clone())else{continue};
        let [face]=faces.as_slice()else{result[index]=omitted(r,"native_countersink_seat_not_unique");continue};
        let face=*face;
        let Some(source)=brep.faces.get(face)else{continue};
        let Some(native_face)=part.faces.get(face)else{continue};
        let Surface::Cone{semi_angle,..}=&native_face.surface else{continue};
        // Native countersink records round diameters/positions to 4 dp
        // and full cone angle to 2 dp. Only check original rounding bounds.
        if !semi_angle.is_finite()||(2.*semi_angle.abs().to_degrees()-angle).abs()>0.0050001{continue;}
        let Ok(location)=serde_json::from_value::<[f64;3]>(native["location"].clone())else{continue};
        let Ok(axis)=serde_json::from_value::<[f64;3]>(native["axis"].clone())else{continue};
        if location.iter().chain(axis.iter()).any(|v|!v.is_finite()){continue;}
        let Some(out)=geom::unit(geom::scale(axis,-1.))else{continue};
        let expected=serde_json::from_value::<Vec<u64>>(binding["binding"]["face_topology_ids"].clone()).ok();
        if expected.as_deref()!=Some(&[source.id.0]){continue;}
        let mut rims=Vec::new();
        for edge in part.face_edges(face){
            let Some(e)=part.edges.get(edge)else{continue};
            let Curve::Circle{frame,radius}=&e.curve else{continue};
            if !radius.is_finite()||(*radius*2.-major).abs()>0.0000501||
                geom::norm(geom::sub(frame.origin,location))>0.0001||
                geom::dot(frame.z,out).abs()<1.-1e-8{continue;}
            rims.push((edge,*radius,frame.origin));
        }
        rims.sort_by_key(|e|e.0);rims.dedup_by_key(|e|e.0);
        let [(edge,radius,centre)]=rims.as_slice()else{result[index]=omitted(r,"native_countersink_major_rim_not_unique");continue};
        let Some(edge_source)=brep.edges.get(*edge)else{continue};
        let point=part.edges[*edge].midpoint();
        if point.iter().any(|v|!v.is_finite()){continue;}
        let Some(rows)=binding["binding"]["projection_candidates"].as_array()else{continue};
        let ray=caster.get_or_insert_with(||RayCaster::for_faces(part,(0..part.faces.len()).collect()));
        let mut selected=None;
        for view in ProjectionView::ORTHOGRAPHIC{
            if geom::dot(out,view.camera().0)<1.-1e-8{continue;}
            let (toward,up)=view.camera();
            let Some(camera)=quiddity::kernel::hlr::View::new(toward,up)else{continue};
            let centre2=camera.map(*centre);
            let tol=1e-7_f64.max(radius.abs()*1e-9);
            let edge_rows=rows.iter().filter(|row|row["source_kind"]=="edge"&&row["topology_id"].as_u64()==Some(edge_source.id.0)&&row["view"].as_str()==Some(view.label())).collect::<Vec<_>>();
            if edge_rows.is_empty()||edge_rows.iter().any(|row|{
                let exact=&row["exact"];
                row["hidden"]!=false||exact["type"]!="conic"||
                    !serde_json::from_value::<[f64;2]>(exact["radii"].clone()).ok().is_some_and(|r|r.iter().all(|x|(*x-*radius).abs()<=tol))||
                    !serde_json::from_value::<[f64;2]>(exact["centre"].clone()).ok().is_some_and(|c|(c[0]-centre2[0]).hypot(c[1]-centre2[1])<=tol)
            }){continue;}
            if ray.any_hit(point,toward,tol,part.bounds().diagonal().max(1.)*2.)!=Some(false){continue;}
            selected=Some((view,camera));break;
        }
        let Some((view,camera))=selected else{result[index]=omitted(r,"native_countersink_major_rim_not_visible");continue};
        let mut model=pmi::PartPmi::default();
        model.features.push(pmi::Feature::Items(vec![pmi::Anchor::Face(pmi::FaceIndex(face))]));
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|pmi::FeatureId(0)),pmi::DimTolerance::None);
        let value=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版沉头孔尺寸转换失败：{e:?}"))?;
        dimension.nominal=Some(if *kind==SizeKind::Diameter{pmi::Value::length(value,pmi::LengthUnit::Millimetre)}
            else{pmi::Value::angle(value,pmi::AngleUnit::Degree)});
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        // Native notation and stroke generation. The explicit qualifier is
        // only a display label: included angle is not the plane chamfer angle.
        let value=presentation::dimension_text(&dimension);
        let callout=presentation::label(&if *kind==SizeKind::Diameter{format!("CSK {value}")}else{format!("CSK {value} INCLUDED")});
        let placed=layout.place(point,Some(view.camera().0),&callout);
        if geom::dot(placed.normal,view.camera().0)<1.-1e-8{continue;}
        let polylines=placed.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_countersink_placed","view":view.label(),
            "nominal":r.nominal,"role":role,"quantity":semantic,"record_id":binding["record_id"],
            "text":callout.notation(),"face_topology_ids":[source.id.0],"rim_edge_topology_id":edge_source.id.0,
            "site_mm":point,"polylines_mm":polylines});
    }
    Ok(())
}

#[cfg(test)]
mod tests{
    use super::*;
    use cad_ir::topology::TopologyId;
    use crate::machining::legacy_quiddity::{BRepProjectedCurve,ProjectionCurveClass,ProjectionCurveId,ProjectionSource};
    #[test]
    fn section_certificate_only_uses_visible_native_sharp_face_origins(){
        let view=ProjectionView::Front;
        let curve=|source,class,visible|BRepProjectedCurve{
            id:ProjectionCurveId{view,source,segment_index:0},source,segment_index:0,
            visible,class,points:vec![[0.,0.],[1.,0.]],exact:None,
        };
        let curves=[
            curve(ProjectionSource::Face(TopologyId(1)),ProjectionCurveClass::Sharp,true),
            curve(ProjectionSource::Face(TopologyId(2)),ProjectionCurveClass::Outline,true),
            curve(ProjectionSource::Face(TopologyId(3)),ProjectionCurveClass::Sharp,false),
            curve(ProjectionSource::Edge(TopologyId(4)),ProjectionCurveClass::Sharp,true),
        ];
        let section=SectionContext{view,origin:[0.,2.,0.],normal:[0.,1.,0.],curves:&curves};
        assert!(section.valid());
        assert_eq!(section.cut_face_ids(),std::collections::BTreeSet::from([1]));
        assert!(section.on_plane([1.,2.,3.],1e-7));
        assert!(!section.on_plane([1.,2.1,3.],1e-7));
    }
}
