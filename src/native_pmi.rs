//! Original Haecceity PMI witness/ladder adapter. No sizing or layout rules.
use cad_ir::topology::BRepTopology;
use std::borrow::Cow;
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

pub(crate) fn is_placed(row:&serde_json::Value)->bool {
    matches!(row["status"].as_str(),Some("native_linear_placed"|"native_tangent_location_placed"|"native_diameter_placed"|"native_depth_placed"|"native_anchored_depth_placed"|"native_group_diameter_placed"|"native_group_depth_placed"|"native_group_depth_callout_placed"|"native_group_cone_placed"|"native_pattern_centre_placed"|"native_axis_location_placed"|"native_countersink_placed"|"native_mouth_chamfer_placed"|"native_pattern_pitch_placed"|"native_bolt_circle_placed"))
}

/// Lower an original counted requirement to its own member anchors for
/// geometric verification. The published requirement and count stay intact.
pub(crate) fn counted_size_members<'a>(input:&'a Input,r:&Required)->Option<Vec<(&'a quiddity::dimensioning::Hole,Required)>>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind,..}=&r.kind else{return None};
    if r.count<2||r.pattern.is_some()||r.covers.len()!=r.count||!r.nominal.is_finite()||r.nominal<=0.{return None;}
    let ids=r.covers.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>();
    if ids.len()!=r.count{return None;}
    let mut patterns=input.patterns.iter().filter(|p|p.id()==*feature);
    if let Some(pattern)=patterns.next(){
        if patterns.next().is_some()||pattern.members.len()!=ids.len()||pattern.members.iter().map(String::as_str).collect::<std::collections::BTreeSet<_>>()!=ids{return None;}
    }else if !feature.starts_with("multiple["){return None;}
    let mut members=Vec::with_capacity(ids.len());
    // Quiddity associates Required::start with its first member. Keep the
    // original covers order when binding that member and the remaining holes.
    for id in &r.covers{
        let mut holes=input.holes.iter().filter(|h|h.support.feature==*id);
        let hole=holes.next()?;
        if holes.next().is_some()||(input.is_threaded(hole)&&role=="bore.diameter"){return None;}
        let (nominal,start)=match (role.as_str(),kind){
            ("bore.diameter",SizeKind::Diameter)=>(hole.diameter,&[][..]),
            ("bore.depth",SizeKind::Length)=>{let (n,start,_)=input.bore_depth(hole)?;(n,start)},
            _=>{
                let mut details=hole.details.iter().filter(|s|s.role==*role&&s.kind==*kind);
                let detail=details.next()?;
                if details.next().is_some(){return None;}
                (detail.nominal,detail.start.as_slice())
            }
        };
        if !nominal.is_finite()||(nominal-r.nominal).abs()>1e-7_f64.max(r.nominal.abs()*1e-9){return None;}
        if members.is_empty()&&r.start.as_slice()!=start{return None;}
        let mut member=r.clone();
        let Kind::Size{feature,..}=&mut member.kind else{return None;};
        *feature=id.clone();
        member.count=1;
        member.covers=vec![id.clone()];
        member.start=start.to_vec();
        members.push((hole,member));
    }
    Some(members)
}

/// Exact identity of the original planner's physical hole size. This is
/// only a role-to-payload binding: do not discover cylinders from geometry.
pub(crate) struct HoleSizeBinding<'a>{
    pub(crate) hole:&'a quiddity::dimensioning::Hole,
    pub(crate) stage:Cow<'a,[usize]>,
    pub(crate) start:&'a [usize],
    pub(crate) ends:&'a [quiddity::dimensioning::DepthEnd],
    pub(crate) nominal:f64,
}

/// Same published measurement grid as Quiddity `policy::round_measurement`:
/// ties-to-even with a snap band for decimal half-way points within the
/// kernel's coordinate floor (1e-6).
fn round_measurement(value: f64, digits: usize) -> f64 {
    const COORD_FLOOR: f64 = 1e-6;
    let factor = 10f64.powi(digits as i32);
    let scaled = value * factor;
    let half = scaled.floor() + 0.5;
    let stable = if (scaled - half).abs() <= COORD_FLOOR * factor { half } else { scaled };
    let rounded = stable.round_ties_even() / factor;
    if rounded == 0.0 { 0.0 } else { rounded }
}

/// Same published diameter comparison as Quiddity `Depths::at_diameter`.
/// Original hole readings are rounded to 0.01 mm.
pub(crate) fn hole_diameter_agrees(measured:f64,nominal:f64)->bool{
    measured.is_finite()&&nominal.is_finite()&&measured>0.&&nominal>0.&&
        ((measured-nominal).abs()<=1e-4*nominal||round_measurement(measured,2)==round_measurement(nominal,2))
}

/// Quiddity `Depths::ends` binds each anchor to the real plane or rim within
/// 0.0051 mm of its published station. Preserve that contract while still
/// verifying the measured distance against the actual two anchor stations.
pub(crate) fn depth_nominal_agrees(measured:f64,nominal:f64)->bool{
    measured.is_finite()&&nominal.is_finite()&&measured>0.&&nominal>0.&&(measured-nominal).abs()<=0.0102001
}

/// Restore the original bore-face selector for through holes, where the
/// planner intentionally leaves the *depth* stage empty. Only recognised
/// carrier faces enter the original diameter comparison.
pub(crate) fn bore_stage<'a>(part:&Part,hole:&'a quiddity::dimensioning::Hole)->Option<Cow<'a,[usize]>>{
    if !hole.stage.is_empty(){return Some(Cow::Borrowed(&hole.stage));}
    let faces=if hole.carriers.is_empty(){hole.support.faces.as_slice()}else{hole.carriers.as_slice()};
    let stage=faces.iter().copied().filter(|&face|quiddity::kernel::measure::axis(part,face).is_some_and(|a|hole_diameter_agrees(a.radius*2.,hole.diameter))).collect::<Vec<_>>();
    (!stage.is_empty()).then_some(Cow::Owned(stage))
}

pub(crate) fn hole_size_binding<'a>(part:&Part,input:&'a Input,r:&Required)->Option<HoleSizeBinding<'a>>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind,..}=&r.kind else{return None};
    if r.count!=1||r.pattern.is_some()||r.covers.iter().any(|id|id!=feature){return None;}
    let mut holes=input.holes.iter().filter(|h|&h.support.feature==feature);
    let hole=holes.next()?;
    // The original planner has a distinct drilling-depth contract for
    // threaded bores. An explicit depth or step is still geometric; a
    // thread's bore diameter alone is not its manufacturing designation.
    if holes.next().is_some()||(input.is_threaded(hole)&&role=="bore.diameter"){return None;}
    let (stage,start,ends,nominal)=match (role.as_str(),kind){
        ("bore.diameter",SizeKind::Diameter)=>{
            let stage=bore_stage(part,hole)?;
            (stage,&[][..],&[][..],hole.diameter)
        },
        ("bore.depth",SizeKind::Length)=>{
            use quiddity::features::holes::Bottom;
            if matches!(hole.bottom,Bottom::Unknown|Bottom::Through){return None;}
            let (nominal,start,ends)=input.bore_depth(hole)?;
            (Cow::Borrowed(hole.stage.as_slice()),start,ends,nominal)
        },
        _=>{
            let mut details=hole.details.iter().filter(|s|&s.role==role&&s.kind==*kind);
            let detail=details.next()?;
            if details.next().is_some(){return None;}
            (Cow::Borrowed(detail.stage.as_slice()),detail.start.as_slice(),detail.ends.as_slice(),detail.nominal)
        }
    };
    let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
    if stage.is_empty()||!nominal.is_finite()||!r.nominal.is_finite()||
        (nominal-r.nominal).abs()>tol{return None;}
    if stage.iter().any(|f|!hole.support.faces.contains(f))||
        stage.iter().copied().collect::<std::collections::BTreeSet<_>>().len()!=stage.len(){return None;}
    Some(HoleSizeBinding{hole,stage,start,ends,nominal})
}

/// Native counted cylindrical size requirement members. No spacing, equality grouping or
/// drilling-count algorithm is reproduced here; the planner owns all three.
pub(crate) fn grouped_diameter_members<'a>(part:&Part,input:&'a Input,r:&Required)->Option<Vec<(&'a str,Cow<'a,[usize]>)>>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind:SizeKind::Diameter,..}=&r.kind else{return None};
    let bolt_circle=role=="bolt_circle.diameter";
    if !r.nominal.is_finite()||r.nominal<=0.{return None;}
    if bolt_circle{
        if r.count!=1||!matches!(&r.pattern,Some(quiddity::dimensioning::PatternRole::Centre))||r.covers.len()<3{return None;}
    }else if role=="countersink.diameter"||r.count<2||r.pattern.is_some()||r.count!=r.covers.len(){return None;}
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
        if holes.next().is_some()||(input.is_threaded(h)&&(role=="bore.diameter"||bolt_circle)){return None;}
        let (stage,nominal)=if bolt_circle||role=="bore.diameter"{(bore_stage(part,h)?,h.diameter)}else{
            let mut details=h.details.iter().filter(|s|&s.role==role&&s.kind==SizeKind::Diameter);
            let detail=details.next()?;
            if details.next().is_some(){return None;}
            (Cow::Borrowed(detail.stage.as_slice()),detail.nominal)
        };
        if !nominal.is_finite()||(!bolt_circle&&(nominal-r.nominal).abs()>tol)||stage.is_empty()||
            stage.iter().any(|f|!h.support.faces.contains(f)||!all_faces.insert(*f)){return None;}
        members.push((h.support.feature.as_str(),stage));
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
    if a==b||!binding.start.contains(a)||!from.station.is_finite()||!to.station.is_finite()||
        !depth_nominal_agrees((to.station-from.station).abs(),binding.nominal){return None;}
    Some([*a,*b])
}

/// Lower verified native supports into PMI, preserving the planner's nominal.
/// Haecceity owns the witnesses and every drawn stroke.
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
            from.tangent.is_some()||to.tangent.is_some()||from.faces.is_empty()||to.faces.is_empty()||
            from.feature==to.feature||from.faces.iter().any(|f|to.faces.contains(f)){continue;}
        let grouped=from.faces.len()>1||to.faces.len()>1;
        if grouped&&(axis_location||pattern_pitch){continue;}
        if from.faces.iter().chain(&to.faces).any(|&i|i>=part.faces.len()||i>=brep.faces.len()){
            return Err("PMI 引用面索引越界".into());
        }
        let origin=input.frame.to_world([0.;3]);
        let dir=geom::sub(input.frame.to_world(*direction),origin);
        use quiddity::kernel::measure;
        if axis_location||pattern_pitch||grouped{
            // The original kernel also measures complete coplanar face groups.
            // Preserve all their constituent faces for the native PMI witness search.
            let Ok(measured)=measure::between(part,&from.faces,&to.faces)else{continue};
            let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
            let target=if axis_location||pattern_pitch{measure::Target::Axis}else{measure::Target::Plane};
            if measured.target!=target||!measured.distance.is_finite()||
                (measured.distance-r.nominal).abs()>tol||!measure::parallel(measured.direction,dir){continue;}
        }else if !from.faces.iter().chain(&to.faces).all(|&i|measure::plane(part,i).is_some()){continue;}
        let tolerance=match &r.tolerance{
            Tolerance::Untoleranced=>pmi::DimTolerance::None,
            Tolerance::Basic if !pattern_pitch=>pmi::DimTolerance::Basic,
            _=>continue,
        };
        let decimal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版 PMI 数字转换失败：{e:?}"))?;
        let ia=pmi::FeatureId(model.features.len());
        model.features.push(pmi::Feature::Items(from.faces.iter().map(|&face|pmi::Anchor::Face(pmi::FaceIndex(face))).collect()));
        let ib=pmi::FeatureId(model.features.len());
        model.features.push(pmi::Feature::Items(to.faces.iter().map(|&face|pmi::Anchor::Face(pmi::FaceIndex(face))).collect()));
        // Required::dimension_kind is the native planner's lowering contract.
        let kind=r.dimension_kind(|id|if id==from.feature.as_str(){ia}else{ib});
        let mut dimension=pmi::Dimension::new(kind,tolerance);
        dimension.nominal=Some(pmi::Value::length(decimal,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        candidates.push((index,[from.faces.clone(),to.faces.clone()],dir,[input.frame.to_world(from.at),input.frame.to_world(to.at)],false,axis_location,pattern_pitch));
        model.dimensions.push(dimension);
    }
    // A native size feature owns its two actual plane anchors, never a
    // cylinder extent. Use the same native measurement/ladder as locations.
    for (index,r) in required.iter().enumerate(){
        let Some(binding)=hole_size_binding(part,input,r)else{continue};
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
        candidates.push((index,faces.map(|f|vec![f]),dir,stations,true,false,false));
        model.dimensions.push(dimension);
    }
    let measured=if candidates.is_empty(){Vec::new()}else{presentation::linear::measurements_for_part(part,&model)};
    if measured.len()!=candidates.len(){return Err("原版 PMI 测量返回数量不一致".into());}
    let mut order=(0..candidates.len()).collect::<Vec<_>>();
    // The original ladder expects shortest dimensions first.
    order.sort_by(|&a,&b|required[candidates[a].0].nominal.total_cmp(&required[candidates[b].0].nominal));
    let mut ladder=presentation::linear::Ladder::new(part.bounds());
    let mut layout=presentation::placement::Layout::new(part.bounds());
    let mut support_ray=None;
    for i in order{
        let (index,ref supports,direction,stations,is_depth,axis_location,pattern_pitch)=candidates[i];
        let r=&required[index];
        let Some(m)=&measured[i]else{result[index]=omitted(r,"native_measurement_unavailable");continue};
        // Cross-check against the independently published planner direction,
        // both support stations, and nominal. Never replace a native value.
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        let station_span=geom::dot(geom::sub(stations[1],stations[0]),direction).abs();
        let nominal_ok=if is_depth{depth_nominal_agrees(station_span,r.nominal)&&(m.length()-station_span).abs()<=tol}else{(m.length()-r.nominal).abs()<=tol};
        let direct=[0,1].iter().all(|&j|geom::dot(geom::sub(m.feet[j],stations[j]),direction).abs()<=tol);
        let reverse=is_depth&&[0,1].iter().all(|&j|geom::dot(geom::sub(m.feet[j],stations[1-j]),direction).abs()<=tol);
        if direction.iter().chain(m.direction.iter()).any(|v|!v.is_finite())||
            !m.length().is_finite()||!nominal_ok||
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
        let mut faces=[supports[0][0],supports[1][0]];
        let grouped=supports.iter().any(|group|group.len()>1);
        if grouped{
            // Haecceity returns the original measured feet, not face indices.
            // Ask its trim-aware ray caster which constituent owns each foot.
            let ray=support_ray.get_or_insert_with(||quiddity::kernel::rays::RayCaster::for_faces(part,(0..part.faces.len()).collect()));
            let span=part.bounds().diagonal().max(1.)*2.;
            let mut resolved=true;
            for side in 0..2{
                let origin=geom::sub(m.feet[side],geom::scale(direction,span));
                let hits=ray.hits_on(&supports[side],origin,direction,2.*span);
                let mut owning=hits.into_iter().flatten().filter(|hit|(hit.t-span).abs()<=tol)
                    .map(|hit|hit.face).collect::<Vec<_>>();
                owning.sort_unstable();owning.dedup();
                if owning.len()!=1{resolved=false;break;}
                faces[side]=owning[0];
            }
            if !resolved{result[index]=omitted(r,"native_group_witness_face_unresolved");continue;}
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
        // The original ladder is stateful. Reserve a rung only after the
        // current placement passes the view and witness checks below.
        let mut trial_ladder=ladder.clone();
        let placed=trial_ladder.draw(m,&callout);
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
        if grouped{
            let link=&links[index]["links"];
            // The actual witness faces must belong to their native supports;
            // the projection still needs visible evidence on both groups.
            if !["from","to"].into_iter().enumerate().all(|(side,key)|{
                let face=faces[side];
                let id=brep.faces[face].id.0;
                let edges=part.face_edges(face).into_iter().filter_map(|edge|brep.edges.get(edge).map(|e|e.id.0)).collect::<std::collections::BTreeSet<_>>();
                link[key]["face_topology_ids"].as_array().is_some_and(|ids|ids.iter().any(|v|v.as_u64()==Some(id)))&&
                    link[key]["projection_candidates"].as_array().is_some_and(|rows|rows.iter().any(|row|{
                        row["hidden"]==false&&row["view"].as_str()==Some(view.label())&&
                            row["topology_id"].as_u64().is_some_and(|source| (row["source_kind"]=="face"&&source==id)||(row["source_kind"]=="edge"&&edges.contains(&source)))
                    }))
            }){result[index]=omitted(r,"native_group_witness_face_unbound");continue;}
        }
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
        ladder=trial_ladder;
        layout.reserve(&placed.placed.lines);
        result[index]=serde_json::json!({
            "requirement_id":r.id,"status":if is_depth{"native_depth_placed"}else if pattern_pitch{"native_pattern_pitch_placed"}else if axis_location{"native_axis_location_placed"}else{"native_linear_placed"},"view":view.label(),
            "nominal":r.nominal,"text":if pattern_pitch{callout.notation()}else{presentation::dimension_text(&model.dimensions[i])},
            "face_topology_ids":faces.map(|f|brep.faces[f].id.0),
            "witness_face_topology_ids":if reverse&&!direct{[brep.faces[faces[1]].id.0,brep.faces[faces[0]].id.0]}else{faces.map(|f|brep.faces[f].id.0)},
            "witnesses_mm":m.feet,"native_measured_mm":m.length(),"dimension_ends_mm":placed.dimension,
            "annotation_normal":placed.placed.normal,"polylines_mm":polylines,
        });
        if grouped{
            result[index]["support_face_topology_ids"]=serde_json::json!(supports.each_ref().map(|group|group.iter().map(|&f|brep.faces[f].id.0).collect::<Vec<_>>()));
        }
        if axis_location&&!links[index]["native_axis_location_binding"]["first_member"].is_null(){
            result[index]["first_member"]=links[index]["native_axis_location_binding"]["first_member"].clone();
        }
        if pattern_pitch{
            result[index]["pattern_id"]=links[index]["native_pitch_binding"]["pattern_id"].clone();
            result[index]["pattern_record_id"]=links[index]["native_pitch_binding"]["pattern_record_id"].clone();
            result[index]["intervals"]=links[index]["native_pitch_binding"]["intervals"].clone();
        }
        if is_depth{
            let binding=hole_size_binding(part,input,r).ok_or("原版深度绑定丢失")?;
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
    place_anchored_depths(brep,part,input,required,links,section,&mut ladder,&mut layout,&mut result,None,None,false)?;
    place_counted_quantities(brep,part,input,required,links,section,&mut ladder,&mut layout,&mut result)?;
    if section.is_none(){
        place_bore_diameters(brep,part,input,required,links,&mut layout,&mut result)?;
        place_grouped_diameters(brep,part,input,required,links,&mut layout,&mut result)?;
        place_cone_quantities(brep,part,required,links,&mut layout,&mut result)?;
        place_pattern_centres(brep,part,input,required,links,&mut ladder,&mut layout,&mut result)?;
        place_tangent_locations(brep,part,input,required,links,&mut ladder,&mut layout,&mut result)?;
    }
    let references=if section.is_none(){crate::native_feature_notes::place(brep,part,reference_bindings,&mut layout)?}else{Vec::new()};
    Ok((result,references))
}

/// In-session PMI edge table in Haecceity's `measurements_for_part` order.
/// STEP entities are enumerated in source face-loop order, including reversed faces.
fn semantic_edge_indices(part:&Part)->std::collections::BTreeMap<usize,usize>{
    let mut entities=std::collections::BTreeSet::new();
    let mut indices=std::collections::BTreeMap::new();
    for face in &part.faces{
        for boundary in &face.loops{
            let mut edges=boundary.edges.iter().map(|&(edge,_)|edge).collect::<Vec<_>>();
            if face.reversed{edges.reverse();}
            for edge in edges{
                if let Some(source)=part.edge_source(edge){
                    let next=entities.len();
                    if entities.insert(source.entity){indices.insert(edge,next);}
                }
            }
        }
    }
    indices
}

fn point_anchor(model:&mut pmi::PartPmi,point:[f64;3])->Result<pmi::Anchor,String>{
    let coords=point.iter().map(|v|pmi::Decimal::parse(&v.to_string()).map(pmi::GeometryValue::Real)).collect::<Result<Vec<_>,_>>().map_err(|e|format!("原版 PMI 点转换失败：{e:?}"))?;
    let mut item=pmi::GeometryItem::default();
    item.leaves.push(("cartesian_point".into(),vec![pmi::GeometryValue::Text(String::new()),pmi::GeometryValue::List(coords)]));
    let mut geometry=pmi::Geometry::new(item);
    geometry.length_unit=Some(pmi::LengthUnit::Millimetre);
    let id=pmi::GeometryId(model.geometry.len());
    model.geometry.push(geometry);
    Ok(pmi::Anchor::Geometry(id))
}

/// Map the planner's explicit depth anchors to original Haecceity PMI input.
/// No new depth, rim or axis is discovered; the native measurement and ladder
/// still generate the actual witnesses and strokes.
fn place_anchored_depths(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    section:Option<&SectionContext<'_>>,ladder:&mut presentation::linear::Ladder,
    layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],override_callout:Option<&presentation::Callout>,expected_view:Option<ProjectionView>,retain_measurement:bool,
)->Result<(),String>{
    use quiddity::dimensioning::{Anchor,SizeKind};
    use quiddity::kernel::{measure,geom::Curve};
    let edges=semantic_edge_indices(part);
    let edge_faces=part.edge_faces();
    let mut order=(0..required.len()).collect::<Vec<_>>();
    order.sort_by(|&a,&b|required[a].nominal.total_cmp(&required[b].nominal));
    for index in order{
        let r=&required[index];
        if is_placed(&result[index]){continue;}
        let Kind::Size{role,kind:SizeKind::Length,..}=&r.kind else{continue};
        let Some(binding)=hole_size_binding(part,input,r)else{continue};
        if binding.ends.len()!=2||r.start.as_slice()!=binding.start{continue;}
        let link=&links[index];
        let record=&link["native_stage_binding"]["record_id"];
        if record.as_str().is_none_or(str::is_empty){continue;}
        let Some(ends)=link["native_explicit_depth_ends"].as_array().filter(|a|a.len()==2)else{continue};
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        let Some(axis)=measure::axis(part,binding.stage[0])else{continue};
        let direction=geom::sub(input.frame.to_world(binding.hole.direction),input.frame.to_world([0.;3]));
        if !measure::parallel(direction,axis.direction)||!binding.stage.iter().all(|&f|measure::axis(part,f).is_some_and(|a|measure::same_axis(&axis,&a)))||
            !depth_nominal_agrees((binding.ends[1].station-binding.ends[0].station).abs(),r.nominal){continue;}
        let stations=[binding.ends[0].station,binding.ends[1].station].map(|s|input.frame.to_world(binding.hole.direction.map(|v|v*s)));
        if stations.iter().flatten().any(|v|!v.is_finite()){continue;}
        let tolerance=match &r.tolerance{Tolerance::Untoleranced=>pmi::DimTolerance::None,Tolerance::Basic=>pmi::DimTolerance::Basic,_=>continue};
        let mut model=pmi::PartPmi::default();
        let mut anchors=Vec::new();
        let mut valid=true;
        for (side,end) in binding.ends.iter().enumerate(){
            let on_station=|p:[f64;3]|geom::dot(geom::sub(p,stations[side]),direction).abs()<=tol;
            let on_axis=|p:[f64;3]|geom::norm(geom::cross(geom::sub(p,axis.point),axis.direction))<=tol;
            match &end.anchor{
                Anchor::Faces(faces)=>{
                    if faces.is_empty()||!faces.iter().all(|&f|measure::plane(part,f).is_some_and(|p|measure::parallel(p.normal,direction)&&on_station(p.point))){valid=false;break;}
                    anchors.extend(faces.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))));
                },
                Anchor::Edges(indices)=>{
                    if indices.is_empty(){valid=false;break;}
                    for &edge in indices{
                        let Some(&semantic)=edges.get(&edge)else{valid=false;break;};
                        if !edge_faces.get(edge).is_some_and(|faces|faces.iter().any(|f|binding.stage.contains(f))){valid=false;break;}
                        let Some(e)=part.edges.get(edge)else{valid=false;break;};
                        let Curve::Circle{frame,..}=&e.curve else{valid=false;break;};
                        if !on_station(frame.origin)||!on_axis(frame.origin)||!measure::parallel(frame.z,direction){valid=false;break;}
                        anchors.push(pmi::Anchor::Edge(pmi::EdgeIndex(semantic)));
                    }
                },
                Anchor::AxisPoint{point,faces}=>{
                    let point=input.frame.to_world(*point);
                    if faces.is_empty()||!faces.iter().all(|&f|binding.stage.contains(&f))||!on_station(point)||!on_axis(point)||point.iter().any(|v|!v.is_finite()){valid=false;break;}
                    anchors.push(point_anchor(&mut model,point)?);
                },
                _=>{valid=false;break;}
            }
            if !valid{break;}
        }
        if !valid||anchors.len()<2{result[index]=omitted(r,"native_explicit_depth_anchor_unverified");continue;}
        model.features.push(pmi::Feature::Items(anchors));
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|pmi::FeatureId(0)),tolerance);
        let value=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版深度数值转换失败：{e:?}"))?;
        dimension.nominal=Some(pmi::Value::length(value,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        model.dimensions.push(dimension);
        let measured=presentation::linear::measurements_for_part(part,&model);
        let [Some(m)]=measured.as_slice()else{result[index]=omitted(r,"native_explicit_depth_measurement_unavailable");continue;};
        let direct=[0,1].iter().all(|&i|geom::dot(geom::sub(m.feet[i],stations[i]),direction).abs()<=tol);
        let reverse=[0,1].iter().all(|&i|geom::dot(geom::sub(m.feet[i],stations[1-i]),direction).abs()<=tol);
        let station_span=geom::dot(geom::sub(stations[1],stations[0]),direction).abs();
        if !(direct||reverse)||!measure::parallel(m.direction,direction)||!m.length().is_finite()||(m.length()-station_span).abs()>tol||m.feet.iter().flatten().any(|v|!v.is_finite()){continue;}
        if retain_measurement{
            let stage_face_ids=binding.stage.iter().map(|&f|brep.faces[f].id.0).collect::<Vec<_>>();
            result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_depth_measurement","role":role,"nominal":r.nominal,"record_id":record,"face_topology_ids":stage_face_ids,"stage_face_topology_ids":stage_face_ids,
                "native_explicit_depth_ends":ends,"witnesses_mm":m.feet,"native_measured_mm":m.length(),"axis_point_mm":axis.point,"axis_direction":axis.direction,"axis_radius_mm":axis.radius});
        }
        let default_callout=presentation::dimension(&model.dimensions[0]);
        let callout=override_callout.unwrap_or(&default_callout);
        let mut trial=ladder.clone();
        let placed=trial.draw(m,callout);
        let Some(view)=ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|{
            expected_view.is_none_or(|v|v==view)&&geom::dot(placed.placed.normal,view.camera().0)>1.-1e-8&&ends.iter().all(|end|{
                let anchor=&end["anchor"];
                let candidates=if anchor["kind"]=="edges"{&anchor["projection_candidates"]}else{&anchor["binding"]["projection_candidates"]};
                candidates.as_array().is_some_and(|rows|rows.iter().any(|row|row["hidden"]==false&&row["view"].as_str()==Some(view.label())&&(anchor["kind"]!="edges"||!row["exact"].is_null())))
            })
        })else{if !retain_measurement{result[index]=omitted(r,"native_explicit_depth_view_not_visible");}continue;};
        if let Some(sec)=section{
            let cut=sec.cut_face_ids();
            if view!=sec.view||!sec.on_plane(axis.point,tol)||!m.feet.iter().all(|&p|sec.on_plane(p,tol))||
                !binding.stage.iter().any(|&f|cut.contains(&brep.faces[f].id.0))||
                !ends.iter().all(|end|{
                    let anchor=&end["anchor"];
                    anchor["kind"]!="faces"||anchor["binding"]["face_topology_ids"].as_array().is_some_and(|ids|ids.iter().any(|id|id.as_u64().is_some_and(|id|cut.contains(&id))))
                }){continue;}
        }
        let (toward,up)=view.camera();
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("原版深度投影相机无效")?;
        let polylines=placed.placed.lines.iter().filter(|line|line.len()>=2).map(|line|line.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        *ladder=trial;layout.reserve(&placed.placed.lines);
        let stage_face_ids=binding.stage.iter().map(|&f|brep.faces[f].id.0).collect::<Vec<_>>();
        result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_anchored_depth_placed","view":view.label(),"role":role,"nominal":r.nominal,
            "text":callout.notation(),"record_id":record,"face_topology_ids":stage_face_ids,"stage_face_topology_ids":stage_face_ids,
            "native_explicit_depth_ends":ends,"witnesses_mm":m.feet,"native_measured_mm":m.length(),"axis_point_mm":axis.point,"axis_direction":axis.direction,"axis_radius_mm":axis.radius,
            "dimension_ends_mm":placed.dimension,"section_bound":section.is_some(),"polylines_mm":polylines});
    }
    Ok(())
}

/// Use Haecceity's original Group PMI lowering to generate the repeated
/// notation, instead of independently constructing a feature count string.
fn counted_callout(input:&Input,r:&Required,members:&[(&quiddity::dimensioning::Hole,Required)])->Result<Option<presentation::Callout>,String>{
    use quiddity::dimensioning::SizeKind;
    let Kind::Size{feature,role,kind,..}=&r.kind else{return Ok(None);};
    // The original renderer intentionally omits a count from a basic-size
    // frame. Only publish a counted size when its native notation states it.
    let tolerance=match &r.tolerance{Tolerance::Untoleranced=>pmi::DimTolerance::None,_=>return Ok(None)};
    let mut model=pmi::PartPmi::default();
    let mut ids=std::collections::BTreeMap::new();
    for (hole,_) in members{
        ids.insert(hole.support.feature.as_str(),pmi::FeatureId(model.features.len()));
        model.features.push(pmi::Feature::Items(hole.support.faces.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))).collect()));
    }
    let group_id=pmi::FeatureId(model.features.len());
    let group=if let Some(pattern)=input.patterns.iter().find(|p|p.id()==*feature){pattern.pmi_feature(|id|ids[id])}
        else{pmi::Feature::Group{members:ids.values().copied().collect(),kind:pmi::GroupKind::MultipleElements}};
    model.features.push(group);
    let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|group_id),tolerance);
    let decimal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版计数尺寸数值转换失败：{e:?}"))?;
    dimension.nominal=Some(if *kind==SizeKind::Angle{pmi::Value::angle(decimal,pmi::AngleUnit::Degree)}else{pmi::Value::length(decimal,pmi::LengthUnit::Millimetre)});
    if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
    let callout=presentation::dimension_in(&dimension,&model);
    let value=callout.notation();
    let callout=match role.as_str(){
        "countersink.diameter"=>presentation::label(&format!("CSK {value}")),
        "countersink.angle"=>presentation::label(&format!("CSK {value} INCLUDED")),
        "mouth_chamfer.size"|"far_mouth_chamfer.size"=>presentation::label(&format!("CHAMFER {value} RADIAL")),
        "mouth_chamfer.angle"|"far_mouth_chamfer.angle"=>presentation::label(&format!("CHAMFER {value} TO FACE")),
        _=>callout,
    };
    Ok(Some(callout))
}

/// The original hole-callout grammar can state a known drilling depth at its
/// mouth even when the bottom is hidden. Every member still needs the native
/// depth measurement above and a visible mouth at the actual start station.
fn counted_depth_mouth_callout(
    brep:&BRepTopology,part:&Part,input:&Input,r:&Required,members:&[(&quiddity::dimensioning::Hole,Required)],
    bindings:&[serde_json::Value],mut proofs:Vec<serde_json::Value>,all_faces:std::collections::BTreeSet<u64>,
    counted:&presentation::Callout,layout:&mut presentation::placement::Layout,
)->Result<Option<serde_json::Value>,String>{
    use quiddity::kernel::{measure,rays::RayCaster};
    let Kind::Size{role,..}=&r.kind else{return Ok(None);};
    let notation=counted.notation();
    let Some((count,value))=notation.split_once('×')else{return Ok(None);};
    let label=presentation::label(&format!("{}× ↧ {}",count.trim(),value.trim()));
    let ray=RayCaster::for_faces(part,(0..part.faces.len()).collect());
    let extent=part.bounds().diagonal().max(1.);
    let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
    let mut selected=None;
    for view in ProjectionView::ORTHOGRAPHIC{
        let mut sites=Vec::new();
        for (((hole,member),bound),proof) in members.iter().zip(bindings).zip(&proofs){
            let Some(stage)=hole_size_binding(part,input,member)else{break;};
            let Some(first)=stage.ends.first()else{break;};
            let station=input.frame.to_world(hole.direction.map(|v|v*first.station));
            let direction=geom::sub(input.frame.to_world(hole.direction),input.frame.to_world([0.;3]));
            if bound["native_depth_start_source_mm"]!=serde_json::json!(station){break;}
            let Some(axis)=measure::axis(part,stage.stage[0])else{break;};
            let mut model=pmi::PartPmi::default();
            model.features.push(pmi::Feature::Items(stage.stage.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))).collect()));
            let site=presentation::placement::callout_sites(part,&model,pmi::FeatureId(0)).into_iter().find_map(|(point,_,face,normal)|{
                let normal=normal?;
                if !stage.stage.contains(&face)||point.iter().any(|v|!v.is_finite())||!measure::parallel(normal,axis.direction)||
                    geom::dot(normal,view.camera().0)<1.-1e-8||geom::dot(geom::sub(point,station),direction).abs()>tol||
                    (geom::norm(geom::cross(geom::sub(point,axis.point),axis.direction))-axis.radius).abs()>tol||
                    ray.any_hit(point,normal,tol,extent*2.)!=Some(false){return None;}
                let candidate=serde_json::json!({"record_id":bound["record_id"],"site_face_topology_id":brep.faces[face].id.0,
                    "axis_point_mm":axis.point,"axis_direction":axis.direction,"axis_radius_mm":axis.radius,"binding":bound["native_stage_binding"]});
                if !crate::drawing_sheet::has_visible_native_centre(view,&candidate){return None;}
                Some(serde_json::json!({"feature":hole.support.feature,"site_mm":point,"start_station":first.station,"record_id":proof["record_id"],"centre_candidate":candidate}))
            });
            let Some(site)=site else{break;};
            sites.push(site);
        }
        if sites.len()==members.len(){selected=Some((view,sites));break;}
    }
    let Some((view,sites))=selected else{return Ok(None);};
    let point=serde_json::from_value::<[f64;3]>(sites[0]["site_mm"].clone()).map_err(|e|e.to_string())?;
    let (toward,up)=view.camera();
    let placed=layout.place(point,Some(toward),&label);
    if geom::dot(placed.normal,toward)<1.-1e-8{return Ok(None);}
    let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("原版孔深引线投影相机无效")?;
    let strokes=placed.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
    if strokes.is_empty()||strokes.iter().flatten().flatten().any(|v|!v.is_finite()){return Ok(None);}
    for proof in &mut proofs{
        proof["status"]=serde_json::json!("native_depth_measurement");
        if let Some(object)=proof.as_object_mut(){object.remove("polylines_mm");object.remove("view");}
    }
    Ok(Some(serde_json::json!({"requirement_id":r.id,"status":"native_group_depth_callout_placed","view":view.label(),"role":role,"nominal":r.nominal,
        "count":r.count,"text":label.notation(),"face_topology_ids":all_faces,"members":proofs,"mouth_sites":sites,"section_bound":false,"polylines_mm":strokes})))
}

/// Prove every original counted depth or cone independently through the same
/// member adapter used for individual sizes. Place just the original Group
/// callout on the common view, preserving all member certificates.
fn place_counted_quantities(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    section:Option<&SectionContext<'_>>,ladder:&mut presentation::linear::Ladder,
    layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],
)->Result<(),String>{
    let mut cone_groups=Vec::new();
    let mut order=(0..required.len()).collect::<Vec<_>>();
    order.sort_by(|&a,&b|required[a].nominal.total_cmp(&required[b].nominal));
    for index in order{
        let r=&required[index];
        let Some(bindings)=links[index]["native_counted_members"].as_array().filter(|a|a.len()>=2)else{continue;};
        let Some(members)=counted_size_members(input,r)else{continue;};
        if members.len()!=bindings.len(){continue;}
        let mode=bindings[0]["mode"].as_str().unwrap_or("");
        let depth=mode=="depth";
        if (!depth&&mode!="cone")||(!depth&&section.is_some())||bindings.iter().any(|b|b["mode"].as_str()!=Some(mode)){continue;}
        let Some(callout)=counted_callout(input,r,&members)?else{continue;};
        let mut proofs=Vec::with_capacity(members.len());
        let mut all_faces=std::collections::BTreeSet::new();
        let mut common_view=None;
        let mut common_side=true;
        for ((hole,member),binding) in members.iter().zip(bindings){
            if binding["feature"].as_str()!=Some(hole.support.feature.as_str()){break;}
            let mut scratch_ladder=presentation::linear::Ladder::new(part.bounds());
            let mut scratch_layout=presentation::placement::Layout::new(part.bounds());
            let mut proof=[omitted(member,"native_counted_member_unverified")];
            if depth{
                place_anchored_depths(brep,part,input,std::slice::from_ref(member),std::slice::from_ref(binding),section,&mut scratch_ladder,&mut scratch_layout,&mut proof,None,None,true)?;
            }else{
                place_cone_quantities(brep,part,std::slice::from_ref(member),std::slice::from_ref(binding),&mut scratch_layout,&mut proof)?;
            }
            let [mut proof]=proof;
            if !is_placed(&proof)&&!(depth&&proof["status"]=="native_depth_measurement"){break;}
            let view=ProjectionView::ORTHOGRAPHIC.into_iter().find(|v|proof["view"].as_str()==Some(v.label()));
            if view.is_none()||common_view.is_some_and(|old|Some(old)!=view){common_side=false;}
            if !common_side&&!depth{break;}
            if common_view.is_none(){common_view=view;}
            let Some(faces)=proof["face_topology_ids"].as_array()else{break;};
            let Some(ids)=faces.iter().map(|id|id.as_u64()).collect::<Option<Vec<_>>>()else{break;};
            if ids.is_empty()||ids.iter().any(|&f|!all_faces.insert(f)){break;}
            proof["feature"]=serde_json::json!(hole.support.feature);
            proofs.push(proof);
        }
        if proofs.len()!=members.len(){result[index]=omitted(r,"native_counted_members_no_common_verified_view");continue;}
        if depth&&!common_side{
            if section.is_none(){
                if let Some(row)=counted_depth_mouth_callout(brep,part,input,r,&members,bindings,proofs,all_faces,&callout,layout)?{
                    result[index]=row;
                }else{result[index]=omitted(r,"native_counted_depth_no_common_visible_start_mouth");}
            }else{result[index]=omitted(r,"native_counted_depth_no_common_section_view");}
            continue;
        }
        let Some(view)=common_view else{continue;};
        if !depth{
            let Kind::Size{role,..}=&r.kind else{continue;};
            // Defer the actual leader until both original cone quantities
            // have been verified, so a matching pair can share one callout.
            result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_group_cone_placed","view":view.label(),"role":role,"nominal":r.nominal,
                "count":r.count,"text":callout.notation(),"face_topology_ids":all_faces,"members":proofs,"section_bound":false});
            cone_groups.push((index,view,callout));
            continue;
        }
        let polylines={
            let (_,member)=&members[0];
            let mut representative=[omitted(member,"native_counted_depth_layout_failed")];
            let mut trial=ladder.clone();
            // Use the same native measurement and ladder, this time with the
            // original Group notation, on the actual accumulated ladder.
            place_anchored_depths(brep,part,input,std::slice::from_ref(member),std::slice::from_ref(&bindings[0]),section,&mut trial,layout,&mut representative,Some(&callout),Some(view),false)?;
            if !is_placed(&representative[0])||representative[0]["view"].as_str()!=Some(view.label()){
                if section.is_none(){
                    if let Some(row)=counted_depth_mouth_callout(brep,part,input,r,&members,bindings,proofs,all_faces,&callout,layout)?{result[index]=row;}
                }
                continue;
            }
            let lines=serde_json::from_value::<Vec<Vec<[f64;2]>>>(representative[0]["polylines_mm"].clone()).map_err(|e|e.to_string())?;
            *ladder=trial;
            lines
        };
        if polylines.is_empty()||polylines.iter().any(|l|l.len()<2)||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        let Kind::Size{role,..}=&r.kind else{continue;};
        result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_group_depth_placed","view":view.label(),
            "role":role,"nominal":r.nominal,"count":r.count,"text":callout.notation(),"face_topology_ids":all_faces,"members":proofs,"section_bound":section.is_some(),"polylines_mm":polylines});
    }
    // A compound cone note may cover the diameter/radial size and the angle
    // only when every member has the same certified physical rim in both.
    let mut done=std::collections::BTreeSet::new();
    for (index,view,callout) in &cone_groups{
        if done.contains(index){continue;}
        let r=&required[*index];
        let role=result[*index]["role"].as_str().unwrap_or("");
        let mate_role=match role{
            "countersink.diameter"=>Some("countersink.angle"),"countersink.angle"=>Some("countersink.diameter"),
            "mouth_chamfer.size"=>Some("mouth_chamfer.angle"),"mouth_chamfer.angle"=>Some("mouth_chamfer.size"),
            "far_mouth_chamfer.size"=>Some("far_mouth_chamfer.angle"),"far_mouth_chamfer.angle"=>Some("far_mouth_chamfer.size"),_=>None,
        };
        let mate=cone_groups.iter().find(|(other,other_view,_)|{
            if other==index||done.contains(other)||other_view!=view||result[*other]["role"].as_str()!=mate_role||required[*other].count!=r.count||required[*other].covers!=r.covers||result[*other]["face_topology_ids"]!=result[*index]["face_topology_ids"]{return false;}
            let Some(a)=result[*index]["members"].as_array()else{return false;};
            let Some(b)=result[*other]["members"].as_array()else{return false;};
            a.len()==b.len()&&a.iter().zip(b).all(|(a,b)|a["feature"]==b["feature"]&&a["record_id"]==b["record_id"]&&a["face_topology_ids"]==b["face_topology_ids"]&&a["rim_edge_topology_id"]==b["rim_edge_topology_id"])
        });
        let (primary,secondary,combined)=if let Some((other,_,other_callout))=mate{
            let (primary,secondary,base)=if role.ends_with(".angle"){(*other,*index,other_callout)}else{(*index,*other,callout)};
            let angle=&required[secondary];
            let mut dimension=pmi::Dimension::new(angle.dimension_kind(|_|pmi::FeatureId(0)),pmi::DimTolerance::None);
            let decimal=pmi::Decimal::parse(&angle.nominal.to_string()).map_err(|e|format!("原版组合锥角数值转换失败：{e:?}"))?;
            dimension.nominal=Some(pmi::Value::angle(decimal,pmi::AngleUnit::Degree));
            if angle.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
            let suffix=if result[primary]["role"]=="countersink.diameter"{" INCLUDED"}else{" TO FACE"};
            let label=presentation::label(&format!("{} × {}{suffix}",base.notation(),presentation::dimension_text(&dimension)));
            (primary,Some(secondary),Some(label))
        }else{(*index,None,None)};
        let label=combined.as_ref().unwrap_or(callout);
        let point=serde_json::from_value::<[f64;3]>(result[primary]["members"][0]["site_mm"].clone()).map_err(|e|e.to_string())?;
        let (toward,up)=view.camera();
        let placed=layout.place(point,Some(toward),label);
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("原版计数锥面投影相机无效")?;
        let strokes=placed.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        let valid=geom::dot(placed.normal,toward)>=1.-1e-8&&!strokes.is_empty()&&strokes.iter().flatten().flatten().all(|v|v.is_finite());
        let claims=secondary.map(|s|vec![required[primary].id.as_str(),required[s].id.as_str()]);
        for i in std::iter::once(primary).chain(secondary){
            done.insert(i);
            if valid{
                result[i]["text"]=serde_json::json!(label.notation());
                result[i]["polylines_mm"]=serde_json::json!(strokes);
                if let Some(claims)=&claims{result[i]["combined_claim_ids"]=serde_json::json!(claims);}
            }else{result[i]=omitted(&required[i],"native_counted_cone_layout_failed");}
        }
    }
    Ok(())
}

/// Quiddity already establishes pattern_origins for grid and bolt-circle
/// groups. Lower that original point as native supplemental PMI geometry.
/// The other support remains a real plane, measured by Haecceity.
fn place_pattern_centres(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    ladder:&mut presentation::linear::Ladder,layout:&mut presentation::placement::Layout,
    result:&mut [serde_json::Value],
)->Result<(),String>{
    use quiddity::kernel::measure;
    let mut order=(0..required.len()).collect::<Vec<_>>();
    order.sort_by(|&a,&b|required[a].nominal.total_cmp(&required[b].nominal));
    for index in order{
        let r=&required[index];
        let Kind::Location{from,to,direction,..}=&r.kind else{continue;};
        let link=&links[index];
        let binding=&link["native_pattern_centre_binding"];
        if binding.is_null(){continue;}
        let Some(members)=binding["members"].as_array().filter(|a|a.len()>=2)else{continue;};
        let Ok(centre)=serde_json::from_value::<[f64;3]>(binding["centre_source_mm"].clone())else{continue;};
        let Ok(axis)=serde_json::from_value::<[f64;3]>(binding["axis_direction"].clone())else{continue;};
        let dir=geom::sub(input.frame.to_world(*direction),input.frame.to_world([0.;3]));
        let datum_point=input.frame.to_world(from.at);
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        if centre.iter().chain(axis.iter()).chain(dir.iter()).any(|v|!v.is_finite())||centre!=input.frame.to_world(to.at)||
            (geom::dot(dir,dir)-1.).abs()>1e-8||geom::dot(dir,axis).abs()>1e-8||
            (geom::dot(geom::sub(centre,datum_point),dir).abs()-r.nominal).abs()>tol||
            !from.faces.iter().all(|&f|measure::plane(part,f).is_some_and(|p|measure::parallel(p.normal,dir)&&geom::dot(geom::sub(p.point,datum_point),dir).abs()<=tol)){continue;}
        let tolerance=match &r.tolerance{Tolerance::Untoleranced=>pmi::DimTolerance::None,Tolerance::Basic=>pmi::DimTolerance::Basic,_=>continue};
        let mut model=pmi::PartPmi::default();
        model.features.push(pmi::Feature::Items(from.faces.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))).collect()));
        let point=point_anchor(&mut model,centre)?;
        model.features.push(pmi::Feature::Items(vec![point]));
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|id|if id==from.feature.as_str(){pmi::FeatureId(0)}else{pmi::FeatureId(1)}),tolerance);
        let value=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版阵列中心定位数值转换失败：{e:?}"))?;
        dimension.nominal=Some(pmi::Value::length(value,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        model.dimensions.push(dimension);
        let measured=presentation::linear::measurements_for_part(part,&model);
        let [Some(m)]=measured.as_slice()else{result[index]=omitted(r,"native_pattern_centre_measurement_unavailable");continue;};
        if !measure::parallel(m.direction,dir)||!m.length().is_finite()||(m.length()-r.nominal).abs()>tol||
            geom::norm(geom::sub(m.feet[1],centre))>tol||geom::dot(geom::sub(m.feet[0],datum_point),dir).abs()>tol{continue;}
        let callout=presentation::dimension(&model.dimensions[0]);
        let Some(view)=ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|{
            measure::parallel(view.camera().0,axis)&&
                link["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label())))&&
                members.iter().all(|member|crate::drawing_sheet::has_visible_native_centre(view,&member["centre_candidate"]))
        })else{result[index]=omitted(r,"native_pattern_centre_no_common_end_on_view");continue;};
        let (toward,up)=view.camera();
        // The original supplemental point measurement is true-size in this
        // certified end-on view. Feed its same feet to the original ladder in
        // that plane, as Haecceity's view-local ladder does for a chosen camera.
        let Some(mut outward)=geom::unit(geom::cross(toward,m.direction))else{continue;};
        let alignment=geom::dot(outward,m.outward);
        if alignment< -1e-8||(alignment.abs()<=1e-8&&geom::dot(geom::sub(geom::scale(geom::add(m.feet[0],m.feet[1]),0.5),part.bounds().centre()),outward)<0.){
            outward=geom::scale(outward,-1.);
        }
        let mut measurement=(*m).clone();
        measurement.outward=outward;
        let mut trial=ladder.clone();
        let placed=trial.draw(&measurement,&callout);
        if geom::dot(placed.placed.normal,toward)<1.-1e-8{continue;}
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("原版阵列中心投影相机无效")?;
        let polylines=placed.placed.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        let faces=from.faces.iter().chain(&to.faces).map(|&f|brep.faces[f].id.0).collect::<std::collections::BTreeSet<_>>();
        *ladder=trial;layout.reserve(&placed.placed.lines);
        result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_pattern_centre_placed","view":view.label(),"nominal":r.nominal,
            "text":callout.notation(),"face_topology_ids":faces,"pattern_id":binding["pattern_id"],"pattern_record_id":binding["pattern_record_id"],
            "centre_source_mm":centre,"members":members,"witnesses_mm":m.feet,"native_measured_mm":m.length(),"dimension_ends_mm":placed.dimension,"polylines_mm":polylines});
    }
    Ok(())
}

/// Use the original Support::tangent point for a curved envelope end.
/// Lower the published point into native PMI rather than substituting a
/// cylinder axis or deriving an extent from the viewport mesh.
fn place_tangent_locations(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    ladder:&mut presentation::linear::Ladder,layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],
)->Result<(),String>{
    use quiddity::kernel::{measure,rays::RayCaster};
    let mut ray=None;
    let mut order=(0..required.len()).collect::<Vec<_>>();
    order.sort_by(|&a,&b|required[a].nominal.total_cmp(&required[b].nominal));
    for index in order{
        let r=&required[index];
        let Kind::Location{from,to,direction,..}=&r.kind else{continue;};
        if is_placed(&result[index])||r.count!=1||r.pattern.is_some()||(from.tangent.is_none()&&to.tangent.is_none())||
            from.feature==to.feature||from.faces.is_empty()||to.faces.is_empty(){continue;}
        let supports=[from,to];
        if supports.iter().flat_map(|s|&s.faces).any(|&f|f>=part.faces.len()||f>=brep.faces.len()){continue;}
        let dir=geom::sub(input.frame.to_world(*direction),input.frame.to_world([0.;3]));
        let stations=supports.map(|s|input.frame.to_world(s.at));
        let tol=1e-7_f64.max(r.nominal.abs()*1e-9);
        if dir.iter().chain(stations.iter().flatten()).any(|v|!v.is_finite())||(geom::dot(dir,dir)-1.).abs()>1e-8||
            (geom::dot(geom::sub(stations[1],stations[0]),dir).abs()-r.nominal).abs()>tol{continue;}
        let tolerance=match &r.tolerance{Tolerance::Untoleranced=>pmi::DimTolerance::None,Tolerance::Basic=>pmi::DimTolerance::Basic,_=>continue};
        let mut model=pmi::PartPmi::default();
        let mut tangent_points=[None,None];
        let mut valid=true;
        for (side,support) in supports.into_iter().enumerate(){
            let anchors=if let Some(t)=&support.tangent{
                let Some(axis)=measure::axis(part,t.face)else{valid=false;break;};
                let point=input.frame.to_world(t.point);
                let foot=input.frame.to_world(t.axis_point);
                let radial=geom::sub(point,foot);
                let published_axis=geom::sub(input.frame.to_world(t.axis),input.frame.to_world([0.;3]));
                if !support.faces.contains(&t.face)||!measure::parallel(axis.direction,published_axis)||!geom::unit(radial).is_some_and(|v|measure::parallel(v,dir))||
                    point.iter().chain(foot.iter()).any(|v|!v.is_finite())||!t.radius.is_finite()||t.radius<=0.||
                    (axis.radius-t.radius).abs()>tol||(geom::norm(radial)-t.radius).abs()>tol||
                    geom::norm(geom::cross(geom::sub(foot,axis.point),axis.direction))>tol||
                    geom::dot(geom::sub(point,stations[side]),dir).abs()>tol{valid=false;break;}
                tangent_points[side]=Some((point,radial));
                vec![point_anchor(&mut model,point)?]
            }else{
                if !support.plane||!support.faces.iter().all(|&f|measure::plane(part,f).is_some_and(|p|measure::parallel(p.normal,dir)&&geom::dot(geom::sub(p.point,stations[side]),dir).abs()<=tol)){valid=false;break;}
                support.faces.iter().map(|&f|pmi::Anchor::Face(pmi::FaceIndex(f))).collect()
            };
            model.features.push(pmi::Feature::Items(anchors));
        }
        if !valid{continue;}
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|id|if id==from.feature.as_str(){pmi::FeatureId(0)}else{pmi::FeatureId(1)}),tolerance);
        let nominal=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版切点尺寸数值转换失败：{e:?}"))?;
        dimension.nominal=Some(pmi::Value::length(nominal,pmi::LengthUnit::Millimetre));
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        model.dimensions.push(dimension);
        let measured=presentation::linear::measurements_for_part(part,&model);
        let [Some(m)]=measured.as_slice()else{continue;};
        if !measure::parallel(m.direction,dir)||!m.length().is_finite()||(m.length()-r.nominal).abs()>tol||
            ![0,1].into_iter().all(|side|if let Some((point,_))=tangent_points[side]{geom::norm(geom::sub(m.feet[side],point))<=tol}
                else{geom::dot(geom::sub(m.feet[side],stations[side]),dir).abs()<=tol}){continue;}
        let callout=presentation::dimension(&model.dimensions[0]);
        let mut trial=ladder.clone();let placed=trial.draw(m,&callout);
        let caster=ray.get_or_insert_with(||RayCaster::for_faces(part,(0..part.faces.len()).collect()));
        let Some(view)=ProjectionView::ORTHOGRAPHIC.into_iter().find(|&view|{
            let toward=view.camera().0;
            geom::dot(placed.placed.normal,toward)>1.-1e-8&&links[index]["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label())))&&
                tangent_points.iter().enumerate().all(|(side,t)|t.is_none_or(|(point,radial)|{
                    let key=if side==0{"from_support"}else{"to_support"};
                    let binding=&links[index]["links"][key]["tangent"]["face"];
                    geom::dot(radial,toward).abs()<=tol&&caster.any_hit(point,toward,tol,part.bounds().diagonal().max(1.)*2.)==Some(false)&&
                        binding["projection_candidates"].as_array().is_some_and(|rows|rows.iter().any(|row|row["hidden"]==false&&row["view"].as_str()==Some(view.label())&&!row["exact"].is_null()))
                }))
        })else{result[index]=omitted(r,"native_tangent_witness_not_visible");continue;};
        let (toward,up)=view.camera();
        let camera=quiddity::kernel::hlr::View::new(toward,up).ok_or("原版切点尺寸投影相机无效")?;
        let polylines=placed.placed.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        let faces=from.faces.iter().chain(&to.faces).map(|&f|brep.faces[f].id.0).collect::<std::collections::BTreeSet<_>>();
        *ladder=trial;layout.reserve(&placed.placed.lines);
        result[index]=serde_json::json!({"requirement_id":r.id,"status":"native_tangent_location_placed","view":view.label(),"nominal":r.nominal,"text":callout.notation(),"face_topology_ids":faces,
            "tangent_points_mm":tangent_points.map(|t|t.map(|(p,_)|p)),"witnesses_mm":m.feet,"native_measured_mm":m.length(),"dimension_ends_mm":placed.dimension,"polylines_mm":polylines});
    }
    Ok(())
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
        let hole=hole_size_binding(part,input,r);
        let turned=turned_diameter_binding(input,r);
        let (faces,is_shaft)=match (hole,turned){
            (Some(binding),None) if role!="countersink.diameter"=>(binding.stage,false),
            (None,Some(faces))=>(Cow::Borrowed(faces),true),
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
        let diameter_agrees=|radius:f64|if is_shaft{(radius*2.-r.nominal).abs()<=tol}else{hole_diameter_agrees(radius*2.,r.nominal)};
        if r.nominal<=0.||!axis.radius.is_finite()||
            !diameter_agrees(axis.radius)||
            !faces.iter().all(|&f|measure::axis(part,f).is_some_and(|other|
                measure::coaxial(&axis,&other) && diameter_agrees(other.radius))){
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
fn place_grouped_diameters(
    brep:&BRepTopology,part:&Part,input:&Input,required:&[Required],links:&[serde_json::Value],
    layout:&mut presentation::placement::Layout,result:&mut [serde_json::Value],
)->Result<(),String>{
    use quiddity::kernel::{measure,rays::RayCaster};
    let mut caster=None;
    for (index,r) in required.iter().enumerate(){
        let Some(members)=grouped_diameter_members(part,input,r)else{continue};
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
            if (!bolt_circle&&!hole_diameter_agrees(2.*axis.radius,r.nominal))||!axis.radius.is_finite()||
                !faces.iter().all(|&f|measure::axis(part,f).is_some_and(|other|
                    measure::coaxial(&axis,&other)&&(bolt_circle||hole_diameter_agrees(2.*other.radius,r.nominal)))){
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
        let Kind::Size{feature,role,..}=&r.kind else{continue};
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
            "nominal":r.nominal,"role":role,"count":r.count,"text":callout.notation(),
            "face_topology_ids":all_ids,"member_sites":sites,"polylines_mm":polylines});
        if bolt_circle{
            result[index]["pattern_id"]=bolt["pattern_id"].clone();
            result[index]["pattern_record_id"]=bolt["record_id"].clone();
            result[index]["centre_source_mm"]=bolt["centre_source_mm"].clone();
        }
    }
    Ok(())
}

/// Original countersink and mouth-chamfer quantities are tied to the actual
/// wide rim of the verified native cone. Require a uniquely bound seat.
fn place_cone_quantities(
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
            ("mouth_chamfer.size"|"far_mouth_chamfer.size",SizeKind::Length)=>"radial_setback_mm",
            ("mouth_chamfer.angle"|"far_mouth_chamfer.angle",SizeKind::Angle)=>"angle_to_exterior_plane_deg",
            _=>continue,
        };
        if r.count!=1||r.pattern.is_some()||!matches!(&r.tolerance,Tolerance::Untoleranced)||!r.nominal.is_finite()||r.nominal<=0.{continue;}
        let binding=&links[index]["native_cone_binding"];
        if binding["quantity"].as_str()!=Some(semantic){continue;}
        let native=&binding["native_payload"];
        let chamfer=matches!(semantic,"radial_setback_mm"|"angle_to_exterior_plane_deg");
        // Both native mouth-treatment records identify the actual wide rim.
        // A chamfer publishes its cylindrical diameter and radial setback.
        let (major,angle,nominal)=if chamfer{
            let Some(diameter)=native["diameter"].as_f64().filter(|v|v.is_finite()&&*v>0.)else{continue};
            let Some(size)=native["size"].as_f64().filter(|v|v.is_finite()&&*v>0.)else{continue};
            let Some(angle)=native["angle"].as_f64().filter(|v|v.is_finite()&&*v>0.&&*v<90.)else{continue};
            (diameter+2.*size,180.-2.*angle,if *kind==SizeKind::Length{size}else{angle})
        }else{
            let Some(major)=native["major_diameter"].as_f64().filter(|v|v.is_finite()&&*v>0.)else{continue};
            let Some(angle)=native["included_angle"].as_f64().filter(|v|v.is_finite()&&*v>0.)else{continue};
            (major,angle,if *kind==SizeKind::Diameter{major}else{angle})
        };
        if (nominal-r.nominal).abs()>1e-7_f64.max(nominal.abs()*1e-9){continue;}
        let Ok(faces)=serde_json::from_value::<Vec<usize>>(native["faces"].clone())else{continue};
        let [face]=faces.as_slice()else{result[index]=omitted(r,"native_cone_seat_not_unique");continue};
        let face=*face;
        let Some(source)=brep.faces.get(face)else{continue};
        let Some(native_face)=part.faces.get(face)else{continue};
        let Surface::Cone{semi_angle,..}=&native_face.surface else{continue};
        // Native countersink records round diameters/positions to 4 dp
        // and full cone angle to 2 dp. Only check original rounding bounds.
        let angle_tol=if chamfer{0.0100001}else{0.0050001};
        if !semi_angle.is_finite()||(2.*semi_angle.abs().to_degrees()-angle).abs()>angle_tol{continue;}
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
            if !radius.is_finite()||
                geom::norm(geom::sub(frame.origin,location))>0.0001||
                geom::dot(frame.z,out).abs()<1.-1e-8{continue;}
            if chamfer{
                // The original minor diameter is rounded to 0.01 mm, whereas
                // the radial setback and depth are rounded to four decimals.
                // Recheck both actual circular rims on this very cone.
                let (Some(size),Some(depth),Some(minor))=(native["size"].as_f64(),native["depth"].as_f64(),native["diameter"].as_f64())else{continue;};
                if !size.is_finite()||!depth.is_finite()||size<=0.||depth<=0.{continue;}
                let inner=geom::sub(location,geom::scale(out,depth));
                let matches_minor=part.face_edges(face).into_iter().filter(|&i|i!=edge).any(|i|{
                    let Some(e)=part.edges.get(i)else{return false;};
                    let Curve::Circle{frame,radius:small}=&e.curve else{return false;};
                    hole_diameter_agrees(2.*small,minor)&&(*radius-*small-size).abs()<=0.0000501&&
                        geom::norm(geom::sub(frame.origin,inner))<=0.0001501&&geom::dot(frame.z,out).abs()>1.-1e-8
                });
                if !matches_minor{continue;}
            }else if (*radius*2.-major).abs()>0.0000501{continue;}
            rims.push((edge,*radius,frame.origin));
        }
        rims.sort_by_key(|e|e.0);rims.dedup_by_key(|e|e.0);
        let [(edge,radius,centre)]=rims.as_slice()else{result[index]=omitted(r,"native_cone_major_rim_not_unique");continue};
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
        let Some((view,camera))=selected else{result[index]=omitted(r,"native_cone_major_rim_not_visible");continue};
        let mut model=pmi::PartPmi::default();
        model.features.push(pmi::Feature::Items(vec![pmi::Anchor::Face(pmi::FaceIndex(face))]));
        let mut dimension=pmi::Dimension::new(r.dimension_kind(|_|pmi::FeatureId(0)),pmi::DimTolerance::None);
        let value=pmi::Decimal::parse(&r.nominal.to_string()).map_err(|e|format!("原版沉头孔尺寸转换失败：{e:?}"))?;
        dimension.nominal=Some(if *kind==SizeKind::Angle{pmi::Value::angle(value,pmi::AngleUnit::Degree)}
            else{pmi::Value::length(value,pmi::LengthUnit::Millimetre)});
        if r.reference.is_some(){dimension.modifiers.push(pmi::DimensionModifier::Reference);}
        // Native notation and stroke generation. The explicit qualifier is
        // only a display label: included angle is not the plane chamfer angle.
        let value=presentation::dimension_text(&dimension);
        let callout=presentation::label(&match semantic{
            "radial_setback_mm"=>format!("CHAMFER {value} RADIAL"),
            "angle_to_exterior_plane_deg"=>format!("CHAMFER {value} TO FACE"),
            "major_rim_diameter_mm"=>format!("CSK {value}"),
            _=>format!("CSK {value} INCLUDED"),
        });
        let placed=layout.place(point,Some(view.camera().0),&callout);
        if geom::dot(placed.normal,view.camera().0)<1.-1e-8{continue;}
        let polylines=placed.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
        if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
        result[index]=serde_json::json!({"requirement_id":r.id,"status":if chamfer{"native_mouth_chamfer_placed"}else{"native_countersink_placed"},"view":view.label(),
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
