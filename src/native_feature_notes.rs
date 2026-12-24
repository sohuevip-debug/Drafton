//! Optional reference callouts for verified original records explicitly deferred
//! by Quiddity's planner. Never create a manufacturing requirement or recogniser.
use cad_ir::topology::BRepTopology;
use quiddity::{dimensioning::{Input,Conveyed},recognition::{Record,EvidenceStatus},kernel::{brep::Part,geom,pmi,presentation}};
use crate::machining::legacy_quiddity::ProjectionView;

/// Only explicit published quantities. Width/length/depth roles are not
/// inferred from bounding boxes. Channel length is intentionally not a size.
fn quantities(record:&Record)->Option<(&'static str,Vec<(&'static str,f64)>)>{
    if record.is_refusal()||record.evidence_status!=EvidenceStatus::Verified||
        record.parameters.get("superseded_by").is_some_and(|v|!v.is_null()){return None;}
    let (label,fields):(&'static str,&'static [(&'static str,&'static str)])=match (record.family.as_str(),record.record_type.as_str()){
        ("fillets","Fillet")=>("FILLET",&[("radius","R")]),
        ("chamfers","Chamfer")=>("CHAMFER",&[("leg1","LEG1"),("leg2","LEG2")]),
        ("slots","Slot")=>("SLOT",&[("width","W"),("length","L")]),
        ("pockets","Pocket")=>("POCKET",&[("width","W"),("length","L"),("depth","D")]),
        ("channels","Channel")=>("CHANNEL",&[("width","W")]),
        ("bosses","BossRecord")=>("BOSS",&[("diameter","DIA"),("height","H")]),
        ("annular_grooves","AnnularGroove")=>("ANNULAR GROOVE",&[("inner_radius","RI"),("outer_radius","RO"),("depth","D")]),
        ("face_grooves","FaceGroove")=>("FACE GROOVE",&[("inner_diameter","ID"),("outer_diameter","OD"),("depth","D")]),
        ("round_grooves","RoundGroove")=>("ROUND GROOVE",&[("ring_diameter","RING DIA"),("bottom_radius","R"),("width","W"),("depth","D")]),
        ("polygonal_bosses","PolygonalBoss")=>("POLYGONAL BOSS",&[("across_flats","AF")]),
        ("polygonal_stock","PolygonalStock")=>("POLYGONAL STOCK",&[("across_flats","AF")]),
        ("tapers","Taper")=>("TAPER",&[("large_diameter","LARGE DIA"),("small_diameter","SMALL DIA"),("length","L"),("included_angle","INCLUDED ANGLE")]),
        ("v_grooves","VGroove")=>("V GROOVE",&[("mouth_diameter","MOUTH DIA"),("bottom_diameter","BOTTOM DIA"),("width","W"),("depth","D"),("included_angle","INCLUDED ANGLE")]),
        ("semicircular_blind_slots","SemicircularBlindSlot")=>("ROUND BOTTOM BLIND SLOT",&[("length","L"),("radius","R"),("straight_height","STRAIGHT H")]),
        ("v_channels","VChannel")=>("V CHANNEL",&[("length","L"),("width","W"),("depth","D"),("included_angle_degrees","INCLUDED ANGLE")]),
        ("rectangular_through_notches","RectangularThroughNotch")=>("THROUGH NOTCH",&[("width","W"),("depth","D"),("thickness","THICKNESS")]),
        ("grooves","Groove")=>("GROOVE",&[("diameter","DIA"),("width","W")]),
        ("local_steps","LocalStep")=>("LOCAL STEP",&[("length","L"),("height","H"),("depth","D")]),
        ("circular_blind_steps","CircularBlindStep")=>("CIRCULAR BLIND STEP",&[("radius","R"),("length","L")]),
        ("rectangular_blind_slots","RectangularBlindSlot")=>("RECTANGULAR BLIND SLOT",&[("length","L"),("width","W"),("depth","D")]),
        ("round_bottom_blind_slots","RoundBottomBlindSlot")=>("ROUND BOTTOM SLOT",&[("length","L"),("radius","R"),("flat_width","FLAT W")]),
        ("double_d_bores","DoubleDBore")=>("DOUBLE D BORE",&[("major_diameter","MAJOR DIA"),("across_flats","AF"),("depth","D")]),
        ("prismatic_pockets","PrismaticPocket")=>("PRISMATIC POCKET",&[("sides","SIDES"),("depth","D")]),
        ("thin_wall_bodies","ThinWallBody")=>("THIN WALL",&[("thickness","THICKNESS")]),
        ("modelled_threads","ModelledThread")=>("MODELLED THREAD",&[("major_diameter","MAJOR DIA"),("minor_diameter","MINOR DIA"),("pitch","PITCH"),("starts","STARTS"),("length","L")]),
        _=>return None,
    };
    let mut values=fields.iter().map(|&(key,_)|record.parameters.get(key)?.as_f64().filter(|v|v.is_finite()&&*v>0.).map(|v|(key,v))).collect::<Option<Vec<_>>>()?;
    let value=|key:&str|record.parameters.get(key).and_then(serde_json::Value::as_f64);
    match record.family.as_str(){
        "annular_grooves" if value("inner_radius")? >= value("outer_radius")?=>return None,
        "face_grooves" if value("inner_diameter")? >= value("outer_diameter")?=>return None,
        "round_grooves" if !matches!(record.parameters.get("host").and_then(serde_json::Value::as_str),Some("bore"|"shaft"|"face"))=>return None,
        "polygonal_bosses" if !matches!(record.parameters.get("side_count").and_then(serde_json::Value::as_u64),Some(4|6))=>return None,
        "polygonal_stock" if record.parameters.get("side_count").and_then(serde_json::Value::as_u64)!=Some(6)=>return None,
        _=>{},
    }
    if record.family=="v_channels"&&value("included_angle_degrees")?>=180.{return None;}
    let label=match record.family.as_str(){
        "tapers"=>{
            if value("large_diameter")?<=value("small_diameter")?||value("included_angle")?>=180.{return None;}
            match record.parameters.get("side")?.as_str()?{"external"=>"EXTERNAL TAPER","internal"=>"INTERNAL TAPER",_=>return None}
        },
        "v_grooves"=>{
            if value("included_angle")?>=180.{return None;}
            let mouth=value("mouth_diameter")?;let bottom=value("bottom_diameter")?;
            match record.parameters.get("side")?.as_str()?{
                "external" if mouth>bottom=>"EXTERNAL V GROOVE",
                "internal" if mouth<bottom=>"INTERNAL V GROOVE",_=>return None
            }
        },
        "modelled_threads"=>{
            if value("major_diameter")?<=value("minor_diameter")?||record.parameters.get("starts")?.as_u64()?==0{return None;}
            match (record.parameters.get("side")?.as_str()?,record.parameters.get("hand")?.as_str()?){
                ("internal","left")=>"INTERNAL LH THREAD",("internal","right")=>"INTERNAL RH THREAD",
                ("external","left")=>"EXTERNAL LH THREAD",("external","right")=>"EXTERNAL RH THREAD",_=>return None,
            }
        },
        "double_d_bores"=>{
            if value("major_diameter")?<=value("across_flats")?{return None;}
            if record.parameters.get("through")?.as_bool()?{"DOUBLE D THROUGH BORE"}else{"DOUBLE D BLIND BORE"}
        },
        "prismatic_pockets"=>{
            if record.parameters.get("sides")?.as_u64()?<3{return None;}
            label
        },
        _=>label,
    };
    let optional=match record.family.as_str(){"v_channels"=>Some("trough_radius"),"rectangular_through_notches"=>Some("corner_radius"),_=>None};
    if let Some(key)=optional{
        if let Some(raw)=record.parameters.get(key).filter(|v|!v.is_null()){
            values.push((key,raw.as_f64().filter(|v|v.is_finite()&&*v>0.)?));
        }
    }
    Some((label,values))
}

fn note_text(label:&str,values:&[(&str,f64)])->Result<String,String>{
    let mut text=label.to_string();
    for &(key,value) in values{
        let prefix=match key{"radius"=>"R","leg1"=>"LEG1 ","leg2"=>"LEG2 ","width"=>"W ","length"=>"L ","depth"=>"D ","diameter"=>"DIA ","height"=>"H ","inner_radius"=>"RI ","outer_radius"=>"RO ","inner_diameter"=>"ID ","outer_diameter"=>"OD ","ring_diameter"=>"RING DIA ","bottom_radius"=>"R","across_flats"=>"AF ","straight_height"=>"STRAIGHT H ","included_angle_degrees"=>"INCLUDED ANGLE ","thickness"=>"THICKNESS ","trough_radius"=>"TROUGH R","corner_radius"=>"CORNER R","large_diameter"=>"LARGE DIA ","small_diameter"=>"SMALL DIA ","mouth_diameter"=>"MOUTH DIA ","bottom_diameter"=>"BOTTOM DIA ","included_angle"=>"INCLUDED ANGLE ","major_diameter"=>"MAJOR DIA ","minor_diameter"=>"MINOR DIA ","pitch"=>"PITCH ","starts"=>"STARTS ","sides"=>"SIDES ","flat_width"=>"FLAT W ",_=>return Err("未知原版参考量".into())};
        let value=pmi::Decimal::parse(&value.to_string()).map_err(|e|format!("原版参考量数字转换失败：{e:?}"))?;
        text.push_str(&format!(" {prefix}{}",presentation::tolerance::number(&value)));
        if matches!(key,"included_angle_degrees"|"included_angle"){text.push('°');}
    }
    text.push_str(" REF");
    Ok(text)
}

/// Keep the exact verified record and its original deferred planner identity.
/// No new quantity is promoted to Required or Conveyed.
pub(crate) fn bindings(
    part:&Part,input:&Input,records:&[Record],conveyed:&[Conveyed],
    bind_faces:impl Fn(&[usize])->Result<serde_json::Value,String>,
)->Result<Vec<serde_json::Value>,String>{
    use std::collections::BTreeSet;
    let mut result=Vec::new();
    for record in records{
        let Some((label,values))=quantities(record)else{continue};
        let core=record.faces.iter().copied().collect::<BTreeSet<_>>();
        if core.is_empty()||core.len()!=record.faces.len()||core.iter().any(|&f|f>=part.faces.len()){continue;}
        let constituents=record.constituent_faces.iter().copied().collect::<BTreeSet<_>>();
        if record.id.is_empty()||constituents.len()!=record.constituent_faces.len()||constituents.iter().any(|&f|f>=part.faces.len()){continue;}
        let mut deferred=input.deferred.iter().filter(|d|{
            if d.family!=record.family{return false;}
            let faces=d.faces.iter().copied().collect::<BTreeSet<_>>();
            (faces==core||(!constituents.is_empty()&&faces==constituents))&&
                conveyed.iter().any(|c|c.id==d.id&&c.by.is_empty()&&c.why.starts_with("deferred:"))
        });
        let Some(deferred_record)=deferred.next()else{continue};
        if deferred.next().is_some(){continue;}
        // Analytic fillets and chamfers retain their exact original kind;
        // check only the native returned faces, no geometric discovery.
        if record.family=="fillets"{
            let radius=values[0].1;
            if !core.iter().all(|&face|match &part.faces[face].surface{
                geom::Surface::Cylinder{radius:r,..}|geom::Surface::Torus{minor:r,..}=>r.is_finite()&&(*r-radius).abs()<=0.0005001,
                _=>false,
            }){continue;}
        }
        if record.family=="chamfers"{
            let Some(turned)=record.parameters.get("turned").and_then(serde_json::Value::as_bool)else{continue};
            if !core.iter().all(|&face|match &part.faces[face].surface{
                geom::Surface::Cone{..}=>turned,geom::Surface::Plane{..}=>!turned,_=>false,
            }){continue;}
        }
        if matches!(record.family.as_str(),"tapers"|"v_grooves")&&
            !core.iter().all(|&face|matches!(&part.faces[face].surface,geom::Surface::Cone{..})){continue;}
        let mut sites=Vec::new();
        for &face in &record.faces{
            sites.push(serde_json::json!({"index":face,"binding":bind_faces(&[face])?}));
        }
        let text=note_text(label,&values)?;
        result.push(serde_json::json!({"reference_id":format!("ref:{}",record.id),"record_id":record.id,
            "family":record.family,"record_type":record.record_type,"deferred_id":deferred_record.id,
            "source_parameters":record.parameters,"quantities":values,"text":text,
            "binding":bind_faces(&record.faces)?,"sites":sites}));
    }
    // A record identity must also be unique across all original records,
    // including records that did not qualify for reference presentation.
    let mut record_counts=std::collections::BTreeMap::<&str,usize>::new();
    for record in records{
        *record_counts.entry(record.id.as_str()).or_default()+=1;
    }
    result.retain(|row|row["record_id"].as_str().is_some_and(|id|record_counts.get(id)==Some(&1)));
    // Multiple records claiming one deferral are not guessed or collapsed.
    let mut counts=std::collections::BTreeMap::<String,usize>::new();
    for row in &result{
        if let Some(id)=row["deferred_id"].as_str(){*counts.entry(id.to_owned()).or_default()+=1;}
    }
    result.retain(|r|r["deferred_id"].as_str().is_some_and(|id|counts.get(id)==Some(&1)));
    Ok(result)
}

pub(crate) fn place(
    brep:&BRepTopology,part:&Part,bindings:&[serde_json::Value],layout:&mut presentation::placement::Layout,
)->Result<Vec<serde_json::Value>,String>{
    use quiddity::kernel::rays::RayCaster;
    let mut ray=None;
    let mut placed=Vec::new();
    let extent=part.bounds().diagonal().max(1.);
    for binding in bindings{
        let id=binding["reference_id"].as_str().ok_or("原版参考标注身份缺失")?;
        let text=binding["text"].as_str().ok_or("原版参考标注文字缺失")?;
        let callout=presentation::label(text);
        let sites=binding["sites"].as_array().ok_or("原版参考标注面缺失")?;
        let mut selected=None;
        for site in sites{
            let Some(index)=site["index"].as_u64().and_then(|i|usize::try_from(i).ok())else{continue};
            let Some(face)=brep.faces.get(index)else{continue};
            if index>=part.faces.len(){continue;}
            let source=face.id.0;
            if site["binding"]["face_topology_ids"].as_array().is_none_or(|ids|ids.len()!=1||ids[0].as_u64()!=Some(source))||
                !binding["binding"]["face_topology_ids"].as_array().is_some_and(|ids|ids.iter().any(|id|id.as_u64()==Some(source))){continue;}
            let Some((point,outward))=presentation::placement::face_site(part,index)else{continue};
            if point.iter().chain(outward.iter()).any(|v|!v.is_finite()){continue;}
            let caster=ray.get_or_insert_with(||RayCaster::for_faces(part,(0..part.faces.len()).collect()));
            let tol=1e-7_f64.max(extent*1e-10);
            for view in ProjectionView::ORTHOGRAPHIC{
                let (toward,up)=view.camera();
                if geom::dot(outward,toward)<=1e-8{continue;}
                if !site["binding"]["projection_candidates"].as_array().is_some_and(|rows|rows.iter().any(|row|
                    row["view"].as_str()==Some(view.label())&&row["hidden"]==false)){continue;}
                // The exact site is on the original trimmed feature face.
                // Native visibility must establish an unobstructed ray.
                if caster.any_hit(point,toward,tol,extent*2.)!=Some(false){continue;}
                let Some(camera)=quiddity::kernel::hlr::View::new(toward,up)else{continue};
                let annotation=layout.place(point,Some(toward),&callout);
                if geom::dot(annotation.normal,toward)<1.-1e-8{continue;}
                let polylines=annotation.lines.iter().filter(|l|l.len()>=2).map(|l|l.iter().map(|&p|camera.map(p)).collect::<Vec<_>>()).collect::<Vec<_>>();
                if polylines.is_empty()||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){continue;}
                selected=Some(serde_json::json!({"reference_id":id,"record_id":binding["record_id"],"deferred_id":binding["deferred_id"],
                    "status":"native_reference_placed","view":view.label(),"text":text,"face_topology_ids":binding["binding"]["face_topology_ids"],
                    "site_face_topology_id":source,"site_mm":point,"polylines_mm":polylines}));
                break;
            }
            if selected.is_some(){break;}
        }
        placed.push(selected.unwrap_or_else(||serde_json::json!({"reference_id":id,"status":"unplaced","reason":"native_visible_reference_site_unavailable"})));
    }
    Ok(placed)
}

#[cfg(test)]
mod tests{
    use super::*;
    #[test]
    fn references_require_native_verified_record_and_explicit_values(){
        let mut record=Record::new("slots/0".into(),"slots".into(),"Slot".into(),vec![1,2],
            serde_json::json!({"width":6.,"length":20.}).as_object().unwrap().clone());
        assert!(quantities(&record).is_none());
        record.evidence_status=EvidenceStatus::Verified;
        let (label,values)=quantities(&record).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"SLOT W 6 L 20 REF");
        record.parameters.remove("length");
        assert!(quantities(&record).is_none());
    }
    #[test]
    fn native_groove_and_polygonal_quantities_keep_original_semantics(){
        let make=|family:&str,kind:&str,parameters:serde_json::Value|{
            let mut record=Record::new(format!("{family}/0"),family.into(),kind.into(),vec![1],parameters.as_object().unwrap().clone());
            record.evidence_status=EvidenceStatus::Verified;
            record
        };
        let mut annular=make("annular_grooves","AnnularGroove",serde_json::json!({"inner_radius":5.,"outer_radius":8.,"depth":2.}));
        let (label,values)=quantities(&annular).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"ANNULAR GROOVE RI 5 RO 8 D 2 REF");
        annular.parameters.insert("inner_radius".into(),serde_json::json!(9.));
        assert!(quantities(&annular).is_none());
        let face=make("face_grooves","FaceGroove",serde_json::json!({"inner_diameter":10.,"outer_diameter":16.,"depth":2.}));
        let (label,values)=quantities(&face).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"FACE GROOVE ID 10 OD 16 D 2 REF");
        let mut round=make("round_grooves","RoundGroove",serde_json::json!({"host":"shaft","ring_diameter":20.,"bottom_radius":2.,"width":3.,"depth":1.}));
        let (label,values)=quantities(&round).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"ROUND GROOVE RING DIA 20 R2 W 3 D 1 REF");
        round.parameters.remove("host");
        assert!(quantities(&round).is_none());
        let mut polygon=make("polygonal_bosses","PolygonalBoss",serde_json::json!({"side_count":6,"across_flats":12.,"base":0.,"top":4.}));
        let (label,values)=quantities(&polygon).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"POLYGONAL BOSS AF 12 REF");
        polygon.parameters.insert("side_count".into(),serde_json::json!(5));
        assert!(quantities(&polygon).is_none());
    }
    #[test]
    fn original_section_features_keep_angle_and_height_roles(){
        let make=|family:&str,kind:&str,parameters:serde_json::Value|{
            let mut r=Record::new(format!("{family}/0"),family.into(),kind.into(),vec![1],parameters.as_object().unwrap().clone());
            r.evidence_status=EvidenceStatus::Verified;
            r
        };
        let slot=make("semicircular_blind_slots","SemicircularBlindSlot",serde_json::json!({"length":20.,"radius":3.,"straight_height":4.}));
        let (label,values)=quantities(&slot).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"ROUND BOTTOM BLIND SLOT L 20 R3 STRAIGHT H 4 REF");
        let mut channel=make("v_channels","VChannel",serde_json::json!({"length":20.,"width":8.,"depth":4.,"included_angle_degrees":90.,"trough_radius":1.}));
        let (label,values)=quantities(&channel).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"V CHANNEL L 20 W 8 D 4 INCLUDED ANGLE 90° TROUGH R1 REF");
        channel.parameters.insert("included_angle_degrees".into(),serde_json::json!(180.));
        assert!(quantities(&channel).is_none());
        let notch=make("rectangular_through_notches","RectangularThroughNotch",serde_json::json!({"width":8.,"depth":4.,"thickness":2.,"corner_radius":null}));
        let (label,values)=quantities(&notch).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"THROUGH NOTCH W 8 D 4 THICKNESS 2 REF");
    }
    #[test]
    fn native_turned_reference_preserves_internal_external_and_full_angle(){
        let make=|family:&str,kind:&str,parameters:serde_json::Value|{
            let mut r=Record::new(format!("{family}/0"),family.into(),kind.into(),vec![1],parameters.as_object().unwrap().clone());
            r.evidence_status=EvidenceStatus::Verified;
            r
        };
        let mut taper=make("tapers","Taper",serde_json::json!({"side":"external","large_diameter":20.,"small_diameter":12.5,"length":60.,"included_angle":7.}));
        let (label,values)=quantities(&taper).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"EXTERNAL TAPER LARGE DIA 20 SMALL DIA 12.5 L 60 INCLUDED ANGLE 7° REF");
        taper.parameters.insert("small_diameter".into(),serde_json::json!(21.));
        assert!(quantities(&taper).is_none());
        let mut groove=make("v_grooves","VGroove",serde_json::json!({"side":"internal","mouth_diameter":46.,"bottom_diameter":50.,"width":4.,"depth":2.,"included_angle":90.}));
        let (label,values)=quantities(&groove).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"INTERNAL V GROOVE MOUTH DIA 46 BOTTOM DIA 50 W 4 D 2 INCLUDED ANGLE 90° REF");
        groove.parameters.insert("side".into(),serde_json::json!("external"));
        assert!(quantities(&groove).is_none());
    }
    #[test]
    fn channel_reference_does_not_invent_a_length(){
        let mut record=Record::new("channels/0".into(),"channels".into(),"Channel".into(),vec![1],
            serde_json::json!({"width":4.,"length":20.}).as_object().unwrap().clone());
        record.evidence_status=EvidenceStatus::Verified;
        let (label,values)=quantities(&record).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"CHANNEL W 4 REF");
    }
}
