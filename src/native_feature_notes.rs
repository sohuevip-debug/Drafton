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
        _=>return None,
    };
    let values=fields.iter().map(|&(key,_)|record.parameters.get(key)?.as_f64().filter(|v|v.is_finite()&&*v>0.).map(|v|(key,v))).collect::<Option<Vec<_>>>()?;
    Some((label,values))
}

fn note_text(label:&str,values:&[(&str,f64)])->Result<String,String>{
    let mut text=label.to_string();
    for &(key,value) in values{
        let prefix=match key{"radius"=>"R","leg1"=>"LEG1 ","leg2"=>"LEG2 ","width"=>"W ","length"=>"L ","depth"=>"D ","diameter"=>"DIA ","height"=>"H ",_=>return Err("未知原版参考量".into())};
        let value=pmi::Decimal::parse(&value.to_string()).map_err(|e|format!("原版参考量数字转换失败：{e:?}"))?;
        text.push_str(&format!(" {prefix}{}",presentation::tolerance::number(&value)));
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
    fn channel_reference_does_not_invent_a_length(){
        let mut record=Record::new("channels/0".into(),"channels".into(),"Channel".into(),vec![1],
            serde_json::json!({"width":4.,"length":20.}).as_object().unwrap().clone());
        record.evidence_status=EvidenceStatus::Verified;
        let (label,values)=quantities(&record).unwrap();
        assert_eq!(note_text(label,&values).unwrap(),"CHANNEL W 4 REF");
    }
}
