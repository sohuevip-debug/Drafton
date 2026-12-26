//! Native OCCT solid intersection via Drafton's canonical exact geometry.
use cadrum::{DVec3,Solid};
use cad_ir_consumer::{ConsumedModelRef,ConsumedScene};
use crate::exact_geometry::ExactGeometryBundle;
use serde_json::{json,Value};
use std::{collections::{BTreeMap,BTreeSet},path::Path,panic::{catch_unwind,AssertUnwindSafe}};
use super::tolerance_trim;
#[derive(Clone,Copy)]
struct Pose{pivot:DVec3,translation:DVec3,rotation:DVec3}
fn vector(v:&Value)->Result<DVec3,String>{
    let a=v.as_array().ok_or("pose vector must be an array")?;
    if a.len()!=3{return Err("pose vector length must be 3".into())}
    let mut p=[0.;3];for i in 0..3{p[i]=a[i].as_f64().ok_or("pose vector must be numeric")?;if !p[i].is_finite()||p[i].abs()>1e12{return Err("invalid pose coordinate".into())}}
    Ok(DVec3::from_array(p))
}
fn pose(v:&Value)->Result<Pose,String>{
    let p=Pose{pivot:vector(&v["pivot_mm"])?,translation:vector(&v["translation_mm"])?,rotation:vector(&v["rotation_vector_rad"])?};
    if p.rotation.length()>std::f64::consts::PI{return Err("rotation magnitude must be <= pi".into())}Ok(p)
}
fn apply(mut s:Solid,p:Pose)->Solid{
    let angle=p.rotation.length();if angle>0.{s=s.rotate(p.pivot,p.rotation/angle,angle)}
    if p.translation.length_squared()>0.{s=s.translate(p.translation)}s
}
pub fn build(document_key:&str,scene:&ConsumedScene,bundle:&ExactGeometryBundle,request:&Value)->Result<Value,String>{
    if document_key.trim().is_empty()||request["document_key"].as_str()!=Some(document_key){return Err("request revision mismatch".into())}
    let threshold=request["volume_threshold_mm3"].as_f64().ok_or("explicit volume threshold required")?;
    let max_pairs=request["max_pairs"].as_u64().ok_or("explicit max_pairs required")?;
    if !threshold.is_finite()||threshold<=0.||max_pairs==0||max_pairs>10000{return Err("invalid interference policy".into())}
    let entries=request["parts"].as_array().ok_or("explicit parts array required (empty for nominal)")?;
    let mut poses=BTreeMap::new();
    for e in entries{
        let key=e["occurrence_key"].as_str().filter(|k|!k.trim().is_empty()).ok_or("invalid pose occurrence")?;
        if poses.insert(key.to_string(),pose(&e["pose"])?).is_some(){return Err("duplicate pose occurrence".into())}
    }
    let request_id=request.get("request_id").and_then(Value::as_str);
    if request_id.is_some_and(|id|id.trim().is_empty()||id.len()>256){return Err("invalid request identity".into())}
    let mut solids=Vec::new();let mut skipped=Vec::new();let mut keys=BTreeSet::new();let mut covered_models=BTreeSet::new();
    for placed in &scene.exact_geometries{
        let owner=match placed.identity{
            ConsumedModelRef::Node{node_id,..}=>format!("node/{}",node_id.0),
            ConsumedModelRef::Occurrence{occurrence_id,..}=>format!("occurrence/{}",occurrence_id.0),
        };
        let key=format!("{owner}/geometry/{}",placed.geometry_id.0);
        if !keys.insert(key.clone()){return Err(format!("duplicate placed geometry {key}"))}
        if let Some(i)=placed.viewport_model_index{
            covered_models.insert(i);
            if scene.models.get(i).is_some_and(|m|m.suppressed){continue}
        }
        let Some(e)=bundle.entries.get(&placed.geometry_id) else{skipped.push(json!({"occurrence_key":key,"reason":"missing_exact_geometry"}));continue};
        if !e.capabilities.exact_solid||!e.capabilities.complete_topology||!e.capabilities.interference_query||e.capabilities.display_mesh_only||
            placed.unit_scale_to_mm!=Some(1.)||!tolerance_trim::rigid(&placed.world_transform.matrix){
            skipped.push(json!({"occurrence_key":key,"reason":"requires_verified_native_mm_rigid_solid"}));continue
        }
        let [local]=e.solids.as_slice() else{skipped.push(json!({"occurrence_key":key,"reason":"not_single_solid"}));continue};
        let result=catch_unwind(AssertUnwindSafe(||{
            let s=crate::place_ir_solid_for_step(local,placed)?;
            let s=if let Some(&p)=poses.get(&key){apply(s,p)}else{s};
            if !s.is_valid(){return Err("invalid placed solid".to_string())}Ok(s)
        }));
        match result{
            Ok(Ok(s))=>solids.push((key,owner,s)),
            Ok(Err(error))=>skipped.push(json!({"occurrence_key":key,"reason":error})),
            Err(_)=>skipped.push(json!({"occurrence_key":key,"reason":"kernel_placement_panic"})),
        }
    }
    for key in poses.keys(){
        if !solids.iter().any(|(k,_,_)|k==key){return Err(format!("pose does not bind to usable exact solid: {key}"))}
    }
    let uncovered=scene.models.iter().enumerate().filter(|(i,m)|!m.suppressed&&!covered_models.contains(i)).count();
    // Count every eligible cross-owner pair before applying the budget.
    // Enumerate owner groups directly to avoid quadratic same-owner scans.
    let mut groups=BTreeMap::<&str,Vec<usize>>::new();
    for (i,(_,owner,_)) in solids.iter().enumerate(){groups.entry(owner.as_str()).or_default().push(i);}
    let group_rows:Vec<_>=groups.values().collect();
    let mut same_owner=0u64;let mut eligible_pairs=0u64;let mut previous=0u64;
    for members in &group_rows{
        let n=members.len() as u64;
        same_owner=same_owner.checked_add(n.checked_mul(n.saturating_sub(1)).ok_or("owner pair count overflow")?/2).ok_or("owner count overflow")?;
        eligible_pairs=eligible_pairs.checked_add(previous.checked_mul(n).ok_or("pair count overflow")?).ok_or("pair count overflow")?;
        previous=previous.checked_add(n).ok_or("occurrence count overflow")?;
    }
    let eligible_occurrences:Vec<_>=solids.iter().map(|(key,owner,_)|json!({"occurrence_key":key,"owner_key":owner,"pose_applied":poses.contains_key(key)})).collect();
    let mut rows=Vec::new();let mut failures=0usize;let mut interference=0usize;
    'pairs:for (i,left) in group_rows.iter().enumerate(){for right in &group_rows[i+1..]{for &ai in left.iter(){for &bi in right.iter(){
        if rows.len() as u64>=max_pairs{break 'pairs}
        let (ak,_,a)=&solids[ai];let (bk,_,b)=&solids[bi];
        let result=catch_unwind(AssertUnwindSafe(||->Result<(f64,usize),String>{
            let pieces=(a*b).build_vec().map_err(|e|format!("{e:?}"))?;
            let mut volume=0.;
            for p in &pieces{
                if !p.is_valid(){return Err("invalid common solid".into())}
                let v=p.volume();if !v.is_finite()||v<0.{return Err("invalid common volume".into())}volume+=v;
            }
            if !volume.is_finite(){return Err("common volume overflow".into())}Ok((volume,pieces.len()))
        }));
        let row=match result{
            Ok(Ok((v,n)))=>{
                if v>threshold{interference+=1}
                json!({"a":ak,"b":bk,"common_volume_mm3":v,"common_solid_count":n,
                    "status":if v>threshold{"interference_above_threshold"}else if n==0{"no_common_solid"}else{"common_volume_at_or_below_threshold"}})
            }
            Ok(Err(e))=>{failures+=1;json!({"a":ak,"b":bk,"status":"not_evaluated","error":e})}
            Err(_)=>{failures+=1;json!({"a":ak,"b":bk,"status":"not_evaluated","error":"kernel_boolean_panic"})}
        };rows.push(row);
    }}}}
    let truncated=(rows.len() as u64)<eligible_pairs;
    let complete=!truncated&&failures==0&&skipped.is_empty()&&uncovered==0&&!rows.is_empty();
    Ok(json!({"schema_version":1,"contract_revision":2,"request_id":request_id,"requested_parts":entries,"requested_pair_budget":max_pairs,"eligible_occurrences":eligible_occurrences,"eligible_pairs_expected":eligible_pairs,"document_key":document_key,"source":"Drafton canonical native OCCT solid common",
        "volume_threshold_mm3":threshold,"usable_occurrences":solids.len(),"uncovered_viewport_models":uncovered,
        "skipped_occurrences":skipped,"same_owner_pairs_excluded":same_owner,"pair_budget_truncated":truncated,
        "failed_pairs":failures,"interference_pairs":interference,"pairs":rows,"complete_eligible_pair_coverage":complete,
        "status":if interference>0&&!complete{"interference_detected_incomplete_coverage"}else if !complete{"incomplete_interference_evaluation"}else if interference>0{"interference_detected"}else{"no_common_volume_above_threshold_for_eligible_pairs"},
        "limitation":"nominal solid common volume only; no distance, touch classification, deformed shape or general collision-free proof"}))
}
pub fn run_cli(args:&[std::ffi::OsString])->Result<(),String>{
    if args.len()!=6{return Err("usage: drafton --tolerance-interference model.step revision-key request.json output.json".into())}
    let path=Path::new(&args[2]);let revision=args[3].to_str().ok_or("revision key must be UTF-8")?;
    let request:Value=serde_json::from_slice(&std::fs::read(&args[4]).map_err(|e|e.to_string())?).map_err(|e|e.to_string())?;
    let output=Path::new(&args[5]);if output.exists(){return Err("output must be a new file".into())}
    let doc=crate::step_ir_import::import_step(path)?;
    let scene=cad_ir_consumer::consume(&doc).map_err(|e|format!("consume failed: {e:#?}"))?;
    let bundle=ExactGeometryBundle::build(&doc,&scene.exact_geometries);
    let r=build(revision,&scene,&bundle,&request)?;
    let file=std::fs::OpenOptions::new().write(true).create_new(true).open(output).map_err(|e|e.to_string())?;
    serde_json::to_writer_pretty(file,&r).map_err(|e|e.to_string())
}
