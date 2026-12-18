//! Independent label-face alignment. Neither label classes nor traversal order
//! participate in matching. A geometrically ambiguous assignment is rejected.
use serde_json::{Value,json};
use std::collections::{BTreeMap,BTreeSet};
type R<T>=Result<T,String>;
#[derive(Debug)]
struct Face{area:f64,center:[f64;3],kind:String,edges:usize,neighbours:BTreeMap<u64,usize>}
fn number(v:&Value)->R<f64>{v.as_f64().filter(|x|x.is_finite()).ok_or("invalid signature number".into())}
fn integer(v:&Value)->R<u64>{v.as_u64().ok_or("invalid signature integer".into())}
fn parse(rows:&Value)->R<BTreeMap<u64,Face>>{
    let mut out=BTreeMap::new();
    for row in rows.as_array().ok_or("missing signature rows")?{
        let id=integer(&row["face_id"])?;
        let area=number(&row["area_mm2"])?;
        let c=row["center_mm"].as_array().filter(|a|a.len()==3).ok_or("invalid center")?;
        let center=[number(&c[0])?,number(&c[1])?,number(&c[2])?];
        let kind=row["surface_kind"].as_str().filter(|s|matches!(*s,"plane"|"cylinder"|"cone"|"sphere"|"torus"|"bspline"|"other")).ok_or("invalid surface kind")?.to_owned();
        let edges=usize::try_from(integer(&row["edge_count"])?).map_err(|_|"edge count overflow")?;
        let mut neighbours=BTreeMap::new();
        for pair in row["neighbours"].as_array().ok_or("missing neighbours")?{
            let p=pair.as_array().filter(|p|p.len()==2).ok_or("invalid neighbour pair")?;
            let (other,count)=(integer(&p[0])?,usize::try_from(integer(&p[1])?).map_err(|_|"shared edge count overflow")?);
            if other==id||count==0||neighbours.insert(other,count).is_some(){return Err("invalid neighbour identity".into());}
        }
        if area<=0.||edges==0||neighbours.values().try_fold(0usize,|a,&v|a.checked_add(v)).is_none_or(|n|n>edges)||
            out.insert(id,Face{area,center,kind,edges,neighbours}).is_some(){return Err("invalid or repeated face signature".into());}
    }
    if out.is_empty(){return Err("empty face signatures".into());}
    for (&id,f) in &out{
        for (&other,&count) in &f.neighbours{
            if out.get(&other).and_then(|g|g.neighbours.get(&id))!=Some(&count){
                return Err("asymmetric or missing face adjacency".into());
            }
        }
    }
    Ok(out)
}
fn same(a:&Face,b:&Face,t:f64)->bool{
    a.kind==b.kind&&a.edges==b.edges&&a.neighbours.len()==b.neighbours.len()&&
    (a.area-b.area).abs()<=a.area.max(b.area)*1e-8+t*t&&
    (a.center[0]-b.center[0]).hypot(a.center[1]-b.center[1]).hypot(a.center[2]-b.center[2])<=t
}
pub fn align(source:&Value,reference:&Value,case:&str,gid:u64,limit:usize)->R<Value>{
    if reference["schema"]!="drafton.label-face-signatures.v1"||reference["case_id"].as_str()!=Some(case)||
        reference["units"]!="mm"{return Err("reference schema, case or units mismatch".into());}
    let a=parse(source)?;let b=parse(&reference["faces"])?;
    if a.len()!=b.len()||b.keys().copied().ne(0..b.len() as u64){return Err("reference label universe mismatch".into());}
    let t=1e-6;let mut work=0usize;
    let mut options=BTreeMap::<u64,BTreeSet<u64>>::new();
    for (&i,f) in &a{
        let mut hits=BTreeSet::new();
        for (&j,g) in &b{
            if work>=limit{return Err("alignment work budget exceeded".into());}work+=1;
            if same(f,g,t){hits.insert(j);}
        }
        if hits.is_empty(){return Err(format!("no signature match for face {i}"));}
        options.insert(i,hits);
    }
    // Propagate candidate adjacency until fixed point. Do not choose a
    // nearest or arbitrary perfect matching when symmetry remains.
    loop{
        let mut remove=Vec::new();
        for (&i,js) in &options{
            for &j in js{
                let mut valid=true;
                for (&x,&count) in &a[&i].neighbours{
                    let mut found=false;
                    for &y in &options[&x]{
                        if work>=limit{return Err("alignment work budget exceeded".into());}work+=1;
                        if b[&j].neighbours.get(&y)==Some(&count){found=true;break;}
                    }
                    if !found{valid=false;break;}
                }
                if !valid{remove.push((i,j));}
            }
        }
        // A singleton owns its reference face in every possible bijection.
        // Propagate that constraint without guessing unresolved assignments.
        let mut owners=BTreeMap::new();
        for (&i,js) in &options{
            if js.len()==1{
                let j=*js.first().ok_or("empty candidate set")?;
                if owners.insert(j,i).is_some(){return Err("non-bijective label mapping".into());}
            }
        }
        for (&i,js) in &options{
            for &j in js{
                if work>=limit{return Err("alignment work budget exceeded".into());}
                work+=1;
                if owners.get(&j).is_some_and(|&owner|owner!=i){remove.push((i,j));}
            }
        }
        // The inverse constraint is equally necessary: every reference
        // face must be covered, and a reference with one possible source
        // forces that source's assignment.
        let mut inverse=BTreeMap::<u64,(u64,usize)>::new();
        for (&i,js) in &options{
            for &j in js{
                if work>=limit{return Err("alignment work budget exceeded".into());}
                work+=1;
                let entry=inverse.entry(j).or_insert((i,0));
                entry.1+=1;
            }
        }
        if inverse.len()!=b.len(){return Err("uncovered reference face".into());}
        let mut forced=BTreeMap::new();
        for (&j,&(i,n)) in &inverse{
            if n==1&&forced.insert(i,j).is_some(){
                return Err("multiple reference faces require the same source".into());
            }
        }
        for (&i,&j) in &forced{
            for &other in &options[&i]{
                if work>=limit{return Err("alignment work budget exceeded".into());}
                work+=1;
                if other!=j{remove.push((i,other));}
            }
        }
        if remove.is_empty(){break;}
        for (i,j) in remove{
            let row=options.get_mut(&i).ok_or("missing candidate row")?;
            row.remove(&j);if row.is_empty(){return Err("adjacency incompatible".into());}
        }
    }
    let mut mapping=BTreeMap::new();let mut used=BTreeSet::new();
    for (&i,js) in &options{
        if js.len()!=1{return Err(format!("ambiguous label face {i}"));}
        let j=*js.first().ok_or("empty candidate set")?;
        if !used.insert(j){return Err("non-bijective label mapping".into());}
        mapping.insert(i,j);
    }
    for (&i,f) in &a{
        let mapped:BTreeMap<_,_>=f.neighbours.iter().map(|(x,n)|(mapping[x],*n)).collect();
        if mapped!=b[&mapping[&i]].neighbours{return Err("mapped adjacency mismatch".into());}
    }
    Ok(json!({"schema":"drafton.face-alignment.v1","case_id":case,"geometry_id":gid,
        "method":"independent_geometry_and_shared_edge_adjacency",
        "pairs":mapping.iter().map(|(&i,&j)|[i,j]).collect::<Vec<_>>()}))
}
#[cfg(test)]
mod tests{
    use super::*;
    fn row(id:u64,x:f64,neighbors:Value)->Value{json!({"face_id":id,"area_mm2":4.,"center_mm":[x,0.,0.],
        "surface_kind":"plane","edge_count":4,"neighbours":neighbors})}
    fn reference(rows:Value)->Value{json!({"schema":"drafton.label-face-signatures.v1","case_id":"part","units":"mm","faces":rows})}
    #[test]
    fn order_independent_mapping_and_bad_reference(){
        let s=json!([row(10,1.,json!([[20,1]])),row(20,2.,json!([[10,1]]))]);
        let r=reference(json!([row(0,2.,json!([[1,1]])),row(1,1.,json!([[0,1]]))]));
        assert_eq!(align(&s,&r,"part",1,100).unwrap()["pairs"],json!([[10,1],[20,0]]));
        assert!(align(&s,&r,"other",1,100).is_err());
        assert!(align(&s,&r,"part",1,0).is_err());
        let mut bad=r.clone();bad["faces"][0]["neighbours"]=json!([]);
        assert!(align(&s,&bad,"part",1,100).is_err());
        let mut bad=r.clone();bad["faces"][0]["center_mm"][0]=json!(100.);
        assert!(align(&s,&bad,"part",1,100).is_err());
    }
    #[test]
    fn singleton_bijection_resolves_overlapping_geometry_candidates(){
        let s=json!([row(10,0.,json!([])),row(20,0.0000015,json!([]))]);
        let r=reference(json!([row(0,0.00000075,json!([])),row(1,0.000002,json!([]))]));
        assert_eq!(align(&s,&r,"part",1,100).unwrap()["pairs"],json!([[10,0],[20,1]]));
    }
    #[test]
    fn rejects_uncovered_reference_even_when_every_source_has_candidates(){
        let s=json!([row(10,0.,json!([])),row(20,0.,json!([]))]);
        let r=reference(json!([row(0,0.,json!([])),row(1,0.0000005,json!([]))]));
        // Both reference faces are covered but the mapping is ambiguous.
        assert!(align(&s,&r,"part",1,100).is_err());
        let s=json!([row(10,0.,json!([])),row(20,0.0000002,json!([])),row(30,0.0000004,json!([]))]);
        let r=reference(json!([row(0,0.,json!([])),row(1,0.0000005,json!([])),row(2,1.,json!([]))]));
        assert_eq!(align(&s,&r,"part",1,100).unwrap_err(),"uncovered reference face");
    }
    #[test]
    fn rejects_two_exclusive_references_for_one_source(){
        let s=json!([row(10,0.,json!([])),row(20,1.,json!([])),row(30,1.,json!([]))]);
        let r=reference(json!([row(0,0.,json!([])),row(1,0.0000005,json!([])),row(2,1.,json!([]))]));
        assert_eq!(align(&s,&r,"part",1,100).unwrap_err(),"multiple reference faces require the same source");
    }
    #[test]
    fn identical_signatures_remain_ambiguous(){
        let s=json!([row(10,1.,json!([[20,1]])),row(20,1.,json!([[10,1]]))]);
        let r=reference(json!([row(0,1.,json!([[1,1]])),row(1,1.,json!([[0,1]]))]));
        assert!(align(&s,&r,"part",1,100).is_err());
    }
}
