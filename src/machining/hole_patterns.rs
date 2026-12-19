//! Geometric hole-pattern hypotheses from verified native bore instances.
//! No guessing missing members, no cross-solid or cross-mouth grouping.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId};
use crate::topology::brep_aag::{BrepAag,AnalyticSurface,EdgeTopology};
use crate::machining::feature_instances::{Inventory,Family,RelationKind,Disposition};
use serde_json::Value;
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
enum BoreKind{Through,Blind}
#[derive(Clone,Debug)]
struct Hole{instance:usize,face:TopologyId,solid:TopologyId,host:TopologyId,kind:BoreKind,
    center:[f64;3],normal:[f64;3],diameter:f64,depth:f64,tol:f64}
#[derive(Clone,Debug,PartialEq)]
pub enum Layout{
    Linear{pitch:f64},
    Rectangular{rows:usize,columns:usize,pitch:[f64;2]},
    Circular{center:[f64;3],pitch_circle_diameter:f64,angle_deg:f64},
}
impl Layout{pub fn label(&self)->&'static str{match self{Self::Linear{..}=>"直线孔阵列",Self::Rectangular{..}=>"矩形孔阵列",Self::Circular{..}=>"圆周孔阵列"}}}
#[derive(Clone,Debug)]
pub struct Pattern{pub host:TopologyId,pub members:Vec<usize>,pub faces:Vec<TopologyId>,pub layout:Layout,pub diameter:f64,pub depth:f64}
#[derive(Clone,Debug,Default)]
pub struct Patterns{pub groups:Vec<Pattern>,pub skipped:usize,pub complete:bool}
fn sub(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]-b[i])}
fn add(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]+b[i])}
fn mul(a:[f64;3],v:f64)->[f64;3]{a.map(|x|x*v)}
fn dot(a:[f64;3],b:[f64;3])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn cross(a:[f64;3],b:[f64;3])->[f64;3]{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn norm(a:[f64;3])->f64{a[0].hypot(a[1]).hypot(a[2])}
fn unit(a:[f64;3])->Option<[f64;3]>{let n=norm(a);(n.is_finite()&&n>0.0).then(||a.map(|v|v/n))}
fn scalar(v:&Value,k:&str)->Option<f64>{v.get(k)?.as_f64().filter(|x|x.is_finite()&&*x>0.0)}
fn vector(v:&Value,k:&str)->Option<[f64;3]>{let a=v.get(k)?.as_array()?;if a.len()!=3{return None;}let r=[a[0].as_f64()?,a[1].as_f64()?,a[2].as_f64()?];r.iter().all(|x|x.is_finite()).then_some(r)}
fn parallel(a:[f64;3],b:[f64;3])->bool{(dot(a,b).abs()-1.0).abs()<=1e-8}
fn mouth(brep:&BRepTopology,g:&BrepAag,face:TopologyId,center:[f64;3],axis:[f64;3],radius:f64,tol:f64,scale:f64)->Option<(TopologyId,[f64;3])>{
    let mut result=Vec::new();
    let node=g.nodes().get(&face)?;
    for (&host,edges) in g.neighbours().get(&face)?{
        let h=g.nodes().get(&host)?;
        if h.solids!=node.solids||h.shells!=node.shells||!h.closed_solid||
            g.has_ambiguous_boundary(host)||edges.len()!=1{continue;}
        let Some(AnalyticSurface::Plane{origin,normal})=h.analytic else{continue;};
        if !parallel(axis,normal)||dot(sub(center,mul(origin,scale)),normal).abs()>tol{continue;}
        let Some(e)=g.edge(brep,edges[0])else{continue;};
        let CurveGeometry::Circle{center:c,axis:a,radius:r, ..}=&e.curve else{continue;};
        let Some(a)=unit(a.0)else{continue;};
        if !e.is_closed||!e.tolerance.is_finite()||e.tolerance<0.0||e.tolerance*scale>tol||
            !parallel(a,axis)||norm(sub(mul(c.0,scale),center))>tol||
            !r.is_finite()||(*r*scale-radius).abs()>tol||
            !e.range.start.is_finite()||!e.range.end.is_finite()||
            ((e.range.end-e.range.start).abs()-std::f64::consts::TAU).abs()>1e-6{continue;}
        if !g.edges().get(&e.id).is_some_and(|a|a.topology==EdgeTopology::Manifold){continue;}
        // Explicit inner wire on the mouth plane: disk caps and outer rims
        // cannot serve as entrances. Native open-end evidence is also required.
        let Some(f)=g.face(brep,host)else{continue;};
        let mut inner=0usize;
        for (i,w) in f.wires.iter().enumerate(){
            if f.wire_roles.get(i)!=Some(&cad_ir::topology::WireRole::Inner){continue;}
            if g.wire(brep,*w).is_some_and(|w|w.is_closed&&w.edges.as_slice()==[e.id]){inner+=1;}
        }
        if inner==1{result.push((host,normal));}
    }
    if result.len()==1{result.pop()}else{None}
}
fn holes(brep:&BRepTopology,g:&BrepAag,inv:&Inventory,scale:f64)->Vec<Hole>{
    if !inv.relations_complete||!scale.is_finite()||scale<=0.0{return Vec::new();}
    let mut blocked=BTreeSet::new();
    for r in &inv.relations{
        match r.kind{RelationKind::Contains=>{blocked.insert(r.b);},RelationKind::UnresolvedOverlap=>{blocked.insert(r.a);blocked.insert(r.b);},_=>{}}
    }
    let mut out=Vec::new();
    for (i,v) in inv.instances.iter().enumerate(){
        if inv.resolution.as_ref().and_then(|r|r.dispositions.get(i))!=Some(&Disposition::PrimaryCandidate)||blocked.contains(&i)||v.inconsistent_duplicate||v.key.family!=Family::BoreWall||v.key.defining.len()!=1{continue;}
        let p=&v.parameters;
        if p.get("interior_clear_sampled").and_then(Value::as_bool)!=Some(true){continue;}
        let kind=match p.get("bore_kind").and_then(Value::as_str){Some("through")=>BoreKind::Through,Some("flat_blind")=>BoreKind::Blind,_=>continue};
        let Some((diameter,depth,tolerance,center,axis))=scalar(p,"diameter_mm").zip(scalar(p,"axial_span_mm"))
            .zip(scalar(p,"tolerance_mm")).zip(vector(p,"center_mm")).zip(vector(p,"axis").and_then(unit))
            .map(|((((d,l),t),c),a)|(d,l,t,c,a))else{continue;};
        let tol=tolerance*4.0;
        if !tol.is_finite()||tol>=diameter.min(depth)*0.005{continue;}
        let Some(ends)=p.get("end_conditions").and_then(Value::as_array)else{continue;};
        if ends.len()!=2{continue;}
        let labels=[ends[0].as_str(),ends[1].as_str()];
        let valid=match kind{BoreKind::Through=>labels==[Some("open");2],BoreKind::Blind=>
            labels==[Some("open"),Some("flat_cap")]||labels==[Some("flat_cap"),Some("open")]};
        if !valid{continue;}
        let face=v.key.defining[0];
        let Some(AnalyticSurface::Cylinder{origin,axis:carrier,radius})=g.nodes().get(&face).and_then(|n|n.analytic)else{continue;};
        if !parallel(axis,carrier)||(radius*2.0*scale-diameter).abs()>tol||norm(cross(sub(center,mul(origin,scale)),axis))>tol{continue;}
        for end in 0..2{
            if labels[end]!=Some("open"){continue;}
            let entry=add(center,mul(axis,if end==0{-depth*0.5}else{depth*0.5}));
            if let Some((host,normal))=mouth(brep,g,face,entry,axis,diameter*0.5,tol,scale){
                out.push(Hole{instance:i,face,solid:v.key.solid,host,kind,center:entry,normal,diameter,depth,tol});
            }
        }
    }
    out
}
fn equivalent(a:&Hole,b:&Hole)->bool{
    let t=a.tol.min(b.tol);
    (a.diameter-b.diameter).abs()<=t&&(a.depth-b.depth).abs()<=t&&parallel(a.normal,b.normal)
}
fn evenly_spaced(mut values:Vec<f64>,tol:f64)->Option<f64>{
    if values.len()<2||!tol.is_finite()||tol<=0.0||values.iter().any(|v|!v.is_finite()){return None;}
    values.sort_by(f64::total_cmp);
    let pitch=(values[values.len()-1]-values[0])/(values.len()-1) as f64;
    if !pitch.is_finite()||pitch<=tol*100.0{return None;}
    values.iter().enumerate().all(|(i,v)|(*v-values[0]-pitch*i as f64).abs()<=tol).then_some(pitch)
}
#[cfg(test)]
#[test]
fn array_pitch_rejects_missing_station_and_invalid_coordinates(){
    assert_eq!(evenly_spaced(vec![0.,2.,4.,6.],1e-7),Some(2.));
    assert!(evenly_spaced(vec![0.,2.,6.],1e-7).is_none());
    assert!(evenly_spaced(vec![0.,f64::NAN,4.],1e-7).is_none());
    assert!(coordinates(&[0.,2.,f64::INFINITY],1e-7).is_none());
}
fn coordinates(values:&[f64],tol:f64)->Option<(Vec<usize>,usize,f64)>{
    if !tol.is_finite()||tol<=0.0||values.iter().any(|v|!v.is_finite()){return None;}
    let mut ordered=values.to_vec();ordered.sort_by(f64::total_cmp);
    let mut levels=Vec::<f64>::new();
    for x in ordered{if levels.last().is_none_or(|v|(x-v).abs()>tol){levels.push(x);}}
    let pitch=evenly_spaced(levels.clone(),tol)?;
    let indices=values.iter().map(|v|{
        let i=((v-levels[0])/pitch).round();
        if i<0.0||i>=levels.len() as f64||(v-levels[0]-i*pitch).abs()>tol{return None;}
        Some(i as usize)
    }).collect::<Option<Vec<_>>>()?;
    Some((indices,levels.len(),pitch))
}
fn layout(points:&[[f64;3]],normal:[f64;3],diameter:f64,tol:f64)->Option<Layout>{
    let n=points.len();if n<3||n>128||!tol.is_finite()||tol<=0.0||!diameter.is_finite()||diameter<=0.0{return None;}
    let normal=unit(normal)?;
    let origin=points[0];let p:Vec<_>=points.iter().map(|&x|sub(x,origin)).collect();
    if p.iter().any(|&x|x.iter().any(|v|!v.is_finite())||dot(x,normal).abs()>tol){return None;}
    let mut closest=None::<(f64,[f64;3])>;
    for i in 0..n{for j in i+1..n{
        let delta=sub(p[j],p[i]);let d=sub(delta,mul(normal,dot(delta,normal)));let l=norm(d);
        if !l.is_finite()||l<=diameter+tol{return None;}
        if closest.is_none_or(|(v,_)|l<v){closest=Some((l,d));}
    }}
    // Project the shortest displacement onto the host plane before constructing
    // the layout frame. Small admissible axial errors must not tilt the grid.
    let d=closest?.1;
    let x=unit(sub(d,mul(normal,dot(d,normal))))?;
    let y=unit(cross(normal,x))?;
    let u:Vec<_>=p.iter().map(|&v|dot(v,x)).collect();let v:Vec<_>=p.iter().map(|&v|dot(v,y)).collect();
    if v.iter().all(|&v|v.abs()<=tol){
        return evenly_spaced(u,tol).map(|pitch|Layout::Linear{pitch});
    }
    if let (Some((a,cols,px)),Some((b,rows,py)))=(coordinates(&u,tol),coordinates(&v,tol)){
        let occupied:BTreeSet<_>=a.into_iter().zip(b).collect();
        if rows>=2&&cols>=2&&rows.checked_mul(cols)==Some(n)&&occupied.len()==n{
            return Some(Layout::Rectangular{rows,columns:cols,pitch:[px,py]});
        }
    }
    // Three non-collinear points always admit a circle: require at least four
    // and verify a complete equal-angle orbit. A full rectangular grid takes priority.
    if n<4{return None;}
    // Fit the orbit in the host plane, not through out-of-plane tolerance noise.
    let p:Vec<_>=p.iter().map(|&q|sub(q,mul(normal,dot(q,normal)))).collect();
    let a=*p.iter().max_by(|a,b|norm(**a).total_cmp(&norm(**b)))?;
    let b=*p.iter().max_by(|b,c|norm(cross(a,**b)).total_cmp(&norm(cross(a,**c))))?;
    let k=cross(a,b);let k2=dot(k,k);
    if k2.sqrt()<=tol*norm(a)*100.0{return None;}
    let c=mul(add(mul(cross(b,k),dot(a,a)),mul(cross(k,a),dot(b,b))),0.5/k2);
    let radius=norm(c);
    if !radius.is_finite()||radius<=tol*100.0||p.iter().any(|&q|(norm(sub(q,c))-radius).abs()>tol){return None;}
    let mut angles:Vec<_>=p.iter().map(|&q|{let r=sub(q,c);dot(r,y).atan2(dot(r,x)).rem_euclid(std::f64::consts::TAU)}).collect();
    angles.sort_by(f64::total_cmp);
    let step=std::f64::consts::TAU/n as f64;
    if (0..n).any(|i|{let next=if i+1==n{angles[0]+std::f64::consts::TAU}else{angles[i+1]};
        (next-angles[i]-step).abs()*radius>tol}){return None;}
    Some(Layout::Circular{center:add(origin,c),pitch_circle_diameter:2.0*radius,angle_deg:step.to_degrees()})
}
pub fn recognize(brep:&BRepTopology,g:&BrepAag,inv:&Inventory,scale:f64)->Patterns{
    let complete=scale.is_finite()&&scale>0.0&&inv.producers_complete&&inv.relations_complete&&inv.resolution.as_ref().is_some_and(|r|r.complete&&r.dispositions.len()==inv.instances.len());
    if !complete{return Patterns::default();}
    let mut out=Patterns{complete:true,..Patterns::default()};
    let holes=holes(brep,g,inv,scale);
    let mut hosts=BTreeMap::<(TopologyId,TopologyId,BoreKind),Vec<Hole>>::new();
    for h in holes{hosts.entry((h.solid,h.host,h.kind)).or_default().push(h);}
    let mut seen=BTreeSet::new();
    // Bound quadratic work; never publish partial groups if the budget fails.
    let mut work=0usize;
    for (_,group) in hosts{
        if group.len()>128||work.saturating_add(group.len().saturating_mul(group.len()))>500_000{
            return Patterns{complete:false,..Patterns::default()};
        }
        work+=group.len()*group.len();
        let mut eq=vec![Vec::<usize>::new();group.len()];
        for i in 0..group.len(){for j in i+1..group.len(){
            if equivalent(&group[i],&group[j]){eq[i].push(j);eq[j].push(i);}
        }}
        let mut assigned=BTreeSet::new();
        for i in 0..group.len(){
            if assigned.contains(&i){continue;}
            let mut pending=vec![i];let mut members=Vec::new();
            while let Some(j)=pending.pop(){if assigned.insert(j){members.push(j);pending.extend(eq[j].iter().copied());}}
            members.sort_unstable();
            // A tolerance-connected cluster must be a clique. Do not split
            // it arbitrarily and silently accept a competing subcluster.
            if members.iter().any(|&j|eq[j].len()+1!=members.len()){out.skipped+=1;continue;}
            if members.len()<3{continue;}
            let mut instance_ids:Vec<_>=members.iter().map(|&j|group[j].instance).collect();instance_ids.sort_unstable();instance_ids.dedup();
            if instance_ids.len()!=members.len()||seen.contains(&instance_ids){continue;}
            let points:Vec<_>=members.iter().map(|&j|group[j].center).collect();
            let tolerance=members.iter().map(|&j|group[j].tol).fold(f64::INFINITY,f64::min);
            let largest=members.iter().map(|&j|group[j].diameter).fold(0.0_f64,f64::max);
            let Some(layout)=layout(&points,group[i].normal,largest,tolerance)else{out.skipped+=1;continue;};
            seen.insert(instance_ids.clone());
            let mut faces:Vec<_>=members.iter().map(|&j|group[j].face).collect();faces.sort_unstable();
            out.groups.push(Pattern{host:group[i].host,members:instance_ids,faces,layout,diameter:group[i].diameter,depth:group[i].depth});
        }
    }
    // A through hole may have two entrances. If distinct groups claim the
    // same instance, keep neither rather than infer a preferred arrangement.
    let mut counts=BTreeMap::new();
    for p in &out.groups{for &i in &p.members{*counts.entry(i).or_insert(0usize)+=1;}}
    let before=out.groups.len();out.groups.retain(|p|p.members.iter().all(|i|counts[i]==1));
    out.skipped+=before-out.groups.len();out
}
#[cfg(test)]
mod tests{
    use super::*;
    const N:[f64;3]=[0.0,0.0,1.0];
    #[test]
    fn through_hole_two_mouths_are_deduplicated_and_inner_rim_required(){
        use cad_ir::topology::{BRepFace,BRepEdge,BRepWire,BRepShell,BRepSolid,SurfaceGeometry,
            Point3,Direction3,ParameterRange,Orientation,WireRole};
        use crate::machining::feature_instances::{Instance,InstanceKey,Relation};
        let mut edges=Vec::new();let mut wires=Vec::new();let mut faces=Vec::new();
        let mut instances=Vec::new();
        let make_edge=|id:u64,x:f64,z:f64|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Circle{center:Point3([x,0.,z]),axis:Direction3(N),radius:1., ref_dir: None},
            range:ParameterRange{start:0.,end:std::f64::consts::TAU},orientation:Orientation::Forward,tolerance:1e-7,is_closed:true};
        let make_wire=|id:u64,e:u64|BRepWire{id:TopologyId(id),edges:vec![TopologyId(e)],edge_uses:Vec::new(),is_closed:true};
        let make_face=|id:u64,ws:Vec<TopologyId>,roles:Vec<WireRole>,surface:SurfaceGeometry|BRepFace{
            id:TopologyId(id),wires:ws,wire_roles:roles,edge_curves:Vec::new(),uv_bounds:None,u_periodic:id<4,v_periodic:false,
            surface,orientation:Orientation::Forward,tolerance:1e-7,material_index:None};
        let mut lower=Vec::new();let mut upper=Vec::new();
        for i in 0..3u64{
            let x=i as f64*5.;let id=i+1;
            let e=10+i*2;edges.push(make_edge(e,x,0.));edges.push(make_edge(e+1,x,4.));
            wires.push(make_wire(100+e,e));wires.push(make_wire(101+e,e+1));
            lower.push(TopologyId(100+e));upper.push(TopologyId(101+e));
            faces.push(make_face(id,vec![TopologyId(100+e),TopologyId(101+e)],vec![WireRole::Outer;2],
                SurfaceGeometry::Cylinder{origin:Point3([x,0.,0.]),axis:Direction3(N),radius:1.}));
            instances.push(Instance{key:InstanceKey{family:Family::BoreWall,solid:TopologyId(91),
                defining:vec![TopologyId(id)],constituent:Vec::new(),hosts:Vec::new(),bottom:Vec::new()},
                parameters:serde_json::json!({"bore_kind":"through","interior_clear_sampled":true,
                    "diameter_mm":2.,"axial_span_mm":4.,"tolerance_mm":1e-7,"center_mm":[x,0.,2.],
                    "axis":N,"end_conditions":["open","open"]}),evidence:vec![i as usize],inconsistent_duplicate:false});
        }
        faces.push(make_face(20,lower,vec![WireRole::Inner;3],SurfaceGeometry::Plane{origin:Point3([0.;3]),normal:Direction3(N)}));
        faces.push(make_face(21,upper,vec![WireRole::Inner;3],SurfaceGeometry::Plane{origin:Point3([0.,0.,4.]),normal:Direction3(N)}));
        // Minimal incidence fixture, not a physically complete plate.
        let mut brep=BRepTopology{vertices:Vec::new(),edges,wires,faces,loops:Vec::new(),coedges:Vec::new(),
            shells:vec![BRepShell{id:TopologyId(90),faces:[1,2,3,20,21].into_iter().map(TopologyId).collect(),is_closed:true}],
            solids:vec![BRepSolid{id:TopologyId(91),shells:vec![TopologyId(90)]}],regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()};
        let mut inv=Inventory{instances,relations_complete:true,producers_complete:true,..Inventory::default()};
        inv.resolution=Some(crate::machining::feature_instances::resolve(&inv,500_000));
        let check=|b:&BRepTopology,i:&Inventory|recognize(b,&BrepAag::index(b).unwrap(),i,1.);
        let found=check(&brep,&inv);
        assert_eq!(found.groups.len(),1);assert_eq!(found.groups[0].members,vec![0,1,2]);
        inv.relations.push(Relation{a:0,b:1,kind:RelationKind::UnresolvedOverlap,shared:vec![]});
        assert!(check(&brep,&inv).groups.is_empty());
        inv.relations.clear();
        inv.resolution=Some(crate::machining::feature_instances::resolve(&inv,500_000));
        inv.producers_complete=false;
        assert!(!check(&brep,&inv).complete);
        assert!(check(&brep,&inv).groups.is_empty());
        inv.producers_complete=true;
        brep.faces[3].wire_roles[0]=WireRole::Outer;
        brep.faces[4].wire_roles[0]=WireRole::Outer;
        assert!(check(&brep,&inv).groups.is_empty());
    }
    #[test]
    fn linear_requires_full_equal_pitch(){
        let p=[[0.,0.,0.],[5.,0.,0.],[10.,0.,0.],[15.,0.,0.]];
        assert_eq!(layout(&p,N,2.,1e-6),Some(Layout::Linear{pitch:5.}));
        assert!(layout(&[p[0],p[1],p[3]],N,2.,1e-6).is_none());
        assert!(layout(&p,N,5.,1e-6).is_none());
    }
    #[test]
    fn rectangular_requires_complete_unique_cells(){
        let p:Vec<_>=(0..3).flat_map(|i|(0..2).map(move|j|[i as f64*8.,j as f64*4.,0.])).collect();
        assert!(matches!(layout(&p,N,2.,1e-6),Some(Layout::Rectangular{rows:3,columns:2,..})));
        assert!(layout(&p[..5],N,2.,1e-6).is_none());
        let mut q=p.clone();q[5]=q[0];assert!(layout(&q,N,2.,1e-6).is_none());
    }
    #[test]
    fn circular_requires_full_even_orbit_and_coplanarity(){
        let p:Vec<_>=(0..6).map(|i|{let a=i as f64*std::f64::consts::TAU/6.;[10.+8.*a.cos(),20.+8.*a.sin(),3.]}).collect();
        let Some(Layout::Circular{center,pitch_circle_diameter,angle_deg})=layout(&p,N,2.,1e-6)else{panic!("missing circle");};
        assert!(norm(sub(center,[10.,20.,3.]))<1e-6);assert!((pitch_circle_diameter-16.).abs()<1e-6);assert!((angle_deg-60.).abs()<1e-9);
        assert!(layout(&p[..5],N,2.,1e-6).is_none());
        let mut q=p.clone();q[1][2]+=0.01;assert!(layout(&q,N,2.,1e-6).is_none());
    }
}
