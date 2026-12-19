//! Conservative single- and double-round-ended planar recess hypotheses.
//! CAD-IR circular carriers do not encode a complete oriented arc frame.
//! This rule verifies half-circle trims, tangent joins and depth, but does
//! not assert outward sweep, tool accessibility, or keyway function.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId,WireRole};
use crate::topology::{EdgeAdjacencyKind,brep_aag::{BrepAag,AnalyticSurface,DihedralSource}};
use super::{evidence::SupportingEvidenceRecord,recess_seed::RecessFloorCandidate};
use super::planar_recess::{sub,dot,cross,norm,unit,parallel,near,plane,clean,edge_points,exact_inner,rectangle,neighbour};
#[derive(Clone,Copy,Debug)]
struct ArcRim{center:[f64;3],radius:f64,vertices:[TopologyId;2]}
#[derive(Clone,Debug)]
struct Candidate{
    floor:TopologyId, walls:Vec<TopologyId>, host:TopologyId, ends:Vec<TopologyId>, opening:Option<TopologyId>,
    lower:Vec<TopologyId>, upper:Vec<TopologyId>, width:f64, straight:f64, depth:f64,
}
fn add(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]+b[i])}
fn mul(a:[f64;3],s:f64)->[f64;3]{a.map(|v|v*s)}
fn four_edges(b:&BRepTopology,g:&BrepAag,id:TopologyId)->Option<Vec<TopologyId>>{
    let n=g.nodes().get(&id)?;
    let f=g.face(b,id)?;
    if !n.trim.has_one_closed_outer()||n.trim.inner!=0||f.wires.len()!=1||
        f.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
    let w=g.wire(b,f.wires[0])?;
    let set:BTreeSet<_>=w.edges.iter().copied().collect();
    if !w.is_closed||w.edges.len()!=4||set.len()!=4||g.face_edges(id).len()!=4||
        set!=g.face_edges(id).iter().copied().collect::<BTreeSet<_>>(){return None;}
    Some(w.edges.clone())
}
fn half_circle(b:&BRepTopology,g:&BrepAag,id:TopologyId,axis:[f64;3],t:f64)->Option<ArcRim>{
    if !t.is_finite()||t<=0.0{return None;}
    let e=g.edge(b,id)?;
    if !g.edges().get(&id).is_some_and(|e|e.analytic_valid){return None;}
    let CurveGeometry::Circle{center,axis:a,radius, ..}=&e.curve else{return None;};
    let a=unit(a.0)?;
    if !parallel(a,axis)||e.is_closed||e.vertices.len()!=2||e.vertices[0]==e.vertices[1]||
        !e.tolerance.is_finite()||e.tolerance<0.0||e.tolerance>t||
        !radius.is_finite()||*radius<=100.*t||center.0.iter().any(|v|!v.is_finite())||
        !e.range.start.is_finite()||!e.range.end.is_finite()||
        !near(e.range.end-e.range.start,std::f64::consts::PI,1e-6){return None;}
    let mut points=[[0.;3];2];
    for (i,&id) in e.vertices.iter().enumerate(){
        let v=g.vertex(b,id)?;
        if !v.tolerance.is_finite()||v.tolerance<0.0||v.tolerance>t||v.point.0.iter().any(|x|!x.is_finite()){return None;}
        points[i]=v.point.0;
        let r=sub(v.point.0,center.0);
        if dot(r,axis).abs()>t||!near(norm(r),*radius,t){return None;}
    }
    if norm(add(sub(points[0],center.0),sub(points[1],center.0)))>2.0*t{return None;}
    Some(ArcRim{center:center.0,radius:*radius,vertices:[e.vertices[0],e.vertices[1]]})
}
fn outer_edge(b:&BRepTopology,g:&BrepAag,face:TopologyId,edge:TopologyId)->bool{
    let Some(f)=g.face(b,face)else{return false;};
    if !g.nodes().get(&face).is_some_and(|n|n.trim.has_one_closed_outer()){return false;}
    f.wires.iter().enumerate().filter(|(i,w)|f.wire_roles.get(*i)==Some(&WireRole::Outer)&&
        g.wire(b,**w).is_some_and(|w|w.is_closed&&w.edges.iter().filter(|&&e|e==edge).count()==1)).count()==1
}
fn same_vertices(a:[TopologyId;2],b:[TopologyId;2])->bool{a==b||a==[b[1],b[0]]}
fn at_end(b:&BRepTopology,g:&BrepAag,edge:TopologyId,o:[f64;3],axis:[f64;3],z:f64,t:f64)->Option<TopologyId>{
    let pts=edge_points(b,g,edge,t)?;
    let mut matches=pts.iter().filter(|(_,p)|near(dot(sub(*p,o),axis),z,t));
    let id=matches.next()?.0;
    if matches.next().is_some(){return None;}Some(id)
}
fn verify(b:&BRepTopology,g:&BrepAag,c:&RecessFloorCandidate)->Option<Candidate>{
    use EdgeAdjacencyKind::{Concave,Convex,Smooth};
    if !c.width.is_finite()||!c.common_length.is_finite()||c.width<=0.||c.common_length<=0.{return None;}
    if c.walls[0]==c.walls[1]||c.walls.contains(&c.floor){return None;}
    let floor=c.floor;let f=plane(g,floor)?;let a=plane(g,c.walls[0])?;let d=plane(g,c.walls[1])?;
    if !clean(g,floor,floor)||!parallel(a.normal,d.normal)||dot(f.normal,a.normal).abs()>1e-6{return None;}
    let x=a.normal;let y=unit(cross(f.normal,x))?;let o=f.origin;
    let mut t=1e-8_f64;
    for id in [floor,c.walls[0],c.walls[1]]{
        let n=g.nodes().get(&id)?;
        if !clean(g,id,floor)||!n.tolerance.is_finite()||n.tolerance<0.0{return None;}
        t=t.max(n.tolerance);
        for &e in g.face_edges(id){
            let edge=g.edge(b,e)?;
            if !edge.tolerance.is_finite()||edge.tolerance<0.0{return None;}
            t=t.max(edge.tolerance);
            for &v in &edge.vertices{
                let v=g.vertex(b,v)?;
                if !v.tolerance.is_finite()||v.tolerance<0.0{return None;}
                t=t.max(v.tolerance);
            }
        }
    }
    t*=4.;
    if !t.is_finite()||t>=c.width.min(c.common_length)*0.005{return None;}
    let rim_edges=four_edges(b,g,floor)?;
    if c.rims[0]==c.rims[1]||c.rims.iter().any(|e|!rim_edges.contains(e)){return None;}
    let rails=[edge_points(b,g,c.rims[0],t)?,edge_points(b,g,c.rims[1],t)?];
    let mut ends=[[TopologyId(0);2];2]; // indexed by axial end, then side
    let mut ys=[0.;2];let mut xs=[0.;2];
    for side in 0..2{
        if neighbour(g,floor,c.rims[side],Concave)!=Some(c.walls[side]){return None;}
        let mut pts=rails[side];pts.sort_by(|a,b|dot(sub(a.1,o),y).total_cmp(&dot(sub(b.1,o),y)));
        let xx=dot(sub(pts[0].1,o),x);xs[side]=xx;
        for end in 0..2{
            let pt=pts[end].1;let yy=dot(sub(pt,o),y);
            if dot(sub(pt,o),f.normal).abs()>t||!near(dot(sub(pt,o),x),xx,t){return None;}
            if side==0{ys[end]=yy;}else if !near(ys[end],yy,t){return None;}
            ends[end][side]=pts[end].0;
        }
    }
    let width=(xs[1]-xs[0]).abs();let straight=ys[1]-ys[0];
    if !near(width,c.width,t)||!near(straight,c.common_length,t)||width<=100.*t||straight<=100.*t{return None;}
    let mut bottom=[None;2];let mut curved=[None;2];let mut openings=[None;2];
    for &e in &rim_edges{
        if c.rims.contains(&e){continue;}
        if let Some(pts)=edge_points(b,g,e,t){
            let end=(0..2).find(|&i|same_vertices([pts[0].0,pts[1].0],ends[i]))?;
            let face=neighbour(g,floor,e,Convex)?;
            let p=plane(g,face)?;
            if !clean(g,face,floor)||g.nodes()[&face].tolerance>t||!parallel(p.normal,y)||
                !near(dot(sub(p.origin,o),y),ys[end],t)||!outer_edge(b,g,face,e)||
                openings[end].replace(face).is_some(){return None;}
            continue;
        }
        let arc=half_circle(b,g,e,f.normal,t)?;
        let end=(0..2).find(|&i|same_vertices(arc.vertices,ends[i]))?;
        if !near(arc.radius,width*0.5,t)||!near(dot(sub(arc.center,o),x),(xs[0]+xs[1])*0.5,t)||
            !near(dot(sub(arc.center,o),y),ys[end],t)||dot(sub(arc.center,o),f.normal).abs()>t{return None;}
        let face=neighbour(g,floor,e,Concave)?;
        if !clean(g,face,floor)||g.nodes()[&face].tolerance>t{return None;}
        let AnalyticSurface::Cylinder{origin,axis,radius}=g.nodes()[&face].analytic? else{return None;};
        if !parallel(axis,f.normal)||!near(radius,arc.radius,t)||norm(cross(sub(arc.center,origin),axis))>t{return None;}
        if bottom[end].replace((e,arc)).is_some()||curved[end].replace(face).is_some(){return None;}
    }
    let arc_count=curved.iter().flatten().count();
    if arc_count==0||(0..2).any(|i|curved[i].is_some()==openings[i].is_some()){return None;}
    let owned:BTreeSet<_>=[floor,c.walls[0],c.walls[1]].into_iter().chain(curved.iter().flatten().copied()).collect();
    if owned.len()!=3+arc_count||openings.iter().flatten().any(|id|owned.contains(id)){return None;}
    let first=rectangle(b,g,c.walls[0],o,[y,f.normal],t)?;
    let z=if near(first.bounds[1][0],0.,t)&&first.bounds[1][1]>100.*t{f.normal}
        else if near(first.bounds[1][1],0.,t)&&first.bounds[1][0]< -100.*t{mul(f.normal,-1.)}else{return None;};
    let depth=first.bounds[1][1]-first.bounds[1][0];
    if !depth.is_finite()||depth<=100.*t||t>=depth*0.005{return None;}
    let mut vertical=[[TopologyId(0);2];2];let mut upper=Vec::new();let mut host=None;
    for side in 0..2{
        let wall=c.walls[side];let r=rectangle(b,g,wall,o,[y,z],t)?;
        if !near(r.bounds[0][0],ys[0],t)||!near(r.bounds[0][1],ys[1],t)||!near(r.bounds[1][0],0.,t)||
            !near(r.bounds[1][1],depth,t)||r.edges[2]!=c.rims[side]{return None;}
        for end in 0..2{
            let edge=r.edges[end];
            if let Some(face)=curved[end]{
                if neighbour(g,wall,edge,Smooth)!=Some(face){return None;}
            }else{
                let face=openings[end]?;
                if neighbour(g,wall,edge,Convex)!=Some(face)||!outer_edge(b,g,face,edge){return None;}
            }
            if at_end(b,g,edge,o,z,0.,t)!=Some(ends[end][side]){return None;}
            vertical[end][side]=edge;
        }
        let h=neighbour(g,wall,r.edges[3],Convex)?;
        if host.is_some_and(|old|old!=h){return None;}host=Some(h);upper.push(r.edges[3]);
    }
    let host=host?;
    if owned.contains(&host)||openings.contains(&Some(host))||!clean(g,host,floor)||g.nodes()[&host].tolerance>t||!g.nodes()[&host].trim.has_one_closed_outer(){return None;}
    let hp=plane(g,host)?;
    if !parallel(hp.normal,z)||!near(dot(sub(hp.origin,o),z),depth,t){return None;}
    for end in 0..2{
        let Some(face)=curved[end]else{continue;};let rim=bottom[end]?;let edges=four_edges(b,g,face)?;
        if !edges.contains(&rim.0)||vertical[end].iter().any(|e|!edges.contains(e))||vertical[end][0]==vertical[end][1]{return None;}
        let top=edges.iter().copied().find(|e|*e!=rim.0&&!vertical[end].contains(e))?;
        if neighbour(g,face,top,Convex)!=Some(host){return None;}
        let arc=half_circle(b,g,top,z,t)?;
        if !near(arc.radius,rim.1.radius,t)||norm(sub(arc.center,add(rim.1.center,mul(z,depth))))>t{return None;}
        let vertices=[at_end(b,g,vertical[end][0],o,z,depth,t)?,at_end(b,g,vertical[end][1],o,z,depth,t)?];
        if !same_vertices(vertices,arc.vertices){return None;}
        upper.push(top);
    }
    if upper.iter().copied().collect::<BTreeSet<_>>().len()!=2+arc_count{return None;}
    let opening=openings.into_iter().flatten().next();
    if opening.is_none(){
        if !exact_inner(b,g,host,&upper){return None;}
    }else if !upper.iter().all(|&e|outer_edge(b,g,host,e)){return None;}
    let mut walls=vec![c.walls[0],c.walls[1]];walls.extend(curved.iter().flatten().copied());walls.sort_unstable();
    let mut lower=rim_edges;lower.sort_unstable();upper.sort_unstable();
    Some(Candidate{floor,walls,host,ends:curved.into_iter().flatten().collect(),opening,lower,upper,width,straight,depth})
}

#[derive(Debug)]
struct Through {
    sides:[TopologyId;2],ends:[TopologyId;2],hosts:[TopologyId;2],
    rims:[Vec<TopologyId>;2],width:f64,straight:f64,thickness:f64,
}
// A through opening has no floor. Both mouths must be complete inner
// wires on distinct parallel host faces, sharing the same four wall faces.
fn through(b:&BRepTopology,g:&BrepAag,a:TopologyId)->Option<Through>{
    use EdgeAdjacencyKind::{Smooth,Convex};
    let pa=plane(g,a)?;
    if !clean(g,a,a){return None;}
    let edges=four_edges(b,g,a)?;
    let mut ends=Vec::new();let mut hosts=Vec::new();
    for e in edges{
        if let Some(id)=neighbour(g,a,e,Smooth){
            let AnalyticSurface::Cylinder{..}=g.nodes().get(&id)?.analytic? else{return None;};
            ends.push(id);
        }else{
            let id=neighbour(g,a,e,Convex)?;plane(g,id)?;hosts.push(id);
        }
    }
    if ends.len()!=2||hosts.len()!=2||ends[0]==ends[1]||hosts[0]==hosts[1]{return None;}
    let AnalyticSurface::Cylinder{axis:z,..}=g.nodes().get(&ends[0])?.analytic? else{return None;};
    let ph=plane(g,hosts[0])?;let ph1=plane(g,hosts[1])?;
    if !parallel(ph.normal,z)||!parallel(ph1.normal,z)||dot(pa.normal,z).abs()>1e-6{return None;}
    let y=unit(cross(z,pa.normal))?;
    let mut other=None;
    for &id in g.neighbours().get(&ends[0])?.keys(){
        if id==a||hosts.contains(&id)||ends.contains(&id){continue;}
        if g.pair_kind(ends[0],id)==Smooth&&g.pair_kind(ends[1],id)==Smooth{
            if other.replace(id).is_some(){return None;}
        }
    }
    let c=other?;
    if a>=c{return None;} // canonical side pair
    let pc=plane(g,c)?;
    if !parallel(pa.normal,pc.normal){return None;}
    let width=dot(sub(pc.origin,pa.origin),pa.normal).abs();
    let mut t=1e-8_f64;
    for id in [a,c,ends[0],ends[1],hosts[0],hosts[1]]{
        if !clean(g,id,a){return None;}
        t=t.max(g.nodes()[&id].tolerance);
        // Include only the local wall boundaries; host exterior size is irrelevant.
        if hosts.contains(&id){continue;}
        for &e in g.face_edges(id){
            let edge=g.edge(b,e)?;
            if !edge.tolerance.is_finite()||edge.tolerance<0.{return None;}t=t.max(edge.tolerance);
            for &v in &edge.vertices{let tol=g.vertex(b,v)?.tolerance;if !tol.is_finite()||tol<0.{return None;}t=t.max(tol);}
        }
    }
    t*=4.;
    if !width.is_finite()||!t.is_finite()||width<=200.*t{return None;}
    let ra=rectangle(b,g,a,pa.origin,[y,z],t)?;
    let rc=rectangle(b,g,c,pa.origin,[y,z],t)?;
    if (0..2).any(|i|(0..2).any(|j|!near(ra.bounds[i][j],rc.bounds[i][j],t))){return None;}
    let straight=ra.bounds[0][1]-ra.bounds[0][0];let thickness=ra.bounds[1][1]-ra.bounds[1][0];
    if straight<=200.*t||thickness<=200.*t{return None;}
    let ends=[neighbour(g,a,ra.edges[0],Smooth)?,neighbour(g,a,ra.edges[1],Smooth)?];
    let hosts=[neighbour(g,a,ra.edges[2],Convex)?,neighbour(g,a,ra.edges[3],Convex)?];
    if ends[0]==ends[1]||hosts[0]==hosts[1]{return None;}
    let mut rims=[Vec::new(),Vec::new()];
    for i in 0..2{
        if neighbour(g,c,rc.edges[i],Smooth)!=Some(ends[i])||
            neighbour(g,c,rc.edges[2+i],Convex)!=Some(hosts[i]){return None;}
        let hp=plane(g,hosts[i])?;
        if !parallel(hp.normal,z)||!near(dot(sub(hp.origin,pa.origin),z),ra.bounds[1][i],t)||
            !g.nodes()[&hosts[i]].trim.has_one_closed_outer(){return None;}
        rims[i].extend([ra.edges[2+i],rc.edges[2+i]]);
    }
    for i in 0..2{
        let end=ends[i];
        let AnalyticSurface::Cylinder{origin,axis,radius}=g.nodes().get(&end)?.analytic? else{return None;};
        if !parallel(axis,z)||!near(radius,width*0.5,t){return None;}
        let es=four_edges(b,g,end)?;
        let vertical=[ra.edges[i],rc.edges[i]];
        if !vertical.iter().all(|e|es.contains(e)){return None;}
        let mut centers=[[0.;3];2];
        for j in 0..2{
            let arc_edge=es.iter().copied().find(|e|!vertical.contains(e)&&neighbour(g,end,*e,Convex)==Some(hosts[j]))?;
            let arc=half_circle(b,g,arc_edge,z,t)?;
            let vs=[at_end(b,g,vertical[0],pa.origin,z,ra.bounds[1][j],t)?,
                at_end(b,g,vertical[1],pa.origin,z,ra.bounds[1][j],t)?];
            if !same_vertices(vs,arc.vertices)||!near(arc.radius,radius,t)||
                norm(cross(sub(arc.center,origin),axis))>t||
                !near(dot(sub(arc.center,pa.origin),y),ra.bounds[0][i],t)||
                !near(dot(sub(arc.center,pa.origin),z),ra.bounds[1][j],t){return None;}
            centers[j]=arc.center;rims[j].push(arc_edge);
        }
        if norm(sub(sub(centers[1],centers[0]),mul(z,thickness)))>t{return None;}
    }
    for i in 0..2{
        if rims[i].iter().copied().collect::<BTreeSet<_>>().len()!=4||!exact_inner(b,g,hosts[i],&rims[i]){return None;}
        rims[i].sort_unstable();
    }
    let all:BTreeSet<_>=[a,c,ends[0],ends[1],hosts[0],hosts[1]].into_iter().collect();
    if all.len()!=6{return None;}
    Some(Through{sides:[a,c],ends,hosts,rims,width,straight,thickness})
}
fn through_records(b:&BRepTopology,g:&BrepAag,scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    let mut out=Vec::new();
    for &id in g.nodes().keys(){
        let Some(v)=through(b,g,id)else{continue;};
        let dims=[v.width*scale,v.straight*scale,v.thickness*scale];
        if dims.iter().any(|x|!x.is_finite()||*x<=0.){continue;}
        let def=v.sides.to_vec();let parts=v.ends.to_vec();let hosts=v.hosts.to_vec();
        let indices=|ids:&[TopologyId]|ids.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>();
        let (Some(d),Some(p),Some(h))=(indices(&def),indices(&parts),indices(&hosts))else{continue;};
        out.push(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
            family:"native_rounded_through_slot_candidate".into(),record:serde_json::json!({
                "backend":"OCCT/CAD-IR","width_mm":dims[0],"straight_length_mm":dims[1],"thickness_mm":dims[2],
                "end_radius_mm":dims[0]*0.5,"mouth_count":2,"has_floor":false,"arc_sweep_verified":false,
                "mouth_rim_ids":v.rims.map(|r|r.iter().map(|id|id.0).collect::<Vec<_>>()),
                "scope":"two complete mouths and four continuous wall faces; outward half-circle sweep not established"}),
            defining_face_indices:d,constituent_face_indices:p,host_face_indices:h,instance_face_group_indices:Vec::new(),
            defining_faces:def,constituent_faces:parts,host_faces:hosts,instance_face_groups:Vec::new()});
    }
    out
}

pub fn records(b:&BRepTopology,g:&BrepAag,seeds:&[RecessFloorCandidate],scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    if g.source()!=DihedralSource::Occt||!scale.is_finite()||scale<=0.{return Vec::new();}
    let mut candidates=BTreeMap::<TopologyId,Option<Candidate>>::new();
    for seed in seeds{
        let Some(c)=verify(b,g,seed)else{continue;};
        candidates.entry(c.floor).and_modify(|old|{
            if old.as_ref().is_some_and(|a|a.walls!=c.walls||a.host!=c.host||a.opening!=c.opening||a.lower!=c.lower||a.upper!=c.upper){*old=None;}
        }).or_insert(Some(c));
    }
    let mut out=Vec::new();let mut counts=BTreeMap::new();
    for c in candidates.into_values().flatten(){
        let dims=[c.width*scale,c.straight*scale,c.depth*scale];
        if dims.iter().any(|x|!x.is_finite()||*x<=0.){continue;}
        let Some(floor)=g.face_index(c.floor)else{continue;};
        let hosts:Vec<_>=std::iter::once(c.host).chain(c.opening).collect();
        let Some(host_indices)=hosts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
        let Some(parts)=c.walls.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
        let family=if c.opening.is_some(){"native_rounded_blind_end_slot_candidate"}else{"native_rounded_pocket_candidate"};
        let count=counts.entry(family).or_insert(0usize);
        out.push(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:*count,
            family:family.into(),
            record:serde_json::json!({"backend":"OCCT/CAD-IR","width_mm":dims[0],"axial_span_mm":dims[1],"depth_mm":dims[2],
                "straight_length_mm":dims[1],"end_radius_mm":dims[0]*0.5,"arc_sweep_verified":false,
                "end_faces":c.ends.iter().map(|id|id.0).collect::<Vec<_>>(),"open_end_count":usize::from(c.opening.is_some()),"opening_face_ids":c.opening.into_iter().map(|id|id.0).collect::<Vec<_>>(),"floor_rim_ids":c.lower.iter().map(|id|id.0).collect::<Vec<_>>(),
                "top_rim_ids":c.upper.iter().map(|id|id.0).collect::<Vec<_>>(),
                "scope":"half-circle trim and tangent-wall candidate; axial_span_mm is straight span only; outward arc sweep and keyway use not established"}),
            defining_face_indices:vec![floor],constituent_face_indices:parts,host_face_indices:host_indices,instance_face_group_indices:Vec::new(),
            defining_faces:vec![c.floor],constituent_faces:c.walls,host_faces:hosts,instance_face_groups:Vec::new()});
        *count+=1;
    }
    let through=through_records(b,g,scale,offset+out.len());out.extend(through);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_ir::topology::{SurfaceGeometry,Point3,Direction3,ParameterRange};
    use crate::machining::test_support::{Builder,xy,yz,xz};
    fn fixture()->(BRepTopology,BrepAag,RecessFloorCandidate){fixture_kind(false)}
    fn fixture_kind(open:bool)->(BRepTopology,BrepAag,RecessFloorCandidate){
        let mut b=Builder::new();let n=[0.,0.,1.];let x=[1.,0.,0.];let y=[0.,1.,0.];
        b.face(1,n,&[xy(0,4,0,8,0)]);
        b.face(2,x,&[yz(0,0,8,0,3)]);b.face(3,x,&[yz(4,0,8,0,3)]);
        let lo=if open{0}else{-4};
        if !open{b.face(4,y,&[xz(0,0,4,0,3)]);}
        b.face(5,y,&[xz(8,0,4,0,3)]);
        if open{
            b.face(6,n,&[vec![[-2,0,3],[0,0,3],[0,8,3],[4,8,3],[4,0,3],[6,0,3],[6,12,3],[-2,12,3]]]);
            b.face(12,y,&[vec![[-2,0,-2],[6,0,-2],[6,0,3],[4,0,3],[4,0,0],[0,0,0],[0,0,3],[-2,0,3]]]);
        }else{
            b.face(6,n,&[xy(-2,6,lo,12,3),xy(0,4,0,8,3)]);
            b.face(12,y,&[xz(lo,-2,6,-2,3)]);
        }
        b.face(10,x,&[yz(-2,lo,12,-2,3)]);b.face(11,x,&[yz(6,lo,12,-2,3)]);
        b.face(13,y,&[xz(12,-2,6,-2,3)]);
        b.face(14,n,&[xy(-2,6,lo,12,-2)]);
        for (face,end) in [(4,0),(5,8)]{
            if open&&face==4{continue;}
            b.b.faces.iter_mut().find(|f|f.id==TopologyId(face)).unwrap().surface=
                SurfaceGeometry::Cylinder{origin:Point3([2.,f64::from(end),0.]),axis:Direction3(n),radius:2.};
            for z in [0,3]{
                let id=b.edge([0,end,z],[4,end,z]);
                let e=b.b.edges.iter_mut().find(|e|e.id==id).unwrap();
                e.curve=CurveGeometry::Circle{center:Point3([2.,f64::from(end),f64::from(z)]),axis:Direction3(n),radius:2., ref_dir: None};
                e.range=ParameterRange{start:0.,end:std::f64::consts::PI};
            }
        }
        let brep=b.finish();let mut g=BrepAag::index(&brep).unwrap();
        let labels=g.edges().iter().filter_map(|(&id,e)|{
            if e.faces.len()!=2{return None;}
            let kind=if e.faces.contains(&TopologyId(1))&&!e.faces.contains(&TopologyId(12)){EdgeAdjacencyKind::Concave}
                else if e.faces.iter().all(|f|(2..=5).contains(&f.0)){EdgeAdjacencyKind::Smooth}
                else{EdgeAdjacencyKind::Convex};
            Some((id,kind))
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let c=RecessFloorCandidate{floor:TopologyId(1),walls:[TopologyId(2),TopologyId(3)],
            rims:[g.shared_edges(TopologyId(1),TopologyId(2))[0],g.shared_edges(TopologyId(1),TopologyId(3))[0]],width:4.,common_length:8.};
        (brep,g,c)
    }
    fn through_fixture()->(BRepTopology,BrepAag){
        let mut b=Builder::new();let n=[0.,0.,1.];let x=[1.,0.,0.];let y=[0.,1.,0.];
        b.face(2,x,&[yz(0,0,8,0,3)]);b.face(3,x,&[yz(4,0,8,0,3)]);
        b.face(4,y,&[xz(0,0,4,0,3)]);b.face(5,y,&[xz(8,0,4,0,3)]);
        b.face(6,n,&[xy(-2,6,-4,12,3),xy(0,4,0,8,3)]);
        b.face(14,n,&[xy(-2,6,-4,12,0),xy(0,4,0,8,0)]);
        b.face(10,x,&[yz(-2,-4,12,0,3)]);b.face(11,x,&[yz(6,-4,12,0,3)]);
        b.face(12,y,&[xz(-4,-2,6,0,3)]);b.face(13,y,&[xz(12,-2,6,0,3)]);
        for (face,end) in [(4,0),(5,8)]{
            b.b.faces.iter_mut().find(|f|f.id==TopologyId(face)).unwrap().surface=
                SurfaceGeometry::Cylinder{origin:Point3([2.,f64::from(end),0.]),axis:Direction3(n),radius:2.};
            for z in [0,3]{
                let id=b.edge([0,end,z],[4,end,z]);
                let e=b.b.edges.iter_mut().find(|e|e.id==id).unwrap();
                e.curve=CurveGeometry::Circle{center:Point3([2.,f64::from(end),f64::from(z)]),axis:Direction3(n),radius:2., ref_dir: None};
                e.range=ParameterRange{start:0.,end:std::f64::consts::PI};
            }
        }
        let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
        let labels=g.edges().iter().map(|(&id,e)|(id,if e.faces.iter().all(|f|(2..=5).contains(&f.0)){
            EdgeAdjacencyKind::Smooth}else{EdgeAdjacencyKind::Convex})).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        (b,g)
    }
    #[test]
    fn through_requires_two_complete_mouths_and_no_floor(){
        let (mut b,g)=through_fixture();
        let r=records(&b,&g,&[],2.,7);
        assert_eq!(r.len(),1);
        assert_eq!(r[0].family,"native_rounded_through_slot_candidate");
        assert_eq!(r[0].record["thickness_mm"].as_f64(),Some(6.));
        assert_eq!(r[0].record["has_floor"].as_bool(),Some(false));
        assert_eq!(r[0].evidence_index,7);
        b.faces.iter_mut().find(|f|f.id==TopologyId(14)).unwrap().wire_roles[1]=WireRole::Outer;
        let mut bad=BrepAag::index(&b).unwrap();bad.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        assert!(records(&b,&bad,&[],1.,0).is_empty());
    }
    #[test]
    fn single_round_end_requires_convex_opening_and_outer_mouth(){
        let (b,mut g,c)=fixture_kind(true);
        let r=records(&b,&g,&[c.clone()],1.,0);
        assert_eq!(r.len(),1);
        assert_eq!(r[0].family,"native_rounded_blind_end_slot_candidate");
        assert_eq!(r[0].record["open_end_count"].as_u64(),Some(1));
        assert_eq!(r[0].host_faces.len(),2);
        let rim=g.shared_edges(TopologyId(1),TopologyId(12))[0];
        let mut labels=g.dihedrals().clone();labels.insert(rim,EdgeAdjacencyKind::Concave);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(records(&b,&g,&[c],1.,0).is_empty());
    }
    #[test]
    fn rounded_candidate_preserves_straight_span_without_claiming_arc_sweep(){
        let (b,g,c)=fixture();
        let r=records(&b,&g,&[c.clone(),c],2.,0);
        assert_eq!(r.len(),1);
        assert_eq!(r[0].record["width_mm"].as_f64(),Some(8.));
        assert_eq!(r[0].record["straight_length_mm"].as_f64(),Some(16.));
        assert_eq!(r[0].record["depth_mm"].as_f64(),Some(6.));
        assert_eq!(r[0].record["arc_sweep_verified"].as_bool(),Some(false));
    }
    #[test]
    fn rounded_candidate_rejects_invalid_seed_dimensions_and_scale(){
        let (b,g,c)=fixture();
        for bad in [f64::NAN,f64::INFINITY,0.,-1.]{
            let mut seed=c.clone();seed.width=bad;
            assert!(records(&b,&g,&[seed],1.,0).is_empty());
            let mut seed=c.clone();seed.common_length=bad;
            assert!(records(&b,&g,&[seed],1.,0).is_empty());
            assert!(records(&b,&g,&[c.clone()],bad,0).is_empty());
        }
    }
    #[test]
    fn rounded_candidate_rejects_wrong_sweep_and_sharp_side_seam(){
        let (mut b,mut g,c)=fixture();
        let edge=g.shared_edges(TopologyId(2),TopologyId(4))[0];
        let mut labels=g.dihedrals().clone();labels.insert(edge,EdgeAdjacencyKind::Convex);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(records(&b,&g,&[c.clone()],1.,0).is_empty());
        labels.insert(edge,EdgeAdjacencyKind::Smooth);
        let arc=g.shared_edges(TopologyId(1),TopologyId(4))[0];
        b.edges.iter_mut().find(|e|e.id==arc).unwrap().range.end=1.;
        let mut g=BrepAag::index(&b).unwrap();g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(records(&b,&g,&[c],1.,0).is_empty());
    }
}
