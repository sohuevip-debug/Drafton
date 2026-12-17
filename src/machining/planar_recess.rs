//! Strict rectangular recess reconstruction on the original native AAG.
//! No virtual edge is accepted as a real rim. This is geometric evidence,
//! not proof of a particular machining process or tool accessibility.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId,WireRole};
use crate::topology::brep_aag::{BrepAag,AnalyticSurface,DihedralSource,EdgeTopology};
use crate::topology::EdgeAdjacencyKind;
use crate::machining::feature_recognition::SupportingEvidenceRecord;
use crate::machining::recess_seed::RecessFloorCandidate;
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
enum Kind{ThroughSlot,BlindEndSlot,Pocket}
impl Kind{
    fn family(self)->&'static str{match self{Self::ThroughSlot=>"native_open_straight_slot",Self::BlindEndSlot=>"native_blind_end_slot",Self::Pocket=>"native_rectangular_pocket"}}
    fn opening_count(self)->usize{match self{Self::ThroughSlot=>2,Self::BlindEndSlot=>1,Self::Pocket=>0}}
}
#[derive(Clone,Copy)]
pub(super) struct Plane{pub(super) origin:[f64;3],pub(super) normal:[f64;3]}
#[derive(Clone,Copy)]
pub(super) struct Rect{pub(super) bounds:[[f64;2];2],pub(super) edges:[TopologyId;4]}
#[derive(Clone,Debug)]
struct Verified{
    kind:Kind,floor:TopologyId,walls:Vec<TopologyId>,hosts:Vec<TopologyId>,
    opening_faces:Vec<TopologyId>,floor_rims:Vec<TopologyId>,top_rims:Vec<TopologyId>,
    width:f64,length:f64,depth:f64,
}
pub(super) fn sub(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]-b[i])}
pub(super) fn dot(a:[f64;3],b:[f64;3])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
pub(super) fn cross(a:[f64;3],b:[f64;3])->[f64;3]{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
pub(super) fn norm(a:[f64;3])->f64{a[0].hypot(a[1]).hypot(a[2])}
pub(super) fn unit(a:[f64;3])->Option<[f64;3]>{let n=norm(a);(n.is_finite()&&n>1e-14).then(||a.map(|v|v/n))}
pub(super) fn parallel(a:[f64;3],b:[f64;3])->bool{norm(cross(a,b))<=1e-6}
pub(super) fn near(a:f64,b:f64,t:f64)->bool{a.is_finite()&&b.is_finite()&&(a-b).abs()<=t}
pub(super) fn plane(g:&BrepAag,id:TopologyId)->Option<Plane>{
    match g.nodes().get(&id)?.analytic?{AnalyticSurface::Plane{origin,normal}=>Some(Plane{origin,normal}),_=>None}
}
pub(super) fn clean(g:&BrepAag,id:TopologyId,anchor:TopologyId)->bool{
    let (Some(n),Some(a))=(g.nodes().get(&id),g.nodes().get(&anchor))else{return false;};
    n.closed_solid&&n.solids.len()==1&&n.shells.len()==1&&n.solids==a.solids&&n.shells==a.shells&&
        n.tolerance.is_finite()&&n.tolerance>=0.0&&!g.face_edges(id).is_empty()&&
        g.face_edges(id).iter().all(|e|g.edges()[e].topology==EdgeTopology::Manifold)
}
pub(super) fn edge_points(b:&BRepTopology,g:&BrepAag,id:TopologyId,t:f64)->Option<[(TopologyId,[f64;3]);2]>{
    let e=g.edge(b,id)?;
    let CurveGeometry::Line{origin,direction}=&e.curve else{return None;};
    if e.is_closed||e.vertices.len()!=2||e.vertices[0]==e.vertices[1]||
        !e.tolerance.is_finite()||e.tolerance<0.0||e.tolerance>t||
        !e.range.start.is_finite()||!e.range.end.is_finite()||e.range.end<=e.range.start||
        origin.0.iter().any(|v|!v.is_finite()){return None;}
    let a=g.vertex(b,e.vertices[0])?;let c=g.vertex(b,e.vertices[1])?;
    let d=unit(direction.0)?;
    for v in [a,c]{
        if !v.tolerance.is_finite()||v.tolerance<0.0||v.tolerance>t||v.point.0.iter().any(|x|!x.is_finite())||
            norm(cross(sub(v.point.0,origin.0),d))>t{return None;}
    }
    if norm(sub(a.point.0,c.point.0))<=100.0*t{return None;}
    Some([(a.id,a.point.0),(c.id,c.point.0)])
}
fn wire_contains(b:&BRepTopology,g:&BrepAag,face:TopologyId,edge:TopologyId,role:WireRole)->bool{
    let Some(f)=g.face(b,face)else{return false;};
    f.wires.iter().enumerate().any(|(i,id)|f.wire_roles.get(i)==Some(&role)&&
        g.wire(b,*id).is_some_and(|w|w.is_closed&&w.edges.contains(&edge)))
}
pub(super) fn exact_inner(b:&BRepTopology,g:&BrepAag,face:TopologyId,edges:&[TopologyId])->bool{
    let Some(f)=g.face(b,face)else{return false;};
    let wanted:BTreeSet<_>=edges.iter().copied().collect();
    f.wires.iter().enumerate().any(|(i,id)|f.wire_roles.get(i)==Some(&WireRole::Inner)&&
        g.wire(b,*id).is_some_and(|w|w.is_closed&&w.edges.len()==edges.len()&&w.edges.iter().copied().collect::<BTreeSet<_>>()==wanted))
}
pub(super) fn rectangle(b:&BRepTopology,g:&BrepAag,id:TopologyId,origin:[f64;3],axes:[[f64;3];2],t:f64)->Option<Rect>{
    let p=plane(g,id)?;
    if dot(p.normal,axes[0]).abs()>1e-6||dot(p.normal,axes[1]).abs()>1e-6||
        dot(axes[0],axes[1]).abs()>1e-6{return None;}
    let node=g.nodes().get(&id)?;
    if node.tolerance>t||!node.trim.has_one_closed_outer()||node.trim.inner!=0{return None;}
    let f=g.face(b,id)?;
    if f.wires.len()!=1||f.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
    let w=g.wire(b,f.wires[0])?;
    if !w.is_closed||w.edges.len()!=4||g.face_edges(id).len()!=4||
        w.edges.iter().copied().collect::<BTreeSet<_>>()!=g.face_edges(id).iter().copied().collect(){return None;}
    let mut rows=Vec::new();let mut vertices=BTreeMap::<TopologyId,usize>::new();
    let mut bounds=[[f64::INFINITY,f64::NEG_INFINITY];2];
    for &edge in &w.edges{
        let points=edge_points(b,g,edge,t)?;
        let mut coords=[[0.;2];2];
        for (i,(vid,pt)) in points.into_iter().enumerate(){
            if dot(sub(pt,p.origin),p.normal).abs()>t{return None;}
            *vertices.entry(vid).or_default()+=1;
            for k in 0..2{
                let v=dot(sub(pt,origin),axes[k]);if !v.is_finite(){return None;}
                coords[i][k]=v;bounds[k][0]=bounds[k][0].min(v);bounds[k][1]=bounds[k][1].max(v);
            }
        }
        rows.push((edge,coords));
    }
    if vertices.len()!=4||vertices.values().any(|&n|n!=2)||
        bounds.iter().any(|r|r[1]-r[0]<=100.*t){return None;}
    let mut edges=[None;4];
    for (edge,pts) in rows{
        let mut slots=Vec::new();
        for k in 0..2{for end in 0..2{
            let j=1-k;
            if pts.iter().all(|p|near(p[k],bounds[k][end],t))&&
                near(pts[0][j].min(pts[1][j]),bounds[j][0],t)&&near(pts[0][j].max(pts[1][j]),bounds[j][1],t){
                slots.push(2*k+end);
            }
        }}
        if slots.len()!=1||edges[slots[0]].replace(edge).is_some(){return None;}
    }
    Some(Rect{bounds,edges:[edges[0]?,edges[1]?,edges[2]?,edges[3]?]})
}
pub(super) fn neighbour(g:&BrepAag,face:TopologyId,edge:TopologyId,kind:EdgeAdjacencyKind)->Option<TopologyId>{
    let a=g.edges().get(&edge)?;
    if a.topology!=EdgeTopology::Manifold||a.faces.len()!=2||!a.faces.contains(&face)||
        g.dihedrals().get(&edge)!=Some(&kind){return None;}
    a.faces.iter().copied().find(|&id|id!=face)
}
fn verify(b:&BRepTopology,g:&BrepAag,c:&RecessFloorCandidate)->Option<Verified>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let floor=c.floor;let f=plane(g,floor)?;let a=plane(g,c.walls[0])?;
    if !clean(g,floor,floor)||dot(f.normal,a.normal).abs()>1e-6{return None;}
    let x=unit(a.normal)?;let y=unit(cross(f.normal,x))?;
    let mut t=1e-8_f64;
    // Establish a local, bounded tolerance from candidate floor and walls,
    // not from arbitrary unrelated faces or large model extents.
    for face in [floor,c.walls[0],c.walls[1]]{
        let n=g.nodes().get(&face)?;
        if !n.tolerance.is_finite()||n.tolerance<0.0{return None;}t=t.max(n.tolerance);
        for &id in g.face_edges(face){
            let e=g.edge(b,id)?;
            if !e.tolerance.is_finite()||e.tolerance<0.0{return None;}t=t.max(e.tolerance);
            for &v in &e.vertices{
                let tol=g.vertex(b,v)?.tolerance;
                if !tol.is_finite()||tol<0.0{return None;}t=t.max(tol);
            }
        }
    }
    t*=4.0;
    if !t.is_finite()||t>=c.width.min(c.common_length)*0.005{return None;}
    let origin=f.origin;let rect=rectangle(b,g,floor,origin,[x,y],t)?;
    let width=rect.bounds[0][1]-rect.bounds[0][0];let length=rect.bounds[1][1]-rect.bounds[1][0];
    if !near(width,c.width,t)||!near(length,c.common_length,t){return None;}
    let expected:BTreeSet<_>=c.rims.into_iter().collect();
    if expected!=rect.edges[..2].iter().copied().collect::<BTreeSet<_>>(){return None;}
    let mut walls=[None;4];let mut openings=[None;4];
    for slot in 0..4{
        let edge=rect.edges[slot];
        if let Some(id)=neighbour(g,floor,edge,Concave){walls[slot]=Some(id);}
        else if slot>=2{
            openings[slot]=Some(neighbour(g,floor,edge,Convex)?);
        }else{return None;}
        let id=walls[slot].or(openings[slot])?;
        let p=plane(g,id)?;
        let normal=if slot<2{x}else{y};
        if !clean(g,id,floor)||g.nodes()[&id].tolerance>t||!parallel(p.normal,normal)||
            !near(dot(sub(p.origin,origin),normal),rect.bounds[slot/2][slot%2],t){return None;}
        if openings[slot].is_some()&&!wire_contains(b,g,id,edge,WireRole::Outer){return None;}
    }
    if walls[..2].iter().flatten().copied().collect::<BTreeSet<_>>()!=c.walls.into_iter().collect::<BTreeSet<_>>(){return None;}
    let wall_ids:Vec<_>=walls.iter().flatten().copied().collect();
    let opening_faces:Vec<_>=openings.iter().flatten().copied().collect();
    let distinct:BTreeSet<_>=wall_ids.iter().chain(&opening_faces).copied().collect();
    if distinct.len()!=4{return None;}
    // Determine depth direction from the actual trim of the first wall,
    // independent of geometric carrier normal orientation.
    let first=rectangle(b,g,walls[0]?,origin,[y,f.normal],t)?;
    let z=if near(first.bounds[1][0],0.,t)&&first.bounds[1][1]>100.*t{f.normal}
        else if near(first.bounds[1][1],0.,t)&&first.bounds[1][0]<-100.*t{f.normal.map(|v|-v)}
        else{return None;};
    let depth=first.bounds[1][1]-first.bounds[1][0];
    if !depth.is_finite()||depth<=100.*t||t>=depth*0.005{return None;}
    let mut tops=Vec::new();let mut hosts=BTreeSet::new();
    for slot in 0..4{
        let Some(wall)=walls[slot]else{continue;};
        let k=slot/2;let axis=if k==0{y}else{x};
        let r=rectangle(b,g,wall,origin,[axis,z],t)?;
        if !near(r.bounds[0][0],rect.bounds[1-k][0],t)||!near(r.bounds[0][1],rect.bounds[1-k][1],t)||
            !near(r.bounds[1][0],0.,t)||!near(r.bounds[1][1],depth,t)||r.edges[2]!=rect.edges[slot]{return None;}
        let top=r.edges[3];let host=neighbour(g,wall,top,Convex)?;
        let hp=plane(g,host)?;
        if distinct.contains(&host)||host==floor||!clean(g,host,floor)||g.nodes()[&host].tolerance>t||
            !parallel(hp.normal,z)||!near(dot(sub(hp.origin,origin),z),depth,t){return None;}
        hosts.insert(host);tops.push((host,top));
        for end in 0..2{
            let adjacent_slot=2*(1-k)+end;
            if let Some(other)=walls[adjacent_slot]{
                if neighbour(g,wall,r.edges[end],Concave)!=Some(other){return None;}
            }else if let Some(other)=openings[adjacent_slot]{
                if neighbour(g,wall,r.edges[end],Convex)!=Some(other)||
                    !wire_contains(b,g,other,r.edges[end],WireRole::Outer){return None;}
            }else{return None;}
        }
    }
    let kind=match opening_faces.len(){0=>Kind::Pocket,1=>Kind::BlindEndSlot,2=>Kind::ThroughSlot,_=>return None};
    let top_rims:Vec<_>=tops.iter().map(|&(_,e)|e).collect();
    if top_rims.iter().copied().collect::<BTreeSet<_>>().len()!=wall_ids.len(){return None;}
    match kind{
        Kind::Pocket=>{
            if hosts.len()!=1{return None;}
            let host=*hosts.iter().next()?;
            if !g.nodes().get(&host)?.trim.has_one_closed_outer()||!exact_inner(b,g,host,&top_rims){return None;}
        }
        _=>{
            if tops.iter().any(|&(host,e)|!g.nodes()[&host].trim.has_one_closed_outer()||!wire_contains(b,g,host,e,WireRole::Outer)){return None;}
        }
    }
    hosts.extend(opening_faces.iter().copied());
    let mut wall_ids=wall_ids;wall_ids.sort_unstable();
    let mut floor_rims=rect.edges.to_vec();floor_rims.sort_unstable();
    let mut top_rims=top_rims;top_rims.sort_unstable();
    let (width,length)=if kind==Kind::Pocket{(width.min(length),width.max(length))}else{(width,length)};
    Some(Verified{kind,floor,walls:wall_ids,hosts:hosts.into_iter().collect(),opening_faces,
        floor_rims,top_rims,width,length,depth})
}
fn same(a:&Verified,b:&Verified)->bool{
    a.kind==b.kind&&a.floor==b.floor&&a.walls==b.walls&&a.hosts==b.hosts&&
        a.floor_rims==b.floor_rims&&a.top_rims==b.top_rims&&
        [a.width,a.length,a.depth].iter().zip([b.width,b.length,b.depth]).all(|(&x,y)|(x-y).abs()<=x.abs().max(y.abs())*1e-8)
}
pub fn records(b:&BRepTopology,g:&BrepAag,candidates:&[RecessFloorCandidate],scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    if g.source()!=DihedralSource::Occt||!scale.is_finite()||scale<=0.0{return Vec::new();}
    let mut floors=BTreeMap::<TopologyId,Option<Verified>>::new();
    for c in candidates{
        let Some(v)=verify(b,g,c)else{continue;};
        floors.entry(v.floor).and_modify(|old|{
            if old.as_ref().is_some_and(|a|!same(a,&v)){*old=None;}
        }).or_insert(Some(v));
    }
    let mut out=Vec::new();let mut counts=BTreeMap::new();
    for v in floors.into_values().flatten(){
        let dimensions=[v.width*scale,v.length*scale,v.depth*scale];
        if dimensions.iter().any(|x|!x.is_finite()||*x<=0.0){continue;}
        let Some(def)=g.face_index(v.floor)else{continue;};
        let Some(parts)=v.walls.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
        let Some(hosts)=v.hosts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
        let family=v.kind.family();let count=counts.entry(family).or_insert(0usize);
        out.push(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:*count,family:family.into(),
            record:serde_json::json!({"backend":"OCCT/CAD-IR","bore_kind":family.trim_start_matches("native_"),
                "width_mm":dimensions[0],"axial_span_mm":dimensions[1],"depth_mm":dimensions[2],
                "open_end_count":v.kind.opening_count(),"opening_face_ids":v.opening_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
                "floor_rim_ids":v.floor_rims.iter().map(|id|id.0).collect::<Vec<_>>(),
                "top_rim_ids":v.top_rims.iter().map(|id|id.0).collect::<Vec<_>>(),
                "scope":"rectangular flat-floor recess; native concave floor/corners and convex mouth; tool accessibility and keyway function not inferred"}),
            defining_face_indices:vec![def],constituent_face_indices:parts,host_face_indices:hosts,instance_face_group_indices:Vec::new(),
            defining_faces:vec![v.floor],constituent_faces:v.walls,host_faces:v.hosts,instance_face_groups:Vec::new()});
        *count+=1;
    }
    out
}

#[cfg(test)]
mod tests{
    use super::*;
    use cad_ir::topology::{BRepFace,BRepEdge,BRepVertex,BRepWire,BRepShell,BRepSolid,SurfaceGeometry,
        Point3,Direction3,ParameterRange,Orientation};
    type P=[i32;3];
    // Shared-edge closed polygonal B-Rep fixtures, deliberately no mesh.
    struct Builder{
        b:BRepTopology,vertices:BTreeMap<P,TopologyId>,edges:BTreeMap<(TopologyId,TopologyId),TopologyId>,
    }
    impl Builder{
        fn new()->Self{Self{b:BRepTopology{vertices:Vec::new(),edges:Vec::new(),wires:Vec::new(),faces:Vec::new(),
            loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()},
            vertices:BTreeMap::new(),edges:BTreeMap::new()}}
        fn vertex(&mut self,p:P)->TopologyId{
            if let Some(&id)=self.vertices.get(&p){return id;}
            let id=TopologyId(1000+self.b.vertices.len() as u64);
            self.b.vertices.push(BRepVertex{id,point:Point3(p.map(f64::from)),tolerance:1e-7});
            self.vertices.insert(p,id);id
        }
        fn edge(&mut self,a:P,b:P)->TopologyId{
            let x=self.vertex(a);let y=self.vertex(b);let pair=(x.min(y),x.max(y));
            if let Some(&id)=self.edges.get(&pair){return id;}
            let id=TopologyId(2000+self.b.edges.len() as u64);
            let p=a.map(f64::from);let q=b.map(f64::from);let d=sub(q,p);
            self.b.edges.push(BRepEdge{id,vertices:vec![x,y],curve:CurveGeometry::Line{origin:Point3(p),direction:Direction3(unit(d).unwrap())},
                range:ParameterRange{start:0.,end:norm(d)},orientation:Orientation::Forward,tolerance:1e-7,is_closed:false});
            self.edges.insert(pair,id);id
        }
        fn face(&mut self,id:u64,n:[f64;3],loops:&[Vec<P>]){
            let mut ws=Vec::new();
            for points in loops{
                let ids=(0..points.len()).map(|i|self.edge(points[i],points[(i+1)%points.len()])).collect();
                let w=TopologyId(3000+self.b.wires.len() as u64);
                self.b.wires.push(BRepWire{id:w,edges:ids,edge_uses:Vec::new(),is_closed:true});ws.push(w);
            }
            let roles=(0..ws.len()).map(|i|if i==0{WireRole::Outer}else{WireRole::Inner}).collect();
            self.b.faces.push(BRepFace{id:TopologyId(id),wires:ws,wire_roles:roles,edge_curves:Vec::new(),uv_bounds:None,u_periodic:false,v_periodic:false,
                surface:SurfaceGeometry::Plane{origin:Point3(loops[0][0].map(f64::from)),normal:Direction3(n)},
                orientation:Orientation::Forward,tolerance:1e-7,material_index:None});
        }
        fn finish(mut self)->BRepTopology{
            self.b.shells.push(BRepShell{id:TopologyId(90),faces:self.b.faces.iter().map(|f|f.id).collect(),is_closed:true});
            self.b.solids.push(BRepSolid{id:TopologyId(91),shells:vec![TopologyId(90)]});self.b
        }
    }
    fn xy(x0:i32,x1:i32,y0:i32,y1:i32,z:i32)->Vec<P>{vec![[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]]}
    fn yz(x:i32,y0:i32,y1:i32,z0:i32,z1:i32)->Vec<P>{vec![[x,y0,z0],[x,y1,z0],[x,y1,z1],[x,y0,z1]]}
    fn xz(y:i32,x0:i32,x1:i32,z0:i32,z1:i32)->Vec<P>{vec![[x0,y,z0],[x1,y,z0],[x1,y,z1],[x0,y,z1]]}
    fn notch(y:i32)->Vec<P>{vec![[-2,y,-2],[6,y,-2],[6,y,3],[4,y,3],[4,y,0],[0,y,0],[0,y,3],[-2,y,3]]}
    fn fixture(kind:Kind)->(BRepTopology,BrepAag,RecessFloorCandidate){
        let mut b=Builder::new();
        let n=[0.,0.,1.];let x=[1.,0.,0.];let y=[0.,1.,0.];
        b.face(1,n,&[xy(0,4,0,8,0)]);
        b.face(2,x,&[yz(0,0,8,0,3)]);b.face(3,x,&[yz(4,0,8,0,3)]);
        let (lo,hi)=match kind{Kind::Pocket=>(-2,10),Kind::BlindEndSlot=>(0,10),Kind::ThroughSlot=>(0,8)};
        if kind==Kind::Pocket{b.face(4,y,&[xz(0,0,4,0,3)]);}
        if kind!=Kind::ThroughSlot{b.face(5,y,&[xz(8,0,4,0,3)]);}
        match kind{
            Kind::Pocket=>b.face(6,n,&[xy(-2,6,lo,hi,3),xy(0,4,0,8,3)]),
            Kind::BlindEndSlot=>b.face(6,n,&[vec![[-2,0,3],[0,0,3],[0,8,3],[4,8,3],[4,0,3],[6,0,3],[6,10,3],[-2,10,3]]]),
            Kind::ThroughSlot=>{b.face(6,n,&[xy(-2,0,lo,hi,3)]);b.face(7,n,&[xy(4,6,lo,hi,3)]);}
        }
        b.face(10,x,&[yz(-2,lo,hi,-2,3)]);b.face(11,x,&[yz(6,lo,hi,-2,3)]);
        b.face(12,y,&[if kind==Kind::Pocket{xz(lo,-2,6,-2,3)}else{notch(lo)}]);
        b.face(13,y,&[if kind==Kind::ThroughSlot{notch(hi)}else{xz(hi,-2,6,-2,3)}]);
        b.face(14,n,&[xy(-2,6,lo,hi,-2)]);
        let brep=b.finish();let mut g=BrepAag::index(&brep).unwrap();
        let labels=g.edges().iter().filter_map(|(&id,e)|{
            if e.topology!=EdgeTopology::Manifold{return None;}
            // Native dihedral results are mocked here to isolate topology and
            // metric validation from the OCCT bridge.
            let kind=if e.faces.iter().all(|f|f.0<=5){EdgeAdjacencyKind::Concave}else{EdgeAdjacencyKind::Convex};
            Some((id,kind))
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let c=RecessFloorCandidate{floor:TopologyId(1),walls:[TopologyId(2),TopologyId(3)],
            rims:[g.shared_edges(TopologyId(1),TopologyId(2))[0],g.shared_edges(TopologyId(1),TopologyId(3))[0]],width:4.,common_length:8.};
        (brep,g,c)
    }
    #[test]
    fn three_rectangular_recess_types_preserve_actual_open_ends_and_depth(){
        for kind in [Kind::ThroughSlot,Kind::BlindEndSlot,Kind::Pocket]{
            let (b,g,c)=fixture(kind);
            assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
            let v=verify(&b,&g,&c).expect("valid rectangular recess");
            assert_eq!(v.kind,kind);assert_eq!([v.width,v.length,v.depth],[4.,8.,3.]);
            assert_eq!(v.opening_faces.len(),kind.opening_count());
            let r=records(&b,&g,&[c.clone(),c],2.,0);
            assert_eq!(r.len(),1);assert_eq!(r[0].record["depth_mm"].as_f64(),Some(6.));
            assert_eq!(r[0].record["width_mm"].as_f64(),Some(8.));
        }
    }
    #[test]
    fn wrong_dihedral_or_non_inner_pocket_mouth_rejected(){
        let (mut b,mut g,c)=fixture(Kind::Pocket);
        let v=verify(&b,&g,&c).unwrap();
        let mut labels=g.dihedrals().clone();labels.insert(v.top_rims[0],EdgeAdjacencyKind::Concave);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(verify(&b,&g,&c).is_none());
        labels.insert(v.top_rims[0],EdgeAdjacencyKind::Convex);
        b.faces.iter_mut().find(|f|f.id==TopologyId(6)).unwrap().wire_roles[1]=WireRole::Outer;
        let mut g=BrepAag::index(&b).unwrap();g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(verify(&b,&g,&c).is_none());
    }
    #[test]
    fn inconsistent_depth_and_wrong_rim_identity_rejected(){
        let (mut b,g,mut c)=fixture(Kind::ThroughSlot);
        c.rims[0]=c.rims[1];assert!(verify(&b,&g,&c).is_none());
        let (_,_,c)=fixture(Kind::ThroughSlot);
        let face=b.faces.iter_mut().find(|f|f.id==TopologyId(7)).unwrap();
        face.surface=SurfaceGeometry::Plane{origin:Point3([4.,0.,4.]),normal:Direction3([0.,0.,1.])};
        let mut altered=BrepAag::index(&b).unwrap();altered.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        assert!(verify(&b,&altered,&c).is_none());
    }
}
